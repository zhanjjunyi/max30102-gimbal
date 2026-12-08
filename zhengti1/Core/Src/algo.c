/* ============================================================================
 * 【学习导读】algo.c —— 从原始光信号算出心率和血氧
 * ----------------------------------------------------------------------------
 * 文件位置：Core/Src/algo.c（自定义文件，CubeMX 不会生成也不会覆盖）
 *
 * 先弄懂传感器测到的是什么：
 *   LED 照到手指上，一部分光被血液吸收，剩下的光透射/反射回来被光电管接收，变成一个数字。
 *   血液越多（心脏收缩把血泵出来），吸掉的光越多，收到的数字越小。
 *   所以数字会随着心跳一起一伏地变化，像波浪，这条曲线叫 PPG（光电容积脉搏波）。
 *
 * 一个采样点里有两个数：
 *   ir  = 红外光收到的强度      red = 红光收到的强度
 *   每个数都可以拆成两部分：
 *     直流 = 波浪的"平均水平"（代表的组织、静脉血等不变的部分，数字很大）
 *     交流 = 波浪的"起伏部分"（随心跳变化，数字很小，一般只有直流的千分之几）
 *
 * 算法整体分 5 步（100Hz 采样，每个采样点进来一次）：
 *   1. 去直流：把"平均水平"估计出来并减掉，剩下起伏部分（交流分量）
 *   2. 找拍：在红外交流的"斜率"上找每一次心跳。脉搏上升沿斜率很陡，
 *      呼吸/手指压力造成的基线漂移斜率很小，所以在斜率上找拍不怕漂移
 *   3. 确认：斜率超过自适应阈值并且开始回落 → 认为是一拍
 *   4. 算心率：连续收集 4 个稳定的拍间期 → 4 拍所用时间换算成 bpm
 *   5. 算血氧：用 4 拍内红光/红外的 交流有效值 与 直流均值 求比值 R，SpO2 = 110 - 25 * R
 *
 * 血氧为什么要用两种光？
 *   血红蛋白带氧（HbO2）和不带氧（Hb）时，对红光和红外的吸收比例不一样：
 *   带氧血红蛋白"爱吸红外、不怎么吸红光"；不带氧的"爱吸红光"。
 *   所以血里氧越少 → 红光交流起伏占比越大 → R 越大 → SpO2 越低。
 *   这就是公式里 SpO2 = 110 - 25 * R 的来历（110 和 25 是 MAX30102 的经验系数）。
 *
 * 注意：110 和 25 不是医疗级标定，结果仅作演示，不能作为诊断依据
 * ==========================================================================*/
#include "algo.h"
#include <math.h>       /* 用到 sqrtf（开平方） */

/* ---- 第 0 步：可调参数（都写在这里，方便以后调整）-------------------------- */
#define ALGO_DC_DIV              16L     /* 直流估计：一阶低通，系数 1/16（每次只向新数据挪 1/16） */
#define ALGO_DMAX_DECAY_SHIFT    8U      /* 斜率峰值每个采样点衰减 1/256（右移 8 位 = 除以 256） */
#define ALGO_DMIN                20L     /* 斜率峰值低于此值视为噪声，不找拍 */
#define ALGO_THR_DIV             2U      /* 斜率阈值 = 最近斜率峰值 / 2 */
#define ALGO_DROP_SHIFT          4U      /* 斜率从峰值回落 1/16（右移 4 位）才确认一拍 */
#define ALGO_REFRACTORY_SAMPLES  25U     /* 一拍之后 250ms 内不再检测（避开重搏波） */
#define ALGO_INTERVAL_MIN        33U     /* 最短拍间期 330ms，对应 180bpm，比这快的不算 */
#define ALGO_INTERVAL_MAX        150U    /* 最长拍间期 1.5s，对应 40bpm，比这慢的不算 */
#define ALGO_BEATS_KEEP          4U      /* 用最近 4 拍计算 */
#define ALGO_INTERVAL_TOL_DIV    4U      /* 拍间期最大波动不能超过平均值的 1/4 */
#define ALGO_HR_STALE_SAMPLES    300U    /* 3 秒没有新的一拍 → 心率失效 */
#define ALGO_IR_DC_MIN           3000L   /* 红外直流低于此值 → 没有手指 */
#define ALGO_DC_SAT              250000L /* 直流接近 18 位上限(262143) → 信号饱和 */
#define ALGO_PERF_MIN_M          2.0f    /* 灌注指数最小 0.2%（千分之 2） */
#define ALGO_SPO2_A              110.0f  /* 血氧公式 SpO2 = A - B * R */
#define ALGO_SPO2_B              25.0f
#define ALGO_SPO2_MIN            70      /* 血氧输出下限 */
#define ALGO_SPO2_MAX            100     /* 血氧输出上限 */

/* ---- 一拍的统计数据 ------------------------------------------------------
 * 每检测到一拍，就把"这一拍期间"积累的数据存进这个结构体，最后用 4 个这样的结构体算结果。
 * 为什么存"平方和"而不存"幅值"？
 *   交流分量有正有负，直接相加会互相抵消变成 0。先平方（都变正）再累加，
 *   最后除以点数再开方，得到"有效值"(RMS)，这是衡量波动大小的标准做法。 */
typedef struct
{
    float    sq_ir;      /* 本拍内红外交流分量平方和 */
    float    sq_red;     /* 本拍内红光交流分量平方和 */
    uint32_t dc_ir;      /* 本拍内红外原始值之和 */
    uint32_t dc_red;     /* 本拍内红光原始值之和 */
    uint16_t count;      /* 本拍内采样点数 */
    uint16_t interval;   /* 与上一拍的间隔，单位采样点（1 点 = 10ms） */
} algo_beat_t;

/* ---- 模块内部记住的状态 --------------------------------------------------
 * static：只在本文件内可见，外面碰不到，也就不会被人误改。
 * 初值全为 0，开始测量前还会被 algo_reset() 重新清零。 */
static int32_t        s_dc_ir;         /* 第一级：红外直流估计（平均水平） */
static int32_t        s_dc_red;
static int32_t        s_dc2_ir;        /* 第二级直流估计：进一步压低基线漂移 */
static int32_t        s_dc2_red;
static int32_t        s_ac_prev;       /* 上一点的红外交流值 */
static uint32_t       s_dmax;          /* 跟踪到的斜率峰值（带衰减） */
static int32_t        s_dpeak;         /* 武装以来的斜率峰值（峰值保持） */
static uint32_t       s_dpeak_idx;     /* 斜率峰值所在的采样点 */
static uint8_t        s_armed;         /* 1 = 允许检测下一拍 */
static uint16_t       s_refractory;    /* 不应期剩余采样点数 */
static uint32_t       s_idx;           /* 采样点计数 */
static int32_t        s_last_peak;      /* 上一拍所在采样点，-1 表示还没有 */
static float          s_acc_sq_ir;     /* 正在累积：红外交流平方和 */
static float          s_acc_sq_red;
static uint32_t       s_acc_dc_ir;     /* 正在累积：红外原始值之和 */
static uint32_t       s_acc_dc_red;
static uint16_t       s_acc_cnt;       /* 正在累积：采样点数 */
static algo_beat_t    s_beat[ALGO_BEATS_KEEP];   /* 环形缓冲：最近 4 拍 */
static uint8_t        s_beat_wr;       /* 下一拍写到环形缓冲的哪个位置 */
static uint8_t        s_beat_num;      /* 已经攒了几拍（最多 4） */
static algo_result_t  s_result;        /* 对外交出的结果 */

/* ---- 工具：一阶低通滤波 -------------------------------------------------
 * 公式：新估计 = 旧估计 + (当前值 - 旧估计) / 16
 * 意思：每次只朝新数据挪 1/16，所以快的变化（脉搏起伏）被"压平"，
 *       慢的变化（直流水平）能跟得上。输出的就是直流估计。
 * 例：旧估计 80000，当前值 81600 → 80000 + 1600/16 = 80010，只挪了 10。
 * 用整数除法即可，误差不到 1 个数，完全够用，而且比浮点运算快得多。 */
static int32_t algo_low_pass(int32_t est, int32_t x)
{
    return est + ((x - est) / ALGO_DC_DIV);
}

/* 把"正在累积"的几个变量清零（每存完一拍、或重新开始时调用） */
static void algo_clear_acc(void)
{
    s_acc_sq_ir = 0.0f;
    s_acc_sq_red = 0.0f;
    s_acc_dc_ir = 0U;
    s_acc_dc_red = 0U;
    s_acc_cnt = 0U;
}

/* ---- 收满 4 拍后计算心率和血氧 -----------------------------------------------
 * 入口条件：s_beat_num == 4，s_beat[] 里存着最近 4 拍的数据。
 * 任何一步检查不通过就直接 return，此时 hr_valid / spo2_valid 保持 0，表示"这次结果不可信"。 */
static void algo_calculate(void)
{
    uint32_t sum_interval = 0U;
    uint32_t min_interval = 0xFFFFFFFFU;   /* 先设成最大值，后面遇到更小的就替换 */
    uint32_t max_interval = 0U;            /* 先设成 0，后面遇到更大的就替换 */
    uint32_t sum_count = 0U;
    uint32_t sum_dc_ir = 0U;
    uint32_t sum_dc_red = 0U;
    float    sq_ir = 0.0f;
    float    sq_red = 0.0f;
    float    rms_ir;
    float    rms_red;
    float    mean_ir;
    float    mean_red;
    float    ratio;
    int32_t  spo2;
    uint8_t  i;
    const algo_beat_t *b;

    /* 先把结果标成"无效"，后面每过一道检查再点亮对应标志 */
    s_result.hr_valid = 0U;
    s_result.spo2_valid = 0U;

    /* 1. 把 4 拍的数据加总，同时找出最长和最短的拍间期 */
    for (i = 0U; i < ALGO_BEATS_KEEP; i++)
    {
        b = &s_beat[i];
        sum_interval += b->interval;
        if (b->interval < min_interval)
        {
            min_interval = b->interval;
        }
        if (b->interval > max_interval)
        {
            max_interval = b->interval;
        }
        sum_count += b->count;
        sq_ir += b->sq_ir;
        sq_red += b->sq_red;
        sum_dc_ir += b->dc_ir;
        sum_dc_red += b->dc_red;
    }

    /* 2. 节律一致性检查：最长和最短的拍间期相差太多，说明信号里混了噪声或者节律乱了。
     *    宁可不出结果，也不出一个错的结果 */
    if ((max_interval - min_interval) > (sum_interval / ALGO_INTERVAL_TOL_DIV))
    {
        return;
    }

    /* 3. 心率。sum_interval 是 4 拍一共用了几个采样点，每个采样点 10ms。
     *    心率(bpm) = 60 秒 / 每拍秒数 = 60000ms / (sum_interval × 10ms) × 4 拍
     *    60 个采样点 = 0.6 秒 / 拍 → 60000 / 600 = 100bpm ✓
     *    先加 sum_interval/2 再除，是整数里做"四舍五入"的技巧 */
    s_result.hr = (uint8_t)((24000U + (sum_interval / 2U)) / sum_interval);
    s_result.hr_valid = 1U;                /* 心率有效！*/
    if (sum_count == 0U)                   /* 下面要除以 sum_count，先确认它不是 0，避免除零 */
    {
        return;
    }

    /* 4. 有效值(RMS) 和平均值：交流有效值 = sqrt(平方和 / 点数)，直流均值 = 和 / 点数 */
    rms_ir = sqrtf(sq_ir / (float)sum_count);
    rms_red = sqrtf(sq_red / (float)sum_count);
    mean_ir = (float)sum_dc_ir / (float)sum_count;
    mean_red = (float)sum_dc_red / (float)sum_count;
    if ((mean_ir < 1.0f) || (mean_red < 1.0f))   /* 平均值几乎为 0，下面要拿它做除数，不行 */
    {
        return;
    }

    /* 5. 灌注指数检查：交流/直流 太小，说明起伏几乎全是噪声，算出来的血氧不可信。
     *    ALGO_PERF_MIN_M = 2.0 表示千分之 2 = 0.2%，所以除以 1000 */
    if ((rms_ir / mean_ir) < (ALGO_PERF_MIN_M / 1000.0f))
    {
        return;
    }

    /* 6. 血氧。R = (红光交流/红光直流) ÷ (红外交流/红外直流)，再代入 SpO2 = 110 - 25R。
     *    + 0.5f 后强制转 int，是正数四舍五入的技巧；(int32_t) 直接丢掉小数 */
    ratio = (rms_red / mean_red) / (rms_ir / mean_ir);
    spo2 = (int32_t)(ALGO_SPO2_A - ALGO_SPO2_B * ratio + 0.5f);
    if (spo2 < ALGO_SPO2_MIN)              /* 把结果限制在 70~100，超出说明测量异常 */
    {
        spo2 = ALGO_SPO2_MIN;
    }
    if (spo2 > ALGO_SPO2_MAX)
    {
        spo2 = ALGO_SPO2_MAX;
    }
    s_result.spo2 = (uint8_t)spo2;
    s_result.spo2_valid = 1U;              /* 血氧有效！*/
}

/* ---- 检测到一拍时要做的事 ------------------------------------------------
 * peak_idx：这一拍斜率峰值所在的采样点编号 */
static void algo_beat_found(uint32_t peak_idx)
{
    uint32_t interval;
    algo_beat_t *b;

    s_refractory = ALGO_REFRACTORY_SAMPLES;   /* 进入不应期：接下来 250ms 不再检测 */
    s_armed = 0U;                             /* 取消武装，要等斜率再次回落到 0 以下才能重新武装 */
    s_dpeak = 0;                              /* 斜率峰值清零，准备记录下一拍 */

    /* 只有"上一拍存在"且"这一拍确实攒到了数据"才计算拍间期。
     * 第一次检测到拍时 s_last_peak 还是 -1，没有"上一拍"可比，只记录位置 */
    if ((s_last_peak >= 0) && (s_acc_cnt > 0U))
    {
        interval = peak_idx - (uint32_t)s_last_peak;
        if ((interval >= ALGO_INTERVAL_MIN) && (interval <= ALGO_INTERVAL_MAX))
        {
            /* 拍间期合理：把这一拍的数据存进环形缓冲 */
            b = &s_beat[s_beat_wr];
            b->sq_ir = s_acc_sq_ir;
            b->sq_red = s_acc_sq_red;
            b->dc_ir = s_acc_dc_ir;
            b->dc_red = s_acc_dc_red;
            b->count = s_acc_cnt;
            b->interval = (uint16_t)interval;
            s_beat_wr = (uint8_t)((s_beat_wr + 1U) % ALGO_BEATS_KEEP);   /* 写指针循环 +1，到 4 回到 0 */
            if (s_beat_num < ALGO_BEATS_KEEP)
            {
                s_beat_num++;
            }
            if (s_beat_num == ALGO_BEATS_KEEP)   /* 攒够 4 拍，算一次结果 */
            {
                algo_calculate();
            }
        }
        else
        {
            s_beat_num = 0U;             /* 拍间期不合理：节律乱了，重新收集 */
        }
    }

    s_last_peak = (int32_t)peak_idx;     /* 这一拍成为"上一拍" */
    algo_clear_acc();                    /* 累积器清零，开始攒下一拍的数据 */
}

/* ---- 对外接口 1：清空历史 ------------------------------------------------- */
void algo_reset(void)
{
    s_dc_ir = 0;
    s_dc_red = 0;
    s_dc2_ir = 0;
    s_dc2_red = 0;
    s_ac_prev = 0;
    s_dmax = 0U;
    s_dpeak = 0;
    s_dpeak_idx = 0U;
    s_armed = 0U;
    s_refractory = 0U;
    s_idx = 0U;
    s_last_peak = -1;
    s_beat_wr = 0U;
    s_beat_num = 0U;
    algo_clear_acc();
    s_result.finger = 0U;
    s_result.hr_valid = 0U;
    s_result.spo2_valid = 0U;
    s_result.hr = 0U;
    s_result.spo2 = 0U;
}

/* ---- 对外接口 2：喂一个采样点（算法的主体）---------------------------------- */
void algo_push(const max30102_sample_t *sample)
{
    int32_t ac_ir;         /* 红外交流分量：有正有负，所以用 int32_t */
    int32_t ac_red;
    int32_t diff;          /* 红外交流的斜率（这一点减上一点）*/
    int32_t thr;           /* 当前斜率阈值 */
    uint32_t mag;          /* 斜率的绝对值 */

    if (sample == NULL)               /* 防御：空指针直接返回 */
    {
        return;
    }
    s_idx++;                          /* 采样点编号 +1，从 1 开始 */

    /* 1. 两级一阶低通估计直流，原始值减去直流 = 交流分量。
     *    第一级 s_dc：慢慢跟上"平均水平"。
     *    第二级 s_dc2：第一级总是慢半拍，会残留一点漂移；把"原始值 - 第一级"再做一次低通，
     *                 估计出这点残留，再减掉。两级叠加相当于更陡的滤波器，漂移残留更少。
     *    单级的话呼吸/压力漂移会残留较多，血氧比值会被带偏（仿真时血氧偏低就是这个原因）。
     *    第一个点没有历史，直接把原始值当作直流初值，避免开头一大段假交流 */
    if (s_idx == 1U)
    {
        s_dc_ir = (int32_t)sample->ir;
        s_dc_red = (int32_t)sample->red;
        s_dc2_ir = 0;
        s_dc2_red = 0;
    }
    else
    {
        s_dc_ir = algo_low_pass(s_dc_ir, (int32_t)sample->ir);
        s_dc_red = algo_low_pass(s_dc_red, (int32_t)sample->red);
        s_dc2_ir = algo_low_pass(s_dc2_ir, (int32_t)sample->ir - s_dc_ir);
        s_dc2_red = algo_low_pass(s_dc2_red, (int32_t)sample->red - s_dc_red);
    }
    ac_ir = (int32_t)sample->ir - s_dc_ir - s_dc2_ir;
    ac_red = (int32_t)sample->red - s_dc_red - s_dc2_red;

    /* 2. 斜率 = 这一点的交流 - 上一点的交流。正值表示信号在上升，负值在下降。
     *    s_dmax 跟踪"最近的斜率有多大"：遇到更大的就更新，否则每个采样点衰减 1/256。
     *    这就是"自适应"：信号强时阈值自动高，信号弱时阈值自动低，不用写死数字。
     *    >> 是右移，右移 8 位等于除以 256，但单片机算右移比除法快得多 */
    diff = ac_ir - s_ac_prev;
    mag = (diff < 0) ? (uint32_t)(-diff) : (uint32_t)diff;
    if (mag > s_dmax)
    {
        s_dmax = mag;
    }
    else
    {
        s_dmax -= (s_dmax >> ALGO_DMAX_DECAY_SHIFT);
    }

    /* 3. 手指在位判断：红外直流够大（有东西挡住光），且两路都没饱和（没亮到测不出来）。
     *    不满足就认为没手指，之前攒的拍全部作废 */
    s_result.finger = ((s_dc_ir >= ALGO_IR_DC_MIN) && (s_dc_ir < ALGO_DC_SAT) &&
                       (s_dc_red < ALGO_DC_SAT)) ? 1U : 0U;
    if (s_result.finger == 0U)
    {
        s_beat_num = 0U;               /* 没手指：之前的数据作废，重新收集 */
        s_result.hr_valid = 0U;
        s_result.spo2_valid = 0U;
    }

    /* 4. 累加本拍的能量和直流量，等检测到一拍时一起结算。
     *    (float)ac_ir * (float)ac_ir：先转浮点再平方。int32 直接平方会溢出 */
    s_acc_sq_ir += (float)ac_ir * (float)ac_ir;
    s_acc_sq_red += (float)ac_red * (float)ac_red;
    s_acc_dc_ir += sample->ir;
    s_acc_dc_red += sample->red;
    s_acc_cnt++;

    /* 5. 在斜率上找拍。思路是"武装 → 记峰值 → 确认回落"，三步循环：
     *    (a) 未武装时：等斜率回落到 0 以下 → 武装，开始记录斜率峰值。
     *        为什么要等回落？因为上一拍刚结束时斜率还很大，不等它降下来就会把同一拍数成两次。
     *    (b) 已武装时：斜率创新高就更新峰值和它的位置。
     *    (c) 确认：过了不应期、斜率整体够大（不是噪声）、峰值超过阈值、
     *        且斜率已经从峰值回落了 1/16 以上 → 真是一拍，峰值所在位置就是这一拍的时刻。 */
    thr = (int32_t)(s_dmax / ALGO_THR_DIV);
    if (s_armed == 0U)
    {
        if (diff <= 0)
        {
            s_armed = 1U;               /* 信号开始回落，重新武装 */
            s_dpeak = diff;
            s_dpeak_idx = s_idx;
        }
    }
    else if (diff > s_dpeak)
    {
        s_dpeak = diff;
        s_dpeak_idx = s_idx;
    }

    if (s_refractory > 0U)
    {
        s_refractory--;                 /* 还在不应该期内：跳过检测 */
    }
    else if ((s_armed != 0U) && (s_dmax >= (uint32_t)ALGO_DMIN) &&
             (s_dpeak > thr) &&
             ((s_dpeak - diff) >= (int32_t)(s_dmax >> ALGO_DROP_SHIFT)))
    {
        algo_beat_found(s_dpeak_idx);
    }
    s_ac_prev = ac_ir;                  /* 保存这一点的交流值，下一点用它算斜率 */

    /* 6. 太久没有新的一拍（超过 3 秒）：之前算的心率已经过时，标记失效，重新收集 */
    if ((s_last_peak < 0) || (((int32_t)s_idx - s_last_peak) > (int32_t)ALGO_HR_STALE_SAMPLES))
    {
        s_result.hr_valid = 0U;
        s_result.spo2_valid = 0U;
        s_beat_num = 0U;
    }
}

/* ---- 对外接口 3：取结果 ---------------------------------------------------- */
const algo_result_t *algo_get_result(void)
{
    return &s_result;                   /* & 是取地址：把结构体的位置交出去，不复制内容 */
}
