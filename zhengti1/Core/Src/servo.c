/* ============================================================================
 * 【学习导读】servo.c —— 舵机驱动
 * ----------------------------------------------------------------------------
 * 文件位置：Core/Src/servo.c（自定义文件，CubeMX 不会生成也不会覆盖）
 * 依赖：CubeMX 生成的 tim.c 里的 htim2（PSC=71，ARR=19999 → 计数频率 1MHz，周期 20ms）
 *
 * 先搞懂 CubeMX 里那两个数字是怎么来的（这是定时器最核心的概念）：
 *   TIM2 挂在 APB1 总线上。APB1 分频 = 2，所以总线时钟 36MHz；但 STM32 规定
 *   "APB 分频不为 1 时，定时器时钟 ×2"，所以 TIM2 的输入时钟是 72MHz。
 *   Prescaler(PSC) = 71  → 72MHz ÷ (71+1) = 1MHz，也就是计数器每 1 微秒 +1。
 *   Counter Period(ARR) = 19999 → 计数从 0 数到 19999 共 20000 次 = 20000 微秒 = 20ms。
 *   20ms 一周期 = 50Hz，正是 SG90 舵机要求的频率。
 *   结论：计数器 1 微秒走一步，所以"脉宽多少微秒"直接写进 CCR 寄存器就行，不用换算。
 *     CCR = 1500 → 高电平 1500 微秒 = 1.5ms → 舵机转 90°
 * ==========================================================================*/
#include "servo.h"

/* htim2 定义在 CubeMX 生成的 tim.c 里，这里只是声明"它在别的文件”。*/
extern TIM_HandleTypeDef htim2;

#define SERVO_PULSE_MIN_US   500U     /* 0°   对应 0.5ms  */
#define SERVO_PULSE_MAX_US   2500U    /* 180° 对应 2.5ms  */
#define SERVO_ANGLE_MAX      180U
#define SERVO_ANGLE_CENTER   90U      /* 回中角度 */

/* ---- 每个舵机记住三件事 ---------------------------------------------------- */
typedef struct
{
    uint8_t cur;             /* 当前角度：现在实际输出给舵机的角度 */
    uint8_t target;          /* 目标角度：希望它最终停在哪 */
    uint32_t channel;        /* 对应的 TIM2 通道（TIM_CHANNEL_1 / TIM_CHANNEL_2） */
} servo_t;

/* ---- 两个舵机的"档案" ----------------------------------------------------
 * 按初始化列表的顺序赋值：下标 [0] 是 yaw，[1] 是 pitch，和 servo.h 里的 SERVO_YAW/SERVO_PITCH 对应。
 * 为什么要同时记 cur 和 target？
 *   cur 每次只朝 target 走 1°，这样舵机是"平滑转过去"而不是"瞬间跳过去"。
 *   cur == target 就表示到位了。 */
static servo_t servo[SERVO_CH_NUM] =
{
    { SERVO_ANGLE_CENTER, SERVO_ANGLE_CENTER, TIM_CHANNEL_1 },   /* 舵机1 yaw   → PA0 */
    { SERVO_ANGLE_CENTER, SERVO_ANGLE_CENTER, TIM_CHANNEL_2 },   /* 舵机2 pitch → PA1 */
};
static uint8_t servo_speed = SERVO_SPEED_FAST;   /* 每走 1° 需要的 10ms 节数（见 servo.h） */
static uint8_t servo_speed_cnt = 0U;             /* 用来数"已经过了几个 10ms"，攒够 servo_speed 个才走 1° */

/* ---- 第 1 步：角度 → 脉宽 -------------------------------------------------
 * 数学：角度 0~180 均匀对应 500~2500 微秒，是一条直线，用比例式子算：
 *   脉宽 = 500 + 角度 × (2500 - 500) / 180
 * 例子：90° → 500 + 90 × 2000 / 180 = 500 + 1000 = 1500 微秒 ✓
 * 注意 (uint32_t)angle 的括号：先转成 32 位再乘。如果不转，8 位数乘 2000 会溢出算错。
 * 整数除法会丢掉小数，但误差不到 1 微秒，舵机根本感觉不出来。 */
static uint32_t servo_pulse_us(uint8_t angle)
{
    return SERVO_PULSE_MIN_US + ((uint32_t)angle * (SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US)) / SERVO_ANGLE_MAX;
}

/* ---- 第 2 步：把角度真正写到硬件 --------------------------------------------
 * __HAL_TIM_SET_COMPARE 是 HAL 提供的宏：把一个数写进定时器的 CCR 寄存器。
 * 定时器硬件每个周期拿计数器和 CCR 比较：计数 < CCR 输出高电平，否则输出低电平。
 * 所以 CCR 写多少，高电平就持续多少微秒。写入后从下一个 20ms 周期开始生效。 */
static void servo_apply(uint8_t ch)
{
    __HAL_TIM_SET_COMPARE(&htim2, servo[ch].channel, servo_pulse_us(servo[ch].cur));
}

/* ---- 第 3 步：初始化 ---------------------------------------------------------
 * 顺序很重要：先写角度，再启动 PWM。
 * 如果先启动 PWM 再写角度，上电瞬间 CCR 是 0，舵机会先收到一段"脉宽 0"的无效信号，
 * 可能乱甩一下。先写好 1500 再启动，舵机一上电就收到稳定的 1.5ms（90°）。 */
HAL_StatusTypeDef servo_init(void)
{
    uint8_t i;

    for (i = 0U; i < SERVO_CH_NUM; i++)
    {
        servo[i].cur = SERVO_ANGLE_CENTER;      /* 当前角度 = 90° */
        servo[i].target = SERVO_ANGLE_CENTER;   /* 目标角度 = 90° */
        servo_apply(i);                          /* 把 90° 的脉宽写进 CCR */
    }
    /* HAL_TIM_PWM_Start 让定时器开始输出方波。一个通道调一次 */
    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK)
    {
        return HAL_ERROR;
    }
    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2) != HAL_OK)
    {
        return HAL_ERROR;
    }
    return HAL_OK;
}

/* ---- 第 4 步：设定目标角度 ---------------------------------------------------
 * 这个函数只改 target，不碰硬件。真正让舵机动的是 servo_task_10ms()。 */
HAL_StatusTypeDef servo_set_angle(uint8_t ch, uint8_t angle)
{
    if (ch >= SERVO_CH_NUM)                     /* 只有两个舵机，传别的编号是调用出错 */
    {
        return HAL_ERROR;
    }
    if (angle > SERVO_ANGLE_MAX)                /* 钳位：超出 180° 的一律按 180° 处理，保护机械结构 */
    {
        angle = SERVO_ANGLE_MAX;
    }
    servo[ch].target = angle;
    return HAL_OK;
}

/* ---- 第 5 步：设定缓动速度 ---------------------------------------------------
 * servo_speed_cnt 清零：换速度后从下一轮重新数，不会出现"刚好数到一半"的偏差。 */
void servo_set_speed(uint8_t speed)
{
    if (speed == 0U)                            /* 0 会导致后面永远数不满、舵机卡住不动，兜底成最快 */
    {
        speed = SERVO_SPEED_FAST;
    }
    servo_speed = speed;
    servo_speed_cnt = 0U;
}

/* ---- 第 6 步：查询是否全部到位 ------------------------------------------------
 * 只有任意一个舵机 cur != target，就还没到位，返回 0；全部相等才返回 1。
 * main.c 用它来判断"脚本这一步走完了没有，可以开始计停留时间了"。 */
uint8_t servo_at_target(void)
{
    uint8_t i;

    for (i = 0U; i < SERVO_CH_NUM; i++)
    {
        if (servo[i].cur != servo[i].target)
        {
            return 0U;
        }
    }
    return 1U;
}

/* ---- 第 7 步：每 10ms 走一步（核心）-----------------------------------------
 * 分两段：
 *   前半段：数节拍。++servo_speed_cnt < servo_speed 就直接返回。
 *           speed = 1 时：++cnt 得 1，不小于 1，不返回，每次都走 → 最快。
 *           speed = 4 时：cnt 为 1、2、3 时返回，为 4 时走一步并清零 → 每 4 次走 1°。
 *   后半段：让每个没到位的舵机朝目标走 1°，再写进 CCR。
 *           cur < target → cur++（往大走），否则 cur--（往小走）。
 *           每次最多走 1°，所以永远不会冲过头，也就没有抖动和过冲。 */
void servo_task_10ms(void)
{
    uint8_t i;

    if (++servo_speed_cnt < servo_speed)
    {
        return;                                /* 还没数够，这一次不走 */
    }
    servo_speed_cnt = 0U;                       /* 数够了，清零重新数 */

    for (i = 0U; i < SERVO_CH_NUM; i++)
    {
        if (servo[i].cur == servo[i].target)
        {
            continue;                          /* 这个舵机已经到位，跳过 */
        }
        if (servo[i].cur < servo[i].target)
        {
            servo[i].cur++;                    /* 当前角度比目标小 → 加 1° */
        }
        else
        {
            servo[i].cur--;                    /* 当前角度比目标大 → 减 1° */
        }
        servo_apply(i);                        /* 把新角度写进硬件 */
    }
}
