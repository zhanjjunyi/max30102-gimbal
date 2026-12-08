/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* ============================================================================
 * 【学习导读】main.c —— 整个程序的"总调度"
 * ----------------------------------------------------------------------------
 * 本文件只改 CubeMX 自动生成工程里 USER CODE BEGIN x ... USER CODE END x 之间的内容。
 * 原因：CubeMX 每次重新生成代码时，只保留这些区块里的内容，其它地方会被覆盖。
 *
 * main.c 只做三件事（具体怎么做都交给别的模块）：
 *   1. 上电初始化：初始化舵机、传感器、串口接收
 *   2. 主循环 while(1)：不停地"看时间、分任务、刷输出"，从不卡住
 *   3. 五态状态机：根据 state 决定灯怎么闪、舵机怎么动、何时自动切换
 *
 * 核心思想：不用 HAL_Delay 死等，而是用 HAL_GetTick()（开机以来的毫秒数）判断"到点了没有"。
 *   如果用 HAL_Delay(500) 等灯闪，这 500ms 里 CPU 什么都做不了：串口命令得不到及时处理、
 *   传感器数据堆积、舵机不动。改成"看表办事"后，一个循环几百微秒就跑完，所有任务都在轮流执行。
 *
 * 阅读顺序建议：先看 main() 里的"第 8 步 上电初始化"和"第 9 步 主循环"了解整体流程，
 * 再回到上面的辅助函数和各模块 .c 文件看细节。
 * ==========================================================================*/

/* stdio.h：提供 printf。printf 本身不认识串口，我们在文件末尾重写了 fputc 把它接到 USART1 */
#include <stdio.h>
/* 下面三个是我们自己写的模块：传感器驱动、舵机驱动、心率血氧算法 */
#include "max30102.h"
#include "servo.h"
#include "algo.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* ---- 第 1 步：给五个状态起名字 --------------------------------------------
 * typedef enum 叫"枚举"：给一组整数各起一个名字。ST_IDLE 就是 0，ST_MEASURE 就是 1……
 * 好处：代码里写 case ST_NORMAL: 比写 case 2: 容易看懂，也不会把 2 和 3 写混。
 * 这里的编号和串口命令字 0x00~0x04 一一对应：串口发 2 就进入 ST_NORMAL。 */
typedef enum
{
    ST_IDLE     = 0,   /* 状态0 待机 */
    ST_MEASURE  = 1,   /* 状态1 测量 */
    ST_NORMAL   = 2,   /* 状态2 正常 */
    ST_ABNORMAL = 3,   /* 状态3 异常 */
    ST_FAIL     = 4,   /* 状态4 失败 */
} app_state_t;

/* ---- 第 2 步：用"脚本"描述舵机动作 --------------------------------------------
 * 每个状态要让舵机做一连串动作（比如"先到 60°，再到 120°"）。
 * 把每个动作写成表格里的一行：两个舵机分别去哪个角度、到位后停多久。
 * 程序只要按行执行这张表，想改动作改表格就行，不用动逻辑代码。 */
typedef struct
{
    uint8_t yaw;        /* 舵机1 目标角度 */
    uint8_t pitch;      /* 舵机2 目标角度 */
    uint16_t hold_ms;   /* 双舵机都到位后，保持多久再进入下一步 */
} servo_step_t;

/* 数组总字节数 ÷ 每个元素的字节数 = 元素个数。以后往脚本里加一行，长度自动更新，不用手改 */
#define ARRAY_LEN(a)   (sizeof(a) / sizeof((a)[0]))
/* 传感器每 20ms 读一次，连续失败 50 次 ≈ 1 秒，就判定传感器掉线。
 * 只失败一两次可能是偶发干扰，立刻报失败会造成误报 */
#define SENSOR_ERR_LIMIT   50U

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ---- 第 3 步：测量自动判定的参数（演示用阈值，想调整就改这里）---------------
 * 把"会变的数字"集中写在一起并起名字，是工程上的好习惯：以后要改不用满文件找。 */
#define APP_MEASURE_TIMEOUT_MS    15000U  /* 进入测量后这么久还没得到有效结果 → 判为失败 */
#define APP_RESULT_HOLD_MS       6000U   /* 自动判定出的结果状态保持多久后回待机 */
#define APP_HR_NORMAL_MIN        50U     /* 心率低于此值 → 异常 */
#define APP_HR_NORMAL_MAX        120U    /* 心率高于此值 → 异常 */
#define APP_SPO2_NORMAL_MIN      95U     /* 血氧低于此值 → 异常 */
#define APP_AUTO_NEXT_NONE       0xFFU   /* 表示"现在没有自动流程在进行"（用一个合法状态号之外的值） */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* ---- 第 4 步：程序运行时需要记住的变量 --------------------------------------------
 * static：这些变量只在本文件内使用，别的文件改不到，更安全。
 * 变量都放在函数外面（全局），不会占栈空间，并且程序运行期间一直存在。 */

/* 当前系统状态。它在串口中断里被改、在主循环里被读，两边"同时"访问同一个变量，
 * 所以必须加 volatile（意思是"告诉编译器别自作聪明缓存它的值，每次都要真的去内存读"）。
 * 不加的话，编译器可能把 state 读一次后一直用旧值，串口命令就失效了。 */
volatile uint8_t state = ST_IDLE;
static uint8_t rx_byte;                       /* 串口中断接收缓冲区，一次只收 1 字节 */
static uint8_t state_last = 0xFFU;           /* 上一次已执行过"进入动作"的状态，初值 0xFF 表示"还没有进入过任何状态" */
static uint32_t state_tick;                  /* 进入当前状态的时刻，灯的闪烁都以它为起点算"已经过了多少毫秒" */
static uint32_t tick_10ms;                   /* 10ms 任务上次执行时刻 */
static uint32_t tick_20ms;                   /* 20ms 任务上次执行时刻 */
static uint32_t tick_1000ms;                 /* 1000ms 任务上次执行时刻 */
static uint8_t sensor_err_cnt;                /* 传感器连续读取失败计数 */
static uint32_t measure_tick;                /* 进入测量状态的时刻，用于超时判失败 */
static uint8_t auto_next = APP_AUTO_NEXT_NONE;   /* 自动流程把 state 切到了哪个状态 */

/* ---- 第 5 步：当前状态正在执行的舵机动作脚本 ------------------------------------
 * script     指向下面某张"脚本表"的其中一张
 * script_idx 当前执行到表里的第几行
 * script_loop 1 = 这张表循环播放（待机用），0 = 播完停在最后一行
 * script_tick 当前这一行"双舵机到位"的时刻，用来计停留时间 */
static const servo_step_t *script;
static uint8_t script_len;                    /* 脚本总步数 */
static uint8_t script_idx;                    /* 当前执行到第几步 */
static uint8_t script_loop;                   /* 1 = 脚本循环播放，0 = 播完停在最后一步 */
static uint32_t script_tick;                  /* 当前这一步双舵机到位的时刻 */

/* ---- 第 6 步：五个状态的舵机动作脚本 --------------------------------------------
 * 每行三个数：{ 舵机1角度, 舵机2角度, 到位后停留毫秒数 }
 * const 表示这张表放好后不会被修改。 */

/* 状态0 待机：舵机1 在 70°~110° 来回缓慢扫动（配合慢速缓动），舵机2 保持 90°。循环 */
static const servo_step_t script_idle[] =
{
    {  70U,  90U,    0U },
    { 110U,  90U,    0U },
};

/* 状态1 测量：双舵机回中 90° 后保持完全静止 */
static const servo_step_t script_measure[] =
{
    {  90U,  90U,    0U },
};

/* 状态2 正常：双舵机点头 90°→80°→90°，每段到位后停 400ms */
static const servo_step_t script_normal[] =
{
    {  80U,  90U,  400U },
    {  90U,  90U,  400U },
};

/* 状态3 异常：舵机2 抬到 115°，舵机1 在 60°~120° 快速摆动约 2 秒后回中停下 */
static const servo_step_t script_abnormal[] =
{
    {  60U, 115U,    0U },
    { 120U, 115U,    0U },
    {  60U, 115U,    0U },
    { 120U, 115U,    0U },
    {  90U, 115U,    0U },
};

/* 状态4 失败：舵机2 低头到 70° 保持 1.5 秒，然后回中 90° */
static const servo_step_t script_fail[] =
{
    {  90U,  70U, 1500U },
    {  90U,  90U,    0U },
};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ============================================================================
 * 第 7 步：五个辅助函数（每个只做一件事）
 *   sensor_fatal_loop()  传感器初始化失败时的死循环报警
 *   servo_script_task() 每 10ms：按脚本给舵机下目标
 *   sensor_task()       每 20ms：读传感器、喂算法、打印
 *   measure_task()      测量状态下的自动判定
 *   indicator_task()    每个循环：算灯和蜂鸣器该亮该灭
 * ==========================================================================*/

/* ---- 传感器初始化失败：红灯 100ms 快闪报警并停机 --------------------------------
 * 为什么停机而不是继续跑？传感器不在线时，程序不可能给出任何真实数据。
 * 此时最安全的做法是：明确告诉用户"出故障了"，而不是带着故障继续运行。
 * 停机后不再响应串口命令，需要复位或重新上电。 */
static void sensor_fatal_loop(void)
{
    static const char msg[] = "\r\nMAX30102 init failed, system halted\r\n";
    uint32_t tick;

    /* 停机前把蜂鸣器、黄灯、绿灯关掉，只留红灯报警。
     * HAL_GPIO_WritePin(端口, 引脚, 电平)：GPIO_PIN_RESET = 输出低电平（灭/不响） */
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_Y_GPIO_Port, LED_Y_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, GPIO_PIN_RESET);
    /* 通过串口告诉用户原因。sizeof(msg) - 1 是为了不发送字符串末尾看不见的结束符 '\0' */
    (void)HAL_UART_Transmit(&huart1, (uint8_t *)msg, sizeof(msg) - 1U, 100U);

    /* 死循环里每 100ms 把红灯翻转一次（亮变灭、灭变亮），形成快闪。
     * 写法还是"看表办事"：记住上次翻转的时刻 tick，到 100ms 就翻转并更新 tick */
    tick = HAL_GetTick();
    while (1)
    {
        if ((HAL_GetTick() - tick) >= 100U)
        {
            tick = HAL_GetTick();
            HAL_GPIO_TogglePin(LED_R_GPIO_Port, LED_R_Pin);   /* Toggle = 翻转电平 */
        }
    }
}

/* ---- 舵机动作脚本：每 10ms 调用一次 ------------------------------------------
 * 执行流程：
 *   1. 取出脚本当前这一行，把两个目标角度交给舵机模块（舵机模块自己负责慢慢走过去）
 *   2. 如果舵机还在路上 → 更新"到位时刻"（这样到位后才开始计停留时间）然后返回
 *   3. 如果已经到位但停留时间还没够 → 返回，继续等
 *   4. 停留时间也够了 → 跳到下一行。最后一行走完：循环的脚本回到第一行，不循环的就把 script 设为 NULL 表示"播完了" */
static void servo_script_task(uint32_t now)
{
    const servo_step_t *step;

    if (script == NULL)
    {
        return;                                             /* 非循环脚本已播完，舵机保持不动 */
    }
    step = &script[script_idx];                              /* 指向脚本当前这一行 */

    /* 只设目标，不直接动舵机。每 10ms 重复设同一个目标没有副作用 */
    (void)servo_set_angle(SERVO_YAW, step->yaw);
    (void)servo_set_angle(SERVO_PITCH, step->pitch);

    if (servo_at_target() == 0U)
    {
        script_tick = now;                                  /* 还在走，到位后才开始算停留时间 */
        return;
    }
    if ((uint32_t)(now - script_tick) < step->hold_ms)
    {
        return;                                             /* 停留时间未到 */
    }

    /* 这一行执行完了，准备下一行 */
    script_idx++;
    script_tick = now;
    if (script_idx >= script_len)
    {
        if (script_loop != 0U)
        {
            script_idx = 0U;                                /* 循环脚本：回到第一行 */
        }
        else
        {
            script = NULL;                                  /* 播完，停在最后一步的角度 */
        }
    }
}

/* ---- 传感器任务：每 20ms 调用一次 ------------------------------------------------
 * 100Hz 采样意味着每 10ms 产生一组数据，我们每 20ms 来取一次，每次取到约 2 组。
 * 用 FIFO 的好处：就算某次主循环稍微晚了，数据也存在传感器里，下次一起取走，不会丢。 */
static void sensor_task(void)
{
    /* 用 static 把数组放到全局区而不是栈上：16 组 × 8 字节，放栈上会占用宝贵的主栈空间 */
    static max30102_sample_t samples[MAX30102_MAX_READ_NUM];
    uint8_t num = 0U;
    uint8_t i;
    HAL_StatusTypeDef status;

    status = max30102_read(samples, MAX30102_MAX_READ_NUM, &num);
    if (status != HAL_OK)
    {
        /* 读失败先计数，连续失败约 1 秒就认为传感器掉线，自动切到状态4 失败。
         * 单次失败可能只是偶发干扰，所以不立刻报错，避免误报 */
        if (sensor_err_cnt < SENSOR_ERR_LIMIT)
        {
            sensor_err_cnt++;
        }
        if (sensor_err_cnt >= SENSOR_ERR_LIMIT)
        {
            state = ST_FAIL;
            auto_next = APP_AUTO_NEXT_NONE;
        }
        return;                                             /* 读失败时 samples 里是垃圾，不能往下用 */
    }

    sensor_err_cnt = 0U;                                    /* 读成功：失败计数清零 */
    if (num == 0U)
    {
        return;                                             /* FIFO 暂时为空：正常情况，不算错误 */
    }

    /* 按时间顺序把每个采样点交给算法。算法要求顺序不能乱，FIFO 读出来天然就是时间顺序 */
    for (i = 0U; i < num; i++)
    {
        algo_push(&samples[i]);
    }

    /* 按固定格式打印最后一组原始值，方便在串口助手里观察手指按下/拿开时的变化。
     * %lu 对应 unsigned long，所以要先做类型转换 (unsigned long) */
    printf("R:%lu,I:%lu\r\n", (unsigned long)samples[num - 1U].red, (unsigned long)samples[num - 1U].ir);
}

/* ---- 测量状态的自动判定 ----------------------------------------------------------
 * 这个函数解决的问题是：谁来决定"正常/异常/失败"？
 *   以前：人发串口命令 2、3、4 来手动切换
 *   现在：程序自己根据算法结果切换，流程是 测量(1) → 正常(2)/异常(3)/失败(4) → 自动回待机(0)
 *
 * 两种情况分开处理：
 *   A. 当前正在测量：看算法有没有给出有效结果，或者是否已经超时
 *   B. 已经自动切到结果状态：保持一段时间后回待机；如果用户中途手动切走，就取消自动流程 */
static void measure_task(uint8_t cur_state, uint32_t now)
{
    const algo_result_t *res;
    uint8_t normal;

    if (cur_state == ST_MEASURE)
    {
        res = algo_get_result();                            /* 拿到算法结果（不复制，只拿地址） */
        if ((res->hr_valid != 0U) && (res->spo2_valid != 0U))
        {
            /* 心率和血氧都有效：三项都在范围内才算正常，任何一项越界都是异常 */
            normal = ((res->spo2 >= APP_SPO2_NORMAL_MIN) &&
                      (res->hr >= APP_HR_NORMAL_MIN) && (res->hr <= APP_HR_NORMAL_MAX)) ? 1U : 0U;
            printf("RESULT: HR=%u bpm, SpO2=%u %%, %s\r\n",
                   (unsigned int)res->hr, (unsigned int)res->spo2, (normal != 0U) ? "NORMAL" : "ABNORMAL");
            /* %% 在 printf 里表示打印一个 % 符号（单个 % 会被当成格式符） */
            auto_next = (normal != 0U) ? ST_NORMAL : ST_ABNORMAL;   /* 记住"自动切到了哪" */
            state = auto_next;                                          /* 真正切换状态 */
        }
        else if ((now - measure_tick) >= APP_MEASURE_TIMEOUT_MS)
        {
            /* 15 秒都没有有效结果（没手指、手指动、信号太差）：判为失败 */
            printf("RESULT: no valid signal, FAILED\r\n");
            auto_next = ST_FAIL;
            state = ST_FAIL;
        }
    }
    else if (auto_next != APP_AUTO_NEXT_NONE)
    {
        /* 情况 B：之前是自动切过来的 */
        if (cur_state != auto_next)
        {
            auto_next = APP_AUTO_NEXT_NONE;              /* 用户手动切到别的状态，取消自动回待机 */
        }
        else if ((now - state_tick) >= APP_RESULT_HOLD_MS)
        {
            auto_next = APP_AUTO_NEXT_NONE;
            state = ST_IDLE;                            /* 结果展示够了 6 秒，回待机 */
        }
    }
}

/* ---- 指示灯 + 蜂鸣器：每个主循环调用一次 ------------------------------------------
 * 核心思路：不"翻转"灯，而是每次都根据"进入当前状态后过了多少毫秒"直接算出该亮还是该灭。
 *   好处 1：不依赖"上一次是什么状态"，任何时候算出来都是对的，不会错位
 *   好处 2：状态切换的瞬间，时间从 0 重新开始，灯自然从头闪
 * 变量 t 就是"进入当前状态后过了多少毫秒" */
static void indicator_task(uint8_t cur_state)
{
    uint32_t t = HAL_GetTick() - state_tick;
    uint8_t led_y = 0U;      /* 1 = 亮，0 = 灭。先全部设为灭，再由下面的 switch 决定点亮哪个 */
    uint8_t led_g = 0U;
    uint8_t led_r = 0U;
    uint8_t buzzer = 0U;

    switch (cur_state)
    {
    case ST_IDLE:                                          /* 状态0：黄灯 0.5s 翻转 */
        /* t / 500 得到"现在是第几个 500ms"，% 2 取余：偶数段亮、奇数段灭 */
        led_y = (uint8_t)(((t / 500U) % 2U) == 0U);
        break;

    case ST_MEASURE:                                       /* 状态1：黄灯常亮 */
        led_y = 1U;
        break;

    case ST_NORMAL:                                        /* 状态2：绿灯 亮120-灭120-亮120-灭600 循环 */
        /* 一个周期 120+120+120+600 = 960ms。t % 960 得到"在周期内的位置" */
        t %= 960U;
        /* 位置在 0~120（第一次亮）或 240~360（第二次亮）时点亮 */
        led_g = (uint8_t)((t < 120U) || ((t >= 240U) && (t < 360U)));
        break;

    case ST_ABNORMAL:                                      /* 状态3：红灯 100ms 快闪，蜂鸣器同步 */
        led_r = (uint8_t)(((t / 100U) % 2U) == 0U);
        buzzer = led_r;                                    /* 蜂鸣器跟红灯同时亮灭 */
        break;

    case ST_FAIL:                                          /* 状态4：黄灯 100ms 快闪 */
        led_y = (uint8_t)(((t / 100U) % 2U) == 0U);
        break;

    default:                                               /* 其它值：全灭 */
        break;
    }

    /* 把算好的 0/1 翻译成"输出高/低电平"。高电平点亮 / 高电平响。
     * LED_Y_GPIO_Port / LED_Y_Pin 这些名字是 CubeMX 在 gpio.h 里根据引脚标签自动生成的 */
    HAL_GPIO_WritePin(LED_Y_GPIO_Port, LED_Y_Pin, (led_y != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, (led_g != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, (led_r != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, (buzzer != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  /* ============================================================================
   * 第 8 步：上电初始化（整个程序只执行一次）
   * 走到这里时，CubeMX 生成的代码已经完成了：HAL 初始化、时钟配置、GPIO/I2C/TIM2/USART1 初始化。
   * 我们只需要让各模块"开始工作"。
   * 每一步都检查返回值：初始化阶段如果出错，绝不带病运行。
   * ==========================================================================*/

  /* 1. 舵机上电：先写好 90° 的脉宽再启动 PWM，两个舵机上电直接回中，不会乱甩 */
  if (servo_init() != HAL_OK)
  {
    Error_Handler();                     /* CubeMX 提供的错误处理：关中断后停机 */
  }

  /* 2. MAX30102 初始化：读 ID → 复位 → 配置 SpO2 模式；失败则红灯快闪并停机 */
  if (max30102_init() != HAL_OK)
  {
    sensor_fatal_loop();                 /* 这个函数不会返回 */
  }

  /* 3. 启动串口中断接收：每收到 1 字节进一次回调，回调里会自动重新挂接收。
   *    "中断"的意思是：不用主循环盯着串口，数据一到硬件就自动通知 CPU，
   *    通知后 CPU 暂停主循环，跳去执行 HAL_UART_RxCpltCallback，执行完再回来。 */
  if (HAL_UART_Receive_IT(&huart1, &rx_byte, 1U) != HAL_OK)
  {
    Error_Handler();
  }

  /* 4. 把几个定时器的"起点"对齐到当前时刻，这样三个周期任务都从现在开始计时 */
  tick_10ms = HAL_GetTick();
  tick_20ms = tick_10ms;
  tick_1000ms = tick_10ms;
  algo_reset();                          /* 算法历史清空，准备第一次测量 */
  printf("\r\nSystem ready, send 0x00~0x04 to switch state\r\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* ============================================================================
     * 第 9 步：主循环 —— 程序的心脏，开机后不停地重复执行这一段
     * 一圈只做 5 件事，全程没有任何 HAL_Delay，所以一圈只需几十微秒：
     *   ① 读一次时间和状态（拍快照）
     *   ② 状态机：如果刚切换了状态，做一次"进入动作"
     *   ③ 到 10ms 了？ → 舵机缓动 + 执行动作脚本
     *   ④ 到 20ms 了？ → 读传感器
     *      再做一次测量自动判定
     *   ⑤ 到 1000ms 了？ → 打印心率血氧；最后刷新灯和蜂鸣器
     * ==========================================================================*/

    /* ① 拍快照。
     *    HAL_GetTick() 返回开机以来的毫秒数。
     *    只读一次 state 存到 cur_state：串口中断随时可能改 state，
     *    如果这一圈里有的地方读到旧值、有的读到新值，逻辑就会错乱。统一用同一个值最安全 */
    uint32_t now = HAL_GetTick();
    uint8_t cur_state = state;

    /* ② 状态机：只在状态刚切换时执行一次"进入动作" ------------------------------ */
    if (cur_state != state_last)
    {
      state_last = cur_state;                 /* 记住已经进入过这个状态 */
      state_tick = now;                       /* 进入时刻：灯的闪烁时间从此刻算起 */
      script_tick = now;
      script_idx = 0U;                        /* 脚本从第一行开始 */
      script_loop = 0U;
      printf("STATE=%u\r\n", (unsigned int)cur_state);   /* 串口提示当前状态，方便调试 */

      switch (cur_state)
      {
      case ST_IDLE:                                      /* 状态0 待机：慢速缓动，脚本循环 */
        script = script_idle;
        script_len = (uint8_t)ARRAY_LEN(script_idle);
        script_loop = 1U;
        servo_set_speed(SERVO_SPEED_SLOW);               /* 慢速：1 秒走 25°，扫起来平稳 */
        break;

      case ST_MEASURE:                                   /* 状态1 测量：最快回中并保持，开始一次新测量 */
        script = script_measure;
        script_len = (uint8_t)ARRAY_LEN(script_measure);
        servo_set_speed(SERVO_SPEED_FAST);               /* 快速：尽快回中，减少等待 */
        measure_tick = now;                              /* 开始计测量超时 */
        algo_reset();                                    /* 清空上一次的算法历史，重新收集 */
        break;

      case ST_NORMAL:                                    /* 状态2 正常：点头一次 */
        script = script_normal;
        script_len = (uint8_t)ARRAY_LEN(script_normal);
        servo_set_speed(SERVO_SPEED_FAST);
        break;

      case ST_ABNORMAL:                                  /* 状态3 异常：快速摆动后停下 */
        script = script_abnormal;
        script_len = (uint8_t)ARRAY_LEN(script_abnormal);
        servo_set_speed(SERVO_SPEED_FAST);
        break;

      case ST_FAIL:                                      /* 状态4 失败：低头保持后回中 */
        script = script_fail;
        script_len = (uint8_t)ARRAY_LEN(script_fail);
        servo_set_speed(SERVO_SPEED_FAST);
        break;

      default:                                           /* 不认识的状态：舵机回中 */
        script = script_measure;
        script_len = (uint8_t)ARRAY_LEN(script_measure);
        servo_set_speed(SERVO_SPEED_FAST);
        break;
      }
    }

    /* ③ 10ms 任务：舵机缓动 + 动作脚本。
     *    判断方法："现在 - 上次执行时刻 >= 10" 就是到点了。执行后把"上次执行时刻"更新为现在。
     *    (uint32_t) 的强制转换是为了保证无符号数相减，这样即使计时器溢出回绕也不会算错 */
    if ((uint32_t)(now - tick_10ms) >= 10U)
    {
      tick_10ms = now;
      servo_task_10ms();          /* 让每个舵机朝目标走一步（最多 1°）*/
      servo_script_task(now);     /* 如果脚本当前这一步走完了，推进到下一步 */
    }

    /* ④ 20ms 任务：读传感器并打印 */
    if ((uint32_t)(now - tick_20ms) >= 20U)
    {
      tick_20ms = now;
      sensor_task();
    }

    /* 测量状态自动判定：正常 / 异常 / 失败。每个循环都查，保证结果一出来就切换 */
    measure_task(cur_state, now);

    /* ⑤ 1000ms 任务：打印一次心率血氧状态，方便观察算法是否在工作 */
    if ((uint32_t)(now - tick_1000ms) >= 1000U)
    {
      const algo_result_t *res = algo_get_result();

      tick_1000ms = now;
      printf("HR=%u bpm,SpO2=%u %%,finger=%u,hr_ok=%u,spo2_ok=%u\r\n",
             (unsigned int)res->hr, (unsigned int)res->spo2,
             (unsigned int)res->finger, (unsigned int)res->hr_valid, (unsigned int)res->spo2_valid);
    }

    /* 刷新指示灯 + 蜂鸣器。每个循环都执行，灯的变化才会及时 */
    indicator_task(cur_state);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* ============================================================================
 * 第 10 步：串口相关的三个函数
 * 前两个是"回调函数"：不是我们主动调用，而是 HAL 库在事情发生时自动调用。
 *   收到 1 字节完成 → HAL 自动调用 HAL_UART_RxCpltCallback
 *   串口出错        → HAL 自动调用 HAL_UART_ErrorCallback
 * 函数名必须和 HAL 规定的一模一样，HAL 才找得到它。
 * ==========================================================================*/

/* ---- 串口接收完成回调：每收到 1 字节自动进一次 -----------------------------------
 * 注意：这个函数运行在"中断"里，主循环此刻是暂停的。所以里面要快进快出，不做耗时的事
 * （不打印、不延时），只做最重要的一件事：把收到的字节写进 state。 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  /* 工程里可能有多个串口，它们共用这一个回调。先确认是 USART1 发来的，不是就不处理 */
  if (huart->Instance != USART1)
  {
    return;
  }

  /* 只接受 0x00~0x04 作为状态号（ST_FAIL = 4）。其它字节直接丢弃，不改状态，
   * 避免乱发的数据把系统切到不认识的状态 */
  if (rx_byte <= (uint8_t)ST_FAIL)
  {
    state = rx_byte;                      /* 写 volatile 全局状态，主循环下一轮就会处理 */
  }

  /* 必须重新挂接收。HAL 的中断接收是"一次性的"：收完这 1 字节就停止，
   * 不重新调用 HAL_UART_Receive_IT 的话，以后再发命令就收不到了。
   * 回调里重挂是安全的：此时接收已经完成，外设处于空闲状态 */
  (void)HAL_UART_Receive_IT(huart, &rx_byte, 1U);
}

/* ---- 串口出错回调（最常见是溢出 ORE：上一字节还没读走，新字节又到了）-----------------
 * HAL 出错后会自动停掉接收。必须在这里重新挂上，否则之后再也收不到命令。
 * 这是实际调试中很容易踩的坑：串口偶尔出错一次，然后命令就"失灵"了，原因就在这里。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1)
  {
    return;
  }
  (void)HAL_UART_Receive_IT(huart, &rx_byte, 1U);
}

/* ---- printf 重定向：让 printf 的输出从串口发出去 ------------------------------------
 * 原理：printf 内部每输出一个字符，都会调用 fputc(ch, f) 这个函数。
 * Keil 默认的 fputc 不知道该把字符发到哪。我们自己实现一个 fputc，把字符通过 HAL_UART_Transmit
 * 发到 USART1，printf 的内容就会出现在串口助手里。
 * Keil 需勾选 Options for Target → Target → Use MicroLIB（MicroLIB 的 printf 才调用这种写法的 fputc） */
int fputc(int ch, FILE *f)
{
  (void)f;                               /* 参数 f 用不到，用 (void) 消除"未使用参数"的编译警告 */
  /* 发送 1 个字节。ch 是 int 类型，取它的地址并强制转成字节指针；超时 0xFFFF 表示最多等这么久 */
  if (HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1U, 0xFFFFU) != HAL_OK)
  {
    return EOF;                          /* 发送失败：按 C 语言标准返回 EOF */
  }
  return ch;                             /* 成功：返回这个字符 */
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
