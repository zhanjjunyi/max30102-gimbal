/* ============================================================================
 * 【学习导读】servo.h —— 舵机模块的"说明书"
 * ----------------------------------------------------------------------------
 * 文件位置：Core/Inc/servo.h（自定义文件，CubeMX 不会生成也不会覆盖）
 * 加入工程：Keil 里 Application/User/Core 组右键 → Add Existing Files → 选 .c 文件
 *
 * 舵机怎么控制？
 *   舵机看的是一种叫 PWM 的信号：每 20ms 一个周期，每个周期里高电平持续多久（脉宽）
 *   决定舵机转到哪个角度：0.5ms = 0°，1.5ms = 90°，2.5ms = 180°。
 *   所以"控制舵机"本质上就是"不停地给 PA0/PA1 输出合适脉宽的方波"，
 *   这件事由定时器 TIM2 的硬件自动完成，CPU 只需要改一个叫 CCR 的寄存器数字。
 * ==========================================================================*/

/* 头文件保护：防止被重复包含（详见 max30102.h 的说明） */
#ifndef __SERVO_H
#define __SERVO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"     /* 提供 uint8_t / HAL_StatusTypeDef 这些类型 */

/* ---- 舵机编号 ------------------------------------------------------------
 * 用宏给舵机起名字，代码里写 SERVO_YAW 比写 0 容易看懂。
 * SERVO_YAW   = 舵机1，TIM2_CH1，PA0
 * SERVO_PITCH = 舵机2，TIM2_CH2，PA1
 * 这两个数字同时是 servo.c 里 servo[] 数组的下标。 */
#define SERVO_YAW     0U
#define SERVO_PITCH   1U
#define SERVO_CH_NUM   2U      /* 一共有几个舵机 */

/* ---- 缓动速度 ------------------------------------------------------------
 * servo_task_10ms() 每 10ms 被调用一次。speed 表示"每 speed 个 10ms 才走 1°"：
 *   SERVO_SPEED_FAST = 1 → 每 10ms 走 1° → 1 秒走 100°
 *   SERVO_SPEED_SLOW = 4 → 每 40ms 走 1° → 1 秒走 25°（待机慢扫用）
 * 为什么不直接让舵机一步跳到目标角度？因为那会产生机械冲击（"抖动/过冲"），
 * 而且状态 1 测量时要求"双舵机完全静止"，分步走才能精确知道什么时候到位。 */
#define SERVO_SPEED_FAST   1U
#define SERVO_SPEED_SLOW   4U

/* ---- 对外提供的函数 ------------------------------------------------------
 * 调用方（main.c）的使用套路：
 *   上电：   servo_init()
 *   切状态： servo_set_speed() 选速度，servo_set_angle() 给两个舵机设目标角度
 *   每 10ms：servo_task_10ms()  让舵机朝目标走一步
 *   想知道到位没有：servo_at_target()
 */

/* 启动 PWM 并让两个舵机停在 90°，返回 HAL_OK / HAL_ERROR */
HAL_StatusTypeDef servo_init(void);

/* 设置目标角度(0~180，越界自动钳位)，舵机随后在 servo_task_10ms 里缓动过去
 * 注意：调用它只是"定目标"，舵机不会立刻动，真正的移动发生在 servo_task_10ms() */
HAL_StatusTypeDef servo_set_angle(uint8_t ch, uint8_t angle);

/* 设置缓动速度，见 SERVO_SPEED_xxx */
void servo_set_speed(uint8_t speed);

/* 两个舵机都到达目标角度返回 1，否则 0 */
uint8_t servo_at_target(void);

/* 每 10ms 调用一次：每个舵机朝目标最多走 1°，保证无抖动无过冲 */
void servo_task_10ms(void);

#ifdef __cplusplus
}
#endif

#endif /* __SERVO_H */
