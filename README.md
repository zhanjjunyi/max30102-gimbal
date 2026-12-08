# MAX30102-Gimbal — STM32F103 血氧检测 + 舵机云台平台

![MCU](https://img.shields.io/badge/MCU-STM32F103C8T6-blue)
![Toolchain](https://img.shields.io/badge/toolchain-CubeMX%20%2B%20Keil%20MDK-orange)
![Status](https://img.shields.io/badge/status-research%20prototype-yellow)
![Language](https://img.shields.io/badge/language-C-green)
![License](https://img.shields.io/badge/license-MIT-green)

> **⚠️ 免责声明 —— 仅用于研究与教学原型。** 本项目**不是医疗器械**，未经临床验证，未对照参考血氧仪校准，也未通过任何监管机构（FDA、CE/MDR、NMPA 等）的认证。**不得**用于诊断、治疗、患者监护或任何影响人体健康的决策。固件输出的 SpO2 与心率值仅为工程估算，**精度未经验证、无可供声明的误差限**。作者不对超出台架实验范围的任何使用承担法律责任。详见 [医疗安全说明](#医疗安全说明)。

## 项目概述

一个可复现的台式**光电容积脉搏波（PPG）**信号采集与算法开发平台，以 **STM32F103C8T6**（Cortex-M3，64 KB Flash / 20 KB RAM）为核心。双波长光学前端（660 nm 红光 / 940 nm 红外）分时复用采样，同时由**双轴舵机云台**主动对准测量部位、调节接触压力。

本平台的亮点在于**机械与信号质量之间的闭环**：固件持续对采集到的 PPG 波形打分（灌注指数、AC 幅度、信噪比），并以该评分作为反馈，搜索能获得可用信号的探针位置。这使它成为研究光学耦合、运动伪影与接触力如何影响生理测量的试验台——而不只是一个传感器转接板。

固件使用 C 语言编写，基于 **STM32CubeMX + STM32 HAL**，用 **Keil MDK-ARM（ARMCC）** 编译。所有应用代码严格写在 CubeMX 的 `/* USER CODE BEGIN x */ ... /* USER CODE END x */` 区域之间，重新生成初始化代码不会破坏它们。

## 核心特性

### 传感
- **驱动**红光与红外 LED 分时发光，并在时隙之间采样暗相，以**抵消**环境光干扰。
- **分离**缓慢的直流基线（组织、静脉血、骨骼）与脉动的交流分量（动脉血）。
- **计算**双波长的 R 比值并映射到 SpO2；从交流峰值间隔**提取**心率。

### 信号处理
- 带通滤波（约 0.5–5 Hz，对应 30–300 bpm）与 50/60 Hz 陷波，抑制工频干扰。
- 通过信号质量门控**剔除**运动伪影，而非把被污染样本平滑成"看起来正常"的数据。
- 每个样本标记为 `VALID` / `DEGRADED` / `INVALID`，并将该标记透传给上位机与报警状态机。

### 执行（云台）
- 通过 PWM 驱动双轴舵机云台，带软件限位、速率限制与故障时的安全姿态。

### 安全与可靠性
- 可配置的报警阈值、N-of-M 确认与滞回。
- 独立的看门狗（IWDG）、传感器超时、上电自检与电源域时序。

## 系统架构

```mermaid
flowchart LR
    subgraph OPT["光学前端"]
        LED["660 nm / 940 nm LED 驱动"]
        AFE["MAX30102 光电前端"]
        LED --> AFE
    end

    subgraph CTRL["STM32F103C8T6"]
        I2C["I2C1（PB6/PB7）"]
        DSP["PPG 滤波 / R 比值 / 质量门控"]
        ALM["报警状态机"]
        PWM["TIM2 PWM（PA0/PA1）"]
        I2C --> DSP --> ALM
        DSP --> PWM
    end

    AFE -->|"I2C1"| I2C
    PWM --> SERVO["双轴舵机云台"]
    SERVO -.->|"探针位置 / 接触压力"| AFE
    ALM --> OUT["蜂鸣器 / LED / 上位机报警"]
    CTRL -->|"USART1（PA9/PA10）"| HOST["上位机：记录 + 绘图"]
```

## 硬件

### 物料清单

| 子系统 | 型号 | 说明 |
| --- | --- | --- |
| MCU | STM32F103C8T6 | LQFP-48，Cortex-M3 @ 72 MHz，HSE 8 MHz |
| PPG 前端 | MAX30102 | I2C，红光 + 红外 |
| 舵机 | 双轴舵机 ×2 | 5 V，PWM 50 Hz |
| 调试 | ST-LINK V2、USB-UART | SWD + 串口记录 |

### 电源域

| 域 | 供电对象 | 时序规则 |
| --- | --- | --- |
| `3V3_MCU` | MCU、SWD、UART | 最先上电 |
| `3V3_SENSOR` | MAX30102、**所有 I2C 上拉** | 不可在 `3V3_MCU` 关闭时单独供电 |
| `5V_SERVO` | 仅舵机电机 | 星形接地回到电源，不经过 MCU 地 |

### 引脚映射

| 功能 | 引脚 / 外设 | 说明 |
| --- | --- | --- |
| MAX30102 I2C | `I2C1`，PB6（SCL）、PB7（SDA） | 上拉接 `3V3_SENSOR` |
| 舵机 PWM | `TIM2_CH1`（PA0）、`TIM2_CH2`（PA1） | 50 Hz，软件限位 |
| 调试串口 | `USART1`，PA9（TX）、PA10（RX） | 115200 baud，8N1 |
| SWD | PA13 / PA14 | 保留用于调试 |

## 仓库结构

```
.
├── zhengti1/                 # 完整工程（MAX30102 采集 + 舵机云台联动）
│   ├── Core/Inc/             # algo.h, max30102.h, servo.h 等
│   ├── Core/Src/             # algo.c, max30102.c, servo.c 等
│   ├── Drivers/              # CMSIS + STM32F1xx HAL
│   ├── MDK-ARM/              # Keil 工程（.uvprojx）
│   └── zhengti1.ioc          # CubeMX 配置
├── maxchangshi/              # 早期采集版工程
├── GitHob/                   # 参考驱动库
└── 方案 / 清单 / 故障记录文档
```

> **约定：** 手写代码全部放在 `/* USER CODE BEGIN ... */ / /* USER CODE END ... */` 区域，不修改生成代码。

## 快速开始

### 环境要求

- STM32CubeMX（重新生成 `.ioc` 时用）
- Keil MDK-ARM（ARMCC），STM32F1xx 器件包
- ST-LINK V2
- 5 V 电源（舵机堵转电流是主要负载）

### 编译与烧录

```bash
# 1. 克隆
git clone https://github.com/zhanjjunyi/max30102-gimbal.git
cd max30102-gimbal

# 2. 用 Keil 打开 zhengti1/MDK-ARM/zhengti1.uvprojx，Rebuild

# 3. 通过 SWD 烧录（Keil Flash -> Download，或 STM32CubeProgrammer）
```

## 医疗安全说明

- 本项目没有任何临床报警，没有任何临床验证的阈值。
- SpO2 估算需对照参考设备在一段血氧饱和度范围内校准；当前代码中的映射仅为占位，**不可信**。
- LED 驱动电流、光功率与皮肤接触材料未按 IEC 60601-1 / IEC 62471 评估，请勿长时间贴肤使用。
- 任何衍生用于人体的版本，都需要完整的风险管理、验证、确认与监管审查流程。

## 已知局限

- SpO2 映射**未校准**，不做任何精度声明。
- 反射式 PPG 对压力、肤色与运动敏感，质量门控能降低但不能消除该偏差。
- 无隔离的患者连接前端，无符合医疗标准的除颤/ESD 防护。
- Cortex-M3 无 FPU，浮点滤波存在采样率上限。

## 路线图

- [ ] 对照参考血氧仪标定 R 比值查找表
- [ ] 更换屏蔽探针线缆，减少运动伪影
- [ ] 发布示波器截图与实测数据
- [ ] DMA 驱动采样与低功耗模式

## 许可证

本项目的应用代码采用 **MIT License** 授权，详见 [`LICENSE`](LICENSE)。

`Drivers/` 目录下的 STM32 HAL / CMSIS 代码版权归 STMicroelectronics 所有，遵循其各自的许可协议；`GitHob/` 目录下的 MAX30102 参考驱动遵循其原作者的许可协议。

## 致谢

STMicroelectronics 提供 CubeMX/HAL；MAX30102 参考驱动来自开源社区（见 `GitHob/` 目录）。
