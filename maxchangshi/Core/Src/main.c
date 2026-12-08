/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention=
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
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "max30102_for_stm32_hal.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static max30102_t g_mx;          /* MAX30102 传感器对象 */
static uint32_t   g_last_tick;   /* 轮询计时 */
static uint32_t   g_led_tick;    /* 心跳灯计时 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* printf 重定向到 USART1（Keil 需勾选 Use MicroLIB） */
int fputc(int ch, FILE *f)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 10);
    return ch;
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
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  /* ---------- 心跳灯：先闪 3 下，证明程序活着（蓝pill核心板 LED 在 PC13，低电平亮） ---------- */
  {
    GPIO_InitTypeDef led = {0};
    led.Pin = GPIO_PIN_13;
    led.Mode = GPIO_MODE_OUTPUT_PP;
    led.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &led);
    for (int i = 0; i < 6; i++)
    {
      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
      HAL_Delay(150);
    }
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);  /* 闪完确保灯灭 */
  }

  /* ---------- MAX30102 初始化（第一版：轮询模式，不用 INT 中断） ---------- */

  /* 第 0 步：确认传感器在总线上（0x57 应答则继续，否则停死并闪不动） */
  if (HAL_I2C_IsDeviceReady(&hi2c1, MAX30102_I2C_ADDR << 1, 3, 100) != HAL_OK)
  {
    /* 找不到传感器：LED 快闪 + 每秒打印一次，跟"程序卡死"区分开 */
    while (1)
    {
      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
      HAL_Delay(100);
      printf("MAX30102 not found! check wiring...\r\n");
    }
  }
  printf("MAX30102 ready.\r\n");

  max30102_init(&g_mx, &hi2c1);
  max30102_reset(&g_mx);
  HAL_Delay(50);                                   /* 等内部复位完成 */
  max30102_clear_fifo(&g_mx);

  /* 第 1 步：工作模式与采样配置（血氧 SpO2 模式） */
  max30102_set_mode(&g_mx, max30102_spo2);         /* SpO2 模式：红光+红外 */
  max30102_set_fifo_config(&g_mx, max30102_smp_ave_4, 1, 0x0f);
  max30102_set_sampling_rate(&g_mx, max30102_sr_200);       /* 200Hz/4次平均=50样本/s */
  max30102_set_adc_resolution(&g_mx, max30102_adc_16384);   /* 最大 ADC 量程 */
  max30102_set_led_pulse_width(&g_mx, max30102_pw_17_bit);  /* 17bit 脉宽 */

  /* 第 2 步：LED 电流，先从 6mA 起步，削顶减、无波加（0~50mA） */
  max30102_set_led_current_1(&g_mx, 6.0f);
  max30102_set_led_current_2(&g_mx, 6.0f);

  printf("MAX30102 config done. Start polling...\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 心跳灯：500ms 翻一次，灯在慢闪说明主循环活着 */
    if (HAL_GetTick() - g_led_tick >= 500)
    {
      g_led_tick = HAL_GetTick();
      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    }

    /* 每 10ms 读一次 FIFO（100Hz 采样率下正好一个样本一取）。
       注意：这里不能塞 HAL_Delay 之类的阻塞操作，否则 FIFO 积压、波形跳段 */
    if (HAL_GetTick() - g_last_tick >= 10)
    {
      g_last_tick = HAL_GetTick();
      max30102_read_fifo(&g_mx);   /* 读到的每个样本会回调 max30102_plot() */
    }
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
/* 覆盖驱动里的弱定义：每个新样本都会被调到，用 FireWater 格式输出给 VOFA+ */
void max30102_plot(uint32_t ir_sample, uint32_t red_sample)
{
    printf("%u,%u\n", ir_sample, red_sample);
}

/* EXTI 回调：第一版轮询用不到；等 INT 脚焊上、切中断模式时启用 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_5)   /* INT -> PB5 */
    {
        max30102_on_interrupt(&g_mx);
    }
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
