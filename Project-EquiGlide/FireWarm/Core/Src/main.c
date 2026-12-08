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
#include "gpio.h"
#include "dma.h"
#include "adc.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_def.h"
#include "stm32f4xx_hal_tim.h"
#include "stm32f4xx_hal_uart.h"
#include "tim.h"
#include "i2c.h"
#include "spi.h"
#include "usart.h"
#include <stdint.h>
#include <sys/types.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <math.h>
#include "mpu6050.h"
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

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
    MX_DMA_Init();
    MX_ADC1_Init();
    MX_TIM2_Init();
    MX_TIM3_Init();
    MX_TIM4_Init();
    MX_TIM10_Init();
    MX_I2C1_Init();
    MX_I2C3_Init();
    MX_SPI2_Init();
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();
    /* USER CODE BEGIN 2 */

    // 左电机
    if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK)
    {
        Error_Handler();
    }

    // 右电机
    if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK)
    {
        Error_Handler();
    }

    // 记录初始读数
    uint32_t prevL = __HAL_TIM_GET_COUNTER(&htim2);
    uint16_t prevR = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);

    uint8_t who = 0;
    HAL_StatusTypeDef status = MPU6050_ReadWhoAmI(&who);

    char msg[48];
    int len = snprintf(msg, sizeof(msg), "I2C status=%d WHO_AM_I=0x%02X\r\n", (int)status, (unsigned int)who);
    if (len > 0 && len < (int)sizeof(msg))
    {
        HAL_UART_Transmit(&huart1, (uint8_t *)msg, (uint16_t)len, 100);
    }

    HAL_StatusTypeDef imuReady = HAL_ERROR;
    if (status == HAL_OK && who == 0x70)
    {
        imuReady = IMU_Wake();
        HAL_Delay(100);
    }

    int32_t gy_sum = 0;
    int gy_count = 0;
    int gyro_y_bias = 0;

    if (imuReady == HAL_OK)
    {
        uint8_t gyro_cfg = 0;
        HAL_StatusTypeDef cfg_status = HAL_I2C_Mem_Read(&hi2c1, 0x68U << 1, 0x1BU, I2C_MEMADD_SIZE_8BIT, &gyro_cfg, 1, 100);

        int cfg_len = snprintf(msg, sizeof(msg), "GYRO status=%d CFG=0x%02X\r\n", (int)cfg_status, (unsigned int)gyro_cfg);
        if (cfg_len > 0 && cfg_len < (int)sizeof(msg))
            HAL_UART_Transmit(&huart1, (uint8_t *)msg, (uint16_t)cfg_len, 100);

        IMU_Raw sample;
        for (int i = 0; i < 120 && gy_count < 100; ++i)
        {
            if (IMU_ReadRaw(&sample) == HAL_OK)
            {
                gy_sum += sample.gy;
                ++gy_count;
            }
            HAL_Delay(10);
        }

        if (gy_count == 100)
            gyro_y_bias = (int)(gy_sum / gy_count);

        int len = snprintf(msg, sizeof(msg), "Gy bias=%d, samples=%d\r\n", gyro_y_bias, gy_count);
        if (len > 0 && len < (int)sizeof(msg))
            HAL_UART_Transmit(&huart1, (uint8_t *)msg, (uint16_t)len, 100);
    }

    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        IMU_Raw raw;
        char line[96];
        int n;

        if (imuReady == HAL_OK && IMU_ReadRaw(&raw) == HAL_OK)
        {
            float pitch_acc = atan2f(-(float)raw.ax, (float)raw.az) * 57.29578f;
            int gy_corrected = (int)raw.gy - gyro_y_bias;
            float pitch_rate_dps = (float)gy_corrected / 131.0f;
            int rate_x10 = (int)(pitch_rate_dps * 10.0f);
            n = snprintf(line, sizeof(line), "Pitch=%d deg, Rate_x10=%d\r\n", (int)pitch_acc, rate_x10);
        }
        else
        {
            n = snprintf(line, sizeof(line), "IMU read failed\r\n");
        }

        if (n > 0 && n < (int)sizeof(line))
        {
            HAL_UART_Transmit(&huart1, (uint8_t *)line, (uint16_t)n, 100);
        }
        HAL_Delay(100);
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
}
/* USER CODE END 3 */

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /** Configure the main internal regulator output voltage
  */
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

    /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
  */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
    {
        Error_Handler();
    }
}

/* USER CODE BEGIN 4 */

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