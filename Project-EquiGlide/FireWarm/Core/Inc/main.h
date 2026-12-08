/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

#define BEEP_Pin GPIO_PIN_0
#define BEEP_GPIO_Port GPIOA
#define TRACK_6_Pin GPIO_PIN_1
#define TRACK_6_GPIO_Port GPIOA
#define CH340_RX_Pin GPIO_PIN_10
#define CH340_RX_GPIO_Port GPIOA
#define ENC_L_A_Pin GPIO_PIN_15
#define ENC_L_A_GPIO_Port GPIOA
#define BT_TX_Pin GPIO_PIN_2
#define BT_TX_GPIO_Port GPIOA
#define BT_RX_Pin GPIO_PIN_3
#define BT_RX_GPIO_Port GPIOA
#define AIN1_Pin GPIO_PIN_4
#define AIN1_GPIO_Port GPIOA
#define AIN2_Pin GPIO_PIN_5
#define AIN2_GPIO_Port GPIOA
#define BIN1_Pin GPIO_PIN_6
#define BIN1_GPIO_Port GPIOA
#define BIN2_Pin GPIO_PIN_7
#define BIN2_GPIO_Port GPIOA
#define OLED_SCL_Pin GPIO_PIN_8
#define OLED_SCL_GPIO_Port GPIOA
#define CH340_TX_Pin GPIO_PIN_9
#define CH340_TX_GPIO_Port GPIOA
#define ADC_BAT_Pin GPIO_PIN_0
#define ADC_BAT_GPIO_Port GPIOB
#define TRACK_7_Pin GPIO_PIN_1
#define TRACK_7_GPIO_Port GPIOB
#define MOTOR_STBY_Pin GPIO_PIN_10
#define MOTOR_STBY_GPIO_Port GPIOB
#define FLASH_CS_Pin GPIO_PIN_12
#define FLASH_CS_GPIO_Port GPIOB
#define FLASH_SCK_Pin GPIO_PIN_13
#define FLASH_SCK_GPIO_Port GPIOB
#define FLASH_MISO_Pin GPIO_PIN_14
#define FLASH_MISO_GPIO_Port GPIOB
#define FLASH_MOSI_Pin GPIO_PIN_15
#define FLASH_MOSI_GPIO_Port GPIOB
#define ENC_L_B_Pin GPIO_PIN_3
#define ENC_L_B_GPIO_Port GPIOB
#define ENC_R_A_Pin GPIO_PIN_4
#define ENC_R_A_GPIO_Port GPIOB
#define ENC_R_B_Pin GPIO_PIN_5
#define ENC_R_B_GPIO_Port GPIOB
#define IMU_SCL_Pin GPIO_PIN_6
#define IMU_SCL_GPIO_Port GPIOB
#define IMU_SDA_Pin GPIO_PIN_7
#define IMU_SDA_GPIO_Port GPIOB
#define PWM_L_Pin GPIO_PIN_8
#define PWM_L_GPIO_Port GPIOB
#define PWM_R_Pin GPIO_PIN_9
#define PWM_R_GPIO_Port GPIOB
#define TRACK_0_Pin GPIO_PIN_0
#define TRACK_0_GPIO_Port GPIOC
#define TRACK_1_Pin GPIO_PIN_1
#define TRACK_1_GPIO_Port GPIOC
#define KEY_1_Pin GPIO_PIN_10
#define KEY_1_GPIO_Port GPIOC
#define KEY_2_Pin GPIO_PIN_11
#define KEY_2_GPIO_Port GPIOC
#define KEY_3_Pin GPIO_PIN_12
#define KEY_3_GPIO_Port GPIOC
#define KEY_4_Pin GPIO_PIN_13
#define KEY_4_GPIO_Port GPIOC
#define TRACK_2_Pin GPIO_PIN_2
#define TRACK_2_GPIO_Port GPIOC
#define TRACK_3_Pin GPIO_PIN_3
#define TRACK_3_GPIO_Port GPIOC
#define TRACK_4_Pin GPIO_PIN_4
#define TRACK_4_GPIO_Port GPIOC
#define TRACK_5_Pin GPIO_PIN_5
#define TRACK_5_GPIO_Port GPIOC
#define TRACK_IR_Pin GPIO_PIN_8
#define TRACK_IR_GPIO_Port GPIOC
#define OLED_SDA_Pin GPIO_PIN_9
#define OLED_SDA_GPIO_Port GPIOC
#define LED_TIP_Pin GPIO_PIN_2
#define LED_TIP_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
