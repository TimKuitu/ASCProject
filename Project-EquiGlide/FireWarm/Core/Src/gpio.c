/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   This file provides code for the configuration
  *          of all used GPIO pins.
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
#include "gpio.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/** Configure pins as
        * Analog
        * Input
        * Output
        * EVENT_OUT
        * EXTI
*/
void MX_GPIO_Init(void)
{

  GPIO_InitTypeDef io = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /* Set the output latches BEFORE giving the GPIOs drive capability. */
  HAL_GPIO_WritePin(GPIOB, MOTOR_STBY_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, AIN1_Pin | AIN2_Pin | BIN1_Pin | BIN2_Pin | BEEP_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_TIP_GPIO_Port, LED_TIP_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(TRACK_IR_GPIO_Port, TRACK_IR_Pin, GPIO_PIN_SET);

  io.Mode = GPIO_MODE_OUTPUT_PP;
  io.Pull = GPIO_NOPULL;
  io.Speed = GPIO_SPEED_FREQ_LOW;
  io.Pin = MOTOR_STBY_Pin | FLASH_CS_Pin; HAL_GPIO_Init(GPIOB, &io);
  io.Pin = AIN1_Pin | AIN2_Pin | BIN1_Pin | BIN2_Pin | BEEP_Pin; HAL_GPIO_Init(GPIOA, &io);
  io.Pin = TRACK_IR_Pin; HAL_GPIO_Init(TRACK_IR_GPIO_Port, &io);
  io.Pin = LED_TIP_Pin; HAL_GPIO_Init(LED_TIP_GPIO_Port, &io);

  io.Mode = GPIO_MODE_INPUT;
  io.Pull = GPIO_PULLUP;
  io.Pin = KEY_1_Pin | KEY_2_Pin | KEY_3_Pin | KEY_4_Pin;
  HAL_GPIO_Init(GPIOC, &io);

}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */
