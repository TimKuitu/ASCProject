/* FireWarm hardware configuration; no application code or motor start. */
#include "tim.h"

TIM_HandleTypeDef htim2, htim3, htim4, htim10;

static void encoder_init(TIM_HandleTypeDef *t, TIM_TypeDef *instance, uint32_t period)
{
  TIM_Encoder_InitTypeDef enc = {0};
  TIM_MasterConfigTypeDef m = {0};
  t->Instance = instance; t->Init.Prescaler = 0;
  t->Init.CounterMode = TIM_COUNTERMODE_UP; t->Init.Period = period;
  t->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  t->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  enc.EncoderMode = TIM_ENCODERMODE_TI12;
  enc.IC1Polarity = TIM_ICPOLARITY_RISING; enc.IC2Polarity = TIM_ICPOLARITY_RISING;
  enc.IC1Selection = TIM_ICSELECTION_DIRECTTI; enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  enc.IC1Prescaler = TIM_ICPSC_DIV1; enc.IC2Prescaler = TIM_ICPSC_DIV1;
  enc.IC1Filter = 3; enc.IC2Filter = 3;
  if (HAL_TIM_Encoder_Init(t, &enc) != HAL_OK) Error_Handler();
  m.MasterOutputTrigger = TIM_TRGO_RESET; m.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(t, &m) != HAL_OK) Error_Handler();
}
void MX_TIM2_Init(void) { encoder_init(&htim2, TIM2, 0xFFFFFFFFu); }
void MX_TIM3_Init(void) { encoder_init(&htim3, TIM3, 0xFFFFu); }

void MX_TIM4_Init(void)
{
  TIM_ClockConfigTypeDef clk = {0};
  TIM_MasterConfigTypeDef master = {0};
  TIM_OC_InitTypeDef pwm = {0};
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0; htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 799; htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK) Error_Handler();
  clk.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &clk) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK) Error_Handler();
  master.MasterOutputTrigger = TIM_TRGO_RESET; master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4,&master) != HAL_OK) Error_Handler();
  pwm.OCMode = TIM_OCMODE_PWM1; pwm.Pulse = 0;
  pwm.OCPolarity = TIM_OCPOLARITY_HIGH; pwm.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &pwm, TIM_CHANNEL_3) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &pwm, TIM_CHANNEL_4) != HAL_OK) Error_Handler();
  HAL_TIM_MspPostInit(&htim4);
}

void MX_TIM10_Init(void)
{
  htim10.Instance = TIM10;
  htim10.Init.Prescaler = 15; htim10.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim10.Init.Period = 4999; htim10.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim10.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim10) != HAL_OK) Error_Handler();
}

void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *t)
{
  GPIO_InitTypeDef io = {0};
  io.Mode = GPIO_MODE_AF_PP; io.Pull = GPIO_NOPULL; io.Speed = GPIO_SPEED_FREQ_LOW;
  if (t->Instance == TIM2) {
    __HAL_RCC_TIM2_CLK_ENABLE(); __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
    io.Alternate = GPIO_AF1_TIM2;
    io.Pin = ENC_L_A_Pin; HAL_GPIO_Init(ENC_L_A_GPIO_Port,&io);
    io.Pin = ENC_L_B_Pin; HAL_GPIO_Init(ENC_L_B_GPIO_Port,&io);
  } else if (t->Instance == TIM3) {
    __HAL_RCC_TIM3_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
    io.Alternate = GPIO_AF2_TIM3;
    io.Pin = ENC_R_A_Pin | ENC_R_B_Pin; HAL_GPIO_Init(GPIOB,&io);
  }
}
void HAL_TIM_Encoder_MspDeInit(TIM_HandleTypeDef *t)
{
  if (t->Instance == TIM2) {
    __HAL_RCC_TIM2_CLK_DISABLE();
    HAL_GPIO_DeInit(ENC_L_A_GPIO_Port, ENC_L_A_Pin); HAL_GPIO_DeInit(ENC_L_B_GPIO_Port, ENC_L_B_Pin);
  } else if (t->Instance == TIM3) {
    __HAL_RCC_TIM3_CLK_DISABLE(); HAL_GPIO_DeInit(GPIOB, ENC_R_A_Pin | ENC_R_B_Pin);
  }
}
void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *t)
{
  if (t->Instance == TIM4) { __HAL_RCC_TIM4_CLK_ENABLE(); }
  else if (t->Instance == TIM10) {
    __HAL_RCC_TIM10_CLK_ENABLE();
    HAL_NVIC_SetPriority(TIM1_UP_TIM10_IRQn, 6, 0); HAL_NVIC_EnableIRQ(TIM1_UP_TIM10_IRQn);
  }
}
void HAL_TIM_Base_MspDeInit(TIM_HandleTypeDef *t)
{
  if (t->Instance == TIM4) {
    __HAL_RCC_TIM4_CLK_DISABLE(); HAL_GPIO_DeInit(GPIOB, PWM_L_Pin | PWM_R_Pin);
  } else if (t->Instance == TIM10) {
    __HAL_RCC_TIM10_CLK_DISABLE(); HAL_NVIC_DisableIRQ(TIM1_UP_TIM10_IRQn);
  }
}
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *t)
{
  GPIO_InitTypeDef io = {0};
  if (t->Instance != TIM4) return;
  __HAL_RCC_GPIOB_CLK_ENABLE();
  io.Pin = PWM_L_Pin | PWM_R_Pin;
  io.Mode = GPIO_MODE_AF_PP; io.Pull = GPIO_NOPULL; io.Speed = GPIO_SPEED_FREQ_LOW;
  io.Alternate = GPIO_AF2_TIM4;
  HAL_GPIO_Init(GPIOB,&io);
}
