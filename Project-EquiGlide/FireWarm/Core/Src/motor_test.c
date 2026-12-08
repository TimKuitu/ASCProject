#include "motor_test.h"
#include "main.h"
#include "tim.h"
#include "usart.h"

#define TEST_DUTY_PERCENT 15U
#define TEST_DURATION_MS 400U

void MotorTest_Init(void)
{
    // 上电先禁用驱动，两路 PWM 都从 0 开始。
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0U);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0U);

    if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4) != HAL_OK)
    {
        Error_Handler();
    }
}

void MotorTest_Poll(void)
{
    uint8_t cmd;
    if (HAL_UART_Receive(&huart1, &cmd, 1U, 10U) != HAL_OK ||
        (cmd != 't' && cmd != 'r'))
    {
        return;  // 没收到有效命令，不驱动电机。
    }

    uint32_t channel;
    if (cmd == 't')
    {
        // 左轮：PB8 输出 PWM，AIN1=1，AIN2=0。
        channel = TIM_CHANNEL_3;
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
    }
    else
    {
        // 右轮：PB9 输出 PWM，保留已经验证的 BIN1=0、BIN2=1。
        channel = TIM_CHANNEL_4;
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_SET);
    }

    uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim4) + 1U;
    __HAL_TIM_SET_COMPARE(&htim4, channel, period * TEST_DUTY_PERCENT / 100U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);

    HAL_Delay(TEST_DURATION_MS);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim4, channel, 0U);
}