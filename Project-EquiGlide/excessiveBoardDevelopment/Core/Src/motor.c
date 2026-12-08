#include "motor.h"
#include "tim.h"

static int16_t commanded_speed;

static void SetDirectionPins(uint8_t direction)
{
    const uint8_t forward = direction == MOTOR_DIR_FORWARD;
    HAL_GPIO_WritePin(MOTOR_AIN1_GPIO_Port, MOTOR_AIN1_Pin, forward ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_AIN2_GPIO_Port, MOTOR_AIN2_Pin, forward ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void EnterStandby(void)
{
    HAL_GPIO_WritePin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_Pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
    /* CH1 带比较值预装载，主动产生更新事件，确保切换 AIN 前零占空比已生效。 */
    if (HAL_TIM_GenerateEvent(&htim3, TIM_EVENTSOURCE_UPDATE) != HAL_OK) {
        Error_Handler();
    }
}

void Motor_Init(void)
{
    /* MX_GPIO_Init 已配置方向和 STBY 为低，先确认待机再开启 PWM。 */
    Motor_Stop();
    if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
}

void Motor_SetSpeed(int16_t speed)
{
    if (speed > 100) {
        speed = 100;
    } else if (speed < -100) {
        speed = -100;
    }
    if (speed == 0) {
        Motor_Stop();
        return;
    }

    const uint8_t direction = speed > 0 ? MOTOR_DIR_FORWARD : MOTOR_DIR_REVERSE;
    if (commanded_speed == 0 || (commanded_speed > 0) != (speed > 0)) {
        /* 换向时先关闭驱动并清零旧 PWM，然后再修改方向。 */
        EnterStandby();
        SetDirectionPins(direction);
    }

    const uint32_t duty = (uint32_t)(speed > 0 ? speed : -speed);
    const uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim3);
    const uint32_t compare = (arr + 1U) * duty / 100U;
    /* TIM3 为 16 位，乘积可用 uint32_t 保存。满量程限制为 ARR。 */
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, compare > arr ? arr : compare);
    HAL_GPIO_WritePin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_Pin, GPIO_PIN_SET);
    commanded_speed = speed;
}

void Motor_Stop(void)
{
    /* 待机为 STBY=0。短刹车为 STBY=1、AIN1=AIN2=1。
       滑行停止为 STBY=1、AIN1=AIN2=0、PWMA=1。 */
    EnterStandby();
    HAL_GPIO_WritePin(MOTOR_AIN1_GPIO_Port, MOTOR_AIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_AIN2_GPIO_Port, MOTOR_AIN2_Pin, GPIO_PIN_RESET);
    commanded_speed = 0;
}

void Motor_SetDirection(uint8_t direction)
{
    if (direction != MOTOR_DIR_FORWARD && direction != MOTOR_DIR_REVERSE) {
        return;
    }
    if (commanded_speed == 0) {
        SetDirectionPins(direction);
        return;
    }
    const int16_t duty = commanded_speed > 0 ? commanded_speed : -commanded_speed;
    Motor_SetSpeed(direction == MOTOR_DIR_FORWARD ? duty : -duty);
}

int16_t Motor_GetSpeed(void)
{
    return commanded_speed;
}
