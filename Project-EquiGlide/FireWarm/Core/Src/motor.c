#include "motor.h"

#include "main.h"
#include "tim.h"

#define MOTOR_PWM_FULL_SCALE 100

static int16_t commanded[MOTOR_COUNT];

/* 正转电平按开环验证结果：左轮 AIN1=1/AIN2=0，右轮 BIN1=0/BIN2=1。 */
static void SetDirectionPins(MotorId id, uint8_t forward)
{
    if (id == MOTOR_LEFT)
    {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, forward ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, forward ? GPIO_PIN_RESET : GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, forward ? GPIO_PIN_RESET : GPIO_PIN_SET);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, forward ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

static uint32_t ChannelOf(MotorId id)
{
    return id == MOTOR_LEFT ? TIM_CHANNEL_3 : TIM_CHANNEL_4;
}

static void SetCompare(MotorId id, uint32_t compare)
{
    const uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim4);
    if (compare > arr)
    {
        compare = arr;
    }
    __HAL_TIM_SET_COMPARE(&htim4, ChannelOf(id), compare);
}

/* 任一轮有指令就保持 STBY 高，全部为零时进入待机。 */
static void UpdateStandby(void)
{
    const uint8_t active = (commanded[MOTOR_LEFT] != 0) || (commanded[MOTOR_RIGHT] != 0);
    HAL_GPIO_WritePin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_Pin, active ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void EnterStandby(MotorId id)
{
    SetCompare(id, 0U);
    /* 零占空比先真正生效，再切换方向引脚。 */
    if (HAL_TIM_GenerateEvent(&htim4, TIM_EVENTSOURCE_UPDATE) != HAL_OK)
    {
        Error_Handler();
    }
    commanded[id] = 0;
    UpdateStandby();
}

void Motor_Init(void)
{
    commanded[MOTOR_LEFT] = 0;
    commanded[MOTOR_RIGHT] = 0;
    Motor_StopAll();
    if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4) != HAL_OK)
    {
        Error_Handler();
    }
}

void Motor_SetSpeed(MotorId id, int16_t percent)
{
    if (id >= MOTOR_COUNT)
    {
        return;
    }
    if (percent > MOTOR_PWM_FULL_SCALE)
    {
        percent = MOTOR_PWM_FULL_SCALE;
    }
    else if (percent < -MOTOR_PWM_FULL_SCALE)
    {
        percent = -MOTOR_PWM_FULL_SCALE;
    }
    if (percent == 0)
    {
        Motor_Stop(id);
        return;
    }

    const uint8_t forward = percent > 0;
    const int16_t previous = commanded[id];
    if (previous == 0 || (previous > 0) != (forward != 0))
    {
        /* 换向或从静止起步：先关输出、清旧 PWM，再改方向。 */
        EnterStandby(id);
        SetDirectionPins(id, forward);
    }

    const uint32_t duty = (uint32_t)(percent > 0 ? percent : -percent);
    const uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim4);
    SetCompare(id, (arr + 1U) * duty / 100U);
    commanded[id] = percent;
    UpdateStandby();
}

void Motor_Stop(MotorId id)
{
    if (id >= MOTOR_COUNT)
    {
        return;
    }
    EnterStandby(id);
    SetDirectionPins(id, 0U); /* 两路方向脚都拉低 = 滑行停止 */
}

void Motor_StopAll(void)
{
    Motor_Stop(MOTOR_LEFT);
    Motor_Stop(MOTOR_RIGHT);
}

int16_t Motor_GetSpeed(MotorId id)
{
    return id < MOTOR_COUNT ? commanded[id] : 0;
}

uint32_t Motor_GetPwmCompare(MotorId id)
{
    if (id >= MOTOR_COUNT)
    {
        return 0U;
    }
    return __HAL_TIM_GET_COMPARE(&htim4, ChannelOf(id));
}
