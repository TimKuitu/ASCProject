#include "encoder.h"

#include "tim.h"

typedef struct
{
    uint32_t previous;
    int64_t count;
    bool invalid;
} EncoderState;

static EncoderState state[ENCODER_COUNT];

static TIM_HandleTypeDef *HandleOf(EncoderId id)
{
    return id == ENCODER_LEFT ? &htim2 : &htim3;
}

/* TIM2 是 32 位计数器，TIM3 是 16 位；差值的符号判断必须按位宽做，
   否则 16 位回绕会被当成一个大正数。返回 0xFFFFFFFF 表示半量程歧义。 */
static uint32_t DifferenceOf(EncoderId id, uint32_t current)
{
    const uint32_t previous = state[id].previous;
    state[id].previous = current;
    if (id == ENCODER_LEFT)
    {
        return current - previous;
    }
    return (uint16_t)((uint16_t)current - (uint16_t)previous);
}

static uint32_t HalfRangeOf(EncoderId id)
{
    return id == ENCODER_LEFT ? 0x80000000U : 0x8000U;
}

static int8_t SignOf(EncoderId id)
{
    return id == ENCODER_LEFT ? ENCODER_L_SIGN : ENCODER_R_SIGN;
}

HAL_StatusTypeDef Encoder_Init(void)
{
    for (unsigned int i = 0U; i < ENCODER_COUNT; ++i)
    {
        state[i].previous = 0U;
        state[i].count = 0;
        state[i].invalid = false;
    }

    __HAL_TIM_SET_COUNTER(&htim2, 0U);
    __HAL_TIM_SET_COUNTER(&htim3, 0U);
    if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK)
    {
        return HAL_ERROR;
    }
    if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK)
    {
        return HAL_ERROR;
    }
    return HAL_OK;
}

int64_t Encoder_GetCount(EncoderId id)
{
    if (id >= ENCODER_COUNT)
    {
        return 0;
    }
    const uint32_t current = __HAL_TIM_GET_COUNTER(HandleOf(id));
    const uint32_t difference = DifferenceOf(id, current);

    if (difference == HalfRangeOf(id))
    {
        /* 半个计数器量程的歧义，只可能是采样中断太久。 */
        state[id].invalid = true;
    }
    else if (difference < HalfRangeOf(id))
    {
        state[id].count += (int64_t)difference * SignOf(id);
    }
    else
    {
        /* 差值落在上半量程，说明是反向转过一圈回绕。 */
        const int64_t width = id == ENCODER_LEFT ? 0x100000000LL : 0x10000LL;
        state[id].count += (int64_t)(difference - width) * SignOf(id);
    }
    return state[id].count;
}

float Encoder_CalculateRPM(int64_t delta_count, uint32_t elapsed_ms)
{
    if (elapsed_ms == 0U)
    {
        return 0.0f;
    }
    const float dt_seconds = (float)elapsed_ms / 1000.0f;
    return (float)delta_count * 60.0f / (ENCODER_CPR * dt_seconds);
}

bool Encoder_TakeInvalidTransition(EncoderId id)
{
    if (id >= ENCODER_COUNT)
    {
        return false;
    }
    const bool invalid = state[id].invalid;
    state[id].invalid = false;
    return invalid;
}
