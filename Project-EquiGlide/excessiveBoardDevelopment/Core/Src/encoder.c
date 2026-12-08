#include "encoder.h"
#include "tim.h"

_Static_assert(ENCODER_DIRECTION_SIGN == 1 || ENCODER_DIRECTION_SIGN == -1,
               "ENCODER_DIRECTION_SIGN must be 1 or -1");

/* [previous AB][current AB]. +1 / -1 are legal single edges. 2 means
 * a diagonal jump, which requires at least two net hardware counts. */
static const int8_t transitions[4][4] = {
    { 0,  1, -1,  2},
    {-1,  0,  2,  1},
    { 1,  2,  0, -1},
    { 2, -1,  1,  0},
};

static int64_t count;
static uint16_t previous_count;
static uint16_t phase_count;
static uint8_t phase_ab;
static bool invalid_transition;
static bool mismatch_pending;
static uint16_t mismatch_count;
static uint8_t mismatch_ab;

HAL_StatusTypeDef Encoder_Init(void)
{
    if (htim2.Instance != TIM2 || HAL_TIM_Encoder_GetState(&htim2) != HAL_TIM_STATE_READY ||
        htim2.Init.Period != UINT16_MAX) {
        return HAL_ERROR;
    }

    __HAL_TIM_SET_COUNTER(&htim2, 0);
    previous_count = 0;
    phase_count = 0;
    phase_ab = Encoder_GetABState();
    count = 0;
    invalid_transition = false;
    mismatch_pending = false;
    return HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
}

uint8_t Encoder_GetABState(void)
{
    const uint32_t a = GPIOA->IDR & GPIO_PIN_0;
    const uint32_t b = GPIOB->IDR & GPIO_PIN_3;
    return (uint8_t)((a << 1) | (b >> 3));
}

int64_t Encoder_GetCount(void)
{
    const uint16_t current = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    const uint8_t ab = Encoder_GetABState();
    const uint16_t after_ab = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);

    /* TIM2 counts upwards for 00 -> 10 -> 11 -> 01 -> 00 with these inputs.
     * Subtract in the opposite order to match the table's forward sequence. */
    const uint16_t difference = (uint16_t)(previous_count - after_ab);
    previous_count = after_ab;
    if (difference == 0x8000U) {
        invalid_transition = true;  /* Ambiguous half-turn of the counter. */
    } else {
        const int32_t delta = difference < 0x8000U ? difference : (int32_t)difference - 65536;
        count += delta * ENCODER_DIRECTION_SIGN;
    }

    if (current == after_ab) {
        const uint16_t phase_delta = (uint16_t)(phase_count - current);
        const int8_t transition = transitions[phase_ab][ab];
        const bool matches = (phase_delta & 3U) == ((uint8_t)transition & 3U);
        /* Missing intermediate GPIO reads is normal if TIM2 saw the edges.
         * Confirm a mismatch on another read to allow for timer input filtering. */
        const bool confirmed = mismatch_pending && mismatch_count == current && mismatch_ab == ab;
        if (matches || confirmed) {
            phase_count = current;
            phase_ab = ab;
            invalid_transition |= !matches;
            mismatch_pending = false;
        } else {
            mismatch_count = current;
            mismatch_ab = ab;
            mismatch_pending = true;
        }
    } else {
        mismatch_pending = false;
    }
    return count;
}

float Encoder_CalculateRPM(int64_t delta_count, uint32_t elapsed_ms)
{
    if (elapsed_ms == 0U) {
        return 0.0f;
    }

    const float dt_seconds = (float)elapsed_ms / 1000.0f;
    return (float)delta_count * 60.0f / (ENCODER_CPR * dt_seconds);
}

bool Encoder_TakeInvalidTransition(void)
{
    const bool invalid = invalid_transition;
    invalid_transition = false;
    return invalid;
}
