#include "studio_telemetry.h"

#if STUDIO_TELEMETRY
#include "motor.h"
#include "motor_control.h"
#include "speed_pid.h"
#include "usart.h"

#include <string.h>

#define PID_FRAME_SIZE 46U
#define MOTOR_FRAME_SIZE 36U
#define SYSTEM_FRAME_SIZE 28U
#define SYSTEM_INTERVAL_MS 200U
#define TELEMETRY_INTERVAL_MS (1000U / STUDIO_TELEMETRY_HZ)
#define SYSTEM_SINGLE_MOTOR (1U << 0)

_Static_assert(STUDIO_TELEMETRY_HZ >= 20U && STUDIO_TELEMETRY_HZ <= 50U &&
               1000U % STUDIO_TELEMETRY_HZ == 0U,
               "Select a whole-millisecond period for 20-50 Hz");
_Static_assert(sizeof(float) == 4U, "SmartCar Studio requires binary32");

static uint8_t tx[PID_FRAME_SIZE + MOTOR_FRAME_SIZE + SYSTEM_FRAME_SIZE];
static uint32_t sequence;
static uint32_t last_telemetry_ms;
static uint32_t last_system_ms;

static void WriteLE(uint8_t *dst, uint32_t value, unsigned int bytes)
{
    for (unsigned int i = 0; i < bytes; ++i) {
        dst[i] = (uint8_t)(value >> (8U * i));
    }
}

static void WriteFloat(uint8_t *dst, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof bits);
    WriteLE(dst, bits, 4U);
}

static uint16_t CRC16(const uint8_t *src, unsigned int length)
{
    uint16_t crc = 0xFFFFU;
    while (length-- > 0U) {
        crc ^= (uint16_t)*src++ << 8;
        for (unsigned int bit = 0; bit < 8U; ++bit) {
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
        }
    }
    return crc;
}

static void FinishFrame(uint8_t *frame, uint8_t type, unsigned int size, uint32_t timestamp)
{
    frame[0] = 0xA5U;
    frame[1] = 0x5AU;
    frame[2] = 1U;
    frame[3] = type;
    WriteLE(frame + 4, size - 16U, 2U);
    WriteLE(frame + 6, sequence++, 4U);
    WriteLE(frame + 10, timestamp, 4U);
    WriteLE(frame + size - 2U, CRC16(frame + 2, size - 4U), 2U);
}

void StudioTelemetry_Init(void)
{
    /* APB1 is HCLK / 1 in SystemClock_Config. TIM5 is unused by motor control. */
    __HAL_RCC_TIM5_CLK_ENABLE();
    TIM5->PSC = HAL_RCC_GetPCLK1Freq() / 1000000U - 1U;
    TIM5->ARR = UINT32_MAX;
    TIM5->EGR = TIM_EGR_UG;
    TIM5->CR1 = TIM_CR1_CEN;
    last_telemetry_ms = last_system_ms = HAL_GetTick();
}

void StudioTelemetry_Poll(int64_t encoder_count)
{
    const uint32_t now = HAL_GetTick();
    const bool telemetry_due = now - last_telemetry_ms >= TELEMETRY_INTERVAL_MS;
    const bool system_due = now - last_system_ms >= SYSTEM_INTERVAL_MS;
    if (!telemetry_due && !system_due) {
        return;
    }
    float rpm;
    const bool rpm_valid = MotorControl_GetMeasuredRPM(&rpm);
    if (telemetry_due) {
        last_telemetry_ms = now;
    }
    if (system_due) {
        last_system_ms = now;
    }
    const unsigned int frame_count = (telemetry_due ? 1U + rpm_valid : 0U) + system_due;
    /* The UART ISR owns the buffer until HAL reports TX ready again. */
    if (huart1.gState != HAL_UART_STATE_READY) {
        sequence += frame_count;
        return;
    }

    const uint32_t timestamp = TIM5->CNT;
    unsigned int length = 0;
    if (telemetry_due) {
        SpeedPID_Sample pid = { .target = MotorControl_GetActiveTarget(), .actual = rpm };
        const bool pid_valid = SpeedPID_GetSample(&pid);
        uint8_t *frame = tx;
        frame[14] = 0U;
        frame[15] = pid_valid ? 0x7FU : (rpm_valid ? 0x03U : 0x01U);
        const float fields[] = {pid.target, pid.actual, pid.error, pid.p, pid.i, pid.d, pid.output};
        for (unsigned int i = 0; i < sizeof fields / sizeof fields[0]; ++i) {
            WriteFloat(frame + 16U + 4U * i, fields[i]);
        }
        FinishFrame(frame, 2U, PID_FRAME_SIZE, timestamp);
        length += PID_FRAME_SIZE;

        if (rpm_valid) {
            frame = tx + length;
            WriteFloat(frame + 14, rpm);
            WriteFloat(frame + 18, 0.0f);
            WriteLE(frame + 22, (uint16_t)(Motor_GetSpeed() * 10), 2U);
            WriteLE(frame + 24, 0U, 2U);
            WriteLE(frame + 26, (uint32_t)encoder_count, 4U);
            WriteLE(frame + 30, 0U, 4U);
            FinishFrame(frame, 3U, MOTOR_FRAME_SIZE, timestamp);
            length += MOTOR_FRAME_SIZE;
        }
    }
    if (system_due) {
        uint8_t *frame = tx + length;
        WriteLE(frame + 14, now, 4U);
        WriteLE(frame + 18, 0U, 2U);
        WriteLE(frame + 20, MOTOR_OPEN_LOOP_TEST ? 0U : STUDIO_TELEMETRY_HZ, 2U);
        WriteLE(frame + 22, SYSTEM_SINGLE_MOTOR, 4U);
        FinishFrame(frame, 4U, SYSTEM_FRAME_SIZE, timestamp);
        length += SYSTEM_FRAME_SIZE;
    }
    (void)HAL_UART_Transmit_IT(&huart1, tx, (uint16_t)length);
}
#endif
