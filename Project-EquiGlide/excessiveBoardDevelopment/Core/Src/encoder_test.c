#include "encoder_test.h"
#include "encoder.h"
#include "motor.h"
#include "motor_control.h"
#include "speed_pid.h"
#include "usart.h"
#include <stdio.h>

#define REPORT_INTERVAL_MS 100U
#define LED_STARTUP_INTERVAL_MS 200U
#define LED_HEARTBEAT_INTERVAL_MS 500U
#define LED_STARTUP_PHASES 6U
#define INT64_TEXT_SIZE 21U
#define FIXED_TEXT_SIZE (INT64_TEXT_SIZE + 1U)

#if !STUDIO_TELEMETRY && ENCODER_TEST_VOFA_OUTPUT
#define ENCODER_TEST_VOFA_FRAME 1
#else
#define ENCODER_TEST_VOFA_FRAME 0
#endif

#if ENCODER_TEST_VOFA_FRAME
static uint32_t last_report_ms;
static int64_t last_report_count;
#endif
static uint32_t last_led_ms;
static uint8_t startup_phases_left;

static void PollStatusLed(uint32_t now);
#if ENCODER_TEST_VOFA_FRAME
static HAL_StatusTypeDef VOFA_SendData(int16_t pwm, int64_t delta, uint32_t elapsed);
static char *FormatInteger(char *end, int64_t value);
static const char *FormatHundredths(char text[FIXED_TEXT_SIZE], float value);

#endif

void EncoderTest_Init(void)
{
    last_led_ms = HAL_GetTick();
#if ENCODER_TEST_VOFA_FRAME
    last_report_ms = last_led_ms;
    last_report_count = 0;
#endif
    startup_phases_left = LED_STARTUP_PHASES;
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, STATUS_LED_ACTIVE_LOW ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void EncoderTest_Poll(int64_t count)
{
    const uint32_t now = HAL_GetTick();
    PollStatusLed(now);
#if ENCODER_TEST_VOFA_FRAME
    const uint32_t elapsed = now - last_report_ms;
    if (elapsed >= REPORT_INTERVAL_MS) {
        const int64_t delta = count - last_report_count;
        last_report_ms = now;
        last_report_count = count;
        /* 若发送仍忙，跳过本帧，按原周期继续采样。 */
        (void)VOFA_SendData(Motor_GetSpeed(), delta, elapsed);
    }
#else
    (void)count;
#endif
}

static void PollStatusLed(uint32_t now)
{
    const uint32_t interval = startup_phases_left > 0U
        ? LED_STARTUP_INTERVAL_MS : LED_HEARTBEAT_INTERVAL_MS;
    if (now - last_led_ms < interval) {
        return;
    }
    last_led_ms = now;

    if (startup_phases_left > 0U) {
        --startup_phases_left;
        if (startup_phases_left == 0U) {
            return;  /* Third off interval has finished. Start the heartbeat timer. */
        }
    }
    HAL_GPIO_TogglePin(GPIOD, GPIO_PIN_14);
}

#if ENCODER_TEST_VOFA_FRAME
static HAL_StatusTypeDef VOFA_SendData(int16_t pwm, int64_t delta, uint32_t elapsed)
{
    static char tx_frame[128];

    /* HAL 在发送完成中断中恢复 gState，再调用 TxCpltCallback。
       只有发送状态就绪后才复用缓冲区，格式化全部在主循环中执行。 */
    if (huart1.gState != HAL_UART_STATE_READY) {
        return HAL_BUSY;
    }

    const int64_t cps = delta * 1000 / elapsed;
    char delta_text[INT64_TEXT_SIZE];
    char cps_text[INT64_TEXT_SIZE];
    char rpm_text[FIXED_TEXT_SIZE];
    char target_text[FIXED_TEXT_SIZE];
    char pid_text[FIXED_TEXT_SIZE];

    /* 原有四通道顺序不变。追加斜坡目标及电机约束前的 PID 输出。 */
    const int length = snprintf(tx_frame, sizeof tx_frame, "%d.0,%s,%s.0,%s,%s,%s\n",
        (int)pwm, FormatHundredths(rpm_text, Encoder_CalculateRPM(delta, elapsed)),
        FormatInteger(cps_text + sizeof cps_text, cps),
        FormatInteger(delta_text + sizeof delta_text, delta),
        FormatHundredths(target_text, MotorControl_GetActiveTarget()),
        FormatHundredths(pid_text, SpeedPID_GetOutput()));
    if (length <= 0 || (size_t)length >= sizeof tx_frame) {
        return HAL_ERROR;
    }
    return HAL_UART_Transmit_IT(&huart1, (const uint8_t *)tx_frame, (uint16_t)length);
}

static char *FormatInteger(char *end, int64_t value)
{
    /* The project's newlib-nano printf supports strings but not 64-bit %lld. */
    uint64_t magnitude = value < 0 ? UINT64_C(0) - (uint64_t)value : (uint64_t)value;
    *--end = '\0';
    do {
        *--end = (char)('0' + magnitude % 10U);
        magnitude /= 10U;
    } while (magnitude != 0U);
    if (value < 0) {
        *--end = '-';
    }
    return end;
}

static const char *FormatHundredths(char text[FIXED_TEXT_SIZE], float value)
{
    /* 以整数输出两位小数，避免依赖 newlib-nano 的 %f 支持。 */
    const float scaled = value * 100.0f;
    const int64_t rounded = (int64_t)(scaled + (scaled < 0.0f ? -0.5f : 0.5f));
    const uint64_t magnitude = rounded < 0 ? UINT64_C(0) - (uint64_t)rounded : (uint64_t)rounded;
    char *fraction = text + FIXED_TEXT_SIZE - 3U;
    fraction[0] = (char)('0' + magnitude / 10U % 10U);
    fraction[1] = (char)('0' + magnitude % 10U);
    fraction[2] = '\0';
    char *whole = FormatInteger(fraction, (int64_t)(magnitude / 100U));
    fraction[-1] = '.';
    if (rounded < 0) {
        *--whole = '-';
    }
    return whole;
}

#endif
