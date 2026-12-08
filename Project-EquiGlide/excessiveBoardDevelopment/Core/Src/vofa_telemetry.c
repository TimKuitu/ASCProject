#include "vofa_telemetry.h"

#include "fixed_format.h"
#include "imu.h"
#include "main.h"
#include "motor_control.h"
#include "serial_port.h"
#include "speed_pid.h"

#if VOFA_TELEMETRY && STUDIO_TELEMETRY
#error "STUDIO_TELEMETRY 与 VOFA_TELEMETRY 不能同时开启（同一串口两套帧会冲突）"
#endif

#if VOFA_TELEMETRY

#define VOFA_INTERVAL_MS (1000U / VOFA_TELEMETRY_HZ)
#define VOFA_FRAME_CAPACITY 192U
#define VOFA_DECIMALS 2U

_Static_assert(VOFA_TELEMETRY_HZ >= 20U && VOFA_TELEMETRY_HZ <= 50U &&
                       (1000U % VOFA_TELEMETRY_HZ) == 0U,
               "VOFA 输出频率需为 20~50 Hz 且整除 1000");

static uint32_t last_send_ms;

static size_t AppendValue(char* dst, size_t capacity, size_t length, float value, bool last) {
    const int written = FixedFormat(dst + length, capacity - length, value, VOFA_DECIMALS);
    if (written > 0) {
        length += (size_t)written;
    }
    if (length < capacity) {
        dst[length++] = last ? '\n' : ',';
    }
    return length;
}

void VofaTelemetry_Init(void) {
    last_send_ms = HAL_GetTick();
}

void VofaTelemetry_Poll(void) {
    const uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_send_ms) < VOFA_INTERVAL_MS) {
        return;
    }
    last_send_ms = now;

    float actual_rpm = 0.0f;
    const bool rpm_valid = MotorControl_GetMeasuredRPM(&actual_rpm);
    Imu_Snapshot imu = {0};
    (void)Imu_GetSnapshot(&imu);

    char frame[VOFA_FRAME_CAPACITY];
    size_t length = 0U;
    length = AppendValue(frame, sizeof frame, length, SpeedPID_GetTarget(), false);
    length = AppendValue(frame, sizeof frame, length, rpm_valid ? actual_rpm : 0.0f, false);
    length = AppendValue(frame, sizeof frame, length, SpeedPID_GetOutput(), false);
    for (unsigned int axis = 0U; axis < 3U; ++axis) {
        length = AppendValue(frame, sizeof frame, length, imu.accel_g[axis], false);
    }
    for (unsigned int axis = 0U; axis < 3U; ++axis) {
        length = AppendValue(frame, sizeof frame, length, imu.gyro_dps[axis], false);
    }
    length = AppendValue(frame, sizeof frame, length, imu.roll_deg, false);
    length = AppendValue(frame, sizeof frame, length, imu.pitch_deg, false);
    length = AppendValue(frame, sizeof frame, length, imu.yaw_deg, true);

    (void)Serial_WriteBytes((const uint8_t*)frame, (uint16_t)length);
}

#else

void VofaTelemetry_Init(void) {}

void VofaTelemetry_Poll(void) {}

#endif
