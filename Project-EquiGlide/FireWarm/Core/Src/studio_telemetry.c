#include "studio_telemetry.h"

#include "motor.h"
#include "motor_control.h"
#include "port_hw.h"
#include "speed_pid.h"

#include <string.h>

/* 帧长（含 14 字节头和 2 字节 CRC）。 */
#define IMU_FRAME_SIZE        57U
#define PID_FRAME_SIZE        46U
#define MOTOR_FRAME_SIZE      36U
#define SYSTEM_FRAME_SIZE     28U
#define SYSTEM_INTERVAL_MS    200U
#define TELEMETRY_INTERVAL_MS (1000U / STUDIO_TELEMETRY_HZ)
#define TELEMETRY_MAX_BYTES   (IMU_FRAME_SIZE + PID_FRAME_SIZE + MOTOR_FRAME_SIZE + SYSTEM_FRAME_SIZE)

/* bit0 = 单电机配置。FireWarm 目前只接了左轮闭环，右轮三个字段是占位，
   置位后 Studio 会隐藏右轮通道，而不是把它们画成 0 线。 */
#define SYSTEM_FLAGS (1U << 0)

/* System_Flags 高字节放 IMU 状态码，低字节是上面的配置位。 */
#define SYSTEM_FLAGS_WITH_IMU(status) ((SYSTEM_FLAGS) | ((uint32_t)(status) << 8))

_Static_assert(STUDIO_TELEMETRY_HZ >= 20U && STUDIO_TELEMETRY_HZ <= 50U &&
                       1000U % STUDIO_TELEMETRY_HZ == 0U,
               "Select a whole-millisecond period for 20-50 Hz");
_Static_assert(sizeof(float) == 4U, "SmartCar Studio requires binary32");

static uint8_t tx[TELEMETRY_MAX_BYTES];
static uint32_t sequence;
static uint32_t last_telemetry_ms;
static uint32_t last_system_ms;

/* 待发送的 IMU 样本：主循环采到新样本就覆盖，发送批次取最新一帧。 */
static float imu_quat[4];
static float imu_accel[3];
static float imu_gyro[3];
static uint8_t imu_flags;
static uint32_t imu_sample_us;
static bool imu_pending;
static uint16_t imu_rate_hz;
static uint8_t imu_status;

static void WriteLE(uint8_t *dst, uint32_t value, unsigned int bytes)
{
    for (unsigned int i = 0; i < bytes; ++i)
    {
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
    while (length-- > 0U)
    {
        crc ^= (uint16_t)*src++ << 8;
        for (unsigned int bit = 0U; bit < 8U; ++bit)
        {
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
    PortHw_MicrosInit();
    sequence = 0U;
    last_telemetry_ms = last_system_ms = (uint32_t)PortHw_Tick();
    imu_pending = false;
    imu_flags = 0U;
    imu_sample_us = 0U;
    imu_rate_hz = 0U;
    imu_status = 0U;
    for (unsigned int i = 0U; i < 4U; ++i)
    {
        imu_quat[i] = (i == 0U) ? 1.0f : 0.0f;
    }
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        imu_accel[i] = 0.0f;
        imu_gyro[i] = 0.0f;
    }
}

void StudioTelemetry_SetImu(const float quat_wxyz[4], const float accel_g[3],
                            const float gyro_dps[3], uint8_t flags, uint32_t sample_us)
{
    for (unsigned int i = 0U; i < 4U; ++i)
    {
        imu_quat[i] = quat_wxyz[i];
    }
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        imu_accel[i] = accel_g[i];
        imu_gyro[i] = gyro_dps[i];
    }
    imu_flags = flags;
    imu_sample_us = sample_us;
    imu_pending = true;
}

void StudioTelemetry_SetImuStatus(uint16_t rate_hz, uint8_t status)
{
    imu_rate_hz = rate_hz;
    imu_status = status;
}

void StudioTelemetry_Poll(void)
{
    const uint32_t now = (uint32_t)PortHw_Tick();
    const bool telemetry_due = now - last_telemetry_ms >= TELEMETRY_INTERVAL_MS;
    const bool system_due = now - last_system_ms >= SYSTEM_INTERVAL_MS;
    if (!telemetry_due && !system_due)
    {
        return;
    }

    const float rpm = MotorControl_GetMeasuredRPM();
    const bool rpm_valid = MotorControl_HasMeasuredRPM();
    const bool imu_due = telemetry_due && imu_pending;
    if (telemetry_due)
    {
        last_telemetry_ms = now;
    }
    if (system_due)
    {
        last_system_ms = now;
    }
    const unsigned int frame_count = (telemetry_due ? 1U + rpm_valid : 0U) + imu_due + system_due;
    /* UART 中断持有缓冲区直到 HAL 报告 TX 空闲；忙时整批跳帧。 */
    if (!PortHw_UartTxIdle())
    {
        sequence += frame_count;
        return;
    }

    const uint32_t timestamp = PortHw_Micros();
    unsigned int length = 0U;

    /* type 1 IMU：姿态四元数 + 加速度 + 角速度，同一批次里最先出。 */
    if (imu_due)
    {
        uint8_t *frame = tx + length;
        frame[14] = imu_flags;
        for (unsigned int i = 0U; i < 4U; ++i)
        {
            WriteFloat(frame + 15U + 4U * i, imu_quat[i]);
        }
        for (unsigned int i = 0U; i < 3U; ++i)
        {
            WriteFloat(frame + 31U + 4U * i, imu_accel[i]);
            WriteFloat(frame + 43U + 4U * i, imu_gyro[i]);
        }
        FinishFrame(frame, 1U, IMU_FRAME_SIZE, imu_sample_us);
        length += IMU_FRAME_SIZE;
        imu_pending = false;
    }

    /* type 2 PID：在线调参页的目标/实际/误差/P/I/D/输出。 */
    if (telemetry_due)
    {
        SpeedPID_Sample pid = {.target = MotorControl_GetActiveTarget(), .actual = rpm};
        const bool pid_valid = SpeedPID_GetSample(&pid);
        uint8_t *frame = tx + length;
        frame[14] = 0U;
        frame[15] = pid_valid ? 0x7FU : (rpm_valid ? 0x03U : 0x01U);
        const float fields[] = {pid.target, pid.actual, pid.error, pid.p, pid.i, pid.d, pid.output};
        for (unsigned int i = 0; i < sizeof fields / sizeof fields[0]; ++i)
        {
            WriteFloat(frame + 16U + 4U * i, fields[i]);
        }
        FinishFrame(frame, 2U, PID_FRAME_SIZE, timestamp);
        length += PID_FRAME_SIZE;
    }

    /* type 3 电机：速度、占空比、编码器计数。 */
    if (telemetry_due && rpm_valid)
    {
        uint8_t *frame = tx + length;
        WriteFloat(frame + 14, rpm);
        WriteFloat(frame + 18, 0.0f);
        WriteLE(frame + 22, (uint16_t)(Motor_GetSpeed(MOTOR_LEFT) * 10), 2U);
        WriteLE(frame + 24, 0U, 2U);
        WriteLE(frame + 26, (uint32_t)MotorControl_GetEncoderCount(), 4U);
        WriteLE(frame + 30, 0U, 4U);
        FinishFrame(frame, 3U, MOTOR_FRAME_SIZE, timestamp);
        length += MOTOR_FRAME_SIZE;
    }
    if (system_due)
    {
        uint8_t *frame = tx + length;
        WriteLE(frame + 14, now, 4U);
        WriteLE(frame + 18, imu_rate_hz, 2U);
        WriteLE(frame + 20, STUDIO_TELEMETRY_HZ, 2U);
        WriteLE(frame + 22, SYSTEM_FLAGS_WITH_IMU(imu_status), 4U);
        FinishFrame(frame, 4U, SYSTEM_FRAME_SIZE, timestamp);
        length += SYSTEM_FRAME_SIZE;
    }
    (void)PortHw_UartSend(tx, (uint16_t)length);
}