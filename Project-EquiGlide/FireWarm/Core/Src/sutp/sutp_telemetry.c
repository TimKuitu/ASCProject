#include "sutp/sutp_telemetry.h"

#include <string.h>

#define SUTP_SCHEMA_IMU    1u
#define SUTP_SCHEMA_PID0   2u
#define SUTP_SCHEMA_MOTOR  3u
#define SUTP_SCHEMA_SYSTEM 4u

/* 与描述 json 的 rate_hz 保持一致。字段顺序即线上顺序（规范 5.4 / 6.1）。 */
#define SUTP_RATE_IMU_HZ    25u
#define SUTP_RATE_PID_HZ    25u
#define SUTP_RATE_MOTOR_HZ  25u
#define SUTP_RATE_SYSTEM_HZ 1u

#define SUTP_PAYLOAD_IMU    64u
#define SUTP_PAYLOAD_PID    38u
#define SUTP_PAYLOAD_MOTOR  20u
#define SUTP_PAYLOAD_SYSTEM 17u

/* 各 Schema 的字段掩码：本固件每次采样都给全部字段，因此是满掩码。 */
#define SUTP_MASK_IMU    0x00003FFFu
#define SUTP_MASK_PID    0x0000007Fu
#define SUTP_MASK_MOTOR  0x00000007u
#define SUTP_MASK_SYSTEM 0x00000007u

static SutpTelemetryState state;
static uint32_t sample_seq[5];
static uint32_t next_due_ms[5];
static bool schedule_ready;

void Sutp_Telemetry_Init(void)
{
    memset(&state, 0, sizeof state);
    state.quat[0] = 1.0f;
    memset(sample_seq, 0, sizeof sample_seq);
    memset(next_due_ms, 0, sizeof next_due_ms);
    schedule_ready = false;
}

SutpTelemetryState *Sutp_Telemetry_State(void)
{
    return &state;
}

uint32_t Sutp_Telemetry_SampleSeq(uint16_t schema_id)
{
    return (schema_id >= 1U && schema_id <= 4U) ? sample_seq[schema_id] : 0U;
}

static void PutU16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value);
    dst[1] = (uint8_t)(value >> 8);
}

static void PutU32(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value);
    dst[1] = (uint8_t)(value >> 8);
    dst[2] = (uint8_t)(value >> 16);
    dst[3] = (uint8_t)(value >> 24);
}

static void PutF32(uint8_t *dst, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof bits);
    PutU32(dst, bits);
}

static uint16_t RateOf(uint16_t schema_id)
{
    switch (schema_id)
    {
    case SUTP_SCHEMA_IMU:
        return SUTP_RATE_IMU_HZ;
    case SUTP_SCHEMA_PID0:
        return SUTP_RATE_PID_HZ;
    case SUTP_SCHEMA_MOTOR:
        return SUTP_RATE_MOTOR_HZ;
    case SUTP_SCHEMA_SYSTEM:
        return SUTP_RATE_SYSTEM_HZ;
    default:
        return 0U;
    }
}

size_t Sutp_Telemetry_Build(uint16_t schema_id, uint8_t *payload, size_t capacity)
{
    if (payload == NULL)
    {
        return 0U;
    }

    uint32_t mask = 0U;
    size_t need = 0U;
    switch (schema_id)
    {
    case SUTP_SCHEMA_IMU:
        mask = SUTP_MASK_IMU;
        need = SUTP_PAYLOAD_IMU;
        break;
    case SUTP_SCHEMA_PID0:
        mask = SUTP_MASK_PID;
        need = SUTP_PAYLOAD_PID;
        break;
    case SUTP_SCHEMA_MOTOR:
        mask = SUTP_MASK_MOTOR;
        need = SUTP_PAYLOAD_MOTOR;
        break;
    case SUTP_SCHEMA_SYSTEM:
        mask = SUTP_MASK_SYSTEM;
        need = SUTP_PAYLOAD_SYSTEM;
        break;
    default:
        return 0U;
    }
    if (capacity < need)
    {
        return 0U;
    }

    PutU16(payload + 0, schema_id);
    PutU32(payload + 2, sample_seq[schema_id]++);
    PutU32(payload + 6, mask);

    uint8_t *field = payload + SUTP_DATA_HEADER;
    switch (schema_id)
    {
    case SUTP_SCHEMA_IMU:
        for (unsigned int i = 0U; i < 4U; ++i)
        {
            PutF32(field + 4U * i, state.quat[i]);
        }
        PutF32(field + 16U, state.roll_deg);
        PutF32(field + 20U, state.pitch_deg);
        PutF32(field + 24U, state.yaw_deg);
        for (unsigned int i = 0U; i < 3U; ++i)
        {
            PutF32(field + 28U + 4U * i, state.accel[i]);
        }
        for (unsigned int i = 0U; i < 3U; ++i)
        {
            PutF32(field + 40U + 4U * i, state.gyro[i]);
        }
        PutU16(field + 52U, state.rate_hz);
        break;
    case SUTP_SCHEMA_PID0:
        PutF32(field + 0U, state.pid_target);
        PutF32(field + 4U, state.pid_actual);
        PutF32(field + 8U, state.pid_error);
        PutF32(field + 12U, state.pid_p);
        PutF32(field + 16U, state.pid_i);
        PutF32(field + 20U, state.pid_d);
        PutF32(field + 24U, state.pid_output);
        break;
    case SUTP_SCHEMA_MOTOR:
        PutF32(field + 0U, state.motor_speed_rpm);
        PutU16(field + 4U, (uint16_t)state.motor_pwm_permille);
        PutU32(field + 6U, (uint32_t)state.motor_count);
        break;
    case SUTP_SCHEMA_SYSTEM:
        PutU32(field + 0U, state.uptime_ms);
        PutU16(field + 4U, state.system_state);
        field[6] = state.fault ? 1U : 0U;
        break;
    default:
        break;
    }
    return need;
}

bool Sutp_Telemetry_Due(uint16_t schema_id, uint32_t now_ms)
{
    const uint16_t rate = RateOf(schema_id);
    if (rate == 0U || schema_id > 4U)
    {
        return false;
    }
    const uint32_t period = 1000U / rate;
    if (!schedule_ready)
    {
        /* 首次调用立即到期，随后按 period 递推。 */
        for (uint16_t id = 1U; id <= 4U; ++id)
        {
            next_due_ms[id] = now_ms;
        }
        schedule_ready = true;
    }
    if ((int32_t)(now_ms - next_due_ms[schema_id]) < 0)
    {
        return false;
    }
    /* 落后太多时重置到当前拍，避免连续补发把队列顶满。 */
    next_due_ms[schema_id] += period;
    if ((int32_t)(now_ms - next_due_ms[schema_id]) > (int32_t)(period * 4U))
    {
        next_due_ms[schema_id] = now_ms + period;
    }
    return true;
}