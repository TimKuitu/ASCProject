/* PC 端协议自测：与固件共用 Core/Src/pid_protocol.c / studio_telemetry.c /
   speed_pid.c，只替换 port_hw.h 里的六个硬件钩子。
   编译：
     gcc -std=c11 -Wall -Wextra -O2 -ICore/Inc -o /tmp/protocol_selftest.exe \
         tests/protocol_selftest.c Core/Src/{pid_protocol,speed_pid,command_line,studio_telemetry}.c -lm
*/
#include "command_line.h"
#include "motor.h"
#include "motor_control.h"
#include "pid_protocol.h"
#include "port_hw.h"
#include "speed_pid.h"
#include "studio_telemetry.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* ---- 硬件桩 ---- */

static int64_t fake_tick;
static uint8_t tx_buffer[4096];
static unsigned int tx_length;
static float fake_rpm;
static bool fake_rpm_valid;

static int16_t fake_duty;
static bool fake_faulted;

int64_t PortHw_Tick(void)
{
    return fake_tick;
}
uint32_t PortHw_UniqueSeed(void)
{
    return 0x1234ABCDU;
}
bool PortHw_UartTxIdle(void)
{
    return true;
}
bool PortHw_UartSend(const uint8_t *data, uint16_t length)
{
    if (tx_length + length > sizeof tx_buffer)
        return false;
    memcpy(tx_buffer + tx_length, data, length);
    tx_length += length;
    return true;
}
bool PortHw_StandbyLow(void)
{
    return fake_duty == 0;
}
uint32_t PortHw_Micros(void)
{
    return (uint32_t)fake_tick * 1000U;
}
void PortHw_MicrosInit(void)
{
}

float MotorControl_GetActiveTarget(void)
{
    return SpeedPID_GetTarget();
}
float MotorControl_GetMeasuredRPM(void)
{
    return fake_rpm;
}
bool MotorControl_HasMeasuredRPM(void)
{
    return fake_rpm_valid;
}
int64_t MotorControl_GetEncoderCount(void)
{
    return 0;
}
void MotorControl_Stop(void)
{
    fake_duty = 0;
    SpeedPID_SetTarget(0.0f);
    SpeedPID_Reset();
}
void MotorControl_Abort(void)
{
    MotorControl_Stop();
    fake_faulted = true;
}
bool MotorControl_IsFaulted(void)
{
    return fake_faulted;
}
int16_t Motor_GetSpeed(MotorId id)
{
    (void)id;
    return fake_duty;
}
uint32_t Motor_GetPwmCompare(MotorId id)
{
    (void)id;
    return fake_duty == 0 ? 0U : 400U;
}

/* ---- 断言 ---- */

static int failures;
#define CHECK(cond, msg)                                           \
    do                                                             \
    {                                                              \
        if (!(cond))                                               \
        {                                                          \
            printf("FAIL: %s (%s:%d)\n", msg, __FILE__, __LINE__); \
            ++failures;                                            \
        }                                                          \
    } while (0)

static uint16_t Crc16(const uint8_t *src, unsigned int length)
{
    uint16_t crc = 0xFFFFU;
    while (length-- > 0U)
    {
        crc ^= (uint16_t)(*src++) << 8;
        for (unsigned int bit = 0U; bit < 8U; ++bit)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
    }
    return crc;
}

static uint32_t ReadLE(const uint8_t *src, unsigned int bytes)
{
    uint32_t value = 0U;
    for (unsigned int i = 0U; i < bytes; ++i)
        value |= (uint32_t)src[i] << (8U * i);
    return value;
}

static void WriteLE(uint8_t *dst, uint32_t value, unsigned int bytes)
{
    for (unsigned int i = 0U; i < bytes; ++i)
        dst[i] = (uint8_t)(value >> (8U * i));
}

static float ReadFloat(const uint8_t *src)
{
    const uint32_t bits = ReadLE(src, 4U);
    float value;
    memcpy(&value, &bits, sizeof value);
    return value;
}

static uint32_t test_seq = 100U;

/* 组一帧并逐字节喂给路由，模拟真实串口输入。 */
static void SendFrame(uint8_t cmd, uint32_t session, const uint8_t *payload, unsigned int len)
{
    uint8_t frame[80];
    frame[0] = 0xA5U;
    frame[1] = 0x5AU;
    frame[2] = 0x02U;
    frame[3] = cmd;
    WriteLE(frame + 4, len, 2U);
    WriteLE(frame + 6, ++test_seq, 4U);
    WriteLE(frame + 10, session, 4U);
    if (len > 0U)
        memcpy(frame + 14, payload, len);
    WriteLE(frame + 14 + len, Crc16(frame + 2, 12U + len), 2U);
    for (unsigned int i = 0U; i < 16U + len; ++i)
        (void)PidProtocol_Feed(frame[i]);
    PidProtocol_Poll();
}

/* 从 tx_buffer 中按顺序取下一帧；校验骨架。 */
static unsigned int cursor;

static const uint8_t *NextFrame(unsigned int *length, uint8_t *cmd, uint32_t *seq)
{
    if (cursor + 16U > tx_length)
        return NULL;
    const uint8_t *frame = tx_buffer + cursor;
    const unsigned int len = 16U + ReadLE(frame + 4, 2U);
    if (frame[0] != 0xA5U || frame[1] != 0x5AU || frame[2] != 0x02U)
        return NULL;
    if (Crc16(frame + 2, len - 4U) != ReadLE(frame + len - 2U, 2U))
        return NULL;
    *length = len;
    *cmd = frame[3];
    *seq = ReadLE(frame + 6, 4U);
    cursor += len;
    return frame;
}

static void ResetTx(void)
{
    tx_length = 0U;
    cursor = 0U;
}

int main(void)
{
    SpeedPID_Init();
    PidProtocol_Init();
    const uint32_t session = PidProtocol_SessionId();
    CHECK(session != 0U, "session id is non-zero");

    /* 1. HELLO：不需要会话，返回本机 session 与版本。 */
    SendFrame(PID_CMD_HELLO, 0U, NULL, 0U);
    unsigned int len;
    uint8_t cmd;
    uint32_t seq;
    const uint8_t *frame = NextFrame(&len, &cmd, &seq);
    CHECK(frame != NULL && cmd == PID_CMD_HELLO_ACK && len == 28U, "HELLO_ACK 12B payload");
    if (frame != NULL)
    {
        CHECK(frame[14] == 2U && frame[15] == 2U, "proto 2..2");
        CHECK(ReadLE(frame + 18, 4U) == session, "HELLO_ACK carries session");
    }

    /* 2. 会话不匹配被拒。 */
    ResetTx();
    SendFrame(PID_CMD_CAPS, session ^ 1U, NULL, 0U);
    frame = NextFrame(&len, &cmd, &seq);
    CHECK(frame != NULL && cmd == PID_CMD_ERROR, "bad session returns ERROR");
    if (frame != NULL)
        CHECK(frame[15] == PID_ERROR_BAD_SESSION, "code BAD_SESSION");

    /* 3. READ 返回默认参数与版本 0。 */
    ResetTx();
    const uint8_t controller = 0U;
    SendFrame(PID_CMD_PID_READ, session, &controller, 1U);
    frame = NextFrame(&len, &cmd, &seq);
    CHECK(frame != NULL && cmd == PID_CMD_PID_VALUES && len == 51U + 16U, "PID_VALUES 51B");
    if (frame != NULL)
    {
        CHECK(ReadLE(frame + 15, 4U) == 0U, "initial param version 0");
        CHECK(ReadFloat(frame + 19) == SPEED_PID_KP, "Kp default");
        CHECK(ReadFloat(frame + 23) == SPEED_PID_KI, "Ki default");
        CHECK(ReadFloat(frame + 27) == SPEED_PID_KD, "Kd default");
        CHECK(frame[63] == 0U, "param_source = compile default");
    }

    /* 4. SET 在控制边界生效后才 ACK。 */
    ResetTx();
    uint8_t set_payload[17] = {0U};
    set_payload[0] = 0U;
    WriteLE(set_payload + 1, 0U, 4U);
    float gains[3] = {1.5f, 0.4f, 0.0f};
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        uint32_t bits;
        memcpy(&bits, &gains[i], 4U);
        WriteLE(set_payload + 5U + 4U * i, bits, 4U);
    }
    SendFrame(PID_CMD_PID_SET, session, set_payload, sizeof set_payload);
    CHECK(tx_length == 0U, "no ACK before control boundary");
    CHECK(SpeedPID_HasPendingParams(), "SET is pending");
    CHECK(SpeedPID_ApplyPendingParams(), "boundary applies pending gains");
    PidProtocol_Poll();
    frame = NextFrame(&len, &cmd, &seq);
    CHECK(frame != NULL && cmd == PID_CMD_PID_ACK && len == 27U + 16U, "PID_ACK 27B");
    if (frame != NULL)
    {
        CHECK(ReadLE(frame + 15, 4U) == 1U, "ACK carries new version");
        CHECK(fabsf(ReadFloat(frame + 19) - 1.5f) < 1e-6f, "ACK applied Kp");
        CHECK(fabsf(ReadFloat(frame + 23) - 0.4f) < 1e-6f, "ACK applied Ki");
        CHECK(ReadLE(frame + 14 + 21, 4U) == seq, "ACK echoes request seq");
    }

    /* 5. 旧版本 SET 被拒，版本不变。 */
    ResetTx();
    WriteLE(set_payload + 1, 0U, 4U); /* expected_version 仍为 0 */
    SendFrame(PID_CMD_PID_SET, session, set_payload, sizeof set_payload);
    frame = NextFrame(&len, &cmd, &seq);
    CHECK(frame != NULL && cmd == PID_CMD_PID_NACK, "stale version -> NACK");
    if (frame != NULL)
        CHECK(frame[19] == PID_REJECT_VERSION_CONFLICT, "reject code 3");

    /* 6. 越界拒绝。 */
    ResetTx();
    WriteLE(set_payload + 1, 1U, 4U);
    float huge = SPEED_PID_KP_MAX + 1.0f;
    uint32_t bits;
    memcpy(&bits, &huge, 4U);
    WriteLE(set_payload + 5, bits, 4U);
    SendFrame(PID_CMD_PID_SET, session, set_payload, sizeof set_payload);
    frame = NextFrame(&len, &cmd, &seq);
    CHECK(frame != NULL && cmd == PID_CMD_PID_NACK, "out of range -> NACK");
    if (frame != NULL)
        CHECK(frame[19] == PID_REJECT_OUT_OF_RANGE, "reject code 2");

    /* 7. 租约：ACQUIRE → HEARTBEAT → 超时 → LATCHED → RELEASE 解锁。 */
    ResetTx();
    SendFrame(PID_CMD_LEASE_ACQUIRE, session, NULL, 0U);
    frame = NextFrame(&len, &cmd, &seq);
    CHECK(frame != NULL && cmd == PID_CMD_LEASE_ACK, "lease acquire ack");
    uint32_t lease_id = frame != NULL ? ReadLE(frame + 14, 4U) : 0U;
    CHECK(lease_id != 0U && PidProtocol_IsLeased(), "lease active");

    fake_tick += 1600;
    PidProtocol_Poll();
    CHECK(PidProtocol_IsLatched(), "lease timeout latches");
    CHECK(fake_faulted, "lease timeout aborts drive");

    ResetTx();
    SendFrame(PID_CMD_LEASE_ACQUIRE, session, NULL, 0U);
    frame = NextFrame(&len, &cmd, &seq);
    CHECK(frame != NULL && cmd == PID_CMD_ERROR && frame[15] == PID_ERROR_LEASE_LATCHED,
          "acquire while latched rejected");

    /* 锁定且未完全停止时释放被拒。 */
    ResetTx();
    fake_duty = 12;
    uint8_t wrong_release[4] = {0U};
    SendFrame(PID_CMD_LEASE_RELEASE, session, wrong_release, sizeof wrong_release);
    frame = NextFrame(&len, &cmd, &seq);
    CHECK(frame != NULL && cmd == PID_CMD_ERROR, "unsafe release rejected");
    if (frame != NULL)
        CHECK((frame[16] & PID_RELEASE_UNSAFE_PWM) != 0U, "detail marks PWM");

    ResetTx();
    fake_duty = 0;
    SpeedPID_SetTarget(0.0f);
    uint8_t release[4];
    WriteLE(release, lease_id, 4U);
    SendFrame(PID_CMD_LEASE_RELEASE, session, release, sizeof release);
    frame = NextFrame(&len, &cmd, &seq);
    CHECK(frame != NULL && cmd == PID_CMD_LEASE_ACK, "safe release unlocks");
    CHECK(!PidProtocol_IsLatched() && !PidProtocol_IsLeased(), "lease cleared");

    /* 8. ASCII 行命令与二进制帧互不污染。 */
    CommandLine_Reset();
    CHECK(!CommandLine_Feed(0xA5U), "0xA5 is silently discarded by ASCII accumulator");
    CHECK(!CommandLine_Feed('\n'), "discarded line yields no command");
    CommandLine_Reset();
    CommandLine_Feed('r');
    CommandLine_Feed('p');
    CommandLine_Feed('m');
    CHECK(CommandLine_Feed('\n'), "printable run still completes a line");
    CHECK(strcmp(CommandLine_Text(), "rpm") == 0, "line text preserved");

    /* 9. 遥测帧长与 CRC：没有 IMU 样本时批次里只有 PID。 */
    ResetTx();
    fake_rpm = 42.0f;
    fake_rpm_valid = true;
    SpeedPID_SetTarget(30.0f);
    (void)SpeedPID_Calculate(30.0f, 42.0f, 0.02f);
    StudioTelemetry_Init();
    fake_tick += 40;
    StudioTelemetry_Poll();
    CHECK(tx_length >= 46U, "telemetry produced frames");
    if (tx_length >= 46U)
    {
        const uint8_t type = tx_buffer[3];
        const uint32_t plen = ReadLE(tx_buffer + 4, 2U);
        CHECK(tx_buffer[2] == 0x01U, "telemetry uses ver 1");
        CHECK(type == 2U, "PID frame leads when no IMU sample");
        CHECK(plen + 16U == 46U, "PID frame is 46 bytes");
        CHECK(Crc16(tx_buffer + 2, 12U + plen) == ReadLE(tx_buffer + 14U + plen, 2U),
              "telemetry CRC");
    }

    /* 10. IMU 样本进入同一批，且排在 PID 之前。 */
    ResetTx();
    const float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    const float accel[3] = {0.0f, 0.0f, 1.0f};
    const float gyro[3] = {1.0f, 2.0f, 3.0f};
    StudioTelemetry_SetImu(quat, accel, gyro, STUDIO_IMU_FLAG_ATTITUDE | STUDIO_IMU_FLAG_ACCEL | STUDIO_IMU_FLAG_GYRO, 123456U);
    StudioTelemetry_SetImuStatus(100U, 0U);
    fake_tick += 40;
    StudioTelemetry_Poll();
    CHECK(tx_length >= 57U + 46U, "batch carries IMU + PID");
    if (tx_length >= 57U + 46U)
    {
        CHECK(tx_buffer[3] == 1U, "IMU frame first in batch");
        CHECK(ReadLE(tx_buffer + 4, 2U) + 16U == 57U, "IMU frame is 57 bytes");
        CHECK(tx_buffer[14] == 0x07U, "IMU flags carry attitude/accel/gyro");
        CHECK(ReadLE(tx_buffer + 10, 4U) == 123456U, "IMU timestamp is the sample time");
        CHECK(ReadFloat(tx_buffer + 43) == 1.0f, "accel Z written at offset 43");
        CHECK(ReadFloat(tx_buffer + 51) == 3.0f, "gyro Z written at offset 51");
        const uint8_t *pid = tx_buffer + 57U;
        CHECK(pid[3] == 2U, "PID follows IMU");
        CHECK(Crc16(pid + 2, 42U) == ReadLE(pid + 44, 2U), "PID CRC after IMU");
    }

    /* 11. 系统帧带 IMU 采样率与状态码，与数据帧同批出现时排在最后。 */
    ResetTx();
    fake_tick += 200U;
    StudioTelemetry_Poll();
    const uint8_t *system = NULL;
    for (unsigned int offset = 0U; offset + 16U <= tx_length;)
    {
        const uint8_t *f = tx_buffer + offset;
        const unsigned int flen = 16U + ReadLE(f + 4, 2U);
        if (flen > tx_length - offset)
        {
            break;
        }
        if (f[3] == 4U)
        {
            system = f;
        }
        offset += flen;
    }
    CHECK(system != NULL, "batch contains a system frame");
    if (system != NULL)
    {
        CHECK(ReadLE(system + 18, 2U) == 100U, "system frame carries IMU rate");
        CHECK(ReadLE(system + 20, 2U) == STUDIO_TELEMETRY_HZ, "system frame carries PID rate");
        CHECK((ReadLE(system + 22, 4U) & 0xFFU) == 1U, "system flags keep single-motor bit");
        CHECK(Crc16(system + 2, 24U) == ReadLE(system + 26, 2U), "system CRC");
    }

    if (failures == 0)
    {
        printf("protocol_selftest: all checks passed\n");
        return 0;
    }
    printf("protocol_selftest: %d check(s) failed\n", failures);
    return 1;
}