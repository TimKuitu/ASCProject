#include "pid_protocol.h"

#include "motor.h"
#include "motor_control.h"
#include "port_hw.h"
#include "speed_pid.h"

#include <string.h>

#define DEDUP_DEPTH 8U
#define TX_QUEUE_DEPTH 4U
#define FRAME_TIMEOUT_MS 100U
#define PAYLOAD_OFFSET PID_PROTO_HEADER_SIZE

typedef enum
{
    RX_ASCII = 0,
    RX_BINARY,
    RX_RESYNC
} RxState;

typedef struct
{
    bool valid;
    bool has_response;
    uint32_t session;
    uint32_t seq;
    uint8_t cmd;
    uint8_t resp_cmd;
    uint8_t resp_len;
    uint8_t resp[PID_PROTO_MAX_PAYLOAD];
} DedupEntry;

typedef struct
{
    uint8_t length;
    uint8_t data[PID_PROTO_MAX_FRAME];
} TxFrame;

static uint8_t rx_frame[PID_PROTO_MAX_FRAME];
static unsigned int rx_length;
static unsigned int rx_expected;
static RxState rx_state;
static uint32_t rx_last_byte_ms;
static bool line_reset_flag;

static uint32_t session_id;
static uint32_t lease_id;
static uint32_t lease_serial;
static uint32_t last_heartbeat_ms;
static uint8_t lease_state; /* 0 LEGACY, 1 LEASED, 2 LATCHED */

static DedupEntry dedup[DEDUP_DEPTH];
static unsigned int dedup_next;
static TxFrame tx_queue[TX_QUEUE_DEPTH];
static unsigned int tx_head;
static unsigned int tx_tail;

static bool ack_pending;
static uint32_t ack_seq;
static uint8_t ack_controller;
static uint32_t ack_expected_version;

static uint32_t ReadLE(const uint8_t *src, unsigned int bytes)
{
    uint32_t value = 0U;
    for (unsigned int i = 0U; i < bytes; ++i)
    {
        value |= (uint32_t)src[i] << (8U * i);
    }
    return value;
}

static void WriteLE(uint8_t *dst, uint32_t value, unsigned int bytes)
{
    for (unsigned int i = 0U; i < bytes; ++i)
    {
        dst[i] = (uint8_t)(value >> (8U * i));
    }
}

static float ReadFloat(const uint8_t *src)
{
    const uint32_t bits = ReadLE(src, 4U);
    float value;
    memcpy(&value, &bits, sizeof value);
    return value;
}

static void WriteFloat(uint8_t *dst, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof bits);
    WriteLE(dst, bits, 4U);
}

static uint32_t Mix32(uint32_t value)
{
    value ^= value >> 16;
    value *= 0x7FEB352DU;
    value ^= value >> 15;
    value *= 0x846CA68BU;
    value ^= value >> 16;
    return value;
}

static uint16_t Crc16(const uint8_t *src, unsigned int length)
{
    uint16_t crc = 0xFFFFU;
    while (length-- > 0U)
    {
        crc ^= (uint16_t)(*src++) << 8;
        for (unsigned int bit = 0U; bit < 8U; ++bit)
        {
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
        }
    }
    return crc;
}

static uint32_t MakeSessionId(void)
{
    const uint32_t seed = PortHw_UniqueSeed() ^ (uint32_t)PortHw_Tick();
    const uint32_t id = Mix32(seed);
    return id == 0U ? 0xA5A50001U : id;
}

static void ResetFrame(void)
{
    rx_state = RX_ASCII;
    rx_length = 0U;
    rx_expected = 0U;
}

static void EnterResync(void)
{
    rx_state = RX_RESYNC;
    rx_length = 0U;
    rx_expected = 0U;
}

void PidProtocol_Init(void)
{
    ResetFrame();
    rx_last_byte_ms = (uint32_t)PortHw_Tick();
    line_reset_flag = false;

    session_id = MakeSessionId();
    lease_id = 0U;
    lease_serial = 0U;
    last_heartbeat_ms = 0U;
    lease_state = 0U;

    memset(dedup, 0, sizeof dedup);
    dedup_next = 0U;
    tx_head = 0U;
    tx_tail = 0U;
    ack_pending = false;
    ack_seq = 0U;
    ack_controller = 0U;
    ack_expected_version = 0U;
}

void PidProtocol_LostRxReset(void)
{
    ResetFrame();
    line_reset_flag = true;
}

uint32_t PidProtocol_SessionId(void)
{
    return session_id;
}

bool PidProtocol_IsLeased(void)
{
    return lease_state == 1U;
}

bool PidProtocol_IsLatched(void)
{
    return lease_state == 2U;
}

bool PidProtocol_AsciiControlAllowed(void)
{
    /* LATCHED 下只允许 stop，rpm/test 静默丢弃。 */
    return lease_state != 2U;
}

uint32_t PidProtocol_LeaseRemainingMs(void)
{
    if (lease_state != 1U)
    {
        return 0U;
    }
    const uint32_t elapsed = (uint32_t)PortHw_Tick() - last_heartbeat_ms;
    return elapsed >= PID_PROTOCOL_LEASE_TIMEOUT_MS
                   ? 0U
                   : PID_PROTOCOL_LEASE_TIMEOUT_MS - elapsed;
}

bool PidProtocol_TakeLineReset(void)
{
    const bool result = line_reset_flag;
    line_reset_flag = false;
    return result;
}

PidProtocolByteResult PidProtocol_Feed(uint8_t byte)
{
    /* 每个字节都刷新时间戳：跨轮次的半帧不能被"上一字节已过时"误杀。 */
    rx_last_byte_ms = (uint32_t)PortHw_Tick();

    switch (rx_state)
    {
    case RX_ASCII:
        if (byte == PID_PROTO_MAGIC0)
        {
            rx_frame[0] = byte;
            rx_length = 1U;
            rx_state = RX_BINARY;
            line_reset_flag = true;
            return PID_PROTO_BYTE_FRAME_START;
        }
        return PID_PROTO_BYTE_ASCII;

    case RX_BINARY:
        if (rx_length >= PID_PROTO_MAX_FRAME)
        {
            EnterResync();
            return PID_PROTO_BYTE_CONSUMED;
        }
        rx_frame[rx_length++] = byte;

        if (rx_length == 2U && rx_frame[1] != PID_PROTO_MAGIC1)
        {
            /* 单个 0xA5 噪声：丢弃该字节，回到 ASCII。 */
            ResetFrame();
            return PID_PROTO_BYTE_CONSUMED;
        }
        if (rx_length == 3U && rx_frame[2] != PID_PROTO_VERSION)
        {
            EnterResync();
            return PID_PROTO_BYTE_CONSUMED;
        }
        if (rx_length == 6U)
        {
            const unsigned int payload_len = ReadLE(rx_frame + 4, 2U);
            if (payload_len > PID_PROTO_MAX_PAYLOAD)
            {
                EnterResync();
                return PID_PROTO_BYTE_CONSUMED;
            }
            rx_expected = PID_PROTO_OVERHEAD + payload_len;
        }
        if (rx_expected != 0U && rx_length == rx_expected)
        {
            const uint16_t expected_crc = (uint16_t)ReadLE(rx_frame + rx_expected - 2U, 2U);
            const uint16_t actual_crc = Crc16(rx_frame + 2U, rx_expected - 4U);
            if (actual_crc == expected_crc)
            {
                /* ResetFrame 会清掉 rx_expected，先把长度存下来。 */
                const unsigned int length = rx_expected;
                ResetFrame();
                PidProtocol_HandleFrame(rx_frame, length);
            }
            else
            {
                /* CRC 错误：整帧丢弃，不触发任何控制动作。 */
                ResetFrame();
            }
            return PID_PROTO_BYTE_FRAME_END;
        }
        return PID_PROTO_BYTE_CONSUMED;

    case RX_RESYNC:
        if (byte == PID_PROTO_MAGIC0)
        {
            rx_frame[0] = byte;
            rx_length = 1U;
            rx_state = RX_BINARY;
        }
        return PID_PROTO_BYTE_CONSUMED;

    default:
        ResetFrame();
        return PID_PROTO_BYTE_ASCII;
    }
}

/* ---- 发送 ---- */

static bool QueueTx(uint8_t cmd, uint32_t seq, const uint8_t *payload, uint8_t payload_len)
{
    const unsigned int next = (tx_head + 1U) % TX_QUEUE_DEPTH;
    if (next == tx_tail)
    {
        return false; /* 队列满：丢弃响应，PC 超时后用 READ 兜底。 */
    }
    TxFrame *out = &tx_queue[tx_head];
    const unsigned int size = PID_PROTO_OVERHEAD + payload_len;
    out->data[0] = PID_PROTO_MAGIC0;
    out->data[1] = PID_PROTO_MAGIC1;
    out->data[2] = PID_PROTO_VERSION;
    out->data[3] = cmd;
    WriteLE(out->data + 4, payload_len, 2U);
    WriteLE(out->data + 6, seq, 4U);
    WriteLE(out->data + 10, session_id, 4U);
    if (payload_len > 0U)
    {
        memcpy(out->data + PAYLOAD_OFFSET, payload, payload_len);
    }
    WriteLE(out->data + size - 2U, Crc16(out->data + 2U, 12U + payload_len), 2U);
    out->length = (uint8_t)size;
    tx_head = next;
    return true;
}

static DedupEntry *FindDedup(uint32_t session, uint32_t seq, uint8_t cmd)
{
    for (unsigned int i = 0U; i < DEDUP_DEPTH; ++i)
    {
        if (dedup[i].valid && dedup[i].session == session &&
            dedup[i].seq == seq && dedup[i].cmd == cmd)
        {
            return &dedup[i];
        }
    }
    return NULL;
}

static DedupEntry *NewDedup(uint32_t session, uint32_t seq, uint8_t cmd)
{
    DedupEntry *entry = &dedup[dedup_next];
    dedup_next = (dedup_next + 1U) % DEDUP_DEPTH;
    memset(entry, 0, sizeof *entry);
    entry->valid = true;
    entry->session = session;
    entry->seq = seq;
    entry->cmd = cmd;
    return entry;
}

/* 入队响应并登记去重表。队列满时不登记，允许 PC 重试。 */
static void Respond(uint32_t session, uint32_t seq, uint8_t req_cmd,
                    uint8_t resp_cmd, const uint8_t *payload, uint8_t payload_len)
{
    if (!QueueTx(resp_cmd, seq, payload, payload_len))
    {
        return;
    }
    DedupEntry *entry = NewDedup(session, seq, req_cmd);
    entry->has_response = true;
    entry->resp_cmd = resp_cmd;
    entry->resp_len = payload_len;
    memcpy(entry->resp, payload, payload_len);
}

static void RespondErrorDetail(const uint8_t *frame, uint8_t code, uint8_t detail)
{
    uint8_t p[8] = {0U};
    const uint32_t seq = ReadLE(frame + 6, 4U);
    const uint32_t session = ReadLE(frame + 10, 4U);
    p[0] = frame[3];
    p[1] = code;
    p[2] = detail;
    WriteLE(p + 3, seq, 4U);
    Respond(session, seq, frame[3], PID_CMD_ERROR, p, sizeof p);
}

static void RespondError(const uint8_t *frame, uint8_t code)
{
    RespondErrorDetail(frame, code, 0U);
} /* ---- 命令处理 ---- */

static void HandleHello(const uint8_t *frame)
{
    uint8_t p[12];
    const uint32_t seq = ReadLE(frame + 6, 4U);
    p[0] = PID_PROTO_VERSION;
    p[1] = PID_PROTO_VERSION;
    p[2] = 1U;
    p[3] = (uint8_t)PID_CAPS_FLAGS_ALL;
    WriteLE(p + 4, session_id, 4U);
    WriteLE(p + 8, PID_PROTOCOL_FIRMWARE_VERSION, 4U);
    Respond(0U, seq, PID_CMD_HELLO, PID_CMD_HELLO_ACK, p, sizeof p);
}

static void HandleCaps(const uint8_t *frame)
{
    uint8_t p[50] = {0U};
    const uint32_t seq = ReadLE(frame + 6, 4U);
    const uint32_t session = ReadLE(frame + 10, 4U);
    const uint32_t mask = (1U << PID_CMD_HELLO) | (1U << PID_CMD_CAPS) |
                          (1U << PID_CMD_PID_READ) | (1U << PID_CMD_PID_SET) |
                          (1U << PID_CMD_HEARTBEAT) | (1U << PID_CMD_LEASE_ACQUIRE) |
                          (1U << PID_CMD_LEASE_RELEASE) | (1U << PID_CMD_ESTOP) |
                          (1U << PID_CMD_TIMING) | (1U << PID_CMD_TIMING_DETAIL);
    p[0] = PID_PROTO_VERSION;
    p[1] = PID_PROTO_VERSION;
    p[2] = 1U;
    p[3] = PID_PROTOCOL_CONTROL_PERIOD_MS;
    WriteLE(p + 4, PID_PROTOCOL_LEASE_TIMEOUT_MS, 2U);
    WriteLE(p + 6, PID_PROTOCOL_HEARTBEAT_PERIOD_MS, 2U);
    WriteLE(p + 8, PID_CAPS_FLAGS_ALL, 4U);
    WriteLE(p + 12, PID_PROTOCOL_FIRMWARE_VERSION, 4U);
    WriteFloat(p + 16, 0.0f);
    WriteFloat(p + 20, SPEED_PID_KP_MAX);
    WriteFloat(p + 24, 0.0f);
    WriteFloat(p + 28, SPEED_PID_KI_MAX);
    WriteFloat(p + 32, 0.0f);
    WriteFloat(p + 36, SPEED_PID_KD_MAX);
    WriteLE(p + 40, session_id, 4U);
    WriteLE(p + 44, mask, 4U);
    p[48] = SpeedPID_ParamsFromRuntime() ? 1U : 0U;
    Respond(session, seq, PID_CMD_CAPS, PID_CMD_CAPS_ACK, p, sizeof p);
}

static void HandleRead(const uint8_t *frame)
{
    const uint8_t controller = frame[PAYLOAD_OFFSET];
    const uint32_t seq = ReadLE(frame + 6, 4U);
    const uint32_t session = ReadLE(frame + 10, 4U);

    if (controller != 0U)
    {
        uint8_t p[12] = {0U};
        p[0] = controller;
        WriteLE(p + 1, SpeedPID_GetParamVersion(), 4U);
        p[5] = PID_REJECT_UNKNOWN_CONTROLLER;
        WriteLE(p + 6, seq, 4U);
        Respond(session, seq, PID_CMD_PID_READ, PID_CMD_PID_NACK, p, sizeof p);
        return;
    }

    SpeedPIDParams params;
    SpeedPID_GetParams(&params);
    uint8_t p[51] = {0U};
    p[0] = 0U;
    WriteLE(p + 1, SpeedPID_GetParamVersion(), 4U);
    WriteFloat(p + 5, params.kp);
    WriteFloat(p + 9, params.ki);
    WriteFloat(p + 13, params.kd);
    WriteFloat(p + 17, 0.0f);
    WriteFloat(p + 21, SPEED_PID_KP_MAX);
    WriteFloat(p + 25, 0.0f);
    WriteFloat(p + 29, SPEED_PID_KI_MAX);
    WriteFloat(p + 33, 0.0f);
    WriteFloat(p + 37, SPEED_PID_KD_MAX);
    WriteLE(p + 41, session_id, 4U);
    WriteLE(p + 45, PID_CAPS_FLAGS_ALL, 4U);
    p[49] = SpeedPID_ParamsFromRuntime() ? 1U : 0U;
    Respond(session, seq, PID_CMD_PID_READ, PID_CMD_PID_VALUES, p, sizeof p);
}

static void HandleSet(const uint8_t *frame)
{
    const uint32_t seq = ReadLE(frame + 6, 4U);
    const uint32_t session = ReadLE(frame + 10, 4U);
    const uint8_t controller = frame[PAYLOAD_OFFSET];
    const uint32_t expected_version = ReadLE(frame + PAYLOAD_OFFSET + 1, 4U);
    SpeedPIDParams requested;
    requested.kp = ReadFloat(frame + PAYLOAD_OFFSET + 5);
    requested.ki = ReadFloat(frame + PAYLOAD_OFFSET + 9);
    requested.kd = ReadFloat(frame + PAYLOAD_OFFSET + 13);

    if (controller != 0U)
    {
        uint8_t p[12] = {0U};
        p[0] = controller;
        WriteLE(p + 1, SpeedPID_GetParamVersion(), 4U);
        p[5] = PID_REJECT_UNKNOWN_CONTROLLER;
        WriteLE(p + 6, seq, 4U);
        Respond(session, seq, PID_CMD_PID_SET, PID_CMD_PID_NACK, p, sizeof p);
        return;
    }

    unsigned int bad_field = 0U;
    const SpeedPIDApplyResult result = SpeedPID_SetParams(&requested, expected_version, &bad_field);
    if (result != SPEED_PID_APPLY_OK)
    {
        uint8_t p[12] = {0U};
        p[0] = controller;
        WriteLE(p + 1, SpeedPID_GetParamVersion(), 4U);
        p[5] = (uint8_t)result;
        WriteLE(p + 6, seq, 4U);
        p[10] = (uint8_t)bad_field;
        Respond(session, seq, PID_CMD_PID_SET, PID_CMD_PID_NACK, p, sizeof p);
        return;
    }

    /* 校验通过：登记待控制边界确认，ACK 在参数真正生效后生成。
       拒绝路径由 Respond() 自行登记，避免同一键出现两条去重记录。 */
    DedupEntry *entry = NewDedup(session, seq, PID_CMD_PID_SET);
    entry->has_response = false;
    ack_pending = true;
    ack_seq = seq;
    ack_controller = controller;
    ack_expected_version = SpeedPID_GetParamVersion() + 1U;
}

static void EmitSetAck(void)
{
    SpeedPIDParams params;
    SpeedPID_GetParams(&params);
    uint8_t p[27] = {0U};
    p[0] = ack_controller;
    WriteLE(p + 1, SpeedPID_GetParamVersion(), 4U);
    WriteFloat(p + 5, params.kp);
    WriteFloat(p + 9, params.ki);
    WriteFloat(p + 13, params.kd);
    WriteLE(p + 17, (uint32_t)PortHw_Tick(), 4U);
    WriteLE(p + 21, ack_seq, 4U);
    p[25] = 1U;
    p[26] = 0U;

    if (!QueueTx(PID_CMD_PID_ACK, ack_seq, p, sizeof p))
    {
        /* 发送队列满：保留 ack_pending，下一轮再发，避免"已生效但永无 ACK"。 */
        return;
    }
    DedupEntry *entry = FindDedup(session_id, ack_seq, PID_CMD_PID_SET);
    if (entry == NULL)
    {
        entry = NewDedup(session_id, ack_seq, PID_CMD_PID_SET);
    }
    entry->has_response = true;
    entry->resp_cmd = PID_CMD_PID_ACK;
    entry->resp_len = sizeof p;
    memcpy(entry->resp, p, sizeof p);
    ack_pending = false;
}

static void HandleAcquire(const uint8_t *frame)
{
    const uint32_t seq = ReadLE(frame + 6, 4U);
    const uint32_t session = ReadLE(frame + 10, 4U);
    const uint32_t now = (uint32_t)PortHw_Tick();
    if (lease_state == 2U)
    {
        RespondError(frame, PID_ERROR_LEASE_LATCHED);
        return;
    }
    /* 同一会话内逐次发放不同 ID，即使 ACQUIRE 发生在同一个 tick。 */
    do
    {
        lease_id = Mix32(session_id ^ ++lease_serial);
    } while (lease_id == 0U);
    /* 旧租约的 RELEASE 响应不能跨租约回放。 */
    for (unsigned int i = 0U; i < DEDUP_DEPTH; ++i)
    {
        if (dedup[i].cmd == PID_CMD_LEASE_RELEASE)
        {
            dedup[i].valid = false;
        }
    }
    last_heartbeat_ms = now;
    lease_state = 1U;

    uint8_t p[12] = {0U};
    WriteLE(p + 0, lease_id, 4U);
    WriteLE(p + 4, PID_PROTOCOL_LEASE_TIMEOUT_MS, 2U);
    p[6] = 1U;
    p[7] = 1U;
    WriteLE(p + 8, PID_PROTOCOL_HEARTBEAT_PERIOD_MS, 2U);
    Respond(session, seq, PID_CMD_LEASE_ACQUIRE, PID_CMD_LEASE_ACK, p, sizeof p);
}

static void HandleHeartbeat(const uint8_t *frame)
{
    const uint32_t seq = ReadLE(frame + 6, 4U);
    const uint32_t session = ReadLE(frame + 10, 4U);
    const uint32_t requested = ReadLE(frame + PAYLOAD_OFFSET, 4U);
    if (lease_state != 1U || requested != lease_id)
    {
        RespondError(frame, PID_ERROR_BAD_LEASE);
        return;
    }
    last_heartbeat_ms = (uint32_t)PortHw_Tick();

    uint8_t p[12] = {0U};
    WriteLE(p + 0, lease_id, 4U);
    WriteLE(p + 4, PID_PROTOCOL_LEASE_TIMEOUT_MS, 2U);
    p[6] = 1U;
    p[7] = 1U;
    WriteLE(p + 8, PID_PROTOCOL_HEARTBEAT_PERIOD_MS, 2U);
    Respond(session, seq, PID_CMD_HEARTBEAT, PID_CMD_HEARTBEAT_ACK, p, sizeof p);
}

static void HandleRelease(const uint8_t *frame)
{
    const uint32_t seq = ReadLE(frame + 6, 4U);
    const uint32_t session = ReadLE(frame + 10, 4U);
    const uint32_t requested = ReadLE(frame + PAYLOAD_OFFSET, 4U);
    if (lease_state == 2U)
    {
        /* 锁定态解锁前必须确认电机确实已停，四个条件缺一不可。 */
        uint8_t detail = 0U;
        if (requested == 0U || requested != lease_id)
        {
            detail |= PID_RELEASE_UNSAFE_LEASE;
        }
        if (SpeedPID_GetTarget() != 0.0f)
        {
            detail |= PID_RELEASE_UNSAFE_TARGET;
        }
        const uint32_t compare = Motor_GetPwmCompare(MOTOR_LEFT);
        const int16_t commanded_speed = Motor_GetSpeed(MOTOR_LEFT);
        if (!(compare == 0U && commanded_speed == 0))
        {
            detail |= PID_RELEASE_UNSAFE_PWM;
        }
        if (!PortHw_StandbyLow())
        {
            detail |= PID_RELEASE_UNSAFE_STBY;
        }
        if (detail != 0U)
        {
            const uint8_t error = (detail & PID_RELEASE_UNSAFE_LEASE) != 0U
                                          ? PID_ERROR_BAD_LEASE
                                          : PID_ERROR_LEASE_LATCHED;
            RespondErrorDetail(frame, error, detail);
            return;
        }
    }
    else if (lease_state == 1U && requested != lease_id)
    {
        RespondError(frame, PID_ERROR_BAD_LEASE);
        return;
    }
    /* 释放即正常停车并解除锁定，是 LATCHED 的人工恢复入口。 */
    MotorControl_Stop();
    lease_state = 0U;
    lease_id = 0U;

    uint8_t p[12] = {0U};
    WriteLE(p + 0, 0U, 4U);
    WriteLE(p + 4, 0U, 2U);
    p[6] = 0U;
    p[7] = 0U;
    WriteLE(p + 8, PID_PROTOCOL_HEARTBEAT_PERIOD_MS, 2U);
    Respond(session, seq, PID_CMD_LEASE_RELEASE, PID_CMD_LEASE_ACK, p, sizeof p);
}

static void HandleEstop(const uint8_t *frame)
{
    const uint32_t seq = ReadLE(frame + 6, 4U);
    const uint32_t session = ReadLE(frame + 10, 4U);
    MotorControl_Abort();
    uint8_t p[8] = {0U};
    p[0] = lease_state;
    p[1] = lease_state;
    WriteLE(p + 2, (uint32_t)PortHw_Tick(), 4U);
    Respond(session, seq, PID_CMD_ESTOP, PID_CMD_ESTOP_ACK, p, sizeof p);
}

/* FireWarm 暂无控制周期抖动统计，先回空样本，帧结构保持一致。 */
static void HandleTiming(const uint8_t *frame)
{
    const uint32_t seq = ReadLE(frame + 6, 4U);
    const uint32_t session = ReadLE(frame + 10, 4U);
    uint8_t p[20] = {0U};
    p[16] = PID_PROTOCOL_CONTROL_PERIOD_MS;
    Respond(session, seq, PID_CMD_TIMING, PID_CMD_TIMING_STATS, p, sizeof p);
}

static void HandleTimingDetail(const uint8_t *frame)
{
    const uint32_t seq = ReadLE(frame + 6, 4U);
    const uint32_t session = ReadLE(frame + 10, 4U);
    uint8_t p[56] = {0U};
    p[0] = 0U; /* DWT 未启用 */
    WriteLE(p + 4, PID_PROTOCOL_CONTROL_PERIOD_MS * 1000U, 4U);
    Respond(session, seq, PID_CMD_TIMING_DETAIL, PID_CMD_TIMING_DETAIL_ACK, p, sizeof p);
}

void PidProtocol_HandleFrame(const uint8_t *frame, unsigned int length)
{
    if (length < PID_PROTO_OVERHEAD)
    {
        return;
    }
    const uint8_t cmd = frame[3];
    const unsigned int payload_len = ReadLE(frame + 4, 2U);
    const uint32_t seq = ReadLE(frame + 6, 4U);
    const uint32_t req_session = ReadLE(frame + 10, 4U);

    /* 去重先于执行：重复帧只回放上次响应，绝不再执行一次 SET。 */
    DedupEntry *dup = FindDedup(req_session, seq, cmd);
    const bool latched_lease_request = lease_state == 2U &&
                                       (cmd == PID_CMD_LEASE_ACQUIRE || cmd == PID_CMD_HEARTBEAT);
    if (dup != NULL && !latched_lease_request)
    {
        if (dup->has_response)
        {
            QueueTx(dup->resp_cmd, seq, dup->resp, dup->resp_len);
        }
        return;
    }

    if (cmd == PID_CMD_HELLO)
    {
        if (payload_len != 0U)
        {
            RespondError(frame, PID_ERROR_BAD_LENGTH);
            return;
        }
        HandleHello(frame);
        return;
    }

    if (req_session != session_id)
    {
        RespondError(frame, PID_ERROR_BAD_SESSION);
        return;
    }

    switch (cmd)
    {
    case PID_CMD_CAPS:
        if (payload_len != 0U)
        {
            RespondError(frame, PID_ERROR_BAD_LENGTH);
        }
        else
        {
            HandleCaps(frame);
        }
        break;

    case PID_CMD_PID_READ:
        if (payload_len != 1U)
        {
            RespondError(frame, PID_ERROR_BAD_LENGTH);
        }
        else
        {
            HandleRead(frame);
        }
        break;

    case PID_CMD_PID_SET:
        if (payload_len != 17U)
        {
            RespondError(frame, PID_ERROR_BAD_LENGTH);
        }
        else
        {
            HandleSet(frame);
        }
        break;

    case PID_CMD_HEARTBEAT:
        if (payload_len != 4U)
        {
            RespondError(frame, PID_ERROR_BAD_LENGTH);
        }
        else
        {
            HandleHeartbeat(frame);
        }
        break;

    case PID_CMD_LEASE_ACQUIRE:
        if (payload_len != 0U)
        {
            RespondError(frame, PID_ERROR_BAD_LENGTH);
        }
        else
        {
            HandleAcquire(frame);
        }
        break;

    case PID_CMD_LEASE_RELEASE:
        if (payload_len != 4U)
        {
            RespondError(frame, PID_ERROR_BAD_LENGTH);
        }
        else
        {
            HandleRelease(frame);
        }
        break;

    case PID_CMD_ESTOP:
        if (payload_len != 0U)
        {
            RespondError(frame, PID_ERROR_BAD_LENGTH);
        }
        else
        {
            HandleEstop(frame);
        }
        break;

    case PID_CMD_TIMING_DETAIL:
        if (payload_len != 0U)
        {
            RespondError(frame, PID_ERROR_BAD_LENGTH);
        }
        else
        {
            HandleTimingDetail(frame);
        }
        break;

    case PID_CMD_TIMING:
        if (payload_len != 0U)
        {
            RespondError(frame, PID_ERROR_BAD_LENGTH);
        }
        else
        {
            HandleTiming(frame);
        }
        break;

    default:
        RespondError(frame, PID_ERROR_UNKNOWN_COMMAND);
        break;
    }
}

void PidProtocol_Poll(void)
{
    const uint32_t now = (uint32_t)PortHw_Tick();

    /* 帧超时：放弃半帧，避免永久吞掉后续命令。 */
    if (rx_state != RX_ASCII && now - rx_last_byte_ms >= FRAME_TIMEOUT_MS)
    {
        ResetFrame();
        line_reset_flag = true;
    }

    /* 控制边界已应用参数后补发 ACK。 */
    if (ack_pending && !SpeedPID_HasPendingParams())
    {
        if (SpeedPID_GetParamVersion() == ack_expected_version)
        {
            EmitSetAck();
        }
        else
        {
            /* 参数版本被外部重置：放弃 ACK，避免把旧版本当成功。 */
            ack_pending = false;
        }
    }

    /* 租约超时：立即停车并锁定。 */
    if (lease_state == 1U && now - last_heartbeat_ms >= PID_PROTOCOL_LEASE_TIMEOUT_MS)
    {
        MotorControl_Abort();
        lease_state = 2U;
    }

    /* 发送队列：USART1 空闲时逐帧发出。 */
    while (tx_tail != tx_head && PortHw_UartTxIdle())
    {
        const TxFrame *out = &tx_queue[tx_tail];
        if (!PortHw_UartSend(out->data, out->length))
        {
            break;
        }
        tx_tail = (tx_tail + 1U) % TX_QUEUE_DEPTH;
    }
}