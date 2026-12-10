#include "sutp/sutp_device.h"

#include "sutp/sutp_telemetry.h"

#include <string.h>

#define SUTP_TX_RETRY_MS        500U
#define SUTP_ORPHAN_HELLO_MS    1000U
#define SUTP_DESC_CHUNKS_PER_POLL 1U

static uint32_t ReadLE16(const uint8_t *src)
{
    return (uint32_t)src[0] | ((uint32_t)src[1] << 8);
}

static uint32_t ReadLE32v(const uint8_t *src)
{
    return (uint32_t)src[0] | ((uint32_t)src[1] << 8) | ((uint32_t)src[2] << 16) |
           ((uint32_t)src[3] << 24);
}

static void WriteLE16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value);
    dst[1] = (uint8_t)(value >> 8);
}

static void WriteLE32(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value);
    dst[1] = (uint8_t)(value >> 8);
    dst[2] = (uint8_t)(value >> 16);
    dst[3] = (uint8_t)(value >> 24);
}

static uint32_t DeviceTimeUs(const SutpDevice *device)
{
    const SutpUart *uart = device->uart;
    return (uart != NULL && uart->port != NULL && uart->port->micros != NULL)
                   ? uart->port->micros()
                   : 0U;
}

/* 编码并整体入队：帧序号每发一帧（含重发）+1（规范 7.5）。
   只有真正入队成功才消耗序号：队列满时序号必须保持不变，否则 Host 会看到
   永远补不回来的跳号（规范要求序号连续）。 */
static bool SendFrame(SutpDevice *device, uint8_t type, const uint8_t *payload, size_t payload_len)
{
    if (device->uart == NULL)
    {
        return false;
    }
    const size_t total = Sutp_Frame_Encode(type, device->sequence, DeviceTimeUs(device),
                                           device->device_id, payload, payload_len,
                                           device->tx_buffer, sizeof device->tx_buffer);
    if (total == 0U)
    {
        return false;
    }
    /* 先看有没有空槽：没有就直接返回，不把"本轮稍后重试"算成丢帧。
       tx_dropped 只统计真正被丢弃的帧，否则描述阶段的重试会把计数灌满，
       上板时无法判断是否真的丢过帧。 */
    if (Sutp_Uart_TxFreeSlots(device->uart) == 0U)
    {
        return false;
    }
    if (!Sutp_Uart_TxQueue(device->uart, device->tx_buffer, (uint16_t)total))
    {
        return false;
    }
    ++device->sequence;
    return true;
}

static bool SendHello(SutpDevice *device)
{
    WriteLE16(device->payload_buffer + 0, 1U);
    WriteLE32(device->payload_buffer + 2, 1U); /* fw_build */
    WriteLE32(device->payload_buffer + 6, SUTP_CAPABILITY_BITS);
    WriteLE16(device->payload_buffer + 10, SUTP_DESC_VERSION);
    WriteLE16(device->payload_buffer + 12, device->descriptor.length);
    WriteLE32(device->payload_buffer + 14, device->descriptor.crc32);
    return SendFrame(device, SUTP_TYPE_HELLO, device->payload_buffer, SUTP_HELLO_PAYLOAD);
}

static bool SendDescentBegin(SutpDevice *device)
{
    size_t offset = 0U;
    size_t length = 0U;
    if (Sutp_Descriptor_Chunk(&device->descriptor, 0U, &offset, &length) == 0U)
    {
        return false;
    }
    (void)offset;
    uint8_t *payload = device->payload_buffer;
    WriteLE16(payload + 0, device->descriptor.length);
    WriteLE16(payload + 2, device->descriptor.chunk_count);
    WriteLE32(payload + 4, device->descriptor.crc32);
    memcpy(payload + 8U, device->descriptor.text, length);
    if (!SendFrame(device, SUTP_TYPE_DESC_BEGIN, payload, 8U + length))
    {
        return false;
    }
    device->next_chunk = 1U;
    device->descriptor_open = true;
    return true;
}

static bool SendNextDescentChunk(SutpDevice *device)
{
    size_t offset = 0U;
    size_t length = 0U;
    if (!device->descriptor_open || device->next_chunk >= device->descriptor.chunk_count)
    {
        return false;
    }
    if (Sutp_Descriptor_Chunk(&device->descriptor, device->next_chunk, &offset, &length) == 0U)
    {
        return false;
    }
    uint8_t *payload = device->payload_buffer;
    WriteLE16(payload + 0, (uint16_t)offset);
    memcpy(payload + 2U, device->descriptor.text + offset, length);
    /* 入队成功才推进分片游标，否则这一片会永久丢失，Host 重组必然失败。 */
    if (!SendFrame(device, SUTP_TYPE_DESC_CHUNK, payload, (size_t)2U + length))
    {
        return false;
    }
    ++device->next_chunk;
    return true;
}

static void SendDescentEnd(SutpDevice *device)
{
    uint8_t *payload = device->payload_buffer;
    WriteLE16(payload + 0, device->descriptor.length);
    WriteLE32(payload + 2, device->descriptor.crc32);
    if (SendFrame(device, SUTP_TYPE_DESC_END, payload, SUTP_DESC_END_PAYLOAD))
    {
        device->descriptor_open = false;
        device->descriptor_sent = true;
        device->state = SUTP_DEVICE_STREAMING;
    }
}

/* ---- 入站帧处理 ---- */

static void OnHelloAck(SutpDevice *device, const SutpFrameView *frame)
{
    if (frame->payload_len < SUTP_HELLO_ACK_PAYLOAD)
    {
        return;
    }
    if (ReadLE16(frame->payload) != 1U)
    {
        return;
    }
    const uint32_t assigned = ReadLE32v(frame->payload + 2);
    if (assigned == 0U)
    {
        /* 规范 7.4：Host 不得发 0，按协议错误丢弃。 */
        return;
    }
    ++device->hello_ack_received;
    const bool new_session = (device->device_id != assigned) || (device->state != SUTP_DEVICE_STREAMING);
    device->device_id = assigned;
    device->state = SUTP_DEVICE_ACKED;
    /* Host 重启或显式要求重发时，重新推一遍描述（规范 7.3-6、7.3-8）。
       DATA 在描述发完前一直被门禁挡住。 */
    if (new_session || device->descriptor_open || !device->descriptor_sent)
    {
        device->descriptor_sent = false;
        device->descriptor_open = false;
        device->next_chunk = 0U;
        /* 入队失败时 Poll 会重试；计数只在真正发出时加一。 */
        if (SendDescentBegin(device))
        {
            ++device->descriptor_resend;
        }
    }
}

static void OnFrame(const SutpFrameView *frame, void *context)
{
    SutpDevice *device = (SutpDevice *)context;
    switch (frame->type)
    {
    case SUTP_TYPE_HELLO_ACK:
        OnHelloAck(device, frame);
        break;
    case SUTP_TYPE_HELLO:
        /* Host 探测：立即应答自己的 HELLO，不占用重发预算。 */
        (void)SendHello(device);
        break;
    case SUTP_TYPE_COMMAND:
    case SUTP_TYPE_COMMAND_ACK:
        /* 第一版只做遥测（tuning = false），收到命令只计数、不应答。 */
        ++device->command_ignored;
        break;
    default:
        break;
    }
}

bool Sutp_Device_Boot(SutpDevice *device, SutpUart *uart, const char *descriptor_text,
                      uint32_t now_ms)
{
    if (device == NULL || uart == NULL)
    {
        return false;
    }
    memset(device, 0, sizeof *device);
    device->uart = uart;
    Sutp_Frame_Init(&device->parser);
    if (!Sutp_Descriptor_Init(&device->descriptor, descriptor_text))
    {
        return false;
    }
    device->state = SUTP_DEVICE_BOOT;
    device->device_id = 0U;
    device->sequence = 1U;
    device->last_hello_ms = now_ms;
    device->hello_sent = 1U;
    device->rx_last_ms = now_ms;
    return SendHello(device);
}

void Sutp_Device_FeedRx(SutpDevice *device, const uint8_t *data, size_t length)
{
    if (device == NULL || data == NULL || length == 0U)
    {
        return;
    }
    Sutp_Frame_Feed(&device->parser, data, length, OnFrame, device);
}

void Sutp_Device_Poll(SutpDevice *device, uint32_t now_ms)
{
    if (device == NULL)
    {
        return;
    }

    switch (device->state)
    {
    case SUTP_DEVICE_BOOT:
        if (now_ms - device->last_hello_ms >= SUTP_TX_RETRY_MS)
        {
            device->last_hello_ms = now_ms;
            if (device->hello_sent <= SUTP_HELLO_RETRY_MAX)
            {
                ++device->hello_sent;
                (void)SendHello(device);
            }
            else
            {
                device->state = SUTP_DEVICE_ORPHANED;
            }
        }
        break;
    case SUTP_DEVICE_ORPHANED:
        if (now_ms - device->last_hello_ms >= SUTP_ORPHAN_HELLO_MS)
        {
            device->last_hello_ms = now_ms;
            (void)SendHello(device);
        }
        break;
    case SUTP_DEVICE_ACKED:
        /* DESC_BEGIN 也可能因为队列满而没有入队；此时 descriptor_open 仍是
           false，必须在这里重试，否则状态机会永远停在 ACKED。 */
        if (!device->descriptor_open && !device->descriptor_sent)
        {
            if (SendDescentBegin(device))
            {
                ++device->descriptor_resend;
            }
            break;
        }
        if (device->descriptor_open)
        {
            for (unsigned int i = 0U; i < SUTP_DESC_CHUNKS_PER_POLL; ++i)
            {
                if (device->next_chunk < device->descriptor.chunk_count)
                {
                    if (!SendNextDescentChunk(device))
                    {
                        break;
                    }
                }
                else
                {
                    SendDescentEnd(device);
                    break;
                }
            }
        }
        break;
    case SUTP_DEVICE_STREAMING:
    default:
        break;
    }
}

void Sutp_Device_TelemetryPoll(SutpDevice *device, uint32_t now_ms)
{
    if (device == NULL || device->state != SUTP_DEVICE_STREAMING)
    {
        return;
    }
    static const uint16_t schemas[] = {1U, 2U, 3U, 4U};
    static uint8_t cursor;
    const unsigned int count = (unsigned int)(sizeof schemas / sizeof schemas[0]);
    for (unsigned int i = 0U; i < count; ++i)
    {
        /* 轮转起点：TX 队列只有 2 槽，若每次固定从 imu 开始，
           motor/system 会被永久饿死（实测确有此现象）。 */
        const unsigned int index = (cursor + i) % count;
        if (Sutp_Uart_TxFreeSlots(device->uart) == 0U)
        {
            /* 槽位用尽就结束本轮；游标仍要前进，否则下一个 schema 永远轮不到。 */
            cursor = (uint8_t)((cursor + 1U) % count);
            return;
        }
        if (!Sutp_Telemetry_Due(schemas[index], now_ms))
        {
            continue;
        }
        const size_t length = Sutp_Telemetry_Build(schemas[index], device->payload_buffer,
                                                   sizeof device->payload_buffer);
        if (length != 0U)
        {
            (void)SendFrame(device, SUTP_TYPE_DATA, device->payload_buffer, length);
        }
    }
    cursor = (uint8_t)((cursor + 1U) % count);
}