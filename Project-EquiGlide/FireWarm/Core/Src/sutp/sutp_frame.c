#include "sutp/sutp_frame.h"

#include "sutp/sutp_crc.h"

#include <string.h>

#define SUTP_BUFFER_CAPACITY ((size_t)(SUTP_MAX_FRAME * 4U))
#define SUTP_HEADER_PROBE    6u /* magic + version + type + payload_len */

typedef struct
{
    uint16_t min_len;
    uint16_t max_len;
} LengthWindow;

/* 规范 3.2 的窗口表。未列出的类型一律视为保留值。 */
static bool WindowFor(uint8_t type, LengthWindow *window)
{
    switch (type)
    {
    case SUTP_TYPE_DESC_BEGIN:
        window->min_len = 9U;
        window->max_len = 488U;
        return true;
    case SUTP_TYPE_DESC_CHUNK:
        window->min_len = 3U;
        window->max_len = 482U;
        return true;
    case SUTP_TYPE_DESC_END:
        window->min_len = 6U;
        window->max_len = 6U;
        return true;
    case SUTP_TYPE_HELLO:
        window->min_len = SUTP_HELLO_PAYLOAD;
        window->max_len = SUTP_HELLO_PAYLOAD;
        return true;
    case SUTP_TYPE_HELLO_ACK:
        window->min_len = SUTP_HELLO_ACK_PAYLOAD;
        window->max_len = SUTP_HELLO_ACK_PAYLOAD;
        return true;
    case SUTP_TYPE_DATA:
        window->min_len = 10U;
        window->max_len = 508U;
        return true;
    case SUTP_TYPE_EVENT:
        window->min_len = 4U;
        window->max_len = 68U;
        return true;
    case SUTP_TYPE_COMMAND:
    case SUTP_TYPE_COMMAND_ACK:
        window->min_len = 2U;
        window->max_len = 508U;
        return true;
    default:
        return false;
    }
}

bool Sutp_FrameLengthWindow(uint8_t type, uint16_t *min_len, uint16_t *max_len)
{
    LengthWindow window;
    if (!WindowFor(type, &window))
    {
        return false;
    }
    if (min_len != NULL)
    {
        *min_len = window.min_len;
    }
    if (max_len != NULL)
    {
        *max_len = window.max_len;
    }
    return true;
}

static uint32_t ReadLE32(const uint8_t *src)
{
    return (uint32_t)src[0] | ((uint32_t)src[1] << 8) | ((uint32_t)src[2] << 16) |
           ((uint32_t)src[3] << 24);
}

static void WriteLE32(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value);
    dst[1] = (uint8_t)(value >> 8);
    dst[2] = (uint8_t)(value >> 16);
    dst[3] = (uint8_t)(value >> 24);
}

size_t Sutp_Frame_Encode(uint8_t type, uint32_t sequence, uint32_t device_time_us,
                         uint32_t device_id, const uint8_t *payload, size_t payload_len,
                         uint8_t *out, size_t out_capacity)
{
    LengthWindow window;
    if (out == NULL || !WindowFor(type, &window))
    {
        return 0U;
    }
    if (payload_len > SUTP_MAX_PAYLOAD || payload_len < window.min_len || payload_len > window.max_len)
    {
        return 0U;
    }
    if ((payload == NULL) && payload_len != 0U)
    {
        return 0U;
    }
    const size_t total = (size_t)SUTP_HEADER_SIZE + payload_len + (size_t)SUTP_TRAILER_SIZE;
    if (out_capacity < total)
    {
        return 0U;
    }

    out[0] = SUTP_MAGIC0;
    out[1] = SUTP_MAGIC1;
    out[2] = SUTP_VERSION;
    out[3] = type;
    out[4] = (uint8_t)(payload_len);
    out[5] = (uint8_t)(payload_len >> 8);
    WriteLE32(out + 6, sequence);
    WriteLE32(out + 10, device_time_us);
    WriteLE32(out + 14, device_id);
    if (payload_len != 0U)
    {
        memcpy(out + SUTP_HEADER_SIZE, payload, payload_len);
    }
    const uint16_t crc = Sutp_Crc16(out + 2, (size_t)SUTP_HEADER_SIZE - 2U + payload_len);
    out[SUTP_HEADER_SIZE + payload_len] = (uint8_t)(crc);
    out[SUTP_HEADER_SIZE + payload_len + 1U] = (uint8_t)(crc >> 8);
    return total;
}

void Sutp_Frame_Init(SutpFrameParser *parser)
{
    if (parser == NULL)
    {
        return;
    }
    parser->length = 0U;
    memset(&parser->stats, 0, sizeof parser->stats);
}

static void DropFront(SutpFrameParser *parser, size_t count)
{
    if (count >= parser->length)
    {
        parser->length = 0U;
        return;
    }
    memmove(parser->buffer, parser->buffer + count, parser->length - count);
    parser->length -= count;
}

static size_t ConsumeOne(SutpFrameParser *parser, SutpFrameHandler handler, void *context)
{
    if (parser->length < (size_t)SUTP_HEADER_PROBE)
    {
        return 0U;
    }

    /* A. 只按声明长度切帧；B. 长度先过类型窗口。 */
    if (parser->buffer[0] != SUTP_MAGIC0 || parser->buffer[1] != SUTP_MAGIC1)
    {
        ++parser->stats.discarded_bytes;
        DropFront(parser, 1U);
        return 1U;
    }
    if (parser->buffer[2] != SUTP_VERSION)
    {
        ++parser->stats.bad_version;
        DropFront(parser, 1U);
        return 1U;
    }

    const uint8_t type = parser->buffer[3];
    const uint16_t payload_len = (uint16_t)parser->buffer[4] | (uint16_t)((uint16_t)parser->buffer[5] << 8);
    LengthWindow window;
    if (!WindowFor(type, &window))
    {
        ++parser->stats.bad_type;
        DropFront(parser, 1U);
        return 1U;
    }
    if (payload_len < window.min_len || payload_len > window.max_len || payload_len > SUTP_MAX_PAYLOAD)
    {
        ++parser->stats.bad_length;
        DropFront(parser, 1U);
        return 1U;
    }

    const size_t total = (size_t)SUTP_HEADER_SIZE + payload_len + (size_t)SUTP_TRAILER_SIZE;
    if (parser->length < total)
    {
        /* C. 字节不足时只等待。 */
        return 0U;
    }

    const uint16_t expected = Sutp_Crc16(parser->buffer + 2, (size_t)SUTP_HEADER_SIZE - 2U + payload_len);
    const uint16_t actual = (uint16_t)parser->buffer[total - 2U] |
                            (uint16_t)((uint16_t)parser->buffer[total - 1U] << 8);
    if (expected != actual)
    {
        /* E. CRC 失败才逐字节前进，被否决的段里可能藏着真起点。 */
        ++parser->stats.bad_crc;
        DropFront(parser, 1U);
        return 1U;
    }

    SutpFrameView view;
    view.type = type;
    view.sequence = ReadLE32(parser->buffer + 6);
    view.device_time_us = ReadLE32(parser->buffer + 10);
    view.device_id = ReadLE32(parser->buffer + 14);
    view.payload_len = payload_len;
    view.payload = parser->buffer + SUTP_HEADER_SIZE;
    ++parser->stats.accepted;
    if (handler != NULL)
    {
        handler(&view, context);
    }

    /* D. CRC 通过即整帧交付并整体跳过，负载不再被扫描。 */
    DropFront(parser, total);
    return 1U;
}

void Sutp_Frame_Feed(SutpFrameParser *parser, const uint8_t *data, size_t length,
                     SutpFrameHandler handler, void *context)
{
    if (parser == NULL || data == NULL)
    {
        return;
    }

    while (length > 0U)
    {
        const size_t room = SUTP_BUFFER_CAPACITY - parser->length;
        const size_t take = (length < room) ? length : room;
        memcpy(parser->buffer + parser->length, data, take);
        parser->length += take;
        data += take;
        length -= take;

        /* 一直处理到"等待更多字节"为止。返回 0 表示已在等待。 */
        while (ConsumeOne(parser, handler, context) != 0U)
        {
        }
    }
}

int32_t Sutp_SequenceDelta(uint32_t now, uint32_t previous)
{
    return (int32_t)(now - previous);
}