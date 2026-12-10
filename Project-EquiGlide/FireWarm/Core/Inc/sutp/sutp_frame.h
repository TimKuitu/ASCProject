#ifndef SUTP_FRAME_H
#define SUTP_FRAME_H

#include "sutp/sutp_config.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 一帧 SUTP v1 的解析结果。payload 指向解析器内部缓冲，只在
   Sutp_Frame_Feed 的回调期间有效；需要留存必须自行拷贝。 */
typedef struct
{
    uint8_t type;
    uint32_t sequence;
    uint32_t device_time_us;
    uint32_t device_id;
    uint16_t payload_len;
    const uint8_t *payload;
} SutpFrameView;

/* 拒收分类计数（规范 8.2）。只用于诊断，不影响后续帧。 */
typedef struct
{
    uint32_t accepted;
    uint32_t discarded_bytes;
    uint32_t bad_version;
    uint32_t bad_type;
    uint32_t bad_length;
    uint32_t bad_crc;
} SutpFrameStats;

typedef struct
{
    /* 线性重组缓冲。容量 4×max_frame，保证 CRC 失败逐字节重扫有界。 */
    uint8_t buffer[SUTP_MAX_FRAME * 4U];
    size_t length;
    SutpFrameStats stats;
} SutpFrameParser;

typedef void (*SutpFrameHandler)(const SutpFrameView *frame, void *context);

/* 帧类型 → 负载长度合法窗口（规范 3.2）。返回 false 表示未定义类型。 */
bool Sutp_FrameLengthWindow(uint8_t type, uint16_t *min_len, uint16_t *max_len);

/* 编码：把 payload 包成整帧写入 out。out_capacity 必须 ≥ 20 + payload_len。
   返回整帧字节数，0 表示参数非法或容量不足。 */
size_t Sutp_Frame_Encode(uint8_t type, uint32_t sequence, uint32_t device_time_us,
                         uint32_t device_id, const uint8_t *payload, size_t payload_len,
                         uint8_t *out, size_t out_capacity);

void Sutp_Frame_Init(SutpFrameParser *parser);
/* 增量喂入字节；每解出一个合法帧就调用 handler 一次。 */
void Sutp_Frame_Feed(SutpFrameParser *parser, const uint8_t *data, size_t length,
                     SutpFrameHandler handler, void *context);

/* 回绕安全的序号差值（规范 6.4 / 10.9）。 */
int32_t Sutp_SequenceDelta(uint32_t now, uint32_t previous);

#endif