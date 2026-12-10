#ifndef SUTP_DESCRIPTOR_H
#define SUTP_DESCRIPTOR_H

#include "sutp/sutp_config.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 编译期静态描述（紧凑 JSON，放 Flash）。分片按规范 4.1：480 B/片。 */
typedef struct
{
    const char *text;
    uint16_t length;
    uint16_t chunk_count;
    uint32_t crc32;
} SutpDescriptor;

/* 校验长度与分片自洽性并缓存 CRC32；失败返回 false，描述不参与发送。 */
bool Sutp_Descriptor_Init(SutpDescriptor *descriptor, const char *text);

/* 第 index 片在描述中的绝对偏移与长度。index 超界返回 0。 */
size_t Sutp_Descriptor_Chunk(const SutpDescriptor *descriptor, uint16_t index,
                             size_t *offset, size_t *length);

#endif