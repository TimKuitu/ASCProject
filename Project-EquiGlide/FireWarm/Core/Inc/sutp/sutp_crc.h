#ifndef SUTP_CRC_H
#define SUTP_CRC_H

#include <stddef.h>
#include <stdint.h>

/* 与 Host smartcar::crc16 完全一致：CRC-16/CCITT-FALSE。 */
uint16_t Sutp_Crc16(const uint8_t *data, size_t length);

/* 描述整体校验：CRC-32 多项式 0xEDB88320，初值全 1，末取反。 */
uint32_t Sutp_Crc32(const uint8_t *data, size_t length);

#endif