#include "sutp/sutp_crc.h"

uint16_t Sutp_Crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < length; ++i)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (unsigned int bit = 0U; bit < 8U; ++bit)
        {
            crc = (uint16_t)((crc << 1) ^ (((crc & 0x8000U) != 0U) ? 0x1021U : 0U));
        }
    }
    return crc;
}

uint32_t Sutp_Crc32(const uint8_t *data, size_t length)
{
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0U; i < length; ++i)
    {
        crc ^= data[i];
        for (unsigned int bit = 0U; bit < 8U; ++bit)
        {
            crc = (crc >> 1) ^ ((crc & 1U) != 0U ? 0xEDB88320U : 0U);
        }
    }
    return ~crc;
}