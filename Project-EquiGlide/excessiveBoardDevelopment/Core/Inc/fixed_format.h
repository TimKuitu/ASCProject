#ifndef FIXED_FORMAT_H
#define FIXED_FORMAT_H

#include <stdbool.h>
#include <stddef.h>

/* 定点输出浮点数：不依赖 newlib-nano 的 %f，也不用 snprintf（高频调用更省时）。
 * 返回写入字符数；dst 始终以 '\0' 结尾。 */
static inline int FixedFormat(char* dst, size_t size, float value, unsigned int decimals) {
    static const unsigned long scales[4] = {1UL, 10UL, 100UL, 1000UL};
    if (dst == NULL || size == 0U) {
        return 0;
    }
    if (decimals > 3U) {
        decimals = 3U;
    }
    const unsigned long scale = scales[decimals];

    /* 先钳位，避免 float 转 long 溢出（未定义行为）。 */
    float scaled = value * (float)scale;
    if (!(scaled > -2000000000.0f)) {
        scaled = -2000000000.0f;
    } else if (!(scaled < 2000000000.0f)) {
        scaled = 2000000000.0f;
    }
    const long rounded = (long)(scaled + (scaled < 0.0f ? -0.5f : 0.5f));
    const bool negative = rounded < 0;
    const unsigned long magnitude =
            negative ? (unsigned long)(-(rounded + 1)) + 1UL : (unsigned long)rounded;

    const unsigned long whole = magnitude / scale;
    const unsigned long fraction = magnitude % scale;

    char temp[20];
    unsigned int pos = 0U;
    if (negative) {
        temp[pos++] = '-';
    }
    unsigned long divisor = 1UL;
    while ((whole / divisor) >= 10UL) {
        divisor *= 10UL;
    }
    do {
        temp[pos++] = (char)('0' + (whole / divisor) % 10UL);
        divisor /= 10UL;
    } while (divisor > 0UL);
    if (decimals > 0U) {
        temp[pos++] = '.';
        for (unsigned long digit = scale / 10UL; digit > 0UL; digit /= 10UL) {
            temp[pos++] = (char)('0' + (fraction / digit) % 10UL);
        }
    }

    unsigned int written = 0U;
    while (written < pos && written + 1U < size) {
        dst[written] = temp[written];
        ++written;
    }
    dst[written] = '\0';
    return (int)written;
}

#endif
