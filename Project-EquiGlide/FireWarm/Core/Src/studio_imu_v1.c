#include "studio_imu_v1.h"
#include <float.h>
#include <string.h>

_Static_assert(sizeof(float) == 4U && FLT_RADIX == 2 && FLT_MANT_DIG == 24,
               "Studio STM32 v1 requires IEEE-754 binary32 floats");

/**
 * @brief  按小端写入 n 个字节。
 * @param  p 目标地址。
 * @param  value 源数值。
 * @param  n 写入字节数。
 */
static void le(uint8_t *p, uint32_t value, unsigned n)
{
    while (n-- != 0U)
    {
        *p++ = (uint8_t)value;
        value >>= 8U;
    }
}

/**
 * @brief  按小端写入一个 IEEE-754 binary32。
 * @param  p 目标地址。
 * @param  value 源浮点数。
 */
static void f32(uint8_t *p, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    le(p, bits, 4U);
}

/**
 * @brief  计算 CRC16-CCITT（多项式 0x1021，初值 0xFFFF）。
 * @param  p 数据首地址。
 * @param  n 数据长度。
 * @return 校验值。
 */
static uint16_t crc16(const uint8_t *p, unsigned n)
{
    uint16_t crc = 0xFFFFU;
    while (n-- != 0U)
    {
        crc ^= (uint16_t)*p++ << 8U;
        for (unsigned bit = 0; bit < 8U; ++bit)
            crc = (uint16_t)((crc << 1U) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
    }
    return crc;
}

/**
 * @brief  填充帧头、序号、时间戳与 CRC，供各类型帧共用。
 * @param  p 帧起始地址。
 * @param  type 帧类型。
 * @param  n 帧总长度。
 * @param  seq 帧序号。
 * @param  timestamp 微秒时间戳。
 */
static void finish(uint8_t *p, uint8_t type, unsigned n,
                   uint32_t seq, uint32_t timestamp)
{
    p[0] = 0xA5U;
    p[1] = 0x5AU;
    p[2] = 0x01U;
    p[3] = type;
    le(p + 4, n - 16U, 2U);
    le(p + 6, seq, 4U);
    le(p + 10, timestamp, 4U);

    le(p + n - 2U, crc16(p + 2, n - 4U), 2U);
}

/**
 * @brief  编码一帧 IMU 遥测（类型 1，57 字节）。
 * @param  p 输出缓冲区，长度 STUDIO_IMU_FRAME_BYTES。
 * @param  seq 帧序号，全类型共用。
 * @param  ts 采样时刻，TIM5 微秒计数。
 * @param  flags 有效位，bits: 0 四元数 / 1 加速度 / 2 角速度。
 * @param  quat_wxyz 四元数，顺序 W、X、Y、Z。
 * @param  accel_g 加速度，单位 g。
 * @param  gyro_dps 角速度，单位 dps。
 */
void StudioV1_EncodeImu(uint8_t p[STUDIO_IMU_FRAME_BYTES],
                        uint32_t seq, uint32_t ts, uint8_t flags,
                        const float quat_wxyz[4], const float accel_g[3],
                        const float gyro_dps[3])
{
    p[14] = flags;
    for (unsigned i = 0; i < 4U; ++i)
    {
        f32(p + 15 + 4U * i, quat_wxyz[i]);
    }
    for (unsigned i = 0; i < 3U; ++i)
    {
        f32(p + 31 + 4U * i, accel_g[i]);
        f32(p + 43 + 4U * i, gyro_dps[i]);
    }
    finish(p, 0x01U, STUDIO_IMU_FRAME_BYTES, seq, ts);
}

/**
 * @brief  编码一帧系统遥测（类型 4，28 字节）。
 * @param  p 输出缓冲区，长度 STUDIO_SYSTEM_FRAME_BYTES。
 * @param  seq 帧序号，全类型共用。
 * @param  ts 采样时刻，TIM5 微秒计数。
 * @param  uptime_ms 上电毫秒数。
 * @param  imu_rate_hz 实测 IMU 采样率。
 * @param  imu_status IMU 状态码，写入 System_Flags 低字节。
 */
void StudioV1_EncodeSystem(uint8_t p[STUDIO_SYSTEM_FRAME_BYTES],
                           uint32_t seq, uint32_t ts, uint32_t uptime_ms,
                           uint16_t imu_rate_hz, uint8_t imu_status)
{
    le(p + 14, uptime_ms, 4U);
    le(p + 18, imu_rate_hz, 2U);
    le(p + 20, 0U, 2U);
    /* 低字节是状态码，高字节是初始化步骤，均与上位机 System_Flags 解析一致 */
    le(p + 22, (uint32_t)imu_status, 4U);
    finish(p, 0x04U, STUDIO_SYSTEM_FRAME_BYTES, seq, ts);
}
