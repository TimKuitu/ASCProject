#ifndef FIREWARM_STUDIO_IMU_V1_H
#define FIREWARM_STUDIO_IMU_V1_H

#include <stdint.h>

#define STUDIO_IMU_FRAME_BYTES    57U
#define STUDIO_SYSTEM_FRAME_BYTES 28U
#define STUDIO_IMU_FLAG_ATTITUDE  0x01U
#define STUDIO_IMU_FLAG_ACCEL     0x02U
#define STUDIO_IMU_FLAG_GYRO      0x04U

/**
 * @brief  编码一帧 IMU 遥测（类型 1，57 字节）。
 * @param  frame 输出缓冲区，长度 STUDIO_IMU_FRAME_BYTES。
 * @param  seq 帧序号，全类型共用。
 * @param  timestamp_us 采样时刻，TIM5 微秒计数。
 * @param  flags 有效位，bits: 0 四元数 / 1 加速度 / 2 角速度。
 * @param  quat_wxyz 四元数，顺序 W、X、Y、Z。
 * @param  accel_g 加速度，单位 g。
 * @param  gyro_dps 角速度，单位 dps。
 */
void StudioV1_EncodeImu(uint8_t frame[STUDIO_IMU_FRAME_BYTES],
                        uint32_t seq, uint32_t timestamp_us, uint8_t flags,
                        const float quat_wxyz[4], const float accel_g[3],
                        const float gyro_dps[3]);

/**
 * @brief  编码一帧系统遥测（类型 4，28 字节）。
 * @param  frame 输出缓冲区，长度 STUDIO_SYSTEM_FRAME_BYTES。
 * @param  seq 帧序号，全类型共用。
 * @param  timestamp_us 采样时刻，TIM5 微秒计数。
 * @param  uptime_ms 上电毫秒数。
 * @param  imu_rate_hz 实测 IMU 采样率。
 * @param  imu_status IMU 状态码，写入 System_Flags 低字节。
 */
void StudioV1_EncodeSystem(uint8_t frame[STUDIO_SYSTEM_FRAME_BYTES],
                           uint32_t seq, uint32_t timestamp_us, uint32_t uptime_ms,
                           uint16_t imu_rate_hz, uint8_t imu_status);
#endif
