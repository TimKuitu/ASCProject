#ifndef STUDIO_TELEMETRY_H
#define STUDIO_TELEMETRY_H

#include <stdbool.h>
#include <stdint.h>

/* SmartCar Studio v1 遥测帧（MCU→PC，ver=1），USART1 上的唯一发送方。
   一个 25 Hz 批次里依次出：type 1 IMU / type 2 PID / type 3 电机，
   每 200 ms 追加一帧 type 4 系统。序号在全部类型间共用，便于上位机发现丢帧。 */

#ifndef STUDIO_TELEMETRY_HZ
#define STUDIO_TELEMETRY_HZ 25U
#endif

/* IMU 帧有效位，与上位机 telemetry.hpp 的 case 1 一致。 */
#define STUDIO_IMU_FLAG_ATTITUDE 0x01U
#define STUDIO_IMU_FLAG_ACCEL    0x02U
#define STUDIO_IMU_FLAG_GYRO     0x04U

void StudioTelemetry_Init(void);
void StudioTelemetry_Poll(void);

/* 交给下一次遥测批次发送的一帧 IMU 样本（姿态四元数 W/X/Y/Z 与原始量）。 */
void StudioTelemetry_SetImu(const float quat_wxyz[4], const float accel_g[3],
                            const float gyro_dps[3], uint8_t flags, uint32_t sample_us);

/* IMU 采样率与状态码，写进 System 帧；status 占 System_Flags 低字节。 */
void StudioTelemetry_SetImuStatus(uint16_t rate_hz, uint8_t status);

#endif