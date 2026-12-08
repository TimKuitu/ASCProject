#ifndef VOFA_TELEMETRY_MODULE_H
#define VOFA_TELEMETRY_MODULE_H

/* FireWater 文本帧输出频率（20~50 Hz，需整除 1000）。 */
#ifndef VOFA_TELEMETRY_HZ
#define VOFA_TELEMETRY_HZ 25U
#endif

/* 12 通道顺序：
 * Target_RPM, Actual_RPM, PID_Output,
 * Accel_X, Accel_Y, Accel_Z, Gyro_X, Gyro_Y, Gyro_Z,
 * Roll, Pitch, Yaw
 * 每帧为逗号分隔文本 + '\n'，与现有 VOFA+ FireWater 用法一致。 */
void VofaTelemetry_Init(void);
void VofaTelemetry_Poll(void);

#endif
