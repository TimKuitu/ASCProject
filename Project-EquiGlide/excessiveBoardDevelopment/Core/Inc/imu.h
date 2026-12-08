#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include <stdint.h>

/* 采样与姿态解算频率，需与 MPU6500 的 ODR（mpu6500.h）一致。 */
#define IMU_SAMPLE_RATE_HZ 200U

/* 陀螺零偏校准采样数，约 2 ms 一组。 */
#ifndef IMU_CALIBRATION_SAMPLES
#define IMU_CALIBRATION_SAMPLES 500U
#endif

/* 一次 I2C 传输的看门狗（微秒）。100 kHz 读 14 字节约 1.4 ms。 */
#define IMU_READ_TIMEOUT_US 20000U
/* 连续故障次数达到上限后暂停采样，并按间隔重建总线重试。 */
#define IMU_FAULT_THRESHOLD 10U
#define IMU_RETRY_INTERVAL_MS 1000U

/* 仅当传感器放在确认水平的台面上时才置 1。 */
#ifndef IMU_ACCEL_LEVEL_CALIBRATION
#define IMU_ACCEL_LEVEL_CALIBRATION 0
#endif

typedef struct {
    float accel_g[3];
    float gyro_dps[3];
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float temperature_c;
    float dt_ms;
    uint32_t sample_count;
    uint32_t read_errors;
    uint32_t read_timeouts;
} Imu_Snapshot;

/* 驱动自检 → 陀螺零偏校准 → 姿态初值。false 表示 IMU 不可用，
 * 但电机与串口调试不受影响。 */
bool Imu_Init(void);
/* 主循环调用，内部完全非阻塞。 */
void Imu_Poll(void);
bool Imu_GetSnapshot(Imu_Snapshot* out);
bool Imu_IsReady(void);
bool Imu_IsCalibrating(void);
const char* Imu_StatusText(void);

#endif
