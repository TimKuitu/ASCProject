#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdbool.h>

/* 互补滤波参数集中在此处，方便整定：
 * alpha 为陀螺权重，dt = 5 ms 时时间常数 ≈ alpha * dt / (1 - alpha) ≈ 0.25 s。
 * 加速度计数据用于长期修正，仅在合成值落在 [MIN, MAX] 内时参与。 */
#ifndef ATTITUDE_ALPHA
#define ATTITUDE_ALPHA 0.98f
#endif
#ifndef ATTITUDE_ACCEL_MIN_G
#define ATTITUDE_ACCEL_MIN_G 0.85f
#endif
#ifndef ATTITUDE_ACCEL_MAX_G
#define ATTITUDE_ACCEL_MAX_G 1.15f
#endif

/* 安装方向修正：手动倾斜时若某个角反向变化，只需改对应符号，不必改算法。
 * 默认 +1 对应模块丝印朝上、X 轴朝前、Z 轴朝上的安装。 */
#ifndef ATTITUDE_ROLL_GYRO_SIGN
#define ATTITUDE_ROLL_GYRO_SIGN 1.0f
#endif
#ifndef ATTITUDE_PITCH_GYRO_SIGN
#define ATTITUDE_PITCH_GYRO_SIGN 1.0f
#endif
#ifndef ATTITUDE_YAW_GYRO_SIGN
#define ATTITUDE_YAW_GYRO_SIGN 1.0f
#endif

typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    /* 加速度计单独解算的参考角，便于判断融合是否跟随。 */
    float accel_roll_deg;
    float accel_pitch_deg;
    float accel_magnitude_g;
    bool accel_valid;
} Attitude;

/* 用静止时的加速度计数据求初始 Roll/Pitch，Yaw 置 0。 */
void Attitude_Init(Attitude* attitude, const float accel_g[3]);

/* 单次更新。dt 必须是实际采样间隔（秒）。
 * 适用于 |Roll|、|Pitch| < 90°；Yaw 仅靠陀螺积分，长时间会漂移。 */
bool Attitude_Update(Attitude* attitude, const float accel_g[3], const float gyro_dps[3], float dt);

#endif
