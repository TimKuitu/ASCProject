#ifndef FIREWARM_ATTITUDE_H
#define FIREWARM_ATTITUDE_H

/**
 * @file attitude.h
 * @brief 六轴姿态解算：陀螺积分 + 重力方向的梯度修正。
 *
 * 机体轴约定 X 朝前、Y 朝左、Z 朝上，欧拉角为 ZYX（Roll-Pitch-Yaw）。
 * 偏航没有磁力计参考，只靠陀螺积分，会缓慢漂移。
 */

#include <stdbool.h>
#include <stdint.h>

/* 加速度计可信区间：合成模长必须接近 1 g，排除加减速与自由落体 */
#ifndef ATTITUDE_ACCEL_MIN_G
#define ATTITUDE_ACCEL_MIN_G 0.88f
#endif
#ifndef ATTITUDE_ACCEL_MAX_G
#define ATTITUDE_ACCEL_MAX_G 1.12f
#endif

/* 梯度下降步长。越大收敛越快、越容易被线加速度带偏 */
#ifndef ATTITUDE_BETA
#define ATTITUDE_BETA 0.15f
#endif

/* 单次更新允许的最大间隔，超过则认为数据中断、重新用重力对齐 */
#ifndef ATTITUDE_DT_MAX_MS
#define ATTITUDE_DT_MAX_MS 50U
#endif

typedef struct
{
    float w, x, y, z;
} AttitudeQuat;

typedef struct
{
    AttitudeQuat q;
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    /* 加速度计单独解算的参考角，用于对比融合是否跟得上 */
    float accel_roll_deg;
    float accel_pitch_deg;
    uint32_t dt_ms;
    uint32_t last_tick;
    bool accel_trusted;
    bool ready;
} Attitude;

/**
 * @brief  复位到单位四元数、零角度，并清空就绪标志。
 * @param  attitude 姿态对象，传 NULL 时直接返回。
 */
void Attitude_Reset(Attitude *attitude);

/**
 * @brief  用重力方向重新对齐 Roll/Pitch，Yaw 归零。
 * @param  attitude 姿态对象。
 * @param  accel_g 加速度，单位 g。
 * @retval true 对齐成功；加速度不可信时返回 false。
 */
bool Attitude_Level(Attitude *attitude, const float accel_g[3]);

/**
 * @brief  单次姿态更新，dt 由相邻两次调用的时间差得出。
 * @param  attitude 姿态对象。
 * @param  accel_g 加速度，单位 g。
 * @param  gyro_dps 角速度，单位 dps。
 * @param  now_ms 当前毫秒时基。
 * @retval true 输出有效；首帧对齐失败或输入非有限值时返回 false。
 * @note   首次调用、间隔超过 ATTITUDE_DT_MAX_MS 时用重力重新对齐；
 *         同一毫秒重复调用不推进时基。
 */
bool Attitude_Update(Attitude *attitude, const float accel_g[3], const float gyro_dps[3], uint32_t now_ms);

#endif
