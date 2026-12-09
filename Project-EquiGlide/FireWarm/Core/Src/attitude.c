#include "attitude.h"

#include <math.h>

#define RAD_TO_DEG 57.2957795f
#define DEG_TO_RAD 0.0174532925f

/**
 * @brief  四元数归一化，退化时回退到单位四元数。
 * @param  q 待归一化的四元数。
 */
static void QuatNormalize(AttitudeQuat *q)
{
    const float norm = sqrtf(q->w * q->w + q->x * q->x + q->y * q->y + q->z * q->z);
    if (!(norm > 1e-6f))
    {
        *q = (AttitudeQuat){1.0f, 0.0f, 0.0f, 0.0f};
        return;
    }
    q->w /= norm;
    q->x /= norm;
    q->y /= norm;
    q->z /= norm;
}

/**
 * @brief  四元数转 ZYX 欧拉角，Pitch 在 ±90° 处夹紧以防 asinf 定义域外。
 * @param  q 单位四元数。
 * @param  roll_deg 输出横滚角。
 * @param  pitch_deg 输出俯仰角。
 * @param  yaw_deg 输出偏航角。
 */
static void QuatToEuler(const AttitudeQuat *q, float *roll_deg, float *pitch_deg, float *yaw_deg)
{
    float sin_pitch = 2.0f * (q->w * q->y - q->z * q->x);
    if (sin_pitch > 1.0f)
    {
        sin_pitch = 1.0f;
    }
    if (sin_pitch < -1.0f)
    {
        sin_pitch = -1.0f;
    }
    *roll_deg = atan2f(2.0f * (q->w * q->x + q->y * q->z), 1.0f - 2.0f * (q->x * q->x + q->y * q->y)) * RAD_TO_DEG;
    *pitch_deg = asinf(sin_pitch) * RAD_TO_DEG;
    *yaw_deg = atan2f(2.0f * (q->w * q->z + q->x * q->y), 1.0f - 2.0f * (q->y * q->y + q->z * q->z)) * RAD_TO_DEG;
}

/**
 * @brief  由重力方向单独解算 Roll/Pitch，作为融合的参考量。
 * @param  accel_g 加速度，单位 g。
 * @param  roll_deg 输出横滚角。
 * @param  pitch_deg 输出俯仰角。
 * @retval true 合成模长在可信区间内；false 表示加速度不可用。
 */
static bool AccelAngles(const float accel_g[3], float *roll_deg, float *pitch_deg)
{
    const float ax = accel_g[0];
    const float ay = accel_g[1];
    const float az = accel_g[2];
    const float norm = sqrtf(ax * ax + ay * ay + az * az);
    if (!isfinite(norm) || norm < ATTITUDE_ACCEL_MIN_G || norm > ATTITUDE_ACCEL_MAX_G)
    {
        return false;
    }
    *roll_deg = atan2f(ay, az) * RAD_TO_DEG;
    *pitch_deg = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
    return true;
}

/**
 * @brief  ZYX 欧拉角转四元数，合成顺序 q = qz * qy * qx。
 * @param  roll_deg 横滚角。
 * @param  pitch_deg 俯仰角。
 * @param  yaw_deg 偏航角。
 * @return 归一化后的四元数。
 */
static AttitudeQuat QuatFromEuler(float roll_deg, float pitch_deg, float yaw_deg)
{
    const float cr = cosf(0.5f * roll_deg * DEG_TO_RAD);
    const float sr = sinf(0.5f * roll_deg * DEG_TO_RAD);
    const float cp = cosf(0.5f * pitch_deg * DEG_TO_RAD);
    const float sp = sinf(0.5f * pitch_deg * DEG_TO_RAD);
    const float cy = cosf(0.5f * yaw_deg * DEG_TO_RAD);
    const float sy = sinf(0.5f * yaw_deg * DEG_TO_RAD);

    AttitudeQuat q = {
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
    };
    QuatNormalize(&q);
    return q;
}

/**
 * @brief  复位到单位四元数、零角度，并清空就绪标志。
 * @param  attitude 姿态对象，传 NULL 时直接返回。
 */
void Attitude_Reset(Attitude *attitude)
{
    if (attitude == NULL)
    {
        return;
    }
    *attitude = (Attitude){0};
    attitude->q = (AttitudeQuat){1.0f, 0.0f, 0.0f, 0.0f};
}

/**
 * @brief  用重力方向重新对齐 Roll/Pitch，Yaw 归零。
 * @param  attitude 姿态对象。
 * @param  accel_g 加速度，单位 g。
 * @retval true 对齐成功；加速度不可信时返回 false。
 */
bool Attitude_Level(Attitude *attitude, const float accel_g[3])
{
    if (attitude == NULL || accel_g == NULL)
    {
        return false;
    }
    float roll;
    float pitch;
    if (!AccelAngles(accel_g, &roll, &pitch))
    {
        attitude->accel_trusted = false;
        attitude->ready = false;
        return false;
    }
    attitude->accel_roll_deg = roll;
    attitude->accel_pitch_deg = pitch;
    attitude->roll_deg = roll;
    attitude->pitch_deg = pitch;
    attitude->yaw_deg = 0.0f;
    attitude->q = QuatFromEuler(roll, pitch, 0.0f);
    attitude->accel_trusted = true;
    attitude->ready = true;
    return true;
}

/**
 * @brief  单次姿态更新，dt 由相邻两次调用的时间差得出。
 * @param  attitude 姿态对象。
 * @param  accel_g 加速度，单位 g。
 * @param  gyro_dps 角速度，单位 dps。
 * @param  now_ms 当前毫秒时基。
 * @retval true 输出有效；首帧对齐失败或输入非有限值时返回 false。
 */
bool Attitude_Update(Attitude *attitude, const float accel_g[3], const float gyro_dps[3], uint32_t now_ms)
{
    if (attitude == NULL || accel_g == NULL || gyro_dps == NULL)
    {
        return false;
    }
    for (unsigned int axis = 0U; axis < 3U; ++axis)
    {
        if (!isfinite(accel_g[axis]) || !isfinite(gyro_dps[axis]))
        {
            return false;
        }
    }

    const uint32_t elapsed_ms = now_ms - attitude->last_tick;
    attitude->dt_ms = elapsed_ms;

    float accel_roll;
    float accel_pitch;
    const bool accel_ok = AccelAngles(accel_g, &accel_roll, &accel_pitch);
    attitude->accel_trusted = accel_ok;
    if (accel_ok)
    {
        attitude->accel_roll_deg = accel_roll;
        attitude->accel_pitch_deg = accel_pitch;
    }

    /* 同一毫秒内重复调用：不推进时基，也不重置姿态 */
    if (elapsed_ms == 0U)
    {
        return attitude->ready;
    }
    attitude->last_tick = now_ms;

    /* 首帧、数据中断或长时间停顿：用重力重新对齐，偏航归零 */
    if (!attitude->ready || elapsed_ms > ATTITUDE_DT_MAX_MS)
    {
        if (!accel_ok)
        {
            attitude->ready = false;
            return false;
        }
        attitude->roll_deg = accel_roll;
        attitude->pitch_deg = accel_pitch;
        attitude->yaw_deg = 0.0f;
        attitude->q = QuatFromEuler(accel_roll, accel_pitch, 0.0f);
        attitude->ready = true;
        return true;
    }

    const float dt = (float)elapsed_ms * 0.001f;
    const float gx = gyro_dps[0] * DEG_TO_RAD;
    const float gy = gyro_dps[1] * DEG_TO_RAD;
    const float gz = gyro_dps[2] * DEG_TO_RAD;

    const AttitudeQuat q = attitude->q;
    const float q0 = q.w;
    const float q1 = q.x;
    const float q2 = q.y;
    const float q3 = q.z;

    /* q̇ = 0.5 · q ⊗ ω，ω 在机体系 */
    float dq0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float dq1 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
    float dq2 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
    float dq3 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

    if (accel_ok)
    {
        /* Madgwick 梯度：把估计的重力方向拉向实测方向，加速度先归一化 */
        const float norm = sqrtf(accel_g[0] * accel_g[0] + accel_g[1] * accel_g[1] + accel_g[2] * accel_g[2]);
        const float ax = accel_g[0] / norm;
        const float ay = accel_g[1] / norm;
        const float az = accel_g[2] / norm;

        const float _2q0 = 2.0f * q0;
        const float _2q1 = 2.0f * q1;
        const float _2q2 = 2.0f * q2;
        const float _2q3 = 2.0f * q3;
        const float _4q1 = 4.0f * q1;
        const float _4q2 = 4.0f * q2;

        const float f1 = _2q1 * q3 - _2q0 * q2 - ax;
        const float f2 = _2q0 * q1 + _2q2 * q3 - ay;
        const float f3 = 1.0f - _2q1 * q1 - _2q2 * q2 - az;

        float s0 = -_2q2 * f1 + _2q1 * f2;
        float s1 = _2q3 * f1 + _2q0 * f2 - _4q1 * f3;
        float s2 = -_2q0 * f1 + _2q3 * f2 - _4q2 * f3;
        float s3 = _2q1 * f1 + _2q2 * f2;

        const float sn = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
        if (sn > 1e-9f)
        {
            const float gain = ATTITUDE_BETA / sn;
            dq0 -= gain * s0;
            dq1 -= gain * s1;
            dq2 -= gain * s2;
            dq3 -= gain * s3;
        }
    }

    AttitudeQuat next = {
            q0 + dq0 * dt,
            q1 + dq1 * dt,
            q2 + dq2 * dt,
            q3 + dq3 * dt,
    };
    QuatNormalize(&next);
    attitude->q = next;
    QuatToEuler(&next, &attitude->roll_deg, &attitude->pitch_deg, &attitude->yaw_deg);
    return true;
}
