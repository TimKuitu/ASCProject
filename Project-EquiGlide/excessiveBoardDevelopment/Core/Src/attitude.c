#include "attitude.h"

#include <math.h>

#define RAD_TO_DEG 57.2957795f
#define ATTITUDE_DT_MAX_S 0.2f

/* 角度环绕到 [0, 360)。 */
static float WrapDegrees(float angle) {
    angle = fmodf(angle, 360.0f);
    if (angle < 0.0f) {
        angle += 360.0f;
    }
    return angle;
}

/* 只有合成加速度接近 1 g 时才认为姿态参考可信（排除剧烈加减速/自由落体）。 */
static bool AccelAngles(const float accel_g[3], float* roll_deg, float* pitch_deg,
                        float* magnitude_g) {
    const float ax = accel_g[0];
    const float ay = accel_g[1];
    const float az = accel_g[2];
    const float magnitude = sqrtf(ax * ax + ay * ay + az * az);
    *magnitude_g = magnitude;
    if (!isfinite(magnitude) || magnitude < ATTITUDE_ACCEL_MIN_G) {
        return false;
    }
    *roll_deg = atan2f(ay, az) * RAD_TO_DEG;
    *pitch_deg = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
    return true;
}

void Attitude_Init(Attitude* attitude, const float accel_g[3]) {
    if (attitude == NULL) {
        return;
    }
    *attitude = (Attitude){0};
    float roll;
    float pitch;
    if (AccelAngles(accel_g, &roll, &pitch, &attitude->accel_magnitude_g)) {
        attitude->roll_deg = roll;
        attitude->pitch_deg = pitch;
        attitude->accel_roll_deg = roll;
        attitude->accel_pitch_deg = pitch;
        attitude->accel_valid = true;
    }
}

bool Attitude_Update(Attitude* attitude, const float accel_g[3], const float gyro_dps[3],
                     float dt) {
    if (attitude == NULL || accel_g == NULL || gyro_dps == NULL || !isfinite(dt) || dt <= 0.0f ||
        dt > ATTITUDE_DT_MAX_S) {
        return false;
    }
    for (unsigned int axis = 0U; axis < 3U; ++axis) {
        if (!isfinite(accel_g[axis]) || !isfinite(gyro_dps[axis])) {
            return false;
        }
    }

    float accel_roll;
    float accel_pitch;
    float magnitude;
    const bool accel_ok = AccelAngles(accel_g, &accel_roll, &accel_pitch, &magnitude);
    attitude->accel_magnitude_g = magnitude;
    attitude->accel_valid = accel_ok;
    if (accel_ok) {
        attitude->accel_roll_deg = accel_roll;
        attitude->accel_pitch_deg = accel_pitch;
    }

    /* 陀螺负责短期变化，Roll/Pitch 不环绕以保证滤波连续；Yaw 无参考量，仅积分。 */
    float roll = attitude->roll_deg + ATTITUDE_ROLL_GYRO_SIGN * gyro_dps[0] * dt;
    float pitch = attitude->pitch_deg + ATTITUDE_PITCH_GYRO_SIGN * gyro_dps[1] * dt;
    if (accel_ok && magnitude <= ATTITUDE_ACCEL_MAX_G) {
        roll = ATTITUDE_ALPHA * roll + (1.0f - ATTITUDE_ALPHA) * accel_roll;
        pitch = ATTITUDE_ALPHA * pitch + (1.0f - ATTITUDE_ALPHA) * accel_pitch;
    }
    attitude->roll_deg = roll;
    attitude->pitch_deg = pitch;
    attitude->yaw_deg =
            WrapDegrees(attitude->yaw_deg + ATTITUDE_YAW_GYRO_SIGN * gyro_dps[2] * dt);
    return true;
}
