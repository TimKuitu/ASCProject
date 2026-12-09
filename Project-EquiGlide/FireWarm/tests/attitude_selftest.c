/*
 * 姿态解算的离线数值验证：与固件共用 Core/Src/attitude.c。
 * 用已知欧拉角合成重力与角速度，检查解算结果收敛回真值。
 */
#include "attitude.h"

#include <math.h>
#include <stdio.h>

#define DEG 57.2957795

typedef struct
{
    float w, x, y, z;
} Quat;

static Quat qmul(Quat a, Quat b)
{
    return (Quat){
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
}

/* 与固件同一套 ZYX 约定：q = qz(yaw) * qy(pitch) * qx(roll) */
static Quat from_euler(float roll, float pitch, float yaw)
{
    Quat qx = {cosf(roll / 2 / DEG), sinf(roll / 2 / DEG), 0.0f, 0.0f};
    Quat qy = {cosf(pitch / 2 / DEG), 0.0f, sinf(pitch / 2 / DEG), 0.0f};
    Quat qz = {cosf(yaw / 2 / DEG), 0.0f, 0.0f, sinf(yaw / 2 / DEG)};
    return qmul(qmul(qz, qy), qx);
}

/* 机体坐标下的重力方向（机体静止时加速度计读数的方向） */
static void gravity_body(const Quat *q, float g[3])
{
    /* q 把机体系旋转到世界系；重力在世界系是 (0,0,+1)（比力方向），
       机体系读数 = R^T * (0,0,1) */
    const float w = q->w, x = q->x, y = q->y, z = q->z;
    g[0] = 2.0f * (x * z - w * y);
    g[1] = 2.0f * (y * z + w * x);
    g[2] = 1.0f - 2.0f * (x * x + y * y);
}

static int failures;

static void check(const char *name, float got, float want, float tol)
{
    const float err = fabsf(got - want);
    if (err > tol)
    {
        printf("FAIL %-28s got %8.3f  want %8.3f  err %7.3f\n", name, got, want, err);
        ++failures;
    }
    else
    {
        printf("ok   %-28s got %8.3f  want %8.3f\n", name, got, want);
    }
}

static void run_static(const char *name, float roll, float pitch, float yaw)
{
    Attitude a;
    Attitude_Reset(&a);
    const Quat truth = from_euler(roll, pitch, yaw);
    float g[3];
    gravity_body(&truth, g);
    const float gyro[3] = {0.0f, 0.0f, 0.0f};

    for (unsigned i = 1U; i <= 200U; ++i)
    {
        Attitude_Update(&a, g, gyro, i * 10U);
    }
    check(name, a.roll_deg, roll, 0.5f);
    if (fabsf(pitch) < 89.0f)
    {
        check(name, a.pitch_deg, pitch, 0.5f);
    }
}

/* 绕机体系单轴匀速转动，检查陀螺积分方向与符号 */
static void run_rotation(const char *name, unsigned axis, float rate_dps, float seconds)
{
    Attitude a;
    Attitude_Reset(&a);
    float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    float gyro[3] = {0.0f, 0.0f, 0.0f};
    gyro[axis] = rate_dps;

    const unsigned steps = (unsigned)(seconds * 100.0f);
    for (unsigned i = 1U; i <= steps; ++i)
    {
        /* 用四元数微分积分真值姿态 */
        float wx = gyro[0] / DEG, wy = gyro[1] / DEG, wz = gyro[2] / DEG;
        float dq[4] = {
                0.5f * (-q[1] * wx - q[2] * wy - q[3] * wz),
                0.5f * (q[0] * wx + q[2] * wz - q[3] * wy),
                0.5f * (q[0] * wy - q[1] * wz + q[3] * wx),
                0.5f * (q[0] * wz + q[1] * wy - q[2] * wx),
        };
        const float dt = 0.01f;
        for (unsigned k = 0U; k < 4U; ++k)
        {
            q[k] += dq[k] * dt;
        }
        const float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        for (unsigned k = 0U; k < 4U; ++k)
        {
            q[k] /= n;
        }

        Quat truth = {q[0], q[1], q[2], q[3]};
        float g[3];
        gravity_body(&truth, g);
        Attitude_Update(&a, g, gyro, (uint32_t)(i * 10U));
    }

    /* 只在该轴对应的欧拉角上比对 */
    float want_roll = 0.0f, want_pitch = 0.0f, want_yaw = 0.0f;
    const float total = rate_dps * seconds;
    if (axis == 0U)
    {
        want_roll = total;
    }
    else if (axis == 1U)
    {
        want_pitch = total;
    }
    else
    {
        want_yaw = total;
    }
    if (axis == 2U)
    {
        check(name, a.yaw_deg, want_yaw, 2.0f);
    }
    else if (axis == 0U)
    {
        check(name, a.roll_deg, want_roll, 1.0f);
    }
    else
    {
        check(name, a.pitch_deg, want_pitch, 1.5f);
    }
}

int main(void)
{
    run_static("level", 0.0f, 0.0f, 0.0f);
    run_static("roll +30", 30.0f, 0.0f, 0.0f);
    run_static("roll -25", -25.0f, 0.0f, 0.0f);
    run_static("pitch +20", 0.0f, 20.0f, 0.0f);
    run_static("pitch -15", 0.0f, -15.0f, 0.0f);
    run_static("roll+pitch", 15.0f, 10.0f, 0.0f);
    run_static("tilt 45", -35.0f, 30.0f, 0.0f);

    run_rotation("yaw rate 90", 2U, 90.0f, 2.0f);
    run_rotation("roll rate 30", 0U, 30.0f, 2.0f);
    run_rotation("pitch rate 20", 1U, 20.0f, 2.0f);

    printf(failures ? "\n%d FAILURE(S)\n" : "\nall passed\n", failures);
    return failures ? 1 : 0;
}