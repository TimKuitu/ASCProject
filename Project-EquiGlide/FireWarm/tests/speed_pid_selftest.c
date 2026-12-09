/* PC 端速度环自测：与固件共用 Core/Src/speed_pid.c，不依赖 HAL。
   编译：
     gcc -std=c11 -Wall -Wextra -O2 -ICore/Inc -o /tmp/speed_pid_selftest.exe \
         tests/speed_pid_selftest.c Core/Src/speed_pid.c -lm
*/
#include "speed_pid.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int failures;

#define CHECK(cond, msg)                                           \
    do                                                             \
    {                                                              \
        if (!(cond))                                               \
        {                                                          \
            printf("FAIL: %s (%s:%d)\n", msg, __FILE__, __LINE__); \
            ++failures;                                            \
        }                                                          \
    } while (0)

/* 一阶电机 + 一阶转速计滤波，够用来判断增益是否会把闭环推出稳定区。 */
static float Simulate(float kp, float ki, float target, float seconds,
                      float *peak, float *final, float *settle_seconds)
{
    const float dt = 0.02f;
    const float tau = 0.2f;
    const float gain = 6.0f; /* rpm / % */
    float speed = 0.0f;
    float *history = malloc(sizeof(float) * (size_t)(seconds / dt) + 1U);
    int n = 0;
    *peak = 0.0f;
    *settle_seconds = -1.0f;

    SpeedPID_Init();
    SpeedPIDParams gains = {kp, ki, 0.0f};
    unsigned int bad = 0U;
    if (SpeedPID_SetParams(&gains, 0U, &bad) != SPEED_PID_APPLY_OK)
    {
        printf("FAIL: simulate gains rejected (field %u)\n", bad);
        ++failures;
    }
    SpeedPID_SetTarget(target);
    for (float t = 0.0f; t < seconds; t += dt)
    {
        const float output = SpeedPID_Calculate(target, speed, dt);
        speed += (gain * output - speed) * (dt / tau);
        history[n++] = speed;
        if (speed > *peak)
        {
            *peak = speed;
        }
    }
    *final = speed;

    const float band = target * 0.05f;
    for (int i = n - 1; i >= 0; --i)
    {
        if (fabsf(history[i] - target) > band)
        {
            *settle_seconds = (float)(i + 1) * dt;
            break;
        }
    }
    if (*settle_seconds < 0.0f)
    {
        *settle_seconds = 0.0f;
    }
    free(history);
    return speed;
}

int main(void)
{
    /* 1. 默认参数下闭环收敛且不超调过多。 */
    float peak, final, settle;
    Simulate(SPEED_PID_KP, SPEED_PID_KI, 30.0f, 6.0f, &peak, &final, &settle);
    CHECK(fabsf(final - 30.0f) < 1.0f, "default gains must reach 30 rpm");
    CHECK(peak < 30.0f * 1.1f, "default gains overshoot under 10%");
    CHECK(settle > 0.0f && settle < 4.0f, "default gains settle within 4 s");
    printf("default: peak=%.2f final=%.2f settle=%.2fs\n", (double)peak, (double) final,
           (double)settle);

    /* 2. 输出限幅在 ±100%，积分不会继续顶。 */
    SpeedPID_Init();
    float output = 0.0f;
    for (int i = 0; i < 200; ++i)
    {
        output = SpeedPID_Calculate(200.0f, 0.0f, 0.02f);
        CHECK(fabsf(output) <= SPEED_PID_OUTPUT_MAX + 0.001f, "output clamped to +-100");
    }
    CHECK(output > 99.0f, "saturated output should stay at limit");

    /* 3. 目标为 0 时立即清状态并输出 0。 */
    SpeedPID_SetTarget(0.0f);
    CHECK(SpeedPID_Calculate(0.0f, 15.0f, 0.02f) == 0.0f, "zero target outputs zero");
    CHECK(SpeedPID_GetIntegral() == 0.0f, "zero target clears integral");

    /* 4. 在线改参：版本号 +1，参数生效，Ki 变化清积分。 */
    SpeedPID_Init();
    SpeedPID_SetTarget(30.0f);
    for (int i = 0; i < 25; ++i)
    {
        (void)SpeedPID_Calculate(30.0f, 10.0f, 0.02f);
    }
    CHECK(fabsf(SpeedPID_GetIntegral()) > 0.5f, "integral accumulates before retune");

    SpeedPIDParams wanted = {1.2f, 0.5f, 0.0f};
    unsigned int bad_field = 0U;
    const uint32_t before = SpeedPID_GetParamVersion();
    CHECK(SpeedPID_SetParams(&wanted, before, &bad_field) == SPEED_PID_APPLY_OK,
          "valid set accepted");
    CHECK(SpeedPID_HasPendingParams(), "set is pending until control boundary");
    const float integral_before = SpeedPID_GetIntegral();
    (void)SpeedPID_Calculate(30.0f, 10.0f, 0.02f);
    CHECK(!SpeedPID_HasPendingParams(), "pending applied at control boundary");
    CHECK(SpeedPID_GetParamVersion() == before + 1U, "parameter version increments");
    CHECK(SpeedPID_GetIntegral() < integral_before, "Ki change clears integral");
    SpeedPIDParams applied;
    SpeedPID_GetParams(&applied);
    CHECK(applied.kp == 1.2f && applied.ki == 0.5f, "applied gains match request");

    /* 5. 非法与越界写入被拒，且不改变现有参数。 */
    SpeedPIDParams too_big = {SPEED_PID_KP_MAX + 1.0f, 0.1f, 0.0f};
    CHECK(SpeedPID_SetParams(&too_big, SpeedPID_GetParamVersion(), &bad_field) ==
                  SPEED_PID_APPLY_OUT_OF_RANGE,
          "out-of-range rejected");
    CHECK(bad_field == 1U, "bad field reports Kp");
    SpeedPIDParams negative = {1.0f, -0.1f, 0.0f};
    CHECK(SpeedPID_SetParams(&negative, SpeedPID_GetParamVersion(), &bad_field) ==
                  SPEED_PID_APPLY_INVALID_NUMBER,
          "negative rejected");
    CHECK(SpeedPID_SetParams(&wanted, SpeedPID_GetParamVersion() + 7U, &bad_field) ==
                  SPEED_PID_APPLY_VERSION_CONFLICT,
          "stale version rejected");
    SpeedPID_GetParams(&applied);
    CHECK(applied.kp == 1.2f && applied.ki == 0.5f, "rejections keep active gains");

    /* 6. 遥测样本来自最近一次计算。 */
    SpeedPID_SetTarget(20.0f);
    (void)SpeedPID_Calculate(20.0f, 8.0f, 0.02f);
    SpeedPID_Sample sample;
    CHECK(SpeedPID_GetSample(&sample), "sample available after a calculation");
    CHECK(sample.target == 20.0f && sample.actual == 8.0f, "sample carries target/actual");
    CHECK(fabsf(sample.error - 12.0f) < 1e-4f, "sample error is target - actual");

    if (failures == 0)
    {
        printf("speed_pid_selftest: all checks passed\n");
        return 0;
    }
    printf("speed_pid_selftest: %d check(s) failed\n", failures);
    return 1;
}