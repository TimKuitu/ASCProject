#include "speed_pid.h"

#include <math.h>
#include <stdbool.h>

static float requested_rpm;
static float integral;
static float previous_error;
static float output;
static bool has_previous_error;
#if STUDIO_TELEMETRY
static SpeedPID_Sample telemetry_sample;

bool SpeedPID_GetSample(SpeedPID_Sample *sample)
{
    if (!has_previous_error) {
        return false;
    }
    *sample = telemetry_sample;
    return true;
}
#endif

static float LimitOutput(float value)
{
    if (value > SPEED_PID_OUTPUT_MAX) {
        return SPEED_PID_OUTPUT_MAX;
    }
    if (value < SPEED_PID_OUTPUT_MIN) {
        return SPEED_PID_OUTPUT_MIN;
    }
    return value;
}

void SpeedPID_Init(void)
{
    requested_rpm = 0.0f;
    SpeedPID_Reset();
}

void SpeedPID_Reset(void)
{
    integral = 0.0f;
    previous_error = 0.0f;
    output = 0.0f;
    has_previous_error = false;
}

float SpeedPID_Calculate(float target_rpm, float actual_rpm, float dt)
{
    if (!isfinite(target_rpm) || !isfinite(actual_rpm) || !isfinite(dt) ||
        dt <= 0.0f || target_rpm == 0.0f) {
        SpeedPID_Reset();
        return 0.0f;
    }

    const float error = target_rpm - actual_rpm;
    const float proportional = SPEED_PID_KP * error;
    const float derivative = has_previous_error && SPEED_PID_KD != 0.0f
        ? SPEED_PID_KD * (error - previous_error) / dt : 0.0f;
    const float next_integral = integral + SPEED_PID_KI * error * dt;
    if (!isfinite(proportional) || !isfinite(derivative) || !isfinite(next_integral)) {
        SpeedPID_Reset();
        return 0.0f;
    }

    const float candidate = LimitOutput(next_integral);
    const float candidate_output = proportional + candidate + derivative;
    const float held_output = proportional + integral + derivative;
    if (!isfinite(candidate_output) || !isfinite(held_output)) {
        SpeedPID_Reset();
        return 0.0f;
    }

    /* 饱和时允许积分向解除饱和的方向变化，并允许积分到达边界。 */
    if (candidate_output > SPEED_PID_OUTPUT_MAX && candidate > integral) {
        if (held_output < SPEED_PID_OUTPUT_MAX) {
            integral = LimitOutput(integral + (SPEED_PID_OUTPUT_MAX - held_output));
        }
    } else if (candidate_output < SPEED_PID_OUTPUT_MIN && candidate < integral) {
        if (held_output > SPEED_PID_OUTPUT_MIN) {
            integral = LimitOutput(integral + (SPEED_PID_OUTPUT_MIN - held_output));
        }
    } else {
        integral = candidate;
    }

    previous_error = error;
    has_previous_error = true;
    output = LimitOutput(proportional + integral + derivative);
#if STUDIO_TELEMETRY
    telemetry_sample = (SpeedPID_Sample){
        target_rpm, actual_rpm, error, proportional, integral, derivative, output
    };
#endif
    return output;
}

void SpeedPID_SetTarget(float target_rpm)
{
    if (!isfinite(target_rpm)) {
        target_rpm = 0.0f;
    } else if (target_rpm > SPEED_PID_TARGET_MAX) {
        target_rpm = SPEED_PID_TARGET_MAX;
    } else if (target_rpm < -SPEED_PID_TARGET_MAX) {
        target_rpm = -SPEED_PID_TARGET_MAX;
    }
    requested_rpm = target_rpm;
}

float SpeedPID_GetTarget(void)
{
    return requested_rpm;
}

float SpeedPID_GetOutput(void)
{
    return output;
}
