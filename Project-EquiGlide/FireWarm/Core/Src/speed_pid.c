#include "speed_pid.h"

#include <math.h>
#include <string.h>

static float requested_rpm;
static float integral;
static float previous_error;
static float output;
static bool has_previous_error;

/* active 是控制环唯一读取的快照，pending 由协议解析写入。
   控制环在主循环单线程里跑，提交点固定在 SpeedPID_Calculate 开头，
   因此这里不需要关中断。 */
static SpeedPIDParams params_active;
static SpeedPIDParams params_pending;
static uint32_t param_version;
static bool pending_valid;
static bool pending_integral_clear;
static bool params_from_runtime;

static SpeedPID_Sample telemetry_sample;

static float LimitOutput(float value)
{
    if (value > SPEED_PID_OUTPUT_MAX)
    {
        return SPEED_PID_OUTPUT_MAX;
    }
    if (value < SPEED_PID_OUTPUT_MIN)
    {
        return SPEED_PID_OUTPUT_MIN;
    }
    return value;
}

/* -0.0f 规范化为 +0.0f，保证协议位级比较不受符号零干扰。 */
static float NormalizeZero(float value)
{
    return value == 0.0f ? 0.0f : value;
}

static bool ParamInRange(float value, float maximum)
{
    return isfinite(value) && value >= 0.0f && value <= maximum;
}

void SpeedPID_Init(void)
{
    params_active.kp = SPEED_PID_KP;
    params_active.ki = SPEED_PID_KI;
    params_active.kd = SPEED_PID_KD;
    memset(&params_pending, 0, sizeof params_pending);
    param_version = 0U;
    pending_valid = false;
    pending_integral_clear = false;
    params_from_runtime = false;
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

bool SpeedPID_ApplyPendingParams(void)
{
    if (!pending_valid)
    {
        return false;
    }
    const SpeedPIDParams next = params_pending;
    const bool clear_integral = pending_integral_clear;

    params_active = next;
    pending_valid = false;
    pending_integral_clear = false;
    params_from_runtime = true;
    ++param_version;

    if (clear_integral)
    {
        /* 只清积分，不动 previous_error / output / target。 */
        integral = 0.0f;
    }
    return true;
}

float SpeedPID_Calculate(float target_rpm, float actual_rpm, float dt)
{
    /* 控制周期边界：本拍只用同一份参数快照。 */
    SpeedPID_ApplyPendingParams();
    const float kp = params_active.kp;
    const float ki = params_active.ki;
    const float kd = params_active.kd;

    if (!isfinite(target_rpm) || !isfinite(actual_rpm) || !isfinite(dt) ||
        dt <= 0.0f || target_rpm == 0.0f)
    {
        SpeedPID_Reset();
        return 0.0f;
    }

    const float error = target_rpm - actual_rpm;
    const float proportional = kp * error;
    const float derivative = (has_previous_error && kd != 0.0f)
                                     ? kd * (error - previous_error) / dt
                                     : 0.0f;
    const float next_integral = integral + ki * error * dt;
    if (!isfinite(proportional) || !isfinite(derivative) || !isfinite(next_integral))
    {
        SpeedPID_Reset();
        return 0.0f;
    }

    const float candidate = LimitOutput(next_integral);
    const float candidate_output = proportional + candidate + derivative;
    const float held_output = proportional + integral + derivative;
    if (!isfinite(candidate_output) || !isfinite(held_output))
    {
        SpeedPID_Reset();
        return 0.0f;
    }

    /* 抗积分饱和：饱和时只允许积分往解除饱和的方向走。 */
    if (candidate_output > SPEED_PID_OUTPUT_MAX && candidate > integral)
    {
        if (held_output < SPEED_PID_OUTPUT_MAX)
        {
            integral = LimitOutput(integral + (SPEED_PID_OUTPUT_MAX - held_output));
        }
    }
    else if (candidate_output < SPEED_PID_OUTPUT_MIN && candidate < integral)
    {
        if (held_output > SPEED_PID_OUTPUT_MIN)
        {
            integral = LimitOutput(integral + (SPEED_PID_OUTPUT_MIN - held_output));
        }
    }
    else
    {
        integral = candidate;
    }

    previous_error = error;
    has_previous_error = true;
    output = LimitOutput(proportional + integral + derivative);
    telemetry_sample = (SpeedPID_Sample){
            target_rpm, actual_rpm, error, proportional, integral, derivative, output};
    return output;
}

void SpeedPID_SetTarget(float target_rpm)
{
    if (!isfinite(target_rpm))
    {
        target_rpm = 0.0f;
    }
    else if (target_rpm > SPEED_PID_TARGET_MAX)
    {
        target_rpm = SPEED_PID_TARGET_MAX;
    }
    else if (target_rpm < -SPEED_PID_TARGET_MAX)
    {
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

bool SpeedPID_GetSample(SpeedPID_Sample *sample)
{
    if (!has_previous_error)
    {
        return false;
    }
    *sample = telemetry_sample;
    return true;
}

void SpeedPID_GetParams(SpeedPIDParams *params)
{
    *params = params_active;
}

uint32_t SpeedPID_GetParamVersion(void)
{
    return param_version;
}

bool SpeedPID_ParamsFromRuntime(void)
{
    return params_from_runtime;
}

bool SpeedPID_HasPendingParams(void)
{
    return pending_valid;
}

float SpeedPID_GetIntegral(void)
{
    return integral;
}

SpeedPIDApplyResult SpeedPID_SetParams(const SpeedPIDParams *params,
                                       uint32_t expected_version,
                                       unsigned int *bad_field)
{
    if (bad_field != NULL)
    {
        *bad_field = 0U;
    }
    if (params == NULL)
    {
        return SPEED_PID_APPLY_INVALID_NUMBER;
    }
    if (expected_version != param_version)
    {
        return SPEED_PID_APPLY_VERSION_CONFLICT;
    }
    /* 已有待生效参数时不静默覆盖，让上位机看到 SUPERSEDED 后重试。 */
    if (pending_valid)
    {
        return SPEED_PID_APPLY_SUPERSEDED;
    }

    const float candidate[3] = {params->kp, params->ki, params->kd};
    const float limits[3] = {SPEED_PID_KP_MAX, SPEED_PID_KI_MAX, SPEED_PID_KD_MAX};
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        if (!isfinite(candidate[i]) || candidate[i] < 0.0f)
        {
            if (bad_field != NULL)
            {
                *bad_field = i + 1U;
            }
            return SPEED_PID_APPLY_INVALID_NUMBER;
        }
    }
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        if (!ParamInRange(candidate[i], limits[i]))
        {
            if (bad_field != NULL)
            {
                *bad_field = i + 1U;
            }
            return SPEED_PID_APPLY_OUT_OF_RANGE;
        }
    }

    const float old_ki = params_active.ki;
    const float new_ki = NormalizeZero(candidate[1]);
    const float delta = fabsf(new_ki - old_ki);
    const float scale = fabsf(old_ki) > fabsf(new_ki) ? fabsf(old_ki) : fabsf(new_ki);
    pending_integral_clear = scale > 0.0f && delta > SPEED_PID_KI_RESET_RATIO * scale;

    params_pending.kp = NormalizeZero(candidate[0]);
    params_pending.ki = new_ki;
    params_pending.kd = NormalizeZero(candidate[2]);
    pending_valid = true;
    return SPEED_PID_APPLY_OK;
}
