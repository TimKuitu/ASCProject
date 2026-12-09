#include "motor_control.h"

#include "encoder.h"
#include "motor.h"
#include "speed_pid.h"

#include <math.h>

/* 采样间隔超过该值视为一次异常停顿，本拍放弃并报故障。 */
#define CONTROL_MAX_INTERVAL_MS 60U
/* 目标斜坡：防止上位机一步给到 60 rpm 时电机猛冲。 */
#define RPM_RAMP_PER_SECOND 120.0f
#define PWM_RAMP_PER_SECOND 200.0f
/* 反馈合法性上限；超过说明编码器噪声或计数异常。 */
#define FEEDBACK_MAX_RPM 500.0f
/* 换向保护：先让电机停稳再反转，避免电流冲击和方向误判。 */
#define REVERSE_MIN_STANDBY_MS 200U
#define REVERSE_SETTLE_MS 60U
#define REVERSE_TIMEOUT_MS 2000U
/* 判定"轮子已停"的转速阈值。 */
#define STANDSTILL_RPM 3.0f
/* 有占空比却完全不转超过这个时间 = 堵转/接线断开。 */
#define WRONG_DIRECTION_RPM 5.0f
#define NO_MOTION_DUTY 10
#define NO_MOTION_TIMEOUT_MS 1000U

static uint32_t last_sample_ms;
static int64_t last_sample_count;
static float active_target;
static float pwm_request;
static int8_t last_drive_direction;
static uint32_t drive_stopped_ms;
static bool reversing;
static uint32_t reverse_started_ms;
static uint32_t reverse_last_motion_ms;
static bool watching_motion;
static uint32_t motion_watch_ms;
static bool faulted;
static bool control_tick_pending;
static float measured_rpm;
static bool measured_rpm_valid;
static int64_t encoder_count_cached;

static void StopDrive(uint32_t now)
{
    if (Motor_GetSpeed(MOTOR_LEFT) != 0)
    {
        Motor_Stop(MOTOR_LEFT);
        drive_stopped_ms = now;
    }
}

static void ResetPIDDrive(uint32_t now)
{
    StopDrive(now);
    SpeedPID_Reset();
    active_target = 0.0f;
    pwm_request = 0.0f;
    watching_motion = false;
}

static void StartReverse(uint32_t now)
{
    ResetPIDDrive(now);
    reversing = true;
    reverse_started_ms = now;
    reverse_last_motion_ms = now;
}

static float Approach(float value, float goal, float max_step)
{
    if (goal - value > max_step)
    {
        return value + max_step;
    }
    if (value - goal > max_step)
    {
        return value - max_step;
    }
    return goal;
}

static void UpdatePID(uint32_t now, float actual_rpm, float dt)
{
    const float requested = SpeedPID_GetTarget();
    const int8_t direction = requested > 0.0f ? 1 : -1;
    const int16_t previous_pwm = Motor_GetSpeed(MOTOR_LEFT);
    const bool changed_direction = last_drive_direction != 0 &&
                                   last_drive_direction != direction;

    if (changed_direction || reversing ||
        (last_drive_direction == 0 && direction * actual_rpm < -STANDSTILL_RPM))
    {
        if (!reversing)
        {
            StartReverse(now);
        }
        /* STBY 期间等车轮接近停止，超过时限就放弃反转。 */
        if (fabsf(actual_rpm) > STANDSTILL_RPM)
        {
            reverse_last_motion_ms = now;
        }
        if (now - reverse_started_ms >= REVERSE_TIMEOUT_MS)
        {
            MotorControl_Abort();
            return;
        }
        if (now - reverse_started_ms < REVERSE_MIN_STANDBY_MS ||
            now - drive_stopped_ms < REVERSE_MIN_STANDBY_MS ||
            now - reverse_last_motion_ms < REVERSE_SETTLE_MS)
        {
            return;
        }
        reversing = false;
        last_drive_direction = 0;
    }

    /* 反馈方向与目标相反：接线或方向符号错了，立即停。 */
    if (direction * actual_rpm < -WRONG_DIRECTION_RPM)
    {
        MotorControl_Abort();
        return;
    }

    /* 已经有明显占空比，车轮却长时间不动：堵转或编码器断线。 */
    if (direction * previous_pwm >= NO_MOTION_DUTY && fabsf(actual_rpm) <= STANDSTILL_RPM)
    {
        if (!watching_motion)
        {
            motion_watch_ms = now;
            watching_motion = true;
        }
        else if (now - motion_watch_ms >= NO_MOTION_TIMEOUT_MS)
        {
            MotorControl_Abort();
            return;
        }
    }
    else
    {
        watching_motion = false;
    }

    active_target = Approach(active_target, requested, RPM_RAMP_PER_SECOND * dt);
    const float pid_output = SpeedPID_Calculate(active_target, actual_rpm, dt);
    /* 只允许朝目标方向出力；反向制动由换向流程负责。 */
    pwm_request = direction * pid_output > 0.0f
                          ? Approach(pwm_request, pid_output, PWM_RAMP_PER_SECOND * dt)
                          : 0.0f;
    const int16_t next_pwm = (int16_t)(pwm_request + 0.5f * direction);
    if (next_pwm == 0)
    {
        StopDrive(now);
    }
    else
    {
        Motor_SetSpeed(MOTOR_LEFT, next_pwm);
        last_drive_direction = direction;
    }
}

void MotorControl_Init(void)
{
    faulted = false;
    control_tick_pending = false;
    measured_rpm = 0.0f;
    measured_rpm_valid = false;
    last_drive_direction = 0;
    reversing = false;
    watching_motion = false;
    drive_stopped_ms = HAL_GetTick();
    SpeedPID_Init();
    MotorControl_Stop();
    encoder_count_cached = Encoder_GetCount(ENCODER_LEFT);
    last_sample_count = encoder_count_cached;
    last_sample_ms = HAL_GetTick();
}

void MotorControl_Stop(void)
{
    faulted = false;
    SpeedPID_SetTarget(0.0f);
    ResetPIDDrive(HAL_GetTick());
    reversing = false;
}

void MotorControl_Abort(void)
{
    MotorControl_Stop();
    faulted = true;
}

void MotorControl_SetTarget(float rpm)
{
    if (!isfinite(rpm))
    {
        MotorControl_Abort();
        return;
    }
    if (rpm == 0.0f)
    {
        MotorControl_Stop();
        return;
    }
    if (faulted)
    {
        return;
    }
    const float previous_target = SpeedPID_GetTarget();
    if (previous_target != 0.0f && (previous_target > 0.0f) != (rpm > 0.0f))
    {
        StartReverse(HAL_GetTick());
    }
    SpeedPID_SetTarget(rpm);
}

int64_t MotorControl_Poll(void)
{
    const int64_t count = Encoder_GetCount(ENCODER_LEFT);
    encoder_count_cached = count;
    const uint32_t now = HAL_GetTick();
    const uint32_t elapsed = now - last_sample_ms;
    if (elapsed < MOTOR_CONTROL_PERIOD_MS)
    {
        return count;
    }
    /* 控制周期边界：先提交新参数，本拍之后只用这份快照。 */
    SpeedPID_ApplyPendingParams();
    control_tick_pending = true;

    const int64_t delta = count - last_sample_count;
    last_sample_ms = now;
    last_sample_count = count;
    const bool invalid = Encoder_TakeInvalidTransition(ENCODER_LEFT);
    const float actual_rpm = Encoder_CalculateRPM(delta, elapsed);
    measured_rpm = actual_rpm;
    measured_rpm_valid = !invalid && elapsed <= CONTROL_MAX_INTERVAL_MS &&
                         isfinite(actual_rpm) && fabsf(actual_rpm) <= FEEDBACK_MAX_RPM;

    if (SpeedPID_GetTarget() == 0.0f)
    {
        return count;
    }
    if (!measured_rpm_valid)
    {
        MotorControl_Abort();
        return count;
    }
    UpdatePID(now, actual_rpm, (float)elapsed / 1000.0f);
    return count;
}

bool MotorControl_TakeControlTick(void)
{
    const bool result = control_tick_pending;
    control_tick_pending = false;
    return result;
}

float MotorControl_GetActiveTarget(void)
{
    return active_target;
}

int64_t MotorControl_GetEncoderCount(void)
{
    return encoder_count_cached;
}

float MotorControl_GetMeasuredRPM(void)
{
    return measured_rpm;
}

bool MotorControl_HasMeasuredRPM(void)
{
    return measured_rpm_valid;
}

bool MotorControl_IsFaulted(void)
{
    return faulted;
}
