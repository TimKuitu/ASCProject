#include "motor_control.h"

#include "encoder.h"
#include "motor.h"
#include "speed_pid.h"

#include <math.h>

#define CONTROL_INTERVAL_MS 20U
#define CONTROL_MAX_INTERVAL_MS 60U
#define RPM_RAMP_PER_SECOND 60.0f
#define PWM_RAMP_PER_SECOND 100.0f
#define FEEDBACK_MAX_RPM 500.0f
#define REVERSE_MIN_STANDBY_MS 200U
#define REVERSE_SETTLE_MS 60U
#define REVERSE_TIMEOUT_MS 2000U
#define STANDSTILL_RPM 3.0f
#define WRONG_DIRECTION_RPM 5.0f
#define NO_MOTION_DUTY 10
#define NO_MOTION_TIMEOUT_MS 1000U
#define PID_TEST_HOLD_MS 5000U

static uint32_t last_sample_ms;
static int64_t last_sample_count;
static bool faulted;
static float measured_rpm;
static bool measured_rpm_valid;

bool MotorControl_GetMeasuredRPM(float *rpm) {
    *rpm = measured_rpm;
    return measured_rpm_valid;
}

bool MotorControl_IsFaulted(void) {
    return faulted;
}

#if MOTOR_OPEN_LOOP_TEST
static const struct
{
    uint32_t duration_ms;
    int16_t speed;
} open_loop_steps[] = {
        {2000U, 0},
        {3000U, 10},
        {2000U, 0},
        {3000U, 20},
        {2000U, 0},
        {3000U, -10},
        {2000U, 0},
        {3000U, -20},
};
static bool open_loop_running;
static unsigned int test_step;
static uint32_t test_step_ms;
#else
static float active_target;
static float pwm_request;
static int8_t last_drive_direction;
static uint32_t drive_stopped_ms;
static bool reversing;
static uint32_t reverse_started_ms;
static uint32_t reverse_last_motion_ms;
static bool watching_motion;
static uint32_t motion_watch_ms;

#if MOTOR_PID_TEST
static unsigned int test_stage;
static uint32_t test_step_ms;
#endif

static void StopDrive(uint32_t now) {
    if (Motor_GetSpeed() != 0) {
        Motor_Stop();
        drive_stopped_ms = now;
    }
}

static void ResetPIDDrive(uint32_t now) {
    StopDrive(now);
    SpeedPID_Reset();
    active_target = 0.0f;
    pwm_request = 0.0f;
    watching_motion = false;
}

static void StartReverse(uint32_t now) {
    ResetPIDDrive(now);
    reversing = true;
    reverse_started_ms = now;
    reverse_last_motion_ms = now;
}

static float Approach(float value, float goal, float max_step) {
    if (goal - value > max_step) {
        return value + max_step;
    }
    if (value - goal > max_step) {
        return value - max_step;
    }
    return goal;
}

static void UpdatePID(uint32_t now, float actual_rpm, float dt) {
    const float requested = SpeedPID_GetTarget();
    const int8_t direction = requested > 0.0f ? 1 : -1;
    const int16_t previous_pwm = Motor_GetSpeed();
    const bool changed_direction = last_drive_direction != 0 &&
                                   last_drive_direction != direction;

    if (changed_direction || reversing ||
        (last_drive_direction == 0 && direction * actual_rpm < -STANDSTILL_RPM)) {
        if (!reversing) {
            StartReverse(now);
        }
        /* STBY 期间等车轮接近停止，超过时限则保持待机。 */
        if (fabsf(actual_rpm) > STANDSTILL_RPM) {
            reverse_last_motion_ms = now;
        }
        if (now - reverse_started_ms >= REVERSE_TIMEOUT_MS) {
            MotorControl_Abort();
            return;
        }
        if (now - reverse_started_ms < REVERSE_MIN_STANDBY_MS ||
            now - drive_stopped_ms < REVERSE_MIN_STANDBY_MS ||
            now - reverse_last_motion_ms < REVERSE_SETTLE_MS) {
            return;
        }
        reversing = false;
        last_drive_direction = 0;
    }

    if (direction * actual_rpm < -WRONG_DIRECTION_RPM) {
        MotorControl_Abort();
        return;
    }

    if (direction * previous_pwm >= NO_MOTION_DUTY && fabsf(actual_rpm) <= STANDSTILL_RPM) {
        if (!watching_motion) {
            motion_watch_ms = now;
            watching_motion = true;
        } else if (now - motion_watch_ms >= NO_MOTION_TIMEOUT_MS) {
            MotorControl_Abort();
            return;
        }
    } else {
        watching_motion = false;
    }

    active_target = Approach(active_target, requested, RPM_RAMP_PER_SECOND * dt);
    const float output = SpeedPID_Calculate(active_target, actual_rpm, dt);
    /* 超速时撤掉驱动。反向驱动只由反向目标触发。 */
    pwm_request = direction * output > 0.0f
                          ? Approach(pwm_request, output, PWM_RAMP_PER_SECOND * dt)
                          : 0.0f;
    const int16_t next_pwm = (int16_t)(pwm_request + 0.5f * direction);
    if (next_pwm == 0) {
        StopDrive(now);
    } else {
        Motor_SetSpeed(next_pwm);
        last_drive_direction = direction;
    }
}
#endif

void MotorControl_Init(void) {
    SpeedPID_Init();
    MotorControl_Stop();
    last_sample_count = Encoder_GetCount();
    last_sample_ms = HAL_GetTick();
}

void MotorControl_Stop(void) {
    faulted = false;
    SpeedPID_SetTarget(0.0f);
#if MOTOR_OPEN_LOOP_TEST
    open_loop_running = false;
    Motor_Stop();
#else
    ResetPIDDrive(HAL_GetTick());
    reversing = false;
#if MOTOR_PID_TEST
    test_stage = 0U;
#endif
#endif
}

void MotorControl_Abort(void) {
    MotorControl_Stop();
    faulted = true;
}

void MotorControl_SetTarget(float rpm) {
    if (!isfinite(rpm)) {
        MotorControl_Abort();
        return;
    }
    if (rpm == 0.0f) {
        MotorControl_Stop();
        return;
    }
#if MOTOR_PID_DIRECTION_VERIFIED && !MOTOR_OPEN_LOOP_TEST
    if (!faulted) {
#if MOTOR_PID_TEST
        if (test_stage != 0U) {
            MotorControl_Stop();
        }
#endif
        const float previous_target = SpeedPID_GetTarget();
        if (previous_target != 0.0f && (previous_target > 0.0f) != (rpm > 0.0f)) {
            StartReverse(HAL_GetTick());
        }
        SpeedPID_SetTarget(rpm);
    }
#endif
}

void MotorControl_StartTest(void) {
    if (faulted) {
        return;
    }
#if MOTOR_OPEN_LOOP_TEST
    MotorControl_Stop();
    test_step = 0U;
    test_step_ms = HAL_GetTick();
    open_loop_running = true;
#elif MOTOR_PID_TEST && MOTOR_PID_DIRECTION_VERIFIED
    MotorControl_Stop();
    SpeedPID_SetTarget(30.0f);
    test_stage = 1U;
    test_step_ms = HAL_GetTick();
#endif
}

int64_t MotorControl_Poll(void) {
    const int64_t count = Encoder_GetCount();
    const uint32_t now = HAL_GetTick();
    const uint32_t elapsed = now - last_sample_ms;
    if (elapsed < CONTROL_INTERVAL_MS) {
        return count;
    }
    const int64_t delta = count - last_sample_count;
    last_sample_ms = now;
    last_sample_count = count;
    const bool invalid_transition = Encoder_TakeInvalidTransition();
    const float actual_rpm = Encoder_CalculateRPM(delta, elapsed);
    measured_rpm = actual_rpm;
    measured_rpm_valid = !invalid_transition && elapsed <= CONTROL_MAX_INTERVAL_MS &&
                         isfinite(actual_rpm) && fabsf(actual_rpm) <= FEEDBACK_MAX_RPM;

#if MOTOR_OPEN_LOOP_TEST
    (void)delta;
    if (open_loop_running) {
        if (invalid_transition || elapsed > CONTROL_MAX_INTERVAL_MS) {
            MotorControl_Abort();
        } else if (now - test_step_ms >= open_loop_steps[test_step].duration_ms) {
            ++test_step;
            test_step_ms = now;
            if (test_step < sizeof open_loop_steps / sizeof open_loop_steps[0]) {
                Motor_SetSpeed(open_loop_steps[test_step].speed);
            } else {
                MotorControl_Stop();
            }
        }
    }
#else
    if (SpeedPID_GetTarget() == 0.0f) {
        return count;
    }
    if (invalid_transition || elapsed > CONTROL_MAX_INTERVAL_MS ||
        !isfinite(actual_rpm) || fabsf(actual_rpm) > FEEDBACK_MAX_RPM) {
        MotorControl_Abort();
        return count;
    }
#if MOTOR_PID_TEST
    if (test_stage != 0U && now - test_step_ms >= PID_TEST_HOLD_MS) {
        if (test_stage == 2U) {
            MotorControl_Stop();
            return count;
        }
        SpeedPID_SetTarget(SPEED_TARGET_RPM);
        test_stage = 2U;
        test_step_ms = now;
    }
#endif
    UpdatePID(now, actual_rpm, (float)elapsed / 1000.0f);
#endif
    return count;
}

float MotorControl_GetActiveTarget(void) {
#if MOTOR_OPEN_LOOP_TEST
    return 0.0f;
#else
    return active_target;
#endif
}
