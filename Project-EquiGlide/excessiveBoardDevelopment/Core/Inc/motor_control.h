#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>
#include <stdbool.h>

/* 最近一次控制周期的实测转速（RPM），供串口/遥测使用。 */
bool MotorControl_GetMeasuredRPM(float* rpm);
/* 保护触发（编码器/反向/失速/换向超时/串口异常）后为 true，STOP 复位。 */
bool MotorControl_IsFaulted(void);

#ifndef MOTOR_OPEN_LOOP_TEST
#define MOTOR_OPEN_LOOP_TEST 0
#endif
#ifndef MOTOR_PID_TEST
#define MOTOR_PID_TEST 0
#endif

/* 用开环验证当前接线在两个方向的反馈符号之后才改成 1。 */
#ifndef MOTOR_PID_DIRECTION_VERIFIED
#define MOTOR_PID_DIRECTION_VERIFIED 1
#endif

#define SPEED_TARGET_RPM 50.0f

#if MOTOR_OPEN_LOOP_TEST && MOTOR_PID_TEST
#error "Open-loop and PID tests cannot be enabled together"
#endif

void MotorControl_Init(void);
int64_t MotorControl_Poll(void);
/* 只能从主循环调用。零目标立即进入待机。 */
void MotorControl_SetTarget(float rpm);
void MotorControl_Stop(void);
void MotorControl_Abort(void);
void MotorControl_StartTest(void);
float MotorControl_GetActiveTarget(void);

#endif
