#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

/* 左轮速度闭环。20 ms 一个控制拍：读编码器 → 算 rpm → 速度环 → PWM。
   右轮暂为开环占位，接入时把 Feedback/驱动部分换成两路即可。 */

#define MOTOR_CONTROL_PERIOD_MS 20U

void MotorControl_Init(void);
/* 主循环每轮调用；返回左轮累计编码器计数。 */
int64_t MotorControl_Poll(void);
/* 只能从主循环调用；0 立即进入待机。 */
void MotorControl_SetTarget(float rpm);
/* 正常停车，并清保护标志。 */
void MotorControl_Stop(void);
/* 保护动作：停车并置 fault，必须 Stop 才能恢复。 */
void MotorControl_Abort(void);
float MotorControl_GetActiveTarget(void);
int64_t MotorControl_GetEncoderCount(void);
float MotorControl_GetMeasuredRPM(void);
bool MotorControl_HasMeasuredRPM(void);
bool MotorControl_IsFaulted(void);
/* 读取并清除"本拍执行过控制律"标志，用于控制周期抖动统计。 */
bool MotorControl_TakeControlTick(void);

#endif
