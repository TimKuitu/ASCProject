#ifndef SPEED_PID_H
#define SPEED_PID_H

#include <stdbool.h>
#include <stdint.h>

/* 单路速度环。当前只用于左轮；右轮接入时复制一份状态即可。
   公式：output = Kp*e + Ki*∫e dt + Kd*de/dt，
   Kd 默认为 0（纯 PI），需要抑制超调时再打开。 */

typedef struct
{
    float target;
    float actual;
    float error;
    float p;
    float i;
    float d;
    float output;
} SpeedPID_Sample;

typedef struct
{
    float kp;
    float ki;
    float kd;
} SpeedPIDParams;

/* 编译期默认值，建议先用默认值跑通，再用 Studio 在线调。 */
#define SPEED_PID_KP 0.8f
#define SPEED_PID_KI 0.3f
#define SPEED_PID_KD 0.0f
/* CAPS 声明的可调上限，写入越界会被拒绝。 */
#define SPEED_PID_KP_MAX 20.0f
#define SPEED_PID_KI_MAX 20.0f
#define SPEED_PID_KD_MAX 10.0f
/* 输出即占空比百分比，与 Motor_SetSpeed 的量纲一致。 */
#define SPEED_PID_OUTPUT_MAX 100.0f
#define SPEED_PID_OUTPUT_MIN (-100.0f)
#define SPEED_PID_TARGET_MAX 200.0f
/* Ki 相对变化超过该比例时清积分，避免旧积分顶着新参数冲出去。 */
#define SPEED_PID_KI_RESET_RATIO 0.01f

/* 与协议拒绝码对齐：1 非法数值，2 超范围，3 版本冲突，5 已被占用。 */
typedef enum
{
    SPEED_PID_APPLY_OK = 0,
    SPEED_PID_APPLY_INVALID_NUMBER = 1,
    SPEED_PID_APPLY_OUT_OF_RANGE = 2,
    SPEED_PID_APPLY_VERSION_CONFLICT = 3,
    SPEED_PID_APPLY_SUPERSEDED = 5
} SpeedPIDApplyResult;

void SpeedPID_Init(void);
/* 清积分、微分历史和输出；目标由 SpeedPID_SetTarget 单独管理。 */
void SpeedPID_Reset(void);
float SpeedPID_Calculate(float target_rpm, float actual_rpm, float dt);
void SpeedPID_SetTarget(float target_rpm);
float SpeedPID_GetTarget(void);
float SpeedPID_GetOutput(void);
bool SpeedPID_GetSample(SpeedPID_Sample *sample);

void SpeedPID_GetParams(SpeedPIDParams *params);
uint32_t SpeedPID_GetParamVersion(void);
/* 默认值来源返回 false；至少成功应用过一次运行时参数后返回 true。 */
bool SpeedPID_ParamsFromRuntime(void);
bool SpeedPID_HasPendingParams(void);
float SpeedPID_GetIntegral(void);

/* 校验并暂存参数。失败时 active 参数不变。
   bad_field 可为 NULL：1=Kp，2=Ki，3=Kd。 */
SpeedPIDApplyResult SpeedPID_SetParams(const SpeedPIDParams *params,
                                       uint32_t expected_version,
                                       unsigned int *bad_field);
/* 控制周期边界调用，返回 true 表示新参数在此刻生效。 */
bool SpeedPID_ApplyPendingParams(void);

#endif
