#ifndef SPEED_PID_H
#define SPEED_PID_H

#if STUDIO_TELEMETRY
#include <stdbool.h>

typedef struct {
    float target, actual, error, p, i, d, output;
} SpeedPID_Sample;

bool SpeedPID_GetSample(SpeedPID_Sample *sample);
#endif

#define SPEED_PID_KP          0.5f
#define SPEED_PID_KI          0.1f
#define SPEED_PID_KD          0.0f
#define SPEED_PID_OUTPUT_MAX  100.0f
#define SPEED_PID_OUTPUT_MIN (-100.0f)
#define SPEED_PID_TARGET_MAX  200.0f

void SpeedPID_Init(void);
/* 清除积分、微分历史和输出。目标由 SpeedPID_SetTarget 单独管理。 */
void SpeedPID_Reset(void);
float SpeedPID_Calculate(float target_rpm, float actual_rpm, float dt);
void SpeedPID_SetTarget(float target_rpm);
float SpeedPID_GetTarget(void);
float SpeedPID_GetOutput(void);

#endif
