#ifndef SUTP_TELEMETRY_H
#define SUTP_TELEMETRY_H

#include "sutp/sutp_config.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 四个 Schema 的采样快照，由 main.c 在采样点写入，发送时读最新值。
   不直接读外设寄存器：保持 PC 可编译，也不把控制模块拖进协议层。
   第一版一律使用全覆盖 present_mask（规范 5.4），因此这里不保存"字段是否
   有效"，无效数据由 system.State / system.Fault 表达。 */
typedef struct
{
    float quat[4];
    float accel[3];
    float gyro[3];
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    uint16_t rate_hz;

    float pid_target;
    float pid_actual;
    float pid_error;
    float pid_p;
    float pid_i;
    float pid_d;
    float pid_output;

    float motor_speed_rpm;
    int16_t motor_pwm_permille;
    int32_t motor_count;

    uint32_t uptime_ms;
    uint16_t system_state;
    bool fault;
} SutpTelemetryState;

void Sutp_Telemetry_Init(void);
SutpTelemetryState *Sutp_Telemetry_State(void);

/* 各 Schema 的采样序号（规范 6.4：每 Schema 独立）。 */
uint32_t Sutp_Telemetry_SampleSeq(uint16_t schema_id);

/* 生成一帧 DATA 负载。schema_id 1..4；返回负载字节数，0 表示参数错。 */
size_t Sutp_Telemetry_Build(uint16_t schema_id, uint8_t *payload, size_t capacity);

/* 按描述声明的 rate_hz 判断该 Schema 本次是否到期；内部推进调度时间。 */
bool Sutp_Telemetry_Due(uint16_t schema_id, uint32_t now_ms);

#endif