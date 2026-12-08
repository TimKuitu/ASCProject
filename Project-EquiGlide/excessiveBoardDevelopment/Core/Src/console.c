#include "console.h"

#include "fixed_format.h"
#include "imu.h"
#include "motor.h"
#include "motor_control.h"
#include "mpu6500.h"
#include "serial_port.h"
#include "speed_pid.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define LINE_CAPACITY 32U
#define RX_BUDGET_PER_POLL 32U

static char line[LINE_CAPACITY];
static unsigned int line_length;
static bool discard_line;

static bool EqualsIgnoreCase(const char* a, const char* b) {
    while (*a != '\0' && *b != '\0') {
        if (toupper((unsigned char)*a) != toupper((unsigned char)*b)) {
            return false;
        }
        ++a;
        ++b;
    }
    return *a == '\0' && *b == '\0';
}

/* 匹配前缀（不区分大小写）并返回其后的参数起始位置。 */
static const char* ArgumentAfter(const char* text, const char* prefix) {
    while (*prefix != '\0') {
        if (toupper((unsigned char)*text) != toupper((unsigned char)*prefix)) {
            return NULL;
        }
        ++text;
        ++prefix;
    }
    while (*text == ' ') {
        ++text;
    }
    return text;
}

static bool ParseFloat(const char* text, float* value) {
    char* end;
    const float parsed = strtof(text, &end);
    while (*end == ' ') {
        ++end;
    }
    if (end == text || *end != '\0' || !isfinite(parsed)) {
        return false;
    }
    *value = parsed;
    return true;
}

static void Reply(const char* text) {
    (void)Serial_Write(text);
}

static void SendHelp(void) {
    Reply("CMD SPEED <rpm>  STOP  STATUS  MPU  HELP\r\n");
}

static void SendMpu(void) {
    Imu_Snapshot imu;
    char text[160];
    if (!Imu_GetSnapshot(&imu)) {
        snprintf(text, sizeof text, "MPU no data (imu=%s)\r\n", Imu_StatusText());
        Reply(text);
        return;
    }
    char values[6][16];
    for (unsigned int axis = 0U; axis < 3U; ++axis) {
        FixedFormat(values[axis], sizeof values[axis], imu.accel_g[axis], 2U);
        FixedFormat(values[3U + axis], sizeof values[3U + axis], imu.gyro_dps[axis], 2U);
    }
    char temperature[16];
    FixedFormat(temperature, sizeof temperature, imu.temperature_c, 1U);
    snprintf(text, sizeof text, "MPU a=(%s,%s,%s)g w=(%s,%s,%s)dps t=%sC\r\n", values[0],
             values[1], values[2], values[3], values[4], values[5], temperature);
    Reply(text);

    char roll[16];
    char pitch[16];
    char yaw[16];
    char dt[16];
    FixedFormat(roll, sizeof roll, imu.roll_deg, 1U);
    FixedFormat(pitch, sizeof pitch, imu.pitch_deg, 1U);
    FixedFormat(yaw, sizeof yaw, imu.yaw_deg, 1U);
    FixedFormat(dt, sizeof dt, imu.dt_ms, 2U);
    snprintf(text, sizeof text, "MPU att roll=%s pitch=%s yaw=%s n=%lu dt=%sms\r\n", roll, pitch,
             yaw, (unsigned long)imu.sample_count, dt);
    Reply(text);
}

static void SendStatus(void) {
    char text[160];
    float measured;
    const bool measured_valid = MotorControl_GetMeasuredRPM(&measured);
    char target[16];
    char actual[16];
    char pid[16];
    FixedFormat(target, sizeof target, SpeedPID_GetTarget(), 1U);
    FixedFormat(actual, sizeof actual, measured_valid ? measured : 0.0f, 1U);
    FixedFormat(pid, sizeof pid, SpeedPID_GetOutput(), 1U);
    snprintf(text, sizeof text, "STATUS motor tgt=%s act=%s%s pid=%s duty=%d fault=%u\r\n", target,
             actual, measured_valid ? "" : "?", pid, (int)Motor_GetSpeed(),
             MotorControl_IsFaulted() ? 1U : 0U);
    Reply(text);

    Imu_Snapshot imu;
    if (Imu_GetSnapshot(&imu)) {
        char roll[16];
        char pitch[16];
        char yaw[16];
        char dt[16];
        FixedFormat(roll, sizeof roll, imu.roll_deg, 1U);
        FixedFormat(pitch, sizeof pitch, imu.pitch_deg, 1U);
        FixedFormat(yaw, sizeof yaw, imu.yaw_deg, 1U);
        FixedFormat(dt, sizeof dt, imu.dt_ms, 2U);
        snprintf(text, sizeof text,
                 "STATUS imu=%s who=0x%02X n=%lu roll=%s pitch=%s yaw=%s dt=%sms err=%lu to=%lu\r\n",
                 Imu_StatusText(), (unsigned int)Mpu6500_GetWhoAmI(),
                 (unsigned long)imu.sample_count, roll, pitch, yaw, dt,
                 (unsigned long)imu.read_errors, (unsigned long)imu.read_timeouts);
    } else {
        snprintf(text, sizeof text, "STATUS imu=%s who=0x%02X no data\r\n", Imu_StatusText(),
                 (unsigned int)Mpu6500_GetWhoAmI());
    }
    Reply(text);

    snprintf(text, sizeof text, "STATUS uart rxovf=%lu txdrop=%lu\r\n",
             (unsigned long)Serial_GetRxOverflowCount(), (unsigned long)Serial_GetTxDropCount());
    Reply(text);
}

static void HandleSpeed(const char* argument) {
    float rpm;
    if (!ParseFloat(argument, &rpm)) {
        Reply("ERR SPEED NEEDS A NUMBER\r\n");
        return;
    }
    if (Imu_IsCalibrating()) {
        Reply("ERR BUSY IMU CALIBRATION\r\n");
        return;
    }
    if (fabsf(rpm) > CONSOLE_SPEED_MAX_RPM) {
        Reply("ERR SPEED OUT OF RANGE (|rpm| <= 150)\r\n");
        return;
    }
    if (MotorControl_IsFaulted()) {
        Reply("ERR MOTOR FAULT, SEND STOP FIRST\r\n");
        return;
    }
    MotorControl_SetTarget(rpm);
    char text[48];
    char value[16];
    FixedFormat(value, sizeof value, rpm, 1U);
    snprintf(text, sizeof text, "OK SPEED %s\r\n", value);
    Reply(text);
}

static void HandleCommand(const char* text) {
    if (EqualsIgnoreCase(text, "HELP")) {
        SendHelp();
        return;
    }
    if (EqualsIgnoreCase(text, "STATUS")) {
        SendStatus();
        return;
    }
    if (EqualsIgnoreCase(text, "MPU")) {
        SendMpu();
        return;
    }
    if (EqualsIgnoreCase(text, "STOP")) {
        MotorControl_Stop();
        Reply("OK STOP\r\n");
        return;
    }
    /* 旧命令兼容：test 启动原有自动试验序列。 */
    if (EqualsIgnoreCase(text, "TEST")) {
        MotorControl_StartTest();
        Reply("OK TEST\r\n");
        return;
    }
    const char* argument = ArgumentAfter(text, "SPEED ");
    if (argument == NULL) {
        /* 旧命令兼容：rpm <数值>。 */
        argument = ArgumentAfter(text, "RPM ");
    }
    if (argument != NULL) {
        HandleSpeed(argument);
        return;
    }
    Reply("ERR UNKNOWN, SEND HELP\r\n");
}

void Console_Init(void) {
    line_length = 0U;
    discard_line = false;
#if defined(VOFA_TELEMETRY) && VOFA_TELEMETRY
    /* 文本模式下给出一行上电自检结果；studio 二进制模式不混入文本。 */
    char text[64];
    snprintf(text, sizeof text, "BOOT imu=%s (send HELP)\r\n", Imu_StatusText());
    Reply(text);
#endif
}

void Console_Poll(void) {
    if (Serial_TakeRxFault()) {
        /* 与原实现一致：串口异常时立即停机并丢弃残行。 */
        line_length = 0U;
        discard_line = true;
        MotorControl_Abort();
        Reply("ERR UART\r\n");
        return;
    }

    /* 每轮限量解析，持续输入也不会长时间占用主循环。 */
    uint8_t byte;
    for (unsigned int budget = 0U; budget < RX_BUDGET_PER_POLL && Serial_ReadByte(&byte); ++budget) {
        if (byte == '\r' || byte == '\n') {
            if (!discard_line && line_length > 0U) {
                line[line_length] = '\0';
                HandleCommand(line);
            }
            line_length = 0U;
            discard_line = false;
        } else if (!discard_line) {
            if (line_length >= sizeof line - 1U || byte < ' ' || byte > '~') {
                discard_line = true;
            } else {
                line[line_length++] = (char)byte;
            }
        }
    }
}
