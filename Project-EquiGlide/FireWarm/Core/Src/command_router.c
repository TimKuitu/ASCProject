#include "command_router.h"

#include "command_line.h"
#include "motor_control.h"
#include "pid_protocol.h"
#include "speed_pid.h"
#include "usart.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t ascii_commands;
static uint32_t ascii_blocked;

/* 串口调试用文本命令（115200 8N1，一次一行）：
     rpm <数值>  设定左轮目标转速，例如 rpm 30
     stop        停车（任何状态都有效，解除锁定除外）
     enc         打印左轮累计计数与实测 rpm
     pid         打印当前生效 Kp/Ki/Kd 与参数版本
   在线调参请用 SmartCar Studio，避免文本与二进制两套参数语义打架。 */

static void Print(const char *text)
{
    (void)HAL_UART_Transmit(&huart1, (const uint8_t *)text, (uint16_t)strlen(text), 20U);
}

static void PrintInt(const char *prefix, long value)
{
    char buffer[64];
    const int n = snprintf(buffer, sizeof buffer, "%s%ld\r\n", prefix, value);
    if (n > 0 && n < (int)sizeof buffer)
    {
        Print(buffer);
    }
}

static bool ParseNumber(const char *text, float *value)
{
    char *end = NULL;
    const float parsed = strtof(text, &end);
    if (end == text || *end != '\0')
    {
        return false;
    }
    *value = parsed;
    return true;
}

static void HandleCommand(const char *line)
{
    if (strcmp(line, "stop") == 0)
    {
        /* 任何模式下 stop 都有效；LATCHED 下不会解除锁定。 */
        MotorControl_Stop();
        ++ascii_commands;
        Print("ok stop\r\n");
        return;
    }
    if (!PidProtocol_AsciiControlAllowed())
    {
        /* LATCHED：拒绝控制命令，必须用 Studio 发 LEASE_RELEASE 才能恢复。 */
        ++ascii_blocked;
        Print("locked\r\n");
        return;
    }
    if (strncmp(line, "rpm ", 4U) == 0)
    {
        float rpm;
        if (ParseNumber(line + 4U, &rpm))
        {
            MotorControl_SetTarget(rpm);
            ++ascii_commands;
            Print(MotorControl_IsFaulted() ? "fault\r\n" : "ok rpm\r\n");
        }
        else
        {
            Print("bad number\r\n");
        }
        return;
    }
    if (strcmp(line, "enc") == 0)
    {
        ++ascii_commands;
        PrintInt("count=", (long)MotorControl_GetEncoderCount());
        PrintInt("rpm_x10=", (long)(MotorControl_GetMeasuredRPM() * 10.0f));
        return;
    }
    if (strcmp(line, "pid") == 0)
    {
        SpeedPIDParams params;
        SpeedPID_GetParams(&params);
        char buffer[80];
        const int n = snprintf(buffer, sizeof buffer, "kp=%.3f ki=%.3f kd=%.3f v=%lu\r\n",
                               (double)params.kp, (double)params.ki, (double)params.kd,
                               (unsigned long)SpeedPID_GetParamVersion());
        if (n > 0 && n < (int)sizeof buffer)
        {
            Print(buffer);
        }
        ++ascii_commands;
        return;
    }
    Print("?\r\n");
}

void CommandRouter_Init(void)
{
    ascii_commands = 0U;
    ascii_blocked = 0U;
    CommandLine_Reset();
}

bool CommandRouter_Feed(uint8_t byte)
{
    const PidProtocolByteResult route = PidProtocol_Feed(byte);
    if (route == PID_PROTO_BYTE_ASCII)
    {
        if (CommandLine_Feed(byte))
        {
            HandleCommand(CommandLine_Text());
            return true;
        }
        return false;
    }
    if (route == PID_PROTO_BYTE_FRAME_START || route == PID_PROTO_BYTE_FRAME_END)
    {
        /* 二进制帧边界：ASCII 行缓冲不得跨帧残留。 */
        CommandLine_Reset();
    }
    return false;
}

void CommandRouter_ResetLine(void)
{
    CommandLine_Reset();
}

uint32_t CommandRouter_AsciiCommands(void)
{
    return ascii_commands;
}

uint32_t CommandRouter_AsciiBlocked(void)
{
    return ascii_blocked;
}