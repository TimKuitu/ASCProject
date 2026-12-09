#ifndef PID_PROTOCOL_H
#define PID_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

/* SmartCar Studio v2 调参协议（与 v1 遥测共用 USART1）。
   帧骨架：A5 5A | ver=2 | cmd | len(u16) | seq(u32) | session(u32) | payload | crc16。 */

#define PID_PROTO_VERSION 2U
#define PID_PROTO_MAGIC0 0xA5U
#define PID_PROTO_MAGIC1 0x5AU
#define PID_PROTO_HEADER_SIZE 14U
#define PID_PROTO_OVERHEAD 16U
#define PID_PROTO_MAX_PAYLOAD 64U
#define PID_PROTO_MAX_FRAME (PID_PROTO_OVERHEAD + PID_PROTO_MAX_PAYLOAD)

#define PID_CMD_HELLO 0x01U
#define PID_CMD_CAPS 0x02U
#define PID_CMD_PID_READ 0x03U
#define PID_CMD_PID_SET 0x04U
#define PID_CMD_HEARTBEAT 0x05U
#define PID_CMD_LEASE_ACQUIRE 0x06U
#define PID_CMD_LEASE_RELEASE 0x07U
#define PID_CMD_ESTOP 0x08U
#define PID_CMD_TIMING 0x09U
#define PID_CMD_TIMING_DETAIL 0x0AU

#define PID_CMD_HELLO_ACK 0x81U
#define PID_CMD_CAPS_ACK 0x82U
#define PID_CMD_PID_VALUES 0x83U
#define PID_CMD_PID_ACK 0x84U
#define PID_CMD_PID_NACK 0x85U
#define PID_CMD_HEARTBEAT_ACK 0x86U
#define PID_CMD_LEASE_ACK 0x87U
#define PID_CMD_ESTOP_ACK 0x88U
#define PID_CMD_TIMING_STATS 0x89U
#define PID_CMD_TIMING_DETAIL_ACK 0x8AU
#define PID_CMD_ERROR 0x8FU

#define PID_REJECT_INVALID_NUMBER 1U
#define PID_REJECT_OUT_OF_RANGE 2U
#define PID_REJECT_VERSION_CONFLICT 3U
#define PID_REJECT_UNKNOWN_CONTROLLER 4U
#define PID_REJECT_SUPERSEDED 5U
#define PID_REJECT_INTERNAL 6U

#define PID_ERROR_BAD_VERSION 1U
#define PID_ERROR_BAD_LENGTH 2U
#define PID_ERROR_UNKNOWN_COMMAND 3U
#define PID_ERROR_BAD_SESSION 4U
#define PID_ERROR_BAD_LEASE 5U
#define PID_ERROR_LEASE_LATCHED 6U
#define PID_ERROR_UNSUPPORTED 7U
#define PID_ERROR_INTERNAL 8U

/* 锁定态 LEASE_RELEASE 的 ERROR.detail 失败位图。 */
#define PID_RELEASE_UNSAFE_LEASE (1U << 0)
#define PID_RELEASE_UNSAFE_TARGET (1U << 1)
#define PID_RELEASE_UNSAFE_PWM (1U << 2)
#define PID_RELEASE_UNSAFE_STBY (1U << 3)

#define PID_CAPS_FLAG_RUNTIME_PARAMS (1U << 0)
#define PID_CAPS_FLAG_CONTROL_LEASE (1U << 1)
#define PID_CAPS_FLAG_REQUEST_DEDUP (1U << 2)
#define PID_CAPS_FLAG_ESTOP (1U << 3)
#define PID_CAPS_FLAG_UNIFIED_READ (1U << 4)
#define PID_CAPS_FLAGS_ALL (PID_CAPS_FLAG_RUNTIME_PARAMS | PID_CAPS_FLAG_CONTROL_LEASE | \
                            PID_CAPS_FLAG_REQUEST_DEDUP | PID_CAPS_FLAG_ESTOP |          \
                            PID_CAPS_FLAG_UNIFIED_READ)

#define PID_PROTOCOL_LEASE_TIMEOUT_MS 1500U
#define PID_PROTOCOL_HEARTBEAT_PERIOD_MS 500U
#define PID_PROTOCOL_CONTROL_PERIOD_MS 20U
#define PID_PROTOCOL_FIRMWARE_VERSION ((1U << 16) | (0U << 8) | 0U)

typedef enum
{
    PID_PROTO_BYTE_ASCII = 0,
    PID_PROTO_BYTE_CONSUMED,
    PID_PROTO_BYTE_FRAME_START,
    PID_PROTO_BYTE_FRAME_END
} PidProtocolByteResult;

void PidProtocol_Init(void);
/* 唯一字节入口：返回该字节属于 ASCII 行还是构成帧边界。 */
PidProtocolByteResult PidProtocol_Feed(uint8_t byte);
/* 主循环调用：帧超时、SET ACK、租约超时、发送队列。 */
void PidProtocol_Poll(void);
/* CRC 校验通过后的命令分派入口，也供 PC 端离线测试直接调用。 */
void PidProtocol_HandleFrame(const uint8_t *frame, unsigned int length);
/* 读取并清除"刚进入/离开二进制帧，ASCII 行缓冲必须清空"标志。 */
bool PidProtocol_TakeLineReset(void);
uint32_t PidProtocol_SessionId(void);
bool PidProtocol_IsLeased(void);
bool PidProtocol_IsLatched(void);
bool PidProtocol_AsciiControlAllowed(void);
uint32_t PidProtocol_LeaseRemainingMs(void);
/* 串口接收故障后丢弃半帧。 */
void PidProtocol_LostRxReset(void);

#endif