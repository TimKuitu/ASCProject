#ifndef SUTP_DEVICE_H
#define SUTP_DEVICE_H

#include "sutp/sutp_descriptor.h"
#include "sutp/sutp_frame.h"
#include "sutp/sutp_uart.h"

#include <stdbool.h>
#include <stdint.h>

/* SUTP 设备会话：HELLO 重发、描述推送、DATA 门禁、COMMAND 忽略计数。
   时序全部基于 HAL_GetTick 毫秒（本工程 TIM10 未启动，见 C0.1 §05）。

   状态机（规范 7.3）：
     BOOT      上电即发 HELLO（device_id=0），此后禁止 DATA
     ACKED     收到 HELLO_ACK，改用分配的 device_id，推描述
     STREAMING 描述发完，开始按 schema 节奏发 DATA
     ORPHANED  握手预算耗尽，只允许继续发 HELLO，不推描述、不发 DATA  */

typedef enum
{
    SUTP_DEVICE_BOOT = 0,
    SUTP_DEVICE_ACKED,
    SUTP_DEVICE_STREAMING,
    SUTP_DEVICE_ORPHANED
} SutpDeviceState;

typedef struct
{
    SutpUart *uart;
    SutpFrameParser parser;
    SutpDescriptor descriptor;

    SutpDeviceState state;
    uint32_t device_id;         /* 当前对外使用的 id，握手前为 0 */
    uint32_t sequence;          /* 统一出站帧序号（跨帧类型共享） */
    uint32_t last_hello_ms;
    uint8_t hello_sent;         /* 首次 + 重发次数 */
    uint16_t next_chunk;        /* 下一个要发的 DESC_CHUNK 下标 */
    bool descriptor_open;       /* DESC_BEGIN 已发、DESC_END 未发 */
    bool descriptor_sent;
    uint32_t rx_last_ms;

    /* 诊断计数 */
    uint32_t command_ignored;
    uint32_t hello_ack_received;
    uint32_t descriptor_resend;

    /* 编码缓冲：TX 队列按值拷贝，因此单片复用这一块。 */
    uint8_t tx_buffer[SUTP_MAX_FRAME];
    uint8_t payload_buffer[SUTP_MAX_PAYLOAD];
} SutpDevice;

/* 初始化并立即装填（不阻塞）首帧 HELLO，满足 ≤100 ms 的首帧要求。 */
bool Sutp_Device_Boot(SutpDevice *device, SutpUart *uart, const char *descriptor_text,
                      uint32_t now_ms);
/* 主循环调用：HELLO 重发、描述续传、入站帧处理。 */
void Sutp_Device_Poll(SutpDevice *device, uint32_t now_ms);
/* 主循环调用：按 schema 节奏发 DATA（仅 STREAMING 态有效）。 */
void Sutp_Device_TelemetryPoll(SutpDevice *device, uint32_t now_ms);

/* 供中断侧复用：把 DMA 收到的字节喂进解析器。 */
void Sutp_Device_FeedRx(SutpDevice *device, const uint8_t *data, size_t length);

#endif