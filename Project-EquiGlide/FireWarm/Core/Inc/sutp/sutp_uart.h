#ifndef SUTP_UART_H
#define SUTP_UART_H

#include "sutp/sutp_config.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* USART1 传输层：RX 环形（DMA 循环写入）+ TX 单队列（DMA 逐帧发送）。
   本模块不含 HAL 调用，硬件由 SutpUartPort 提供，便于 PC 端自测。
   线程模型：生产者是 DMA/USART 中断（RxCommit），消费者是主循环（RxRead）；
   TX 生产者是主循环（TxQueue），消费者是 DMA 完成中断（TxComplete）。 */

#define SUTP_UART_TX_SLOTS 2u
#define SUTP_UART_TX_SLOT_SIZE SUTP_MAX_FRAME

/* 故障分级，对应 05-UART与实时性风险.md §5。 */
typedef enum
{
    SUTP_FAULT_NONE = 0,
    SUTP_FAULT_RX_OVERFLOW,     /* S1：丢最旧，继续收，不停车 */
    SUTP_FAULT_BAD_FRAME,       /* S2：坏帧，重同步，不停车 */
    SUTP_FAULT_IDLE,            /* S3：无输入，不停车 */
    SUTP_FAULT_LEASE            /* S4：租约失效，必须停车（仅 v1v2 构建产生） */
} SutpFaultClass;

typedef struct
{
    /* 把一段待发送字节装进 DMA（启动或续传）。返回 true 表示已接手。 */
    bool (*start_tx)(const uint8_t *data, uint16_t length);
    /* 读取微秒时间戳（TIM5）。 */
    uint32_t (*micros)(void);
    /* 当前毫秒计数（HAL_GetTick）。 */
    uint32_t (*tick)(void);
} SutpUartPort;

typedef struct
{
    const SutpUartPort *port;

    /* RX：DMA 直接写入 rx_ring，硬件写指针由 RxCommit 以绝对计数推进。 */
    uint8_t rx_ring[SUTP_RX_BUFFER];
    volatile uint32_t rx_written;   /* 中断侧：已提交的绝对写位置 */
    volatile uint32_t rx_read;      /* 主循环侧：已消费的绝对读位置 */
    uint16_t rx_last_pos;           /* 中断侧：上次上报的环形内位置 */
    uint32_t rx_overflow;           /* S1 计数 */
    uint32_t rx_dropped;            /* 因溢出丢弃的字节数 */

    /* TX：槽位在入队时已编码为整帧，DMA 只负责搬运。 */
    uint8_t tx_slot[SUTP_UART_TX_SLOTS][SUTP_UART_TX_SLOT_SIZE];
    uint16_t tx_slot_len[SUTP_UART_TX_SLOTS];
    volatile uint8_t tx_head;       /* 主循环写 */
    volatile uint8_t tx_tail;       /* 中断写 */
    volatile uint8_t tx_count;      /* 队列内待发帧数（含在途） */
    volatile bool tx_active;        /* DMA 正在发送 tail 槽 */
    uint32_t tx_dropped;            /* 队列满丢弃的帧数 */
    uint32_t tx_sent;               /* 已交给 DMA 的帧数 */

    SutpFaultClass last_fault;
    uint32_t fault_count[5];
} SutpUart;

void Sutp_Uart_Init(SutpUart *uart, const SutpUartPort *port);

/* 中断侧：上报 DMA 当前写位置（0..SUTP_RX_BUFFER，来自
   HAL_UARTEx_RxEventCallback 的 Size 参数）。内部换算成绝对计数并处理回绕。 */
void Sutp_Uart_RxCommit(SutpUart *uart, uint16_t position);
/* 错误恢复：DMA 重启后写位置从 0 开始，调用本函数丢弃残片并对齐绝对指针。 */
void Sutp_Uart_RxResync(SutpUart *uart);
/* 主循环侧：取出最多 capacity 字节。返回实际拷贝字节数。 */
size_t Sutp_Uart_RxRead(SutpUart *uart, uint8_t *dst, size_t capacity);
/* 主循环侧：当前可读字节数。 */
uint32_t Sutp_Uart_RxAvailable(const SutpUart *uart);

/* 主循环侧入队一帧；队列满时丢最旧并计数，返回 false。 */
bool Sutp_Uart_TxQueue(SutpUart *uart, const uint8_t *frame, uint16_t length);
/* 主循环侧推动队列：DMA 空闲时启动下一槽。 */
void Sutp_Uart_TxPump(SutpUart *uart);
/* 中断侧：DMA 完成一帧。芯片侧回调里调用。返回 true 表示已在内部启动下一帧。 */
bool Sutp_Uart_TxComplete(SutpUart *uart);
bool Sutp_Uart_TxIdle(const SutpUart *uart);
/* 队列剩余空槽数。发送方据此决定本轮能塞几帧，避免某类帧长期饿死。 */
uint8_t Sutp_Uart_TxFreeSlots(const SutpUart *uart);

/* 上述操作后的故障上报，只有 S4 需要调用方停车。 */
void Sutp_Uart_ReportFault(SutpUart *uart, SutpFaultClass fault);
static inline bool Sutp_FaultRequiresStop(SutpFaultClass fault)
{
    return fault == SUTP_FAULT_LEASE;
}

#endif