#include "sutp/sutp_uart.h"

#include <string.h>

void Sutp_Uart_Init(SutpUart *uart, const SutpUartPort *port)
{
    if (uart == NULL)
    {
        return;
    }
    memset(uart, 0, sizeof *uart);
    uart->port = port;
    uart->last_fault = SUTP_FAULT_NONE;
}

void Sutp_Uart_RxCommit(SutpUart *uart, uint16_t position)
{
    if (uart == NULL)
    {
        return;
    }
    if (position > SUTP_RX_BUFFER)
    {
        position = SUTP_RX_BUFFER;
    }

    /* 环形写位置折回时补一整圈，得到单调递增的绝对写指针。 */
    uint32_t written = uart->rx_written;
    const uint32_t base = written - (written % SUTP_RX_BUFFER);
    uint32_t candidate = base + position;
    if (candidate < written)
    {
        candidate += SUTP_RX_BUFFER;
    }
    if (candidate == written)
    {
        return;
    }

    /* 溢出处理：绝对指针之差等于容量时缓冲恰好装满（无覆盖）；超过容量说明
       DMA 已经回头覆盖了未消费数据，丢最旧的部分并计数。 */
    const uint32_t limit = SUTP_RX_BUFFER;
    if (candidate - uart->rx_read > limit)
    {
        ++uart->rx_overflow;
        const uint32_t discard = (candidate - uart->rx_read) - limit;
        uart->rx_read += discard;
        uart->rx_dropped += discard;
    }
    uart->rx_written = candidate;
}

void Sutp_Uart_RxResync(SutpUart *uart)
{
    if (uart == NULL)
    {
        return;
    }
    /* DMA 重新从 rx_ring[0] 开始时，把绝对指针移到下一个整圈边界，
       丢弃途中未消费的残片，避免把未到达的字节当成已到达。 */
    const uint32_t written = uart->rx_written;
    const uint32_t offset = written % SUTP_RX_BUFFER;
    const uint32_t next = (offset == 0U) ? written : written + (SUTP_RX_BUFFER - offset);
    uart->rx_written = next;
    uart->rx_read = next;
}

size_t Sutp_Uart_RxRead(SutpUart *uart, uint8_t *dst, size_t capacity)
{
    if (uart == NULL || dst == NULL)
    {
        return 0U;
    }
    const uint32_t read = uart->rx_read;
    const uint32_t available = uart->rx_written - read;
    const size_t take = (available < capacity) ? (size_t)available : capacity;
    if (take == 0U)
    {
        return 0U;
    }

    const size_t start = (size_t)(read % SUTP_RX_BUFFER);
    const size_t first = (SUTP_RX_BUFFER - start < take) ? (SUTP_RX_BUFFER - start) : take;
    memcpy(dst, uart->rx_ring + start, first);
    if (take > first)
    {
        memcpy(dst + first, uart->rx_ring, take - first);
    }
    uart->rx_read = read + (uint32_t)take;
    return take;
}

uint32_t Sutp_Uart_RxAvailable(const SutpUart *uart)
{
    if (uart == NULL)
    {
        return 0U;
    }
    return uart->rx_written - uart->rx_read;
}

static void DropOldest(SutpUart *uart)
{
    /* 两槽队列在满时，最旧的槽恰好就是 DMA 正在读的那一个，覆盖它会发出
       半新半旧的字节流。因此这里拒绝新帧而不是破坏在途帧；调用方会拿到
       false 并计数，Host 侧表现为该帧未发出。 */
    ++uart->tx_dropped;
}

bool Sutp_Uart_TxQueue(SutpUart *uart, const uint8_t *frame, uint16_t length)
{
    if (uart == NULL || frame == NULL || length == 0U || length > SUTP_UART_TX_SLOT_SIZE)
    {
        return false;
    }
    if (uart->tx_count >= SUTP_UART_TX_SLOTS)
    {
        DropOldest(uart);
        return false;
    }
    memcpy(uart->tx_slot[uart->tx_head], frame, length);
    uart->tx_slot_len[uart->tx_head] = length;
    uart->tx_head = (uint8_t)((uart->tx_head + 1U) % SUTP_UART_TX_SLOTS);
    uart->tx_count = (uint8_t)(uart->tx_count + 1U);
    return true;
}

static bool StartHead(SutpUart *uart)
{
    if (uart->tx_active || uart->tx_count == 0U || uart->port == NULL ||
        uart->port->start_tx == NULL)
    {
        return false;
    }
    const uint8_t slot = uart->tx_tail;
    uart->tx_active = true;
    if (!uart->port->start_tx(uart->tx_slot[slot], uart->tx_slot_len[slot]))
    {
        uart->tx_active = false;
        return false;
    }
    ++uart->tx_sent;
    return true;
}

void Sutp_Uart_TxPump(SutpUart *uart)
{
    if (uart == NULL || uart->tx_active)
    {
        return;
    }
    (void)StartHead(uart);
}

bool Sutp_Uart_TxComplete(SutpUart *uart)
{
    if (uart == NULL)
    {
        return false;
    }
    if (uart->tx_active)
    {
        uart->tx_tail = (uint8_t)((uart->tx_tail + 1U) % SUTP_UART_TX_SLOTS);
        uart->tx_active = false;
        if (uart->tx_count > 0U)
        {
            uart->tx_count = (uint8_t)(uart->tx_count - 1U);
        }
    }
    return StartHead(uart);
}

uint8_t Sutp_Uart_TxFreeSlots(const SutpUart *uart)
{
    if (uart == NULL)
    {
        return 0U;
    }
    return (uint8_t)(SUTP_UART_TX_SLOTS - uart->tx_count);
}

bool Sutp_Uart_TxIdle(const SutpUart *uart)
{
    if (uart == NULL)
    {
        return true;
    }
    return !uart->tx_active && uart->tx_count == 0U;
}

void Sutp_Uart_ReportFault(SutpUart *uart, SutpFaultClass fault)
{
    if (uart == NULL)
    {
        return;
    }
    uart->last_fault = fault;
    if ((unsigned int)fault < 5U)
    {
        ++uart->fault_count[(unsigned int)fault];
    }
}