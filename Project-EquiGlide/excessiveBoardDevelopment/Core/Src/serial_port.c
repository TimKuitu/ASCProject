#include "serial_port.h"

#include "usart.h"

#include <string.h>

#define RX_CAPACITY 64U
#define TX_CAPACITY 512U

static uint8_t rx_byte;
static volatile uint8_t rx_ring[RX_CAPACITY];
static volatile unsigned int rx_head;
static volatile unsigned int rx_tail;
static volatile bool rx_fault;
static volatile uint32_t rx_overflow_count;

static uint8_t tx_ring[TX_CAPACITY];
static volatile unsigned int tx_head;
static volatile unsigned int tx_tail;
static volatile uint16_t tx_in_flight;
static volatile bool tx_busy;
static volatile uint32_t tx_drop_count;

static unsigned int TxUsed(void) {
    const unsigned int head = tx_head;
    const unsigned int tail = tx_tail;
    return head >= tail ? head - tail : TX_CAPACITY - tail + head;
}

static void TxKick(void) {
    if (tx_busy) {
        return;
    }
    const unsigned int tail = tx_tail;
    const unsigned int head = tx_head;
    if (head == tail) {
        return;
    }
    /* 每次只发到环形缓冲末尾，避免跨回绕拷贝。 */
    const unsigned int contiguous = head > tail ? head - tail : TX_CAPACITY - tail;
    if (HAL_UART_Transmit_IT(&huart1, &tx_ring[tail], (uint16_t)contiguous) == HAL_OK) {
        tx_in_flight = (uint16_t)contiguous;
        tx_busy = true;
    }
}

void Serial_Init(void) {
    if (HAL_UART_Receive_IT(&huart1, &rx_byte, 1U) != HAL_OK) {
        Error_Handler();
    }
}

void Serial_Poll(void) {
    if (rx_fault) {
        /* 串口错误或丢字节时丢弃缓冲并重新挂接收，由上层决定是否停机。 */
        __disable_irq();
        rx_tail = rx_head;
        __enable_irq();
        if (huart1.RxState == HAL_UART_STATE_READY) {
            __HAL_UART_CLEAR_OREFLAG(&huart1);
            if (HAL_UART_Receive_IT(&huart1, &rx_byte, 1U) != HAL_OK) {
                rx_fault = true;
            }
        }
    }
    TxKick();
}

bool Serial_WriteBytes(const uint8_t *data, uint16_t length) {
    if (data == NULL || length == 0U) {
        return true;
    }
    if (TX_CAPACITY - TxUsed() < (unsigned int)length + 1U) {
        ++tx_drop_count;
        return false;
    }
    for (uint16_t i = 0U; i < length; ++i) {
        tx_ring[tx_head] = data[i];
        tx_head = (tx_head + 1U) % TX_CAPACITY;
    }
    return true;
}

bool Serial_Write(const char *text) {
    if (text == NULL) {
        return true;
    }
    const size_t length = strlen(text);
    if (length > UINT16_MAX) {
        return false;
    }
    return Serial_WriteBytes((const uint8_t *)text, (uint16_t)length);
}

bool Serial_ReadByte(uint8_t *byte) {
    if (byte == NULL || rx_tail == rx_head) {
        return false;
    }
    *byte = rx_ring[rx_tail];
    rx_tail = (rx_tail + 1U) % RX_CAPACITY;
    return true;
}

bool Serial_TakeRxFault(void) {
    if (!rx_fault) {
        return false;
    }
    rx_fault = false;
    return true;
}

uint32_t Serial_GetRxOverflowCount(void) {
    return rx_overflow_count;
}

uint32_t Serial_GetTxDropCount(void) {
    return tx_drop_count;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart != &huart1 || huart->ErrorCode != HAL_UART_ERROR_NONE) {
        return;
    }
    const unsigned int next = (rx_head + 1U) % RX_CAPACITY;
    if (next == rx_tail) {
        ++rx_overflow_count;
        rx_fault = true;
    } else {
        rx_ring[rx_head] = rx_byte;
        rx_head = next;
    }
    if (HAL_UART_Receive_IT(huart, &rx_byte, 1U) != HAL_OK) {
        rx_fault = true;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart == &huart1) {
        rx_fault = true;
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart != &huart1) {
        return;
    }
    tx_tail = (tx_tail + tx_in_flight) % TX_CAPACITY;
    tx_in_flight = 0U;
    tx_busy = false;
}
