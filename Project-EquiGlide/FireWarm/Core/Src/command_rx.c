#include "command_rx.h"

static volatile uint8_t buffer[COMMAND_RX_CAPACITY];
static volatile unsigned int head;
static volatile unsigned int tail;

void CommandRx_Init(void)
{
    head = 0U;
    tail = 0U;
}

bool CommandRx_Push(uint8_t byte)
{
    const unsigned int next = (head + 1U) % COMMAND_RX_CAPACITY;
    if (next == tail)
    {
        return false;
    }
    buffer[head] = byte;
    head = next;
    return true;
}

bool CommandRx_Pop(uint8_t *byte)
{
    if (tail == head)
    {
        return false;
    }
    *byte = buffer[tail];
    tail = (tail + 1U) % COMMAND_RX_CAPACITY;
    return true;
}

void CommandRx_Flush(void)
{
    tail = head;
}