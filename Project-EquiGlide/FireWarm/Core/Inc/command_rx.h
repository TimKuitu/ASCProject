#ifndef COMMAND_RX_H
#define COMMAND_RX_H

#include <stdbool.h>
#include <stdint.h>

/* USART1 接收环形缓冲。单生产者（USART1 中断）单消费者（主循环）。
   256 B 在 115200 8N1 下约 22 ms 的线上数据，长于 20 ms 控制周期。 */
#define COMMAND_RX_CAPACITY 256U

void CommandRx_Init(void);
/* 中断里调用。返回 false 表示已满，调用方应标记接收故障。 */
bool CommandRx_Push(uint8_t byte);
/* 主循环调用。返回 false 表示当前为空。 */
bool CommandRx_Pop(uint8_t *byte);
void CommandRx_Flush(void);

#endif