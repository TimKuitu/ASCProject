#ifndef SERIAL_PORT_H
#define SERIAL_PORT_H

#include <stdbool.h>
#include <stdint.h>

/* USART1 的唯一文本收发通道：接收用字节中断，发送用队列 + 中断。 */
void Serial_Init(void);
/* 主循环调用：推进发送队列、处理接收错误恢复。 */
void Serial_Poll(void);

/* 非阻塞写：数据拷进发送队列；空间不足整段丢弃并返回 false。 */
bool Serial_Write(const char *text);
bool Serial_WriteBytes(const uint8_t *data, uint16_t length);

/* 取出一个已接收字节；无数据返回 false。 */
bool Serial_ReadByte(uint8_t *byte);

/* 返回并清除接收故障标志（调用方负责相应安全动作）。 */
bool Serial_TakeRxFault(void);

uint32_t Serial_GetRxOverflowCount(void);
uint32_t Serial_GetTxDropCount(void);

#endif
