#ifndef PORT_HW_H
#define PORT_HW_H

#include <stdbool.h>
#include <stdint.h>

/* 协议与遥测模块用到的少数硬件操作，抽成接口后可在 PC 上编译自测。
   固件实现见 port_hw.c（HAL），PC 自测见 tests/protocol_selftest.c。 */

int64_t PortHw_Tick(void);
uint32_t PortHw_UniqueSeed(void);
/* USART1 发送空闲。 */
bool PortHw_UartTxIdle(void);
/* 异步发送；返回 false 表示启动失败。 */
bool PortHw_UartSend(const uint8_t *data, uint16_t length);
/* TB6612 STBY 是否为低。 */
bool PortHw_StandbyLow(void);
/* TIM5 微秒计数值，用于遥测帧时间戳。 */
uint32_t PortHw_Micros(void);
void PortHw_MicrosInit(void);

#endif