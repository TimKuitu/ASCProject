#ifndef SUTP_HW_H
#define SUTP_HW_H

#include "sutp/sutp_device.h"
#include "sutp/sutp_uart.h"

#include <stdbool.h>

/* 固件侧胶水：把 SutpUart / SutpDevice 接到 USART1 的 DMA 与中断上。
   SUTP v1 是本固件唯一协议。 */

/* 启动 RX DMA（循环 + IDLE）并完成设备初始化。now_ms 由调用方给 HAL_GetTick。
   HELLO 在函数返回前已入队，满足上电 ≤100 ms 首帧要求。 */
bool SutpHw_Start(uint32_t now_ms);

/* 主循环：搬 RX 到解析器、推动握手与遥测、泵 TX 队列。 */
void SutpHw_Poll(void);

/* 中断回调入口，供 stm32f4xx_it.c 的 IDLE 分支与 DMA 完成调用。 */
SutpUart *SutpHw_Uart(void);
bool SutpHw_TxComplete(void);
void SutpHw_RxEvent(uint16_t position);
void SutpHw_OnError(uint32_t error_code);

/* 诊断：累计计数。 */
uint32_t SutpHw_AcceptedFrames(void);
uint32_t SutpHw_TxFrames(void);

#endif
