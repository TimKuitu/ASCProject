/* FireWarm USART bring-up test; STM32F401RET6. */
#ifndef __UART_TEST_H__
#define __UART_TEST_H__
#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 上电后调用一次：打开两路串口中断接收、打印横幅与自检结果。 */
void UartTest_Init(void);

/* 主循环里反复调用：心跳输出 + 运行指示灯翻转。 */
void UartTest_Poll(void);

/* USART1/USART2 中断服务程序里调用，参数是对应的 HAL 句柄。 */
void UartTest_IRQHandler(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif
#endif
