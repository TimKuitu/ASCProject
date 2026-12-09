#include "port_hw.h"

#include "main.h"
#include "usart.h"

int64_t PortHw_Tick(void)
{
    return (int64_t)HAL_GetTick();
}

uint32_t PortHw_UniqueSeed(void)
{
    return HAL_GetUIDw0() ^ HAL_GetUIDw1() ^ HAL_GetUIDw2();
}

bool PortHw_UartTxIdle(void)
{
    return huart1.gState == HAL_UART_STATE_READY;
}

bool PortHw_UartSend(const uint8_t *data, uint16_t length)
{
    return HAL_UART_Transmit_IT(&huart1, (uint8_t *)data, length) == HAL_OK;
}

bool PortHw_StandbyLow(void)
{
    return HAL_GPIO_ReadPin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_Pin) == GPIO_PIN_RESET;
}

void PortHw_MicrosInit(void)
{
    /* APB1 = HCLK 在 SystemClock_Config 中已确认；TIM5 不参与电机控制。 */
    __HAL_RCC_TIM5_CLK_ENABLE();
    TIM5->PSC = HAL_RCC_GetPCLK1Freq() / 1000000U - 1U;
    TIM5->ARR = UINT32_MAX;
    TIM5->EGR = TIM_EGR_UG;
    TIM5->CR1 = TIM_CR1_CEN;
}

uint32_t PortHw_Micros(void)
{
    return TIM5->CNT;
}