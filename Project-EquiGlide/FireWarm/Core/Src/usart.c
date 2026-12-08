/* FireWarm hardware configuration; no application code or motor start. */
#include "usart.h"

UART_HandleTypeDef huart1, huart2;
static void uart_init(UART_HandleTypeDef *h, USART_TypeDef *inst, uint32_t baud)
{
  h->Instance = inst; h->Init.BaudRate = baud; h->Init.WordLength = UART_WORDLENGTH_8B;
  h->Init.StopBits = UART_STOPBITS_1; h->Init.Parity = UART_PARITY_NONE;
  h->Init.Mode = UART_MODE_TX_RX; h->Init.HwFlowCtl = UART_HWCONTROL_NONE;
  h->Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(h) != HAL_OK) Error_Handler();
}
void MX_USART1_UART_Init(void) { uart_init(&huart1, USART1, 115200); }
void MX_USART2_UART_Init(void) { uart_init(&huart2, USART2, 9600); }
void HAL_UART_MspInit(UART_HandleTypeDef *h)
{
  GPIO_InitTypeDef io = {0};
  io.Mode = GPIO_MODE_AF_PP; io.Pull = GPIO_NOPULL; io.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  if (h->Instance == USART1) {
    __HAL_RCC_USART1_CLK_ENABLE(); __HAL_RCC_GPIOA_CLK_ENABLE();
    io.Pin = CH340_TX_Pin | CH340_RX_Pin; io.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA,&io);
    /* 串口自测用中断接收：优先级低于编码器/ADC，避免打断控制环。 */
    HAL_NVIC_SetPriority(USART1_IRQn, 7, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
  } else if (h->Instance == USART2) {
    __HAL_RCC_USART2_CLK_ENABLE(); __HAL_RCC_GPIOA_CLK_ENABLE();
    io.Pin = BT_TX_Pin | BT_RX_Pin; io.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA,&io);
    HAL_NVIC_SetPriority(USART2_IRQn, 8, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
  }
}
void HAL_UART_MspDeInit(UART_HandleTypeDef *h)
{
  if (h->Instance == USART1) {
    __HAL_RCC_USART1_CLK_DISABLE(); HAL_GPIO_DeInit(GPIOA, CH340_TX_Pin | CH340_RX_Pin);
    HAL_NVIC_DisableIRQ(USART1_IRQn);
  } else if (h->Instance == USART2) {
    __HAL_RCC_USART2_CLK_DISABLE(); HAL_GPIO_DeInit(GPIOA, BT_TX_Pin | BT_RX_Pin);
    HAL_NVIC_DisableIRQ(USART2_IRQn);
  }
}
