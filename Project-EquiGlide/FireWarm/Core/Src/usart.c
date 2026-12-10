/* FireWarm hardware configuration; no application code or motor start. */
#include "usart.h"

UART_HandleTypeDef huart1, huart2;

/* USART1 RX/TX 走 DMA。DMA2_Stream0 已给 ADC，这里用 Stream5（RX）与
   Stream7（TX），两者都是通道 4，符合 F401 的 DMA2 请求映射。 */
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart1_tx;

static void uart1_dma_init(void)
{
    __HAL_RCC_DMA2_CLK_ENABLE();

    hdma_usart1_rx.Instance = DMA2_Stream5;
    hdma_usart1_rx.Init.Channel = DMA_CHANNEL_4;
    hdma_usart1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_usart1_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart1_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart1_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart1_rx.Init.Mode = DMA_CIRCULAR;
    hdma_usart1_rx.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_usart1_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart1_rx) != HAL_OK)
    {
        Error_Handler();
    }

    hdma_usart1_tx.Instance = DMA2_Stream7;
    hdma_usart1_tx.Init.Channel = DMA_CHANNEL_4;
    hdma_usart1_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_usart1_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart1_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart1_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart1_tx.Init.Mode = DMA_NORMAL;
    hdma_usart1_tx.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_usart1_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart1_tx) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_NVIC_SetPriority(DMA2_Stream5_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(DMA2_Stream5_IRQn);
    HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);
}

static void uart_init(UART_HandleTypeDef *h, USART_TypeDef *inst, uint32_t baud)
{
  h->Instance = inst; h->Init.BaudRate = baud; h->Init.WordLength = UART_WORDLENGTH_8B;
  h->Init.StopBits = UART_STOPBITS_1; h->Init.Parity = UART_PARITY_NONE;
  h->Init.Mode = UART_MODE_TX_RX; h->Init.HwFlowCtl = UART_HWCONTROL_NONE;
  h->Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(h) != HAL_OK) Error_Handler();
}
void MX_USART1_UART_Init(void)
{
  uart1_dma_init();
  uart_init(&huart1, USART1, 115200);
}
void MX_USART2_UART_Init(void) { uart_init(&huart2, USART2, 9600); }
void HAL_UART_MspInit(UART_HandleTypeDef *h)
{
  GPIO_InitTypeDef io = {0};
  io.Mode = GPIO_MODE_AF_PP; io.Pull = GPIO_NOPULL; io.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  if (h->Instance == USART1) {
    __HAL_RCC_USART1_CLK_ENABLE(); __HAL_RCC_GPIOA_CLK_ENABLE();
    io.Pin = CH340_TX_Pin | CH340_RX_Pin; io.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA,&io);
    /* 接收用中断 + 环形缓冲；优先级低于控制相关中断。
       SUTP 构建下接收走 DMA，USART1 中断只处理 IDLE 与错误。 */
    HAL_NVIC_SetPriority(USART1_IRQn, 7, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    __HAL_LINKDMA(h, hdmarx, hdma_usart1_rx);
    __HAL_LINKDMA(h, hdmatx, hdma_usart1_tx);
  } else if (h->Instance == USART2) {
    __HAL_RCC_USART2_CLK_ENABLE(); __HAL_RCC_GPIOA_CLK_ENABLE();
    io.Pin = BT_TX_Pin | BT_RX_Pin; io.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA,&io);
  }
}
void HAL_UART_MspDeInit(UART_HandleTypeDef *h)
{
  if (h->Instance == USART1) {
    __HAL_RCC_USART1_CLK_DISABLE(); HAL_GPIO_DeInit(GPIOA, CH340_TX_Pin | CH340_RX_Pin);
  } else if (h->Instance == USART2) {
    __HAL_RCC_USART2_CLK_DISABLE(); HAL_GPIO_DeInit(GPIOA, BT_TX_Pin | BT_RX_Pin);
  }
}
