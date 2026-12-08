/* FireWarm hardware configuration; no application code or motor start. */
#include "adc.h"

ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

void MX_ADC1_Init(void)
{
  ADC_ChannelConfTypeDef ch = {0};
  /* MCUs ranks 1..8: TRACK_0..7, rank 9: ADC_BAT. */
  static const uint32_t ranks[9] = {
    ADC_CHANNEL_10, ADC_CHANNEL_11, ADC_CHANNEL_12, ADC_CHANNEL_13,
    ADC_CHANNEL_14, ADC_CHANNEL_15, ADC_CHANNEL_1, ADC_CHANNEL_9, ADC_CHANNEL_8
  };
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.NbrOfDiscConversion = 0;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 9;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();
  ch.SamplingTime = ADC_SAMPLETIME_84CYCLES;
  for (uint32_t i = 0; i < 9U; ++i) {
    ch.Channel = ranks[i]; ch.Rank = i + 1U;
    if (HAL_ADC_ConfigChannel(&hadc1, &ch) != HAL_OK) Error_Handler();
  }
}

void HAL_ADC_MspInit(ADC_HandleTypeDef *h)
{
  GPIO_InitTypeDef io = {0};
  if (h->Instance != ADC1) return;
  __HAL_RCC_ADC1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE();
  io.Mode = GPIO_MODE_ANALOG; io.Pull = GPIO_NOPULL;
  io.Pin = TRACK_0_Pin | TRACK_1_Pin | TRACK_2_Pin | TRACK_3_Pin | TRACK_4_Pin | TRACK_5_Pin;
  HAL_GPIO_Init(GPIOC, &io);
  io.Pin = TRACK_6_Pin; HAL_GPIO_Init(GPIOA, &io);
  io.Pin = TRACK_7_Pin | ADC_BAT_Pin; HAL_GPIO_Init(GPIOB, &io);

  hdma_adc1.Instance = DMA2_Stream0;
  hdma_adc1.Init.Channel = DMA_CHANNEL_0;
  hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
  hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
  hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
  hdma_adc1.Init.Mode = DMA_CIRCULAR;
  hdma_adc1.Init.Priority = DMA_PRIORITY_LOW;
  hdma_adc1.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_adc1) != HAL_OK) Error_Handler();
  __HAL_LINKDMA(h, DMA_Handle, hdma_adc1);
}

void HAL_ADC_MspDeInit(ADC_HandleTypeDef *h)
{
  if (h->Instance != ADC1) return;
  __HAL_RCC_ADC1_CLK_DISABLE();
  HAL_GPIO_DeInit(GPIOC, TRACK_0_Pin | TRACK_1_Pin | TRACK_2_Pin | TRACK_3_Pin | TRACK_4_Pin | TRACK_5_Pin);
  HAL_GPIO_DeInit(GPIOA, TRACK_6_Pin); HAL_GPIO_DeInit(GPIOB, TRACK_7_Pin | ADC_BAT_Pin);
  HAL_DMA_DeInit(h->DMA_Handle);
}
