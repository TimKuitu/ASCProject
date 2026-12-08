/* FireWarm hardware configuration; no application code or motor start. */
#include "spi.h"

SPI_HandleTypeDef hspi2;
void MX_SPI2_Init(void)
{
  hspi2.Instance = SPI2; hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES; hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW; hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT; hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB; hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE; hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK) Error_Handler();
}
void HAL_SPI_MspInit(SPI_HandleTypeDef *h)
{
  GPIO_InitTypeDef io = {0};
  if (h->Instance != SPI2) return;
  __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_SPI2_CLK_ENABLE();
  io.Pin = FLASH_SCK_Pin | FLASH_MISO_Pin | FLASH_MOSI_Pin;
  io.Mode = GPIO_MODE_AF_PP; io.Pull = GPIO_NOPULL; io.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  io.Alternate = GPIO_AF5_SPI2; HAL_GPIO_Init(GPIOB,&io);
}
void HAL_SPI_MspDeInit(SPI_HandleTypeDef *h)
{
  if (h->Instance != SPI2) return;
  __HAL_RCC_SPI2_CLK_DISABLE(); HAL_GPIO_DeInit(GPIOB, FLASH_SCK_Pin | FLASH_MISO_Pin | FLASH_MOSI_Pin);
}
