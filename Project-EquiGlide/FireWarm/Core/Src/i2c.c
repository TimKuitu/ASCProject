/* FireWarm hardware configuration; no application code or motor start. */
#include "i2c.h"

I2C_HandleTypeDef hi2c1, hi2c3;
static void i2c_init(I2C_HandleTypeDef *h, I2C_TypeDef *inst, uint32_t speed)
{
  h->Instance = inst; h->Init.ClockSpeed = speed; h->Init.DutyCycle = I2C_DUTYCYCLE_2;
  h->Init.OwnAddress1 = 0; h->Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  h->Init.DualAddressMode = I2C_DUALADDRESS_DISABLE; h->Init.OwnAddress2 = 0;
  h->Init.GeneralCallMode = I2C_GENERALCALL_DISABLE; h->Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(h) != HAL_OK) Error_Handler();
}
void MX_I2C1_Init(void) { i2c_init(&hi2c1, I2C1, 400000); }
void MX_I2C3_Init(void) { i2c_init(&hi2c3, I2C3, 100000); }

void HAL_I2C_MspInit(I2C_HandleTypeDef *h)
{
  GPIO_InitTypeDef io = {0};
  io.Mode = GPIO_MODE_AF_OD; io.Pull = GPIO_NOPULL; /* External pull-ups to 3V3. */
  io.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  if (h->Instance == I2C1) {
    __HAL_RCC_GPIOB_CLK_ENABLE();
    io.Alternate = GPIO_AF4_I2C1; io.Pin = IMU_SCL_Pin | IMU_SDA_Pin; HAL_GPIO_Init(GPIOB,&io);
    __HAL_RCC_I2C1_CLK_ENABLE();
  } else if (h->Instance == I2C3) {
    __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE();
    io.Alternate = GPIO_AF4_I2C3; io.Pin = OLED_SCL_Pin; HAL_GPIO_Init(OLED_SCL_GPIO_Port,&io);
    io.Pin = OLED_SDA_Pin; HAL_GPIO_Init(OLED_SDA_GPIO_Port,&io);
    __HAL_RCC_I2C3_CLK_ENABLE();
  }
}
void HAL_I2C_MspDeInit(I2C_HandleTypeDef *h)
{
  if (h->Instance == I2C1) {
    __HAL_RCC_I2C1_CLK_DISABLE(); HAL_GPIO_DeInit(GPIOB, IMU_SCL_Pin | IMU_SDA_Pin);
  } else if (h->Instance == I2C3) {
    __HAL_RCC_I2C3_CLK_DISABLE(); HAL_GPIO_DeInit(OLED_SCL_GPIO_Port, OLED_SCL_Pin);
    HAL_GPIO_DeInit(OLED_SDA_GPIO_Port, OLED_SDA_Pin);
  }
}
