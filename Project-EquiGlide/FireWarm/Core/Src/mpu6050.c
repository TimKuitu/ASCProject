#include "mpu6050.h"
#include "i2c.h"

HAL_StatusTypeDef MPU6050_ReadWhoAmI(uint8_t *id)
{
    // AD0 接低：设备地址 0x68；WHO_AM_I 寄存器地址 0x75。
    return HAL_I2C_Mem_Read(&hi2c1, 0x68U << 1, 0x75U, I2C_MEMADD_SIZE_8BIT, id, 1U, 100U);
}

HAL_StatusTypeDef IMU_Wake(void)
{
    uint8_t power = 0x01;  // 清除休眠位，并选用自动时钟源。
    return HAL_I2C_Mem_Write(&hi2c1, 0x68U << 1, 0x6B,
                             I2C_MEMADD_SIZE_8BIT, &power, 1, 100);
}

static int16_t IMU_ReadInt16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

HAL_StatusTypeDef IMU_ReadRaw(IMU_Raw *sample)
{
    uint8_t data[14];
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
            &hi2c1, 0x68U << 1, 0x3B, I2C_MEMADD_SIZE_8BIT,
            data, sizeof(data), 100);
    if (status != HAL_OK)
    {
        return status;
    }

    sample->ax = IMU_ReadInt16(&data[0]);
    sample->ay = IMU_ReadInt16(&data[2]);
    sample->az = IMU_ReadInt16(&data[4]);
    // data[6] 和 data[7] 是温度，这次跳过。
    sample->gx = IMU_ReadInt16(&data[8]);
    sample->gy = IMU_ReadInt16(&data[10]);
    sample->gz = IMU_ReadInt16(&data[12]);
    return HAL_OK;
}