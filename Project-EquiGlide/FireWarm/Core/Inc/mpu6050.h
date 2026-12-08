#ifndef MPU6050_H
#define MPU6050_H

#include "stm32f4xx_hal.h"

HAL_StatusTypeDef MPU6050_ReadWhoAmI(uint8_t *id);

typedef struct
{
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
} IMU_Raw;

HAL_StatusTypeDef IMU_Wake(void);
HAL_StatusTypeDef IMU_ReadRaw(IMU_Raw *sample);

#endif