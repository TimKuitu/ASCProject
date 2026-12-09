#ifndef FIREWARM_MPU6050_H
#define FIREWARM_MPU6050_H

#include <stdbool.h>
#include "stm32f4xx_hal.h"

/* ±2 g、±250 dps 满量程下的换算系数 */
#define IMU_ACCEL_LSB_PER_G  16384.0f
#define IMU_GYRO_LSB_PER_DPS 131.0f

typedef struct
{
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
} IMU_Raw;

/**
 * @brief  读取 WHO_AM_I 寄存器。
 * @param  who 输出芯片 ID，正常为 0x70。
 * @retval HAL_OK 读取成功。
 */
HAL_StatusTypeDef IMU_ReadWhoAmI(uint8_t *who);

/**
 * @brief  退出休眠并选陀螺 X 轴 PLL 作时钟。
 * @retval HAL_OK 写入成功。
 */
HAL_StatusTypeDef IMU_Wake(void);

/**
 * @brief  一次突发读取 14 字节，拆成三轴加速度与角速度原始值。
 * @param  sample 输出原始样本。
 * @retval HAL_OK 读取成功。
 */
HAL_StatusTypeDef IMU_ReadRaw(IMU_Raw *sample);

/**
 * @brief  写满量程、滤波与采样率配置，每项都回读校验。
 * @retval HAL_OK 全部写入并校验通过。
 */
HAL_StatusTypeDef IMU_Configure(void);

/**
 * @brief  静止时统计三轴陀螺零偏。
 * @param  bias_dps 输出零偏，单位 dps，传感器坐标系。
 * @retval HAL_OK 标定成功；运动或重力异常时返回 HAL_ERROR。
 */
HAL_StatusTypeDef IMU_CalibrateGyro(float bias_dps[3]);

/**
 * @brief  静止时多点平均加速度，用于初始姿态对齐。
 * @param  accel_g 输出平均加速度，单位 g。
 * @retval HAL_OK 有效样本过半。
 */
HAL_StatusTypeDef IMU_ReadGravityAverage(float accel_g[3]);

/**
 * @brief  原始值换算成物理量，并减去陀螺零偏。
 * @param  raw 原始样本。
 * @param  bias_dps 陀螺零偏，单位 dps。
 * @param  accel_g 输出加速度，单位 g。
 * @param  gyro_dps 输出角速度，单位 dps。
 */
void IMU_ToPhysical(const IMU_Raw *raw, const float bias_dps[3], float accel_g[3], float gyro_dps[3]);

/**
 * @brief  重建 I2C1，用于总线被从机拉死后恢复通信。
 */
void IMU_RecoverBus(void);

#endif
