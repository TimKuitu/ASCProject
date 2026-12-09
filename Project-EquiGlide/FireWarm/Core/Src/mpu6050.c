#include "mpu6050.h"
#include "i2c.h"

#include <math.h>

#define MPU_ADDR          (0x68U << 1)
#define MPU_TIMEOUT_MS    5U
#define REG_WHO_AM_I      0x75U
#define REG_PWR_MGMT_1    0x6BU
#define REG_PWR_MGMT_2    0x6CU
#define REG_SAMPLE_DIV    0x19U
#define REG_CONFIG        0x1AU
#define REG_GYRO_CONFIG   0x1BU
#define REG_ACCEL_CONFIG  0x1CU
#define REG_ACCEL_CONFIG2 0x1DU
#define REG_ACCEL_XOUT_H  0x3BU

#define CAL_SAMPLES          200U
#define CAL_MAX_ATTEMPTS     400U
#define CAL_PERIOD_MS        5U
#define CAL_MOTION_LIMIT_DPS 8.0f
#define CAL_ACCEL_MIN_G      0.80f
#define CAL_ACCEL_MAX_G      1.20f
#define CAL_ACC_SAMPLES      32U

/**
 * @brief  从指定寄存器连续读若干字节。
 * @param  reg 起始寄存器地址。
 * @param  data 输出缓冲区。
 * @param  n 读取字节数。
 * @retval HAL_OK 读取成功。
 */
static HAL_StatusTypeDef read_regs(uint8_t reg, uint8_t *data, uint16_t n)
{
    return HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT, data, n, MPU_TIMEOUT_MS);
}

/**
 * @brief  写寄存器并回读校验，只比较 mask 指定的位。
 * @param  reg 寄存器地址。
 * @param  value 期望值。
 * @param  mask 需要校验的位。
 * @retval HAL_OK 写入并校验通过。
 */
static HAL_StatusTypeDef write_checked(uint8_t reg, uint8_t value, uint8_t mask)
{
    HAL_StatusTypeDef rc = HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &value, 1U, MPU_TIMEOUT_MS);
    uint8_t readback = 0U;
    if (rc != HAL_OK)
    {
        return rc;
    }
    rc = read_regs(reg, &readback, 1U);
    if (rc != HAL_OK)
    {
        return rc;
    }
    return (((readback ^ value) & mask) == 0U) ? HAL_OK : HAL_ERROR;
}

/**
 * @brief  读取 WHO_AM_I 寄存器。
 * @param  who 输出芯片 ID，正常为 0x70。
 * @retval HAL_OK 读取成功。
 */
HAL_StatusTypeDef IMU_ReadWhoAmI(uint8_t *who)
{
    return read_regs(REG_WHO_AM_I, who, 1U);
}

/**
 * @brief  退出休眠并选陀螺 X 轴 PLL 作时钟。
 * @retval HAL_OK 写入成功。
 */
HAL_StatusTypeDef IMU_Wake(void)
{
    /* 睡眠位清零，时钟源选陀螺 X 轴 PLL */
    uint8_t clock = 0x01U;
    return HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, REG_PWR_MGMT_1, I2C_MEMADD_SIZE_8BIT, &clock, 1U, MPU_TIMEOUT_MS);
}

/**
 * @brief  写满量程、滤波与采样率配置，每项都回读校验。
 * @retval HAL_OK 全部写入并校验通过。
 */
HAL_StatusTypeDef IMU_Configure(void)
{
    static const uint8_t regs[][3] = {
            {REG_PWR_MGMT_1, 0x01U, 0x7FU},    /* 退出休眠 */
            {REG_PWR_MGMT_2, 0x00U, 0x3FU},    /* 六轴全部使能 */
            {REG_CONFIG, 0x03U, 0x3FU},        /* 陀螺 DLPF 44 Hz */
            {REG_GYRO_CONFIG, 0x00U, 0xFBU},   /* ±250 dps */
            {REG_ACCEL_CONFIG, 0x00U, 0xF8U},  /* ±2 g */
            {REG_ACCEL_CONFIG2, 0x03U, 0x0FU}, /* 加速度 DLPF 44 Hz */
            {REG_SAMPLE_DIV, 0x04U, 0xFFU},    /* 1 kHz / (1 + 4) = 200 Hz 内部采样 */
    };
    for (unsigned i = 0U; i < sizeof(regs) / sizeof(regs[0]); ++i)
    {
        HAL_StatusTypeDef rc = write_checked(regs[i][0], regs[i][1], regs[i][2]);
        if (rc != HAL_OK)
        {
            return rc;
        }
    }
    return HAL_OK;
}

/**
 * @brief  把两个大端字节还原成有符号 16 位。
 * @param  p 指向两个大端字节。
 * @return 有符号原始值。
 */
static int16_t signed_be16(const uint8_t *p)
{
    uint16_t u = ((uint16_t)p[0] << 8U) | p[1];
    return (u < 0x8000U) ? (int16_t)u : (int16_t)((int32_t)u - 65536);
}

/**
 * @brief  一次突发读取 14 字节，拆成三轴加速度与角速度原始值。
 * @param  sample 输出原始样本。
 * @retval HAL_OK 读取成功。
 */
HAL_StatusTypeDef IMU_ReadRaw(IMU_Raw *sample)
{
    uint8_t b[14];
    HAL_StatusTypeDef rc = read_regs(REG_ACCEL_XOUT_H, b, sizeof(b));
    if (rc != HAL_OK)
    {
        return rc;
    }
    sample->ax = signed_be16(&b[0]);
    sample->ay = signed_be16(&b[2]);
    sample->az = signed_be16(&b[4]);
    /* b[6..7] 是温度，这里不用 */
    sample->gx = signed_be16(&b[8]);
    sample->gy = signed_be16(&b[10]);
    sample->gz = signed_be16(&b[12]);
    return HAL_OK;
}

/**
 * @brief  计算加速度原始样本的合成模长。
 * @param  r 原始样本。
 * @return 模长，单位 g。
 */
static float accel_norm_g(const IMU_Raw *r)
{
    const float x = (float)r->ax / IMU_ACCEL_LSB_PER_G;
    const float y = (float)r->ay / IMU_ACCEL_LSB_PER_G;
    const float z = (float)r->az / IMU_ACCEL_LSB_PER_G;
    return sqrtf(x * x + y * y + z * z);
}

/**
 * @brief  静止标定三轴陀螺零偏，运动量超阈值或重力偏离 1 g 立即判失败。
 * @param  bias_dps 输出零偏，单位 dps，传感器坐标系。
 * @retval HAL_OK 标定成功；HAL_ERROR 判为运动中；HAL_TIMEOUT 样本不足。
 */
HAL_StatusTypeDef IMU_CalibrateGyro(float bias_dps[3])
{
    float sum[3] = {0.0f, 0.0f, 0.0f};
    unsigned count = 0U;

    for (unsigned i = 0U; i < CAL_MAX_ATTEMPTS && count < CAL_SAMPLES; ++i)
    {
        IMU_Raw sample;
        if (IMU_ReadRaw(&sample) == HAL_OK)
        {
            const float mag = accel_norm_g(&sample);
            if (mag < CAL_ACCEL_MIN_G || mag > CAL_ACCEL_MAX_G)
            {
                return HAL_ERROR;
            }
            const int16_t axis[3] = {sample.gx, sample.gy, sample.gz};
            for (unsigned a = 0U; a < 3U; ++a)
            {
                const float dps = (float)axis[a] / IMU_GYRO_LSB_PER_DPS;
                if (fabsf(dps) > CAL_MOTION_LIMIT_DPS)
                {
                    return HAL_ERROR;
                }
                sum[a] += (float)axis[a];
            }
            ++count;
        }
        HAL_Delay(CAL_PERIOD_MS);
    }

    if (count < CAL_SAMPLES)
    {
        return HAL_TIMEOUT;
    }
    for (unsigned a = 0U; a < 3U; ++a)
    {
        bias_dps[a] = sum[a] / (float)count / IMU_GYRO_LSB_PER_DPS;
    }
    return HAL_OK;
}

/**
 * @brief  原始值换算成物理量，并减去陀螺零偏。
 * @note   X、Y 轴取反以匹配模块的实际安装方向（模块绕 Z 轴转了 180°）。
 * @param  raw 原始样本。
 * @param  bias_dps 陀螺零偏，单位 dps。
 * @param  accel_g 输出加速度，单位 g。
 * @param  gyro_dps 输出角速度，单位 dps。
 */
void IMU_ToPhysical(const IMU_Raw *raw, const float bias_dps[3], float accel_g[3], float gyro_dps[3])
{
    accel_g[0] = -(float)raw->ax / IMU_ACCEL_LSB_PER_G;
    accel_g[1] = -(float)raw->ay / IMU_ACCEL_LSB_PER_G;
    accel_g[2] = (float)raw->az / IMU_ACCEL_LSB_PER_G;
    gyro_dps[0] = -((float)raw->gx / IMU_GYRO_LSB_PER_DPS - bias_dps[0]);
    gyro_dps[1] = -((float)raw->gy / IMU_GYRO_LSB_PER_DPS - bias_dps[1]);
    gyro_dps[2] = (float)raw->gz / IMU_GYRO_LSB_PER_DPS - bias_dps[2];
}

/**
 * @brief  重建 I2C1，用于总线被从机拉死后恢复通信。
 */
void IMU_RecoverBus(void)
{
    (void)HAL_I2C_DeInit(&hi2c1);
    MX_I2C1_Init();
}

/**
 * @brief  静止时多点平均加速度，用于初始姿态对齐。
 * @details 上电时板子静止，32 帧平均比单帧少受噪声影响，初始 Roll/Pitch 更稳。
 * @param  accel_g 输出平均加速度，单位 g。
 * @retval HAL_OK 有效样本过半；HAL_ERROR 样本不足。
 */
HAL_StatusTypeDef IMU_ReadGravityAverage(float accel_g[3])
{
    const float no_bias[3] = {0.0f, 0.0f, 0.0f};
    float sum[3] = {0.0f, 0.0f, 0.0f};
    unsigned count = 0U;
    for (unsigned i = 0U; i < CAL_ACC_SAMPLES; ++i)
    {
        IMU_Raw sample;
        if (IMU_ReadRaw(&sample) == HAL_OK)
        {
            float a[3];
            float g[3];
            IMU_ToPhysical(&sample, no_bias, a, g);
            sum[0] += a[0];
            sum[1] += a[1];
            sum[2] += a[2];
            ++count;
        }
        HAL_Delay(CAL_PERIOD_MS);
    }
    if (count < CAL_ACC_SAMPLES / 2U)
    {
        return HAL_ERROR;
    }
    for (unsigned a = 0U; a < 3U; ++a)
    {
        accel_g[a] = sum[a] / (float)count;
    }
    return HAL_OK;
}
