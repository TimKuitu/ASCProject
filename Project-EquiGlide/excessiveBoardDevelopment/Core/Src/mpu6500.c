#include "mpu6500.h"

#include "i2c.h"

#include <math.h>

#define I2C_TIMEOUT_MS 10U
#define RESET_POLL_COUNT 20U
#define RESET_POLL_INTERVAL_MS 5U
#define SAMPLE_BYTES 14U

static uint8_t rx_raw[SAMPLE_BYTES];
static volatile bool read_pending;
static volatile bool sample_ready;
static volatile uint32_t i2c_error_count;
static Mpu6500_Bias bias;
static Mpu6500_Status init_status = MPU6500_ERR_I2C;
static uint8_t who_am_i;

static Mpu6500_Status WriteRegister(uint8_t reg, uint8_t value) {
    if (HAL_I2C_Mem_Write(&hi2c1, MPU6500_I2C_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT, &value, 1U,
                          I2C_TIMEOUT_MS) != HAL_OK) {
        ++i2c_error_count;
        return MPU6500_ERR_I2C;
    }
    return MPU6500_OK;
}

static Mpu6500_Status ReadRegisters(uint8_t reg, uint8_t* dst, uint16_t length) {
    if (HAL_I2C_Mem_Read(&hi2c1, MPU6500_I2C_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT, dst, length,
                         I2C_TIMEOUT_MS) != HAL_OK) {
        ++i2c_error_count;
        return MPU6500_ERR_I2C;
    }
    return MPU6500_OK;
}

/* 写配置后回读校验，避免静默失败。 */
static Mpu6500_Status ConfigureAndVerify(uint8_t reg, uint8_t value, uint8_t mask) {
    if (WriteRegister(reg, value) != MPU6500_OK) {
        return MPU6500_ERR_I2C;
    }
    uint8_t readback;
    if (ReadRegisters(reg, &readback, 1U) != MPU6500_OK) {
        return MPU6500_ERR_I2C;
    }
    return (readback & mask) == (value & mask) ? MPU6500_OK : MPU6500_ERR_CONFIG;
}

Mpu6500_Status Mpu6500_Init(void) {
    /* 上电后器件需要稳定时间，模块电源与 MCU 同时上电时尤为重要。 */
    HAL_Delay(100);

    if (HAL_I2C_IsDeviceReady(&hi2c1, MPU6500_I2C_ADDRESS, 3U, I2C_TIMEOUT_MS) != HAL_OK) {
        ++i2c_error_count;
        init_status = MPU6500_ERR_I2C;
        return init_status;
    }

    if (ReadRegisters(MPU6500_REG_WHO_AM_I, &who_am_i, 1U) != MPU6500_OK) {
        init_status = MPU6500_ERR_I2C;
        return init_status;
    }
    if (who_am_i != MPU6500_WHO_AM_I_VALUE) {
        init_status = MPU6500_ERR_IDENTITY;
        return init_status;
    }

    /* 软复位，等待 DEVICE_RESET 位自动清零。 */
    if (WriteRegister(MPU6500_REG_PWR_MGMT_1, 0x80U) != MPU6500_OK) {
        init_status = MPU6500_ERR_I2C;
        return init_status;
    }
    bool reset_done = false;
    for (unsigned int i = 0U; i < RESET_POLL_COUNT && !reset_done; ++i) {
        HAL_Delay(RESET_POLL_INTERVAL_MS);
        uint8_t value;
        if (ReadRegisters(MPU6500_REG_PWR_MGMT_1, &value, 1U) != MPU6500_OK) {
            init_status = MPU6500_ERR_I2C;
            return init_status;
        }
        reset_done = (value & 0x40U) == 0U;
    }
    if (!reset_done) {
        init_status = MPU6500_ERR_RESET;
        return init_status;
    }

    /* 退出睡眠并选陀螺 X 轴 PLL 作为时钟源。 */
    if (WriteRegister(MPU6500_REG_PWR_MGMT_1, 0x01U) != MPU6500_OK ||
        WriteRegister(MPU6500_REG_PWR_MGMT_2, 0x00U) != MPU6500_OK) {
        init_status = MPU6500_ERR_I2C;
        return init_status;
    }

    Mpu6500_Status status = ConfigureAndVerify(MPU6500_REG_CONFIG, MPU6500_GYRO_DLPF_CFG, 0x07U);
    if (status == MPU6500_OK) {
        status = ConfigureAndVerify(MPU6500_REG_ACCEL_CONFIG2, MPU6500_ACCEL_CONFIG2_VALUE, 0x38U);
    }
    if (status == MPU6500_OK) {
        status = ConfigureAndVerify(MPU6500_REG_SMPLRT_DIV, MPU6500_SMPLRT_DIV, 0xFFU);
    }
    if (status == MPU6500_OK) {
        status = ConfigureAndVerify(MPU6500_REG_GYRO_CONFIG, MPU6500_GYRO_FS_SEL, 0x18U);
    }
    if (status == MPU6500_OK) {
        status = ConfigureAndVerify(MPU6500_REG_ACCEL_CONFIG, MPU6500_ACCEL_FS_SEL, 0x18U);
    }
    if (status != MPU6500_OK) {
        init_status = status;
        return init_status;
    }

    HAL_Delay(RESET_POLL_INTERVAL_MS);
    init_status = MPU6500_OK;
    return init_status;
}

Mpu6500_Status Mpu6500_GetInitStatus(void) {
    return init_status;
}

uint8_t Mpu6500_GetWhoAmI(void) {
    return who_am_i;
}

bool Mpu6500_StartRead(void) {
    if (read_pending) {
        return false;
    }
    read_pending = true;
    if (HAL_I2C_Mem_Read_IT(&hi2c1, MPU6500_I2C_ADDRESS, MPU6500_REG_ACCEL_XOUT_H,
                            I2C_MEMADD_SIZE_8BIT, rx_raw, SAMPLE_BYTES) != HAL_OK) {
        ++i2c_error_count;
        read_pending = false;
        return false;
    }
    return true;
}

bool Mpu6500_ReadPending(void) {
    return read_pending;
}

static void Convert(const uint8_t* raw, Mpu6500_Data* out) {
    for (unsigned int axis = 0U; axis < 3U; ++axis) {
        out->accel_raw[axis] = (int16_t)(((uint16_t)raw[2U * axis] << 8) | raw[2U * axis + 1U]);
        out->gyro_raw[axis] = (int16_t)(((uint16_t)raw[8U + 2U * axis] << 8) | raw[9U + 2U * axis]);
        out->accel_g[axis] =
                ((float)out->accel_raw[axis] - bias.accel_lsb[axis]) / MPU6500_ACCEL_LSB_PER_G;
        out->gyro_dps[axis] =
                ((float)out->gyro_raw[axis] - bias.gyro_lsb[axis]) / MPU6500_GYRO_LSB_PER_DPS;
    }
    out->temperature_raw = (int16_t)(((uint16_t)raw[6] << 8) | raw[7]);
    out->temperature_c = (float)out->temperature_raw / 333.87f + 21.0f;
}

bool Mpu6500_TakeData(Mpu6500_Data* out) {
    if (out == NULL) {
        return false;
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool ready = sample_ready;
    sample_ready = false;
    __set_PRIMASK(primask);
    if (!ready) {
        return false;
    }
    Convert(rx_raw, out);
    return true;
}

Mpu6500_Status Mpu6500_ReadBlocking(Mpu6500_Data* out) {
    if (out == NULL) {
        return MPU6500_ERR_PARAM;
    }
    if (read_pending) {
        return MPU6500_ERR_BUSY;
    }
    uint8_t raw[SAMPLE_BYTES];
    if (ReadRegisters(MPU6500_REG_ACCEL_XOUT_H, raw, SAMPLE_BYTES) != MPU6500_OK) {
        return MPU6500_ERR_I2C;
    }
    Convert(raw, out);
    return MPU6500_OK;
}

Mpu6500_Status Mpu6500_CalibrateGyro(uint16_t samples) {
    if (samples == 0U || read_pending) {
        return MPU6500_ERR_PARAM;
    }
    float sum[3] = {0.0f, 0.0f, 0.0f};
    float peak[3] = {0.0f, 0.0f, 0.0f};
    for (uint16_t i = 0U; i < samples; ++i) {
        uint8_t raw[SAMPLE_BYTES];
        if (ReadRegisters(MPU6500_REG_ACCEL_XOUT_H, raw, SAMPLE_BYTES) != MPU6500_OK) {
            return MPU6500_ERR_I2C;
        }
        for (unsigned int axis = 0U; axis < 3U; ++axis) {
            const int16_t value =
                    (int16_t)(((uint16_t)raw[8U + 2U * axis] << 8) | raw[9U + 2U * axis]);
            sum[axis] += (float)value;
            const float magnitude = fabsf((float)value);
            if (magnitude > peak[axis]) {
                peak[axis] = magnitude;
            }
        }
        HAL_Delay(2U);
    }
    for (unsigned int axis = 0U; axis < 3U; ++axis) {
        if (peak[axis] / MPU6500_GYRO_LSB_PER_DPS > MPU6500_CALIBRATION_MAX_DPS) {
            return MPU6500_ERR_CALIBRATION;
        }
    }
    for (unsigned int axis = 0U; axis < 3U; ++axis) {
        bias.gyro_lsb[axis] = sum[axis] / (float)samples;
    }
    return MPU6500_OK;
}

Mpu6500_Status Mpu6500_CalibrateAccelLevel(uint16_t samples) {
    if (samples < 100U || read_pending) {
        return MPU6500_ERR_PARAM;
    }
    float mean[3] = {0.0f, 0.0f, 0.0f};
    float m2[3] = {0.0f, 0.0f, 0.0f};
    for (uint16_t i = 0U; i < samples; ++i) {
        Mpu6500_Data data;
        if (Mpu6500_ReadBlocking(&data) != MPU6500_OK) {
            return MPU6500_ERR_I2C;
        }
        for (unsigned int axis = 0U; axis < 3U; ++axis) {
            /* 用原始值统计，避免重复校准时把已有偏置再次减掉。 */
            const float value = (float)data.accel_raw[axis] / MPU6500_ACCEL_LSB_PER_G;
            const float delta = value - mean[axis];
            mean[axis] += delta / (float)(i + 1U);
            m2[axis] += delta * (value - mean[axis]);
        }
        /* 校准期间静止：任一角速度超过阈值即判失败。 */
        for (unsigned int axis = 0U; axis < 3U; ++axis) {
            if (fabsf(data.gyro_dps[axis]) > 3.0f) {
                return MPU6500_ERR_CALIBRATION;
            }
        }
        HAL_Delay(2U);
    }
    /* 标准差 <= 0.02 g，安装姿态误差 <= 0.15 g。 */
    for (unsigned int axis = 0U; axis < 3U; ++axis) {
        if (m2[axis] / (float)(samples - 1U) > 0.0004f) {
            return MPU6500_ERR_CALIBRATION;
        }
    }
    if (fabsf(mean[0]) > 0.15f || fabsf(mean[1]) > 0.15f || fabsf(mean[2] - 1.0f) > 0.15f) {
        return MPU6500_ERR_CALIBRATION;
    }
    bias.accel_lsb[0] = mean[0] * MPU6500_ACCEL_LSB_PER_G;
    bias.accel_lsb[1] = mean[1] * MPU6500_ACCEL_LSB_PER_G;
    bias.accel_lsb[2] = (mean[2] - 1.0f) * MPU6500_ACCEL_LSB_PER_G;
    return MPU6500_OK;
}

void Mpu6500_RecoverBus(void) {
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    read_pending = false;
    sample_ready = false;
    __set_PRIMASK(primask);
    (void)HAL_I2C_DeInit(&hi2c1);
    MX_I2C1_Init();
}

const Mpu6500_Bias* Mpu6500_GetBias(void) {
    return &bias;
}

uint32_t Mpu6500_GetI2cErrorCount(void) {
    return i2c_error_count;
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef* hi2c) {
    if (hi2c->Instance != I2C1) {
        return;
    }
    read_pending = false;
    sample_ready = true;
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef* hi2c) {
    if (hi2c->Instance != I2C1) {
        return;
    }
    ++i2c_error_count;
    read_pending = false;
}
