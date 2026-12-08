#ifndef MPU6500_H
#define MPU6500_H

#include <stdbool.h>
#include <stdint.h>

/* ADO 接 GND，7 位地址 0x68；HAL 接口要求左移一位的 8 位地址。 */
#define MPU6500_I2C_ADDRESS (0x68U << 1)
#define MPU6500_WHO_AM_I_VALUE 0x70U

/* 寄存器 -------------------------------------------------------------------*/
#define MPU6500_REG_SMPLRT_DIV 0x19U
#define MPU6500_REG_CONFIG 0x1AU
#define MPU6500_REG_GYRO_CONFIG 0x1BU
#define MPU6500_REG_ACCEL_CONFIG 0x1CU
#define MPU6500_REG_ACCEL_CONFIG2 0x1DU
#define MPU6500_REG_ACCEL_XOUT_H 0x3BU
#define MPU6500_REG_PWR_MGMT_1 0x6BU
#define MPU6500_REG_PWR_MGMT_2 0x6CU
#define MPU6500_REG_WHO_AM_I 0x75U

/* 量程与滤波配置集中在此，改动后需同步 LSB 系数。
 * GYRO_FS_SEL=0x08 → ±500 °/s（65.5 LSB/(°/s)）
 * ACCEL_FS_SEL=0x08 → ±4 g（8192 LSB/g） */
#define MPU6500_GYRO_FS_SEL 0x08U
#define MPU6500_ACCEL_FS_SEL 0x08U
#define MPU6500_GYRO_LSB_PER_DPS 65.5f
#define MPU6500_ACCEL_LSB_PER_G 8192.0f
/* DLPF_CFG=3 → 加速度/陀螺带宽 41 Hz，内部采样 1 kHz。
 * CONFIG[2:0] 为陀螺 DLPF，ACCEL_CONFIG2[5:3] 为加速度 DLPF。 */
#define MPU6500_GYRO_DLPF_CFG 0x03U
#define MPU6500_ACCEL_DLPF_CFG 0x03U
#define MPU6500_ACCEL_CONFIG2_VALUE ((uint8_t)(MPU6500_ACCEL_DLPF_CFG << 3))
/* 输出速率 = 1 kHz / (1 + 4) = 200 Hz。 */
#define MPU6500_SMPLRT_DIV 0x04U

#define MPU6500_SAMPLE_RATE_HZ (1000U / (1U + MPU6500_SMPLRT_DIV))

typedef enum {
    MPU6500_OK = 0,
    MPU6500_ERR_PARAM,     /* 参数非法 */
    MPU6500_ERR_BUSY,      /* 已有非阻塞读取在途 */
    MPU6500_ERR_I2C,       /* 无应答或传输失败 */
    MPU6500_ERR_IDENTITY,  /* WHO_AM_I 不是 0x70 */
    MPU6500_ERR_RESET,     /* 软复位未在限时内完成 */
    MPU6500_ERR_CONFIG,    /* 配置回读不一致 */
    MPU6500_ERR_CALIBRATION, /* 校准期间检测到运动或数据异常 */
} Mpu6500_Status;

typedef struct {
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    int16_t temperature_raw;
    float accel_g[3];
    float gyro_dps[3];
    float temperature_c;
} Mpu6500_Data;

typedef struct {
    float gyro_lsb[3];  /* 陀螺零偏，原始 LSB */
    float accel_lsb[3]; /* 加速度零偏，仅静态水平校准后非零 */
} Mpu6500_Bias;

/* 复位、识别、配置并回读校验。失败时返回错误码，不进入死循环。 */
Mpu6500_Status Mpu6500_Init(void);
Mpu6500_Status Mpu6500_GetInitStatus(void);
uint8_t Mpu6500_GetWhoAmI(void);

/* 启动一次 14 字节非阻塞读取；已有传输在途时返回 false。 */
bool Mpu6500_StartRead(void);
bool Mpu6500_ReadPending(void);
/* 取走已完成并换算好的样本；无新样本返回 false。 */
bool Mpu6500_TakeData(Mpu6500_Data* out);

/* 单次阻塞读取。仅用于初始化与诊断，不要在控制循环里调用。 */
Mpu6500_Status Mpu6500_ReadBlocking(Mpu6500_Data* out);

/* 静止状态下采集 samples 组求陀螺零偏（约 2 ms 间隔）。
 * 任一轴超过 MPU6500_CALIBRATION_MAX_DPS 视为有运动，不写入偏置。 */
#define MPU6500_CALIBRATION_MAX_DPS 20.0f
Mpu6500_Status Mpu6500_CalibrateGyro(uint16_t samples);

/* 仅限已知水平台（Z 轴朝上、静止）的加速度零偏校准。
 * 校验不通过时保持原有偏置不变。 */
Mpu6500_Status Mpu6500_CalibrateAccelLevel(uint16_t samples);

/* 中止挂起传输并重建 I2C1（总线卡死恢复）。 */
void Mpu6500_RecoverBus(void);

const Mpu6500_Bias *Mpu6500_GetBias(void);
uint32_t Mpu6500_GetI2cErrorCount(void);

#endif
