#include "imu.h"

#include "attitude.h"
#include "main.h"
#include "mpu6500.h"

#include <math.h>

_Static_assert(IMU_SAMPLE_RATE_HZ == MPU6500_SAMPLE_RATE_HZ,
               "IMU 采样频率必须与 MPU6500 输出速率一致");

#define ATTITUDE_INIT_SAMPLES 10U
#define ATTITUDE_INIT_INTERVAL_MS 2U

static Mpu6500_Status sensor_status = MPU6500_ERR_I2C;
static Attitude attitude;
static Imu_Snapshot snapshot;
static bool ready;
static bool calibrating;
static bool has_sample;
static bool paused;
static uint32_t sample_period_cycles;
static uint32_t timeout_cycles;
static uint32_t last_start_cycles;
static uint32_t last_sample_cycles;
static uint32_t consecutive_faults;
static uint32_t pause_start_ms;
static uint32_t last_error_count;

/* DWT 周期计数器：不占用任何外设定时器（TIM5 归 studio_telemetry 使用）。 */
static void DwtInit(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static bool ReadAttitudeReference(float mean_g[3]) {
    for (unsigned int i = 0U; i < ATTITUDE_INIT_SAMPLES; ++i) {
        Mpu6500_Data data;
        if (Mpu6500_ReadBlocking(&data) != MPU6500_OK) {
            return false;
        }
        for (unsigned int axis = 0U; axis < 3U; ++axis) {
            mean_g[axis] += data.accel_g[axis];
        }
        HAL_Delay(ATTITUDE_INIT_INTERVAL_MS);
    }
    for (unsigned int axis = 0U; axis < 3U; ++axis) {
        mean_g[axis] /= (float)ATTITUDE_INIT_SAMPLES;
    }
    return true;
}

bool Imu_Init(void) {
    ready = false;
    calibrating = true;
    has_sample = false;
    paused = false;
    consecutive_faults = 0U;
    snapshot = (Imu_Snapshot){0};

    sensor_status = Mpu6500_Init();
    if (sensor_status == MPU6500_OK) {
        /* 电机此刻处于待机且目标为 0，校准期间不可能转动。 */
        sensor_status = Mpu6500_CalibrateGyro(IMU_CALIBRATION_SAMPLES);
    }
#if IMU_ACCEL_LEVEL_CALIBRATION
    if (sensor_status == MPU6500_OK) {
        sensor_status = Mpu6500_CalibrateAccelLevel(300U);
    }
#endif
    float reference_g[3] = {0.0f, 0.0f, 0.0f};
    if (sensor_status == MPU6500_OK && !ReadAttitudeReference(reference_g)) {
        sensor_status = MPU6500_ERR_I2C;
    }
    calibrating = false;
    if (sensor_status != MPU6500_OK) {
        return false;
    }

    Attitude_Init(&attitude, reference_g);
    DwtInit();
    sample_period_cycles = SystemCoreClock / IMU_SAMPLE_RATE_HZ;
    timeout_cycles = IMU_READ_TIMEOUT_US * (SystemCoreClock / 1000000U);
    last_start_cycles = DWT->CYCCNT;
    last_sample_cycles = last_start_cycles;
    last_error_count = Mpu6500_GetI2cErrorCount();
    ready = true;
    return true;
}

void Imu_Poll(void) {
    if (!ready) {
        return;
    }
    const uint32_t now = DWT->CYCCNT;

    if (paused) {
        if (HAL_GetTick() - pause_start_ms >= IMU_RETRY_INTERVAL_MS) {
            Mpu6500_RecoverBus();
            paused = false;
            consecutive_faults = 0U;
            last_error_count = Mpu6500_GetI2cErrorCount();
            last_start_cycles = DWT->CYCCNT;
        }
        return;
    }

    /* I2C 错误（NACK/总线错误）同样计入连续故障。 */
    const uint32_t errors = Mpu6500_GetI2cErrorCount();
    if (errors != last_error_count) {
        last_error_count = errors;
        ++consecutive_faults;
    }

    if (Mpu6500_ReadPending()) {
        if ((uint32_t)(now - last_start_cycles) > timeout_cycles) {
            /* 传输卡死（总线被拉住等）：重建 I2C1 后继续，下一轮重新发起。 */
            Mpu6500_RecoverBus();
            ++snapshot.read_timeouts;
            ++consecutive_faults;
            last_start_cycles = DWT->CYCCNT;
        }
    } else if ((uint32_t)(now - last_start_cycles) >= sample_period_cycles &&
               Mpu6500_StartRead()) {
        last_start_cycles = now;
    }

    Mpu6500_Data data;
    if (!Mpu6500_TakeData(&data)) {
        if (consecutive_faults >= IMU_FAULT_THRESHOLD) {
            paused = true;
            pause_start_ms = HAL_GetTick();
        }
        return;
    }

    /* dt 用实际采样间隔，避免假定固定周期。 */
    const uint32_t elapsed_cycles = now - last_sample_cycles;
    last_sample_cycles = now;
    float dt = (float)elapsed_cycles / (float)SystemCoreClock;
    if (!has_sample || dt <= 0.0f || dt > 0.2f) {
        dt = 1.0f / (float)IMU_SAMPLE_RATE_HZ;
        has_sample = true;
    }
    if (!Attitude_Update(&attitude, data.accel_g, data.gyro_dps, dt)) {
        return;
    }
    consecutive_faults = 0U;
    last_error_count = Mpu6500_GetI2cErrorCount();

    for (unsigned int axis = 0U; axis < 3U; ++axis) {
        snapshot.accel_g[axis] = data.accel_g[axis];
        snapshot.gyro_dps[axis] = data.gyro_dps[axis];
    }
    snapshot.temperature_c = data.temperature_c;
    snapshot.roll_deg = attitude.roll_deg;
    snapshot.pitch_deg = attitude.pitch_deg;
    snapshot.yaw_deg = attitude.yaw_deg;
    snapshot.dt_ms = dt * 1000.0f;
    snapshot.read_errors = last_error_count;
    ++snapshot.sample_count;
}

bool Imu_GetSnapshot(Imu_Snapshot* out) {
    if (out == NULL || snapshot.sample_count == 0U) {
        return false;
    }
    *out = snapshot;
    return true;
}

bool Imu_IsReady(void) {
    return ready;
}

bool Imu_IsCalibrating(void) {
    return calibrating;
}

const char* Imu_StatusText(void) {
    if (ready) {
        return "OK";
    }
    switch (sensor_status) {
        case MPU6500_OK:
            return "OK";
        case MPU6500_ERR_PARAM:
            return "PARAM";
        case MPU6500_ERR_BUSY:
            return "BUSY";
        case MPU6500_ERR_IDENTITY:
            return "WHO_AM_I";
        case MPU6500_ERR_RESET:
            return "RESET";
        case MPU6500_ERR_CONFIG:
            return "CONFIG";
        case MPU6500_ERR_CALIBRATION:
            return "CALIBRATION";
        case MPU6500_ERR_I2C:
        default:
            return "NO_I2C";
    }
}
