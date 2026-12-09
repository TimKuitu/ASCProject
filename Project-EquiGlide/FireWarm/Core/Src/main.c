/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "gpio.h"
#include "dma.h"
#include "adc.h"
#include "tim.h"
#include "i2c.h"
#include "spi.h"
#include "usart.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "attitude.h"
#include "command_router.h"
#include "command_rx.h"
#include "encoder.h"
#include "motor.h"
#include "motor_control.h"
#include "mpu6050.h"
#include "pid_protocol.h"
#include "studio_telemetry.h"

#include <stdio.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define IMU_SAMPLE_PERIOD_MS  10U
#define IMU_FRESH_LIMIT_MS    50U
#define IMU_RETRY_PERIOD_MS   2000U
#define IMU_READ_FAIL_LIMIT   10U
#define IMU_CALIB_RETRY_LIMIT 3U

/* 每次轮询最多消费的字节数；帧状态跨轮保留，预算不会截断合法 v2 帧。 */
#define COMMAND_POLL_BUDGET 64U

/* System 帧低字节的状态码，与上位机 System_Flags 解析一致 */
#define IMU_STATE_OK          0U
#define IMU_STATE_NO_SAMPLE   2U
#define IMU_STATE_NO_I2C      3U
#define IMU_STATE_WHO_AM_I    5U
#define IMU_STATE_CONFIG      7U
#define IMU_STATE_CALIBRATION 8U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/**
 * @brief  初始化 MPU6050，可选做静止标定。
 * @param  gy_bias 输出陀螺零偏，单位 dps。
 * @param  state 输出状态码，取值见 IMU_STATE_*。
 * @param  calibrate true 时做 1 s 静止标定；运行中恢复总线传 false，沿用原零偏。
 * @retval true 芯片已应答并配置成功。
 * @note   标定失败仍算联机：零偏置 0、状态码为 CALIBRATION，姿态照常输出。
 */
static bool start_imu(float gy_bias[3], uint8_t *state, bool calibrate)
{
    uint8_t who = 0U;
    /* 读失败与读成功但 ID 不符是两种故障，状态码必须分开 */
    if (IMU_ReadWhoAmI(&who) != HAL_OK)
    {
        *state = IMU_STATE_NO_I2C;
        return false;
    }
    if (who != 0x70U)
    {
        *state = IMU_STATE_WHO_AM_I;
        return false;
    }
    if (IMU_Wake() != HAL_OK)
    {
        *state = IMU_STATE_NO_I2C;
        return false;
    }
    HAL_Delay(100U);
    if (IMU_Configure() != HAL_OK)
    {
        *state = IMU_STATE_CONFIG;
        return false;
    }
    HAL_Delay(100U);
    if (!calibrate)
    {
        *state = IMU_STATE_OK;
        return true;
    }
    if (IMU_CalibrateGyro(gy_bias) != HAL_OK)
    {
        gy_bias[0] = gy_bias[1] = gy_bias[2] = 0.0f;
        *state = IMU_STATE_CALIBRATION;
        return true;
    }
    *state = IMU_STATE_OK;
    return true;
}

/**
 * @brief  上电自检：把 I2C 读写结果以 ASCII 打到 USART1，便于用串口助手判断故障层。
 * @param  who WHO_AM_I 读回值。
 * @param  who_ok true 表示读取本身成功。
 */
static void imu_diagnostic(uint8_t who, bool who_ok)
{
    char line[96];
    const int n = snprintf(line, sizeof(line), "FireWarm boot: WHO=%d ID=0x%02X\r\n",
                           who_ok ? 1 : 0, (unsigned)who);
    if (n > 0 && n < (int)sizeof(line))
    {
        (void)HAL_UART_Transmit(&huart1, (uint8_t *)line, (uint16_t)n, 100U);
    }
}

/* USART1 中断只收字节；主循环统一分流：ASCII 行命令或 ver=2 二进制帧。
   两者共用一条字节流，由 PidProtocol_Feed 做结构性隔离。 */
static uint8_t command_rx_byte;
static volatile bool command_rx_fault;

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart1 || huart->ErrorCode != HAL_UART_ERROR_NONE)
    {
        return;
    }
    if (!CommandRx_Push(command_rx_byte))
    {
        command_rx_fault = true;
    }
    if (HAL_UART_Receive_IT(huart, &command_rx_byte, 1U) != HAL_OK)
    {
        command_rx_fault = true;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1)
    {
        command_rx_fault = true;
    }
}

/**
 * @brief  取空环形缓冲并处理串口故障，然后按预算分流本轮收到的字节。
 */
static void PollCommands(void)
{
    if (command_rx_fault)
    {
        /* 串口错误或环形缓冲溢出：丢弃缓冲、重新挂接收，并停车。 */
        __disable_irq();
        CommandRx_Flush();
        command_rx_fault = false;
        if (huart1.RxState == HAL_UART_STATE_READY)
        {
            __HAL_UART_CLEAR_OREFLAG(&huart1);
            if (HAL_UART_Receive_IT(&huart1, &command_rx_byte, 1U) != HAL_OK)
            {
                command_rx_fault = true;
            }
        }
        __enable_irq();
        CommandRouter_ResetLine();
        PidProtocol_LostRxReset();
        MotorControl_Abort();
        return;
    }

    for (unsigned int i = 0U; i < COMMAND_POLL_BUDGET; ++i)
    {
        uint8_t byte;
        if (!CommandRx_Pop(&byte))
        {
            break;
        }
        CommandRouter_Feed(byte);
    }
    if (PidProtocol_TakeLineReset())
    {
        CommandRouter_ResetLine();
    }
}

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void)
{
    /* USER CODE BEGIN 1 */

    /* USER CODE END 1 */

    /* MCU Configuration--------------------------------------------------------*/

    /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
    HAL_Init();

    /* USER CODE BEGIN Init */

    /* USER CODE END Init */

    /* Configure the system clock */
    SystemClock_Config();

    /* USER CODE BEGIN SysInit */

    /* USER CODE END SysInit */

    /* Initialize all configured peripherals */
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_ADC1_Init();
    MX_TIM2_Init();
    MX_TIM3_Init();
    MX_TIM4_Init();
    MX_TIM10_Init();
    MX_I2C1_Init();
    MX_I2C3_Init();
    MX_SPI2_Init();
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();
    /* USER CODE BEGIN 2 */

    /* STBY 先拉低，任何初始化失败都不让桥臂带电。 */
    HAL_GPIO_WritePin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_Pin, GPIO_PIN_RESET);
    Motor_Init();
    if (Encoder_Init() != HAL_OK)
    {
        Error_Handler();
    }
    MotorControl_Init();

    CommandRx_Init();
    PidProtocol_Init();
    CommandRouter_Init();
    StudioTelemetry_Init();

    /* 先单独探一次总线，把结果写成 ASCII，便于区分 I2C 与串口两层故障 */
    uint8_t who = 0U;
    const bool who_ok = (IMU_ReadWhoAmI(&who) == HAL_OK);
    imu_diagnostic(who, who_ok);

    float gy_bias[3] = {0.0f, 0.0f, 0.0f};
    uint8_t imu_state = IMU_STATE_OK;
    bool imu_online = start_imu(gy_bias, &imu_state, true);

    Attitude attitude;
    Attitude_Reset(&attitude);
    /* 用平均重力做初始对齐，避免上电第一屏角度跳变 */
    if (imu_online)
    {
        float gravity[3];
        if (IMU_ReadGravityAverage(gravity) == HAL_OK)
        {
            (void)Attitude_Level(&attitude, gravity);
        }
    }
    uint32_t sample_us = 0U;
    uint32_t now = HAL_GetTick();
    uint32_t sample_tick = now - IMU_SAMPLE_PERIOD_MS;
    uint32_t window_tick = now;
    uint32_t retry_tick = now;
    uint32_t calib_tick = now;
    /* Attitude_Level 已经给 last_tick 之外的字段定好初值，这里补齐时基 */
    attitude.last_tick = now;
    uint16_t valid_in_window = 0U, measured_hz = 0U;
    uint8_t read_failures = 0U;
    uint8_t calib_attempts = 0U;
    float accel_g[3] = {0.0f, 0.0f, 0.0f};
    float gyro_dps[3] = {0.0f, 0.0f, 0.0f};

    if (HAL_UART_Receive_IT(&huart1, &command_rx_byte, 1U) != HAL_OK)
    {
        Error_Handler();
    }

    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */
        /* 1. 串口：命令与调参帧，先于控制拍处理。 */
        PollCommands();

        /* 2. 电机速度环：20 ms 一个控制拍，内部自己有节拍判断。 */
        (void)MotorControl_Poll();

        now = HAL_GetTick();

        /* 3. IMU：离线时周期重连，在线时 10 ms 采一帧。 */
        if (!imu_online && now - retry_tick >= IMU_RETRY_PERIOD_MS)
        {
            retry_tick = now;
            /* 重试不再做 1 s 阻塞标定，沿用上电时算出的零偏 */
            imu_online = start_imu(gy_bias, &imu_state, false);
            Attitude_Reset(&attitude);
            sample_tick = now;
            StudioTelemetry_SetImuStatus(0U, imu_state);
        }
        /* 上电标定失败时补标：等板子放稳后重试，成功即切回 OK */
        if (imu_online && imu_state == IMU_STATE_CALIBRATION && calib_attempts < IMU_CALIB_RETRY_LIMIT &&
            now - calib_tick >= IMU_RETRY_PERIOD_MS)
        {
            calib_tick = now;
            ++calib_attempts;
            if (IMU_CalibrateGyro(gy_bias) == HAL_OK)
            {
                imu_state = IMU_STATE_OK;
                Attitude_Reset(&attitude);
                sample_tick = HAL_GetTick();
            }
            StudioTelemetry_SetImuStatus(measured_hz, imu_state);
        }
        if (imu_online && now - sample_tick >= IMU_SAMPLE_PERIOD_MS)
        {
            sample_tick = now;
            IMU_Raw raw;
            if (IMU_ReadRaw(&raw) == HAL_OK)
            {
                const uint32_t tick = HAL_GetTick();
                read_failures = 0U;
                IMU_ToPhysical(&raw, gy_bias, accel_g, gyro_dps);
                if (Attitude_Update(&attitude, accel_g, gyro_dps, tick))
                {
                    sample_us = TIM5->CNT;
                    ++valid_in_window;
                    if (imu_state == IMU_STATE_NO_SAMPLE)
                    {
                        imu_state = IMU_STATE_OK;
                    }
                    /* 姿态与原始量交给遥测模块，由它与电机帧同批发出。 */
                    const float quat[4] = {
                            attitude.q.w, attitude.q.x, attitude.q.y, attitude.q.z};
                    uint8_t flags = STUDIO_IMU_FLAG_ATTITUDE | STUDIO_IMU_FLAG_GYRO;
                    if (attitude.accel_trusted)
                    {
                        flags |= STUDIO_IMU_FLAG_ACCEL;
                    }
                    StudioTelemetry_SetImu(quat, accel_g, gyro_dps, flags, sample_us);
                }
            }
            else
            {
                /* 单次 NACK 只丢这一帧；连续多次失败才重建总线并重新初始化 */
                if (++read_failures >= IMU_READ_FAIL_LIMIT)
                {
                    read_failures = 0U;
                    IMU_RecoverBus();
                    imu_online = start_imu(gy_bias, &imu_state, false);
                    Attitude_Reset(&attitude);
                    sample_tick = HAL_GetTick();
                }
            }
        }

        /* 采样率统计窗口，每 1 s 结算一次。 */
        now = HAL_GetTick();
        const uint32_t window_ms = now - window_tick;
        if (window_ms >= 1000U)
        {
            measured_hz = (uint16_t)((1000U * valid_in_window) / window_ms);
            window_tick = now;
            valid_in_window = 0U;
        }

        /* 4. 数据新鲜度与状态码，先更新再交给遥测。 */
        if (imu_online && imu_state == IMU_STATE_OK &&
            (!attitude.ready || now - attitude.last_tick > IMU_FRESH_LIMIT_MS))
        {
            imu_state = IMU_STATE_NO_SAMPLE;
        }
        const bool fresh = imu_online && attitude.ready && now - attitude.last_tick <= IMU_FRESH_LIMIT_MS;
        StudioTelemetry_SetImuStatus(fresh ? measured_hz : 0U, imu_state);

        /* 5. 协议补发 ACK / 检查租约超时，再冲刷 v2 响应队列。 */
        PidProtocol_Poll();

        /* 6. 遥测：IMU + PID + 电机 + 系统帧，全部由这里统一发送。 */
        StudioTelemetry_Poll();
    }

    /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /** Configure the main internal regulator output voltage
     */
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

    /** Initializes the RCC Oscillators according to the specified parameters
     * in the RCC_OscInitTypeDef structure.
     */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
     */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
    {
        Error_Handler();
    }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void)
{
    /* USER CODE BEGIN Error_Handler_Debug */
    /* User can add his own implementation to report the HAL error return state */
    __disable_irq();
    while (1)
    {
    }
    /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line)
{
    /* USER CODE BEGIN 6 */
    /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
    /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
