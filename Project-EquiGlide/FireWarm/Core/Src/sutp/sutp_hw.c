#include "sutp/sutp_hw.h"

#include "sutp/sutp_descriptor_data.h"
#include "sutp/sutp_telemetry.h"
#include "usart.h"

#include <string.h>

#define SUTP_HW_RX_CHUNK 96u

static SutpUart uart;
static SutpDevice device;
static bool started;
static uint8_t rx_chunk[SUTP_HW_RX_CHUNK];

/* ---- SutpUartPort 的固件实现 ---- */

static bool HwStartTx(const uint8_t *data, uint16_t length)
{
    return HAL_UART_Transmit_DMA(&huart1, (uint8_t *)data, length) == HAL_OK;
}

static uint32_t HwMicros(void)
{
    return TIM5->CNT;
}

static uint32_t HwTick(void)
{
    return HAL_GetTick();
}

/* TIM5 作为 1 MHz 自由计数器给帧时间戳用，不参与电机控制。
   APB1 = HCLK（SystemClock_Config 已确认），因此直接用 PCLK1 分频。 */
static void HwMicrosInit(void)
{
    __HAL_RCC_TIM5_CLK_ENABLE();
    TIM5->PSC = HAL_RCC_GetPCLK1Freq() / 1000000U - 1U;
    TIM5->ARR = UINT32_MAX;
    TIM5->EGR = TIM_EGR_UG;
    TIM5->CR1 = TIM_CR1_CEN;
}

static const SutpUartPort hw_port = {
        .start_tx = HwStartTx,
        .micros = HwMicros,
        .tick = HwTick,
};

/* ---- 中断侧回调（由 HAL 弱符号处理后转发） ---- */

/* 由 DMA 计数器推算"缓冲内已写位置"（0 表示本窗口尚未写入）。
   NDTR 在循环模式下到 0 会立即重载，因此 TC 事件里它已经是满值，
   必须单独按事件类型处理，否则每一整圈都会漏记 1024 字节。 */
static uint16_t RxPositionFromDma(const UART_HandleTypeDef *huart)
{
    const uint32_t remaining = __HAL_DMA_GET_COUNTER(huart->hdmarx);
    if (remaining > SUTP_RX_BUFFER)
    {
        return 0U;
    }
    return (uint16_t)(SUTP_RX_BUFFER - remaining);
}

/* 三个事件统一换算成"环形缓冲内已写位置"：
     TC  -> 满窗口（NDTR 已重载，不能读）；
     HT  -> 半窗口；
     IDLE-> 读 NDTR。
   不能直接用 HAL 的 Size 参数：循环模式下 TC 之后紧跟的 IDLE 会再报一次
   满窗口（stm32f4xx_hal_uart.c 的 nb_remaining == RxXferSize 分支），
   直接采用会把一整圈字节重复计入。 */
static uint16_t RxPositionForEvent(const UART_HandleTypeDef *huart)
{
    switch (huart->RxEventType)
    {
    case HAL_UART_RXEVENT_TC:
        return (uint16_t)SUTP_RX_BUFFER;
    case HAL_UART_RXEVENT_HT:
        return (uint16_t)(SUTP_RX_BUFFER / 2U);
    case HAL_UART_RXEVENT_IDLE:
    default:
        return RxPositionFromDma(huart);
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    (void)Size;
    if (huart != &huart1 || !started)
    {
        return;
    }
    Sutp_Uart_RxCommit(&uart, RxPositionForEvent(huart));
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart1 || !started)
    {
        return;
    }
    (void)Sutp_Uart_TxComplete(&uart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart1)
    {
        return;
    }
    SutpHw_OnError(huart->ErrorCode);
}

/* ---- 对外接口 ---- */

SutpUart *SutpHw_Uart(void)
{
    return &uart;
}

bool SutpHw_TxComplete(void)
{
    return Sutp_Uart_TxComplete(&uart);
}

void SutpHw_RxEvent(uint16_t position)
{
    (void)position;
    if (started)
    {
        Sutp_Uart_RxCommit(&uart, RxPositionForEvent(&huart1));
    }
}

uint32_t SutpHw_AcceptedFrames(void)
{
    return device.parser.stats.accepted;
}

uint32_t SutpHw_TxFrames(void)
{
    return uart.tx_sent;
}

void SutpHw_OnError(uint32_t error_code)
{
    if (!started)
    {
        return;
    }
    /* S1/S2：串口噪声与溢出只丢字节、计数，绝不停车。
       ORE/NE/FE 都表现为缓冲内容不可信，重同步接收即可。 */
    (void)error_code;
    if (huart1.RxState != HAL_UART_STATE_BUSY_RX)
    {
        Sutp_Uart_RxResync(&uart);
        (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart1, uart.rx_ring, SUTP_RX_BUFFER);
    }
    Sutp_Uart_ReportFault(&uart, SUTP_FAULT_RX_OVERFLOW);
}

bool SutpHw_Start(uint32_t now_ms)
{
    HwMicrosInit();

    Sutp_Uart_Init(&uart, &hw_port);
    Sutp_Telemetry_Init();
    if (!Sutp_Device_Boot(&device, &uart, SUTP_DESCRIPTOR_TEXT, now_ms))
    {
        return false;
    }
    started = true;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart1, uart.rx_ring, SUTP_RX_BUFFER) != HAL_OK)
    {
        started = false;
        return false;
    }
    Sutp_Uart_TxPump(&uart);
    return true;
}

void SutpHw_Poll(void)
{
    if (!started)
    {
        return;
    }

    /* 1. RX：把环形缓冲里的新字节搬给解析器。 */
    for (;;)
    {
        const size_t got = Sutp_Uart_RxRead(&uart, rx_chunk, sizeof rx_chunk);
        if (got == 0U)
        {
            break;
        }
        Sutp_Device_FeedRx(&device, rx_chunk, got);
    }

    /* 2. 握手 / 描述续传。 */
    const uint32_t now = HAL_GetTick();
    Sutp_Device_Poll(&device, now);

    /* 3. 遥测（仅在描述发完、会话建立后放行）。 */
    Sutp_Device_TelemetryPoll(&device, now);

    /* 4. 启动下一帧 DMA。 */
    Sutp_Uart_TxPump(&uart);
}
