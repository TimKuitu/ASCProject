/* SUTP 60 秒模拟压力测试（PC 端，无需硬件）。
   模拟 115200 8N1 的线路速率与主循环节拍，统计：
     - 实际带宽占用、每秒帧数
     - 帧序号严格 +1（规范 7.5）
     - 每 Schema sample_seq 独立且不跳号
     - TX 队列丢弃次数（背压可见）
     - Idle/描述握手时序

   编译：
     gcc -std=c11 -Wall -Wextra -O2 -ICore/Inc -o build/pc/sutp_stress.exe \
         tests/sutp_stress.c Core/Src/sutp/sutp_{crc,frame,descriptor,uart,telemetry,device}.c
   运行： ./sutp_stress.exe [秒数]
*/
#include "sutp/sutp_config.h"
#include "sutp/sutp_crc.h"
#include "sutp/sutp_descriptor.h"
#include "sutp/sutp_descriptor_data.h"
#include "sutp/sutp_device.h"
#include "sutp/sutp_frame.h"
#include "sutp/sutp_telemetry.h"
#include "sutp/sutp_uart.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BYTES_PER_SECOND 11520.0 /* 115200 8N1 */

static uint8_t wire[1U << 20];
static size_t wire_len;
static uint32_t sim_ms;

/* 在途帧剩余字节；由线路模型按 11520 B/s 递减。 */
static uint32_t line_busy_bytes;

static bool stub_tx(const uint8_t *data, uint16_t length)
{
    if (wire_len + length > sizeof wire)
    {
        return false;
    }
    memcpy(wire + wire_len, data, length);
    wire_len += length;
    line_busy_bytes = length; /* 新帧进入在途状态，按线速消费 */
    return true;
}

static uint32_t stub_micros(void)
{
    return sim_ms * 1000U;
}

static uint32_t stub_tick(void)
{
    return sim_ms;
}

static const SutpUartPort port = {stub_tx, stub_micros, stub_tick};

/* 线路模型：DMA 发送按字节时间推进，主循环节拍 1 ms。 */

typedef struct
{
    uint32_t last_frame_seq;
    uint32_t frame_gaps;
    uint32_t frame_dup;
    uint32_t frames;
    uint32_t last_sample_seq[5];
    uint32_t sample_gaps[5];
    uint32_t samples[5];
    uint32_t crc_bad;
    uint32_t types[96]; /* 0x00..0x5F：覆盖 HELLO(0x10)/DATA(0x20)/COMMAND(0x40) */
} Stats;

static Stats stats;

static void on_frame(const SutpFrameView *frame, void *context)
{
    (void)context;
    if (stats.frames > 0U)
    {
        const int32_t delta = Sutp_SequenceDelta(frame->sequence, stats.last_frame_seq);
        if (delta != 1)
        {
            if (delta == 0)
            {
                ++stats.frame_dup;
            }
            else
            {
                ++stats.frame_gaps;
            }
        }
    }
    stats.last_frame_seq = frame->sequence;
    ++stats.frames;
    if (frame->type < (sizeof stats.types / sizeof stats.types[0]))
    {
        ++stats.types[frame->type];
    }

    if (frame->type == SUTP_TYPE_DATA && frame->payload_len >= 10U)
    {
        const uint16_t schema = (uint16_t)frame->payload[0] | (uint16_t)((uint16_t)frame->payload[1] << 8);
        const uint32_t sample = (uint32_t)frame->payload[2] | ((uint32_t)frame->payload[3] << 8) |
                                ((uint32_t)frame->payload[4] << 16) |
                                ((uint32_t)frame->payload[5] << 24);
        if (schema >= 1U && schema <= 4U)
        {
            if (stats.samples[schema] > 0U)
            {
                const int32_t delta = Sutp_SequenceDelta(sample, stats.last_sample_seq[schema]);
                if (delta != 1)
                {
                    ++stats.sample_gaps[schema];
                }
            }
            stats.last_sample_seq[schema] = sample;
            ++stats.samples[schema];
        }
    }
}

int main(int argc, char **argv)
{
    const unsigned int seconds = (argc > 1) ? (unsigned int)atoi(argv[1]) : 60U;

    SutpUart uart;
    Sutp_Uart_Init(&uart, &port);
    Sutp_Telemetry_Init();

    SutpDevice device;
    if (!Sutp_Device_Boot(&device, &uart, SUTP_DESCRIPTOR_TEXT, 0U))
    {
        printf("boot failed\n");
        return 1;
    }

    /* Host 侧解析器，独立于固件解析器。 */
    SutpFrameParser host_parser;
    Sutp_Frame_Init(&host_parser);

    const uint32_t total_ms = seconds * 1000U;
    uint32_t hello_ms = 0U;
    bool hello_seen = false;
    bool acked = false;
    uint32_t ack_ms = 0U;
    uint32_t first_data_ms = 0U;
    uint32_t total_bytes = 0U;
    uint32_t last_dropped = 0U;

    for (sim_ms = 0U; sim_ms <= total_ms; ++sim_ms)
    {
        /* 模拟 1 ms 主循环：握手 / 遥测 / 泵队列。 */
        if (!acked && sim_ms >= 20U)
        {
            /* Host 在上电 20 ms 后回 HELLO_ACK，device_id = 7。 */
            const uint8_t ack_payload[SUTP_HELLO_ACK_PAYLOAD] = {0x01, 0x00, 0x07, 0x00, 0x00,
                                                                 0x00, 0x02, 0x00, 0x00, 0x00};
            uint8_t ack[SUTP_MAX_FRAME];
            const size_t n = Sutp_Frame_Encode(SUTP_TYPE_HELLO_ACK, 1U, 0U, 7U, ack_payload,
                                               sizeof ack_payload, ack, sizeof ack);
            Sutp_Device_FeedRx(&device, ack, n);
            acked = true;
            ack_ms = sim_ms;
        }

        Sutp_Device_Poll(&device, sim_ms);
        Sutp_Device_TelemetryPoll(&device, sim_ms);

        /* 线路模型：本毫秒能搬走 11.52 字节；搬空在途帧才算 DMA 完成。
           这样丢帧、背压、描述推送耗时都是真实量级。 */
        wire_len = 0U;
        Sutp_Uart_TxPump(&uart);
        static uint32_t millibyte_carry;
        millibyte_carry += 11520U; /* 每 ms 11.52 字节 = 11520 毫字节 */
        uint32_t budget = millibyte_carry / 1000U;
        millibyte_carry -= budget * 1000U;
        while (line_busy_bytes > 0U && budget > 0U)
        {
            const uint32_t step = (line_busy_bytes < budget) ? line_busy_bytes : budget;
            line_busy_bytes -= step;
            budget -= step;
            if (line_busy_bytes == 0U)
            {
                /* 在途帧发完：槽位释放，立即尝试启动下一帧。 */
                (void)Sutp_Uart_TxComplete(&uart);
                Sutp_Uart_TxPump(&uart);
            }
        }

        if (wire_len > 0U)
        {
            total_bytes += (uint32_t)wire_len;
            Sutp_Frame_Feed(&host_parser, wire, wire_len, on_frame, NULL);
            /* 首帧观测 */
            if (!hello_seen && wire_len >= 20U && wire[3] == SUTP_TYPE_HELLO)
            {
                hello_seen = true;
                hello_ms = sim_ms;
            }
            if (first_data_ms == 0U && wire_len >= 20U && wire[3] == SUTP_TYPE_DATA)
            {
                first_data_ms = sim_ms;
            }
            if (getenv("SUTP_TRACE") && uart.tx_dropped != last_dropped)
            {
                printf("  drop at %u ms: total=%u state=%d\n", sim_ms, uart.tx_dropped,
                       (int)device.state);
                last_dropped = uart.tx_dropped;
            }
        }
    }

    const double seconds_f = (double)total_ms / 1000.0;
    printf("SUTP stress (%u s, 1 ms main loop)\n", seconds);
    printf("frames=%u samples: imu=%u pid0=%u motor=%u system=%u\n", stats.frames,
           stats.samples[1], stats.samples[2], stats.samples[3], stats.samples[4]);
    printf("frame_seq_gaps=%u duplicates=%u sample_gaps(imu/pid/motor/system)=%u/%u/%u/%u\n",
           stats.frame_gaps, stats.frame_dup, stats.sample_gaps[1], stats.sample_gaps[2],
           stats.sample_gaps[3], stats.sample_gaps[4]);
    printf("tx_dropped=%u rx_overflow=%u bad_crc=%u\n", uart.tx_dropped, uart.rx_overflow,
           host_parser.stats.bad_crc);
    printf("bytes=%u bandwidth=%.0f B/s (%.1f%% of 115200 8N1)\n", total_bytes,
           (double)total_bytes / seconds_f, 100.0 * ((double)total_bytes / seconds_f) / BYTES_PER_SECOND);
    printf("first_hello=%u ms, ack_at=%u ms, first_data=%u ms\n", hello_ms, ack_ms, first_data_ms);
    printf("frame types:");
    for (unsigned int t = 0U; t < (unsigned int)(sizeof stats.types / sizeof stats.types[0]); ++t)
    {
        if (stats.types[t] != 0U)
        {
            printf(" 0x%02X=%u", t, stats.types[t]);
        }
    }
    printf("\n");

    int failures = 0;
    if (!hello_seen || hello_ms > 100U)
    {
        printf("FAIL: HELLO 未在 100 ms 内发出\n");
        ++failures;
    }
    if (stats.frame_gaps != 0U || stats.frame_dup != 0U)
    {
        printf("FAIL: 帧序号不连续\n");
        ++failures;
    }
    for (uint16_t id = 1U; id <= 4U; ++id)
    {
        if (stats.sample_gaps[id] != 0U || stats.samples[id] == 0U)
        {
            printf("FAIL: schema %u 采样序号异常或未发出\n", id);
            ++failures;
        }
    }
    if (host_parser.stats.bad_crc != 0U)
    {
        printf("FAIL: 出现 CRC 错误\n");
        ++failures;
    }
    if ((double)total_bytes / seconds_f > BYTES_PER_SECOND * 0.85)
    {
        printf("FAIL: 带宽超过线路 85%%\n");
        ++failures;
    }
    printf("%s\n", failures == 0 ? "PASS" : "FAILED");
    return failures == 0 ? 0 : 1;
}