/* SUTP 协议层与传输层 PC 自测。
   覆盖：CRC 标准向量、黄金帧逐字节、长度窗口、重同步、截断、
        描述分片与 CRC32、RX 环形回绕与溢出、TX 队列背压、故障分级、
        设备状态机的 HELLO 重发/描述门禁/DATA 门禁。

   编译（仓库根 Project-EquiGlide/FireWarm）：
     gcc -std=c11 -Wall -Wextra -O2 -ICore/Inc -o build/sutp_selftest.exe \
         tests/sutp_selftest.c Core/Src/sutp/sutp_{crc,frame,descriptor,uart,telemetry,device}.c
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
#include <string.h>

static int checks;
static int failures;

#define CHECK(cond, what)                                                     \
    do                                                                        \
    {                                                                         \
        ++checks;                                                             \
        if (!(cond))                                                          \
        {                                                                     \
            ++failures;                                                       \
            printf("FAIL %s:%d %s\n", __FILE__, __LINE__, what);              \
        }                                                                     \
    } while (0)

/* ---------- CRC 向量（golden-vectors.json） ---------- */
static void test_crc(void)
{
    const char *digits = "123456789";
    CHECK(Sutp_Crc16((const uint8_t *)digits, 9U) == 0x29B1U, "crc16 standard vector");
    CHECK(Sutp_Crc16((const uint8_t *)"", 0U) == 0xFFFFU, "crc16 empty input");
    const uint8_t zero = 0x00U;
    CHECK(Sutp_Crc16(&zero, 1U) == 0xE1F0U, "crc16 0x00");
    const uint8_t magic[2] = {0xA5U, 0x5AU};
    CHECK(Sutp_Crc16(magic, 2U) == 0x043BU, "crc16 a55a");

    CHECK(Sutp_Crc32((const uint8_t *)digits, 9U) == 0xCBF43926U, "crc32 standard vector");
    CHECK(Sutp_Crc32((const uint8_t *)"sutp", 4U) == 0x11A2B71BU, "crc32 sutp");
}

/* ---------- 帧编码：与 Host 黄金向量逐字节一致 ---------- */
static void test_frame_encoding(void)
{
    uint8_t frame[600];
    /* hello_minimal：seq=1, time=1000, id=0 */
    const uint8_t hello_payload[18] = {0x01, 0x00, 0x01, 0x00, 0x05, 0x00, 0x07,
                                       0x00, 0x00, 0x00, 0x02, 0x01, 0x81, 0x05,
                                       0x45, 0xE6, 0x5C, 0xE6};
    const size_t n = Sutp_Frame_Encode(SUTP_TYPE_HELLO, 1U, 1000U, 0U, hello_payload,
                                       sizeof hello_payload, frame, sizeof frame);
    CHECK(n == 38U, "hello frame length 38");
    static const uint8_t golden[] = {0xA5, 0x5A, 0x03, 0x10, 0x12, 0x00, 0x01, 0x00, 0x00, 0x00,
                                     0xE8, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00,
                                     0x01, 0x00, 0x05, 0x00, 0x07, 0x00, 0x00, 0x00, 0x02, 0x01,
                                     0x81, 0x05, 0x45, 0xE6, 0x5C, 0xE6, 0xAF, 0xCF};
    CHECK(n == sizeof golden && memcmp(frame, golden, sizeof golden) == 0,
          "hello frame matches golden-vectors byte for byte");

    /* 长度窗口外必须拒绝编码 */
    CHECK(Sutp_Frame_Encode(SUTP_TYPE_HELLO, 1U, 0U, 0U, hello_payload, 17U, frame,
                            sizeof frame) == 0U,
          "hello rejects wrong payload length");
    CHECK(Sutp_Frame_Encode(0x04U, 1U, 0U, 0U, hello_payload, 18U, frame, sizeof frame) == 0U,
          "reserved type cannot be encoded");
}

typedef struct
{
    SutpFrameView captured[16];
    uint8_t payload_copy[16][SUTP_MAX_PAYLOAD];
    int count;
} Capture;

static void capture_frame(const SutpFrameView *frame, void *context)
{
    Capture *capture = (Capture *)context;
    if (capture->count >= 16)
    {
        return;
    }
    capture->captured[capture->count] = *frame;
    memcpy(capture->payload_copy[capture->count], frame->payload, frame->payload_len);
    capture->captured[capture->count].payload = capture->payload_copy[capture->count];
    ++capture->count;
}

static void test_frame_parsing(void)
{
    uint8_t frame[600];
    const uint8_t hello_payload[18] = {0x01, 0x00, 0x01, 0x00, 0x05, 0x00, 0x07,
                                       0x00, 0x00, 0x00, 0x02, 0x01, 0x81, 0x05,
                                       0x45, 0xE6, 0x5C, 0xE6};
    const size_t n = Sutp_Frame_Encode(SUTP_TYPE_HELLO, 7U, 1234U, 9U, hello_payload,
                                       sizeof hello_payload, frame, sizeof frame);

    SutpFrameParser parser;
    Capture capture;
    memset(&capture, 0, sizeof capture);
    Sutp_Frame_Init(&parser);

    /* 逐字节喂入：截断时不得误判。 */
    for (size_t i = 0; i + 1U < n; ++i)
    {
        Sutp_Frame_Feed(&parser, &frame[i], 1U, capture_frame, &capture);
        CHECK(capture.count == 0, "partial frame not delivered");
    }
    Sutp_Frame_Feed(&parser, &frame[n - 1U], 1U, capture_frame, &capture);
    CHECK(capture.count == 1, "complete frame delivered");
    CHECK(capture.captured[0].type == SUTP_TYPE_HELLO, "type preserved");
    CHECK(capture.captured[0].sequence == 7U, "sequence preserved");
    CHECK(capture.captured[0].device_time_us == 1234U, "timestamp preserved");
    CHECK(capture.captured[0].device_id == 9U, "device id preserved");
    CHECK(parser.stats.accepted == 1U, "accepted counted");

    /* 负载内的 A5 5A 不得切成两帧（规范 8.1 D）。 */
    uint8_t nested[SUTP_MAX_PAYLOAD];
    memset(nested, 0x11, sizeof nested);
    nested[0] = SUTP_MAGIC0;
    nested[1] = SUTP_MAGIC1;
    nested[2] = SUTP_VERSION;
    nested[3] = SUTP_TYPE_HELLO;
    const size_t m = Sutp_Frame_Encode(SUTP_TYPE_DATA, 3U, 0U, 1U, nested, 40U, frame, sizeof frame);
    CHECK(m == 60U, "data frame 60 bytes");
    Sutp_Frame_Init(&parser);
    memset(&capture, 0, sizeof capture);
    Sutp_Frame_Feed(&parser, frame, m, capture_frame, &capture);
    CHECK(capture.count == 1, "payload containing magic is not split");

    /* 单字节翻转必须被 CRC 拦下（改在负载区，长度仍合法）。 */
    frame[25] ^= 0x01U;
    Sutp_Frame_Init(&parser);
    memset(&capture, 0, sizeof capture);
    Sutp_Frame_Feed(&parser, frame, m, capture_frame, &capture);
    CHECK(capture.count == 0, "bit flip rejected");
    CHECK(parser.stats.bad_crc == 1U, "bad_crc counted");

    /* 随机噪声：0 帧接受。 */
    uint8_t noise[2000];
    for (size_t i = 0; i < sizeof noise; ++i)
    {
        noise[i] = (uint8_t)((i * 37U + 11U) & 0xFFU);
    }
    Sutp_Frame_Init(&parser);
    memset(&capture, 0, sizeof capture);
    Sutp_Frame_Feed(&parser, noise, sizeof noise, capture_frame, &capture);
    CHECK(capture.count == 0, "noise produces no frames");

    /* 超长帧：长度超出窗口即拒收，并能在其后找回真帧。 */
    uint8_t stream[700];
    size_t pos = 0U;
    stream[pos++] = SUTP_MAGIC0;
    stream[pos++] = SUTP_MAGIC1;
    stream[pos++] = SUTP_VERSION;
    stream[pos++] = SUTP_TYPE_HELLO;
    stream[pos++] = 0xFFU;
    stream[pos++] = 0x01U;
    for (unsigned int i = 0; i < 20U; ++i)
    {
        stream[pos++] = 0x00U;
    }
    const size_t g = Sutp_Frame_Encode(SUTP_TYPE_HELLO, 5U, 0U, 2U, hello_payload,
                                       sizeof hello_payload, stream + pos, sizeof stream - pos);
    pos += g;
    Sutp_Frame_Init(&parser);
    memset(&capture, 0, sizeof capture);
    Sutp_Frame_Feed(&parser, stream, pos, capture_frame, &capture);
    CHECK(capture.count == 1, "真帧在超长伪帧之后仍可解出");
    CHECK(parser.stats.bad_length > 0U, "bad_length counted");

    /* 回绕安全差值 */
    CHECK(Sutp_SequenceDelta(0U, 0xFFFFFFFFU) == 1, "sequence wrap delta 1");
    CHECK(Sutp_SequenceDelta(5U, 10U) == -5, "sequence negative delta");
}

/* ---------- 描述 ---------- */
static void test_descriptor(void)
{
    SutpDescriptor descriptor;
    CHECK(Sutp_Descriptor_Init(&descriptor, SUTP_DESCRIPTOR_TEXT), "descriptor init");
    CHECK(descriptor.length == 2236U, "descriptor length 2236");
    CHECK(descriptor.chunk_count == 5U, "descriptor chunks 5");
    CHECK(descriptor.crc32 == 0x3323C69EU, "descriptor crc32");

    size_t total = 0U;
    for (uint16_t i = 0U; i < descriptor.chunk_count; ++i)
    {
        size_t offset = 0U, length = 0U;
        CHECK(Sutp_Descriptor_Chunk(&descriptor, i, &offset, &length) == length, "chunk length");
        CHECK(offset == total, "chunk offset continuous");
        total += length;
    }
    CHECK(total == descriptor.length, "chunks cover descriptor");

    /* 描述必须是合法紧凑 JSON 的起点与末尾 */
    CHECK(SUTP_DESCRIPTOR_TEXT[0] == '{', "descriptor starts with brace");
    CHECK(SUTP_DESCRIPTOR_TEXT[descriptor.length - 1U] == '}', "descriptor ends with brace");
}

/* ---------- 传输层 ---------- */
static uint8_t hw_tx[4096];
static uint16_t hw_tx_len;
static uint32_t hw_us;
static uint32_t hw_ms;

static bool hw_start_tx(const uint8_t *data, uint16_t length)
{
    if (hw_tx_len + length > sizeof hw_tx)
    {
        return false;
    }
    memcpy(hw_tx + hw_tx_len, data, length);
    hw_tx_len = (uint16_t)(hw_tx_len + length);
    return true;
}

static uint32_t hw_micros(void)
{
    return hw_us;
}

static uint32_t hw_tick(void)
{
    return hw_ms;
}

static const SutpUartPort hw_port = {.start_tx = hw_start_tx, .micros = hw_micros, .tick = hw_tick};

static void test_uart(void)
{
    SutpUart uart;
    Sutp_Uart_Init(&uart, &hw_port);
    CHECK(Sutp_Uart_RxAvailable(&uart) == 0U, "rx empty");

    /* 写入 3 字节并读回 */
    uart.rx_ring[0] = 'A';
    uart.rx_ring[1] = 'B';
    uart.rx_ring[2] = 'C';
    Sutp_Uart_RxCommit(&uart, 3U);
    CHECK(Sutp_Uart_RxAvailable(&uart) == 3U, "rx available 3");
    uint8_t out[8];
    CHECK(Sutp_Uart_RxRead(&uart, out, sizeof out) == 3U, "rx read 3");
    CHECK(memcmp(out, "ABC", 3U) == 0, "rx bytes preserved");

    /* 回绕：写到接近尾部再跨边界 */
    Sutp_Uart_Init(&uart, &hw_port);
    for (uint32_t i = 0U; i < SUTP_RX_BUFFER; ++i)
    {
        uart.rx_ring[i] = (uint8_t)i;
    }
    Sutp_Uart_RxCommit(&uart, SUTP_RX_BUFFER);
    CHECK(Sutp_Uart_RxRead(&uart, out, sizeof out) == 8U, "wrap read head");
    CHECK(out[0] == 0U && out[7] == 7U, "wrap head bytes");
    Sutp_Uart_RxCommit(&uart, 4U); /* 折回后位置 4 */
    CHECK(Sutp_Uart_RxAvailable(&uart) == SUTP_RX_BUFFER - 8U + 4U, "wrap available length");

    /* 溢出：写指针超前超过缓冲容量 */
    Sutp_Uart_Init(&uart, &hw_port);
    uart.rx_written = SUTP_RX_BUFFER * 3U;
    uart.rx_last_pos = 0U;
    uart.rx_read = 0U;
    Sutp_Uart_RxCommit(&uart, 512U);
    CHECK(uart.rx_overflow > 0U, "overflow counted");
    CHECK(Sutp_Uart_RxAvailable(&uart) <= SUTP_RX_BUFFER, "available bounded");

    /* TX 队列：两槽，第三帧被拒并计数 */
    Sutp_Uart_Init(&uart, &hw_port);
    hw_tx_len = 0U;
    const uint8_t a[4] = {1, 2, 3, 4};
    CHECK(Sutp_Uart_TxQueue(&uart, a, 4U), "queue slot 1");
    CHECK(Sutp_Uart_TxQueue(&uart, a, 4U), "queue slot 2");
    Sutp_Uart_TxPump(&uart);
    CHECK(hw_tx_len == 4U, "first frame on wire");
    /* 两槽已满（一在途一排队），第三帧必须被拒并计数，绝不覆盖在途帧。 */
    CHECK(!Sutp_Uart_TxQueue(&uart, a, 4U), "third frame rejected: queue full");
    CHECK(uart.tx_dropped == 1U, "tx drop counted");
    CHECK(Sutp_Uart_TxComplete(&uart), "complete starts next frame");
    CHECK(hw_tx_len == 8U, "second frame on wire");
    CHECK(Sutp_Uart_TxQueue(&uart, a, 4U), "queue accepts again after a slot frees");
    (void)Sutp_Uart_TxComplete(&uart);
    (void)Sutp_Uart_TxComplete(&uart);
    CHECK(Sutp_Uart_TxIdle(&uart), "tx idle after drain");

    /* 故障分级：只有 S4 需要停车 */
    CHECK(!Sutp_FaultRequiresStop(SUTP_FAULT_RX_OVERFLOW), "S1 does not stop");
    CHECK(!Sutp_FaultRequiresStop(SUTP_FAULT_BAD_FRAME), "S2 does not stop");
    CHECK(!Sutp_FaultRequiresStop(SUTP_FAULT_IDLE), "S3 does not stop");
    CHECK(Sutp_FaultRequiresStop(SUTP_FAULT_LEASE), "S4 stops");
}

/* ---------- 设备状态机 ---------- */
static void test_device(void)
{
    SutpUart uart;
    Sutp_Uart_Init(&uart, &hw_port);
    hw_tx_len = 0U;
    hw_ms = 10U;
    hw_us = 1000U;

    SutpDevice device;
    CHECK(Sutp_Device_Boot(&device, &uart, SUTP_DESCRIPTOR_TEXT, 10U), "device boot");
    Sutp_Uart_TxPump(&uart);
    CHECK(hw_tx_len == 38U, "HELLO sent at boot");
    CHECK(device.device_id == 0U, "device id 0 before ACK");

    /* 未收到 ACK：DATA 门禁生效 */
    Sutp_Telemetry_Init();
    Sutp_Device_TelemetryPoll(&device, 1000U);
    CHECK(hw_tx_len == 38U, "no DATA before ACK");

    /* 500 ms 未 ACK 重发，首次 + 3 次 */
    uint32_t now = 10U;
    for (int i = 0; i < 3; ++i)
    {
        now += 500U;
        Sutp_Device_Poll(&device, now);
        Sutp_Uart_TxPump(&uart);
        (void)Sutp_Uart_TxComplete(&uart);
        Sutp_Uart_TxPump(&uart);
    }
    CHECK(device.hello_sent == 4U, "HELLO sent 1+3 times");
    now += 500U;
    Sutp_Device_Poll(&device, now);
    CHECK(device.state == SUTP_DEVICE_ORPHANED, "orphaned after retry budget");

    /* 收到 ACK：改用分配 id，开始推描述 */
    hw_tx_len = 0U;
    uint8_t ack_payload[SUTP_HELLO_ACK_PAYLOAD] = {0x01, 0x00, 0x07, 0x00, 0x00, 0x00,
                                                   0x02, 0x00, 0x00, 0x00};
    uint8_t ack[SUTP_MAX_FRAME];
    const size_t ack_len = Sutp_Frame_Encode(SUTP_TYPE_HELLO_ACK, 1U, 0U, 7U, ack_payload,
                                             sizeof ack_payload, ack, sizeof ack);
    Sutp_Device_FeedRx(&device, ack, ack_len);
    CHECK(device.device_id == 7U, "device id adopted");
    CHECK(device.state == SUTP_DEVICE_ACKED, "state acked");
    CHECK(device.descriptor_open, "descriptor begin queued");

    /* 推完描述后进入 STREAMING */
    for (int i = 0; i < 12; ++i)
    {
        Sutp_Device_Poll(&device, now);
        Sutp_Uart_TxPump(&uart);
        (void)Sutp_Uart_TxComplete(&uart);
        Sutp_Uart_TxPump(&uart);
    }
    CHECK(device.state == SUTP_DEVICE_STREAMING, "streaming after descriptor");

    /* 排空在途帧，避免队列满影响后续断言 */
    for (int i = 0; i < 8 && !Sutp_Uart_TxIdle(&uart); ++i)
    {
        Sutp_Uart_TxPump(&uart);
        (void)Sutp_Uart_TxComplete(&uart);
    }

    /* DATA 现在允许，且各 schema 独立 sample_seq */
    hw_tx_len = 0U;
    Sutp_Device_TelemetryPoll(&device, now + 100U);
    Sutp_Uart_TxPump(&uart);
    CHECK(hw_tx_len > 0U, "DATA flows when streaming");
    /* 轮转调度下本轮起点不固定，但每个 schema 的计数必须各自独立且单调。 */
    uint32_t distinct = 0U;
    for (uint16_t id = 1U; id <= 4U; ++id)
    {
        CHECK(Sutp_Telemetry_SampleSeq(id) <= 1U, "sample_seq advanced at most once per call");
        distinct += Sutp_Telemetry_SampleSeq(id);
    }
    CHECK(distinct >= 1U, "at least one schema sampled");

    /* COMMAND 不实现：只计数 */
    uint8_t cmd_payload[4] = {0x01, 0x00, 0x00, 0x00};
    uint8_t cmd[SUTP_MAX_FRAME];
    const size_t cmd_len = Sutp_Frame_Encode(SUTP_TYPE_COMMAND, 2U, 0U, 7U, cmd_payload,
                                             sizeof cmd_payload, cmd, sizeof cmd);
    Sutp_Device_FeedRx(&device, cmd, cmd_len);
    CHECK(device.command_ignored == 1U, "COMMAND ignored and counted");
}

/* ---------- DATA 负载布局 ---------- */
static void test_data_payload(void)
{
    Sutp_Telemetry_Init();
    SutpTelemetryState *state = Sutp_Telemetry_State();
    state->rate_hz = 25U;
    uint8_t payload[SUTP_MAX_PAYLOAD];
    const size_t imu = Sutp_Telemetry_Build(1U, payload, sizeof payload);
    CHECK(imu == 64U, "imu payload 64");
    CHECK(payload[0] == 1U && payload[1] == 0U, "schema id 1");
    CHECK((payload[6] & 0x01U) != 0U, "present mask bit0");

    const size_t pid = Sutp_Telemetry_Build(2U, payload, sizeof payload);
    CHECK(pid == 38U, "pid0 payload 38");
    const size_t motor = Sutp_Telemetry_Build(3U, payload, sizeof payload);
    CHECK(motor == 20U, "motor payload 20");
    const size_t system = Sutp_Telemetry_Build(4U, payload, sizeof payload);
    CHECK(system == 17U, "system payload 17");
    CHECK(Sutp_Telemetry_Build(5U, payload, sizeof payload) == 0U, "unknown schema rejected");
}

/* ---------- 队列满时的一致性（回归：seq 与描述游标不得被提前消耗） ---------- */
static void test_queue_full_integrity(void)
{
    SutpUart uart;
    Sutp_Uart_Init(&uart, &hw_port);
    hw_tx_len = 0U;
    hw_ms = 0U;
    hw_us = 0U;

    SutpDevice device;
    CHECK(Sutp_Device_Boot(&device, &uart, SUTP_DESCRIPTOR_TEXT, 0U), "queue-full boot");
    /* 不泵送：HELLO 占住槽 0，队列仍有 1 个空位。 */

    /* 手动塞满剩余槽位，使后续入队必然失败。 */
    uint8_t filler[SUTP_MAX_FRAME];
    memset(filler, 0x5AU, sizeof filler);
    while (Sutp_Uart_TxFreeSlots(&uart) > 0U)
    {
        CHECK(Sutp_Uart_TxQueue(&uart, filler, 20U), "filler accepted");
    }
    CHECK(Sutp_Uart_TxFreeSlots(&uart) == 0U, "queue saturated");

    /* 队列满时重发 HELLO：序号不得改变。 */
    const uint32_t seq_before = device.sequence;
    Sutp_Device_Poll(&device, 500U);
    CHECK(device.sequence == seq_before, "sequence unchanged when enqueue fails");

    /* 队列满时收到 ACK：DESC_BEGIN 入队失败后，Poll 恢复时必须补发。 */
    uint8_t ack_payload[SUTP_HELLO_ACK_PAYLOAD] = {0x01, 0x00, 0x07, 0x00, 0x00, 0x00,
                                                   0x02, 0x00, 0x00, 0x00};
    uint8_t ack[SUTP_MAX_FRAME];
    const size_t ack_len = Sutp_Frame_Encode(SUTP_TYPE_HELLO_ACK, 2U, 0U, 7U, ack_payload,
                                             sizeof ack_payload, ack, sizeof ack);
    Sutp_Device_FeedRx(&device, ack, ack_len);
    CHECK(device.state == SUTP_DEVICE_ACKED, "acked while queue full");
    CHECK(!device.descriptor_open, "DESC_BEGIN not queued when full");
    CHECK(device.next_chunk == 0U, "chunk cursor untouched after failed begin");

    /* 排空队列，让 Poll 有机会重试描述。 */
    hw_tx_len = 0U;
    for (int guard = 0; guard < 8 && !Sutp_Uart_TxIdle(&uart); ++guard)
    {
        (void)Sutp_Uart_TxComplete(&uart);
        Sutp_Uart_TxPump(&uart);
    }
    CHECK(Sutp_Uart_TxIdle(&uart), "queue drained");

    /* 逐个分片推进直到描述发完，全程记录线上帧序号。 */
    uint32_t last_seq = 0U;
    uint32_t seq_gaps = 0U;
    uint32_t frames = 0U;
    SutpFrameParser parser;
    Sutp_Frame_Init(&parser);
    for (int step = 0; step < 40 && device.state != SUTP_DEVICE_STREAMING; ++step)
    {
        hw_tx_len = 0U;
        Sutp_Device_Poll(&device, 1000U + (uint32_t)step);
        Sutp_Uart_TxPump(&uart);
        for (int guard = 0; guard < 8; ++guard)
        {
            if (Sutp_Uart_TxIdle(&uart))
            {
                break;
            }
            (void)Sutp_Uart_TxComplete(&uart);
            Sutp_Uart_TxPump(&uart);
        }
        if (hw_tx_len > 0U)
        {
            /* 取帧头的序号字段（偏移 6，小端），不依赖回调。 */
            const uint32_t seq = (uint32_t)hw_tx[6] | ((uint32_t)hw_tx[7] << 8);
            if (frames > 0U && seq != last_seq + 1U)
            {
                ++seq_gaps;
            }
            last_seq = seq;
            ++frames;
        }
    }
    CHECK(device.state == SUTP_DEVICE_STREAMING, "descriptor recovered after stall");
    CHECK(frames >= 6U, "descriptor frames observed");
    CHECK(seq_gaps == 0U, "frame sequence stays contiguous after backpressure");
    /* 描述阶段的重试不算丢帧；tx_dropped 应为 0。 */
    CHECK(uart.tx_dropped == 0U, "retries are not counted as drops");
}

int main(void)
{
    test_crc();
    test_frame_encoding();
    test_frame_parsing();
    test_descriptor();
    test_uart();
    test_device();
    test_queue_full_integrity();
    test_data_payload();
    printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}