// 固件 ↔ Host 端到端闭环：把 Project-EquiGlide 的 SUTP 固件源码（不含 HAL 胶水）
// 直接编进本程序，用 Host 真实的 FrameStream / HandshakeSession / DeviceRuntime
// 解析它产生的字节流。这是"模拟设备"之外唯一的双向验证：
//   固件出 HELLO → Host 回 HELLO_ACK → 固件推描述 → 固件出 DATA → Host 建模。
//
// 编译见 tools/run_host_e2e.sh。Host 源码路径由 SMARTCR_HOME 传入。
#include "sutp/device_model.hpp"
#include "sutp/device_runtime.hpp"
#include "sutp/codec.hpp"
#include "sutp/sample_bridge.hpp"
#include "telemetry.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <variant>
#include <string>
#include <vector>

extern "C" {
#include "sutp/sutp_config.h"
#include "sutp/sutp_descriptor_data.h"
#include "sutp/sutp_device.h"
#include "sutp/sutp_telemetry.h"
#include "sutp/sutp_uart.h"
}

namespace {

int checks = 0;
int failures = 0;

void check(bool condition, const char *what)
{
    ++checks;
    if (!condition)
    {
        ++failures;
        std::printf("FAIL %s\n", what);
    }
}

/* ---- 固件端口桩：把 TX 字节收进 vector，时间由测试推进 ---- */
std::vector<std::uint8_t> wire;
std::uint32_t fake_us = 0;
std::uint32_t fake_ms = 0;

extern "C" bool stub_start_tx(const std::uint8_t *data, std::uint16_t length)
{
    wire.insert(wire.end(), data, data + length);
    return true;
}
extern "C" std::uint32_t stub_micros(void)
{
    return fake_us;
}
extern "C" std::uint32_t stub_tick(void)
{
    return fake_ms;
}

const SutpUartPort stub_port = {stub_start_tx, stub_micros, stub_tick};

} // namespace

int main()
{
    using namespace smartcar;
    using namespace smartcar::sutp;

    SutpUart uart;
    Sutp_Uart_Init(&uart, &stub_port);
    Sutp_Telemetry_Init();

    SutpDevice device;
    if (!Sutp_Device_Boot(&device, &uart, SUTP_DESCRIPTOR_TEXT, 0U))
    {
        std::printf("FAIL device boot\n");
        return 1;
    }

    /* Host 侧：真实运行时 + 字节流解析器 */
    std::vector<Wire> host_tx;
    DeviceRuntime runtime({.transmit = [&](Wire bytes) { host_tx.push_back(std::move(bytes)); },
                           .descriptor_ready = [](const DeviceDescriptor &) {},
                           .notice = [](std::string_view text) {
                               std::printf("notice: %.*s\n", (int)text.size(), text.data());
                           }});
    FrameStream stream;

    auto pump_host_output = [&]() {
        /* Host 发出的 HELLO_ACK 交给固件解析器（模拟回线）。 */
        for (auto &bytes : host_tx)
        {
            Sutp_Device_FeedRx(&device, bytes.data(), bytes.size());
        }
        host_tx.clear();
    };

    auto run_device = [&](std::uint32_t tick_ms) {
        fake_ms = tick_ms;
        fake_us = tick_ms * 1000U;
        wire.clear();
        Sutp_Device_Poll(&device, tick_ms);
        Sutp_Device_TelemetryPoll(&device, tick_ms);
        Sutp_Uart_TxPump(&uart);
        /* 把每帧当作"一次 DMA 完成"排空队列。 */
        for (int guard = 0; guard < 32; ++guard)
        {
            if (Sutp_Uart_TxIdle(&uart))
            {
                break;
            }
            (void)Sutp_Uart_TxComplete(&uart);
            Sutp_Uart_TxPump(&uart);
        }
        if (!wire.empty())
        {
            stream.feed(Bytes(wire), [&](const Frame &frame) {
                runtime.observe(frame, tick_ms / 1000.0);
            });
            pump_host_output();
        }
    };

    /* 1. 上电首帧：HELLO，device_id = 0 */
    run_device(0U);
    check(!wire.empty(), "device emits HELLO at boot");
    check(!runtime.connected(), "not connected before ACK");
    check(runtime.device_id() != 0U, "host assigned a non-zero device id");

    /* 2. 固件改用自己的 id，推描述，Host 建模 */
    for (int step = 1; step <= 200; ++step)
    {
        run_device(static_cast<std::uint32_t>(step * 5U));
        if (runtime.descriptor_ready())
        {
            break;
        }
    }
    check(runtime.connected(), "session established after first addressed frame");
    check(runtime.descriptor_ready(), "descriptor accepted by host parser");
    std::printf("descriptor_accepts=%llu rejects=%llu notice=%s\n",
                (unsigned long long)runtime.descriptor_versions_accepted(),
                (unsigned long long)runtime.descriptor_rejections(),
                runtime.last_notice().c_str());

    const DeviceModel *model = runtime.model();
    check(model != nullptr, "host exposes device model");
    if (model == nullptr)
    {
        std::printf("%d checks, %d failures\n", checks, failures);
        return 1;
    }
    check(model->descriptor().schemas.size() == 4U, "four schemas");
    check(model->device_id() == "firewarm-f401", "device identity from descriptor");
    std::size_t fields = 0U;
    for (const auto &schema : model->descriptor().schemas)
    {
        fields += schema.fields.size();
    }
    check(fields == 27U, "27 fields declared");

    /* 3. DATA 开始流动，通道值到达 */
    SutpTelemetryState *state = Sutp_Telemetry_State();
    state->rate_hz = 25U;
    state->roll_deg = 1.5f;
    state->pitch_deg = -2.5f;
    state->yaw_deg = 33.0f;
    state->pid_target = 30.0f;
    state->pid_actual = 29.4f;
    state->motor_speed_rpm = 29.4f;
    state->motor_pwm_permille = 420;
    state->motor_count = 12345;
    state->uptime_ms = 5000U;
    state->system_state = 0U;
    state->fault = false;

    std::map<std::string, Value> channels;
    std::uint64_t samples = 0U;
    for (int step = 0; step < 60; ++step)
    {
        fake_ms += 40U;
        Sutp_Device_Poll(&device, fake_ms);
        Sutp_Device_TelemetryPoll(&device, fake_ms);
        wire.clear();
        Sutp_Uart_TxPump(&uart);
        for (int guard = 0; guard < 32; ++guard)
        {
            if (Sutp_Uart_TxIdle(&uart))
            {
                break;
            }
            (void)Sutp_Uart_TxComplete(&uart);
            Sutp_Uart_TxPump(&uart);
        }
        if (wire.empty())
        {
            continue;
        }
        stream.feed(Bytes(wire), [&](const Frame &frame) {
            runtime.observe(frame, fake_ms / 1000.0);
            const Sample sample = to_sample(*model, frame, fake_ms / 1000.0, Source::Simulation);
            if (!sample.values.empty())
            {
                ++samples;
                for (const Reading &reading : sample.values)
                {
                    channels[reading.id] = reading.value;
                }
            }
        });
        pump_host_output();
    }
    check(samples > 0U, "host decoded DATA samples");
    check(runtime.data_frames() > 0U, "runtime counted data frames");

    /* 4. 关键通道按描述 key 出现，且数值正确 */
    for (const auto &entry : channels)
    {
        std::printf("channel: %s\n", entry.first.c_str());
    }
    check(channels.count("imu.Roll") == 1U, "imu.Roll channel present");
    check(channels.count("pid0.Target") == 1U, "pid0.Target channel present");
    check(channels.count("motor.Left_PWM") == 1U, "motor.Left_PWM channel present");
    check(channels.count("system.Uptime") == 1U, "system.Uptime channel present");

    /* 5. 数值按描述类型解码正确（不是"只要有 key 就算过"） */
    const auto expect = [&](const char *id, double want, double tol) {
        const auto it = channels.find(id);
        if (it == channels.end())
        {
            check(false, id);
            return;
        }
        const double got = std::holds_alternative<float>(it->second)
                                   ? (double)std::get<float>(it->second)
                                   : (double)std::get<std::int32_t>(it->second);
        const bool ok = std::fabs(got - want) <= tol;
        if (!ok)
        {
            std::printf("  value mismatch %s: got %.3f want %.3f\n", id, got, want);
        }
        check(ok, id);
    };
    expect("imu.Roll", 1.5, 1e-4);
    expect("imu.Yaw", 33.0, 1e-4);
    expect("pid0.Target", 30.0, 1e-4);
    expect("pid0.Actual", 29.4, 1e-4);
    expect("motor.Left_Speed", 29.4, 1e-4);
    expect("motor.Left_PWM", 420.0, 0.5);
    expect("motor.Left_Count", 12345.0, 0.5);

    std::printf("%d checks, %d failures, samples=%llu, data_frames=%llu\n", checks, failures,
                static_cast<unsigned long long>(samples),
                static_cast<unsigned long long>(runtime.data_frames()));
    return failures == 0 ? 0 : 1;
}