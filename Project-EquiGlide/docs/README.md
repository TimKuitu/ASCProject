# FireWarm 固件文档索引

固件工程在 `Project-EquiGlide/FireWarm/`，所有文档、交付产物与测试日志集中在**固件目录之外**的本目录。

## 协议

**SUTP v1 是固件唯一协议**（2026-12-10 起）。原 SmartCar Studio V1/V2 协议
（`pid_protocol.c` / `studio_telemetry.c` / `command_*.c` / `port_hw.*`）已全部删除，
不再提供 `v1v2` 构建分支。

| 位置 | 内容 |
|---|---|
| `FireWarm/Core/Inc/sutp/sutp_config.h` | 线缆层常量：帧头 18 B、整帧上限 528 B、RX ≥ 640 B、帧类型、能力位 |
| `FireWarm/Core/Src/sutp/sutp_frame.c` | 帧编码与增量解析、CRC、重同步 |
| `FireWarm/Core/Src/sutp/sutp_descriptor.c` | 描述分片与 CRC32 |
| `FireWarm/Core/Inc/sutp/sutp_descriptor_data.h` | 内嵌描述 JSON（与 `docs/sutp/firewarm-descriptor.json` 一致） |
| `FireWarm/Core/Src/sutp/sutp_device.c` | 握手状态机、DATA 调度、序号管理 |
| `FireWarm/Core/Src/sutp/sutp_uart.c` | TX 队列与环形 RX（与硬件无关） |
| `FireWarm/Core/Src/sutp/sutp_telemetry.c` | 4 个 Schema 27 个通道的采样快照与打包 |
| `FireWarm/Core/Src/sutp/sutp_hw.c` | USART1 DMA/IDLE/TIM5 固件胶水 |

规范权威源：`SmartCarStudio-Internal-SUTP-PhaseB2/docs/sutp/SUTP-v1-协议规范.md`（文档版本 1.1）。

## 本目录结构

| 路径 | 内容 |
|---|---|
| `sutp/` | 适配报告、真机验收步骤、描述 JSON |
| `sutp-c0/` | Phase C0/C0.1 只读审计（9 份，含字段映射、互斥构建方案、UART 风险） |
| `artifacts/` | Release 固件 ELF/BIN/HEX 与 `sha256.txt` |
| `test-logs/` | `tools/run_all_tests.sh` 的最新输出；`archive/` 放历史快照 |
| `hardware/` | 引脚分配 CSV 与引脚核对表 |
| `速度环调参.md` | 速度环调参入口、默认增益依据、实车步骤 |

## 常用命令

```bash
export PATH="/c/Dev/STM32CubeCLT/GNU-tools-for-STM32/bin:$PATH"
cd Project-EquiGlide/FireWarm

cmake --preset Debug   && cmake --build --preset Debug
cmake --preset Release && cmake --build --preset Release

bash tools/run_all_tests.sh    # 5 套 PC 测试 + 固件↔Host 闭环，日志落 docs/test-logs/
bash tools/make_artifacts.sh   # Release 产物写入 docs/artifacts/
```

## 当前实测

| 项 | 值 |
|---|---|
| Release Flash / RAM | 33 296 B（6.35 %）/ 8 856 B（9.01 %） |
| 编译警告（`-Wall -Wextra`） | 0 |
| SUTP 协议自测 | 137 项通过 |
| 固件 ↔ Host 闭环 | 22 项通过，27 通道全部解码 |
| 60 s 压力 | 4 552 帧、4 612 B/s（40.0 %），零丢帧 |
| 上板状态 | **未烧录、未连真机** |