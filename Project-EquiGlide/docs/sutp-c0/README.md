# SmartCar Studio Phase C0.1 — F401 固件适配审计（修订版）

> **2026-12-10 后记：历史审计文档。** 其中描述的 V1/V2 与 SUTP 双协议并存状态
> 已经结束——V1/V2 协议源码已全部删除，固件只保留 SUTP v1。
> 本文的缺陷清单、字段映射与实测数字仍然有效，构建方式是历史的。
> 当前结构见 `docs/README.md`。

- 审计对象：`Project-EquiGlide/FireWarm`，分支 `feature/wheel-speed-pi`，HEAD `857d2d5`
- 日期：2026-12-10
- 性质：**只读审计**。未修改任何固件源码、未烧录、未连接真机、未发送电机命令。
- 规范依据：`SmartCar Studio/02_pre-release/SmartCarStudio-Internal-SUTP-PhaseB2/docs/sutp/SUTP-v1-协议规范.md`（文档版本 1.1）

## 交付物

| # | 文件 | 内容 |
|---|---|---|
| 0 | [修订报告.md](修订报告.md) | **先读这个**：C0 → C0.1 的全部勘误与数字变动 |
| 1 | [01-固件现状审计.md](01-固件现状审计.md) | MCU / 时钟 / 引脚 / 外设 / 协议 / 控制链路 / 六项发现 |
| 2 | [02-字段映射表.md](02-字段映射表.md) | 命名规则、4 个 Schema 共 27 字段、带宽与描述体积复算 |
| 3 | [03-模块架构.md](03-模块架构.md) | 五层划分、握手状态机、RAM/Flash 预算 |
| 4 | [04-互斥构建方案.md](04-互斥构建方案.md) | CMake 选项、源码守卫、中断文件清单、依赖清理 |
| 5 | [05-UART与实时性风险.md](05-UART与实时性风险.md) | DMA 架构、四类故障分级、实时性清单 |
| 6 | [06-C1到C7实施计划.md](06-C1到C7实施计划.md) | **C1 任务书** + C2–C7 计划与验收 |
| 7 | [07-命令表设计草案.md](07-命令表设计草案.md) | COMMAND 通道的阻碍与两个候选方案（C4 输入） |
| 8 | [firewarm-descriptor.json](firewarm-descriptor.json) | **已用 Host 解析器验证通过**的描述正文（2 236 B / 5 片），C3 直接引用 |

## 三条被推翻的 C0 结论

1. **UART 收发共用 HAL 锁** —— 不成立。本仓库 HAL 的发送用 `gState`、接收用 `RxState`，收发路径不调 `__HAL_LOCK`。
2. **双电机** —— 不成立。`motor_control.c` 只驱动左轮，右轮字段在遥测里恒为 0。
3. **`pid` Schema 加 `controller` 字段** —— 不可行。Host 从 schema 名 `pid0` 解析控制器号，字段 key 也不能带 schema 前缀。

## 三条真实且必须修的固件问题

1. **接收故障恢复会让接收永久停摆**（`main.c:188-207`）：只有 `RxState == READY` 才重挂，错误回调不复位状态。
2. **任何串口错误都无条件停车**（同处 `MotorControl_Abort()`）：串口噪声能直接让电机停转。
3. **256 B 环形缓冲低于规范要求的 640 B**：115200 下只够 22.2 ms。

## 关键数字（均可复算）

| 项 | 值 |
|---|---:|
| 稳态带宽 | 4 587 B/s（占 115200 的 39.8 %） |
| `imu` 整帧 | 84 B |
| `pid0` 整帧 | 58 B |
| `motor` 整帧 | 40 B |
| `system` 整帧 | 37 B |
| 描述体积 | 2 236 B / 5 片 |
| SUTP RAM | 3 024 B |
| SUTP Flash（估） | ≈7.7 KB |

## 验证强度

| 结论 | 验证方式 |
|---|---|
| 4 个 Schema / 27 字段 / 84·58·40·37 B | **Host 真实解析器 + 编码器实测**（`parse_descriptor` / `encode_data` / `encode_frame`），非推算 |
| 描述 2 236 B / 5 片 | 同上，`parse_descriptor` 接受该 JSON 并回读 27 字段 |
| V1 帧长 57·46·36·28 | 对照 `studio_telemetry.c:12-15` 的宏定义 |
| 单电机 | 固件代码 + `SYSTEM_FLAGS` bit0 自声明 + Host `capability.hpp` 规则 |
| 字段命名（`pid0` / 无前缀 key） | Host `device_model.cpp:33`、`layout_store_test.cpp:136` |
| Host 黄金向量 | `sutp_test.exe` 实跑 `543 checks, 0 failures` |
| TIM10 未启动、缓冲 256 B、无统一发送队列 | 全仓 `grep` 实测 |
| Flash 71 272 B / RAM 5 116 B | 本机 `build/c0check` 重新构建后的 `arm-none-eabi-size`，GCC 14.3.1 |

## 未验证项

以下**未实测**：

- 主循环单轮耗时（P95 / 最大值）
- `HAL_UARTEx_ReceiveToIdle_DMA` 在高频 IDLE 下是否抖动
- I2C 连续 NACK 的实际累计耗时
- SUTP 的 Flash / RAM 实际增量（均为估算）
- 真实串口带宽与丢帧率
- 与 Host 的端到端联调

## 停止点

C0.1 完成，不进入 C1，不修改任何固件源码，等待人工批准。
