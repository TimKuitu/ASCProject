# ASCProject · Project-EquiGlide

平衡小车（两轮自平衡）主控工程。MCU 为 **STM32F401RET6**（LQFP64，512 KB Flash / 96 KB RAM），
基于 STM32CubeMX + CMake + Ninja + arm-none-eabi-gcc 构建。

## 目录

```
FireWarm/            STM32 固件工程（CubeMX 生成 + 手写用户代码）
  Core/Inc|Src/      外设初始化（gpio/dma/adc/tim/i2c/spi/usart）与用户代码
  cmake/             CubeMX CMake 片段、工具链文件
  tools/uart_test.py PC 端串口自测脚本（pyserial）
  docs/              引脚核对表、引脚 CSV
项目信息/            芯片手册、电机手册、底板资料、引脚分配表
```

## 构建

需要 CMake ≥ 3.22、Ninja、`arm-none-eabi-gcc`（已在 `PATH` 中，推荐 STM32CubeCLT 自带版本）。

```powershell
cd FireWarm
cmake --preset Debug
cmake --build --preset Debug
```

产物在 `FireWarm/build/Debug/FireWarm.elf`，用 ST-Link 通过 SWD（PA13/PA14）下载。

## 串口自测

固件 [Core/Src/uart_test.c](FireWarm/Core/Src/uart_test.c) 提供上板即用的串口链路验证：

- `USART1` PA9/PA10 → CH340N → PC，**115200 8N1**
- `USART2` PA2/PA3 → 蓝牙模块，**9600 8N1**
- 上电打印横幅与时钟摘要，之后每 1 s 一行心跳，底板指示灯 PD2 同步翻转
- 两路串口都支持字符回显 + 行命令

| 命令 | 作用 |
|---|---|
| `help` | 命令列表 |
| `info` | sysclk / PCLK / 波特率 / 接收状态 |
| `ping` | 回复 `pong`，验证收发双向 |
| `echo on\|off` | 开关本地回显 |
| `stats` | 字节数、错误数、丢包数 |
| `clear` | 清零计数 |
| 其它文本 | 回显 `[reply]` 并把整行 `[reverse]` 倒序，用于发现串码 |

PC 端自动判定：

```powershell
pip install -r FireWarm/tools/requirements.txt
python FireWarm/tools/uart_test.py          # 自动识别 CH340
python FireWarm/tools/uart_test.py -p COM7  # 指定端口
python FireWarm/tools/uart_test.py --list   # 列出串口
```

脚本会检查横幅、心跳、`ping`、波特率、时钟、命令回声与倒序、错误计数，
以及**连续两行命令不粘连**，最后给出 PASS/FAIL 与退出码。

### 实现说明

接收没有用 `HAL_UART_Receive_IT`：它和 `HAL_UART_Transmit` 共用 `huart` 的内部锁，
主循环发送时若恰好中断里重新武装接收，会拿到 `HAL_BUSY` 导致接收永久停摆。
本工程改为直接操作寄存器——发送轮询 `TXE`，接收开 `RXNE` 中断，
中断里只把字节塞进环形缓冲，拼行、回显、解析都在主循环完成。
DMA2 Stream0/Channel0 已分配给 ADC1，所以串口不占 DMA。

## 引脚

完整分配见 [docs/FireWarm_引脚核对.md](FireWarm/docs/FireWarm_引脚核对.md) 与
[docs/FireWarm_pinout.csv](FireWarm/docs/FireWarm_pinout.csv)。

| 用途 | 引脚 |
|---|---|
| 左 / 右编码器 | PA15+PB3 / PB4+PB5（TIM2、TIM3 编码器模式） |
| 左 / 右 PWM | PB8 / PB9（TIM4 CH3/CH4） |
| 电机方向 AIN1/2、BIN1/2 | PA4/PA5、PA6/PA7 |
| TB6612 STBY | PB10（初始低） |
| MPU6050 | PB6/PB7（I²C1） |
| OLED | PA8/PC9（I²C3） |
| W25Q64 | PB12–PB15（SPI2，软件片选） |
| 8 路循迹 + 电池 | PC0–PC5、PA1、PB1 / PB0（ADC1 + DMA） |
| 调试串口 / 蓝牙 | PA9+PA10（USART1）/ PA2+PA3（USART2） |

## 上板前

- 首次调试先断开电机与电池/VM，单独 USB 供电，确认 SWD 与串口正常后再接外设。
- 循迹模块 D1–D8 是模拟量，供 3.3 V，不要用 5 V 直接灌进 ADC。
- `PA6` 是方向脚不是 PWM；`PB8/PB9` 是 PWM 不是 I²C。