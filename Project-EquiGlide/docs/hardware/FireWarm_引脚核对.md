# FireWarm · STM32F401RET6 引脚核对

以本轮《STM32F401RET6 引脚分配表.xlsx》（工作表 01、03、04、05）、MuLuoxing MINI32 LQFP64 核心板图，以及 8 路循迹模块的厂商图为准。旧底板截图和新表的 U2 编号不同（例如 5V 的位置编号），**按丝印、网络和 MCU 引脚验板，不要按两个版本混抄 U2 针号**。STM32F401RET6 为 LQFP64，工程中的设备名为 STM32F401RETx。

| 用途 | MCU 引脚 | CubeMX |
|---|---|---|
| 左编码器 A / B | PA15 / PB3 | TIM2 CH1/2 Encoder TI1 and TI2 |
| 右编码器 A / B | PB4 / PB5 | TIM3 CH1/2 Encoder TI1 and TI2 |
| 左 / 右 PWM | PB8 / PB9 | TIM4 PWM CH3/CH4，两路同频 |
| 左轮方向 AIN1/2 | PA4 / PA5 | GPIO 输出 |
| 右轮方向 BIN1/2 | PA6 / PA7 | GPIO 输出 |
| TB6612 STBY | PB10 | GPIO 输出，初始低 |
| MPU6050 SCL / SDA | PB6 / PB7 | I²C1；AD0 接地时地址 0x68 |
| OLED SCL / SDA | PA8 / PC9 | I²C3 |
| W25Q64 SCK / MISO / MOSI | PB13 / PB14 / PB15 | SPI2 Master |
| W25Q64 CS | PB12 | 软件片选，GPIO 输出，初始高 |
| 蓝牙 TX / RX（MCU 侧） | PA2 / PA3 | USART2；交叉接模块 |
| CH340N TX / RX（MCU 侧） | PA9 / PA10 | USART1，115200 8N1；PA11/12 不配原生 USB |
| 红外开关 | PC8 | GPIO 输出，低电平关红外 |
| KEY1/2/3/4 | PC10 / PC11 / PC12 / PC13 | GPIO 输入上拉 |
| 蜂鸣器 / 底板指示灯 | PA0 / PD2 | GPIO 输出 |
| ST-Link | PA13 / PA14 | Serial Wire，不开 JTAG 或 SWO |

## ADC1 扫描与 DMA

按以下顺序放入 9 项；每项采样 84 cycles。DMA2 Stream0 Channel0、外设至内存、循环模式、内存递增、两端 Half Word。项目只配置初始化；ADC 启动、数据处理、阈值标定不属于这次软件修改。

| Rank | 通道 | 引脚 | 顺序 |
|---:|---|---|---|
| 1 | IN10 | PC0 | TRACK_0 / D1 |
| 2 | IN11 | PC1 | TRACK_1 / D2 |
| 3 | IN12 | PC2 | TRACK_2 / D3 |
| 4 | IN13 | PC3 | TRACK_3 / D4 |
| 5 | IN14 | PC4 | TRACK_4 / D5 |
| 6 | IN15 | PC5 | TRACK_5 / D6 |
| 7 | IN1 | PA1 | TRACK_6 / D7 |
| 8 | IN9 | PB1 | TRACK_7 / D8 |
| 9 | IN8 | PB0 | ADC_BAT |

## 上板前

- **PA6 是方向，不是 PWM；PB8/PB9 是 PWM，不是 MPU。**
- 核心板标 B11 的位置在此 LQFP64 实际是 **VCAP1**，不能当 GPIO。PB2 留空。PC6/PC7 留给核心板板载按键/LED，不当底板 GPIO 分配。
- 8 路循迹的 D1–D8 是模拟量，按底板图供 3.3 V，别用 5 V 直接把模拟输出送入 ADC；两块板的 3.3 V 稳压输出别互并。首次调试先断开电机、电池/VM，单独 USB 供电。等 SWD 和串口验证完再验其他外设。
- 老底板与新表的排针编号不可互换。可用核心板自己的 SWD 焊盘；ST-Link 的 3.3 V 供电输出不要与 Type-C 供电并联。
- 芯片复用、封装与 ADC 核对：[ST 数据手册](https://www.st.com/resource/en/datasheet/stm32f401re.pdf)、[RM0368](https://www.st.com/resource/en/reference_manual/dm00096844-stm32f401xbc-and-stm32f401xde-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)。

## 打开工程

解压后用 CubeMX 打开 `FireWarm.ioc` 查看 Pinout & Configuration；这份工程随包带初始化代码，单纯查看引脚不必点 Generate Code。修改配置并准备重新生成时，建议先复制整个工程，在副本生成后对照差异。用 VS Code/CMake 构建时，可以沿用原工程的 `Debug` preset：

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

这次只做芯片与外设初始化，不实现 PID、姿态、循迹、串口业务或 Studio 协议。后续可以先写 USART1 心跳，验证 ST-Link/SWD 下载和 CH340 收到日志，再接其余模块。
