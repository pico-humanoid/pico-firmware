# NUCLEO-G474RE · 固件接口与接线

本页按 [CubeMX 配置](../../firmware/PICO_CAN/PICO_CAN.ioc)和[构建预设](../../firmware/PICO_CAN/CMakePresets.json)列出接口用途。表中引脚是开发板侧的信号方向，不代表所有设备都已通过实物联调。

## 遥控器、指示灯、蜂鸣器和串口

| 信号 | MCU 引脚 | 固件用途 |
| --- | --- | --- |
| CH5 PWM（默认） | PA0 / A0 / CN7-28，TIM2_CH1 | 三种固件均默认使用此输入 |
| CH5 PWM（备选） | PA1 / A1 / CN7-30，TIM2_CH2 | 仅配置 `-DPICO_RC_CH5_PIN=PA1` 并重新编译时使用 |
| 模式 LED | PA5 | 显示已确认的模式 |
| 底板有源蜂鸣器 `BUZZER` | PB0 / CN7-34 | 高电平控制底板驱动管 Q1，输出模式提示和故障报警 |
| 底板绿灯 `LED_G` | PB1 / CN10-24 | 模式确认后与 PA5 同步 |
| 底板红灯 `LED_R` | PB2 / CN10-22 | 自检、切换、故障和 RcBench 接收提示 |
| LPUART1 | PA2 TX / PA3 RX，AF12 | ST-LINK 虚拟串口，115200，8N1。RcBench 输出文本，整机版使用工作台二进制协议 |
| USART1 | PA9 TX / CN10-21，PA10 RX / CN10-33，AF7 | 仅整机版：上位机串口，921600，8N1，DMA 收发 |

[接收机输入捕获](../../firmware/PICO_CAN/App/robot/Peripheral/rc_capture.c)只启用一路 CH5。预设在配置时指定 PA0；使用 PA1 时应在同一条配置命令中覆盖该选项，例如在 `firmware/PICO_CAN/` 执行 `cmake --preset RcBench -DPICO_RC_CH5_PIN=PA1`，再执行 `cmake --build --preset RcBench`。重新运行默认构建脚本会恢复 PA0。

| 物理挡位 | 高电平脉宽 | 模式 | 稳定后每组闪烁 |
| --- | --- | --- | --- |
| 0 | 1800–2100 µs | 零力矩 | 1 次 |
| 1 | 1350–1650 µs | 阻尼 | 2 次 |
| 2 | 900–1200 µs | 调试 | 3 次 |

[挡位判定](../../firmware/PICO_CAN/App/robot/Modules/rc_switch.c)要求周期为 8–30 ms，连续 3 帧稳定后才接受挡位。先保持物理 0 挡接管。整机版还需电机反馈确认；RcBench 在本地模拟确认。详见[整机驱动说明](../Robot14_Driver.md)。

### 指示灯

三种固件共用[声光提示逻辑](../../firmware/PICO_CAN/App/board_signals.h)。底板两灯默认高电平点亮。若底板为低电平点亮，配置 CMake 时加 `-DPICO_LEDS_ACTIVE_LOW=ON` 再编译。该选项只反转 PB1、PB2，不影响 PA5 和 PB0。PB0 配置为推挽输出，初始化时拉低，接有源蜂鸣器的驱动电路。

| 状态 | PA5 板载灯 | PB1 绿灯 | PB2 红灯 | PB0 蜂鸣器 |
| --- | --- | --- | --- | --- |
| 整机自检 | 灭 | 最初 100 ms 亮 | 亮 | 静音 |
| 等待模式确认 | 灭 | 灭 | 每秒 2 闪 | 静音 |
| 零力矩 / 阻尼 / 调试已确认 | 每组 1 / 2 / 3 闪 | 与 PA5 同步 | 灭 | 进入时短鸣 1 / 2 / 3 声，仅一组 |
| 故障锁存 | 灭 | 灭 | 每秒 4 闪 | 每 2 秒双鸣 |
| RcBench 接管前，无信号 / 无效 PWM / 等待 0 档 | 灭 | 灭 | 每 2 秒 1 / 2 / 3 闪 | 静音 |
| HAL 进入 `Error_Handler` | 灭 | 灭 | 常亮 | 静音 |

模式灯每次亮 200 ms，组内熄灭 200 ms，组间熄灭 1 秒。灯号表示整机模式，单台使能状态和实际下发的 Kd 请看工作台电机表格。

模式短鸣每声 65 ms，两声起点间隔 160 ms。整机自检后首次进入零力矩时，提示音最多等 100 ms，让 CH5 接管时的停机确认和上电提示只响一声。该等待不影响模式切换或电机通信。故障双鸣每声 100 ms，两声起点间隔 250 ms。

## 三路经典 CAN（仅整机版）

| 通道 | 发送 TX / 排针位置 | 接收 RX / 排针位置 | 复用功能 | 当前安排 |
| --- | --- | --- | --- | --- |
| FDCAN1 | PA12 / CN10-12 | PA11 / CN10-14 | AF9 | BMS、电源板，500 kbps |
| FDCAN2 | PB13 / CN10-30 | PB12 / CN10-16 | AF9 | 电机 ID 1–7，1 Mbps |
| FDCAN3 | PA15 / CN7-17 | PA8 / CN10-23 | AF11 | 电机 ID 8–14，1 Mbps |

两种整机固件都初始化三路 FDCAN。七电机版只要求 CAN2 的 ID 1–7 通过自检，CAN3 仍可能发送探测和故障停机帧。十四电机版要求两路共 14 台电机通过自检。每条独立 CAN 总线各用一颗收发器。

[CAN2 频率与占用率](../Robot14_Tuning.md#can2-频率与占用率)无需额外接线。两种整机版都用 TIM7 触发 DMA 采集 CAN2 收发状态。每台运行电机固定 300 Hz，调度使用 TIM2 CH3 内部比较，CH1/CH2 保留给遥控输入。十四电机版的 [CAN3 调度](../Robot14_Tuning.md#can3-频率与占用率)与 CAN2 共用计时器，CAN3 占用率按帧长估算。

PA15 用于 FDCAN3 后，调试采用 SWD，保留 PA13、PA14。PA11、PA12 同时也是芯片原生 USB 的数据引脚，当前 CAN1 接法与原生 USB 存在复用冲突；板载 ST-LINK 的 USB 烧录、调试与虚拟串口不受此冲突影响。

## CAN1 收发器接线示例

以下对应 NUCLEO-G474RE 与 **3.3 V SN65HVD230 模块**的外部收发实验。

| 开发板引脚 | 排针位置 | 收发器模块 |
| --- | --- | --- |
| PA12，FDCAN1_TX | CN10-12 | TXD / D |
| PA11，FDCAN1_RX | CN10-14 | RXD / R |
| 3V3 | 按板上标识 | VCC |
| GND | 按板上标识 | GND |

收发器的 CANH、CANL 分别连接 USB-CAN 对应端子，信号地连接按适配器说明处理。总线主干两端各设置一个 **120 Ω** 终端电阻，模块已有的终端电阻也计入；接入设备时核对是否重复端接。

![G474 ↔ SN65HVD230 ↔ BMS CAN 接线图](NUCLEO-G474RE_CAN_wiring.png)

[PNG 原图](NUCLEO-G474RE_CAN_wiring.png) · [PDF](NUCLEO-G474RE_CAN_wiring.pdf) · [UM2505 板卡手册（本地）](../manuals/UM2505_RS.pdf) · [ST 官方 NUCLEO-G474RE 文档页](https://www.st.com/en/evaluation-tools/nucleo-g474re.html#documentation) · [MB1367-G474RE-C05 板级原理图入口（stmcu.jp）](https://www.stmcu.jp/design/hwdevelop/other/97314/)

按 UM2505 Table 16，CN10-12=PA12、CN10-14=PA11；CN1 是 ST-LINK 的 USB，不是目标 PA11/PA12。若使用自制板或不同批次，仍以官方 MB1367 原理图核对板上器件与焊桥。

[返回仓库首页](../../README.md)
