# 硬件平台、引脚与接线

更新于 2026-12-17。三电机实验的接线见[控制台使用说明](../desktop-workbench.md)。

| 项目 | 当前配置或用途 |
| --- | --- |
| MCU 开发板 | NUCLEO-G474RE，主控为 STM32G474RE |
| CAN 控制器 | 使用芯片内部 FDCAN 外设，当前设备按经典 CAN 通信 |
| CAN 收发器 | 当前单路外部实验使用 SN65HVD230 模块；每条独立 CAN 总线各配一块收发器 |
| 调试接口 | 板载 ST-LINK，用于烧录、调试及虚拟串口日志 |
| 日志串口 | LPUART1，PA2 TX / PA3 RX，AF12；经 ST-LINK 虚拟串口，115200 bit/s、8N1 |
| CAN 调试工具 | [Waveshare USB-CAN-A 适配器及配套软件](https://www.waveshare.net/wiki/USB-CAN-A)，用于发帧、接收与抓包 |
| 关节模组 | RobStride RS-10P、RS-00，按各型号协议与参数范围分别配置 |
| 电源设备 | RobStride 电源板、带 CAN 接口的电池 BMS，方案见电气设计仓库 |
| 开发工具 | STM32CubeMX、VS Code STM32 扩展、编译与烧录工具 |

- 当前验证平台由早期建议的 STM32F407 方案调整为 NUCLEO-G474RE。G474 提供三路 FDCAN 控制器，主要考虑后续分路余量；具体可用引脚与板上连接仍需按实际硬件核对。
- FDCAN 支持 CAN FD，但接入现有设备时仍需匹配其经典 CAN 协议，不能据此外推实际通信速率。
- [RobStride 电机控制库](https://github.com/RobStride/RobStrideSPC)作为官方参考；使用其中的 STM32 HAL 实现时，需要核对与 G474 FDCAN 外设的适配情况。
- 当前开发流程为 CubeMX 配置外设、生成工程、编译、ST-LINK 烧录，再通过虚拟串口与 USB-CAN 记录验证结果。已上传原工程的[构建与烧录脚本](../../firmware/PICO_CAN/scripts/)，使用方法见[工程导入说明](../../firmware/PICO_CAN/IMPORT.md)。

## 已确定的三路 CAN 引脚

| 通道 | 发送 TX / 排针位置 | 接收 RX / 排针位置 | 复用功能 | 当前安排 |
| --- | --- | --- | --- | --- |
| FDCAN1 | PA12 / CN10-12 | PA11 / CN10-14 | AF9 | 沿用当前单路验证接线，规划接关节与电源板 |
| FDCAN2 | PB13 / CN10-30 | PB12 / CN10-16 | AF9 | Robot14-FSM3 使用 CAN2 连接 ID 1、2、4 |
| FDCAN3 | PA15 / CN7-17 | PA8 / CN10-23 | AF11 | 预留整机扩展，待配置和实测 |

以上为 NUCLEO-G474RE 已选定的接线组合，排针编号不是芯片管脚编号。每条独立总线各配一颗收发器；10 月的单路实测覆盖 FDCAN1，12 月三电机测试覆盖 FDCAN2。

PA15 用于 FDCAN3 后，调试采用 SWD，保留 PA13、PA14。PA11、PA12 同时也是芯片原生 USB 的数据引脚，当前 CAN1 接法与原生 USB 存在复用冲突；板载 ST-LINK 的 USB 烧录、调试与虚拟串口不受此冲突影响。

## 已约定的提示器件引脚

| 器件 | 引脚 / 排针位置 | 用途 |
| --- | --- | --- |
| 有源蜂鸣器 | PB0 / CN7-34 | 经驱动电路进行异常报警 |
| LED1 | PB1 / CN10-24 | 运行指示 |
| LED2 | PB2 / CN10-22 | 通信与故障指示 |

12 月桌面版配套状态机固件使用 PB1 绿灯、PB2 红灯和 PB0 蜂鸣器，停用板载 PA5。CH5 信号接 PA0。外接 LED 各串联限流电阻，蜂鸣器通过三极管或 MOS 管驱动。

## 早期单路实验接线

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

以上为当前验证接线。后续增加独立通道或采用主板时，需重新核对引脚复用、收发器供电与主板连接，不能直接套用这组排针位置。

串口参数、测试报文和采集步骤见[CAN 验证操作](../can-bringup.md)，设备协议与分路见[通信方案](../communication/README.md)。主板设计按本页已有引脚继续核对实际接线，相关变更在[协作清单](../collaboration/README.md)记录。

[返回仓库首页](../../README.md)
