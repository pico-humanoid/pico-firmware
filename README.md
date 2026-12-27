# PICO · NUCLEO-G474RE

基于 STM32G474RE 的电机控制固件与 Python 可视化工作台。支持 CH5 遥控切换模式、CAN 电机控制、上位机串口通信和电源监测。

## 选择固件

| 固件版本（默认 Debug 预设） | 用途 | 反馈与通信 |
| --- | --- | --- |
| `RcBench` | 无电机验证 CH5、状态机、指示灯和蜂鸣器 | 模拟反馈，LPUART1 输出 `RC_TEST`，不启动 RTOS、CAN 或 USART1 |
| `Robot14-FSM7` | CAN2 上的 ID 1–7，掩码 `0x007F` | 完整三任务、双串口、CAN1 双设备。CAN3 仍初始化，可能探测或发送故障停机帧 |
| `Robot14-FSM14` | CAN2、CAN3 上的 ID 1–14，掩码 `0x3FFF` | 完整三任务、双串口、CAN1 双设备 |

整机版由 RobotComm 负责状态机和 CAN，HostComm 对接 USART1（921600），Telemetry 发送 LPUART1 调试数据（115200）。上电需要对应成员通过自检。没有电机时使用 `RcBench`。

CH5 默认接 PA0。先保持 0 档（长脉冲）取得控制权。物理 0、1、2 档分别对应零力矩、阻尼、调试。确认进入模式时，PB0 蜂鸣器分别短鸣 1、2、3 声，随后静音。PA5 板载灯与 PB1 绿灯继续按相同次数循环闪烁。故障锁存时 PB2 红灯快闪，蜂鸣器每 2 秒双鸣。具体脉宽、排针位置和声光提示见[硬件接线](docs/hardware/README.md)。

整机版确认进入 **2 档调试** 后，允许电机转动中以零目标使能，也可直接拨到 **1 档阻尼**。运行电机直接换成阻尼目标，待机电机仍要完成使能握手。从零力矩待机直接使能或进入阻尼仍要求静止。详见[使能与阻尼切换条件](docs/Robot14_Driver.md#阻尼切换条件)。配套工作台握手签名为 `0x14A20C03`，固件和工作台需同步更新。

## 构建

在工程根目录使用 CMake 3.22+、Ninja 和 Arm GNU 工具链（`arm-none-eabi-gcc`）。以下脚本仅编译，不烧录。

```bash
bash firmware/PICO_CAN/scripts/build.sh                            # 三版 Debug
bash firmware/PICO_CAN/scripts/build.sh Robot14-FSM7               # 单版 Debug
bash firmware/PICO_CAN/scripts/build.sh --release                  # 三版 Release
bash firmware/PICO_CAN/scripts/build.sh --release Robot14-FSM7     # 单版 Release
```

产物在 `firmware/PICO_CAN/build/<预设名>/PICO_CAN.{elf,hex,bin}`。Debug 预设名与固件版本同名，Release 预设名追加 `-Release`，例如 `Robot14-FSM7-Release`。两者输出目录独立。VS Code 可分别构建单版 Debug，或用“Build all (Release)”构建全部 Release。CubeMX 工程为 [PICO_CAN.ioc](firmware/PICO_CAN/PICO_CAN.ioc)。

## 可视化调试

```bash
bash tools/pico_workbench/ui/start.sh --robot14
```

使用 Python 3.10+ 和 Tk，仓库附带 pySerial。窗口的版本和 Debug/Release 下拉框仅选择编译目标，不改变板上固件。串口监视与调参适用于两种整机版，`RcBench` 使用 115200 8N1 文本串口查看。整机实测前请支撑机构并准备独立急停。

两种整机版均支持[整组阻尼 Kd 调节](docs/Robot14_Tuning.md#整组阻尼-kd)。零力矩待机、全组 IDLE、反馈有效且无故障时即可预设，允许电机仍在滑行。点击“应用 Kd”后等板端回读确认。范围为 0.00–0.80，步长 0.05，复位恢复 0.60。**Kd 设为 0 时，切入阻尼仍会使能电机，但没有阻尼力矩。**

工作台在使能或进入整组阻尼前只弹出一次确认。只读重连不打断遥控器维持的阻尼。故障锁存、控制权和各项超时见[保护设置](docs/Robot14_Driver.md#保护设置)。

## 电机通信频率与占用率

**FSM7 和 FSM14 均固定为每台运行电机 300 Hz，USART1 上行反馈固定为每秒 300 个整机数据包。** 两项频率都没有运行时调节入口。FreeRTOS 保持 1 kHz，`RcBench` 仍只做无电机测试。

| 通信路径 | 运行节奏 |
| --- | --- |
| CAN2 · ID 1–7 | 两版均为每台 ACTIVE 电机 300 Hz，平均周期 3.333 ms |
| CAN3 · ID 8–14 | FSM14 同样为每台 300 Hz。FSM7 不控制这组电机 |
| USART1 · 主控发给上位机 | 每 10 ms 发布 3 个反馈包，每包包含可用的电机、BMS 和电源板数据 |
| USART1 · 上位机发给主控 | 下发周期由上位机决定。主控每毫秒轮询接收 DMA，受控电机需在 100 ms 内续期 |
| LPUART1 · 工作台 | 调试目标约每 20 ms 续期，频率和占用率面板约每 200 ms 更新 |

工作台单台、部分电机、整组调试、板内控制、USART1 控制和阻尼共用同一套运行调度。握手、待机轮询、停机和 CAN1 电源采集保留各自周期。发送拥塞或反馈超时时会跳过时隙，板端目标值与实测值可能不同。

[CAN2 页面](docs/Robot14_Tuning.md#can2-频率与占用率)显示 G474 硬件采样和帧长估算。[CAN3 页面](docs/Robot14_Tuning.md#can3-频率与占用率)显示独立的收发帧率和帧长估算。七台各 300 Hz、每条命令收到一次回复时，单路每秒约 2100 发、2100 收。按历史 CAN2 全零目标帧长估算，占用约 **60.6%**。当前固定频率版已通过软件仿真，尚未实机复测。

### 2026-12-24 七电机台架结果（旧版固件）

| 工况 | 实测 CAN2 反馈 | 总线占用率 | 数据来源 |
| --- | ---: | ---: | --- |
| 七台失能，位置和速度轮询 | 合计 200 帧/秒 | 5.68% | G474 收发状态采样，20.6 秒均值 |
| 七台使能，全零目标，请求 500 Hz/台 | 489.14–489.36 Hz/台 | 约 98.8% | 板端计数与帧长估算 |
| 七台使能，全零目标，请求 395 Hz/台 | 395.00 Hz/台 | 约 79.8% | 板端计数与帧长估算 |

以上档位只用于记录历史测试。高频测试早于硬件采样功能，带采样器的固件仅验证了失能时的占用率。详见[完整测试记录与异常说明](docs/CAN2_Rate_Test.md)和[七台全零测速步骤](docs/Robot14_Tuning_Workflow.md#七台全零测速)。

## 构建文件与运行记录

- 三版默认用 `Debug`（`-O0 -g3`）便于单步调试。可选 `Release`（`-Os -g0`）优化体积，不改变控制协议或保护参数。切换构建类型后应重新验证实机时序。构建缓存与固件产物均在 `firmware/PICO_CAN/build/`，ELF 的调试符号不写入 HEX/BIN。
- `RcBench` 在状态变化时立即输出 `RC_TEST`，状态不变时约每 250 ms 输出一次。整机版的 LPUART1 发送二进制遥测，停机或批量 SET 被拒时还可发送 `0x8F` 诊断帧。
- 工作台默认只在内存中显示反馈和诊断事件。握手后点“开始记录”，再点“停止记录”或断开连接，保存到 `tools/pico_workbench/logs/robot14-tuning-时间/`。断开后可导出最后一段 CSV。构建目录、工作台日志及 `tools/pico_workbench/outputs/` 下的原始测试数据均由 [.gitignore](.gitignore) 忽略。

## 软件回归

在工程根目录运行，需要本机 C 编译器和 Python 3。测试使用模拟外设与串口，无需连接硬件。

```bash
bash firmware/PICO_CAN/scripts/test-host.sh
# 界面用例需要图形桌面
PYTHONPATH=tools/pico_workbench/ui python3 -m unittest discover -s tools/pico_workbench/ui/tests
```

[整机驱动、状态机与上位机协议](docs/Robot14_Driver.md) · [调试界面](docs/Robot14_Tuning.md) · [七电机台架流程](docs/Robot14_Tuning_Workflow.md) · [接线](docs/hardware/README.md) · [硬件手册](docs/manuals/README.md)
