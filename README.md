# PICO · NUCLEO-G474RE

| 固件版本（默认 Debug 预设） | 用途 | 反馈与通信 |
| --- | --- | --- |
| `RcBench` | 无电机验证 CH5、状态机与 LED | 模拟反馈，LPUART1 输出 `RC_TEST`，不启动 RTOS、CAN 或 USART1 |
| `Robot14-FSM7` | CAN2 上的 ID 1–7，掩码 `0x007F` | 完整三任务、双串口、CAN1 双设备。CAN3 仍初始化，可能探测或发送故障停机帧 |
| `Robot14-FSM14` | CAN2、CAN3 上的 ID 1–14，掩码 `0x3FFF` | 完整三任务、双串口、CAN1 双设备 |

整机版由 RobotComm 负责状态机和 CAN，HostComm 对接 USART1（921600），Telemetry 发送 LPUART1 调试数据（115200）。上电需要对应成员通过自检。没有电机时使用 `RcBench`。

CH5 默认接 PA0。物理 0、1、2 档分别对应零力矩、阻尼、调试，PA5 LED 每组闪 1、2、3 次。先保持 0 档（长脉冲）取得控制权。具体脉宽和排针位置见[硬件接线](docs/hardware/README.md)。

整机版确认进入 **2 档调试** 后，允许电机转动中以零目标使能，也可直接拨到 **1 档阻尼**。运行电机直接换成阻尼目标，待机电机仍要完成使能握手。从零力矩待机直接使能或进入阻尼仍要求静止。详见[使能与阻尼切换条件](docs/Robot14_Driver.md#阻尼切换条件)。配套工作台握手签名为 `0x14A20C03`，固件和工作台需同步更新。

## 构建

在工程根目录使用 CMake 3.22+、Ninja 和 Arm GNU 工具链。以下脚本仅编译，不烧录。

```bash
bash firmware/PICO_CAN/scripts/build.sh                            # 三版 Debug
bash firmware/PICO_CAN/scripts/build.sh Robot14-FSM7               # 单版 Debug
bash firmware/PICO_CAN/scripts/build.sh --release                  # 三版 Release
bash firmware/PICO_CAN/scripts/build.sh --release Robot14-FSM7     # 单版 Release
```

产物在 `firmware/PICO_CAN/build/<预设名>/PICO_CAN.{elf,hex,bin}`。Debug 预设名与固件版本同名，Release 预设名追加 `-Release`，例如 `Robot14-FSM7-Release`。两者输出目录独立。VS Code 可分别构建单版 Debug，或用“Build all (Release)”构建全部 Release。CubeMX 工程为 [PICO_CAN.ioc](firmware/PICO_CAN/PICO_CAN.ioc)。

## 可视化调试

```bash
bash tools/pico_workbench/ui/start.sh
```

使用 Python 3.10+ 和 Tk，仓库附带 pySerial。窗口的版本和 Debug/Release 下拉框仅选择编译目标，不改变板上固件。串口监视与调参适用于两种整机版，`RcBench` 使用 115200 8N1 文本串口查看。整机实测前请支撑机构并准备独立急停。

## 构建文件与运行记录

- 三版默认用 `Debug`（`-O0 -g3`）便于单步调试；可选 `Release`（`-Os -g0`）优化体积，不改变控制协议或保护参数。Release 需要单独验证实机时序。`firmware/PICO_CAN/build/` 包含本地编译缓存、CMake/Ninja 日志和固件产物。ELF 的调试符号不写入 HEX/BIN。删除整个构建目录也会移除可烧录文件，需重新构建。
- `RcBench` 在状态变化时立即输出 `RC_TEST`，状态不变时约每 250 ms 输出一次。整机版的 LPUART1 发送二进制遥测，停机或批量 SET 被拒时还可发送 `0x8F` 诊断帧。
- 调试界面默认只在内存中显示反馈和诊断事件，不自动写日志。握手后点“开始记录”，再点“停止记录”或断开连接，保存到 `tools/pico_workbench/logs/robot14-tuning-时间/`。每次开始均新建目录，断开后可导出最后一段 CSV。构建目录和日志目录均由 [.gitignore](.gitignore) 忽略。
- 只读监视、CAN 统计和停机诊断统一在调试界面查看，无需独立采集脚本。

## 软件回归

```bash
bash firmware/PICO_CAN/scripts/test-host.sh
# 界面用例需要图形桌面
PYTHONPATH=tools/pico_workbench/ui python3 -m unittest discover -s tools/pico_workbench/ui/tests
```

[整机驱动、状态机与上位机协议](docs/Robot14_Driver.md) · [调试界面](docs/Robot14_Tuning.md) · [七电机台架流程](docs/Robot14_Tuning_Workflow.md) · [接线](docs/hardware/README.md) · [硬件手册](docs/manuals/README.md)
