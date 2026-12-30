# PICO · NUCLEO-G474RE

本机集成版来自 [zjy 2026-12-18](https://github.com/pico-humanoid/pico-firmware/commit/289faa0996e92c9adf98cd82fc59d65b069d1066)。请保留整个控制台目录，固件与旧实验共用 [声光驱动](../../App/status)。本页命令从本目录执行。

| CMake 预设 | 用途 | 反馈与通信 |
| --- | --- | --- |
| `RcBench` | 无电机验证 CH5、状态机与 LED | 模拟反馈，LPUART1 输出 `RC_TEST`，不启动 RTOS、CAN 或 USART1 |
| `Robot14-Debug` / `Robot14-Release` | 默认 CAN2 + CAN3 共 14 台，控制台支持任意非空清单 | 只轮询选中电机。待机时可设整组 Kd 0.00–0.80，步长 0.05，复位恢复 0.60 |

整机版由 RobotComm 负责状态机和 CAN，HostComm 对接 USART1（921600），Telemetry 发送 LPUART1 调试数据（115200）。上电需要对应成员通过自检。没有电机时使用 `RcBench`。

CH5 默认接 PA0。物理 0、1、2 档分别对应零力矩、阻尼、调试，PB1 绿灯每组闪 1、2、3 次，PB0 在进入对应状态时短鸣同样次数。故障锁定时 PB2 红灯快闪，PB0 每 2 秒双鸣。先保持 0 档取得控制权。

仅 MIT 在调试模式确认后可转动中以零目标使能或直接切入阻尼。原生速度和 CSP 保留静止使能，切阻尼前先回零力矩待机。全部清单支持 ROS 2 共享、运动保护和 Kd 调节。固件和控制台使用 C03 握手，旧 C02 固件无法连接新版控制台。

## 构建

在工程根目录使用 CMake 3.22+、Ninja 和 Arm GNU 工具链。以下脚本仅编译，不烧录。

```bash
bash firmware/PICO_CAN/scripts/build.sh                            # 两种应用 Debug
bash firmware/PICO_CAN/scripts/build.sh Robot14               # 单版 Debug
bash firmware/PICO_CAN/scripts/build.sh --release                  # 两种应用 Release
bash firmware/PICO_CAN/scripts/build.sh --release Robot14     # 单版 Release
```

产物在 `firmware/PICO_CAN/build/<预设名>/PICO_CAN.{elf,hex,bin}`。Robot14 使用 `Robot14-Debug` 和 `Robot14-Release`。两者输出目录独立。VS Code 可分别构建单版 Debug，或用“Build all (Release)”构建全部 Release。CubeMX 工程为 [PICO_CAN.ioc](firmware/PICO_CAN/PICO_CAN.ioc)。

## 可视化调试

```bash
bash ../../ui/start.sh
```

使用 Python 3.10+ 和 Tk，仓库附带 pySerial。窗口的清单和 Debug/Release 下拉框仅选择编译目标，不改变板上固件。串口监视与调参适用于所有 Robot14 清单，`RcBench` 使用 115200 8N1 文本串口查看。整机实测前请支撑机构并准备独立急停。

## 构建文件与运行记录

- 两种应用默认用 `Debug`（`-O0 -g3`）便于单步调试；可选 `Release`（`-Os -g0`）优化体积，不改变控制协议或保护参数。Release 需要单独验证实机时序。`firmware/PICO_CAN/build/` 包含本地编译缓存、CMake/Ninja 日志和固件产物。ELF 的调试符号不写入 HEX/BIN。删除整个构建目录也会移除可烧录文件，需重新构建。
- `RcBench` 在状态变化时立即输出 `RC_TEST`，状态不变时约每 250 ms 输出一次。整机版的 LPUART1 发送二进制遥测，停机或批量 SET 被拒时还可发送 `0x8F` 诊断帧。
- 原控制台握手后自动记录，独立整机监视可手动开始记录。两者均可分段保存和断开后导出 CSV。原控制台产物在 build/UI-Linux-配置名 或 build/UI-Windows-配置名。
- 只读监视、CAN 统计和停机诊断统一在调试界面查看，无需独立采集脚本。

## 软件回归

```bash
bash firmware/PICO_CAN/scripts/test-host.sh
# 界面用例需要图形桌面
PYTHONPATH=../../ui /usr/bin/python3 -m unittest discover -s ../../ui/tests
```

[整机驱动、状态机与上位机协议](docs/Robot14_Driver.md) · [调试界面](docs/Robot14_Tuning.md) · [七电机台架流程](docs/Robot14_Tuning_Workflow.md) · [接线](docs/hardware/README.md) · [硬件手册](docs/manuals/README.md)
