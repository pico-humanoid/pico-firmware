# PICO · NUCLEO-G474RE

| CMake 预设 | 用途 | 反馈与通信 |
| --- | --- | --- |
| `RcBench` | 无电机验证 CH5、状态机与 LED | 模拟反馈，LPUART1 输出 `RC_TEST`，不启动 RTOS、CAN 或 USART1 |
| `Robot14-FSM7` | CAN2 上的 ID 1–7，掩码 `0x007F` | 完整三任务、双串口、CAN1 双设备。CAN3 仍初始化，可能探测或发送故障停机帧 |
| `Robot14-FSM14` | CAN2、CAN3 上的 ID 1–14，掩码 `0x3FFF` | 完整三任务、双串口、CAN1 双设备 |

整机版由 RobotComm 负责状态机和 CAN，HostComm 对接 USART1（921600），Telemetry 发送 LPUART1 调试数据（115200）。上电需要对应成员通过自检。没有电机时使用 `RcBench`。

CH5 默认接 PA0。物理 0、1、2 档分别对应零力矩、阻尼、调试，LED 每组闪 1、2、3 次。先保持 0 档取得控制权。

## 构建

在工程根目录使用 CMake 3.22+、Ninja 和 Arm GNU 工具链。以下脚本仅编译，不烧录。

```bash
bash firmware/PICO_CAN/scripts/build.sh                 # 三版
bash firmware/PICO_CAN/scripts/build.sh Robot14-FSM7   # 单版示例
```

产物在 `firmware/PICO_CAN/build/<预设名>/PICO_CAN.{elf,hex,bin}`。VS Code 的“运行任务”也提供这三个构建选项。CubeMX 工程为 [PICO_CAN.ioc](firmware/PICO_CAN/PICO_CAN.ioc)。

## 可视化调试

```bash
bash tools/pico_workbench/ui/start.sh
```

使用 Python 3.10+ 和 Tk，仓库附带 pySerial。窗口的预设下拉框仅选择编译目标，不改变板上固件。串口监视与调参适用于两种整机版，`RcBench` 使用 115200 8N1 文本串口查看。整机实测前请支撑机构并准备独立急停。

## 软件回归

```bash
bash firmware/PICO_CAN/scripts/test-host.sh
# 界面用例需要图形桌面
PYTHONPATH=tools/pico_workbench/ui python3 -m unittest discover -s tools/pico_workbench/ui/tests
```

[整机驱动、状态机与上位机协议](docs/Robot14_Driver.md) · [调试界面](docs/Robot14_Tuning.md) · [七电机台架流程](docs/Robot14_Tuning_Workflow.md) · [接线](docs/hardware/README.md) · [硬件手册](docs/manuals/)
