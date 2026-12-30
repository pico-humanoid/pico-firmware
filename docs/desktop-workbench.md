# PICO 开发控制台 2026.12.27 · Robot14 C08

开发板与控制台之间的 LPUART1 保持 **115200 bps、8N1**。CAN2 为 ID 1–7，CAN3 为 ID 8–14。原有 ROS 2 单台指令和 MCU 批量帧保持兼容。

## 安装与启动

- 源码运行包完整解压到可写目录。在解压目录中，Ubuntu 24.04 安装 python3-tk 和 python3-serial 后执行 `bash ui/start.sh`。Windows 使用带 Tk 的 Python 3.12，运行 `py -3.12 ui/native.py`。源码包不含工具链，编译需要 CMake、Ninja、Arm GNU Toolchain 和对应的 STM32 工具。
- ROS 2 功能需要 Ubuntu 和 ROS 2 Jazzy。Windows 使用普通调试。旧实验入口见“历史实验”。

## 首次使用

1. 打开 Robot14 状态机，勾选实际接线的电机。全选为 0x3FFF，ID 1、2、4 对应 0x000B。编译清单决定 MCU 自检和控制范围。核对型号、总线、固件和清单。
2. 首次先用“ROS 2 联调 → 协议模拟”，确认反馈和故障信息。模拟只回显数据，不反映机械运动。烧录前断开电机动力并支撑机构。实机上电后先只读检查，确认零位、方向、关节余量和独立急停。只允许一个进程连接串口。
3. 普通调试提供 MIT、速度和 CSP。MIT 位置是绝对值，CSP 为距使能点的相对位移。速度、力矩和跟踪参数按 ID 保存，重新连接生效。C08 使能时核对速度回读。
4. ROS 2 面板保留单台 MIT，外部策略通过 `/pico/robot14/joint_command` 向 2–14 台电机发送整组 MIT 目标。查看 `joint_status` 确认控制权及就绪状态，用 `joint_states` 观察反馈。模拟前缀为 `/pico/robot14/sim`。组控制和单台互斥，跟踪时需持续发送全组目标，150 ms 失约会请求锁存停机。完整格式见包内 ui/ros_fsm7/JOINT_MIT.md。

## 验证范围

Debug（0x000B）和 Release（0x3FFF）均已编译。固件 18 项、控制台 112 项、原 ROS 2 及共享 49 项、窗口 1 项、多关节 9 项离线测试通过。十四轴虚拟设备整组目标约 62.5 Hz，完整关节反馈约 12.5 Hz。实机吞吐、机械同步和负载下跟踪尚未验证。本次未烧录。
