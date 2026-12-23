# PICO 开发控制台 · 2026.12.23

本版新增 Robot14-FSM4、普通窗口自动共享 ROS 2 反馈、通信窗口、故障首因记录和位置跟踪提示。保留三电机、单板、遥控、PID 及原有调试入口。已修正单台调试时 ID 5 空闲反馈超时问题。

**实机结论**　双窗口收数、四台阻尼切换、Kd 回读与续约超时停机通过。ID 1 带连杆正向位置跟踪未通过，未验证双电机协同控制。没有将实验加力参数设为默认。

[完整实验结论和排查过程](https://github.com/pico-humanoid/pico-firmware/blob/desktop-2026-12-23/docs/fsm4-experiment.md) · [脱敏实测数据](https://github.com/pico-humanoid/pico-firmware/tree/desktop-2026-12-23/logs/2026-12-23)

## 使用

1. 完整解压到可写目录。Ubuntu 24.04 x86_64 运行 `bash 打开开发控制台.sh`，Windows x64 双击「打开开发控制台.cmd」。工具链清单见 bundle.json。ROS 2 联调需要 Ubuntu、ROS 2 Jazzy、系统 Python 3 的 Tk 和串口支持，Windows 使用普通控制台。
2. 在「实验中心 → 保护验证」选对应的单腿状态机。四电机 CAN2 包括 RS00 ID 1、2 和 RS10P ID 4、5，掩码 0x001B。三电机排除 ID 5，掩码 0x000B。固件和实际成员必须一致。
3. 机构需有可靠支撑和独立急停。编译、烧录前核对型号，烧录时断开电机动力电源，遥控 B 置 0 档。零力矩和阻尼均不能承托负载。故障后先核对停机原因和未确认成员。
4. Ubuntu 下普通四电机窗口连接后自动共享反馈。用「ROS 2 通信窗口」观察实机 status、joint_states、local_command 与 faults。需要通过 ROS 2 发命令时，先断开普通连接，再选择独立桥。优先完成协议模拟与只读检查。
5. 单板与遥控实验沿用 CH5 → PA0、PB1 绿灯、PB2 红灯和 PB0 蜂鸣器。板载 PA5 不作状态提示。

包内 project/docs/fsm4-experiment.md 可离线阅读。源码与 ROS 2 协议说明见 project/ui/ros_fsm3。软件自检覆盖 212 项桌面测试、18 项固件主机测试和 37 项跟踪与 ROS 2 测试。实机数据来自开发工作区，发布包未用于驱动实物。
