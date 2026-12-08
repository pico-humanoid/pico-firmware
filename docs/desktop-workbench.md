# PICO 开发控制台 2026.12.08

适用于 Windows x64 和 Ubuntu 24.04 x86_64。解压并打开开发控制台。Ubuntu 的 PID 实验使用 ROS 2 Jazzy，所需工作区按协议文档构建。

- 「实验中心 → 上位机联调」包含板端 PID 模拟电机、实体 MCU 替代虚拟 MCU 和 UART 279 字节验证。
- PID3 支持位置 PID、速度 PI、完整 MIT、零力矩和阻尼，具有按模式切换的波形、速度连续旋转与有限行程、ROS 2 消息观察和控制心跳。控制律与模拟电机模型在 STM32G474 上运行。
- 实体 MCU 联调包含标准 TinyFrame 遥测、MIT 位置目标与回传检查。基础验证提供固定 279 字节测试序列和 CRC 结果。
- 继续提供 CAN 实验、单机与双机调试、七电机状态机、日志查看、实验记录与工具入口。

[PID/ROS 2 通信协议和 Ubuntu 配置](https://github.com/pico-humanoid/pico-firmware/blob/desktop-2026-12-08/docs/pid-sim-ros2-protocol.md)
