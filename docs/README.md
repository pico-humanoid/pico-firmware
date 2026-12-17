# PICO-Firmware

PICO-Humanoid 固件负责关节、电池 BMS 和电源板通信、设备状态管理以及与上位机的接口。

## 最新开发控制台

**2026.12.17** 版适用于 Windows x64 和 Ubuntu 24.04 x86_64。新增单腿三电机状态机、整组阻尼调节、CH5 接线图和串口故障细分。保留 CAN 验证、单机和双机调试、日志查看，以及「上位机联调」中的 PID 模拟电机、实体 MCU 和 UART 279 字节实验。

- [九项开发任务进度](firmware-development.md) · [单腿三电机实测](validation/2026-12-15.md)
- [开发控制台下载与使用说明](desktop-workbench.md)
- [PID 模拟电机与 ROS 2 通信协议](pid-sim-ros2-protocol.md)

PID 实验由 Ubuntu 的 ROS 2 串口桥将话题消息转换为 TinyFrame，STM32G474 在板端运行控制律与模拟电机模型。协议页提供消息类型和 QoS、串口帧字段、两段 CRC32 的校验范围，以及 MIT、PID3 的上行与下行格式。

## 固件技术文档

- [程序与实验索引](program-index.md)
- [通信方案与固件职责](communication/README.md)
- [CAN 验证配置与日志采集](can-bringup.md)
- [硬件与接线](hardware/README.md)
- [验证与结果](validation/README.md)
