# PICO-Firmware 固件设计

[PICO-Humanoid](https://pico-humanoid.github.io/) 的固件子项目，负责关节、电池 BMS、电源板的 CAN 通信，以及设备状态、运行管理和上下位机接口。

当前验证平台：**NUCLEO-G474RE + SN65HVD230 + USB-CAN-A**。实验记录截至 2026-12-23。

**[下载开发控制台 2026.12.23](https://github.com/pico-humanoid/pico-firmware/releases/tag/desktop-v2026.12.23)** · [使用说明](docs/desktop-workbench.md) · [九项任务进度](docs/firmware-development.md) · [四电机验证记录](docs/fsm4-experiment.md)

## 单腿四电机实测 · 2026-12-23

Ubuntu ROS 2 Jazzy 已能通过 STM32G474 下发指令、接收关节反馈和故障信息。Robot14-FSM4 使用 CAN2，接入 RS00（ID 1、2）和 RS10P（ID 4、5）。

| 实验 | 结果 |
| --- | --- |
| 四电机整组控制 | 阻尼与零力矩切换、Kd 写入回读、停止续约后的保护停机均通过 |
| ID 1 带连杆位置跟踪 | **未通过**。末轮目标位移 0.018 rad，峰值位移 0.002 rad，保持误差 0.017 rad，超出 ±0.005 rad 容差 |
| 联动范围 | 本轮仅 ID 1 主动跟踪。带连杆双轴协同、七台和十四台整组运动尚未验证 |

[实测日志与图表](logs/2026-12-23/) · [三电机验证](docs/validation/2026-12-15.md) · [历次实验与发布](docs/timeline.md)

## 子模块与文档

| 入口 | 内容 |
| --- | --- |
| [每周工作汇总](docs/weekly/README.md) | 每周二晚汇报，[12 月 29 日周报](docs/weekly/2026-12-29.md)已记录至 12 月 23 日 |
| [当前程序索引](docs/program-index.md) | 所有固件应用、控制台、日志查看器与测试入口 |
| [验证工程](firmware/PICO_CAN/IMPORT.md) | 源码、ELF / HEX / BIN、构建与烧录入口、文件校验 |
| [Linux 工具链](docs/linux-toolchain.md) | Linux 环境检查、独立构建预设、安装记录与无硬件验证边界 |
| [BMS / 电源板读取与验收](docs/device-read-validation.md) | 新增只读软件、配置项、构建烧录采集命令、协议不确定项及硬件测试清单 |
| [硬件与接线](docs/hardware/README.md) | 开发板、收发器、三路 CAN、蜂鸣器和 LED 引脚 |
| [通信方案](docs/communication/README.md) | 关节 / BMS / 电源板协议、CAN 分路、上下位机分工 |
| [CAN 验证操作](docs/can-bringup.md) | 串口与 CAN 参数、测试报文、日志消息、每次采集步骤 |
| [验证与结果](docs/validation/README.md) | 各阶段状态、实测报告和日志索引 |
| [固件开发计划](docs/firmware-development.md) | 九项工作、推进顺序、超时 / 错帧 / 断连与恢复验收 |
| [协作与资料分工](docs/collaboration/README.md) | 已知信息、固件侧工作、需其他组确认的事项与可选表格 |
| [GitHub 合并前整理](docs/repository-upload.md) | 上传范围、本地归档、证据校验与增量合并建议 |
| [参考资料](docs/resources.md) | 项目资料、设备协议、官方手册和工具入口 |

## 工程与日志下载

- [四电机实验数据包](https://github.com/pico-humanoid/pico-firmware/releases/download/desktop-v2026.12.23/PICO-FSM4-Experiment-20261223.zip) · [FSM4 源码与工具](https://github.com/pico-humanoid/pico-firmware/tree/desktop-2026-12-23)

- **[桌面开发控制台与日志查看器](docs/desktop-workbench.md)** · [Windows x64 / Ubuntu 24.04 x86_64 下载](https://github.com/pico-humanoid/pico-firmware/releases/tag/desktop-v2026.12.23) · [PID / ROS 2 通信协议](docs/pid-sim-ros2-protocol.md)。

- [完整原始工程 ZIP](archives/PICO_CAN_20261027.zip) · [已展开源码](firmware/PICO_CAN/) · [六个烧录文件](firmware/PICO_CAN/IMPORT.md#六个原始固件文件)
- [10 月 27 日原始日志](logs/2026-10-27/) · [全部历史日志索引](docs/validation/log-archive.md)

## 下一步

1. 保留连杆，用固定参照物核对关节位移、支撑滑移、机械零位与编码器反馈，复测 ID 1 正向跟踪和回程。
2. 确认 ID 1、2 的运动方向、限位、载荷与互锁，先离线验证双轴协同，再开展实机测试。
3. 继续按设备跟踪早期位置跳变问题，补做长时通信、额定限流和异常联动停机测试。

相关项目：[机械设计](https://github.com/pico-humanoid/pico-mechanism) · [电气设计](https://github.com/pico-humanoid/pico-electronics)

工具资料：[Waveshare USB-CAN-A 官方说明](https://www.waveshare.net/wiki/USB-CAN-A) · [全部参考资料](docs/resources.md)
