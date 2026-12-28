# PICO 开发控制台 · 2026.12.23

本版新增 Robot14-FSM4、普通窗口自动共享 ROS 2 反馈、通信窗口、故障首因记录和位置跟踪提示。保留三电机、单板、遥控、PID 及原有调试入口。已修正单台调试时 ID 5 空闲反馈超时问题。

**实机结论**　双窗口收数、四台阻尼切换、Kd 回读与续约超时停机通过。ID 1 带连杆正向位置跟踪未通过，未验证双电机协同控制。没有将实验加力参数设为默认。

[完整实验结论和排查过程](fsm4-experiment.md) · [脱敏实测数据](../logs/2026-12-23)

## 下载

[Windows x64](https://github.com/pico-humanoid/pico-firmware/releases/download/desktop-v2026.12.23/PICO-Workbench-Windows-x64.zip) · [Ubuntu 24.04 x86_64](https://github.com/pico-humanoid/pico-firmware/releases/download/desktop-v2026.12.23/PICO-Workbench-Ubuntu-24.04-x86_64.tar.gz) · [实验数据包](https://github.com/pico-humanoid/pico-firmware/releases/download/desktop-v2026.12.23/PICO-FSM4-Experiment-20261223.zip) · [版本说明与 SHA-256 校验文件](https://github.com/pico-humanoid/pico-firmware/releases/tag/desktop-v2026.12.23)

## 使用

1. 完整解压到可写目录。Ubuntu 24.04 x86_64 运行 `bash 打开开发控制台.sh`，Windows x64 双击「打开开发控制台.cmd」。工具链清单见 bundle.json。ROS 2 联调需要 Ubuntu、ROS 2 Jazzy、系统 Python 3 的 Tk 和串口支持，Windows 使用普通控制台。
2. 在「实验中心 → 保护验证」选对应的单腿状态机。四电机 CAN2 包括 RS00 ID 1、2 和 RS10P ID 4、5，掩码 0x001B。三电机排除 ID 5，掩码 0x000B。固件和实际成员必须一致。
3. 机构需有可靠支撑和独立急停。编译、烧录前核对型号，烧录时断开电机动力电源，遥控 B 置 0 档。零力矩和阻尼均不能承托负载。故障后先核对停机原因和未确认成员。
4. Ubuntu 下普通四电机窗口连接后自动共享反馈。用「ROS 2 通信窗口」观察实机 status、joint_states、local_command 与 faults。需要通过 ROS 2 发命令时，先断开普通连接，再选择独立桥。优先完成协议模拟与只读检查。
5. 单板与遥控实验沿用 CH5 → PA0、PB1 绿灯、PB2 红灯和 PB0 蜂鸣器。板载 PA5 不作状态提示。

包内 project/docs/fsm4-experiment.md 可离线阅读。源码与 ROS 2 协议说明见 project/ui/ros_fsm3。软件自检覆盖 212 项桌面测试、18 项固件主机测试和 37 项跟踪与 ROS 2 测试。实机数据来自开发工作区，发布包未用于驱动实物。


---

<details>
<summary>历史版本说明（2026.12.17 及以前）</summary>

# PICO 桌面开发控制台 2026.12.17

| 平台 | 下载 | 启动 |
| --- | --- | --- |
| Windows x64 | [ZIP](https://github.com/pico-humanoid/pico-firmware/releases/download/desktop-v2026.12.17/PICO-Workbench-Windows-x64.zip) | 解压后运行「打开开发控制台.cmd」 |
| Ubuntu 24.04 x86_64 | [tar.gz](https://github.com/pico-humanoid/pico-firmware/releases/download/desktop-v2026.12.17/PICO-Workbench-Ubuntu-24.04-x86_64.tar.gz) | 解压后运行 `bash 打开开发控制台.sh` |

[完整发布说明与 SHA-256 校验文件](https://github.com/pico-humanoid/pico-firmware/releases/tag/desktop-v2026.12.17)

[本版源码](https://github.com/pico-humanoid/pico-firmware/tree/desktop-2026-12-17/tools/pico_workbench) · [实机验证记录](validation/2026-12-15.md) · [上一版 2026.12.08](https://github.com/pico-humanoid/pico-firmware/releases/tag/desktop-v2026.12.08)

本版集成 [zjy 12 月 14 日固件](https://github.com/pico-humanoid/pico-firmware/commit/ab493aad4ab73e7d3131194c38a66a42839273e6)，更新实验中心、状态机、CH5 接线图和单腿三电机实验。保留单板、单机、双机、七电机、十四电机和 PID 模拟实验。已移除独立的四电机联调配置。

## 启动与使用

完整解压到可写目录。Ubuntu 24.04 x86_64 运行 `bash 打开开发控制台.sh`，Windows x64 双击「打开开发控制台.cmd」。运行环境和源码随包提供，编译和烧录工具以包内 `bundle.json` 为准。ROS 2 PID 模拟实验需另行配置 Ubuntu 和 ROS 2 Jazzy。

1. 无电机测试选「状态机单板验证」或 `RcBench`。CH5 信号接 PA0，接收机与控制板共地。PB1、PB2 分别接绿灯和红灯，PB0 接蜂鸣器。
2. 实机实验进入「实验中心 → 保护验证 → 单腿三电机状态机」。CAN2 上的 RS00 使用 ID 1、2，RS10P 使用 ID 4。请先支撑机构，准备独立急停。烧录时断开电机动力电源，遥控 B 置 0 档。
3. 使用窗口左上角「编译固件」「烧录固件」。上电自检要求 900 ms 内收到全部成员的有效反馈。若先给 MCU 上电导致自检超时，排除故障并确认安全后再复位。连接后核对成员掩码 `0x000B`。
4. 三台静止且处于零力矩待机时，用「应用 Kd」设置整组阻尼系数。等板端回读再切换阻尼。范围 0.00–0.80，步长 0.05，复位恢复 0.60。Kd 为零时无阻尼力矩。零力矩和阻尼均不能保持重力负载。
5. CH5 在 0 档稳定后接管模式，1 档会使能三台进入阻尼，2 档为调试预留。故障锁定后查看停机码和未确认成员，排除故障再复位。

## 已验证范围

- 12 月 15 日 CAN2 三台实机完成自检、零力矩待机、整组阻尼、Kd 回读与停机确认。最后一轮约 186 秒，记录到 0.60、0.10、0.65 三种设定，结束时收到停机请求，待确认掩码归零。此前串口接收错误已增加诊断与 FIFO 缓冲，长期稳定性仍需验证。
- 本地 Ubuntu 验证覆盖 211 项控制台测试、18 项 zjy 固件主机测试、冻结程序自检和九种 ARM 固件构建。没有用发布包驱动实物电机。
- 七台和十四台整组实机、关节标定、位置保持、真实关节 ROS 2 联调及站立控制仍待验证。PID 实验使用模拟电机。

## PID 模拟实验

「实验中心 → 上位机联调」提供板端 PID 模拟电机、实体 MCU 替代虚拟 MCU 和 UART 279 字节收发验证。G474 以 200 Hz 运行位置 PID、速度 PI、完整 MIT、零力矩或阻尼控制与电机模型，以 20 Hz 上报板端状态。Ubuntu 的 PID 实验使用 ROS 2 Jazzy。ROS 2 串口桥将话题消息转换为 TinyFrame，经 ST-LINK USB 传输。[PID 模拟电机与 ROS 2 通信协议](pid-sim-ros2-protocol.md)

12 月 6 日已在实体 G474、USB 和 Ubuntu ROS 2 上验证五种模式、心跳失能、有限行程和连续旋转。电机为板端模型。

## 2026 年 11 月历史版本

本次Windows包：[PICO-Windows-x64-20261114_215203.zip](https://github.com/pico-humanoid/pico-firmware/releases/download/desktop-v2026.11.14/PICO-Windows-x64-20261114_215203.zip)。请完整解压后启动，不在ZIP内运行；首次USB驱动可能需要管理员权限。

Windows包包含Windows运行环境和离线开发工具，不能在Ubuntu上运行。最新版Ubuntu包使用原生Linux程序，包含相同的最新位置/速度交互、双机联调、波形、限流和报警功能，以及离线Arm GCC、CMake、Ninja和OpenOCD工具。

**Ubuntu 24.04 x86_64：[发布下载](https://github.com/pico-humanoid/pico-firmware/releases/tag/desktop-v2026.11.15) · [详细使用说明](Ubuntu_20261115.md)。** 解压后运行`bash 打开开发控制台.sh`；首次连接USB执行`bash 安装USB权限.sh`。VS Code/CubeMX使用本机Linux版。第三方工具按原许可证使用，其附带不表示项目替代了厂商授权。

Ubuntu包通过120项源码测试、冻结程序原生界面自检、中文及空格目录迁移、三份最新ARM固件实际编译与原生一键再打包检查。未在CI连接实物开发板或电机，USB权限和实际烧录/收发仍需在目标电脑验证。

[当前交互实验说明](Motor_Tuning.md) · [程序索引](program-index.md) · [11月10日历史状态](weekly/2026-11-10.md) · [11月14日实测及异常](validation/2026-11-14-motor.md)

---

以下为11月5日历史便携版本说明，不能视为11月14日新Ubuntu包发布记录。

# PICO 桌面开发控制台与日志查看器

版本：2026.11.05。两个程序均附带 Python/Tk 运行环境，不需要另装 Python，也不使用网页服务。请完整解压，保留程序旁的 `_internal`、`project` 等目录；不能只拿走一个 EXE 或 ELF。

## 下载哪个包

| 包 | 用途 |
| --- | --- |
| Windows-x64.zip | Windows 10/11 64 位；包含双程序、运行环境和源码工作区 |
| Ubuntu-24.04-x86_64.tar.gz | Ubuntu 24.04 桌面版、Intel/AMD 64 位；包含双程序、运行环境、源码和 USB 规则 |
| 本地 FullOffline 完整包 | 在上述基础上附带已准备的对应系统开发工具，供原用户迁移；不作为第三方软件的公开下载镜像 |

GitHub 公开包中的日志查看器可直接使用。开发控制台界面和记录管理也可直接使用；打开编辑器、硬件配置、编译、烧录分别需要对应外部工具。FullOffline 包已附带这些工具；公开包可以复用机器上已有的安装。

## Windows

1. 解压到可写目录，例如 `D:\PICO-Workbench`，不要直接在 ZIP 内运行。
2. 双击 `PICOConsole.exe` 或“打开开发控制台.cmd”。
3. 双击 `PICOLogViewer.exe` 或“打开日志查看器.cmd”。
4. “检查环境.cmd”列出找到的工具与路径。FullOffline 包先运行“首次准备.ps1”的配套入口。
5. 接板后选择实际出现的串口；COM 号不会固定为原电脑的 COM5/COM6。

## Ubuntu

1. 将 tar.gz 复制到 Ubuntu，在“文件”中解压到主目录等 Linux 文件系统，例如 `~/PICO-Workbench`。保留符号链接和执行权限，推荐 ext4；不要用 Windows 解压后再逐个拷贝文件。
2. 终端进入解压目录，运行：

   ```bash
   bash 打开开发控制台.sh
   bash 打开日志查看器.sh
   ```

   两个窗口可分别打开。若文件管理器允许执行脚本，也可双击并选择“运行”。
3. 可运行 `bash 安装桌面入口.sh`，之后在 Ubuntu 应用程序菜单搜索“PICO”。移动目录后重新运行一次即可更新路径。
4. 首次需要连接开发板或 USB-CAN 时，运行 `bash 安装USB权限.sh`，在 Ubuntu 系统窗口输入管理员密码，然后拔插设备。查看历史日志不需要这个步骤。
5. FullOffline 包先运行 `bash 首次准备.sh`。全程使用包内文件，不下载 Python、插件或开发工具。

适用的是 Ubuntu 24.04 x86_64 桌面环境；ARM64、Server 无桌面和其他发行版不在本包验证范围。程序不需要以 root 身份运行；只有安装 USB 规则需要管理员权限。

## 编程、编译与烧录

在控制台选择实验后，“打开 VS Code”会生成匹配的工作区并打开相应源码；Ctrl+Shift+B 调用同目录的 PICOCLI，使用同一个实验配置。编译和烧录使用当前系统的独立构建目录。

内置：内部回环、外部双向收发、BMS-Read-500K、Power-Read-1M、Power-Read-500K、Dual-Read-500K。Dual 共用 FDCAN1 / 500K。设备只读采集结果显示为待验收，不套用旧 100 帧 PASS 判据。

公开包缺少外部工具时可从官方渠道安装：

- [VS Code](https://code.visualstudio.com/download)，STM32 官方扩展包。
- [STM32CubeMX](https://www.st.com/en/development-tools/stm32cubemx.html)，STM32CubeG4 1.6.3。
- [STM32Cube 开发工具](https://www.st.com/en/development-tools/stm32-vscode-extension.html)：GCC、CMake、Ninja、CubeProgrammer、ST-LINK GDB Server。

也可把完整离线工具放到程序目录的 `tools`，或设置 `CUBE_BUNDLE_PATH` 指向 STM32 bundles 目录。外部设备的驱动和访问权限仍须在目标电脑启用。

## 日志与记录

数据保存在当前解压目录的 `project/logs`，自定义配置和备注保存在 `project/ui/state`。移动整个目录会一起带走这些文件；GitHub 下载不会自动同步你本地的实验记录。

日志查看器包含中文事件、设备字段与单位、健康快照、原文、复核报告、关键词和精确 CAN ID 筛选。自动刷新默认保留阅读位置，“跟随最新”用于查看实时尾部。数值来自打开的日志，不是预设的合格值；历史文件不是当前实测值。

## 校验与故障排查

- 下载旁边的 `.sha256` 文件可核对压缩包完整性。
- `PICOCLI check` / `PICOCLI.exe check`：环境路径检查。
- `PICOCLI self-test` / `PICOCLI.exe self-test`：无硬件的窗口、日志解析和工作区检查，不烧录开发板。
- Ubuntu 提示 Permission denied：确认在 Linux 文件系统解压，并执行 `chmod +x PICOConsole PICOLogViewer PICOCLI *.sh`。
- 看不到端口：插入支持数据传输的 USB 线、安装 USB 权限后重新连接；选择实际端口。
- 应用测试与固件编译通过不代表硬件 CAN 验收通过，硬件结果以对应实物日志为准。

程序与构建源码见仓库 `tools/pico_workbench`；发行附件见仓库 Releases。版本中附带的第三方软件保留各自许可与声明，详见 THIRD_PARTY_NOTICES.md。

## 本版软件验证

Windows 原生便携程序与 Ubuntu 24.04 WSL2 隔离环境中的原生 Linux 便携程序均已通过双窗口、日志解析、单位、零计数和工作区自检；两系统各 53 项源码检查通过。尚未在此次打包测试中连接实物开发板，WSL2 测试不替代目标电脑的 USB 和电气链路验证。

## 完整离线工具包的软件检查

Windows 和 Ubuntu 24.04 WSL2 的完整迁移副本均已从包内工具路径编译六种配置：Loopback、External、BMS-Read-500K、Power-Read-1M、Power-Read-500K、Dual-Read-500K。包内 VS Code 扩展和 Cube/Clangd 检查通过；Ubuntu CubeMX 的 JRE 可运行。迁移后仍先重新编译所选实验，再烧录，避免复用其他目录的缓存和调试路径。

GitHub Release 的 Windows / Ubuntu 公开应用包已重新下载并核对 SHA-256，在包含空格的新目录、移除 Python 环境变量后通过自检。公开包不包含第三方编辑器和开发工具安装；完整工具副本供原用户本地迁移。


</details>
