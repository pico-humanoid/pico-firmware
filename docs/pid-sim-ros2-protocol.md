# 板端 PID 模拟电机与 ROS 2 通信协议

Ubuntu 上的 `pid_sim_console` 发布操作和目标，`pid_sim_bridge` 独占 ST-LINK 虚拟串口，在 ROS 2 消息与 TinyFrame 二进制帧之间转换。G474 每 5 ms 执行控制律和机械模型，约每 50 ms 回传状态。控制台用板端反馈绘制位置、速度、误差和力矩。实板联调使用板端模拟电机模型。

```text
Ubuntu 控制台 → ROS 2/DDS → pid_sim_bridge → UART/TinyFrame → STM32G474
Ubuntu 波形页 ← ROS 2/DDS ← pid_sim_bridge ← UART/TinyFrame ← 板端模拟状态
```

## ROS 2 消息与串口帧

| ROS 2 话题 | 消息类型 | 方向与转换 |
|---|---|---|
| `/mit_commands` | `pico_interfaces/msg/MitCommands` | 控制台 → bridge → `0x02` 目标帧 |
| `/pid_sim/config` | `std_msgs/msg/String` | 控制台 → bridge。读取 JSON 参数并编码为 `0x31` |
| `/pid_sim/control` | `std_msgs/msg/String` | 控制台 → bridge。读取 JSON 模式或动作并编码为 `0x32` |
| `/pid_sim/heartbeat` | `std_msgs/msg/UInt32MultiArray` | 控制台 → bridge。数组里的每个槽位分别编码为一个 `0x32` 心跳帧 |
| `/joint_states`、`/battery_state`、`/joy` | `sensor_msgs/msg/JointState`、`BatteryState`、`Joy` | 板端 `0x01` → bridge → ROS 2。关节约 20 Hz，电池和遥控约 1 Hz |
| `/pid_sim/state` | `std_msgs/msg/String` | 板端 `0x30` → bridge → JSON，约 20 Hz。包含 PID 分量、状态和计数 |

MIT、关节状态及板端反馈使用传感器 QoS（Best Effort）。配置、模式控制与心跳使用 Reliable QoS，队列深度 10。ROS 2 的 JSON 在 bridge 内转换为定长二进制字段。

## UART 与 TinyFrame

ST-LINK USB 虚拟串口使用 **115200 bit/s、8N1**。中断接收字节，板端主循环解析。多字节字段和 CRC 值以大端写入，CRC 算法为 CRC-32/ISO-HDLC。

| 偏移 | 字段 | 大小与含义 |
|---|---|---|
| 0 | SOF | 1 字节，固定 `0x01` |
| 1 | ID | 2 字节，TinyFrame 序号 |
| 3 | LEN | 2 字节，仅表示载荷长度 |
| 5 | TYPE | 1 字节 |
| 6 | 帧头 CRC32 | 4 字节，覆盖偏移 0 至 5 |
| 10 | 载荷 | LEN 字节 |
| 10 + LEN | 载荷 CRC32 | 4 字节，仅覆盖载荷 |

| TYPE | 载荷 | 帧长及用途 |
|---|---|---|
| `0x01` | 32 位有效位图、19 字节设备状态，再按槽位升序写每条 8 字节关节记录 | 有 32 条记录时载荷 279 字节，整帧 293 字节 |
| `0x02` | 32 位有效位图。按置位顺序写每关节 5 个 `uint16`，依次为 Kp、Kd、q_ref、dq_ref、tau_ff | 载荷 `4 + 10 × 槽位数`。量化范围见标准 MCU 协议 |
| `0x30` | PID3 详细状态 | 载荷 128 字节，整帧 142 字节 |
| `0x31` | `uint32 slot`，随后为 float32 的 Kp、Ki、Kd、负载、加速度。可选末尾 `uint32 speed_continuous`，0 为有限、1 为连续 | 24/28 字节载荷，兼容旧 20 字节配置 |
| `0x32` | 三个 `uint32`，依次为 slot、action、mode | 12 字节载荷。action 为 0 失能、1 使能、2 切换模式、3 心跳。mode 为 0 位置、1 零力矩、2 阻尼、3 MIT、4 速度 |

`0x01/0x02` 沿用 PICO 标准 MCU 协议，`0x30/0x31/0x32` 是 PID 实验扩展。上位机分别校验帧头和载荷，处理半帧、连续帧并在坏帧后重新同步。板端根据类型、长度、槽位、使能和模式决定是否应用命令。[PICO 标准 MCU 协议](https://github.com/pico-humanoid/pico-packages/blob/main/pico_py/docs/APIs/mcu-api.md)

### PID3 状态帧 0x30

| 载荷偏移（字节） | 字段 |
|---|---|
| 0–3 | ASCII `PID3` |
| 4–15 | 三个 `uint32`，板端时间 ms、已应用计数、槽位 |
| 16–75 | 15 个 `float32`，依次为目标、位置、速度、力矩、误差、积分、Kp、Ki、Kd、负载、P 项、I 项、D 项、惯量、粘性阻尼 |
| 76–83 | 控制步数、丢弃的发送次数，两个 `uint32` |
| 84–99 | 模式、使能、故障、拒绝计数，四个 `uint32` |
| 100–115 | 目标速度、斜坡参考速度、前馈力矩、加速度，四个 `float32` |
| 116–127 | 最近拒绝原因、连续行程标志、触限标志，三个 `uint32` |

### 一次位置下发

1. 连接后等待 bridge 识别 PID3 并收到新鲜状态。
2. 选择槽位 0，发布 `MODE/POSITION` 并等待板端回传，再发布 `ENABLE`。
3. 应用增益、负载等配置，然后通过 `/mit_commands` 发布 `q_r=0.5 rad`，位置模式下将 `dq_r` 和 `tau_ff` 设为 0。
4. 用回传的 `mode`、`enabled`、`applied` 和实际位置确认执行。ROS 2 已发布或 bridge 已写串口只对应各自的传输阶段。
5. 由界面约每 200 ms 续约。板端超过 1 s 无续约后失能，下一次使能需要显式操作。结束时点「失能」。

速度连续旋转时，`/pid_sim/state.position` 保留累计角度，标准 `/joint_states.position` 提供折返到 ±π 的角度。位置、速度和力矩的单位分别为 rad、rad/s 和 N·m。

## 在 Ubuntu 24.04 准备 ROS 2

先安装 ROS 2 Jazzy、colcon、`python3-serial`、`python3-yaml` 和 `python3-tk`。在便携包的 `project` 目录中执行下面的命令。SDK 使用可追溯的版本，实验专用接口和 bridge 从随包源码构建。

```bash
pico_project="$PWD"
export PICO_ROS_WORKSPACE="$HOME/pico_ros2_ws"
mkdir -p "$PICO_ROS_WORKSPACE"
git clone https://github.com/pico-humanoid/pico-packages.git "$PICO_ROS_WORKSPACE/pico-packages"
git -C "$PICO_ROS_WORKSPACE/pico-packages" checkout --detach f5757eb6bb126ae0d273332667a7512d36a3b3a7
export PICO_PY_SOURCE="$PICO_ROS_WORKSPACE/pico-packages/pico_py/src"
source /opt/ros/jazzy/setup.bash
cd "$PICO_ROS_WORKSPACE"
colcon build --base-paths "$pico_project/ui/pid_sim/ros2_sources" --packages-up-to pico_ros2
cd "$pico_project"
bash ui/start.sh
```

从「实验中心 → 上位机联调 → PID模拟电机 · ROS 2」打开窗口，编译并烧录 PID3，再选择 ST-LINK 串口连接。启动器也支持 `PICO_ROS_WORKSPACE` 指定其他工作区。PID3 上电默认失能，标准 SDK 的单发 MIT 示例需先由实验控制端进入相应模式并使能。

12 月 6 日的实板验收覆盖 USB、ROS 2、五种模式、心跳超时、连续/有限行程及波形切换。有限行程在 +12.57 rad 触限，连续行程通过 +15 rad，测试结束恢复失能状态。[实验操作与验收说明](https://github.com/pico-humanoid/pico-firmware/blob/desktop-2026-12-08/tools/pico_workbench/ui/pid_sim/README_%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E.md)
