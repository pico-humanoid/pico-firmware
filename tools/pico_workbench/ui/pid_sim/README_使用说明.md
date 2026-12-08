# PICO 多模式模拟电机 · ROS 2

Ubuntu 发布命令，G474 每 5 ms 计算控制律与机械模型，USB 串口回传；界面通过 ROS 2 接收反馈、画波形并显示日志。电机为板端模型。

## 从开发控制台操作

桌面「PICO 开发环境」→「实验中心」→「上位机联调」→「PID模拟电机 · ROS 2」。已打开的旧窗口需关闭重开才能加载界面修改。

1. USB 连接 ST-LINK；结束占用相同串口的 mcu_driver 或其他采集任务。
2. 点击「编译 PID 固件」和「烧录 PID 固件」，分别确认编译成功、写入校验成功。
3. 选择串口并点击「连接 / 启动 ROS 2 驱动」，等待 PID3 身份和新鲜状态。旧 PID2 仍可做原有模式实验，行程选择需要重新烧录 PID3。
4. 选择槽位、模式，点击「切换模式」，等待回传模式一致，再点「使能」。启动默认失能，切换模式不会自动使能。
5. 配置增益、负载、加速度，点击应用参数；位置、MIT、速度模式再点击「发送当前模式目标」。零力矩和阻尼不需要目标命令。
6. 查看模式、使能、故障、applied 计数以及曲线确认板端应用；仅看到 ROS 发布事件不能证明板端已应用。
7. 结束时点「失能」。失能只撤掉主动输出力矩，惯性和负载仍可使模拟关节运动。

独立启动：`bash ui/pid_sim/start.sh`。

## 模式与调参

| 模式 | 当前控制律 | 生效的调节项 |
|---|---|---|
| 位置 POSITION | u=Kp(q_ref−q)+Ki∫(q_ref−q)dt−Kd·v | Kp、Ki、Kd、位置目标；D 对测量速度 |
| 零力矩 ZERO | u=0 | 不使用 PID 增益；仍受模型摩擦和负载影响 |
| 阻尼 DAMPING | u=−Kd·v | 只用 Kd；相当于零目标速度的比例反馈，或位置的 D 项 |
| 完整 MIT | u=Kp(q_ref−q)+Kd(v_ref−v)+tau_ff | Kp、Kd、位置目标、速度目标、前馈力矩；不含 I，Ki 不生效 |
| 速度 SPEED | u=Kp(v_ramp−v)+Ki∫(v_ramp−v)dt | Kp、Ki、速度目标、加速度；当前为 PI，Kd 不生效 |
| 失能 | 主动输出 u=0 | 使能状态与上述五种模式独立；不执行 PID |

“完整 MIT”指五个命令参数均参与本模型控制，不表示实现了真实电机的电流环或 FOC。MIT 增加积分、阻尼增加位置保持、速度增加微分在控制设计上可以实现，但会改变当前控制律；当前未加入这些额外控制项。

切换模式或使能时会清除旧目标和积分：位置目标设为当前位置，速度目标和前馈归零。每次启用后重新发送目标。MIT 的速度输入框同样生效，做位置保持时请设为 0。位置/速度目标按钮会发送输入框 Kp/Kd；Ki、负载与加速度需点击应用参数。

速度参考 v_ramp 按 acceleration 接近目标，误差曲线是 ramp 后参考与实际速度之差。位置和 MIT 的误差单位为 rad，速度与阻尼为 rad/s；切模式会清空当前绘图段。

界面正常且板端状态新鲜时，对本界面使能的槽位约 5 Hz 发布心跳；超过 1 s 无续约，板端失能并报告 HEARTBEAT_TIMEOUT。恢复心跳不会自动重新使能，需显式操作。关闭/断开会请求失能，心跳停止后亦由板端超时保护。

## ROS 2 通信观察

勾选「显示 ROS 2 通信窗口」→「通信与模式对照表」，查看三组可选择的表格：

- 「概念与节点」：Node、Topic、Message、QoS、console、bridge 和开发板各自职责。
- 「话题与消息」：完整话题名、类型、发布与订阅方向、字段、单位和预期频率；含辅助电池、遥控、日志与参数事件说明。
- 「模式与PID」：每种模式实际公式、生效参数及模型约束。

点击一行，下方显示完整文字；表格支持横向和纵向滚动。说明表是当前实现的说明；实际在线节点、端点和 QoS 仍看「节点与话题」。

观察窗口复用 /pid_sim_console，不另建节点，也不打开串口；关闭观察窗不停止实验。实时消息页观测 6 个实验话题；电池和遥控列在说明表，但不进入此页逐条列表。ROS 日志页显示 bridge 日志。

| 话题 | 消息类型 | 数据方向 / 用途 |
|---|---|---|
| /mit_commands | pico_interfaces/msg/MitCommands | console → bridge；commands 数组中每条含 motor_id、valid、k_p、k_d、q_r(rad)、dq_r(rad/s)、tau_ff(N·m) |
| /pid_sim/config | std_msgs/msg/String | console → bridge；JSON：slot、kp、ki、kd、load、acceleration |
| /pid_sim/control | std_msgs/msg/String | console → bridge；JSON：slot、action、mode |
| /pid_sim/heartbeat | std_msgs/msg/UInt32MultiArray | console → bridge；data 为需续约的槽位编号数组 |
| /pid_sim/state | std_msgs/msg/String | bridge → console；JSON 详细状态，包括 mode、enabled、fault、applied、PID 分量 |
| /joint_states | sensor_msgs/msg/JointState | bridge → ROS；name、position、velocity、effort，约20 Hz |
| /battery_state | sensor_msgs/msg/BatteryState | bridge → ROS；模拟电池，约1 Hz |
| /joy | sensor_msgs/msg/Joy | bridge → ROS；模拟遥控，约1 Hz |
| /rosout | rcl_interfaces/msg/Log | 节点 → 界面；事件日志 |

G474 通过 USB/TinyFrame 与 bridge 通信，本身不是 ROS 2 节点；未使用 micro-ROS。bridge 不计算 PID 或电机动力学。

## 模型、协议和文件

32 个独立槽位。机械模型 J*qdd+b*qd=u−load，J=0.08 kg·m²，b=0.12 N·m·s/rad；力矩限幅 ±1.5 N·m，速度 ±6 rad/s，位置边界 ±12.57 rad。有限行程下持续速度运行会碰到模拟位置边界；速度连续旋转时不设位置边界。未按真实电机辨识，也未模拟电气电流环。

板端控制 200 Hz、遥测20 Hz，界面约10 Hz绘图；串口使用中断发送。标准 TYPE=0x01/0x02 保留；实验新增 TYPE=0x30/0x31/0x32，不是官方原有 PICO 消息类型。

- TYPE 0x31：大端 uint32 slot + float32 kp/ki/kd/load/acceleration，共24字节，兼容旧20字节配置。显式选择行程时追加 uint32 speed_continuous（0有限、1连续），共28字节；旧20/24字节配置保持原行程设置不变。
- TYPE 0x32：大端 uint32 slot/action/mode，共12字节；action=0失能、1使能、2模式、3心跳；mode=0位置、1零力矩、2阻尼、3MIT、4速度。
- TYPE 0x30 PID3：128字节；前84字节沿用 PID1 字段布局，开头标识为 PID3，随后 mode/enabled/fault/rejected 四个 uint32、speed_target/speed_reference/tau_ff/acceleration 四个 float32、last_reject uint32。最后新增 uint32 speed_continuous 和 uint32 at_limit。外层 TinyFrame 校验头和载荷 CRC32。
- applied 不计心跳；rejected/last_reject 记录板端拒绝（1失能、2模式不匹配、3越界）。

主源码：项目 `ui/pid_sim`、`projects/pico-firmware/firmware/PICO_CAN/App`；ROS 工作区默认为 `~/pico_ros2_ws`，可用 `PICO_ROS_WORKSPACE` 改设。ROS源快照附在 `ui/pid_sim/ros2_sources`。日志和波形保存在项目 `logs/pid_sim`。CSV 新增 speed_travel（板端行程设置）和 at_limit（是否触及模拟位置边界）。

## 当前验证边界

多模式已通过12项原生固件/HAL测试、3项协议测试，以及实际 ROS 2 + C固件/HAL + PTY 的模式、心跳超时与集成窗口操作验证。通信说明表另经 Tk 窗口、行选择和说明显示检查。

旧 `validation-20261203` 是 PID1 位置实验的实板记录，不代表 PID2 多模式已通过实板验收。2026-12-06 已重新烧录 PID2 并经 OpenOCD 校验，通过真实 USB + ROS 2 的位置PID、完整MIT、阻尼、零力矩、速度PI、超时失能、禁止自动重使能以及 GUI 心跳/观察窗口/失能测试。有效采集234条状态，新增载荷CRC错误为0；结束后恢复位置模式且失能。电机仍是板端模型，未接真实电机。新记录在 `logs/pid_sim/validation-modes-20261206`。

## 按模式自动切换波形（PID3 更新）

波形依据板端已确认的 mode 自动切换，下拉框中尚未提交的选择不会改变波形含义。切换模式、槽位、行程类型或开发板复位会开始新波形段；CSV 保留完整记录。

| 板端实际模式 | 左上 | 右上 | 左下 | 右下 |
|---|---|---|---|---|
| 位置 PID | 目标/实际位置 | 位置误差 rad | 实际速度 | 输出与 P/I/D 力矩 |
| 速度 PI | 目标/斜坡参考/实际速度 | 斜坡参考−实际速度 rad/s | 有限位置及边界，或连续累计角度 | 输出与 P/I 力矩 |
| 完整 MIT | 目标/实际位置 | 目标/实际速度 | 位置误差 rad | 输出、P、D、前馈力矩 |
| 阻尼 | 实际速度与零参考 | 输出与 D 力矩 | 实际位置 | 输出力矩与外部负载 |
| 零力矩 | 自然滑行速度 | 实际位置 | 输出力矩与零参考 | 外部负载 |

## 速度模式：连续旋转与有限行程

1. 连接最新 PID3 固件，选择「速度PI」并点击「切换模式」，等待回传 SPEED。
2. 点击「失能」，等待状态变成失能。选择「速度模式行程」为「连续旋转」或「有限行程」，点击「应用行程类型」。
3. 以右侧「板端确认」为准。行程类型实际发生变化时，模拟位置坐标归零、清除旧目标/积分并保留实际速度；失能状态下有惯性，不保证静止。
4. 点击「使能」，输入速度、Kp/Ki、加速度并应用参数、发送目标。快捷按钮此时使用 rad/s。
5. 有限行程在 ±12.57 rad 触限后停止朝外运动，显示触限提示；反向目标可离开边界。连续旋转没有位置硬限位，累计角度可超过 ±12.57 rad。
6. 连续旋转位置已超过原有限边界时，切换到其他控制模式须先失能，切换时位置坐标归零。使能状态的此类切换会被板端拒绝。

连续旋转的 /pid_sim/state.position、界面和 CSV 为累计角度；标准 PICO 遥测字段有编码范围，故 /joint_states.position 为折返到 ±π 的单圈角度。需要连续角度的 ROS 消费者应订阅 /pid_sim/state。其他模式的 /joint_states 仍按原有限位置编码。这里采用的仍是同一机械教学模型，没有接入真实电机。


## 2026-12-06 行程与波形更新验证

PID3 已经 ARM 编译、烧录并通过 OpenOCD 校验；19 项 C固件/HAL测试通过。软件 ROS 2/PTY 与真实开发板 USB 两条链路均通过模式、心跳、有限/连续行程和集成 GUI 操作检查，五种波形布局及连续累计角度另经窗口检查。

实板记录530条状态：有限行程在 +12.57 rad 停止，at_limit=true；连续旋转越过 +15 rad 时速度约 +2.000 rad/s，at_limit=false；恢复有限行程前已失能。有效采集窗口新增载荷 CRC 错误0，首个有效状态的历史CRC累计为1，原样保留。测试结束恢复有限行程、位置模式和失能状态。此验证的电机为板端模型。

新证据目录为项目 `logs/pid_sim/validation-travel-20261206`；旧 PID1/PID2 证据分别保留。

Ubuntu 新机配置与完整帧字段见[通信协议](https://github.com/pico-humanoid/pico-firmware/blob/desktop-2026-12-08/docs/pid-sim-ros2-protocol.md)。
