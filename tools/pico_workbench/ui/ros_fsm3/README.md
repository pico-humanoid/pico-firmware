# ROS 2 Jazzy 单腿三电机与四电机联调

在 Ubuntu 开发控制台中打开「实验中心 → 保护验证 → 单腿四电机状态机 → ROS 2 联调」。原三电机入口继续可用。按实物选择下表中的固件，并在对应窗口编译、烧录。三电机固件无法控制 ID 5。四电机普通连接自动发布 ROS 2 反馈，串口只由普通窗口读写。单独启动「实机只读」或「实机控制」时，先断开普通连接。

| 配置 | CAN2 RS00 | CAN2 RS10P | 完整 ACK | 实机话题前缀 | 模拟话题前缀 |
| --- | --- | --- | --- | --- | --- |
| Robot14-FSM4 | 1、2 | 4、5 | 001B | /pico/fsm4 | /pico/sim4 |
| Robot14-FSM3 | 1、2 | 4 | 000B | /pico/fsm3 | /pico/sim3 |

## 四电机普通连接自动共享

Ubuntu 中在「单腿四电机状态机」选择开发板串口，点击「只读连接」，等待 ROS 2 就绪，再按「ROS 2 通信窗口」。普通窗口保留原来的调试操作，不需要再启动「实机只读」。通信窗口可在连接前打开，数据源选择「四电机 · 实机」。关闭通信窗口不影响串口和桥。断开普通连接会同时结束发布。ROS 环境不可用时普通调试仍可用，错误信息见本次记录目录的 ros.log。

| 话题 | 自动共享时的内容 |
| --- | --- |
| /pico/fsm4/status | 普通调试状态、MCU、CAN、每台电机和当前故障。mode 为 desktop |
| /pico/fsm4/joint_states | 四台反馈齐全、有效且未锁存时发布，故障期间查 status |
| /pico/fsm4/local_command | 本地写入串口的调试指令摘要，不包含心跳。发出不代表板端已执行 |
| /pico/fsm4/faults | 每次诊断变化的时间、摘要、停机码、来源、未确认成员和故障字。相同状态去重。发布端在线期间保留最近 20 条事件 |

桥只发布反馈，不接收外部运动指令。普通调试下 command 话题可为空。需要 ROS 主动控制时仍使用独立的「实机控制」。收到锁存后先查看故障和待停机确认掩码，不能把串口断开当作停机确认。

### 故障追溯

在普通调试窗口的「事件与记录」查看诊断，或在本次 logs/robot14-tuning-*/faults.jsonl 查时间和明细。独立实机桥写入 logs/faults.jsonl。记录和显示区分电机反馈位、故障字、过温预警、遥控丢失、自检缺失、模式超时、通信和主机保护。CAN 的 Bus-Off 次数是累计记录，停机码对应板端锁存的首个原因。没有收到原因时明确提示缺失，不推断具体硬件损坏。未知位保留编号和十六进制值。解析依据为 RS00 261009 和 RS10P 261016 说明书的通信类型 2 和 21。

自动共享兼容原 FSM4。重新烧录新版 Robot14-FSM4 后，固件在锁存期间每秒重报首因，新会话也会重报，并细分运行模式异常和看门狗回读错误。MCU 断电或复位将清除板端记录，未送达上位机的事件无法从掉电后的板端追溯。

## ROS 2 通信窗口

点击联调窗口右上角「ROS 2 通信窗口」会自动选择当前配置。也可以从「实验中心 → 上位机联调」单独打开，在左上角切换实机或模拟、三台或四台。该窗口独立运行，只订阅 ROS 2 消息，不连接串口。关闭窗口不会停止电机。

- 选择 command、local_command、faults、status 或 joint_states，查看最新消息。显示时隐藏会话编号。状态流在线仅表示收到了桥的状态消息，板端状态请核对 ACK、故障信息及电机实际反馈。
- 表中频率根据最近两秒接收时间计算。发布端和订阅端计数来自 ROS 2 图，订阅端包含通信窗口。指令话题空闲时频率可以为零。暂停显示期间仍在计数，切换数据源清空统计。
- 从三台改为四台后先检查 ID 5 的实际型号与 ID。未接齐四台时四电机固件自检无法通过。保留每次仅一台主动调参，阻尼作用于整组。

## 运行顺序

1. 选择「协议模拟」，检查全部成员状态、Kd 设置、整组阻尼、零力矩待机和单台调试。模拟器回显目标和状态，位置速度始终为零，不模拟动力学。
2. 断开原串口连接，在原窗口选择开发板串口，再选「实机只读」。它会建立新的 Robot14 会话并发送 HELLO 和 PING。原有运动会话可能被中断，请在无运动控制时启动。观察各台反馈和表中的完整 ACK。力矩过期时显示横线，JointState.effort 为空。
3. 机构须有可靠支撑，准备独立硬件急停。检查电源、总线和遥控状态。故障锁定、Bus-Off、遥控丢失须先排查。遥控接管后 MCU 可能拒绝主机切换模式，保留原固件仲裁。零力矩和阻尼不提供重力支撑。
4. 关闭只读窗口后选择「实机控制」。在零力矩待机写入 Kd，核对回读，再测试整组阻尼和返回待机。单台使能持续最多 10 秒。仅在确认机械零位、方向及活动范围后测试目标，按下「应用目标」会持续发送该次输入。p 为绝对位置 rad，v 为 rad/s，τ 为前馈 Nm，Kp、Kd 为阻抗增益。Kp 非零时允许的位置差最多 0.1 rad，速度和前馈各限制在 ±0.2，沿用调参程序的估算力矩检查。未实现机械限位标定，软件限幅不能替代限位。
5. 正常结束先请求零力矩待机，核对状态和电机反馈。锁存停机只请求 MCU 保护，不替代物理急停。受控窗口关闭时请求锁存停机，最多等 700 ms 检查板端回报。串口断开时不能确认物理停机。故障后不自动恢复目标。

## 命令行

在本目录运行。默认三台仿真。下例选择四台，省略 --group 4 即沿用三台。实机给出所选端口，启动时不会主动使能。加 --headless 可只启动桥供其他节点调用，避免同时使用多个指令源。

```bash
bash start.sh sim --group 4
bash start.sh monitor /pico/sim4
bash start.sh read --group 4 --port /dev/ttyACM0
bash start.sh control --group 4 --port /dev/ttyACM0
```

另开终端观察仿真话题。默认域为 92，若启动时已有 ROS_DOMAIN_ID 则沿用该值。四电机实机前缀改为 /pico/fsm4。仅在可信、隔离的本机环境使用，域和会话编号不提供身份认证。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=92 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /pico/sim4/status --once
ros2 topic hz /pico/sim4/joint_states
```

- joint_states 使用 sensor_msgs/msg/JointState，顺序为 can2_id1、can2_id2、can2_id4，四台时追加 can2_id5。仅发布所有成员反馈均有效的完整组，时间戳为主机发布时刻。
- status 使用 std_msgs/msg/String，JSON 包含 session、ready、fsm、health、kd（千分值）、nodes、active、latched、bad、note。ready 仅指反馈有效。检查实际状态和目标回显确认执行结果。
- command 使用 std_msgs/msg/String，JSON 每条都要带当前 session、递增的 Unix 时间 ns（time.time_ns()）和 op。只读模式没有指令订阅。op 支持 standby、damping、stop、kd（milli 为 0–800 的 50 倍数）、enable（id）、hold、target（id 和 values 数组，顺序 p、v、τ、Kp、Kd）。只允许一台主动调参。阻尼或使能后每 30 ms 发送 hold，开始目标控制后持续发送 target，hold 不能续约运动目标。150 ms 超时请求停机。每次重启读取新 session，禁止重复旧指令。
- 测试入口为 source /opt/ros/jazzy/setup.bash 后运行 ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST /usr/bin/python3 verify.py -v。需要图形环境，测试仅使用内存模拟和伪串口。启动错误可查看工程 logs/ros_fsm3.log。

双窗口集成测试使用伪串口和隔离的 ROS 域。加载 Jazzy 后在本目录运行 `ROS_DOMAIN_ID=97 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST /usr/bin/python3 verify_share.py -v`。

### 单台位置跟踪提示

独立「实机控制」下，发送 Kp 大于零、速度目标为零的位置指令后，联调窗口及 ROS 2 通信窗口显示目标、实测位置、带符号误差和反馈力矩。status 的 position_tracking 字段提供相同诊断。误差使用主机下发的整数目标减去反馈位置，允许板端浮点回显截断相差 1 mrad。目标保持至少 0.5 秒、误差超过 0.005 rad 且这段时间位置极差不超过 0.002 rad 时，提示「未跟上，位置变化很小」。连续 0.25 秒在容差内才显示稳定。该提示用于台架观察，不判断机械卡止，不自动改变增益、补偿、运动指令或保护。待机、失去有效反馈、故障和模拟时不显示实机跟踪结论。

### ID 1 双向摩擦补偿试验

`id1_friction.FrictionTrial` 是独立的单次轨迹计算器，仅用于 ID 1 台架验证。常规调试与 ROS 2 桥不会自动调用，也不会自动使能电机。每轮用新的实测原点，正向 0.015 rad 后返回。两段各 3.8 秒，前 0.75 秒采用余弦轨迹。每段 0.95 秒后按该方向的位置误差缓升前馈，3.10 秒开始撤力，最后 0.50 秒仅保留原位置环。前馈限于 ±0.12 Nm，总反馈力矩可与前馈不同。沿目标方向速度达到 0.055 rad/s 时暂停前馈，误差进入 0.002 rad 后撤掉前馈，重新落后至少 0.005 rad 才恢复。正反向独立计算。调用方负责新鲜反馈、独占控制、原点与行程核对、续约及停机保护。尚未实机验证。

在本目录用 `/usr/bin/python3 -m unittest -v test_id1_friction test_position_feedback` 离线验证。协议模拟不模拟摩擦与机构运动。
