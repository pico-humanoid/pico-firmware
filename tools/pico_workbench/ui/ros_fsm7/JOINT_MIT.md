# Robot14 多关节 MIT 接口

原有 command、status、joint_states、faults 和 MCU 二进制帧格式保持兼容。新接口用于外部策略节点。普通调试的共享反馈进程和实机只读模式均不接收此类控制指令。控制台不会自动启动策略、使能或加载机械标定。

## 话题和数据

实机前缀为 `/pico/robot14`，模拟为 `/pico/robot14/sim`。两个新话题均为 std_msgs/msg/String，内容为 JSON，可靠传输，队列深度 5。使用 start.sh 时默认 ROS_DOMAIN_ID 为 92，仅本机发现。

| 话题 | 方向 | 内容 |
|---|---|---|
| joint_command | 策略 → 桥 | 完整清单的使能、续约、MIT 目标、待机或停机 |
| joint_status | 桥 → 策略 | session、ids、client、ready、tracking、last_ns、latched、note、period_ms |

joint_status 在组控制期间约 50 Hz，空闲时约 10 Hz。ready 表示全组使能已确认且反馈有效。tracking 表示桥已接受目标。last_ns 是最后一次接受的组命令时间戳，不能代替 MCU 反馈。通过原 status.nodes 检查目标回显和故障，按 joint_states.name 对齐关节。整组串口目标一起提交，各电机 CAN 帧及反馈依次收发，关节状态没有硬件同步采样保证。

## 调用顺序

1. 从 joint_status 获取本次 session 和 ids，核对期望清单。所有消息使用相同的唯一 client 字符串、当前 session、严格递增的 Unix 纳秒时间 ns（time.time_ns()）及与固件完全相同的正序 ids。支持勾选 2–14 台，全选时为 1 至 14。client 仅用于避免误抢控制权，不提供身份认证。
2. 全组静止待机时发送一次 enable，duration 为 1–60 秒。逐台使能期间保持零力矩，每约 30 ms 发送 hold，等待 ready 为 true。使能不完整或超时不得开始轨迹。首个 target 发出后停止 hold。
3. 每个 target 发送完整 values 矩阵。每行按 ids 顺序提供绝对位置 rad、速度 rad/s、前馈 Nm、Kp、Kd。沿用单轴 ROS 限制及每 ID 配置，包括 Kp 非零时最大 0.1 rad 跟踪差。任一轴不合法时整帧拒绝，控制期间会请求锁存停机。输入超过串口发送速率时只保留最新的完整目标。绝对位置需从反馈和已校准模型得到。
4. 目标跟踪期间只能用新 target 续约，命令有效期 150 ms。组使能时长自使能请求起计算，到期请求待机。正常结束发送 standby，等待原 status 确认全组停机。stop 仅要求当前 session 和 op，触发锁存。原 command 的 stop、standby 仍有效。单轴与组控制互斥，不能相互续约。

下例仅展示三轴模拟清单的消息结构，时间和会话为占位值。全选 14 台需提供 14 行共 70 个值。

```json
{"session":"SIM","client":"demo","ns":1,"op":"enable","duration":5,"ids":[1,2,4]}
{"session":"SIM","client":"demo","ns":2,"op":"hold","ids":[1,2,4]}
{"session":"SIM","client":"demo","ns":3,"op":"target","ids":[1,2,4],"values":[[0,0,0,0,0],[0,0,0,0,0],[0,0,0,0,0]]}
{"session":"SIM","client":"demo","ns":4,"op":"standby","ids":[1,2,4]}
```

## 速率与离线测试

| LPUART1 | 全组目标周期 | 8–14 台时分组反馈周期 | 14 台完整反馈理论频率 |
|---|---|---|---|
| 115200 默认 | 16 ms | 每 16 ms 三台 | 约 12.5 Hz |

开发板 LPUART1 保持原有 115200、8N1。上述为调度目标，非实机保证。CAN MIT 指令周期仍为 10 ms。

在 ui/ros_fsm7 目录运行以下测试。它使用独立域、真实 ROS 2 节点和内存模拟设备，不打开串口。verify_joint.py 也包含发布、握手、整组反馈和退出示例。

```bash
source /opt/ros/jazzy/setup.bash
ROS_DOMAIN_ID=176 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST /usr/bin/python3 -B verify_joint.py
```
