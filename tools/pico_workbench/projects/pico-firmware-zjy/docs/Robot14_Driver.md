# Robot14 整机驱动与五状态控制

## 整机状态机（2026-12-18）

`PICO_APP=Robot14` 在同一个 `RobotComm` 任务中运行 `BoardFsm`、真实电机驱动和 CAN1 双设备轮询。位 0 对应 ID1，位 13 对应 ID14。整机镜像默认要求 `0x3FFF`，CAN2 七台台架使用 `0x007F`。配置成员缺失时会锁存停机。单板模拟由单独的 `PICO_APP=RcBench` 提供。

| 状态 | 发给电机的指令 | 完成条件与指示 |
| --- | --- | --- |
| 0 `SELF_CHECK` 自检 | 类型 17 轮询 `0x7019` 位置和 `0x701B` 速度。正常上电期间只读 | 900 ms 内所有成员同时具备最近 500 ms 的两项有效读数。自检期间红灯亮，绿灯初始亮 100 ms |
| 1 `ZERO_TORQUE` 零力矩待机 | 自检通过后继续只读。显式请求该模式时，向各成员发送类型 4 停机 | 各成员返回类型 2、模式 0 后置 `disarm_confirmed`。仅自检通过时该标志为 0。稳定时 LED 闪 1 下 |
| 2 `DAMPING` 阻尼 | 已运行成员从调试直接切换目标，待机成员先完成使能握手。周期发送类型 1，位置、速度、前馈力矩和 Kp 均为 0，调试接管时 Kd 上限 0.60 | 每台提交阻尼帧后收到更新的类型 2 运行反馈（模式 2）才完成。反馈能确认运行状态，Kd 的物理效果须上台架验收。稳定时 LED 闪 2 下 |
| 3 `DEBUG_RESERVED` 调试 | 显式请求先让全组停机。随后可对指定节点执行原有 ENABLE、SET、DISABLE，其他节点维持待机 | 稳定时 LED 闪 3 下。为兼容调参工具，从待机显式 ENABLE 某一台也可进入调试，仅该台走使能握手 |
| 4 `FAULT_LOCKED` 故障锁定 | 撤销旧控制发送，向 ID1–14 逐台重发类型 4，直至各自报告停机 | `STATE.stop_pending` 标出仍待反馈的 ID。七台台架上，未接的七台会保留对应位。排除故障并复位后重新自检。红灯快闪，蜂鸣器每 2 秒双鸣 |

切换中 `state` 保留上次确认值，`target` 表示本次请求。以 `pending=0` 和预期 `state` 判断切换完成。零力矩请求可以打断正在进行的阻尼使能。阻尼来源必须持续续期，命令或运行反馈中断超过 100 ms 会触发全组锁存。单个驱动握手超过 300 ms 或整组切换达到 900 ms 也会锁存。

### 阻尼切换条件

以下调试接管适用于 MIT。速度和 CSP 只能在静止且遥控未接管时使能，先回到零力矩待机并等整组停机确认，再申请阻尼。调试转阻尼使用板端预设与 0.60 中的较小值。

- **零力矩 → 阻尼（CH5 0 → 1）** 要求所有成员处于 IDLE，位置、速度读数均在 500 ms 内，速度绝对值不超过 0.1 rad/s。七电机采用板端 Kd 设定（0.00–0.80，默认 0.60），十四电机使用 0.60。
- **调试模式内使能** 在 `DEBUG_RESERVED` 已确认且 `pending=0` 时，工作台单台及全部使能、板内 `Robot_RequestEnable` 和 USART1 首批中性指令都允许电机转动。电机仍须属于配置组、处于 IDLE、无故障且位置和速度读数均在 500 ms 内。握手从零目标开始，等 ACTIVE / M2 后才可施加目标。遥控器未接管时，从零力矩待机直接请求使能该台仍要求速度绝对值不超过 0.1 rad/s。
- **调试 → 阻尼（CH5 2 → 1）** 只在 `DEBUG_RESERVED` 已确认且 `pending=0` 时放宽静止条件。整组检查通过后撤销旧调试目标。ACTIVE 成员必须有 100 ms 内的模式 2 反馈和有效命令，直接改发阻尼帧，保持使能。IDLE 成员即使在转动也可以参与，仍要求 500 ms 内的位置和速度读数，并执行停机确认、MIT 模式与 200 ms 看门狗写入和读回、零目标、使能及运行反馈确认。若成员还处于握手阶段或读数缺失，整组不接受切换。
- 在从调试进入的这次阻尼中，每台电机从 Kd 为 0 开始，每提交一帧最多增加 0.10，最高 0.60。按运行反馈即时下调 Kd，使 `Kd × |反馈速度|` 的估算值不超过 1.80 N·m。按型号的估算力矩检查、反馈超时、电机故障、通信看门狗与急停仍生效。估算值不能保证实际轴端力矩。

### 遥控器与模式控制权

接收机 CH5 由 TIM2 捕获，`RobotComm` 每轮调用 `RcSwitch_Step()` 判断档位。默认接 PA0，构建选项 `PICO_RC_CH5_PIN=PA1` 可改用 PA1。自检通过后，先保持物理 0 档取得模式控制权。连续 3 帧稳定 PWM 才确认档位。当前遥控器的 0 档（1800–2100 µs）请求零力矩，1 档（1350–1650 µs）请求阻尼，2 档（900–1200 µs）请求调试。不要同时在发射机上反向 CH5。遥控器取得控制权后由它选择调试或阻尼，工作台仍可请求零力矩或急停。可视化界面显示的 `state` 与 `pending` 是整机模式的确认结果。

若遥控器请求被拒，固件会请求零力矩，必须回到物理 0 档再选择其他档位。持续收到有效的稳定 PWM 不会因请求被拒而误报失联。已接管后若连续 100 ms 未收到稳定有效信号，仍锁存停机。

没有接入遥控器时，也可用工作台选择模式，或在任务内调用 `Robot_RequestMode(mode)` 并读取快照确认。阻尼需要同一来源周期续期，板内接口为 `Robot_KeepDamping()`。工作台协议见 [Robot14 串口协议](Robot14_Tuning.md#7-串口协议摘要仅供开发)。

### 无电机测试 CH5（RcBench）

这是独立测试镜像，复用 Robot14 的 TIM2 捕获、`RcSwitch_Step` 和整机状态机。仅模拟一个静止成员及其应答，不初始化 CAN，不使用正式工作台二进制协议。测试完成后换回 FSM7 或 FSM14。

1. 接收机按规格独立供电、与开发板共地，CH5 使用 3.3 V 逻辑电平接 PA0（A0 / CN7-28）。信号为 5 V 时先转换电平。无需电机或电源板。
2. 在 `firmware/PICO_CAN` 目录执行以下命令，烧录 `build/RcBench/PICO_CAN.hex`。若信号接 PA1（A1 / CN7-30），把构建参数改成 `PA1`。

```bash
cmake --preset RcBench -DPICO_RC_CH5_PIN=PA0
cmake --build build/RcBench
```

3. 用串口终端打开 ST-LINK 虚拟串口（115200、8N1），观察 `RC_TEST` 的 `width_us`、`period_us`、`stable`（连续同档计数，最多 3）和 `state`。状态改变立即打印，稳定后约每 250 ms 打印一次。
4. 先拨物理 0 档（长脉冲）接管，再按0→1→2→1→0往返，每档保持 3 秒。预期 `ZERO_TORQUE` / `DAMPING` / `DEBUG_RESERVED` 分别对应 PB1 绿灯 每组闪 1 / 2 / 3 次。确认三档脉宽与上节范围一致，周期应在 8000–30000 µs。
5. 接管前，`NO_SIGNAL` 表示没有新脉冲，`INVALID_PWM` 表示脉宽或周期不符合要求，`WAIT_LOW` 表示等待连续三帧低档。接管后连续 100 ms 没有稳定有效档位则 `FAULT_LOCKED`、红灯快闪并双鸣，恢复低档后按 RESET 重试。若发射机关机后接收机仍输出有效 PWM，板端看到的是接收机保持或预设的档位。

### 台架验收顺序

1. 固定机身与关节、卸除负载，准备独立断电。核对电机供电、ID、收发器与终端。仅接 CAN2 的 ID1–7 时使用七台镜像。CAN3 的 ID8–14 接齐后再使用整机镜像。两种镜像均采用标准 CAN 接线。
2. 电机及总线就绪后启动开发板，连接 Robot14 工作台。检查 `members`、`acks`、两项反馈年龄，以及各节点位置和速度。自检应进入待机，抓包应只见电机参数读取；随后通过板内 API 或串口 `MODE=1` 请求显式停机，观察类型 4、各节点模式 0、`disarm_confirmed=1`。另行查看 CAN1 的 BMS 和电源板各自的有效数据。
3. 请求 `DEBUG_RESERVED`，先显式使能一台，在无负载条件下核对目标、反馈和失能。确认其余节点保持待机。再请求全组零力矩并等待全组停机确认。
4. 用同一控制源一次请求 `DAMPING` 并持续续期。记录两路总线、所有成员的类型 1 增益和类型 2 反馈，确认每台都进入运行，待 `pending=0` 后在受支撑的小幅运动下核对阻尼。请求零力矩，确认全组退出运行。
5. 分别验证缺少一个成员时的开机自检、阻尼时停止续期、急停、反馈丢失。每项独立复位开始，使用断电预设缺席节点或台架反馈屏蔽进行注入。记录首个停机原因、`stop_pending` 和各关节实际状态。恢复通信后，须保持锁定直至人工复位。

从 `firmware/PICO_CAN` 构建与本次验收对应的镜像：

```bash
cmake --preset Robot14-Debug
cmake --build build/Robot14-Debug
cmake --preset Robot14-Release
cmake --build build/Robot14-Release
```

### 上位机串口联调

NUCLEO-G474RE 的两个串口可同时使用。工作台继续连接 ST-LINK 虚拟串口（LPUART1，115200）。运行 `pico_py.mcu` 的主机另接 **3.3 V TTL 串口，921600、8N1、无流控**。

| 开发板 | 上位机串口适配器 |
| --- | --- |
| PA9 / USART1_TX / CN10-21 | RX |
| PA10 / USART1_RX / CN10-33 | TX |
| GND / CN10-20 | GND |

先用官方 SDK 的默认量程读一帧。将 `port` 换成这个适配器的实际端口。此示例只读，待机时即可验证串口。

```python
from pico_py.mcu import Mcu

port = "/dev/ttyUSB0"
with Mcu(port, 921600) as mcu:
    data = mcu.read_data(timeout=1.0)
    print("有完整反馈的电机", [i for i, motor in enumerate(data.motor) if motor.valid])
    print("BMS", data.battery.valid, "电源板", data.board.valid)
```

`HostComm` 约每 20 ms 发送一帧（50 Hz）。上位机收到一帧即可确认 USART1 上行通畅。CAN 设备的采样周期和有效条件各自独立。

- **电机**取 100 ms 内的类型 2 反馈，包含位置、速度、力矩、温度、故障和电机运行状态。上电待机主要轮询位置和速度参数，此时 `data.motor[id].valid` 可以为 `False`。工作台仍可查看这些参数和整机模式。
- **BMS** 在 CAN1 上取得 `0x100/101/102/105` 新鲜应答并有有效温度探头后，置 `data.battery.valid=True`。上报整包电压、电流（充电为正）、SOC、最高有效探头温度和保护码。CAN1 在启动 3 s 后开始轮询，所需应答超过 10 s 会清除有效位。
- **电源板**从 CAN1 类型 `0x03` 采集输入电压、电机母线电压、温度、故障位和四路开关状态。厂商手册把总电流放在 ID 低 16 位表格列，单元格又标为与 `POWER_ID` 重叠的 Bit16–23。默认镜像会打包已知字段，按 SDK 的整组有效性规则保持 **`data.board.valid=False`**。可在工作台查看 CAN1 电源板应答和电压。待用已知非零负载核对 `status03_id & 0xFFFF` 的单位确为 0.01 A 后，在对应构建目录设置 `-DPICO_POWER_CURRENT_ID_LOW16_CONFIRMED=ON` 并重建。此时收到新鲜的类型 `0x03` 后会置 `board.valid=True`。仅接收 CH5 时，`data.remote.valid` 保持 `False`。

**验证下行时**，先在有支撑的台架上让电机静止，等工作台显示 `DEBUG_RESERVED` 且 `pending=0`。遥控器已接管模式时用 CH5 物理 2 档（短脉冲）进入调试。SDK 的 MIT 帧只提交电机指令，模式由遥控器或工作台选择。

1. 建议先选 ID1。上位机以 20 ms 为周期调用 `mcu.write_commands({1: MitCommand(valid=True)})`（从 `pico_py.mcu` 导入 `MitCommand`）。五个 MIT 参数默认全零。第一批中性指令会使选中的电机开始使能握手。要测试七台时，首次就选 `{i: MitCommand(valid=True) for i in range(1, 8)}`。线上掩码为 `0xFE`，工作台成员掩码为 `0x007F`。
2. 握手期间保持中性指令，直到每个选中 ID 都有 `data.motor[id].valid` 且 `data.motor[id].state == 2` 的反馈。此后可按相同周期提交调试范围内的目标。持续刷新每台已接管电机，任一台超过 100 ms 未续期会锁存全组停机。被拒绝的整批指令不会更新任何目标或续期。工作台可同时观察和急停。
3. 正常结束时先用遥控器或工作台请求零力矩，待工作台显示 `ZERO_TORQUE`、`pending=0`、`disarm_confirmed=1`，再结束发送。修改选中的电机集合也从零力矩重新进入调试。

协议及字段见 [pico_py MCU API](https://pico-humanoid.github.io/platform/software/pico_py/docs/APIs/mcu-api/#协议定义)。协议回归使用 `firmware/PICO_CAN/scripts/test-host.sh`，已安装官方 `pico_py.mcu` 时可额外运行 `python3 firmware/PICO_CAN/tests/test_pico_mcu.py firmware/PICO_CAN/build/Host-Tests/pico_mcu_fixture_0 0 --sdk` 复验双向字节流。

## 1. 本次交付与边界

新增独立的 `PICO_APP=Robot14` 整机镜像，**不是把单机测试程序并排启动**。CAN1 复用已有的 `DualDeviceReader` / `DeviceReader` 与 BMS、电源板协议解析；CAN2/3 使用各自独立的发送状态、接收环与电机对象。

- “G474 主频 160hz”按 **160 MHz** 实现。
- 用户所称 RS10 按本次附件 **RS10P** 实现，不代用其他 RS10 型号参数。
- 本次只修改、编译和软件仿真，**没有烧录、复位开发板或使能电机**。
- 默认无故障启动仅查询电机参数；应用必须显式请求使能。收到电机故障时会发全局停机帧。
- 这是整机通信/驱动基础层，不包含步态、逆运动学、关节方向/机械零位标定，新增专用 14 电机监视/调参界面，见 `docs/Robot14_Tuning.md`；不使用旧单/双机串口控制协议。
- 已有电池/电源数据读取已融合；尚未制定整机欠压/过流/温度阈值、接触器/电源板切断策略。**不要把“数据已读到”理解为电源安全联锁已经完成。**

## 2. 总线与 ID

- **CAN1 / FDCAN1**：PA11 RX、PA12 TX，AF9；BMS + 电源板共用这一路，沿用原双设备配置 **500 kbps**。BMS 标准帧请求为 RTR/DLC0，CRC 大端；电源板扩展帧、设备 ID `0xAA`、状态大端。
- **CAN2 / FDCAN2**：PB12 RX、PB13 TX，AF9；RS00：ID **1、2、3**；RS10P：ID **4、5、6、7**。
- **CAN3 / FDCAN3**：PA8 RX、PA15 TX，AF11；RS00：ID **8、9、10**；RS10P：ID **11、12、13、14**。
- 两路电机总线均为 **Classic CAN / 29 位扩展 ID / 8 字节 / 1 Mbps**，不是 CAN FD；主机 ID 为 `0xFD`。
- 三路总线相互独立，不能把 CAN1 的 500K 与电机的 1M 接成同一物理总线。MCU 引脚须经对应 CAN 收发器，不直接接 CANH/CANL。
- 电机 ID、波特率须预先逐台配置好。本驱动**不自动修改 ID、波特率、机械零位或持久化参数**，也不能辨别同一总线上 ID 重复的两台实物。
- 按实物线路检查各路两端终端电阻、参考地、收发器供电及使能/静默脚。PA15 用作 CAN3 TX，调试采用 PA13/PA14 的 SWD，不使用完整 JTAG。

拓扑唯一配置：`firmware/PICO_CAN/App/robot/Peripheral/rs_motor.c` 的 `robot_motor_config`。

## 3. 手册协议核对与单位

依据本次提供的 `RS00使用说明书260713.pdf` 与 `RS10P使用说明书260907.pdf`：PDF 第 31–32 页类型 1/2；第 38 页参数表（以 PDF 页序为准）。

- 类型 1：运动控制；类型 2：反馈；类型 3：使能；类型 4：停机（不附带清故障）；类型 17：读取；类型 18：写入；类型 21：故障/警告反馈。
- RS00 类型 1/2 的速度编码量程 **±33 rad/s**，力矩 **±14 N·m**。
- RS10P 类型 1/2 的速度编码量程 **±13 rad/s**，力矩 **±42 N·m**。协议编码量程不等于额定或允许持续工作力矩。
- 两者类型 1/2 位置编码均为 **±12.57 rad**，Kp 为 0–500，Kd 为 0–5。类型 1/2 的 uint16 为大端，参数索引/参数原始值使用小端。
- `0x7019 mechPos` 是输出轴累计位置，`0x701B mechVel` 是输出轴速度。**这些物理值不再除以 25**。类型 2 的有限量程位置与累计位置不同，不能用其代替长行程多圈累计角。
- API 的 position / velocity / torque 分别为输出轴 **rad / rad/s / N·m**；具体机械零点与正方向还须逐关节标定。

MIT 速度 ±1 rad/s，Kp 0–5，Kd 0–1。前馈、估算和反馈力矩按型号检查，C07 的 RS00 为 5 Nm，RS10P 为 14 Nm（堵转额定 9.5 Nm）。速度及 CSP 模式分别按型号设置 4.7 A 和 5.3 A 电流上限。上位机还按各轴配置约束指令。详见 [C07 分型号上限](Robot14_Tuning.md#c07-分型号上限)。

**这些只是调试软件防护，不是经过认证的力矩、速度、行程或电流硬限制。** MIT 阻抗控制中，“目标速度小”并不保证实际速度小。估算值、传感器误差、通信延迟、机械负载及编码量化仍影响实际输出。没有关节机械行程数据，当前不应驱动完整装配机构。零 Kp/Kd 的近零力矩命令也不能支撑重力负载。

## 4. 分层结构与所有权

参考 `new_dog2.4_6014` 的应用/模块/通信/外设/系统分层，但不复制其自动使能行为；将 `Periphal` 规范为 `Peripheral`：

```text
App/robot/
  System/robot_config.h          总线、主机与时间参数
  Peripheral/rs_motor.[ch]       RS00/RS10P 无状态编解码 + 拓扑
  Modules/motor_network.[ch]     14 独立节点、使能握手、安全状态机
  Communicate/robot_can.[ch]     三路 HAL 收发、独立 RX 环、TX 截止时间
  Communicate/robot_link.[ch]    二进制会话/压缩批量命令/节点遥测
  Communicate/robot_uart.[ch]    中断RX、时间戳、低优先TX、错误隔离
  Communicate/host_uart.[ch]     上位机 USART1 DMA 接收与发送
  Communicate/pico_mcu.[ch]      pico_py.mcu 指令解码、电机与双设备反馈编码
  Application/robot_app.[ch]     单一 CAN owner、命令队列、双设备融合、快照
  Application/host_comm.c        HostComm 接收指令、投递整批目标、周期发送反馈
  robot14.cmake                 本镜像及 FreeRTOS 构建源列表
```

- CAN IRQ 只接收、验证基本帧格式、写入所属总线的环形缓冲；不解析浮点、不打印、不调用 RTOS。
- 高优先级 `RobotComm` 任务独占 CAN 发送、电机状态机和双设备轮询。其他任务只通过 API 投递请求，**不要直接操作 hfdcan 或 MotorNetwork 全局状态**。
- 每路 RX 环 64 槽、有效容量 63；三路各自计数。命令队列 32 项，任务每轮最多处理 32 请求及每路 63 接收帧。
- 无无限软件 TX 队列；跟踪硬件 3 个 TX 槽，pending 超过 20 ms 请求撤销。统计 `tx_submitted` 仅表示 HAL 接受入队，**不等于已经获得总线 ACK**。
- 每个电机总线每轮最多提交一帧，节点轮转。控制目标周期 10 ms/节点（100 Hz），通信任务约每 1 ms 服务；这是调试初始调度，不是硬件验证过的硬实时承诺。
- CAN1 仍为原双设备交替读取：上电宽限 3 s、请求间隔 200 ms、应答超时 700 ms、每项最多 2 次、数据 10 s 过期。不加载单设备测试应用，也不写电源板控制参数。

## 5. 时钟 / CubeMX / FreeRTOS

生产配置文件：`firmware/PICO_CAN/PICO_CAN.ioc`。

- HSI16 → PLLM=4、PLLN=80、PLLR=2 → SYSCLK/HCLK **160 MHz**。
- Range1 **BOOST**，FLASH latency **4**。
- APB1 /2 = **80 MHz**，APB2 /1 = **160 MHz**；FDCAN kernel 选择 PCLK1=80 MHz。
- CAN1：prescaler=10；CAN2/3：prescaler=5；均 SJW=2、BS1=13、BS2=2，16 TQ/bit，采样点 87.5%。
- 三路普通模式、自动重传；电机扩展过滤到主机 `0xFD`，再由软件核对总线/电机 ID/类型。CAN1 标准过滤 0x100–0x105、扩展过滤电源 ID 0xAA。
- CMSIS-RTOS V2 + FreeRTOS **10.3.1**、GCC ARM_CM4F port，heap_4、堆 **16384 B**，静态/动态分配均开启。
- SysTick：RTOS，**1 kHz**；TIM6：独立 HAL 1 ms 时基。不要再给其他功能占用 TIM6 或重复定义这些中断。
- NVIC：CAN1/2/3 IT0 **5**，TIM6 **5**，SysTick/PendSV **15**，分组 4；最大 RTOS syscall 中断优先级 5。
- 共有 **3 个应用任务**。`RobotComm` 使用 High(40)、栈 4096 B，独占三路 CAN 和状态机。`HostComm` 使用 AboveNormal(32)、栈 2560 B，负责 USART1 数据收发。`Telemetry` 使用 Normal(24)、栈 2048 B，负责 LPUART1 工作台发送。CubeMX 中的栈深度依次为 1024、640、512 words。
- USART1 配置为异步 921600、8N1、无流控。DMA1 Channel1 循环接收，Channel2 普通模式发送，USART1 和两个 DMA 中断的优先级均为 5。
- 栈溢出检查模式 2、malloc 失败 hook；错误进入 `Error_Handler`，并不保证此时软件还能发送停机帧。

三个版本均为 160 MHz，只有两种整机版使用 FreeRTOS 和 CAN。

### CubeMX 核验与再生成注意

已用本机 CubeMX **6.18.1** 在临时 `.ioc` 上执行加载/保存核验，读回后关键参数保持一致。**这是配置读写验证，不是完整“重新生成源码后仍通过编译”的验证。** 本机缺少完整 G4 firmware package；当前仓库自带最小 HAL，不依赖下载也能构建 Robot14。

TIM6 采用 `Core/Src/stm32g4xx_hal_timebase_tim.c` 的小型 CMSIS 寄存器实现，避免额外引入缺失的 HAL_TIM 驱动。不要将 CubeMX 新生成的 HAL_TIM 版 timebase/IRQ 与当前实现同时编译。

当前 Core 文件保留了整机版和 RcBench 的条件分支，部分不在 CubeMX USER CODE 区。再生成请使用单独临时目录（并先保存当前修改），比较 `main.c`、`fdcan.c`、`usart.c`、`dma.c`、`stm32g4xx_it.c`、`freertos.c`、`FreeRTOSConfig.h`、HAL timebase 与 CMake 源列表，保留镜像分支与 DMA 先于 USART1 的初始化顺序，再运行回归。

## 6. 使能、命令及停机接口

包含 `Application/robot_app.h`。以下 API 供正常 RTOS **任务上下文**使用；不从 ISR 调用，不从调试器绕过 API 写内部状态。

- `Robot_GetSnapshot(&s)`：复制一致性快照，启动完成前返回 false。快照约 20 ms 发布一次。
- `Robot_RequestEnable(id)` 向 RobotComm 投递请求，返回 true **仅代表入队成功**。按[当前模式的条件](#阻尼切换条件)检查通过后，执行停机确认 → 写/读回 MIT 模式 0 → 写/读回通信看门狗 → 近零力矩命令 → 使能 → 等待运行态反馈。任一超时或不匹配会联动停机。
- `Robot_SetCommand(id,&command)`：只在该电机 ACTIVE 后投递有效目标；所有活动电机都须持续刷新。输入校验失败/队列满返回 false；状态不允许会在 owner 中拒绝，查看 `command_rejected` 和节点 phase。
- `Robot_RequestStop()`：高优先处理的全局锁存停机请求，不经普通命令队列排队。**本轮运行不提供软件解除锁存**，排除问题并按安全步骤复位后重新准备。

`RsCommand` 字段：`position, velocity, torque, kp, kd`。示意（并非自动运行的示例程序）：

```c
/* 仅在人工允许、机构支撑、已完成使能且快照为 MOTOR_ACTIVE 时执行；
   若用于保持/加载，需要明确的关节零点、限位和上层控制设计。 */
RsCommand c = {.position=0, .velocity=0, .torque=0, .kp=0, .kd=0};
bool queued = Robot_SetCommand(1, &c);
/* 每 10–20 ms 刷新每个 ACTIVE 节点；queued 不代表已执行。 */
```

- **总线按“是否真正接入”判定**：CAN2/3 只有在成功发出过一帧（收到 ACK）或收到过帧之后才算已接入。从未接入的空载总线（例如只接 CAN2、CAN3 空着）会继续低频探测，其发送超时只累计到统计里，**不会触发全局锁存停机**，另一条总线可独立轮询；空载总线上后续接入电机时，收到 ACK 后会自动转为正常轮询，无需复位。
- 已接入的总线一旦出现 bus-off、接入之后新增的发送过期、RX 环/FIFO 丢帧，仍触发全局锁存停机；活动电机命令年龄 >100 ms 或类型 2 反馈年龄 >100 ms、任一电机故障、握手超过 300 ms 同样触发。接入前已发生的历史超时不会追溯触发。
- 该判定只放宽“从未有节点应答”的空载总线；能进入 ACTIVE 的电机必须先有新鲜反馈，因此不会出现“已使能电机在没有总线的通道上失控”的情况。真正的总线故障仍需按原有流程处理。
- 故障时先撤销两个电机总线的旧硬件 TX 请求，再轮转发停机；每台约 50 ms 重试，收到发送停机之后的复位态反馈才清该台 `stop_pending` 位。
- 电机 `0x7028 canTimeout` 写入 **4000（200 ms）**并读回确认后才能使能，作为断线/MCU 失控的第二道防护；具体固件的超时动作必须上板确认。
- **总线断路时停机帧也可能发不到**；总线停机、MCU 复位/卡死、看门狗设定与电源切断均须在支撑/低功率条件下验证。软件停机不能代替硬件急停。
- 默认只读启动不会主动停掉在本控制器启动前就已运行的外部电机。接线/烧录前应先解除负载并安全断电，不能依赖软件启动状态保证实物失能。

## 7. 构建与调试

三种固件的 Debug 和 Release 预设、构建目录和软件回归命令见[工程首页](../README.md)。

当前观测入口：

- LPUART1 / PA2 TX、PA3 RX，115200，改为 Robot14 专用二进制会话；连接默认只读，只有显式使能后才允许目标续约。不得用旧ASCII采集器解析本镜像。
- SWD 调试中看 `robot_app.c` 的 `snapshot`：`network.motors[0..13]`（下标=id−1）、各节点 phase/反馈/fault_word、`can[0..2]`、`devices.bms/power`、拒绝与任务超期计数。
- 断点会冻结通信并触发电机超时，**有负载运转时不要随意打断点**；先停机或采用非阻塞采集。

实物验收仍需核对 CAN3、BMS 应答、关节方向与限位、温升及电源联锁。软件回归无法代替台架验收。
