"""Native launcher for the physical MCU to Linux serial experiment."""
from tkinter import scrolledtext, ttk
import webbrowser

REFERENCE = "https://github.com/pico-humanoid/pico-packages/tree/main/pico_tools/virtual_mcu"
SDK_READ = "python3 pico_py/examples/read_mcu.py /dev/ttyACM0 --baudrate 115200"
SDK_WRITE = """python3 - <<'PY'
from pico_py.mcu import Mcu, MitCommand

with Mcu("/dev/ttyACM0", 115200) as mcu:
    print("before:", mcu.read_data().motor[0].position)
    mcu.write_commands({0: MitCommand(k_p=1.0, k_d=0.1, q_r=0.5, dq_r=0.0,
                                     tau_ff=0.0, valid=True)})
    for _ in range(20):
        print("position:", mcu.read_data().motor[0].position)
PY"""
ROS_START = ("ros2 run pico_ros2 mcu_driver --ros-args "
             "-p port:=/dev/ttyACM0 -p baudrate:=115200 -p enable_mit_commands:=true")
ROS_WRITE = (
    "ros2 topic pub --once --qos-reliability best_effort "
    "/mit_commands pico_interfaces/msg/MitCommands "
    "'{commands: [{motor_id: 0, valid: true, k_p: 1.0, k_d: 0.1, "
    "q_r: 0.5, dq_r: 0.0, tau_ff: 0.0}]}'"
)
GUIDE = f"""1. 通过 NUCLEO-G474RE 的 ST-LINK USB 插口烧录。本固件使用真实 UART，但设备数据由固件模拟。每 50 ms 上报一次 279 字节 PICO 遥测，包含 32 个模拟槽位、电池、电源板和遥控器。收到有效 MIT 指令后，对应槽位的模拟位置逐步接近目标。

2. 可先用本机串口点「双向验证」。程序读取首帧，发送两个位置目标，并检查对应槽位的回传位置。然后用普通 Ubuntu 电脑或 Jetson 作为 Linux 上位机，将开发板的 ST-LINK USB 接到这台机器。用 ls -l /dev/serial/by-id/ 查实际设备路径，并替换以下命令中的 /dev/ttyACM0。真实串口一次只打开一个程序。若 Ubuntu 报 Permission denied，检查串口所属组以及当前用户权限。

3. 在 Ubuntu 或 Jetson 上进入 pico-packages 仓库根目录，确认 SDK 已安装。先运行上行示例，再用第二段脚本在同一个打开的串口中写入和读取。

{SDK_READ}

{SDK_WRITE}

4. 或者使用 ROS 2。先退出 SDK，再加载 ROS 2 工作区并启动节点。只用控制台验证串口时无需 ROS 2。

{ROS_START}

收到首帧后，在另一个终端执行：

ros2 topic echo /joint_states --once
ros2 topic echo /battery_state --once
{ROS_WRITE}
ros2 topic echo /joint_states

使用与固件一致的默认量程。检查槽位 0 对应的关节位置逐步到达约 0.5 rad。电池约 48 V、80%。供电板、遥控器和电机反馈全部为模拟值。开发板无需连接 CAN 收发器或电机。"""


def show_mcu_sim(root, start):
    import lab_style as lab
    lab.header(root, "实体 MCU 替代虚拟 MCU", "上位机联调  /  USB")
    window = ttk.Frame(root, padding=14)
    ttk.Label(window, text="ST-LINK USB · 115200 8N1 · Ubuntu / Jetson",style="Info.Lab.TLabel").pack(fill="x", pady=(0, 10))
    buttons = ttk.Frame(window)
    buttons.pack(anchor="w")
    for label, kind in (("编译固件", "build"), ("烧录固件", "flash"), ("双向验证", "mcu_sim")):
        button = ttk.Button(buttons, text=label, command=lambda key=kind: start(key))
        button.pack(side="left", padx=(0, 7))
    ttk.Button(buttons, text="虚拟 MCU 原实验", command=lambda: webbrowser.open(REFERENCE)).pack(side="left")
    details = scrolledtext.ScrolledText(window, wrap="word", height=20, padx=8, pady=6)
    details.pack(fill="both", expand=True, pady=(9, 0))
    details.insert("1.0", GUIDE)
    details.configure(state="disabled")
    details.configure(font=(lab.FONT,-15), bg="white",fg=lab.INK,relief="flat",spacing3=4,padx=16,pady=12)
    lab.finish(window,lead=(button,))
    return window
