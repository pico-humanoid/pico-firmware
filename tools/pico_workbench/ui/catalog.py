"""Editable experiment definitions and record annotations, kept apart from raw evidence."""
from datetime import datetime
import json
import os
from pathlib import Path
import re
import threading
import uuid
from runtime_paths import project_root

ROOT = project_root()
STATE = ROOT / "ui/state"
LOCK = threading.RLock()


def load(path, default):
    if not path.exists():
        return default
    return json.loads(path.read_text(encoding="utf-8"))


def write(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding="utf-8")
    os.replace(temporary, path)


def _all_builtins():
    items = [
        {"id": "Loopback", "name": "内部回环", "description": "当前 100 帧内部回环固件与完整性检查。",
         "base_mode": "Loopback", "project_dir": str(ROOT), "build_type": "Debug",
         "elf_name": "PICO_CAN.elf", "toolchain": "cmake/gcc-arm-none-eabi.cmake",
         "cmake_options": {}, "board_baud": 115200, "builtin": True},
        {"id": "External", "name": "外部双向收发 · CAN3", "description": "CAN3 / PA15-TX / PA8-RX（AF11）/ 1Mbps / 扩展帧；灵足USB-CAN AT协议，PC发0x321、开发板发0x123，各100帧。使用06按钮打开双向测试窗口，统一采集两侧日志。",
         "base_mode": "External", "project_dir": str(ROOT / "projects/pico-firmware/firmware/PICO_CAN"), "build_type": "Debug",
         "elf_name": "PICO_CAN.elf", "toolchain": "cmake/gcc-arm-none-eabi.cmake",
         "cmake_options": {"PICO_APP": "Can3Bench"}, "board_baud": 115200, "capture_seconds": 25, "builtin": True},
    ]
    device_root = ROOT / "projects/pico-firmware/firmware/PICO_CAN"
    zjy = ROOT / "projects/pico-firmware-zjy/firmware/PICO_CAN"
    if (zjy / "App/rc_bench.c").is_file():
        for ident, name, description, options in (
            ("RcBench", "CH5 遥控台架 · RcBench · 无电机",
             "PA0 接 CH5，先保持 0 档。关闭 CAN，模拟单成员。采集 RC_TEST 文本，115200 8N1。",
             {"PICO_APP": "RcBench"}),
            ("Robot14-Debug", "Robot14-Debug · 全部 14 台",
             "ID 1–7 接 CAN2，8–14 接 CAN3。CAN1 接电源和 BMS。采集入口打开 Robot14 调参窗口。",
             {"PICO_APP": "Robot14", "PICO_ROBOT_MEMBER_MASK": "0x3FFF"}),
        ):
            items.append({"id": ident, "name": name, "description": description,
                          "base_mode": "Custom", "project_dir": str(zjy), "build_type": "Debug",
                          "elf_name": "PICO_CAN.elf", "toolchain": "cmake/gcc-arm-none-eabi.cmake",
                          "cmake_options": dict(options, PICO_RC_CH5_PIN="PA0"),
                          "board_baud": 115200, "builtin": True})
            if ident == 'Robot14-Debug':
                items.append(dict(items[-1], id='Robot14-Release', name=name.replace('Debug','Release'), build_type='Release'))
            else:
                items.append(dict(items[-1], id=ident+'-Release', name=name+' · Release', build_type='Release'))
    if (device_root / "App/mcu_sim.c").is_file():
        items.append({
            "id": "McuSim", "name": "实体 MCU 替代虚拟 MCU · Linux 联调",
            "description": "ST-LINK USB 115200 8N1。上报 32 个模拟关节并接收 MIT 指令，不使用 CAN。",
            "base_mode": "Custom", "project_dir": str(device_root), "build_type": "Debug",
            "elf_name": "PICO_CAN.elf", "toolchain": "cmake/gcc-arm-none-eabi.cmake",
            "cmake_options": {"PICO_APP": "McuSim"}, "board_baud": 115200, "builtin": True,
        })
    if (device_root / "App/uart279_bench.c").is_file():
        items.append({
            "id": "Uart279", "name": "UART 279 字节收发测试",
            "description": "ST-LINK 虚拟串口，115200 8N1。开发板每 50 ms 发送 293 字节 TinyFrame。",
            "base_mode": "Custom", "project_dir": str(device_root), "build_type": "Debug",
            "elf_name": "PICO_CAN.elf", "toolchain": "cmake/gcc-arm-none-eabi.cmake",
            "cmake_options": {"PICO_APP": "Uart279"}, "board_baud": 115200, "builtin": True,
        })
    if (device_root / "App/mf7/mf7_app.c").is_file():
        items.append({
            "id": "MotorFsm7", "name": "七电机实机状态机 · MF7 · CAN2",
            "description": "原 MF7 文本协议，CAN2 单总线。使用七电机实机状态机窗口，保留原 Kd 调节和手动启用。",
            "base_mode": "Custom", "project_dir": str(device_root), "build_type": "Release",
            "elf_name": "PICO_CAN.elf", "toolchain": "cmake/gcc-arm-none-eabi.cmake",
            "cmake_options": {"PICO_APP": "MotorFsm7"}, "board_baud": 115200, "builtin": True,
        })
    if (device_root / "App/board_fsm_app.c").is_file():
        items.append({
            "id": "BoardFsm", "name": "状态机单板验证",
            "description": "支持串口或 CH5 遥控切换状态机。可选接收机 PWM 接 PA0，电机反馈为模拟值。",
            "base_mode": "Custom", "project_dir": str(device_root), "build_type": "Debug",
            "elf_name": "PICO_CAN.elf", "toolchain": "cmake/gcc-arm-none-eabi.cmake",
            "cmake_options": {"PICO_APP": "BoardFsm"}, "board_baud": 115200, "builtin": True,
        })
    if (device_root / "CMakeLists.txt").is_file():
        for ident, name, app, rate, dlc in [
            ("BMS-Read-500K", "电池 BMS 只读 · CAN3 · 500K", "BMS", 500000, 8),
            ("Power-Read-1M", "电源板只读 · CAN3 · 1M", "Power", 1000000, 8),
            ("Power-Read-500K", "电源板只读 · CAN3 · 500K", "Power", 500000, 8),
            ("Dual-Read-500K", "BMS + 电源板 · CAN3 · 500K", "Dual", 500000, 0),
        ]:
            items.append({"id": ident, "name": name, "description": "本地 CAN3 只读固件；PA15/TX、PA8/RX（AF11），底板 CN5/CN6；完整采集后另行验收，不使用旧 100 帧判据。",
                          "base_mode": "Device", "project_dir": str(device_root), "build_type": "Debug",
                          "elf_name": "PICO_CAN.elf", "toolchain": "cmake/gcc-arm-none-eabi.cmake",
                          "cmake_options": {"PICO_APP": app, "PICO_DEVICE_BITRATE": rate,
                              "PICO_POWER_ID": "0xAA", "PICO_BMS_RTR_DLC": dlc,
                              "PICO_BMS_CRC_ENDIAN": "BIG", "PICO_POWER_STATUS_ENDIAN": "BIG"},
                          "board_baud": 115200, "capture_seconds": 80, "builtin": True})
        for ident, name, count, first, second, model in [
            ("RS10P-Read-1M", "RS-10P 单机只读 · CAN1 · 1M", 1, "1", "2", "RS10P"),
            ("RS00-Read-1M", "RS-00 单机只读 · CAN1 · 1M", 1, "2", "1", "RS00"),
            ("Motors-Read-1M", "RS-10P + RS-00 双电机 · CAN1 · 1M", 2, "1", "2", "RS10P"),
        ]:
            items.append({"id": ident, "name": name,
                "description": "只读位置、速度、电流和母线电压。CAN1：PA12-TX / PA11-RX；电机 ID=" + first + (" / " + second if count == 2 else "") + "，主机 ID=0xFD。采集串口打开后按 RESET。",
                "base_mode": "Device", "project_dir": str(device_root), "build_type": "Debug",
                "elf_name": "PICO_CAN.elf", "toolchain": "cmake/gcc-arm-none-eabi.cmake",
                "cmake_options": {"PICO_APP": "Motor", "PICO_DEVICE_BITRATE": 1000000, "PICO_MOTOR_CAN_CHANNEL": 1,
                    "PICO_MOTOR_COUNT": count, "PICO_MOTOR1_ID": first, "PICO_MOTOR2_ID": second,
                    "PICO_MOTOR_HOST_ID": "0xFD", "PICO_MOTOR1_MODEL": model, "PICO_MOTOR2_MODEL": "RS00"},
                "board_baud": 115200, "capture_seconds": 80, "builtin": True})
        for ident,name,motor_id,model in [('RS00-Enable-CAN1','RS-00 单机使能 · ID2 · CAN1',2,'RS00'),
                                          ('RS10P-Enable-CAN1','RS-10P 单机使能 · ID1 · CAN1',1,'RS10P')]:
            items.append({'id':ident,'name':name,'description':'CAN1 / 1Mbps；单台电机零电流使能实验。由专用窗口触发，最多3秒自动停机，丢失电脑心跳或反馈异常时请求停机。',
                'base_mode':'Custom','project_dir':str(device_root),'build_type':'Debug','elf_name':'PICO_CAN.elf',
                'toolchain':'cmake/gcc-arm-none-eabi.cmake','cmake_options':{'PICO_APP':'MotorEnable','PICO_ENABLE_MOTOR_ID':motor_id,'PICO_ENABLE_MODEL':model},
                'board_baud':115200,'capture_seconds':80,'builtin':True})
        for model,motor_id in [('RS00',2),('RS10P',1)]:
            items.append({'id':model+'-Speed-CAN1','name':f'{model} 单机低速转动 · ID{motor_id} · CAN1',
                'description':'单机空载低速实验：0.3rad/s（约2.9rpm），限流0.5A，加速度0.5rad/s²，最长3秒。必须手动开始；以实际速度、位置和停机反馈验收。',
                'base_mode':'Custom','project_dir':str(device_root),'build_type':'Debug','elf_name':'PICO_CAN.elf',
                'toolchain':'cmake/gcc-arm-none-eabi.cmake','cmake_options':{'PICO_APP':'MotorSpeed','PICO_ENABLE_MOTOR_ID':motor_id,'PICO_ENABLE_MODEL':model},
                'board_baud':115200,'capture_seconds':80,'builtin':True})
        items.append({'id':'RS10P-Speed-0700mA','name':'RS10P 起转电流测试 · ID1 · 0.7A',
            'description':'单机空载，限流0.7A，实测Iq超过0.8A请求停机；0.3rad/s、0.5rad/s²、最长3秒。手动开始；位置反馈突跳中止，不改零位/增益或保存。',
            'base_mode':'Custom','project_dir':str(device_root),'build_type':'Debug','elf_name':'PICO_CAN.elf',
            'toolchain':'cmake/gcc-arm-none-eabi.cmake','cmake_options':{'PICO_APP':'MotorSpeed','PICO_ENABLE_MOTOR_ID':1,'PICO_ENABLE_MODEL':'RS10P','PICO_SPEED_LIMIT_MA':700},
            'board_baud':115200,'capture_seconds':80,'builtin':True})
        items.append({'id':'Motors-Speed-CAN1','name':'双电机低速联调 · 10P ID1 + 00 ID2 · CAN1',
            'description':'CAN1 / 1Mbps；两台空载，每台0.3rad/s、限流0.5A、加速度0.5rad/s²。两台参数复核完成才转动；任一台异常请求两台停机，最长使能3秒。此实验不验证机械同步。',
            'base_mode':'Custom','project_dir':str(device_root),'build_type':'Debug','elf_name':'PICO_CAN.elf',
            'toolchain':'cmake/gcc-arm-none-eabi.cmake','cmake_options':{'PICO_APP':'MotorDualSpeed'},
            'board_baud':115200,'capture_seconds':80,'builtin':True})
        for target in (1,2):
            items.append({'id':f'Motors-Fault-ID{target}','name':f'双机反馈超时验证 · 屏蔽ID{target}运行反馈',
                'description':'CAN1 / 1Mbps；低速动作确认后，软件屏蔽正常运行反馈，验证500ms超时与两台停机。保留故障及停机反馈，最长3秒。',
                'base_mode':'Custom','project_dir':str(device_root),'build_type':'Debug','elf_name':'PICO_CAN.elf',
                'toolchain':'cmake/gcc-arm-none-eabi.cmake','cmake_options':{'PICO_APP':'MotorDualFault','PICO_FAULT_TARGET':target},
                'board_baud':115200,'capture_seconds':80,'builtin':True})
        for model,motor_id in [('RS10P',1),('RS00',2)]:
            items.append({'id':model+'-Position-Cycles','name':f'{model} 连续位置往返 · ID{motor_id} · ±5°×10轮',
                'description':'单台CAN1/1Mbps；实测位置为起点，+5°→起点→-5°→起点，10轮，限速0.2rad/s、限流0.5A，到位保持0.5秒。总超时90秒，丢失心跳/反馈/采样500ms停机。',
                'base_mode':'Custom','project_dir':str(device_root),'build_type':'Debug','elf_name':'PICO_CAN.elf',
                'toolchain':'cmake/gcc-arm-none-eabi.cmake','cmake_options':{'PICO_APP':'MotorPosition','PICO_ENABLE_MOTOR_ID':motor_id,'PICO_ENABLE_MODEL':model},
                'board_baud':115200,'capture_seconds':100,'builtin':True})
        items.append({'id':'Motors-Independent-Position','name':'双电机独立位置轨迹 · 10P ID1 + 00 ID2',
            'description':'CAN1/1Mbps；10P±5°停留500ms，00先-3°后+3°停留800ms，各10轮。每台限速0.2rad/s、限流0.5A；任一异常请求两台停机。',
            'base_mode':'Custom','project_dir':str(device_root),'build_type':'Debug','elf_name':'PICO_CAN.elf','toolchain':'cmake/gcc-arm-none-eabi.cmake',
            'cmake_options':{'PICO_APP':'MotorDualPosition'},'board_baud':115200,'capture_seconds':100,'builtin':True})
        items.append({'id':'Motors-Sync-Position','name':'双电机共同时间轴平滑轨迹 · 5轮',
            'description':'CAN1/1Mbps；10P±5°、00反向±3°，每段2秒、8秒一轮，共5轮。MCU每50ms更新五次平滑目标，显示跟踪误差；限速0.2rad/s、限流0.5A，任一异常请求两台停机。',
            'base_mode':'Custom','project_dir':str(device_root),'build_type':'Debug','elf_name':'PICO_CAN.elf','toolchain':'cmake/gcc-arm-none-eabi.cmake',
            'cmake_options':{'PICO_APP':'MotorSyncPosition'},'board_baud':115200,'capture_seconds':100,'builtin':True})
    for model, motor_id in [('RS10P',1),('RS00',2)]:
        items.append({'id':model+'-Tuning','name':f'{model} 交互跟踪示波器 · ID{motor_id}',
            'description':'两种模式：位置±30°/限速0.01–0.3rad/s/1–300秒；独立速度±0.3rad/s/1–60秒，限流0.5A。手动开始，真实反馈波形，500ms心跳/采样保护，切换模式须停机复位。',
            'base_mode':'Custom','project_dir':str(device_root),'build_type':'Debug','elf_name':'PICO_CAN.elf','toolchain':'cmake/gcc-arm-none-eabi.cmake',
            'cmake_options':{'PICO_APP':'MotorTuning','PICO_TUNE_MOTOR_ID':motor_id,'PICO_TUNE_MODEL':model},'board_baud':115200,'builtin':True})
    items.append({'id':'Motors-Tuning','name':'双电机交互跟踪 · 10P ID1 + 00 ID2',
        'description':'双机同模式、独立目标及波形；位置1–300秒、速度1–60秒，限流各0.5A。两台准备完成再使能，任一异常联动停机。',
        'base_mode':'Custom','project_dir':str(device_root),'build_type':'Debug','elf_name':'PICO_CAN.elf','toolchain':'cmake/gcc-arm-none-eabi.cmake',
        'cmake_options':{'PICO_APP':'MotorTuning','PICO_TUNE_COUNT':2,'PICO_TUNE_MOTOR_ID':1,'PICO_TUNE_MODEL':'RS10P'},'board_baud':115200,'builtin':True})
    # Archived diagnostic records still refer to these IDs. Keep them out of the UI.
    for model, motor_id in (("RS10P", 1), ("RS00", 2)):
        items.append({"id": model + "-Position-Diag", "name": model + " 停机位置诊断（历史配置）",
                      "base_mode": "Custom", "project_dir": str(device_root), "build_type": "Debug",
                      "elf_name": "PICO_CAN.elf", "toolchain": "cmake/gcc-arm-none-eabi.cmake",
                      "cmake_options": {"PICO_APP": "MotorPositionDiag",
                                        "PICO_DIAG_MOTOR_ID": motor_id, "PICO_DIAG_MODEL": model},
                      "board_baud": 115200, "builtin": True})
    return items


RETIRED = {'RS10P-Position-Diag','RS00-Position-Diag','RS00-Enable-CAN1','RS10P-Enable-CAN1','RS10P-Speed-0700mA'}

def builtins():
    return [p for p in _all_builtins() if p['id'] not in RETIRED]

def profiles():
    with LOCK:
        return builtins() + [p for p in load(STATE / "profiles.json", []) if p.get("cmake_options", {}).get("PICO_APP") != "MotorPositionDiag"]


def robot_profile(mask, build_type):
    if type(mask) is not int or not 0 < mask <= 0x3fff or build_type not in ('Debug', 'Release'):
        raise ValueError("Robot14 清单或编译类型无效")
    return f"Robot14-{build_type}" + ("" if mask == 0x3fff else f"-M{mask:04X}")


def profile(ident):
    match = re.fullmatch(r"Robot14-(Debug|Release)-M([0-9A-F]{4})", ident or "")
    if match:
        build_type, bits = match.groups()
        mask = int(bits, 16)
        if robot_profile(mask, build_type) != ident:
            raise ValueError("请使用 Robot14 完整配置")
        item = profile("Robot14-" + build_type)
        ids = "、".join(str(i+1) for i in range(14) if mask & (1 << i))
        return dict(item, id=ident, name=f"{ident} · ID {ids}",
                    description=f"只对 ID {ids} 自检和控制。B 开关先置 0 档。",
                    cmake_options=dict(item["cmake_options"], PICO_ROBOT_MEMBER_MASK="0x"+bits))

    for item in profiles() + [p for p in _all_builtins() if p["id"] in RETIRED]:
        if item["id"] == ident:
            return dict(item)
    raise ValueError("找不到实验配置，请重新选择。")


def save_profile(value):
    with LOCK:
        ident = value.get("id") or "exp_" + uuid.uuid4().hex[:10]
        if ident in {p["id"] for p in builtins()}:
            raise ValueError("内置配置保留为基线。请复制后保存为自定义配置。")
        if not isinstance(ident, str) or not re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]{0,47}", ident):
            raise ValueError("配置标识格式不正确。")
        name = str(value.get("name", "")).strip()
        if not name or len(name) > 80:
            raise ValueError("请填写 1–80 字的实验名称。")
        base = value.get("base_mode", "Custom")
        if base not in ("Loopback", "External", "Custom", "Device"):
            raise ValueError("未知验收方式。")
        directory = Path(value.get("project_dir") or ROOT).expanduser()
        directory = (ROOT / directory).resolve() if not directory.is_absolute() else directory.resolve()
        if not (directory / "CMakeLists.txt").is_file():
            raise ValueError("项目目录中没有 CMakeLists.txt。请先用 CubeMX 建立 CMake 工程。")
        build_type = value.get("build_type", "Debug")
        if build_type not in ("Debug", "Release", "RelWithDebInfo", "MinSizeRel"):
            raise ValueError("不支持的构建类型。")
        elf_name = value.get("elf_name", "PICO_CAN.elf")
        if not isinstance(elf_name, str) or not re.fullmatch(r"[A-Za-z0-9_.-]+\.elf", elf_name):
            raise ValueError("固件名称应是构建目录中的 .elf 文件名。")
        options = value.get("cmake_options", {})
        if not isinstance(options, dict) or len(options) > 40:
            raise ValueError("CMake 参数应为 JSON 对象，最多 40 项。")
        if options.get("PICO_APP") == "MotorPositionDiag":
            raise ValueError("停机位置诊断已移除。")
        for key, val in options.items():
            if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", key) or not isinstance(val, (str, int, bool)):
                raise ValueError("CMake 参数名或值无效。")
            if key in ("CMAKE_HOME_DIRECTORY", "CMAKE_TOOLCHAIN_FILE", "CMAKE_MAKE_PROGRAM", "CMAKE_BUILD_TYPE"):
                raise ValueError("请用专门字段设置工程、工具链和构建类型。")
        baud = int(value.get("board_baud", 115200))
        if baud not in (9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600, 2000000):
            raise ValueError("不支持的日志串口波特率。")
        chain = str(value.get("toolchain", "")).strip()
        if chain and not (directory / chain).resolve().is_file():
            raise ValueError("所填工具链文件不存在。")
        seconds = int(value.get("capture_seconds", 80))
        if not 10 <= seconds <= 3600:
            raise ValueError("采集时长应为 10–3600 秒。")
        try:
            saved_directory = str(directory.relative_to(ROOT.resolve())).replace("\\", "/") or "."
        except ValueError:
            saved_directory = str(directory)
        item = {"id": ident, "name": name, "description": str(value.get("description", ""))[:2000],
                "base_mode": base, "project_dir": saved_directory, "build_type": build_type,
                "elf_name": elf_name, "toolchain": chain, "cmake_options": options,
                "board_baud": baud, "capture_seconds": seconds, "builtin": False}
        entries = load(STATE / "profiles.json", [])
        entries = [p for p in entries if p["id"] != ident] + [item]
        write(STATE / "profiles.json", entries)
        return item


def delete_profile(ident):
    if profile(ident)["builtin"]:
        raise ValueError("内置配置不能删除，可创建自己的实验配置。")
    with LOCK:
        write(STATE / "profiles.json", [p for p in profiles() if not p["builtin"] and p["id"] != ident])


def record_file(ident):
    if not isinstance(ident, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,80}", ident):
        raise ValueError("记录标识无效。")
    file = ROOT / "logs/ui_records" / (ident + ".json")
    if not file.is_file():
        raise ValueError("找不到此实验记录。")
    return file


def annotations():
    return load(STATE / "record_notes.json", {})


def annotate(value):
    ident = value.get("id")
    record_file(ident)
    with LOCK:
        notes = annotations()
        old = notes.get(ident, {})
        entry = dict(old)
        for key, maximum in (("title", 160), ("participants", 200), ("purpose", 3000),
                             ("hardware", 2000), ("notes", 12000)):
            if key in value:
                if not isinstance(value[key], str):
                    raise ValueError("记录内容应为文字。")
                entry[key] = value[key][:maximum]
        if "conclusion" in value:
            if value["conclusion"] not in ("pending", "pass", "fail", "incomplete"):
                raise ValueError("请选择有效的人工结论。")
            entry["conclusion"] = value["conclusion"]
        if "archived" in value:
            if not isinstance(value["archived"], bool):
                raise ValueError("归档状态无效。")
            entry["archived"] = value["archived"]
        entry["updated"] = datetime.now().isoformat(timespec="seconds")
        notes[ident] = entry
        write(STATE / "record_notes.json", notes)
        return entry


def new_record(value):
    item = profile(value.get("mode", "Loopback"))
    ident = datetime.now().strftime("%Y%m%d_%H%M%S_") + uuid.uuid4().hex[:6]
    original = {"id": ident, "kind": "manual", "mode": item["id"], "profile_name": item["name"],
                "status": "recorded", "phase": "人工实验记录", "started": datetime.now().isoformat(timespec="seconds"),
                "ended": None, "metrics": {}, "result": None, "files": [], "board_job": None}
    with LOCK:
        write(ROOT / "logs/ui_records" / (ident + ".json"), original)
        return {"id": ident, "annotation": annotate(dict(value, id=ident))}
