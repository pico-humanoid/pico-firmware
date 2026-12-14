"""Local, cross-platform STM32 tools. No shell commands are supplied by the UI."""
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
WINDOWS = os.name == "nt"

def bundle_roots():
    candidates = [
        str(Path(os.environ["PICO_TOOLS_ROOT"]) / "stm32cube/bundles") if os.environ.get("PICO_TOOLS_ROOT") else "",
        os.environ.get("CUBE_BUNDLE_PATH", ""),
        str(ROOT.parent / "tools/stm32cube/bundles"),
        str(Path(os.environ.get("LOCALAPPDATA", "")) / "stm32cube/bundles") if WINDOWS else "",
        str(Path.home() / ".local/share/pico-stm32-native/bundles"),
        str(Path.home() / ".local/share/stm32cube/bundles"),
        str(ROOT.parents[1] / "STM32Tools/ubuntu/stm32cube/bundles"),
    ]
    return [Path(p) for p in candidates if p and Path(p).is_dir()]


def tool(name):
    mapping = {
        "cmake": ("cmake", "cmake"),
        "ninja": ("ninja", "ninja"),
        "gcc": ("gnu-tools-for-stm32", "arm-none-eabi-gcc"),
        "programmer": ("programmer", "STM32_Programmer_CLI"),
        "gdb": ("gnu-gdb-for-stm32", "arm-none-eabi-gdb"),
        "openocd": ("openocd", "openocd"),
        "stlink-server": ("stlink-gdbserver", "ST-LINK_gdbserver"),
    }
    folder, binary = mapping[name]
    executable = binary + (".exe" if WINDOWS else "")
    for root in bundle_roots():
        for path in sorted(root.glob(folder + "/*/bin/" + executable), reverse=True):
            if path.is_file() and (WINDOWS or os.access(path, os.X_OK)):
                return str(path)
    portable = Path(os.environ.get("PICO_TOOLS_ROOT", str(ROOT.parent / "tools"))) / "bin" / executable
    if portable.is_file() and (WINDOWS or os.access(portable, os.X_OK)):return str(portable)
    return shutil.which(executable)


def environment():
    env = os.environ.copy()
    if getattr(sys, "frozen", False) and not WINDOWS:
        env["LD_LIBRARY_PATH"] = env.get("LD_LIBRARY_PATH_ORIG", "")
    portable = Path(env.get("PICO_TOOLS_ROOT", str(ROOT.parent / "tools")))
    bins = [str(portable / "bin")] if (portable / "bin").is_dir() else []
    bins += [str(Path(p).parent) for key in ("gcc", "ninja", "cmake", "programmer", "openocd") if (p := tool(key))]
    roots = bundle_roots()
    if roots:
        env.setdefault("CUBE_BUNDLE_PATH", str(roots[0]))
    if (portable / "stm32cube/packs").is_dir():
        env.setdefault("CMSIS_PACK_ROOT", str(portable / "stm32cube/packs"))
    env["PATH"] = os.pathsep.join(bins + [env.get("PATH", "")])
    env["PYTHONUNBUFFERED"] = "1"
    env["PYTHONIOENCODING"] = "utf-8"
    if not WINDOWS:
        candidates = [Path(os.environ.get("PICO_TOOLS_ROOT", "/nonexistent")) / "lib",
                      ROOT.parents[1] / "STM32Tools/ubuntu/lib"]
        libs = [str(p) for p in candidates if p.is_dir()]
        env["LD_LIBRARY_PATH"] = ":".join(libs + [env.get("LD_LIBRARY_PATH", "")])
    return env


def openocd_command(serial_number, image=None):
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,80}",str(serial_number)):raise ValueError("ST-LINK序列号格式不正确。")
    binary=tool("openocd")
    if not binary:raise ValueError("未找到STM32CubeProgrammer或OpenOCD。")
    args=[binary,"-c","gdb_port disabled; tcl_port disabled; telnet_port disabled"]
    scripts=Path(os.environ.get("PICO_TOOLS_ROOT",str(ROOT.parent/"tools")))/"openocd/share/openocd/scripts"
    if scripts.is_dir():args += ["-s",str(scripts)]
    args += ["-f","interface/stlink.cfg","-c","transport select hla_swd","-c","adapter serial "+str(serial_number),"-c","adapter speed 1000","-f","target/stm32g4x.cfg"]
    if image is None:args += ["-c","init; reset run; shutdown"]
    else:
        path=Path(image).resolve().as_posix()
        if any(c in path for c in '{}\n\r\\'):raise ValueError("OpenOCD固件路径不能包含大括号、反斜杠或换行。")
        args += ["-c","program {"+path+"} verify reset exit"]
    return args

def reset_command(serial_number):
    programmer=tool("programmer")
    if programmer:return [programmer,'-c','port=SWD','sn='+serial_number,'mode=HOTPLUG','-rst']
    if WINDOWS:raise ValueError("未找到STM32CubeProgrammer。")
    return openocd_command(serial_number)

def stlink_serials():
    from serial.tools.list_ports import comports
    supported={0x3744,0x3748,0x374B,0x374D,0x374E,0x374F,0x3752,0x3753,0x3754}
    return sorted({p.serial_number for p in comports() if p.vid==0x0483 and p.pid in supported and p.serial_number})
