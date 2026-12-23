"""Start an independent subscriber so rendering never blocks the serial heartbeat."""
from pathlib import Path
import subprocess
from tkinter import messagebox


def start_monitor(parent, prefix):
    here = Path(__file__).resolve().parent
    log = here.parents[1] / 'logs' / 'ros_monitor.log'
    log.parent.mkdir(exist_ok=True)
    try:
        with log.open('a', encoding='utf-8') as out:
            process = subprocess.Popen(['bash', str(here/'start.sh'), 'monitor', prefix],
                                       stdout=out, stderr=out)
    except OSError as exc:
        messagebox.showerror('ROS 2 通信窗口', str(exc), parent=parent)
        return

    def check():
        if process.poll() is None:
            parent.after(1500, check)
        elif process.returncode:
            messagebox.showerror('ROS 2 通信窗口', log.read_text(errors='replace')[-450:], parent=parent)

    parent.after(1500, check)
    return process
