"""Reference for the indicator patterns, independent of the serial connection."""
import tkinter as tk
from tkinter import ttk

ROWS = [
    ("自检", "开始亮 100 ms", "常亮", "静音"),
    ("切换中 · 等待确认", "熄灭", "慢闪，每秒 2 次", "静音"),
    ("零力矩 · ZERO", "每组 1 闪", "熄灭", "进入时短鸣 1 声"),
    ("阻尼 · DAMP", "每组 2 闪", "熄灭", "进入时短鸣 2 声"),
    ("调试 · DEBUG", "每组 3 闪", "熄灭", "进入时短鸣 3 声"),
    ("故障锁定", "熄灭", "快闪，每秒 4 次", "每 2 秒双鸣"),
    ("MF7 · 等待手动启用", "常亮", "熄灭", "静音"),
    ("CH5 · 无信号 / PWM 无效 / 等待 0 档", "熄灭", "每组 1 / 2 / 3 闪", "静音"),
]


def show_guide(parent):
    dialog = tk.Toplevel(parent)
    dialog.title("PICO · 状态转换与声光提示")
    dialog.transient(parent)
    previous = parent.grab_current()
    import lab_style as lab
    lab.header(dialog, "MCU 状态与声光提示", "PB1  /  PB2  /  PB0")
    body = ttk.Frame(dialog, padding=16)
    body.pack(fill="both", expand=True)
    ttk.Label(body, text="底板 LED3 / LED4 / BZ1    ·    按固件状态推算，实际亮灭与声音请在底板确认。",
              style="Muted.TLabel").pack(anchor="w", pady=(3, 12))
    flow = ttk.Frame(body)
    flow.pack(fill="x", pady=(0, 10))
    for col, label in enumerate(("复位", "→", "自检", "→", "零力矩", "⇄", "阻尼", "⇄", "调试")):
        flow.columnconfigure(col, weight=0 if col % 2 else 1)
        ttk.Label(flow, text=label, anchor="center", padding=(7, 8),
                  background="#f3f6fb" if col % 2 else "#e1edff",
                  foreground="#2258a8").grid(row=0, column=col, sticky="ew")
    ttk.Label(body, text="BoardFsm 和 Robot14 的三个稳定模式可以互相切换。自检失败或 900 ms 内确认不全 → 故障锁定。",
              foreground="#9c343c").pack(anchor="w", pady=(0, 12))
    table = ttk.Frame(body)
    table.pack(fill="x")
    for col, color in enumerate(("#24334b", "#08765a", "#b32939", "#825013")):
        table.columnconfigure(col, weight=1)
        for row, values in enumerate([("状态", "PB1   绿灯", "PB2   红灯", "PB0   蜂鸣器"), *ROWS]):
            ttk.Label(table, text=values[col], padding=(12, 7), foreground=color,
                      background="#e1eaf7" if row == 0 else "#ffffff" if row % 2 else "#ebf1f8"
                      ).grid(row=row, column=col, sticky="nsew")
    ttk.Label(body, text="绿灯每闪亮 200 ms，间隔 200 ms，组间停 1 秒。CH5 等待提示每 2 秒重复。\n"
              "原 MF7 与 Robot14-FSM7 使用不同协议。选择匹配的窗口和固件，停机结果以反馈为准。",
              style="Muted.TLabel").pack(anchor="w", pady=(12, 0))

    def close():
        dialog.destroy()
        if previous and previous.winfo_exists():
            previous.grab_set()

    ttk.Button(body, text="关闭", command=close).pack(anchor="e", pady=(10, 0))
    lab.finish(body)
    dialog.protocol("WM_DELETE_WINDOW", close)
    dialog.bind("<Escape>", lambda _: close())
    dialog.grab_set()
    return dialog
