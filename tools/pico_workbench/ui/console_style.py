"""Styles scoped to the native PICO launcher. All symbols are drawn by Tk."""
import tkinter as tk
from tkinter import ttk

BG = "#edf2f8"
INK = "#172b45"
NAVY = "#10233d"
BLUE = "#275cce"
EDGE = "#cdd9e7"


def configure(root, font):
    style = ttk.Style(root)
    style.configure("Desk.TFrame", background=BG)
    style.configure("Surface.TFrame", background="white")
    for name, bg, fg, size, weight in [
        ("Field", "white", "#41556f", 14, "bold"),
        ("Section", BG, INK, 17, "bold"),
        ("Group", "white", INK, 17, "bold"),
        ("Path", "white", "#516883", 14, "normal"),
        ("Hint", "#deebff", "#244e89", 14, "normal"),
        ("Status", BG, "#425d78", 14, "normal"),
    ]:
        style.configure(name + ".TLabel", background=bg, foreground=fg, font=(font, -size, weight))
    style.configure("Hint.TLabel", padding=(12, 6))
    for name in ("Desk.TButton", "Desk.TMenubutton", "Row.TButton", "Go.TButton"):
        primary = name == "Go.TButton"
        row = primary or name == "Row.TButton"
        bg = BLUE if primary else "#f4f7fb" if row else "white"
        style.configure(name, background=bg, foreground="white" if primary else INK,
                        anchor="w" if row else "center", padding=(12, 5), width=1 if row else 0,
                        font=(font, -15, "bold" if primary else "normal"), relief="flat" if row else "solid",
                        bordercolor=bg if row else EDGE, lightcolor=bg, darkcolor=bg)
        hover = "#1948ae" if primary else "#e1ecff"
        style.map(name, background=[("disabled", "#e8edf4"), ("active", hover)],
                  foreground=[("disabled", "#8393a8"), ("active", "white" if primary else BLUE)],
                  bordercolor=[("active", hover)], lightcolor=[("active", hover)], darkcolor=[("active", hover)])
    style.configure("Stop.Desk.TButton", foreground="#b62c45")
    style.configure("Desk.TCombobox", padding=(8, 5), bordercolor=EDGE, arrowsize=16,
                    background="white", lightcolor="white", darkcolor="white", arrowcolor="#50637b")
    style.map("Desk.TCombobox", fieldbackground=[("readonly", "#f8fafd")],
              selectbackground=[("readonly", "#f8fafd")], selectforeground=[("readonly", INK)],
              bordercolor=[("focus", BLUE), ("active", "#799adc")])
    style.configure("Desk.TNotebook", background=BG, bordercolor=BG, darkcolor=BG, lightcolor=BG, borderwidth=0, tabmargins=(0, 0, 0, 8))
    style.configure("Desk.TNotebook.Tab", font=(font, -16, "bold"), padding=(24, 6), width=10, anchor="center",
                    background=BG, foreground="#51657e", bordercolor=BG, darkcolor=BG, lightcolor=BG)
    for opt in ("background", "bordercolor", "darkcolor", "lightcolor"):
        style.map("Desk.TNotebook.Tab", **{opt: [("selected", NAVY), ("active", "#dfe9f7")]})
    style.map("Desk.TNotebook.Tab", foreground=[("selected", "white"), ("active", BLUE)], expand=[("selected", (0,0,0,0))])
    style.configure("Log.Vertical.TScrollbar", background="#435977", troughcolor="#132236",
                    bordercolor="#132236", lightcolor="#435977", darkcolor="#435977", arrowcolor="white", arrowsize=12)


def brand_mark(bar):
    mark = tk.Canvas(bar, width=40, height=40, bg=NAVY, highlightthickness=0)
    mark.pack(side="left", padx=(0, 10))
    mark.create_polygon(20, 1, 37, 10, 37, 30, 20, 39, 3, 30, 3, 10, fill="#4cdac2")
    mark.create_line(7, 21, 14, 21, 18, 11, 23, 29, 27, 19, 33, 19, fill=NAVY, width=3, joinstyle="round")


def masthead(root, font):
    bar = tk.Frame(root, bg=NAVY, padx=21, pady=10)
    bar.pack(fill="x")
    brand_mark(bar)
    tk.Label(bar, text="PICO", font=("Arial", -26, "bold"), bg=NAVY, fg="white").pack(side="left")
    tk.Label(bar, text="开发控制台", font=(font, -20, "bold"), bg=NAVY, fg="white").pack(side="left", padx=9)
    tk.Label(bar, text="STM32G474  /  CAN", font=("Arial", -14, "bold"), bg=NAVY, fg="#93b2d0").pack(side="left", padx=10)
    badge = tk.Label(bar, font=(font, -14), bg="#223a56", padx=14, pady=5)
    badge.pack(side="right")
    return badge


def card(page, column, count, title, icon):
    panel = ttk.Frame(page, style="Surface.TFrame", padding=(12, 10, 12, 8))
    panel.grid(row=0, column=column, sticky="nsew", padx=(0 if column == 0 else 6, 0 if column == count-1 else 6))
    head = ttk.Frame(panel, style="Surface.TFrame")
    head.pack(fill="x", pady=(0, 6))
    color, bg = [(BLUE, "#e6efff"), ("#037e72", "#dcf6f0"), ("#7549c7", "#f0eaff"),
                 ("#b55a10", "#fff1de")][column]
    c = tk.Canvas(head, width=30, height=30, background=bg, highlightthickness=0)
    c.pack(side="left", padx=(0, 9))
    def line(*xy):
        c.create_line(*xy, width=2, fill=color, joinstyle="round", capstyle="round")
    if icon == "chip":
        c.create_rectangle(8, 8, 22, 22, outline=color, width=2)
        c.create_rectangle(12, 12, 18, 18, fill=color, outline="")
        for x in (11, 15, 19):
            line(x, 5, x, 8); line(x, 22, x, 25)
            line(5, x, 8, x); line(22, x, 25, x)
    elif icon == "code":
        line(10, 10, 5, 15, 10, 20); line(20, 10, 25, 15, 20, 20); line(17, 7, 13, 23)
    elif icon == "shield":
        line(15, 5, 24, 8, 23, 18, 20, 22, 15, 25, 10, 22, 7, 18, 6, 8, 15, 5)
        line(11, 14, 14, 17, 19, 12)
    elif icon in ("motor", "link"):
        for x in ([15] if icon == "motor" else [10, 20]):
            r = 9 if icon == "motor" else 6
            c.create_oval(x-r, 15-r, x+r, 15+r, outline=color, width=2)
            c.create_oval(x-2, 13, x+2, 17, fill=color, outline="")
    else:
        line(4, 16, 9, 16, 13, 6, 18, 24, 22, 14, 26, 14)
    ttk.Label(head, text=title, style="Group.TLabel").pack(side="left")
    return panel


def action(parent, text, command, primary):
    button = ttk.Button(parent, text=text, command=command, cursor="hand2",
                        style="Go.TButton" if primary else "Row.TButton")
    button.pack(fill="x", pady=2)
    return button

def density(root, font, compact, zoom=0):
    """Keep the task log in view even on a small laptop display."""
    style = ttk.Style(root)
    for name in ("Row.TButton", "Go.TButton"):
        style.configure(name, padding=(7, 1) if compact else (13, 5),
                        font=(font, (-14 if compact else -15) - zoom, "bold" if name == "Go.TButton" else "normal"))
    for name in ("Desk.TButton", "Desk.TMenubutton", "Hint.TLabel", "Path.TLabel", "Status.TLabel"):
        style.configure(name, font=(font, -14 - zoom if name.endswith("TLabel") else -15 - zoom))
    style.configure("Desk.TNotebook.Tab", font=(font, -16 - zoom, "bold"), padding=(16, 3 if compact else 6))
    style.configure("Hint.TLabel", padding=(12, 2 if compact else 6))
