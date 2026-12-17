"""Window-local presentation for the experiment center. No device or job actions."""
import os
import tkinter as tk
from tkinter import ttk
from console_style import NAVY, INK, EDGE, BLUE, BG, brand_mark

FONT = 'Microsoft YaHei UI' if os.name == 'nt' else 'Noto Sans CJK SC'
MONO = 'Consolas' if os.name == 'nt' else 'DejaVu Sans Mono'


def styles(root):
    s = ttk.Style(root)
    if s.theme_use() != "clam":
        s.theme_use("clam")
    s.configure("Lab.TFrame", background=BG)
    s.configure("Lab.TLabelframe", background="white", bordercolor=EDGE, relief="solid", borderwidth=1)
    s.configure("Lab.TLabelframe.Label", background="white", foreground=INK, font=(FONT,-15,"bold"), padding=(6,0))
    for prefix, bg in (("Lab",BG), ("Sheet","white")):
        s.configure(prefix+".TFrame", background=bg)
        for suffix in ("TLabel","TCheckbutton","TRadiobutton"):
            name = prefix+"."+suffix
            s.configure(name, background=bg, foreground=INK, font=(FONT,-15))
            if suffix != "TLabel":
                s.map(name, background=[("active", "#e1ebfa")], foreground=[("disabled","#78899e")])
    for name, bg, fg, weight in (
            ("Info", "#dfeaff", "#204c87", "normal"),
            ("Readout", "#dcf5ef", "#0b5c54", "bold"),
            ("Meta", BG, "#506681", "normal"),
            ("Heading", BG, INK, "bold")):
        s.configure(name+".Lab.TLabel", font=(FONT,-15,weight), foreground=fg, background=bg,
                    padding=(11,5) if name in ("Info","Readout") else (0,0))
    for name, bg, ink, hover in (
            ("Lab", "white", INK, "#e5efff"), ("Lead.Lab", BLUE, "white", "#1e47aa"),
            ("Stop.Lab", "#b7213e", "white", "#921732")):
        key = name+".TButton"
        s.configure(key, width=0, font=(FONT,-15), padding=(10,4), relief="solid", borderwidth=1,
                    bordercolor=EDGE if name=="Lab" else bg, background=bg, foreground=ink,
                    darkcolor=bg, lightcolor=bg)
        muted = "#f7dce2" if name=="Stop.Lab" else "#e3eaf3"
        for opt in ("background","darkcolor","lightcolor"):
            s.map(key, **{opt:[("disabled",muted), ("active",hover)]})
        s.map(key, foreground=[("disabled","#955063" if name=="Stop.Lab" else "#64778f")],
              bordercolor=[("disabled",muted), ("active", BLUE if name=="Lab" else hover)])
    for suffix in ("TCombobox","TEntry","TSpinbox"):
        name = "Lab."+suffix
        s.configure(name, fieldbackground="white", background="white", bordercolor=EDGE,
                    darkcolor="white", lightcolor="white", padding=(6,4), arrowsize=14)
        s.map(name, fieldbackground=[("disabled","#e5ecf4"),("readonly","white")],
              bordercolor=[("focus",BLUE),("active","#82a4db")],
              selectbackground=[("readonly","#e0ebff")], selectforeground=[("readonly", INK)])
    s.configure("Lab.TNotebook", background=BG, bordercolor=BG, darkcolor=BG, lightcolor=BG,
                borderwidth=0, tabmargins=(0,0,0,5))
    tab="Lab.TNotebook.Tab"
    s.configure(tab, font=(FONT,-15,"bold"), background=BG, foreground="#51657e",
                bordercolor=BG, darkcolor=BG, lightcolor=BG, padding=(15,4))
    for opt in ("background","darkcolor","lightcolor","bordercolor"):
        s.map(tab, **{opt:[("selected",NAVY),("active","#dce9fa")]})
    s.map(tab, foreground=[("selected","white"),("active",BLUE)], expand=[("selected",(0,0,0,0))])
    for prefix, height in (("Lab",26),("Robot14",23),("Reference",32)):
        s.configure(prefix+".Treeview", rowheight=height, background="white", fieldbackground="white",
                    font=(FONT,-14), foreground=INK, bordercolor=EDGE)
        s.configure(prefix+".Treeview.Heading", background="#dae7f7", foreground="#25446b",
                    lightcolor=EDGE, darkcolor=EDGE, font=(FONT,-14,"bold"), padding=(3,4))
        s.map(prefix+".Treeview", background=[("selected","#245ac2")], foreground=[("selected","white")])
    s.configure("Lab.Horizontal.TScale", background=BLUE, troughcolor="#dce6f4", bordercolor=EDGE)


def header(window, title, context):
    styles(window)
    window.configure(background=BG)
    bar = tk.Frame(window, bg=NAVY, padx=16, pady=6)
    bar.pack(fill="x")
    brand_mark(bar)
    tk.Label(bar, text="PICO", bg=NAVY, fg="white", font=("Arial",-21,"bold")).pack(side="left")
    tk.Label(bar, text=" / ", bg=NAVY, fg="#6b8aaa", font=("Arial",-20)).pack(side="left", padx=5)
    tk.Label(bar, text=title, bg=NAVY, fg="white", font=(FONT,-19,"bold")).pack(side="left")
    tk.Label(bar, text=context, bg="#223c57", fg="#89efdb", font=(FONT,-14), padx=12,pady=4).pack(side="right")


def terminal(widget):
    widget.configure(bg="#132236", fg="#e0edf9", insertbackground="white", selectbackground="#385886",
                     font=(MONO,-14), relief="flat", highlightthickness=0, borderwidth=0,
                     spacing3=3, padx=13, pady=8)
    for tag, color in (("pass","#65e6bd"),("fail","#ff99a6"),("expected","#ffd080"),("send","#91c5ff")):
        if tag in widget.tag_names():
            widget.tag_configure(tag,foreground=color)


def finish(body, *, lead=(), stop=(), logs=()):
    """Use explicit button references so a state or label change cannot change its role."""
    def visit(widget, sheet=False):
        if isinstance(widget, tk.Toplevel):
            return
        if isinstance(widget, ttk.Widget):
            kind = widget.winfo_class()
            current = str(widget.cget("style"))
            if kind == "TLabelframe" or current == "Sheet.TFrame":
                sheet = True
            if kind == "TButton":
                role = "Lead." if widget in lead else "Stop." if widget in stop else ""
                widget.configure(style=role+"Lab.TButton", cursor="hand2")
            elif kind in ("TEntry","TCombobox","TSpinbox"):
                widget.configure(style="Lab."+kind, font=(FONT,-15))
            elif kind == "TScale" and str(widget.cget("orient")) == "horizontal":
                widget.configure(style="Lab.Horizontal.TScale")
            elif current in ("Muted.TLabel","CardTitle.TLabel"):
                widget.configure(style="Meta.Lab.TLabel" if current=="Muted.TLabel" else "Heading.Lab.TLabel")
            elif not current and kind in ("TFrame","TLabel","TCheckbutton","TRadiobutton"):
                widget.configure(style=("Sheet." if sheet else "Lab.")+kind)
            elif not current and kind in ("Treeview","TNotebook","TLabelframe"):
                widget.configure(style="Lab."+kind)
        elif isinstance(widget, tk.Button) and widget in stop:
            widget.configure(bg="#b7213e", fg="white", activebackground="#95132b", activeforeground="white",
                             disabledforeground="#ffcfda", font=(FONT,-15,"bold"), relief="flat",
                             padx=12, pady=4, borderwidth=0, highlightthickness=0)
        for child in widget.winfo_children():
            visit(child, sheet)
    visit(body)
    for log in logs:
        terminal(log)
