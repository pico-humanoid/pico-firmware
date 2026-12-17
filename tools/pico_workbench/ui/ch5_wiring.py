"""Offline CH5 wiring reference. No hardware or job access."""
from pathlib import Path
import tkinter as tk
from tkinter import ttk
import lab_style as lab

BOARD = Path(__file__).with_name('data') / 'nucleo-g474re-top.png'
GND, PWM, VCC = '#176c63', '#245bd0', '#bd343e'


def show_wiring(parent):
    previous = getattr(parent, '_ch5_wiring', None)
    if previous is not None and previous.winfo_exists():
        previous.lift()
        return previous
    dialog = tk.Toplevel(parent)
    parent._ch5_wiring = dialog
    dialog.title('PICO · CH5 遥控接线图')
    dialog.transient(parent)
    lab.header(dialog, 'CH5 遥控接线图', 'WFR09S  /  NUCLEO-G474RE')
    dialog.geometry(f'{min(990,dialog.winfo_screenwidth()-40)}x{min(708,dialog.winfo_screenheight()-90)}')
    frame = ttk.Frame(dialog, style='Lab.TFrame', padding=10)
    frame.pack(fill='both', expand=True)
    foot = ttk.Frame(frame, style='Lab.TFrame')
    foot.pack(side='bottom',fill='x',pady=(7,0))
    ttk.Button(foot,text='关闭',style='Lab.TButton',command=dialog.destroy).pack(side='right')
    ttk.Label(foot,text='板图来源  ST UM2505 Rev 3 · 图 1   /   引脚见表 15、16',
              style='Meta.Lab.TLabel').pack(side='left')
    canvas = tk.Canvas(frame,background='white',highlightthickness=0,scrollregion=(0,0,940,574))
    sy = ttk.Scrollbar(frame,orient='vertical',command=canvas.yview)
    sx = ttk.Scrollbar(frame,orient='horizontal',command=canvas.xview)
    sy.pack(side='right',fill='y')
    sx.pack(side='bottom',fill='x')
    canvas.pack(fill='both',expand=True)
    canvas.configure(yscrollcommand=sy.set,xscrollcommand=sx.set)
    if parent.grab_current() == parent:
        dialog.grab_set()
        def restore(event):
            if event.widget is dialog and parent.winfo_exists() and parent.grab_current() in (None, dialog):
                parent.grab_set()
        dialog.bind('<Destroy>', restore)
    dialog.bind('<Escape>',lambda e:dialog.destroy())
    dialog.bind('<MouseWheel>',lambda e:canvas.yview_scroll(-1 if e.delta>0 else 1,'units'))
    dialog.bind('<Button-4>',lambda e:canvas.yview_scroll(-1,'units'))
    dialog.bind('<Button-5>',lambda e:canvas.yview_scroll(1,'units'))
    # Keep the photo and both endpoints in one coordinate system.
    def text(x,y,value,color=lab.INK,size=15,bold=False):
        canvas.create_text(x,y,text=value,anchor='w',fill=color,
                           font=(lab.FONT,-size,'bold' if bold else 'normal'))
    def box(x1,y1,x2,y2,color):
        canvas.create_rectangle(x1,y1,x2,y2,fill=color,outline='')
    def dot(x,y,color,r=5):
        canvas.create_oval(x-r,y-r,x+r,y+r,fill=color,outline='white',width=2)
    def wire(color,*points):
        canvas.create_line(*points,fill='white',width=8)
        canvas.create_line(*points,fill=color,width=4)
    box(16,12,924,53,'#fff1df')
    text(30,32,'断电接线，先不接电机。确认 CH5 是 3.3 V PWM，若为 5 V 信号，先转换电平再接 A0。','#874408',16,True)
    text(535,76,'开发板正面  ·  USB 接口朝上',lab.INK,17,True)
    canvas.board = tk.PhotoImage(master=canvas,file=str(BOARD)).subsample(2)
    canvas.create_image(536,96,image=canvas.board,anchor='nw')
    text(24,83,'接收机  /  第 5 通道',lab.INK,18,True)
    text(24,112,'按外壳的 S、＋、－ 标识接线。下图只表示连接关系。','#496581')
    box(24,141,505,235,'#edf4ff')
    text(39,164,'找 A0  ·  左下角 CN8 六孔母座的第一孔',PWM,16,True)
    text(39,192,'A0 与 CN7 第 28 针都是 PA0，信号线只接一处。')
    text(39,216,'地线接上方 CN6 的 GND，也可用 CN7 第 22 针。')
    box(24,266,200,468,'#eaf0f7')
    text(42,293,'WFR09S   CH5',lab.INK,17,True)
    # Power is deliberately shown separately from the Nucleo header.
    box(293,254,495,324,'#fff1f1')
    text(310,274,'独立稳压 5 V 电源',VCC,16,True)
    text(311,304,'＋',VCC,17,True)
    text(448,304,'－',GND,17,True)
    text(42,335,'＋   电源正极',VCC,16,True)
    wire(VCC,186,335,272,335,272,304,301,304)
    dot(186,335,VCC); dot(301,304,VCC)
    for y,color,label,desc in [(388,GND,'－   地线','共地   /   CN6 · GND'),(437,PWM,'S    信号','3.3 V PWM   /   CN8 · A0')]:
        text(42,y,label,color,16,True)
        text(235,y-17,desc,color,15,True)
        wire(color,186,y,593,y)
        dot(186,y,color)
        canvas.create_oval(583,y-10,603,y+10,outline='white',width=6)
        canvas.create_oval(583,y-10,603,y+10,outline=color,width=3)
    wire(GND,480,304,480,388)
    dot(480,304,GND);dot(480,388,GND)
    text(25,496,'上电后拨动 B 开关，先保持 0 档取得控制权。',lab.INK,16,True)
    text(25,525,'0 档约 2000 µs    /    1 档约 1500 µs    /    2 档约 1000 µs')
    text(25,551,'脉宽和周期一直为 0 时，检查接收机供电、对频、共地与信号线。','#496581',14)
    return dialog
