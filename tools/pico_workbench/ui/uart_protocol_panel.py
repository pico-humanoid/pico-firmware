"""UART envelope reference for a 279-byte payload."""
from tkinter import scrolledtext, ttk
import webbrowser


PICO_PROTOCOL = "https://github.com/pico-humanoid/pico-packages/blob/main/pico_py/docs/APIs/mcu-api.md"
TINYFRAME = "https://github.com/MightyPork/TinyFrame"
FIELDS = (
    ("0", 1, "SOF", "固定 0x01"),
    ("1–2", 2, "ID", "发送端分配的帧 ID，大端"),
    ("3–4", 2, "LEN", "载荷字节数，固定 279 时为 01 17"),
    ("5", 1, "TYPE", "PICO 上行遥测使用 0x01"),
    ("6–9", 4, "HEAD_CRC", "对偏移 0–5 计算 CRC32，大端写入"),
    ("10–288", 279, "DATA", "复制原来的 279 个字节"),
    ("289–292", 4, "DATA_CRC", "对 DATA 计算 CRC32，大端写入"),
)
DETAILS = """发送端：复用 TinyFrame 的 C 实现，启用 SOF，设置 ID=2 字节、LEN=2 字节、TYPE=1 字节和 CRC-32/ISO-HDLC。调用库封包，将输出接到 UART。多字节字段按大端写入。以帧 ID 0x8000 为例，前 6 字节为 01 80 00 01 17 01，随后写入帧头 CRC、载荷和载荷 CRC。

接收端：pySerial 读取字节流，解析器负责保留半帧、连续提取多帧、检查长度和两段 CRC，并在坏帧之后重新找帧头。上位机沿用 PICO SDK 时，279 字节还需符合 PICO 遥测布局，对应 32 个有效电机槽位。若这 279 字节是自定义数据，两端应约定消息类型，上位机按约定解包。

两端都能自由改且只做固定长度单向上报时，可以自写薄层封包，复用标准 CRC32。最小设计可采用 2 字节同步字、2 字节长度、279 字节载荷和 4 字节 CRC32，校验覆盖长度和载荷。接收端仍需实现半帧、多帧和坏帧后的恢复。对接现有 PICO 上位机时直接用 TinyFrame。

带宽：TinyFrame 完整帧 293 字节。UART 8N1 下，115200 bit/s 一帧约 25.4 ms，理论上限约 39 帧/s。20 Hz 可用 115200。若目标是 100 Hz，至少需要 293000 bit/s，可从双方都支持的 460800 开始验证。
"""

STM32_STEPS = """1. 将 TinyFrame.c、TinyFrame.h 加入 STM32 工程。复制 TF_Config.example.h 为 TF_Config.h，修改下列配置，然后检查 CMake 是否编译 TinyFrame.c。

#define TF_USE_SOF_BYTE  1
#define TF_SOF_BYTE      0x01
#define TF_ID_BYTES      2
#define TF_LEN_BYTES     2
#define TF_TYPE_BYTES    1
#define TF_CKSUM_TYPE    TF_CKSUM_CRC32
#define TF_SENDBUF_LEN   293

2. UART 初始化完成后，初始化一个静态 TinyFrame 实例。在同一个发送任务里传入已有的 279 字节。下面的示例假设工程提供 hlpuart1。

#include "TinyFrame.h"
#include "usart.h"

static TinyFrame tf;
static bool uart_ok;

bool uart_protocol_init(void)
{
    return TF_InitStatic(&tf, TF_MASTER);
}

void TF_WriteImpl(TinyFrame *instance, const uint8_t *buf, uint32_t len)
{
    (void)instance;
    if (uart_ok) {
        uart_ok = HAL_UART_Transmit(&hlpuart1, buf, (uint16_t)len, 100U) == HAL_OK;
    }
}

bool uart_send_279(const uint8_t payload[279])
{
    uart_ok = true;
    return TF_SendSimple(&tf, 0x01, payload, 279) && uart_ok;
}

3. 用阻塞式发送先验证。115200、8N1 发满一帧约 25.4 ms，因此示例设 100 ms 的 HAL 超时。uart_send_279 返回成功，表示本端已发送完成。接收情况由上位机验证。若改用 DMA，须保留发送缓冲区直到发送完成。协议串口应保持纯二进制，调试文本走其他通道。
"""

HOST_STEPS = """步骤一 · 上位机收帧

PICO 遥测用 pico_py 的 TinyFrameFramer。pySerial 每次可以返回任意长度的字节，按原样传入 feed。半帧留到下一次，连续收到多帧时逐帧处理。

import serial
from pico_py.mcu.tinyframe import TinyFrameFramer

framer = TinyFrameFramer()
with serial.Serial("/dev/ttyACM0", 115200, timeout=0.1) as uart:
    while True:
        chunk = uart.read(uart.in_waiting or 1)
        for payload in framer.feed(chunk):
            if len(payload) == 279:
                print(f"收到完整载荷：{len(payload)} 字节")

Windows 把设备名换成实际的 COM 口。如果这 279 字节是自定义格式，使用两端约定的消息类型和通用解析器。现有 PICO 遥测解析器还会校验载荷中的电机掩码与长度关系。

步骤二 · 对照报文

用帧 ID 0x8000，前 6 字节是 01 80 00 01 17 01。构造 payload[i] = i & 0xFF（i = 0…278）。这是通用 CRC 测试向量，适合用抓包或离线工具核对封包。

帧头 CRC32：B8 3E 1C A3
载荷最后一字节：16
载荷 CRC32：27 EC 43 AB
整帧：293 字节

实际帧 ID 由 TinyFrame 分配。帧 ID 变化时重新计算帧头 CRC，载荷相同则末尾 CRC 保持相同。

步骤三 · 验证解析恢复

• 分两次送同一帧，第一次无输出，第二次得到完整载荷。
• 一次送两帧，应得到两个完整载荷。
• 分别翻转帧头或载荷中的一个字节，应丢弃损坏帧。
• 坏帧后紧跟完整帧，上位机应重新同步并接收完整帧。
• 串口断开或超时后，清空接收缓存并验证重连后的第一帧。
"""


def add_uart_protocol(parent, start):
    import tkinter as tk
    import lab_style as lab
    pages = ttk.Notebook(parent)
    pages.pack(fill="both", expand=True)
    run = ttk.Frame(pages, padding=16, style="Sheet.TFrame")
    pages.add(run, text="运行实验")
    ttk.Label(run, text="NUCLEO-G474RE · ST-LINK USB · 115200 8N1",
              style="Info.Lab.TLabel").pack(fill="x")
    ttk.Label(run, text="连接开发板后，在主工作台选择开发板日志串口。依次编译、烧录，再接收 10 秒。",
              wraplength=810).pack(anchor="w", pady=(7, 3))
    ttk.Label(run, text="每帧发送 279 字节测试数据。主工作台的任务输出显示有效帧、CRC 错误和数据不符次数。",
              wraplength=810).pack(anchor="w", pady=(0, 10))
    buttons = ttk.Frame(run)
    buttons.pack(anchor="w")
    for label, kind in (("编译 279 字节固件", "build"), ("烧录固件", "flash"), ("接收并验证", "uart279")):
        button = ttk.Button(buttons, text=label, command=lambda selected=kind: start(selected))
        button.pack(side="left", padx=(0, 8))
    summary = ttk.Frame(run)
    summary.pack(fill="x",pady=(24,0))
    for i, (metric, value) in enumerate((("载荷长度","279 B"),("封包长度","293 B"),("接收时长","10 s"))):
        summary.columnconfigure(i,weight=1,uniform="metrics")
        card = tk.Frame(summary,bg="#edf4ff",padx=15,pady=12)
        card.grid(row=0,column=i,sticky="ew",padx=4)
        tk.Label(card,text=metric,bg="#edf4ff",fg="#405e81",font=(lab.FONT,-14)).pack(anchor="w")
        tk.Label(card,text=value,bg="#edf4ff",fg=lab.BLUE,font=(lab.MONO,-22,"bold")).pack(anchor="w")
    frame_format = ttk.Frame(pages, padding=7)
    pages.add(frame_format, text="帧格式")
    add_frame_format(frame_format)
    add_text_page(pages, "STM32 发送", STM32_STEPS)
    add_text_page(pages, "上位机接收与验证", HOST_STEPS)
    lab.finish(parent,lead=(button,))


def add_text_page(pages, title, content):
    page = ttk.Frame(pages, padding=7)
    pages.add(page, text=title)
    text = scrolledtext.ScrolledText(page, wrap="word", height=14, padx=10, pady=8)
    text.pack(fill="both", expand=True)
    text.insert("1.0", content)
    text.configure(state="disabled",relief="flat",bg="white",fg="#172b45",spacing3=4)

    def copy_content():
        page.clipboard_clear()
        page.clipboard_append(content)

    ttk.Button(page, text="复制此页内容", command=copy_content).pack(anchor="w", pady=(6, 0))


def add_frame_format(parent):
    ttk.Label(parent, text="279 字节载荷 → TinyFrame 封包 → 293 字节 UART 数据",
              style="CardTitle.TLabel").pack(anchor="w")
    ttk.Label(parent, text="接现有 PICO 上位机时，使用 TinyFrame 的 C 库和上位机已有的解析器。",
              style="Muted.TLabel").pack(anchor="w", pady=(3, 6))
    table = ttk.Treeview(parent, columns=("offset", "size", "field", "purpose"),
                         show="headings", height=len(FIELDS), selectmode="none")
    for column, title, width in zip(table["columns"], ("偏移（从 0 开始）", "字节数", "字段", "填写方式"),
                                    (122, 76, 138, 500)):
        table.heading(column, text=title, anchor="w")
        table.column(column, width=width, stretch=column == "purpose")
    for field in FIELDS:
        table.insert("", "end", values=field)
    table.pack(fill="x")

    details = scrolledtext.ScrolledText(parent, height=6, wrap="word", padx=8, pady=5)
    details.pack(fill="both", expand=True, pady=(7, 0))
    details.insert("1.0", DETAILS)
    details.configure(state="disabled",relief="flat",bg="white",fg="#172b45",spacing3=3)

    links = ttk.Frame(parent)
    links.pack(fill="x", pady=(6, 0))
    ttk.Button(links, text="PICO MCU 协议", command=lambda: webbrowser.open(PICO_PROTOCOL)).pack(side="left")
    ttk.Button(links, text="TinyFrame 源码", command=lambda: webbrowser.open(TINYFRAME)).pack(side="left", padx=6)
