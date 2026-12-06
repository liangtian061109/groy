#!/usr/bin/env python3
"""Pure H7 VQF Attitude Monitor (Polished Desktop GUI) for groy (STM32G474).

Zero external dependencies on Windows (Python stdlib: tkinter + Win32 ctypes serial).
Automatically uses pyserial if installed.

Usage:
    python tools/vqf_monitor.py
"""

from __future__ import annotations

import collections
import csv
import datetime
import math
import queue
import struct
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

HEADER = b"\x5a\xa5"
TAIL = b"\x0d\x0a"
FRAME_LEN = 23

CH_PRIMARY = 0
CH_BMI = 1
CH_LSM = 2

STATUS_READY = 0x01
STATUS_REJECTED = 0x02

# Enable crisp HiDPI rendering on Windows
if sys.platform == "win32":
    try:
        import ctypes

        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass

# ---------------------------------------------------------------------------
# Serial backend: pyserial if available, else Win32 kernel32
# ---------------------------------------------------------------------------
try:
    import serial
    import serial.tools.list_ports

    HAS_PYSERIAL = True
except ImportError:
    HAS_PYSERIAL = False


def list_serial_ports() -> list[str]:
    if HAS_PYSERIAL:
        return [p.device for p in serial.tools.list_ports.comports()]
    if sys.platform == "win32":
        import winreg

        ports: list[str] = []
        try:
            with winreg.OpenKey(
                winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM"
            ) as key:
                i = 0
                while True:
                    try:
                        _, val, _ = winreg.EnumValue(key, i)
                        ports.append(str(val))
                        i += 1
                    except OSError:
                        break
        except OSError:
            pass
        ports.sort(
            key=lambda s: int(s[3:]) if s.upper().startswith("COM") and s[3:].isdigit() else 999
        )
        return ports
    return []


class Win32Serial:
    """Zero-dependency Windows serial reader using kernel32 via ctypes."""

    def __init__(self, port: str, baud: int = 115200):
        import ctypes
        from ctypes import wintypes

        self._ctypes = ctypes
        self._k32 = ctypes.windll.kernel32
        self._handle = None

        class DCB(ctypes.Structure):
            _fields_ = [
                ("DCBlength", wintypes.DWORD),
                ("BaudRate", wintypes.DWORD),
                ("fFlags", wintypes.DWORD),
                ("wReserved", wintypes.WORD),
                ("XonLim", wintypes.WORD),
                ("XoffLim", wintypes.WORD),
                ("ByteSize", wintypes.BYTE),
                ("Parity", wintypes.BYTE),
                ("StopBits", wintypes.BYTE),
                ("XonChar", ctypes.c_char),
                ("XoffChar", ctypes.c_char),
                ("ErrorChar", ctypes.c_char),
                ("EofChar", ctypes.c_char),
                ("EvtChar", ctypes.c_char),
                ("wReserved1", wintypes.WORD),
            ]

        class COMMTIMEOUTS(ctypes.Structure):
            _fields_ = [
                ("ReadIntervalTimeout", wintypes.DWORD),
                ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
                ("ReadTotalTimeoutConstant", wintypes.DWORD),
                ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
                ("WriteTotalTimeoutConstant", wintypes.DWORD),
            ]

        path = f"\\\\.\\{port}"
        INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
        self._k32.CreateFileW.restype = ctypes.c_void_p
        h = self._k32.CreateFileW(path, 0xC0000000, 0, None, 3, 0, None)
        if h == INVALID_HANDLE_VALUE or h is None:
            raise OSError(f"无法打开串口 {port} (Win32 error {ctypes.GetLastError()})")
        self._handle = h

        dcb = DCB()
        dcb.DCBlength = ctypes.sizeof(DCB)
        if not self._k32.GetCommState(ctypes.c_void_p(h), ctypes.byref(dcb)):
            self.close()
            raise OSError("GetCommState 失败")
        dcb.BaudRate = baud
        dcb.ByteSize = 8
        dcb.Parity = 0
        dcb.StopBits = 0
        if not self._k32.SetCommState(ctypes.c_void_p(h), ctypes.byref(dcb)):
            self.close()
            raise OSError("SetCommState 失败")

        timeouts = COMMTIMEOUTS(10, 0, 50, 0, 50)
        self._k32.SetCommTimeouts(ctypes.c_void_p(h), ctypes.byref(timeouts))
        self._k32.SetupComm(ctypes.c_void_p(h), 16384, 4096)

    def read(self, size: int = 1024) -> bytes:
        if self._handle is None:
            return b""
        buf = self._ctypes.create_string_buffer(size)
        nread = self._ctypes.wintypes.DWORD(0)
        ok = self._k32.ReadFile(
            self._ctypes.c_void_p(self._handle), buf, size, self._ctypes.byref(nread), None
        )
        if not ok:
            raise OSError(f"串口读取失败 (Win32 error {self._ctypes.GetLastError()})")
        return buf.raw[: nread.value]

    def close(self) -> None:
        if self._handle is not None:
            self._k32.CloseHandle(self._ctypes.c_void_p(self._handle))
            self._handle = None


def open_serial_port(port: str, baud: int):
    if HAS_PYSERIAL:
        return serial.Serial(port, baud, timeout=0.05)
    if sys.platform == "win32":
        return Win32Serial(port, baud)
    raise RuntimeError("请先安装 pyserial: pip install pyserial")


# ---------------------------------------------------------------------------
# Stream parser (23-byte binary frames + ASCII startup logs)
# ---------------------------------------------------------------------------
class StreamParser:
    def __init__(self):
        self.buf = bytearray()
        self.ascii_buf = bytearray()
        self.bad_checksums = 0

    def feed(self, chunk: bytes):
        frames = []
        lines = []
        self.buf.extend(chunk)

        while True:
            idx = self.buf.find(HEADER)
            if idx < 0:
                keep = 1 if (len(self.buf) > 0 and self.buf[-1] == 0x5A) else 0
                raw = bytes(self.buf[: len(self.buf) - keep])
                del self.buf[: len(self.buf) - keep]
                self._extract_ascii(raw, lines)
                break

            if idx > 0:
                raw = bytes(self.buf[:idx])
                del self.buf[:idx]
                self._extract_ascii(raw, lines)

            if len(self.buf) < FRAME_LEN:
                break

            pkt = bytes(self.buf[:FRAME_LEN])
            if pkt[21:23] == TAIL and ((sum(pkt[:20]) & 0xFF) == pkt[20]):
                roll, pitch, yaw, total = struct.unpack_from("<ffff", pkt, 3)
                frames.append(
                    {
                        "ch": pkt[2],
                        "roll": roll,
                        "pitch": pitch,
                        "yaw": yaw,
                        "total": total,
                        "status": pkt[19],
                    }
                )
                del self.buf[:FRAME_LEN]
            else:
                self.bad_checksums += 1
                del self.buf[:1]

        return frames, lines

    def _extract_ascii(self, raw: bytes, lines: list[str]) -> None:
        for b in raw:
            if b == 0x0A:
                text = self.ascii_buf.decode("ascii", errors="ignore").strip()
                if text:
                    lines.append(text)
                self.ascii_buf.clear()
            elif 0x20 <= b <= 0x7E or b == 0x09:
                self.ascii_buf.append(b)
                if len(self.ascii_buf) > 220:
                    self.ascii_buf.clear()


# ---------------------------------------------------------------------------
# Polished Aerospace-Style Tkinter Application
# ---------------------------------------------------------------------------
class VQFMonitorApp:
    # Refined Obsidian / Slate Palette
    BG = "#0a0d12"
    SURFACE = "#111621"
    SURFACE2 = "#182030"
    CANVAS_BG = "#070a0f"
    BORDER = "#232d42"
    FG = "#eef2f8"
    MUTED = "#7c8aa3"
    CYAN = "#38bdf8"
    EMERALD = "#34d399"
    AMBER = "#fbbf24"
    ROSE = "#fb7185"
    VIOLET = "#a78bfa"

    FONT_UI = "Segoe UI"
    FONT_MONO = "Consolas"

    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("GROY · VQF 姿态监视上位机")
        self.root.geometry("1260x820")
        self.root.minsize(1040, 700)
        self.root.configure(bg=self.BG)

        self.running = False
        self.demo_mode = False
        self.worker: threading.Thread | None = None
        self.ser = None
        self.rx_queue: queue.Queue = queue.Queue(maxsize=4096)
        self.parser = StreamParser()

        self.latest = {
            CH_BMI: {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "total": 0.0, "status": 0},
            CH_LSM: {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "total": 0.0, "status": 0},
        }
        self.history_len = 360
        self.hist_bmi = {
            k: collections.deque([0.0] * self.history_len, maxlen=self.history_len)
            for k in ("roll", "pitch", "yaw", "total")
        }
        self.hist_lsm = {
            k: collections.deque([0.0] * self.history_len, maxlen=self.history_len)
            for k in ("roll", "pitch", "yaw", "total")
        }

        self.frame_count = 0
        self.fps_frames = 0
        self.last_fps_t = time.monotonic()
        self.fps = 0.0
        self.hover_x: int | None = None

        self.mt_start_bmi: float | None = None
        self.mt_start_lsm: float | None = None

        self.csv_file = None
        self.csv_writer = None
        self.rec_start_t = 0.0

        self._setup_styles()
        self._build_ui()
        self._refresh_ports()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(25, self._ui_tick)

    def _setup_styles(self) -> None:
        style = ttk.Style()
        try:
            style.theme_use("clam")
        except Exception:
            pass
        style.configure(
            "Dark.TCombobox",
            fieldbackground=self.SURFACE2,
            background=self.SURFACE2,
            foreground=self.FG,
            arrowcolor=self.CYAN,
            bordercolor=self.BORDER,
            lightcolor=self.BORDER,
            darkcolor=self.BORDER,
            padding=4,
        )
        style.map(
            "Dark.TCombobox",
            fieldbackground=[("readonly", self.SURFACE2)],
            selectbackground=[("readonly", self.SURFACE2)],
            selectforeground=[("readonly", self.FG)],
        )

    def _build_ui(self) -> None:
        # ---- Top Header Bar ----
        header = tk.Frame(self.root, bg=self.SURFACE, highlightbackground=self.BORDER, highlightthickness=1)
        header.pack(fill="x", padx=14, pady=(12, 8))

        # Brand badge
        brand = tk.Frame(header, bg=self.SURFACE)
        brand.pack(side="left", padx=(14, 16), pady=9)
        tk.Frame(brand, bg=self.CYAN, width=4, height=28).pack(side="left", padx=(0, 10))
        btxt = tk.Frame(brand, bg=self.SURFACE)
        btxt.pack(side="left")
        tk.Label(btxt, text="GROY · VQF 姿态上位机", bg=self.SURFACE, fg=self.FG, font=(self.FONT_UI, 11, "bold")).pack(anchor="w")
        tk.Label(btxt, text="Pure H7 VQF  |  BMI088 & LSM6DSV16X  |  23B Binary @ 100Hz", bg=self.SURFACE, fg=self.MUTED, font=(self.FONT_MONO, 8)).pack(anchor="w")

        # Controls
        ctrl = tk.Frame(header, bg=self.SURFACE)
        ctrl.pack(side="left", padx=6)
        tk.Label(ctrl, text="串口", bg=self.SURFACE, fg=self.MUTED, font=(self.FONT_UI, 9)).pack(side="left", padx=(0, 4))
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(ctrl, textvariable=self.port_var, width=9, state="readonly", style="Dark.TCombobox")
        self.port_cb.pack(side="left", padx=(0, 4))
        self._btn(ctrl, "↻", self._refresh_ports, pad=(7, 3)).pack(side="left", padx=(0, 10))

        tk.Label(ctrl, text="波特率", bg=self.SURFACE, fg=self.MUTED, font=(self.FONT_UI, 9)).pack(side="left", padx=(0, 4))
        self.baud_var = tk.StringVar(value="115200")
        ttk.Combobox(
            ctrl,
            textvariable=self.baud_var,
            width=8,
            values=["115200", "230400", "460800", "921600"],
            state="readonly",
            style="Dark.TCombobox",
        ).pack(side="left", padx=(0, 10))

        self.btn_connect = self._btn(ctrl, "连接串口", self._toggle_connect, bg=self.CYAN, fg="#05131f", bold=True)
        self.btn_connect.pack(side="left", padx=3)
        self.btn_demo = self._btn(ctrl, "仿真演示", self._toggle_demo)
        self.btn_demo.pack(side="left", padx=3)
        self.btn_rec = self._btn(ctrl, "● 录制 CSV", self._toggle_record)
        self.btn_rec.pack(side="left", padx=3)

        # Status pills on right
        right = tk.Frame(header, bg=self.SURFACE)
        right.pack(side="right", padx=14)
        self.lbl_state = tk.Label(right, text="● 未连接", bg=self.SURFACE2, fg=self.MUTED, font=(self.FONT_MONO, 9, "bold"), padx=10, pady=4)
        self.lbl_state.pack(side="right")
        self.lbl_fps = tk.Label(right, text="0 Hz  |  ERR 0", bg=self.SURFACE, fg=self.MUTED, font=(self.FONT_MONO, 9))
        self.lbl_fps.pack(side="right", padx=(0, 10))

        # ---- Telemetry Cards Row ----
        cards = tk.Frame(self.root, bg=self.BG)
        cards.pack(fill="x", padx=14, pady=(0, 8))
        for i in range(3):
            cards.columnconfigure(i, weight=1, uniform="card")

        self.bmi_labels = self._make_card(cards, 0, "BMI088", "主通道 · Pure H7 VQF", self.EMERALD)
        self.lsm_labels = self._make_card(cards, 1, "LSM6DSV16X", "对比通道 · Pure H7 VQF", self.AMBER)
        self.diff_labels = self._make_card(cards, 2, "BMI − LSM", "双通道实时一致性差值", self.CYAN, is_diff=True)

        # ---- Main Visual Area (Left: 3D Board + Horizon, Right: Waveform) ----
        mid = tk.Frame(self.root, bg=self.BG)
        mid.pack(fill="both", expand=True, padx=14, pady=(0, 8))
        mid.columnconfigure(0, weight=46, uniform="mid")
        mid.columnconfigure(1, weight=54, uniform="mid")
        mid.rowconfigure(0, weight=1)

        # Left Panel: 3D Board + Artificial Horizon
        left_panel = tk.Frame(mid, bg=self.SURFACE, highlightbackground=self.BORDER, highlightthickness=1)
        left_panel.grid(row=0, column=0, sticky="nsew", padx=(0, 8))

        l_hdr = tk.Frame(left_panel, bg=self.SURFACE)
        l_hdr.pack(fill="x", padx=12, pady=(8, 4))
        tk.Label(l_hdr, text="3D 姿态与电子地平仪", bg=self.SURFACE, fg=self.FG, font=(self.FONT_UI, 10, "bold")).pack(side="left")
        self.view_mode_var = tk.StringVar(value="3D + 地平仪")
        ttk.Combobox(
            l_hdr,
            textvariable=self.view_mode_var,
            width=12,
            values=["3D + 地平仪", "仅 3D 模型", "仅地平仪"],
            state="readonly",
            style="Dark.TCombobox",
        ).pack(side="right", padx=(6, 0))
        self.view_ch_var = tk.StringVar(value="BMI088")
        ttk.Combobox(
            l_hdr,
            textvariable=self.view_ch_var,
            width=11,
            values=["BMI088", "LSM6DSV16X"],
            state="readonly",
            style="Dark.TCombobox",
        ).pack(side="right")

        self.canvas_3d = tk.Canvas(left_panel, bg=self.CANVAS_BG, highlightthickness=0)
        self.canvas_3d.pack(fill="both", expand=True, padx=10, pady=(2, 10))

        # Right Panel: Waveform
        right_panel = tk.Frame(mid, bg=self.SURFACE, highlightbackground=self.BORDER, highlightthickness=1)
        right_panel.grid(row=0, column=1, sticky="nsew")

        r_hdr = tk.Frame(right_panel, bg=self.SURFACE)
        r_hdr.pack(fill="x", padx=12, pady=(8, 4))
        tk.Label(r_hdr, text="实时姿态曲线", bg=self.SURFACE, fg=self.FG, font=(self.FONT_UI, 10, "bold")).pack(side="left")

        self._btn(r_hdr, "清屏", self._clear_history, pad=(8, 2)).pack(side="right", padx=(6, 0))
        self.scale_var = tk.StringVar(value="±180°")
        ttk.Combobox(
            r_hdr,
            textvariable=self.scale_var,
            width=7,
            values=["±180°", "±90°", "±30°", "自动"],
            state="readonly",
            style="Dark.TCombobox",
        ).pack(side="right", padx=(6, 0))
        self.plot_mode_var = tk.StringVar(value="RPY (BMI088)")
        ttk.Combobox(
            r_hdr,
            textvariable=self.plot_mode_var,
            width=19,
            values=["RPY (BMI088)", "RPY (LSM6DSV16X)", "Yaw 对比 (BMI vs LSM)", "连续偏航 (BMI vs LSM)"],
            state="readonly",
            style="Dark.TCombobox",
        ).pack(side="right")

        self.canvas_chart = tk.Canvas(right_panel, bg=self.CANVAS_BG, highlightthickness=0)
        self.canvas_chart.pack(fill="both", expand=True, padx=10, pady=(2, 10))
        self.canvas_chart.bind("<Motion>", self._on_chart_hover)
        self.canvas_chart.bind("<Leave>", lambda _e: setattr(self, "hover_x", None))

        # ---- Bottom Row: Multi-turn Calibration + Serial Console ----
        bot = tk.Frame(self.root, bg=self.BG)
        bot.pack(fill="x", padx=14, pady=(0, 12))
        bot.columnconfigure(0, weight=46, uniform="bot")
        bot.columnconfigure(1, weight=54, uniform="bot")

        pmt = tk.Frame(bot, bg=self.SURFACE, highlightbackground=self.BORDER, highlightthickness=1)
        pmt.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        mt_hdr = tk.Frame(pmt, bg=self.SURFACE)
        mt_hdr.pack(fill="x", padx=12, pady=(8, 6))
        tk.Label(mt_hdr, text="多圈 / 定角标定", bg=self.SURFACE, fg=self.FG, font=(self.FONT_UI, 9, "bold")).pack(side="left")
        tk.Label(mt_hdr, text="目标(°)", bg=self.SURFACE, fg=self.MUTED, font=(self.FONT_UI, 9)).pack(side="left", padx=(12, 4))
        self.mt_target_var = tk.StringVar(value="360")
        tk.Entry(
            mt_hdr,
            textvariable=self.mt_target_var,
            width=7,
            bg=self.SURFACE2,
            fg=self.FG,
            insertbackground=self.CYAN,
            relief="flat",
            font=(self.FONT_MONO, 9),
        ).pack(side="left", padx=(0, 8), ipady=2)
        self._btn(mt_hdr, "标记起点", self._mt_mark_start, pad=(8, 2)).pack(side="left", padx=2)
        self._btn(mt_hdr, "计算误差", self._mt_compute, bg=self.EMERALD, fg="#051a12", bold=True, pad=(8, 2)).pack(side="left", padx=2)

        self.lbl_mt = tk.Label(
            pmt,
            text="等待就绪后点击「标记起点」，旋转目标角度后点「计算误差」，自动计算 Z 轴 trim。",
            bg=self.CANVAS_BG,
            fg=self.MUTED,
            font=(self.FONT_MONO, 9),
            anchor="w",
            justify="left",
            padx=10,
            pady=8,
        )
        self.lbl_mt.pack(fill="both", expand=True, padx=10, pady=(0, 10))

        plog = tk.Frame(bot, bg=self.SURFACE, highlightbackground=self.BORDER, highlightthickness=1)
        plog.grid(row=0, column=1, sticky="nsew")
        log_hdr = tk.Frame(plog, bg=self.SURFACE)
        log_hdr.pack(fill="x", padx=12, pady=(8, 4))
        tk.Label(log_hdr, text="串口日志 / 启动标定输出", bg=self.SURFACE, fg=self.FG, font=(self.FONT_UI, 9, "bold")).pack(side="left")
        self._btn(log_hdr, "清空", self._clear_log, pad=(8, 2)).pack(side="right")

        self.txt_log = tk.Text(
            plog,
            height=4,
            bg=self.CANVAS_BG,
            fg="#b7c4d9",
            font=(self.FONT_MONO, 9),
            relief="flat",
            padx=8,
            pady=6,
            state="disabled",
        )
        self.txt_log.pack(fill="both", expand=True, padx=10, pady=(0, 10))

    def _btn(self, parent, text, cmd, bg=None, fg=None, bold=False, pad=(11, 4)):
        return tk.Button(
            parent,
            text=text,
            command=cmd,
            bg=bg or self.SURFACE2,
            fg=fg or self.FG,
            activebackground=self.BORDER,
            activeforeground=self.FG,
            relief="flat",
            bd=0,
            padx=pad[0],
            pady=pad[1],
            font=(self.FONT_UI, 9, "bold" if bold else "normal"),
            cursor="hand2",
        )

    def _make_card(self, parent, col, title, subtitle, accent, is_diff=False):
        outer = tk.Frame(parent, bg=self.SURFACE, highlightbackground=self.BORDER, highlightthickness=1)
        outer.grid(row=0, column=col, sticky="nsew", padx=(0 if col == 0 else 8, 0))
        tk.Frame(outer, bg=accent, height=3).pack(fill="x")

        top = tk.Frame(outer, bg=self.SURFACE)
        top.pack(fill="x", padx=12, pady=(8, 2))
        tk.Label(top, text=title, bg=self.SURFACE, fg=self.FG, font=(self.FONT_UI, 10, "bold")).pack(side="left")
        tk.Label(top, text=f"  {subtitle}", bg=self.SURFACE, fg=self.MUTED, font=(self.FONT_UI, 8)).pack(side="left")
        pill = tk.Label(top, text="DELTA" if is_diff else "等待数据", bg=self.SURFACE2, fg=self.MUTED, font=(self.FONT_MONO, 8, "bold"), padx=7, pady=2)
        pill.pack(side="right")

        grid = tk.Frame(outer, bg=self.SURFACE)
        grid.pack(fill="x", padx=12, pady=(4, 4))
        for i in range(3):
            grid.columnconfigure(i, weight=1)

        out = {"pill": pill}
        for i, (key, lbl, colr) in enumerate(
            [("roll", "ROLL", self.ROSE), ("pitch", "PITCH", self.EMERALD), ("yaw", "YAW", self.CYAN)]
        ):
            box = tk.Frame(grid, bg=self.SURFACE2, padx=8, pady=5)
            box.grid(row=0, column=i, sticky="ew", padx=(0 if i == 0 else 6, 0))
            tk.Label(box, text=lbl, bg=self.SURFACE2, fg=colr if not is_diff else self.MUTED, font=(self.FONT_MONO, 8, "bold")).pack(anchor="w")
            val = tk.Label(box, text="  —  ", bg=self.SURFACE2, fg=self.FG, font=(self.FONT_MONO, 15, "bold"))
            val.pack(anchor="e")
            out[key] = val

        bot = tk.Frame(outer, bg=self.SURFACE)
        bot.pack(fill="x", padx=12, pady=(2, 8))
        tk.Label(bot, text="累计偏航 Δ" if is_diff else "连续偏航累计 (Unwrapped)", bg=self.SURFACE, fg=self.MUTED, font=(self.FONT_MONO, 8)).pack(side="left")
        tot = tk.Label(bot, text="—", bg=self.SURFACE, fg=accent, font=(self.FONT_MONO, 11, "bold"))
        tot.pack(side="right")
        out["total"] = tot
        return out

    # ---- Actions ----
    def _log(self, msg: str) -> None:
        ts = datetime.datetime.now().strftime("%H:%M:%S")
        self.txt_log.configure(state="normal")
        self.txt_log.insert("end", f"[{ts}] {msg}\n")
        self.txt_log.see("end")
        self.txt_log.configure(state="disabled")

    def _clear_log(self) -> None:
        self.txt_log.configure(state="normal")
        self.txt_log.delete("1.0", "end")
        self.txt_log.configure(state="disabled")

    def _clear_history(self) -> None:
        for d in (self.hist_bmi, self.hist_lsm):
            for k in d:
                d[k].clear()
                d[k].extend([0.0] * self.history_len)

    def _on_chart_hover(self, event) -> None:
        self.hover_x = event.x

    def _refresh_ports(self) -> None:
        ports = list_serial_ports()
        self.port_cb["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])
        elif not ports:
            self.port_var.set("")

    def _toggle_connect(self) -> None:
        if self.running:
            self._stop_stream()
            return
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("提示", "未检测到串口，请插入 USB-UART 后点刷新，或点击「仿真演示」体验。")
            return
        baud = int(self.baud_var.get())
        try:
            self.ser = open_serial_port(port, baud)
        except Exception as exc:
            messagebox.showerror("串口打开失败", str(exc))
            return

        self.parser = StreamParser()
        self.demo_mode = False
        self.running = True
        self.btn_connect.configure(text="断开串口", bg=self.ROSE, fg="#ffffff")
        self.btn_demo.configure(state="disabled")
        self.lbl_state.configure(text=f"● {port}", fg=self.EMERALD)
        self._log(f"已连接 {port} @ {baud} 8N1 ({'pyserial' if HAS_PYSERIAL else 'Win32 API'})")
        self.worker = threading.Thread(target=self._serial_loop, daemon=True)
        self.worker.start()

    def _toggle_demo(self) -> None:
        if self.running:
            self._stop_stream()
            return
        self.demo_mode = True
        self.running = True
        self.btn_demo.configure(text="停止演示", bg=self.AMBER, fg="#0a0d12")
        self.btn_connect.configure(state="disabled")
        self.lbl_state.configure(text="● 仿真演示", fg=self.AMBER)
        self._log("已开启 100 Hz 内置仿真流")
        self.worker = threading.Thread(target=self._demo_loop, daemon=True)
        self.worker.start()

    def _stop_stream(self) -> None:
        self.running = False
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.btn_connect.configure(text="连接串口", bg=self.CYAN, fg="#05131f", state="normal")
        self.btn_demo.configure(text="仿真演示", bg=self.SURFACE2, fg=self.FG, state="normal")
        self.lbl_state.configure(text="● 未连接", fg=self.MUTED)

    def _toggle_record(self) -> None:
        if self.csv_file is not None:
            self.csv_file.close()
            self.csv_file = None
            self.csv_writer = None
            self.btn_rec.configure(text="● 录制 CSV", bg=self.SURFACE2, fg=self.FG)
            self._log("CSV 录制已保存并停止")
            return
        path = filedialog.asksaveasfilename(
            defaultextension=".csv",
            filetypes=[("CSV files", "*.csv")],
            initialfile=f"vqf_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}.csv",
        )
        if not path:
            return
        self.csv_file = open(path, "w", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(["time_s", "ch", "roll_deg", "pitch_deg", "yaw_deg", "yaw_total_deg", "status"])
        self.rec_start_t = time.monotonic()
        self.btn_rec.configure(text="■ 停止录制", bg=self.ROSE, fg="#ffffff")
        self._log(f"录制中 -> {path}")

    def _mt_mark_start(self) -> None:
        self.mt_start_bmi = self.latest[CH_BMI]["total"]
        self.mt_start_lsm = self.latest[CH_LSM]["total"]
        self.lbl_mt.configure(
            text=f"起点已锁定: BMI={self.mt_start_bmi:+.3f}°   LSM={self.mt_start_lsm:+.3f}°\n请旋转目标角度后点击「计算误差」。",
            fg=self.FG,
        )

    def _mt_compute(self) -> None:
        if self.mt_start_bmi is None:
            messagebox.showinfo("提示", "请先点击「标记起点」")
            return
        try:
            target = float(self.mt_target_var.get())
        except ValueError:
            messagebox.showerror("错误", "目标角度必须是数字")
            return
        db = self.latest[CH_BMI]["total"] - self.mt_start_bmi
        dl = self.latest[CH_LSM]["total"] - self.mt_start_lsm
        eb, el = db - target, dl - target
        tb = (target / db) if abs(db) > 1.0 else 1.0
        tl = (target / dl) if abs(dl) > 1.0 else 1.0
        self.lbl_mt.configure(
            text=(
                f"BMI: Δ={db:+.3f}°  误差={eb:+.3f}°   建议 BMI_GYRO_TRIM_Z = {tb:.5f}\n"
                f"LSM: Δ={dl:+.3f}°  误差={el:+.3f}°   建议 LSM_GYRO_TRIM_Z = {tl:.5f}"
            ),
            fg=self.EMERALD if abs(eb) < 2.0 else self.AMBER,
        )

    # ---- Background Loops ----
    def _serial_loop(self) -> None:
        while self.running and self.ser is not None:
            try:
                chunk = self.ser.read(512)
            except Exception as exc:
                self.rx_queue.put(("error", str(exc)))
                break
            if not chunk:
                continue
            frames, lines = self.parser.feed(chunk)
            for line in lines:
                self.rx_queue.put(("log", line))
            for f in frames:
                if not self.rx_queue.full():
                    self.rx_queue.put(("frame", f))

    def _demo_loop(self) -> None:
        t0 = time.monotonic()
        while self.running:
            t = time.monotonic() - t0
            roll = 26.0 * math.sin(0.85 * t)
            pitch = 16.0 * math.cos(0.60 * t)
            total = 36.0 * t
            for ch, off in ((CH_PRIMARY, 0.0), (CH_BMI, 0.0), (CH_LSM, 0.09 * math.sin(1.9 * t))):
                f = {
                    "ch": ch,
                    "roll": roll + off,
                    "pitch": pitch - off * 0.4,
                    "yaw": ((total + off + 180.0) % 360.0) - 180.0,
                    "total": total + off,
                    "status": STATUS_READY,
                }
                if not self.rx_queue.full():
                    self.rx_queue.put(("frame", f))
            time.sleep(0.01)

    # ---- UI Tick ----
    def _ui_tick(self) -> None:
        processed = 0
        while processed < 300:
            try:
                kind, payload = self.rx_queue.get_nowait()
            except queue.Empty:
                break
            processed += 1
            if kind == "error":
                self._log(f"串口异常: {payload}")
                self._stop_stream()
                break
            elif kind == "log":
                self._log(payload)
            elif kind == "frame":
                ch = payload["ch"]
                self.frame_count += 1
                self.fps_frames += 1
                if self.csv_writer is not None:
                    self.csv_writer.writerow(
                        [
                            f"{time.monotonic() - self.rec_start_t:.4f}",
                            ch,
                            f"{payload['roll']:.4f}",
                            f"{payload['pitch']:.4f}",
                            f"{payload['yaw']:.4f}",
                            f"{payload['total']:.4f}",
                            payload["status"],
                        ]
                    )
                if ch == CH_BMI:
                    self.latest[CH_BMI] = payload
                    for k in ("roll", "pitch", "yaw", "total"):
                        self.hist_bmi[k].append(payload[k])
                elif ch == CH_LSM:
                    self.latest[CH_LSM] = payload
                    for k in ("roll", "pitch", "yaw", "total"):
                        self.hist_lsm[k].append(payload[k])

        now = time.monotonic()
        if now - self.last_fps_t >= 0.5:
            self.fps = self.fps_frames / (now - self.last_fps_t) / 3.0
            self.fps_frames = 0
            self.last_fps_t = now
            self.lbl_fps.configure(text=f"{self.fps:.0f} Hz  |  ERR {self.parser.bad_checksums}")

        self._update_cards()
        self._draw_visuals()
        self._draw_chart()
        self.root.after(25, self._ui_tick)

    def _update_cards(self) -> None:
        b = self.latest[CH_BMI]
        l = self.latest[CH_LSM]
        for data, labels in ((b, self.bmi_labels), (l, self.lsm_labels)):
            labels["roll"].configure(text=f"{data['roll']:+6.2f}°")
            labels["pitch"].configure(text=f"{data['pitch']:+6.2f}°")
            labels["yaw"].configure(text=f"{data['yaw']:+7.2f}°")
            labels["total"].configure(text=f"{data['total']:+.2f}°")
            st = data["status"]
            if st & STATUS_REJECTED:
                labels["pill"].configure(text="● REJECTED", fg=self.ROSE)
            elif st & STATUS_READY:
                labels["pill"].configure(text="● READY", fg=self.EMERALD)
            else:
                labels["pill"].configure(text="● 暖机/零位", fg=self.AMBER)

        dr = b["roll"] - l["roll"]
        dp = b["pitch"] - l["pitch"]
        dy = ((b["yaw"] - l["yaw"] + 180.0) % 360.0) - 180.0
        dtot = b["total"] - l["total"]
        self.diff_labels["roll"].configure(text=f"{dr:+6.2f}°")
        self.diff_labels["pitch"].configure(text=f"{dp:+6.2f}°")
        self.diff_labels["yaw"].configure(text=f"{dy:+6.2f}°")
        self.diff_labels["total"].configure(text=f"{dtot:+.2f}°")

    # ---- Left Canvas: 3D PCB + Artificial Horizon + Compass ----
    def _draw_visuals(self) -> None:
        c = self.canvas_3d
        w, h = c.winfo_width(), c.winfo_height()
        if w < 60 or h < 60:
            return
        c.delete("all")

        ch = CH_BMI if self.view_ch_var.get() == "BMI088" else CH_LSM
        d = self.latest[ch]
        mode = self.view_mode_var.get()

        if mode == "仅 3D 模型":
            self._draw_3d_board(c, 0, 0, w, h, d)
        elif mode == "仅地平仪":
            self._draw_horizon(c, 0, 0, w, h, d)
        else:
            split = int(h * 0.62)
            self._draw_3d_board(c, 0, 0, w, split, d)
            c.create_line(12, split, w - 12, split, fill=self.BORDER)
            self._draw_horizon(c, 0, split, w, h - split, d)

    def _draw_3d_board(self, c: tk.Canvas, x0: int, y0: int, w: int, h: int, d: dict) -> None:
        r = math.radians(d["roll"])
        p = math.radians(d["pitch"])
        y = math.radians(d["yaw"])
        cr, sr = math.cos(r), math.sin(r)
        cp, sp = math.cos(p), math.sin(p)
        cy, sy = math.cos(y), math.sin(y)

        R = (
            (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr),
        )
        scale = min(w, h) * 0.34
        cx, cy_scr = x0 + w * 0.5, y0 + h * 0.54

        def proj_world(ex, ey, ez):
            vx = ey * 0.86 - ex * 0.50
            vy = ez * 0.90 + (ex * 0.34 + ey * 0.24)
            vz = ex * 0.78 + ey * 0.44 + 4.8
            k = scale * 3.5 / max(vz, 1.0)
            return cx + vx * k, cy_scr - vy * k, vz

        def proj_body(pt):
            ex = R[0][0] * pt[0] + R[0][1] * pt[1] + R[0][2] * pt[2]
            ey = R[1][0] * pt[0] + R[1][1] * pt[1] + R[1][2] * pt[2]
            ez = R[2][0] * pt[0] + R[2][1] * pt[1] + R[2][2] * pt[2]
            return proj_world(ex, ey, ez)

        # Subtle reference floor grid at z = -0.9
        gz = -0.95
        for g in (-1.5, -0.75, 0.0, 0.75, 1.5):
            a = proj_world(-1.5, g, gz)
            b = proj_world(1.5, g, gz)
            c.create_line(a[0], a[1], b[0], b[1], fill="#131a26")
            a2 = proj_world(g, -1.5, gz)
            b2 = proj_world(g, 1.5, gz)
            c.create_line(a2[0], a2[1], b2[0], b2[1], fill="#131a26")

        # PCB body prism
        lx, ly, lz = 1.15, 0.78, 0.12
        verts = [
            (-lx, -ly, -lz), (lx, -ly, -lz), (lx, ly, -lz), (-lx, ly, -lz),
            (-lx, -ly, lz), (lx, -ly, lz), (lx, ly, lz), (-lx, ly, lz),
        ]
        pts = [proj_body(v) for v in verts]
        faces = [
            ((4, 5, 6, 7), "#133a5c", "#38bdf8"),  # top PCB face
            ((0, 3, 2, 1), "#0e2236", "#23405c"),  # bottom
            ((1, 2, 6, 5), "#1f6f54", "#34d399"),  # +X front nose
            ((0, 4, 7, 3), "#1b2434", "#334155"),  # -X back
            ((2, 3, 7, 6), "#152b42", "#2b4d70"),
            ((0, 1, 5, 4), "#152b42", "#2b4d70"),
        ]
        for idxs, fill, outl in sorted(faces, key=lambda f: sum(pts[i][2] for i in f[0]) / 4.0, reverse=True):
            poly = [coord for i in idxs for coord in (pts[i][0], pts[i][1])]
            c.create_polygon(poly, fill=fill, outline=outl, width=1.4)

        # MCU chip silhouette on top face (if top face is visible: R[2][2] > -0.2)
        if R[2][2] > -0.2:
            cs = 0.28
            chip = [proj_body((-cs, -cs, lz + 0.01)), proj_body((cs, -cs, lz + 0.01)), proj_body((cs, cs, lz + 0.01)), proj_body((-cs, cs, lz + 0.01))]
            c.create_polygon([v for p0 in chip for v in (p0[0], p0[1])], fill="#0b1018", outline="#475569", width=1)
            # Nose arrow on top face
            ar = [proj_body((0.45, -0.20, lz + 0.01)), proj_body((0.92, 0.0, lz + 0.01)), proj_body((0.45, 0.20, lz + 0.01))]
            c.create_polygon([v for p0 in ar for v in (p0[0], p0[1])], fill=self.EMERALD, outline="")

        # Body axes
        o = proj_body((0, 0, 0))
        for vec, colr, name in (((1.55, 0, 0), self.ROSE, "X"), ((0, 1.25, 0), self.EMERALD, "Y"), ((0, 0, 1.05), self.CYAN, "Z")):
            tip = proj_body(vec)
            c.create_line(o[0], o[1], tip[0], tip[1], fill=colr, width=2, arrow="last")
            c.create_text(tip[0] + 9, tip[1], text=name, fill=colr, font=(self.FONT_MONO, 9, "bold"))

    def _draw_horizon(self, c: tk.Canvas, x0: int, y0: int, w: int, h: int, d: dict) -> None:
        roll = d["roll"]
        pitch = d["pitch"]
        yaw = d["yaw"]

        # Circular artificial horizon on left half, compass dial on right half
        rad = min(w * 0.21, h * 0.39)
        if rad < 22:
            return
        hcx, hcy = x0 + w * 0.28, y0 + h * 0.52
        ccx, ccy = x0 + w * 0.72, y0 + h * 0.52

        # --- Horizon dial ---
        c.create_oval(hcx - rad, hcy - rad, hcx + rad, hcy + rad, fill="#0d2238", outline=self.BORDER, width=2)
        # Ground half polygon rotated by roll & shifted by pitch
        r_rad = math.radians(-roll)
        dy = max(-rad * 0.85, min(rad * 0.85, (pitch / 45.0) * rad))
        nx, ny = -math.sin(r_rad), math.cos(r_rad)
        tx, ty = math.cos(r_rad), math.sin(r_rad)
        # Approximate ground chord inside circle
        pts = []
        for a_deg in range(0, 181, 10):
            ang = r_rad + math.radians(a_deg)
            px = hcx + math.cos(ang) * (rad - 2)
            py = hcy + math.sin(ang) * (rad - 2)
            # Clip points above horizon line
            dist = (px - hcx) * nx + (py - (hcy + dy)) * ny
            if dist >= 0:
                pts.extend((px, py))
        if len(pts) >= 6:
            c.create_polygon(pts, fill="#2b2118", outline="")
        # Horizon line
        hx1, hy1 = hcx - tx * (rad - 4), hcy + dy - ty * (rad - 4)
        hx2, hy2 = hcx + tx * (rad - 4), hcy + dy + ty * (rad - 4)
        c.create_line(hx1, hy1, hx2, hy2, fill=self.CYAN, width=1.6)
        # Center aircraft reticle
        c.create_line(hcx - 18, hcy, hcx - 6, hcy, fill=self.AMBER, width=2)
        c.create_line(hcx + 6, hcy, hcx + 18, hcy, fill=self.AMBER, width=2)
        c.create_oval(hcx - 3, hcy - 3, hcx + 3, hcy + 3, outline=self.AMBER, width=1.5)
        c.create_text(hcx, hcy + rad + 12, text=f"R {roll:+.1f}°  P {pitch:+.1f}°", fill=self.MUTED, font=(self.FONT_MONO, 8))

        # --- Compass dial ---
        c.create_oval(ccx - rad, ccy - rad, ccx + rad, ccy + rad, fill="#0b1019", outline=self.BORDER, width=2)
        for deg, lbl in ((0, "N"), (90, "E"), (180, "S"), (270, "W")):
            ang = math.radians(deg - 90)
            txp = ccx + math.cos(ang) * (rad - 11)
            typ = ccy + math.sin(ang) * (rad - 11)
            c.create_text(txp, typ, text=lbl, fill=self.CYAN if lbl == "N" else self.MUTED, font=(self.FONT_MONO, 8, "bold"))
        # Heading needle
        yang = math.radians(-yaw - 90)
        nx1 = ccx + math.cos(yang) * (rad - 18)
        ny1 = ccy + math.sin(yang) * (rad - 18)
        nx2 = ccx - math.cos(yang) * (rad * 0.45)
        ny2 = ccy - math.sin(yang) * (rad * 0.45)
        c.create_line(ccx, ccy, nx1, ny1, fill=self.EMERALD, width=2.4, arrow="last")
        c.create_line(ccx, ccy, nx2, ny2, fill=self.ROSE, width=1.6)
        c.create_oval(ccx - 3, ccy - 3, ccx + 3, ccy + 3, fill=self.FG, outline="")
        c.create_text(ccx, ccy + rad + 12, text=f"YAW {yaw:+.1f}°", fill=self.MUTED, font=(self.FONT_MONO, 8))

    # ---- Right Canvas: Waveform ----
    def _draw_chart(self) -> None:
        c = self.canvas_chart
        w, h = c.winfo_width(), c.winfo_height()
        if w < 80 or h < 60:
            return
        c.delete("all")

        pad_l, pad_r, pad_t, pad_b = 50, 14, 24, 22
        pw, ph = w - pad_l - pad_r, h - pad_t - pad_b

        mode = self.plot_mode_var.get()
        if mode == "RPY (BMI088)":
            series = [("Roll", self.hist_bmi["roll"], self.ROSE), ("Pitch", self.hist_bmi["pitch"], self.EMERALD), ("Yaw", self.hist_bmi["yaw"], self.CYAN)]
        elif mode == "RPY (LSM6DSV16X)":
            series = [("Roll", self.hist_lsm["roll"], self.ROSE), ("Pitch", self.hist_lsm["pitch"], self.EMERALD), ("Yaw", self.hist_lsm["yaw"], self.AMBER)]
        elif mode == "Yaw 对比 (BMI vs LSM)":
            series = [("BMI Yaw", self.hist_bmi["yaw"], self.EMERALD), ("LSM Yaw", self.hist_lsm["yaw"], self.AMBER)]
        else:
            series = [("BMI Total", self.hist_bmi["total"], self.EMERALD), ("LSM Total", self.hist_lsm["total"], self.AMBER)]

        scale_sel = self.scale_var.get()
        if mode == "连续偏航 (BMI vs LSM)" or scale_sel == "自动":
            vals = [v for _, dq, _ in series for v in dq]
            lo, hi = min(vals), max(vals)
            span = max(10.0, hi - lo)
            ymin, ymax = lo - span * 0.12, hi + span * 0.12
        elif scale_sel == "±90°":
            ymin, ymax = -90.0, 90.0
        elif scale_sel == "±30°":
            ymin, ymax = -30.0, 30.0
        else:
            ymin, ymax = -180.0, 180.0

        # Horizontal grid + zero line
        for i in range(5):
            y_val = ymax - (ymax - ymin) * i / 4.0
            y_px = pad_t + ph * i / 4.0
            c.create_line(pad_l, y_px, pad_l + pw, y_px, fill="#151d2b", dash=(2, 4))
            c.create_text(pad_l - 8, y_px, text=f"{y_val:.0f}°", anchor="e", fill=self.MUTED, font=(self.FONT_MONO, 8))
        if ymin < 0.0 < ymax:
            zy = pad_t + (ymax - 0.0) * ph / (ymax - ymin)
            c.create_line(pad_l, zy, pad_l + pw, zy, fill="#24314a", width=1)

        # Vertical grid
        for i in range(1, 6):
            vx = pad_l + pw * i / 6.0
            c.create_line(vx, pad_t, vx, pad_t + ph, fill="#111824")

        # Curves + Legend
        lx = pad_l + 4
        inv_span = ph / (ymax - ymin)
        for name, dq, color in series:
            n = len(dq)
            if n >= 2:
                dx = pw / (n - 1)
                coords = []
                for idx, val in enumerate(dq):
                    x_px = pad_l + idx * dx
                    y_px = max(pad_t, min(pad_t + ph, pad_t + (ymax - val) * inv_span))
                    coords.extend((x_px, y_px))
                c.create_line(*coords, fill=color, width=1.8, smooth=False)
                # Right-edge live dot
                c.create_oval(coords[-2] - 3, coords[-1] - 3, coords[-2] + 3, coords[-1] + 3, fill=color, outline="")

            cur = dq[-1] if dq else 0.0
            c.create_line(lx, 11, lx + 14, 11, fill=color, width=2.5)
            c.create_text(lx + 19, 11, text=f"{name} {cur:+.1f}°", anchor="w", fill=self.FG, font=(self.FONT_MONO, 8))
            lx += 135

        # Hover crosshair
        if self.hover_x is not None and pad_l <= self.hover_x <= pad_l + pw:
            hx = self.hover_x
            c.create_line(hx, pad_t, hx, pad_t + ph, fill="#334155", dash=(3, 3))
            idx = int(round((hx - pad_l) / pw * (self.history_len - 1)))
            idx = max(0, min(self.history_len - 1, idx))
            tip = "  ".join(f"{name}:{dq[idx]:+.2f}°" for name, dq, _ in series)
            c.create_text(pad_l + pw - 4, pad_t + ph + 11, text=tip, anchor="e", fill=self.CYAN, font=(self.FONT_MONO, 8))

    def _on_close(self) -> None:
        self._stop_stream()
        if self.csv_file is not None:
            self.csv_file.close()
        self.root.destroy()


def main() -> int:
    root = tk.Tk()
    VQFMonitorApp(root)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
