#!/usr/bin/env python3
"""Pure H7 VQF Attitude Monitor (Desktop GUI) for groy (STM32G474).

Features:
- Works out of the box on Windows with Python standard library only (tkinter + ctypes Win32 serial).
  Uses pyserial automatically if installed (also enables Linux/macOS support).
- Parses the 23-byte binary UART frame (0x5A 0xA5 ... 0x0D 0x0A) AND captures startup ASCII logs.
- Real-time 3D board attitude visualization (Roll / Pitch / Yaw).
- Real-time waveform plotting (Roll, Pitch, Yaw / Continuous Yaw) for BMI088 & LSM6DSV16X.
- Multi-turn yaw error & gyro Z-trim calculator.
- CSV data logging & built-in Demo simulation mode.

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

# Channel IDs emitted by groy pure H7 VQF firmware
CH_PRIMARY = 0
CH_BMI = 1
CH_LSM = 2

STATUS_READY = 0x01
STATUS_REJECTED = 0x02


# ---------------------------------------------------------------------------
# Serial abstraction: pyserial if available, else native Win32 kernel32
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
        ports.sort(key=lambda s: int(s[3:]) if s.upper().startswith("COM") and s[3:].isdigit() else 999)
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
        GENERIC_READ = 0x80000000
        GENERIC_WRITE = 0x40000000
        OPEN_EXISTING = 3
        INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value

        self._k32.CreateFileW.restype = ctypes.c_void_p
        h = self._k32.CreateFileW(path, GENERIC_READ | GENERIC_WRITE, 0, None, OPEN_EXISTING, 0, None)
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
# Stream parser (extracts 23-byte binary frames + ASCII text lines)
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
                # No header found; flush printable ASCII prefix, keep last byte if 0x5A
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
                if len(self.ascii_buf) > 200:
                    self.ascii_buf.clear()


# ---------------------------------------------------------------------------
# Main Tkinter Application
# ---------------------------------------------------------------------------
class VQFMonitorApp:
    BG = "#0f1117"
    PANEL = "#171b24"
    PANEL2 = "#1f2532"
    BORDER = "#2c3445"
    FG = "#e6e9f0"
    DIM = "#8c96a8"
    BLUE = "#4ea1ff"
    GREEN = "#3ddc84"
    AMBER = "#ffb020"
    RED = "#ff5470"

    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("VQF 姿态上位机 — groy (Pure H7 Algorithm)")
        self.root.geometry("1160x760")
        self.root.minsize(960, 660)
        self.root.configure(bg=self.BG)

        self.running = False
        self.demo_mode = False
        self.worker: threading.Thread | None = None
        self.ser = None
        self.rx_queue: queue.Queue = queue.Queue(maxsize=4096)
        self.parser = StreamParser()

        # Latest state per channel
        self.latest = {
            CH_BMI: {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "total": 0.0, "status": 0},
            CH_LSM: {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "total": 0.0, "status": 0},
        }
        self.history_len = 300
        self.hist_bmi = {k: collections.deque([0.0] * self.history_len, maxlen=self.history_len) for k in ("roll", "pitch", "yaw", "total")}
        self.hist_lsm = {k: collections.deque([0.0] * self.history_len, maxlen=self.history_len) for k in ("roll", "pitch", "yaw", "total")}

        self.frame_count = 0
        self.fps_frames = 0
        self.last_fps_t = time.monotonic()
        self.fps = 0.0

        # Multi-turn test state
        self.mt_start_bmi: float | None = None
        self.mt_start_lsm: float | None = None

        # CSV recording
        self.csv_file = None
        self.csv_writer = None
        self.rec_start_t = 0.0

        self._build_ui()
        self._refresh_ports()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(30, self._ui_tick)

    def _build_ui(self) -> None:
        style = ttk.Style()
        try:
            style.theme_use("clam")
        except Exception:
            pass
        style.configure("TCombobox", fieldbackground=self.PANEL2, background=self.PANEL2, foreground=self.FG)

        # ---- Top Bar ----
        bar = tk.Frame(self.root, bg=self.PANEL, highlightbackground=self.BORDER, highlightthickness=1)
        bar.pack(fill="x", padx=10, pady=(10, 6))

        tk.Label(bar, text="VQF 姿态上位机", bg=self.PANEL, fg=self.FG, font=("Segoe UI", 12, "bold")).pack(side="left", padx=(10, 6), pady=7)
        tk.Label(bar, text="Pure H7 VQF · 23B Binary", bg=self.PANEL, fg=self.DIM, font=("Consolas", 9)).pack(side="left", padx=(0, 12))

        tk.Label(bar, text="串口:", bg=self.PANEL, fg=self.DIM, font=("Segoe UI", 9)).pack(side="left")
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(bar, textvariable=self.port_var, width=10, state="readonly")
        self.port_cb.pack(side="left", padx=4)

        self._btn(bar, "刷新", self._refresh_ports).pack(side="left", padx=2)

        tk.Label(bar, text="波特率:", bg=self.PANEL, fg=self.DIM, font=("Segoe UI", 9)).pack(side="left", padx=(8, 2))
        self.baud_var = tk.StringVar(value="115200")
        baud_cb = ttk.Combobox(bar, textvariable=self.baud_var, width=8, values=["115200", "230400", "460800", "921600"], state="readonly")
        baud_cb.pack(side="left", padx=2)

        self.btn_connect = self._btn(bar, "连接串口", self._toggle_connect, bg=self.BLUE, fg="#06121f")
        self.btn_connect.pack(side="left", padx=(8, 4))

        self.btn_demo = self._btn(bar, "仿真演示", self._toggle_demo)
        self.btn_demo.pack(side="left", padx=4)

        self.btn_rec = self._btn(bar, "录制 CSV", self._toggle_record)
        self.btn_rec.pack(side="left", padx=4)

        self.lbl_state = tk.Label(bar, text="未连接", bg=self.PANEL2, fg=self.DIM, font=("Consolas", 9, "bold"), padx=10, pady=3)
        self.lbl_state.pack(side="right", padx=10)
        self.lbl_fps = tk.Label(bar, text="0 Hz | Err 0", bg=self.PANEL, fg=self.DIM, font=("Consolas", 9))
        self.lbl_fps.pack(side="right", padx=6)

        # ---- Channel Cards ----
        cards = tk.Frame(self.root, bg=self.BG)
        cards.pack(fill="x", padx=10, pady=4)
        cards.columnconfigure(0, weight=1)
        cards.columnconfigure(1, weight=1)
        cards.columnconfigure(2, weight=1)

        self.bmi_labels = self._make_card(cards, 0, "BMI088（主通道 · H7 VQF）", self.GREEN)
        self.lsm_labels = self._make_card(cards, 1, "LSM6DSV16X（对比通道 · H7 VQF）", self.AMBER)
        self.diff_labels = self._make_card(cards, 2, "BMI - LSM 实时差值", self.BLUE, is_diff=True)

        # ---- Middle Grid: 3D Cube + Waveform ----
        mid = tk.Frame(self.root, bg=self.BG)
        mid.pack(fill="both", expand=True, padx=10, pady=4)
        mid.columnconfigure(0, weight=4)
        mid.columnconfigure(1, weight=6)
        mid.rowconfigure(0, weight=1)

        # 3D panel
        p3d = tk.Frame(mid, bg=self.PANEL, highlightbackground=self.BORDER, highlightthickness=1)
        p3d.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        hdr3d = tk.Frame(p3d, bg=self.PANEL)
        hdr3d.pack(fill="x", padx=8, pady=(6, 2))
        tk.Label(hdr3d, text="3D 姿态模型", bg=self.PANEL, fg=self.DIM, font=("Segoe UI", 9, "bold")).pack(side="left")
        self.view_ch_var = tk.StringVar(value="BMI088")
        ttk.Combobox(hdr3d, textvariable=self.view_ch_var, width=11, values=["BMI088", "LSM6DSV16X"], state="readonly").pack(side="right")

        self.canvas_3d = tk.Canvas(p3d, bg="#0a0c11", highlightthickness=0)
        self.canvas_3d.pack(fill="both", expand=True, padx=8, pady=(2, 8))

        # Chart panel
        pchart = tk.Frame(mid, bg=self.PANEL, highlightbackground=self.BORDER, highlightthickness=1)
        pchart.grid(row=0, column=1, sticky="nsew")
        hdrc = tk.Frame(pchart, bg=self.PANEL)
        hdrc.pack(fill="x", padx=8, pady=(6, 2))
        tk.Label(hdrc, text="实时波形", bg=self.PANEL, fg=self.DIM, font=("Segoe UI", 9, "bold")).pack(side="left")
        self.plot_mode_var = tk.StringVar(value="RPY (BMI088)")
        ttk.Combobox(
            hdrc,
            textvariable=self.plot_mode_var,
            width=18,
            values=["RPY (BMI088)", "RPY (LSM6DSV16X)", "Yaw 对比 (BMI vs LSM)", "连续偏航 (BMI vs LSM)"],
            state="readonly",
        ).pack(side="right", padx=4)
        self._btn(hdrc, "清屏", self._clear_history).pack(side="right")

        self.canvas_chart = tk.Canvas(pchart, bg="#0a0c11", highlightthickness=0)
        self.canvas_chart.pack(fill="both", expand=True, padx=8, pady=(2, 8))

        # ---- Bottom Grid: Multi-turn Test + Serial Log ----
        bot = tk.Frame(self.root, bg=self.BG)
        bot.pack(fill="x", padx=10, pady=(4, 10))
        bot.columnconfigure(0, weight=5)
        bot.columnconfigure(1, weight=5)

        pmt = tk.Frame(bot, bg=self.PANEL, highlightbackground=self.BORDER, highlightthickness=1)
        pmt.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        mt_top = tk.Frame(pmt, bg=self.PANEL)
        mt_top.pack(fill="x", padx=8, pady=6)
        tk.Label(mt_top, text="多圈 / 定角标定测试", bg=self.PANEL, fg=self.DIM, font=("Segoe UI", 9, "bold")).pack(side="left")
        tk.Label(mt_top, text="目标角(°):", bg=self.PANEL, fg=self.DIM, font=("Segoe UI", 9)).pack(side="left", padx=(10, 2))
        self.mt_target_var = tk.StringVar(value="360")
        tk.Entry(mt_top, textvariable=self.mt_target_var, width=7, bg=self.PANEL2, fg=self.FG, insertbackground=self.FG, relief="flat").pack(side="left", padx=2)
        self._btn(mt_top, "标记起点", self._mt_mark_start).pack(side="left", padx=4)
        self._btn(mt_top, "计算误差", self._mt_compute).pack(side="left", padx=2)

        self.lbl_mt = tk.Label(
            pmt,
            text="静止就绪后点「标记起点」，旋转目标角度后点「计算误差」，自动给出 Z 轴 trim 系数。",
            bg="#0a0c11",
            fg=self.DIM,
            font=("Consolas", 9),
            anchor="w",
            justify="left",
            padx=8,
            pady=6,
        )
        self.lbl_mt.pack(fill="both", expand=True, padx=8, pady=(0, 8))

        plog = tk.Frame(bot, bg=self.PANEL, highlightbackground=self.BORDER, highlightthickness=1)
        plog.grid(row=0, column=1, sticky="nsew")
        log_top = tk.Frame(plog, bg=self.PANEL)
        log_top.pack(fill="x", padx=8, pady=(6, 2))
        tk.Label(log_top, text="串口日志 / 启动信息", bg=self.PANEL, fg=self.DIM, font=("Segoe UI", 9, "bold")).pack(side="left")
        self._btn(log_top, "清空", self._clear_log).pack(side="right")

        self.txt_log = tk.Text(plog, height=4, bg="#0a0c11", fg=self.FG, font=("Consolas", 9), relief="flat", state="disabled")
        self.txt_log.pack(fill="both", expand=True, padx=8, pady=(2, 8))

    def _btn(self, parent, text, cmd, bg=None, fg=None):
        return tk.Button(
            parent,
            text=text,
            command=cmd,
            bg=bg or self.PANEL2,
            fg=fg or self.FG,
            activebackground=self.BORDER,
            activeforeground=self.FG,
            relief="flat",
            padx=10,
            pady=3,
            font=("Segoe UI", 9, "bold" if bg else "normal"),
            cursor="hand2",
        )

    def _make_card(self, parent, col, title, color, is_diff=False):
        card = tk.Frame(parent, bg=self.PANEL, highlightbackground=self.BORDER, highlightthickness=1)
        card.grid(row=0, column=col, sticky="nsew", padx=(0 if col == 0 else 6, 0))

        top = tk.Frame(card, bg=self.PANEL)
        top.pack(fill="x", padx=10, pady=(7, 2))
        tk.Label(top, text="●", bg=self.PANEL, fg=color, font=("Segoe UI", 10)).pack(side="left")
        tk.Label(top, text=title, bg=self.PANEL, fg=self.DIM, font=("Segoe UI", 9, "bold")).pack(side="left", padx=4)
        pill = tk.Label(top, text="—" if is_diff else "等待数据", bg=self.PANEL2, fg=self.DIM, font=("Consolas", 8), padx=6, pady=1)
        pill.pack(side="right")

        grid = tk.Frame(card, bg=self.PANEL)
        grid.pack(fill="x", padx=10, pady=4)
        for i in range(3):
            grid.columnconfigure(i, weight=1)

        out = {"pill": pill}
        for i, (key, lbl) in enumerate([("roll", "ROLL"), ("pitch", "PITCH"), ("yaw", "YAW")]):
            tk.Label(grid, text=lbl, bg=self.PANEL, fg=self.DIM, font=("Consolas", 8)).grid(row=0, column=i, sticky="e")
            v = tk.Label(grid, text="—", bg=self.PANEL, fg=self.FG, font=("Consolas", 16, "bold"))
            v.grid(row=1, column=i, sticky="e")
            out[key] = v

        bot = tk.Frame(card, bg=self.PANEL)
        bot.pack(fill="x", padx=10, pady=(2, 7))
        tk.Label(bot, text="累计偏航 Δ" if is_diff else "连续偏航累计", bg=self.PANEL, fg=self.DIM, font=("Consolas", 8)).pack(side="left")
        tot = tk.Label(bot, text="—", bg=self.PANEL, fg=color, font=("Consolas", 11, "bold"))
        tot.pack(side="right")
        out["total"] = tot
        return out

    # ---- Logging & Controls ----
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
            messagebox.showwarning("提示", "未检测到串口，请插入 USB-UART 后点「刷新」，或点击「仿真演示」体验界面。")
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
        self.btn_connect.configure(text="断开串口", bg=self.RED, fg="#ffffff")
        self.btn_demo.configure(state="disabled")
        self.lbl_state.configure(text=f"已连接 {port}", fg=self.GREEN)
        self._log(f"已打开 {port} @ {baud} 8N1 ({'pyserial' if HAS_PYSERIAL else 'Win32 API'})")
        self.worker = threading.Thread(target=self._serial_loop, daemon=True)
        self.worker.start()

    def _toggle_demo(self) -> None:
        if self.running:
            self._stop_stream()
            return
        self.demo_mode = True
        self.running = True
        self.btn_demo.configure(text="停止演示", bg=self.AMBER, fg="#06121f")
        self.btn_connect.configure(state="disabled")
        self.lbl_state.configure(text="仿真演示中", fg=self.AMBER)
        self._log("启动内置 100 Hz 仿真流（模拟 Pure H7 VQF 23 字节协议）")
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
        self.btn_connect.configure(text="连接串口", bg=self.BLUE, fg="#06121f", state="normal")
        self.btn_demo.configure(text="仿真演示", bg=self.PANEL2, fg=self.FG, state="normal")
        self.lbl_state.configure(text="未连接", fg=self.DIM)

    def _toggle_record(self) -> None:
        if self.csv_file is not None:
            self.csv_file.close()
            self.csv_file = None
            self.csv_writer = None
            self.btn_rec.configure(text="录制 CSV", bg=self.PANEL2, fg=self.FG)
            self._log("CSV 录制已停止")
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
        self.btn_rec.configure(text="停止录制", bg=self.RED, fg="#ffffff")
        self._log(f"开始录制到 {path}")

    def _mt_mark_start(self) -> None:
        self.mt_start_bmi = self.latest[CH_BMI]["total"]
        self.mt_start_lsm = self.latest[CH_LSM]["total"]
        self.lbl_mt.configure(
            text=f"起点已记录: BMI={self.mt_start_bmi:+.3f}°  LSM={self.mt_start_lsm:+.3f}°\n请旋转目标角度后点击「计算误差」。",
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
        eb = db - target
        el = dl - target
        tb = (target / db) if abs(db) > 1.0 else 1.0
        tl = (target / dl) if abs(dl) > 1.0 else 1.0
        self.lbl_mt.configure(
            text=(
                f"BMI: Δ={db:+.3f}°  误差={eb:+.3f}°  建议 BMI_GYRO_TRIM_Z = {tb:.5f}\n"
                f"LSM: Δ={dl:+.3f}°  误差={el:+.3f}°  建议 LSM_GYRO_TRIM_Z = {tl:.5f}"
            ),
            fg=self.GREEN if abs(eb) < 2.0 else self.AMBER,
        )

    # ---- Background Threads ----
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
            roll = 25.0 * math.sin(0.9 * t)
            pitch = 18.0 * math.cos(0.65 * t)
            total = 45.0 * t
            yaw = ((total + 180.0) % 360.0) - 180.0
            for ch, off in ((CH_PRIMARY, 0.0), (CH_BMI, 0.0), (CH_LSM, 0.08 * math.sin(2.0 * t))):
                f = {
                    "ch": ch,
                    "roll": roll + off,
                    "pitch": pitch - off * 0.5,
                    "yaw": ((total + off + 180.0) % 360.0) - 180.0,
                    "total": total + off,
                    "status": STATUS_READY,
                }
                if not self.rx_queue.full():
                    self.rx_queue.put(("frame", f))
            time.sleep(0.01)

    # ---- Periodic UI Update ----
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
            self.lbl_fps.configure(text=f"{self.fps:.0f} Hz | Err {self.parser.bad_checksums}")

        self._update_cards()
        self._draw_3d()
        self._draw_chart()
        self.root.after(30, self._ui_tick)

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
                labels["pill"].configure(text="REJECTED", fg=self.RED)
            elif st & STATUS_READY:
                labels["pill"].configure(text="READY", fg=self.GREEN)
            else:
                labels["pill"].configure(text="暖机/零位中", fg=self.AMBER)

        dr = b["roll"] - l["roll"]
        dp = b["pitch"] - l["pitch"]
        dy = ((b["yaw"] - l["yaw"] + 180.0) % 360.0) - 180.0
        dtot = b["total"] - l["total"]
        self.diff_labels["roll"].configure(text=f"{dr:+6.2f}°")
        self.diff_labels["pitch"].configure(text=f"{dp:+6.2f}°")
        self.diff_labels["yaw"].configure(text=f"{dy:+6.2f}°")
        self.diff_labels["total"].configure(text=f"{dtot:+.2f}°")

    # ---- 3D Board Rendering ----
    def _draw_3d(self) -> None:
        c = self.canvas_3d
        w, h = c.winfo_width(), c.winfo_height()
        if w < 40 or h < 40:
            return
        c.delete("all")

        ch = CH_BMI if self.view_ch_var.get() == "BMI088" else CH_LSM
        d = self.latest[ch]
        r = math.radians(d["roll"])
        p = math.radians(d["pitch"])
        y = math.radians(d["yaw"])

        cr, sr = math.cos(r), math.sin(r)
        cp, sp = math.cos(p), math.sin(p)
        cy, sy = math.cos(y), math.sin(y)

        # ZYX rotation matrix (body -> earth)
        R = (
            (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr),
        )

        scale = min(w, h) * 0.30
        cx, cy_scr = w * 0.5, h * 0.52

        def project(pt):
            # Rotate by R, then view from slightly above-front
            ex = R[0][0] * pt[0] + R[0][1] * pt[1] + R[0][2] * pt[2]
            ey = R[1][0] * pt[0] + R[1][1] * pt[1] + R[1][2] * pt[2]
            ez = R[2][0] * pt[0] + R[2][1] * pt[1] + R[2][2] * pt[2]
            # Camera looking toward -X/+Y isometric angle
            vx = ey * 0.85 - ex * 0.52
            vy = ez * 0.90 + (ex * 0.35 + ey * 0.25)
            vz = ex * 0.80 + ey * 0.45 + 4.5
            k = scale * 3.4 / max(vz, 1.0)
            return cx + vx * k, cy_scr - vy * k, vz

        # Board prism vertices (length X=1.2, width Y=0.85, thickness Z=0.18)
        lx, ly, lz = 1.15, 0.80, 0.16
        verts = [
            (-lx, -ly, -lz), (lx, -ly, -lz), (lx, ly, -lz), (-lx, ly, -lz),
            (-lx, -ly, lz), (lx, -ly, lz), (lx, ly, lz), (-lx, ly, lz),
        ]
        pts = [project(v) for v in verts]

        faces = [
            ((4, 5, 6, 7), "#27496d"),  # top
            ((0, 3, 2, 1), "#1b2838"),  # bottom
            ((1, 2, 6, 5), "#3ddc84"),  # front (+X nose)
            ((0, 4, 7, 3), "#263042"),  # back
            ((2, 3, 7, 6), "#22334a"),  # left
            ((0, 1, 5, 4), "#22334a"),  # right
        ]
        # Painter's algorithm sort by average depth
        faces_sorted = sorted(faces, key=lambda f: sum(pts[i][2] for i in f[0]) / 4.0, reverse=True)
        for idxs, fill in faces_sorted:
            poly = []
            for i in idxs:
                poly.extend((pts[i][0], pts[i][1]))
            c.create_polygon(poly, fill=fill, outline="#7ea8d8", width=1.4)

        # Body axes
        o = project((0, 0, 0))
        for vec, color, name in (
            ((1.6, 0, 0), self.RED, "X"),
            ((0, 1.3, 0), self.GREEN, "Y"),
            ((0, 0, 1.1), self.BLUE, "Z"),
        ):
            tip = project(vec)
            c.create_line(o[0], o[1], tip[0], tip[1], fill=color, width=2, arrow="last")
            c.create_text(tip[0] + 8, tip[1], text=name, fill=color, font=("Consolas", 9, "bold"))

        c.create_text(10, 14, anchor="w", text=f"R:{d['roll']:+.1f}°  P:{d['pitch']:+.1f}°  Y:{d['yaw']:+.1f}°", fill=self.DIM, font=("Consolas", 9))

    # ---- Waveform Rendering ----
    def _draw_chart(self) -> None:
        c = self.canvas_chart
        w, h = c.winfo_width(), c.winfo_height()
        if w < 60 or h < 40:
            return
        c.delete("all")

        pad_l, pad_r, pad_t, pad_b = 46, 12, 16, 20
        pw, ph = w - pad_l - pad_r, h - pad_t - pad_b

        mode = self.plot_mode_var.get()
        if mode == "RPY (BMI088)":
            series = [("Roll", self.hist_bmi["roll"], self.RED), ("Pitch", self.hist_bmi["pitch"], self.GREEN), ("Yaw", self.hist_bmi["yaw"], self.BLUE)]
            ymin, ymax = -180.0, 180.0
        elif mode == "RPY (LSM6DSV16X)":
            series = [("Roll", self.hist_lsm["roll"], self.RED), ("Pitch", self.hist_lsm["pitch"], self.GREEN), ("Yaw", self.hist_lsm["yaw"], self.AMBER)]
            ymin, ymax = -180.0, 180.0
        elif mode == "Yaw 对比 (BMI vs LSM)":
            series = [("BMI Yaw", self.hist_bmi["yaw"], self.GREEN), ("LSM Yaw", self.hist_lsm["yaw"], self.AMBER)]
            ymin, ymax = -180.0, 180.0
        else:
            series = [("BMI Total", self.hist_bmi["total"], self.GREEN), ("LSM Total", self.hist_lsm["total"], self.AMBER)]
            vals = [v for _, dq, _ in series for v in dq]
            lo, hi = min(vals), max(vals)
            span = max(10.0, hi - lo)
            ymin, ymax = lo - span * 0.1, hi + span * 0.1

        # Grid
        for i in range(5):
            y_val = ymax - (ymax - ymin) * i / 4.0
            y_px = pad_t + ph * i / 4.0
            c.create_line(pad_l, y_px, pad_l + pw, y_px, fill="#1c2230")
            c.create_text(pad_l - 6, y_px, text=f"{y_val:.0f}°", anchor="e", fill=self.DIM, font=("Consolas", 8))

        # Curves
        lx = pad_l + 6
        for name, dq, color in series:
            coords = []
            n = len(dq)
            if n >= 2:
                inv_span = ph / (ymax - ymin)
                dx = pw / (n - 1)
                for idx, val in enumerate(dq):
                    x_px = pad_l + idx * dx
                    y_px = pad_t + (ymax - val) * inv_span
                    y_px = max(pad_t, min(pad_t + ph, y_px))
                    coords.extend((x_px, y_px))
                c.create_line(*coords, fill=color, width=1.6)
            c.create_line(lx, 8, lx + 14, 8, fill=color, width=2)
            c.create_text(lx + 18, 8, text=name, anchor="w", fill=self.DIM, font=("Consolas", 8))
            lx += 95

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
