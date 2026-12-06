#!/usr/bin/env python3
"""GROY Studio Launcher & Zero-Dependency Serial Bridge (HTTP + SSE).

Serves tools/attitude_monitor.html locally and provides native COM port
enumeration & streaming (using pyserial if installed, else Win32 kernel32).

Usage:
    python tools/vqf_monitor.py
    python tools/vqf_monitor.py --no-browser --port 8765
"""

from __future__ import annotations

import argparse
import collections
import http.server
import json
import math
import os
import queue
import socketserver
import struct
import sys
import threading
import time
import urllib.parse
import webbrowser

HEADER = b"\x5a\xa5"
TAIL = b"\x0d\x0a"
FRAME_LEN = 23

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
                        "type": "frame",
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


class SerialBridge:
    def __init__(self):
        self.lock = threading.Lock()
        self.ser = None
        self.running = False
        self.port_name = ""
        self.baud = 115200
        self.subscribers: list[queue.Queue] = []

        # Live snapshot & ring buffer for agent / script inspection (/api/latest, /api/history)
        self.latest: dict[str, dict | None] = {"fused": None, "bmi": None, "lsm": None}
        self.history: collections.deque = collections.deque(maxlen=5000)
        self.recent_logs: collections.deque = collections.deque(maxlen=60)
        self.bad_checksums = 0
        self.total_groups = 0
        self._pending: dict[int, dict] = {}
        self._t0 = time.monotonic()
        self._fps_t = time.monotonic()
        self._fps_cnt = 0
        self.hz = 0.0

    def subscribe(self) -> queue.Queue:
        q: queue.Queue = queue.Queue(maxsize=1024)
        with self.lock:
            self.subscribers.append(q)
        return q

    def unsubscribe(self, q: queue.Queue) -> None:
        with self.lock:
            if q in self.subscribers:
                self.subscribers.remove(q)

    def broadcast(self, msg: dict) -> None:
        payload = json.dumps(msg, separators=(",", ":"))
        with self.lock:
            subs = list(self.subscribers)
        for q in subs:
            try:
                q.put_nowait(payload)
            except queue.Full:
                try:
                    q.get_nowait()
                    q.put_nowait(payload)
                except Exception:
                    pass

    def record_frame(self, f: dict) -> None:
        ch = f["ch"]
        now = time.monotonic()
        t_rel = round(now - self._t0, 4)
        slim = {
            "roll": round(f["roll"], 4),
            "pitch": round(f["pitch"], 4),
            "yaw": round(f["yaw"], 4),
            "total": round(f["total"], 4),
            "status": f["status"],
        }
        with self.lock:
            if ch == 0:
                self.latest["fused"] = slim
            elif ch == 1:
                self.latest["bmi"] = slim
            elif ch == 2:
                self.latest["lsm"] = slim
            self._pending[ch] = slim
            if ch == 2 and 0 in self._pending and 1 in self._pending:
                self.history.append(
                    {
                        "t": t_rel,
                        "fused": self._pending[0],
                        "bmi": self._pending[1],
                        "lsm": self._pending[2],
                    }
                )
                self._pending.clear()
                self.total_groups += 1
                self._fps_cnt += 1
                dt = now - self._fps_t
                if dt >= 0.5:
                    self.hz = round(self._fps_cnt / dt, 1)
                    self._fps_cnt = 0
                    self._fps_t = now

    def get_latest_snapshot(self) -> dict:
        with self.lock:
            recent = list(self.history)[-100:]
            rms = {}
            if len(recent) >= 5:
                for k in ("fused", "bmi", "lsm"):
                    vals = [g[k]["total"] for g in recent]
                    mean = sum(vals) / len(vals)
                    rms[k] = round(math.sqrt(sum((v - mean) ** 2 for v in vals) / len(vals)), 5)
            return {
                "connected": self.running,
                "port": self.port_name,
                "baud": self.baud,
                "hz": self.hz,
                "total_groups": self.total_groups,
                "history_len": len(self.history),
                "bad_checksums": self.bad_checksums,
                "latest": dict(self.latest),
                "rms_total_yaw_1s": rms,
                "recent_logs": list(self.recent_logs)[-20:],
            }

    def get_history(self, n: int = 200) -> list[dict]:
        n = max(1, min(5000, n))
        with self.lock:
            return list(self.history)[-n:]

    def clear_history(self) -> None:
        with self.lock:
            self.history.clear()
            self._pending.clear()

    def connect(self, port: str, baud: int) -> None:
        self.disconnect()
        if HAS_PYSERIAL:
            ser = serial.Serial(port, baud, timeout=0.05)
        elif sys.platform == "win32":
            ser = Win32Serial(port, baud)
        else:
            raise RuntimeError("请安装 pyserial: pip install pyserial")
        with self.lock:
            self.ser = ser
            self.running = True
            self.port_name = port
            self.baud = baud
            self._t0 = time.monotonic()
            self._fps_t = self._t0
            self._fps_cnt = 0
            self.hz = 0.0
            self.bad_checksums = 0
            self.history.clear()
            self._pending.clear()
        threading.Thread(target=self._reader_loop, args=(ser,), daemon=True).start()

    def disconnect(self) -> None:
        with self.lock:
            self.running = False
            ser = self.ser
            self.ser = None
            self.hz = 0.0
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def _reader_loop(self, ser) -> None:
        parser = StreamParser()
        last_bad = 0
        while self.running:
            try:
                chunk = ser.read(512)
            except Exception as exc:
                if self.running:
                    self.broadcast({"type": "err", "text": str(exc)})
                break
            if not chunk:
                continue
            frames, lines = parser.feed(chunk)
            for line in lines:
                with self.lock:
                    self.recent_logs.append(line)
                self.broadcast({"type": "log", "text": line})
            for f in frames:
                self.record_frame(f)
                self.broadcast(f)
            if parser.bad_checksums != last_bad:
                last_bad = parser.bad_checksums
                with self.lock:
                    self.bad_checksums = last_bad
                self.broadcast({"type": "bad_cs", "count": last_bad})


BRIDGE = SerialBridge()
HTML_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "attitude_monitor.html")


class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        return

    def _send_json(self, obj: dict, code: int = 200) -> None:
        data = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        parsed = urllib.parse.urlsplit(self.path)
        path = parsed.path
        qs = urllib.parse.parse_qs(parsed.query)

        if path in ("/", "/index.html"):
            with open(HTML_PATH, "rb") as fh:
                body = fh.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif path == "/api/ports":
            self._send_json(
                {
                    "ports": list_serial_ports(),
                    "backend": "pyserial" if HAS_PYSERIAL else "Win32 kernel32",
                }
            )
        elif path == "/api/latest":
            self._send_json(BRIDGE.get_latest_snapshot())
        elif path == "/api/history":
            try:
                n = int(qs.get("n", ["200"])[0])
            except ValueError:
                n = 200
            rows = BRIDGE.get_history(n)
            if qs.get("format", ["json"])[0].lower() == "csv":
                lines = ["t,f_r,f_p,f_y,f_tot,f_st,b_r,b_p,b_y,b_tot,b_st,l_r,l_p,l_y,l_tot,l_st"]
                for g in rows:
                    f, b, l = g["fused"], g["bmi"], g["lsm"]
                    lines.append(
                        f"{g['t']},{f['roll']},{f['pitch']},{f['yaw']},{f['total']},{f['status']},"
                        f"{b['roll']},{b['pitch']},{b['yaw']},{b['total']},{b['status']},"
                        f"{l['roll']},{l['pitch']},{l['yaw']},{l['total']},{l['status']}"
                    )
                body = ("\n".join(lines) + "\n").encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/csv; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            else:
                self._send_json({"count": len(rows), "groups": rows})
        elif path == "/api/stream":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            q = BRIDGE.subscribe()
            try:
                while True:
                    try:
                        payload = q.get(timeout=1.0)
                        self.wfile.write(f"data: {payload}\n\n".encode("utf-8"))
                        self.wfile.flush()
                    except queue.Empty:
                        self.wfile.write(b": keepalive\n\n")
                        self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                BRIDGE.unsubscribe(q)
        else:
            self.send_error(404)

    def do_POST(self):
        length = int(self.headers.get("Content-Length", "0"))
        raw = self.rfile.read(length) if length > 0 else b"{}"
        try:
            body = json.loads(raw.decode("utf-8") or "{}")
        except Exception:
            body = {}

        if self.path == "/api/connect":
            port = str(body.get("port", "")).strip()
            baud = int(body.get("baud", 115200))
            try:
                BRIDGE.connect(port, baud)
                self._send_json({"ok": True})
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, code=400)
        elif self.path == "/api/disconnect":
            BRIDGE.disconnect()
            self._send_json({"ok": True})
        elif self.path == "/api/clear_history":
            BRIDGE.clear_history()
            self._send_json({"ok": True})
        else:
            self.send_error(404)


class ThreadingHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main() -> int:
    ap = argparse.ArgumentParser(description="GROY Studio VQF Monitor")
    ap.add_argument("--port", type=int, default=8765, help="Local HTTP port (default: 8765)")
    ap.add_argument("--no-browser", action="store_true", help="Do not auto-open browser")
    args = ap.parse_args()

    port = args.port
    server = None
    for p in range(port, port + 20):
        try:
            server = ThreadingHTTPServer(("127.0.0.1", p), Handler)
            port = p
            break
        except OSError:
            continue
    if server is None:
        print("无法绑定本地端口", file=sys.stderr)
        return 1

    url = f"http://127.0.0.1:{port}"
    print(f"GROY Studio 已启动: {url}")
    print(f"串口后端: {'pyserial' if HAS_PYSERIAL else 'Win32 kernel32'} | 按 Ctrl-C 退出")
    if not args.no_browser:
        threading.Timer(0.3, lambda: webbrowser.open(url)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n正在退出...")
    finally:
        BRIDGE.disconnect()
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
