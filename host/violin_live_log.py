#!/usr/bin/env python3
"""Windows real-time USB CDC-ACM live log capture & command client for Xiaomi Pad 7S Pro (violin).

Automatically discovers Violin XNU Live Serial (VID=0x1209, PID=0x564C) via Windows SetupAPI /
pyserial or fallback Win32 CreateFileW, streams live XNU kprintf logs directly to console and
a timestamped log file on disk, and accepts interactive commands:
  ping | status | replay | help | reboot | reboot.fastboot | reboot.android

Zero external dependencies required (uses Win32 kernel32/setupapi via ctypes when pyserial is absent).
"""
from __future__ import annotations

import argparse
import ctypes
from ctypes import wintypes
from datetime import datetime
from pathlib import Path
import queue
import re
import subprocess
import sys
import threading
import time

VID = 0x1209
PID = 0x564C
VID_PID_PAT = re.compile(r"VID_1209&PID_564C", re.IGNORECASE)


def find_violin_com_port() -> str | None:
    """Locate COM port for VID_1209&PID_564C via PowerShell CimInstance (zero pip deps)."""
    try:
        import serial.tools.list_ports  # type: ignore
        for p in serial.tools.list_ports.comports():
            if p.vid == VID and p.pid == PID:
                return p.device
    except Exception:
        pass

    ps_cmd = (
        "Get-CimInstance Win32_PnPEntity | "
        "Where-Object { $_.PNPDeviceID -match 'VID_1209&PID_564C' -and $_.Name -match 'COM\\d+' } | "
        "Select-Object -ExpandProperty Name"
    )
    try:
        out = subprocess.check_output(
            ["pwsh", "-NoProfile", "-Command", ps_cmd],
            text=True,
            stderr=subprocess.DEVNULL,
            timeout=5,
        )
        m = re.search(r"\((COM\d+)\)", out)
        if m:
            return m.group(1)
    except Exception:
        pass
    return None


class Win32Serial:
    """Minimal Win32 COM port wrapper using kernel32.dll (raises DTR=1 on open)."""
    GENERIC_READ = 0x80000000
    GENERIC_WRITE = 0x40000000
    OPEN_EXISTING = 3
    INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
    SETDTR = 5
    CLRDTR = 6
    SETRTS = 3
    # Explicit raw 8N1 binary mode: fBinary (bit 0) | DTR_CONTROL_ENABLE (bit 4) | RTS_CONTROL_ENABLE (bit 12).
    # Clears inherited fParity, fOutxCtsFlow, fOutxDsrFlow, fOutX, fInX, fErrorChar, fNull.
    CLEAN_BINARY_FBITS = 0x0001 | 0x0010 | 0x1000

    class COMMTIMEOUTS(ctypes.Structure):
        _fields_ = [
            ("ReadIntervalTimeout", wintypes.DWORD),
            ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
            ("ReadTotalTimeoutConstant", wintypes.DWORD),
            ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
            ("WriteTotalTimeoutConstant", wintypes.DWORD),
        ]

    class DCB(ctypes.Structure):
        _fields_ = [
            ("DCBlength", wintypes.DWORD),
            ("BaudRate", wintypes.DWORD),
            ("fBits", wintypes.DWORD),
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

    def __init__(self, port: str, baud: int = 115200, read_timeout_ms: int = 50, rx_buf_bytes: int = 262144):
        self.k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        self.k32.CreateFileW.restype = wintypes.HANDLE
        self.k32.CreateFileW.argtypes = [
            wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p,
            wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE,
        ]
        dev_path = f"\\\\.\\{port}"
        h = self.k32.CreateFileW(
            dev_path, self.GENERIC_READ | self.GENERIC_WRITE, 0, None, self.OPEN_EXISTING, 0, None
        )
        if h == self.INVALID_HANDLE_VALUE:
            raise OSError(f"Failed to open {port}: winerr={ctypes.get_last_error()}")
        self.h = h
        self.k32.SetupComm(self.h, rx_buf_bytes, 65536)

        dcb = self.DCB()
        dcb.DCBlength = ctypes.sizeof(dcb)
        self.k32.GetCommState(self.h, ctypes.byref(dcb))
        dcb.BaudRate = baud
        dcb.ByteSize = 8
        dcb.Parity = 0
        dcb.StopBits = 0
        dcb.fBits = self.CLEAN_BINARY_FBITS
        self.k32.SetCommState(self.h, ctypes.byref(dcb))

        # MAXDWORD interval + MAXDWORD multiplier + constant ms:
        # return immediately if any bytes are buffered, else wait up to read_timeout_ms for first byte.
        to = self.COMMTIMEOUTS(0xFFFFFFFF, 0xFFFFFFFF, max(1, int(read_timeout_ms)), 0, 500)
        self.k32.SetCommTimeouts(self.h, ctypes.byref(to))
        self.k32.EscapeCommFunction(self.h, self.SETDTR)
        self.k32.EscapeCommFunction(self.h, self.SETRTS)
        self._read_buf_size = 65536
        self._read_buf = ctypes.create_string_buffer(self._read_buf_size)

    def read(self, n: int = 4096) -> bytes:
        if n > self._read_buf_size:
            self._read_buf = ctypes.create_string_buffer(n)
            self._read_buf_size = n
        got = wintypes.DWORD(0)
        ok = self.k32.ReadFile(self.h, self._read_buf, n, ctypes.byref(got), None)
        if not ok:
            raise OSError(f"ReadFile failed: winerr={ctypes.get_last_error()}")
        return self._read_buf.raw[: got.value]

    def write(self, data: bytes) -> int:
        sent = wintypes.DWORD(0)
        ok = self.k32.WriteFile(self.h, data, len(data), ctypes.byref(sent), None)
        if not ok:
            raise OSError(f"WriteFile failed: winerr={ctypes.get_last_error()}")
        return sent.value

    def close(self) -> None:
        if getattr(self, "h", None):
            self.k32.CloseHandle(self.h)
            self.h = None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", default="", help="Explicit COM port (e.g. COM7); auto-detects VID=1209 PID=564C if omitted")
    ap.add_argument("--out", type=Path, default=None, help="Output log file path")
    ap.add_argument("--wait-sec", type=int, default=120, help="Seconds to wait for COM port to appear")
    ap.add_argument("--duration", type=int, default=0, help="Optional capture duration in seconds (0 = until disconnect/Ctrl+C)")
    ap.add_argument("--send", action="append", default=[], help="Command(s) to send once connected (e.g. --send status)")
    ap.add_argument("--quiet", action="store_true", help="Write to file without echoing every line to stdout")
    args = ap.parse_args()

    out_path = args.out or Path(f"violin-usb-live-{datetime.now().strftime('%Y%m%d-%H%M%S')}.log")
    out_path.parent.mkdir(parents=True, exist_ok=True)

    port = args.port
    deadline = time.monotonic() + args.wait_sec
    if not port:
        print(f"[VIOLIN_LIVE] Waiting for USB CDC-ACM VID=1209 PID=564C (up to {args.wait_sec}s)...", flush=True)
        while time.monotonic() < deadline:
            port = find_violin_com_port() or ""
            if port:
                break
            time.sleep(0.5)
    if not port:
        print("[VIOLIN_LIVE] Timed out waiting for Violin USB CDC-ACM COM port.", file=sys.stderr)
        return 2

    print(f"[VIOLIN_LIVE] Connected on {port} -> saving to {out_path}", flush=True)
    ser = Win32Serial(port)
    cmd_q: queue.Queue[str] = queue.Queue()
    for c in args.send:
        cmd_q.put(c)

    if sys.stdin and sys.stdin.isatty() and args.duration == 0:
        def stdin_reader():
            for line in sys.stdin:
                cmd_q.put(line.strip())
        threading.Thread(target=stdin_reader, daemon=True).start()

    total_bytes = 0
    t_start = time.monotonic()
    try:
        with out_path.open("wb") as lf:
            while True:
                while not cmd_q.empty():
                    c = cmd_q.get_nowait()
                    if c in ("quit", "exit"):
                        return 0
                    if c:
                        ser.write((c + "\n").encode("ascii", errors="ignore"))
                try:
                    chunk = ser.read(4096)
                except OSError as exc:
                    print(f"\n[VIOLIN_LIVE] Disconnected ({exc}). Captured {total_bytes} bytes -> {out_path}", flush=True)
                    break
                if chunk:
                    lf.write(chunk)
                    lf.flush()
                    total_bytes += len(chunk)
                    if not args.quiet:
                        sys.stdout.write(chunk.decode("utf-8", errors="replace"))
                        sys.stdout.flush()
                if args.duration > 0 and (time.monotonic() - t_start) >= args.duration:
                    print(f"\n[VIOLIN_LIVE] Duration {args.duration}s reached. Captured {total_bytes} bytes -> {out_path}", flush=True)
                    break
    except KeyboardInterrupt:
        print(f"\n[VIOLIN_LIVE] Stopped by user. Captured {total_bytes} bytes -> {out_path}", flush=True)
    finally:
        ser.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
