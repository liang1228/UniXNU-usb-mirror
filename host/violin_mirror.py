#!/usr/bin/env python3
"""Zero-dependency Windows USB-C Live Screen Mirror + Touch/Button Controller
for Xiaomi Pad 7S Pro (violin / XRING O1).

Browser viewer: http://127.0.0.1:8765/

Reuses:
  - Win32Serial + VID=1209/PID=564C auto-detect from violin_live_log.py (no pyserial needed)
  - Self-contained ScreenWire, ScreenStore, ScreenControl, ScreenViewer from host/debug_screen.py

Usage:
  python host/violin_mirror.py
  python host/violin_mirror.py --port COM4 --max-size 1264 --max-fps 10
  python host/violin_mirror.py --log out/live-mirror/usb-live.log --print-log
"""
import argparse
import binascii
from collections import deque
from datetime import datetime, timezone
from http.server import ThreadingHTTPServer
import json
import queue
import re
import struct
import sys
import threading
import time
import zlib
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import debug_screen  # noqa: E402
from violin_live_log import Win32Serial, find_violin_com_port  # noqa: E402


VIEWER_ADDRESS = ('127.0.0.1', 8765)
VIEWER_URL = f'http://{VIEWER_ADDRESS[0]}:{VIEWER_ADDRESS[1]}/'
INPUT_REPLY = re.compile(r'GIULIA INPUT: available=[01] touch=[01] keyboard=[01] buttons=[01]$')
USB_STATUS = re.compile(
    r'\[VIOLIN_USB_CMD\] cfg=(\d+) dtr=(\d+) spd=(\d+) tx=\d+/\d+ rx=\d+/\d+ '
    r'log=\d+/\d+ scr=(\d+) fr=(\d+) cap_us=(\d+) touch=(\d+) btn=(\d+) err=(\d+)$'
)


class MirrorControl(debug_screen.ScreenControl):
    """Interpret CDC replies that can follow an unterminated console message."""

    def __init__(self, store):
        super().__init__(store)
        self.status_sequence = 0

    def observe(self, line):
        status = USB_STATUS.search(line)
        if status:
            fields = dict(zip(('configured', 'dtr', 'speed', 'streaming', 'frames',
                               'capture_us', 'touch', 'buttons', 'errors'), map(int, status.groups())))
            self.status_sequence += 1
            self.store.update(usb_status=dict(fields, sequence=self.status_sequence))
        reply = INPUT_REPLY.search(line)
        if reply:
            line = reply[0]
        elif 'GIULIA SCREEN: ' in line:
            line = line[line.rfind('GIULIA SCREEN: '):]
        super().observe(line)
        return line

    def handle(self, payload):
        if not isinstance(payload, dict) or payload.get('action') != 'telemetry':
            return super().handle(payload)
        with self.lock:
            if self.connection != 'diagnostic' or len(self.queue) >= self.LIMIT:
                raise ValueError('USB telemetry is temporarily unavailable.')
            if 'status' not in self.queue:
                self.queue.append('status')
            return {'queued': True}


def fast_rgb565_png(width, height, pixels):
    """Chunked RGB565->PNG encoder byte-identical to debug_screen.rgb565_png,
    avoiding multi-millisecond Python GIL stalls on full-frame bigint operations."""
    if (not 1 <= width <= debug_screen.MAX_WIDTH or
            not 1 <= height <= debug_screen.MAX_HEIGHT or
            len(pixels) != width * height * 2):
        raise ValueError('Invalid screen dimensions/pixel length')
    red = debug_screen._RED
    green_hi = debug_screen._GREEN_HIGH
    green_lo = debug_screen._GREEN_LOW
    blue = debug_screen._BLUE
    row_in = width * 2
    row_out = width * 3
    comp = zlib.compressobj(3)
    idat = bytearray()
    for y0 in range(0, height, 16):
        y1 = min(height, y0 + 16)
        rows = y1 - y0
        sl = pixels[y0 * row_in: y1 * row_in]
        low, high = sl[::2], sl[1::2]
        count = width * rows
        rgb = bytearray(count * 3)
        rgb[::3] = high.translate(red)
        gh = int.from_bytes(high.translate(green_hi), 'little')
        gl = int.from_bytes(low.translate(green_lo), 'little')
        rgb[1::3] = (gh | gl).to_bytes(count, 'little')
        rgb[2::3] = low.translate(blue)
        scan = b''.join(b'\0' + rgb[off:off + row_out] for off in range(0, len(rgb), row_out))
        idat.extend(comp.compress(scan))
    idat.extend(comp.flush())

    def chunk(name, data):
        return struct.pack('>I', len(data)) + name + data + struct.pack('>I', binascii.crc32(name + data))

    return (b'\x89PNG\r\n\x1a\n' +
            chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)) +
            chunk(b'IDAT', bytes(idat)) +
            chunk(b'IEND', b''))


class FastScreenStore(debug_screen.ScreenStore):
    """ScreenStore using chunked low-GIL PNG encoding and lock-free NTFS archival."""

    def receive(self, frame):
        frame_id, snapshot, width, height, pixels = frame
        png = fast_rgb565_png(width, height, pixels)
        latest = self.directory / 'latest.png'
        with self.lock:
            self.png = png
            self.info.update({
                'frames': self.info['frames'] + 1,
                'frame_id': frame_id,
                'width': width,
                'height': height,
                'snapshot': bool(snapshot),
                'received_utc': datetime.now(timezone.utc).isoformat(),
                'state': 'snapshot received' if snapshot else 'live frame received',
                'latest_png': str(latest.resolve()),
                'source': 'actual panel framebuffer, aspect-preserving point sampling, RGB565',
            })
        if snapshot or time.monotonic() - self.last_archive_at >= self.archive_interval:
            self.archive_latest(snapshot_id=frame_id if snapshot else None)
        return latest

    def archive_latest(self, snapshot_id=None):
        with self.lock:
            png = self.png
            if png is None:
                return
            info_snapshot = dict(self.info)
            info_snapshot.pop('archive_error', None)
        self.last_archive_at = time.monotonic()
        try:
            self.directory.mkdir(exist_ok=True)
            if snapshot_id is not None:
                (self.directory / f'screen-{snapshot_id:08x}.png').write_bytes(png)
            temporary = self.directory / 'latest.tmp'
            temporary.write_bytes(png)
            temporary.replace(self.directory / 'latest.png')
            info_tmp = self.directory / 'screen.json.tmp'
            info_tmp.write_text(json.dumps(info_snapshot, indent=2), encoding='utf-8')
            info_tmp.replace(self.directory / 'screen.json')
            with self.lock:
                self.info.pop('archive_error', None)
        except OSError as error:
            self.update(archive_error=str(error))


class FramePublisher:
    """Keep serial reads and input writes independent of PNG encoding and disk I/O."""

    def __init__(self, store):
        self.store = store
        self.condition = threading.Condition()
        self.latest = None
        self.snapshots = deque()
        self.frames = 0
        self.dropped = 0
        self.closing = False
        self.worker = threading.Thread(target=self.run, name='mirror-png')
        self.worker.start()

    def submit(self, frame):
        with self.condition:
            if frame[1]:
                # One-shot captures must survive live-frame coalescing.
                self.condition.wait_for(lambda: len(self.snapshots) < 8)
                self.snapshots.append(frame)
            else:
                self.frames += 1
                self.dropped += int(self.latest is not None)
                self.latest = frame
            self.condition.notify()

    def run(self):
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.closing or self.snapshots or self.latest is not None)
                if self.snapshots:
                    frame = self.snapshots.popleft()
                    # Never display a live frame older than the snapshot after it.
                    if self.latest is not None:
                        delta = (frame[0] - self.latest[0]) & 0xFFFFFFFF
                        if delta < 0x80000000:
                            self.latest = None
                            self.dropped += 1
                    wire_frames, preview_drops = self.frames, self.dropped
                    self.condition.notify_all()
                elif self.latest is not None:
                    frame, self.latest = self.latest, None
                    wire_frames, preview_drops = self.frames, self.dropped
                else:
                    return
            self.store.update(wire_frames=wire_frames, preview_drops=preview_drops)
            try:
                self.store.receive(frame)
            except OSError as exc:
                self.store.update(preview_error=str(exc))

    def close(self):
        with self.condition:
            self.closing = True
            wire_frames, preview_drops = self.frames, self.dropped
            self.condition.notify()
        self.worker.join()
        self.store.update(wire_frames=wire_frames, preview_drops=preview_drops)
        self.store.archive_latest()


def write_command(ser, command):
    data = (command + '\r\n').encode('utf-8')
    if ser.write(data) != len(data):
        raise OSError('Short USB command write')


def _stdin_reader(cmd_q: "queue.Queue[str]", stop_ev: threading.Event) -> None:
    while not stop_ev.is_set():
        try:
            line = sys.stdin.readline()
        except Exception:
            break
        if not line:
            break
        s = line.strip()
        if s:
            cmd_q.put(s)


class ViewerBindError(RuntimeError):
    pass


class MirrorHTTPServer(ThreadingHTTPServer):
    # Winsock SO_REUSEADDR can bind over another listener on the same port.
    allow_reuse_address = sys.platform != 'win32'


def start_viewer(store, control=None):
    # Reuse the upstream handler and its control token, then publish the fixed URL.
    viewer = debug_screen.ScreenViewer(store, control)
    handler = viewer.server.RequestHandlerClass
    viewer.close()
    try:
        viewer.server = MirrorHTTPServer(VIEWER_ADDRESS, handler)
    except OSError as error:
        raise ViewerBindError(f'Cannot listen at {VIEWER_URL} ({error})') from error
    viewer.thread = threading.Thread(target=viewer.server.serve_forever, daemon=True)
    viewer.thread.start()
    viewer.url = VIEWER_URL
    return viewer


def run_mirror(args: argparse.Namespace, *, stop_event=None, viewer_ready=None, find_port=None) -> int:
    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    log_path = Path(args.log).resolve() if args.log else (out_dir / "usb-live.log")
    log_path.parent.mkdir(parents=True, exist_ok=True)

    store = FastScreenStore(out_dir, archive_interval=1.0)
    control = MirrorControl(store)
    viewer = start_viewer(store, control)
    print(f"[VIOLIN_MIRROR] Browser viewer: {viewer.url}", flush=True)
    print(f"[VIOLIN_MIRROR] Frames dir:     {out_dir}", flush=True)
    print(f"[VIOLIN_MIRROR] Console log:    {log_path}", flush=True)
    if not args.no_browser:
        viewer.open()
    publisher = FramePublisher(store)

    stop_ev = stop_event if stop_event is not None else threading.Event()
    find_port = find_port or find_violin_com_port
    stdin_q: "queue.Queue[str]" = queue.Queue()
    if stop_event is None and sys.stdin and sys.stdin.isatty():
        t_in = threading.Thread(target=_stdin_reader, args=(stdin_q, stop_ev), daemon=True)
        t_in.start()
        print("[VIOLIN_MIRROR] Interactive terminal ready (type: status | screen.snapshot | reboot.fastboot | reboot.android | quit)", flush=True)

    wire = debug_screen.ScreenWire()
    ser = None
    line_buf = ""
    total_log_bytes = wire_errors = connection_id = 0
    stream_stopped = False
    last_status_req = 0.0

    try:
        if viewer_ready is not None:
            viewer_ready(viewer)
        with open(log_path, "ab") as log_fp:
            while not stop_ev.is_set():
                if ser is None:
                    port = args.port or find_port()
                    if stop_ev.is_set():
                        break
                    if not port:
                        control.set_connection("disconnected")
                        store.update(input_status="Waiting for USB-C COM port (VID=1209 PID=564C)")
                        stop_ev.wait(0.5)
                        continue
                    try:
                        ser = Win32Serial(port, read_timeout_ms=10)
                    except OSError as exc:
                        control.set_connection("disconnected")
                        store.update(input_status=f"Open {port} failed: {exc}")
                        stop_ev.wait(0.5)
                        continue
                    print(f"[VIOLIN_MIRROR] Connected to {port}", flush=True)
                    wire = debug_screen.ScreenWire()
                    line_buf = ""
                    connection_id += 1
                    stream_stopped = False
                    store.update(connection_id=connection_id, connection_start_wire_frames=publisher.frames,
                                 usb_status=None, wire_errors=wire_errors, stream_stopped=False)
                    control.set_connection("diagnostic")
                    # Query input readiness and configure/start live screen stream
                    init_cmds = [
                        "input.status",
                        f"screen.configure {args.max_size} {args.max_fps}",
                    ]
                    if not args.no_autostart:
                        init_cmds.append("screen.start")
                    try:
                        for c in init_cmds:
                            write_command(ser, c)
                    except OSError as exc:
                        print(f"[VIOLIN_MIRROR] Initialization failed: {exc}", flush=True)
                        ser.close()
                        ser = None
                        control.set_connection("disconnected")
                        continue
                    last_status_req = time.monotonic()

                # 1. Drain user CLI commands
                while True:
                    try:
                        ucmd = stdin_q.get_nowait()
                    except queue.Empty:
                        break
                    if ucmd in ("quit", "exit"):
                        stop_ev.set()
                        break
                    if ucmd == "open":
                        viewer.open()
                        continue
                    try:
                        write_command(ser, ucmd)
                    except OSError:
                        ser.close()
                        ser = None
                        control.set_connection("disconnected")
                        break
                if stop_ev.is_set() or ser is None:
                    continue

                # 2. Drain queued ScreenControl commands (touch/button/configure/keepalive)
                # Poll up to 16 commands per cycle so mouse drags stay silky smooth
                for _ in range(16):
                    cmd = control.poll()
                    if cmd is None:
                        break
                    try:
                        write_command(ser, cmd)
                    except OSError:
                        ser.close()
                        ser = None
                        control.set_connection("disconnected")
                        break
                if ser is None:
                    continue

                # Periodically re-query input.status until HID drivers report ready
                now = time.monotonic()
                if not control.available and (now - last_status_req) >= 2.0:
                    last_status_req = now
                    try:
                        write_command(ser, "input.status")
                    except OSError:
                        ser.close()
                        ser = None
                        control.set_connection("disconnected")
                        continue

                # 3. Read Bulk IN stream and separate GSC1 frames from UTF-8 logs
                try:
                    chunk = ser.read(65536)
                except OSError as exc:
                    print(f"\n[VIOLIN_MIRROR] Disconnected ({exc}); waiting to reconnect...", flush=True)
                    ser.close()
                    ser = None
                    control.set_connection("disconnected")
                    continue

                if not chunk:
                    continue

                errors_before = wire.errors
                logs, frames = wire.feed(chunk)
                if wire.errors != errors_before:
                    wire_errors += wire.errors - errors_before
                    store.update(wire_errors=wire_errors)
                if logs:
                    log_fp.write(logs)
                    log_fp.flush()
                    total_log_bytes += len(logs)
                    text = logs.decode("utf-8", errors="replace")
                    if args.print_log:
                        sys.stdout.write(text)
                        sys.stdout.flush()
                    line_buf += text
                    while "\n" in line_buf:
                        raw_line, line_buf = line_buf.split("\n", 1)
                        clean = raw_line.rstrip("\r")
                        clean = control.observe(clean)
                        if not args.print_log and (
                            clean.startswith("GIULIA ") or clean.startswith("[VIOLIN_USB_CMD]")
                        ):
                            print(clean, flush=True)
                    line_buf = line_buf[-4096:]

                if wire.last_event == 'stop':
                    if not stream_stopped:
                        stream_stopped = True
                        store.update(stream_stopped=True)
                elif any(not frame[1] for frame in frames):
                    if stream_stopped:
                        stream_stopped = False
                        store.update(stream_stopped=False)
                for fr in frames:
                    publisher.submit(fr)

    except KeyboardInterrupt:
        print("\n[VIOLIN_MIRROR] Stopping...", flush=True)
    finally:
        stop_ev.set()
        cleanup = {'serial_opened': connection_id > 0, 'input_release_sent': False, 'stream_stop_confirmed': False}
        if ser is not None:
            try:
                write_command(ser, "input.release\r\nscreen.stop")
                cleanup['input_release_sent'] = True
                if stop_event is not None:
                    previous_stops = wire.stops
                    deadline = time.monotonic() + 2
                    while wire.stops == previous_stops and time.monotonic() < deadline:
                        wire.feed(ser.read(65536))
                    cleanup['stream_stop_confirmed'] = wire.stops > previous_stops
            except OSError as exc:
                cleanup['error'] = str(exc)
            finally:
                ser.close()
        control.shutdown()
        store.update(shutdown=cleanup)
        publisher.close()
        viewer.close()
        print(f"[VIOLIN_MIRROR] Done. Saved {total_log_bytes} B logs to {log_path}", flush=True)
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", default=None, help="Explicit COM port (e.g. COM4); auto-detects VID=1209 PID=564C if omitted")
    ap.add_argument("--max-size", type=int, choices=range(160, 2781), metavar='160..2780', default=480,
                    help="Initial long-edge size (default 480 for lower USB traffic)")
    ap.add_argument("--max-fps", type=int, choices=range(1, 31), metavar='1..30', default=30,
                    help="Initial FPS ceiling (default 30, actual FPS depends on USB throughput)")
    ap.add_argument("--out-dir", default=str(ROOT / "out/live-mirror"), help="Directory for latest.png & snapshots")
    ap.add_argument("--log", default=None, help="Path to save separated USB console log (default: <out-dir>/usb-live.log)")
    ap.add_argument("--print-log", action="store_true", help="Also echo all kernel console logs to stdout")
    ap.add_argument("--no-browser", action="store_true", help="Do not auto-open browser window")
    ap.add_argument("--no-autostart", action="store_true", help="Connect without sending screen.start automatically")
    args = ap.parse_args()
    try:
        return run_mirror(args)
    except ViewerBindError as error:
        print(f'[VIOLIN_MIRROR] {error}', file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
