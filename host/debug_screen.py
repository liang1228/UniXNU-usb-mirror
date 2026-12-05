# SPDX-License-Identifier: BSD-2-Clause-Patent
# Derived from UniXNU/UniXNU scripts/debug_screen.py with GSC2 tile-delta + RLE565
# decoding, zero-dep RFC 6455 WebSocket push/control, multi-touch input, and lazy PNG.
"""Bounded GSC1/GSC2 stream decoder, PNG writer, and localhost WebSocket+HTTP viewer."""
import base64
import binascii
from collections import deque
from datetime import datetime, timezone
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import re
import secrets
import socket
import struct
import sys
import threading
import time
from urllib.parse import parse_qs
import webbrowser
import zlib

MAGIC = b'\0GSC1\r\n\x1a'
MAGIC2 = b'\0GSC2\r\n\x1a'
HEADER = struct.Struct('<8sIIHHIIIIII')
HEADER2 = struct.Struct('<8sIBBHHHHHII')
MAX_WIDTH, MAX_HEIGHT = 1264, 2780
MAX_WIDTH_V2, MAX_HEIGHT_V2 = 1920, 2780
MAX_BYTES = MAX_WIDTH * MAX_HEIGHT * 2
MAX_BYTES_V2 = MAX_WIDTH_V2 * MAX_HEIGHT_V2 * 2
MAX_CHUNK = 1024
MAX_TILE_BYTES = 64 * 32 * 2
SHELL_BEGIN = b'\r\nGIULIA SHELL BEGIN\r\n'
SHELL_END = b'\r\nGIULIA SHELL END\r\n'

GSC2_PKT_FRAME_BEGIN = 0
GSC2_PKT_TILE_RAW = 1
GSC2_PKT_TILE_RLE565 = 2
GSC2_PKT_FRAME_END = 3
GSC2_PKT_STREAM_STOP = 4
GSC2_PKT_PAD = 5

GSC2_FLAG_SNAPSHOT = 1
GSC2_FLAG_KEYFRAME = 2
GSC2_FLAG_BOX_FILTER = 4

WS_MAGIC_GUID = b'258EAFA5-E914-47DA-95CA-C5AB0DC85B11'
WS_FRAME_MAGIC = b'VFM2'
WS_FRAME_HDR = struct.Struct('<4sIIHHBBHHH')
WS_TILE_HDR = struct.Struct('<BBHHHHI')


def decode_rle565(src: bytes, pixel_count: int) -> bytes:
    """Decode GSC2 RLE565 + 64-entry hash-cache token stream into little-endian RGB565."""
    if pixel_count <= 0:
        raise ValueError('Invalid pixel count')
    cache = [0] * 64
    out = bytearray(pixel_count * 2)
    pos = 0
    src_len = len(src)
    out_px = 0
    mv = memoryview(src)
    while pos < src_len and out_px < pixel_count:
        ctrl = src[pos]
        pos += 1
        if ctrl < 0x80:
            n = ctrl + 1
            if pos + 2 > src_len or out_px + n > pixel_count:
                raise ValueError('Truncated RLE565 run')
            lo = src[pos]
            hi = src[pos + 1]
            pos += 2
            px = lo | (hi << 8)
            cache[((px * 0x9E37) >> 10) & 0x3F] = px
            pair = bytes((lo, hi))
            start = out_px * 2
            out[start:start + n * 2] = pair * n
            out_px += n
        elif ctrl < 0xC0:
            n = (ctrl & 0x3F) + 1
            nbytes = n * 2
            if pos + nbytes > src_len or out_px + n > pixel_count:
                raise ValueError('Truncated RLE565 literal')
            start = out_px * 2
            out[start:start + nbytes] = mv[pos:pos + nbytes]
            for k in range(n):
                lo = src[pos + k * 2]
                hi = src[pos + k * 2 + 1]
                px = lo | (hi << 8)
                cache[((px * 0x9E37) >> 10) & 0x3F] = px
            pos += nbytes
            out_px += n
        else:
            px = cache[ctrl & 0x3F]
            off = out_px * 2
            out[off] = px & 0xFF
            out[off + 1] = (px >> 8) & 0xFF
            out_px += 1
    if pos != src_len or out_px != pixel_count:
        raise ValueError(f'RLE565 length mismatch (pos={pos}/{src_len}, px={out_px}/{pixel_count})')
    return bytes(out)


class DecodedFrame(tuple):
    """5-tuple (frame_id, snapshot, width, height, pixels) with optional GSC2 tile metadata."""

    def __new__(cls, frame_id, snapshot, width, height, pixels, *,
                proto=1, flags=0, tiles=None, dirty_tiles=0, cap_us=0, wire_bytes=0):
        obj = super().__new__(cls, (frame_id, snapshot, width, height, pixels))
        obj.proto = proto
        obj.flags = flags
        obj.tiles = tiles
        obj.dirty_tiles = dirty_tiles
        obj.cap_us = cap_us
        obj.wire_bytes = wire_bytes
        return obj


class ScreenWire:
    """Remove GSC1 & GSC2 binary screen packets before UTF-8/PTY parsing, preserving log bytes.

    Headers and payloads have separate IEEE CRC32 checksums. Malformed headers enter
    bounded resynchronization until the next verified GSC1/GSC2 header.
    """
    def __init__(self, *, assemble_gsc2_pixels: bool = True):
        self.pending = bytearray()
        self.frame = None
        self.identity = None
        self.errors = 0
        self.quarantine = False
        self.shell = False
        self.stops = 0
        self.last_event = None
        self.assemble_gsc2_pixels = assemble_gsc2_pixels
        # GSC2 incremental canvas & active frame assembly
        self._g2_canvas = bytearray()
        self._g2_w = 0
        self._g2_h = 0
        self._g2_fid = 0
        self._g2_flags = 0
        self._g2_expected_dirty = 0
        self._g2_tiles = None
        self._g2_wire_bytes = 0
        self._g2_bad_fid = 0
        self.needs_keyframe = False

    def _decode_gsc2_tile(self, codec, tw, th, payload):
        raw = decode_rle565(payload, tw * th) if codec == GSC2_PKT_TILE_RLE565 else payload
        if len(raw) != tw * th * 2:
            raise ValueError('Tile pixel size mismatch')
        return raw

    def _blit_gsc2_tile(self, x, y, tw, th, raw):
        stride = self._g2_w * 2
        row_bytes = tw * 2
        mv_raw = memoryview(raw)
        for r in range(th):
            dst_off = (y + r) * stride + x * 2
            src_off = r * row_bytes
            self._g2_canvas[dst_off:dst_off + row_bytes] = mv_raw[src_off:src_off + row_bytes]

    def _find_next_marker(self):
        at1 = self.pending.find(MAGIC)
        at2 = self.pending.find(MAGIC2)
        if at1 < 0:
            return at2, 2 if at2 >= 0 else 0
        if at2 < 0 or at1 < at2:
            return at1, 1
        return at2, 2

    def feed(self, data):
        self.last_event = None
        self.pending.extend(data)
        logs = bytearray()
        frames = []
        while self.pending:
            if self.shell:
                end = self.pending.find(SHELL_END)
                if end >= 0:
                    logs.extend(self.pending[:end + len(SHELL_END)])
                    del self.pending[:end + len(SHELL_END)]
                    self.shell = False
                    continue
                keep = 0
                for n in range(1, min(len(SHELL_END), len(self.pending) + 1)):
                    if self.pending[-n:] == SHELL_END[:n]:
                        keep = n
                ready = len(self.pending) - keep
                logs.extend(self.pending[:ready])
                del self.pending[:ready]
                break
            at, proto = self._find_next_marker()
            shell_at = self.pending.find(SHELL_BEGIN) if not self.quarantine else -1
            if shell_at >= 0 and (at < 0 or shell_at < at):
                logs.extend(self.pending[:shell_at + len(SHELL_BEGIN)])
                del self.pending[:shell_at + len(SHELL_BEGIN)]
                self.shell = True
                continue
            if at < 0:
                keep = 0
                markers = (MAGIC, MAGIC2, SHELL_BEGIN) if not self.quarantine else (MAGIC, MAGIC2)
                for marker in markers:
                    for n in range(1, min(len(marker), len(self.pending) + 1)):
                        if self.pending[-n:] == marker[:n]:
                            keep = max(keep, n)
                ready = len(self.pending) - keep
                if not self.quarantine:
                    logs.extend(self.pending[:ready])
                del self.pending[:ready]
                break
            if at:
                if not self.quarantine:
                    logs.extend(self.pending[:at])
                del self.pending[:at]

            if proto == 1:
                if len(self.pending) < HEADER.size:
                    break
                _, frame_id, flags, width, height, total, offset, size, crc, frame_crc, header_crc = HEADER.unpack_from(self.pending)
                control = flags == 2 and not any((width, height, total, offset, size, crc, frame_crc))
                valid = (frame_id and (control or (flags in (0, 1) and 1 <= width <= MAX_WIDTH and
                         1 <= height <= MAX_HEIGHT and total == width * height * 2 and
                         total <= MAX_BYTES and 1 <= size <= MAX_CHUNK and
                         offset <= total and size <= total - offset)) and
                         binascii.crc32(self.pending[8:40]) == header_crc)
                if not valid:
                    self.errors += 1
                    self.frame = self.identity = None
                    self.quarantine = True
                    del self.pending[0]
                    continue
                if len(self.pending) < HEADER.size + size:
                    break
                payload = bytes(self.pending[HEADER.size:HEADER.size + size])
                del self.pending[:HEADER.size + size]
                self.quarantine = False
                if control:
                    self.frame = self.identity = None
                    self.stops += 1
                    self.last_event = 'stop'
                    continue
                if binascii.crc32(payload) != crc:
                    self.errors += 1
                    self.frame = self.identity = None
                    self.quarantine = True
                    continue
                identity = (frame_id, flags, width, height, total, frame_crc)
                if offset == 0:
                    self.identity, self.frame = identity, bytearray()
                if self.identity != identity or self.frame is None or offset != len(self.frame):
                    self.errors += 1
                    self.frame = self.identity = None
                    continue
                self.frame.extend(payload)
                if len(self.frame) == total:
                    if binascii.crc32(self.frame) == frame_crc:
                        px = bytes(self.frame)
                        frames.append(DecodedFrame(
                            frame_id, flags, width, height, px,
                            proto=1, flags=flags, wire_bytes=total,
                        ))
                        self.last_event = 'frame'
                    else:
                        self.errors += 1
                    self.frame = self.identity = None
                continue

            # proto == 2 (GSC2)
            if len(self.pending) < HEADER2.size:
                break
            _, frame_id, pkt_type, flags, x, y, w, h, pay_len, pay_crc, hdr_crc = HEADER2.unpack_from(self.pending)
            valid = (frame_id != 0 and pkt_type <= GSC2_PKT_PAD and pay_len <= MAX_TILE_BYTES and
                     binascii.crc32(self.pending[8:28]) == hdr_crc)
            if not valid:
                self.errors += 1
                self._g2_tiles = None
                self.needs_keyframe = True
                self.quarantine = True
                del self.pending[0]
                continue
            if len(self.pending) < HEADER2.size + pay_len:
                break
            payload = bytes(self.pending[HEADER2.size:HEADER2.size + pay_len]) if pay_len else b''
            del self.pending[:HEADER2.size + pay_len]
            self.quarantine = False
            if pay_len and binascii.crc32(payload) != pay_crc:
                self.errors += 1
                self._g2_tiles = None
                self.needs_keyframe = True
                self.quarantine = True
                continue
            if pkt_type == GSC2_PKT_PAD:
                continue
            if pkt_type == GSC2_PKT_STREAM_STOP:
                self._g2_tiles = None
                self.stops += 1
                self.last_event = 'stop'
                continue
            if pkt_type == GSC2_PKT_FRAME_BEGIN:
                if not (1 <= x <= MAX_WIDTH_V2 and 1 <= y <= MAX_HEIGHT_V2 and x * y * 2 <= MAX_BYTES_V2):
                    self.errors += 1
                    self._g2_tiles = None
                    self.needs_keyframe = True
                    continue
                if x != self._g2_w or y != self._g2_h or len(self._g2_canvas) != x * y * 2:
                    self._g2_w, self._g2_h = x, y
                    self._g2_canvas = bytearray(x * y * 2)
                self._g2_fid = frame_id
                self._g2_flags = flags
                self._g2_expected_dirty = w
                self._g2_tiles = []
                self._g2_wire_bytes = HEADER2.size
                self._g2_bad_fid = 0
                continue
            if pkt_type in (GSC2_PKT_TILE_RAW, GSC2_PKT_TILE_RLE565):
                if (self._g2_tiles is None or frame_id != self._g2_fid or
                        w == 0 or h == 0 or w > 64 or h > 32 or
                        x + w > self._g2_w or y + h > self._g2_h):
                    if frame_id != self._g2_bad_fid:
                        self.errors += 1
                        self._g2_bad_fid = frame_id
                    self._g2_tiles = None
                    self.needs_keyframe = True
                    continue
                # Buffer tile without mutating _g2_canvas until FRAME_END verifies complete delivery.
                self._g2_tiles.append((pkt_type, x, y, w, h, payload))
                self._g2_wire_bytes += HEADER2.size + pay_len
                continue
            if pkt_type == GSC2_PKT_FRAME_END:
                if (self._g2_tiles is None or frame_id != self._g2_fid or
                        x != self._g2_w or y != self._g2_h or
                        len(self._g2_tiles) != self._g2_expected_dirty):
                    if frame_id != self._g2_bad_fid:
                        self.errors += 1
                        self._g2_bad_fid = frame_id
                    self._g2_tiles = None
                    self.needs_keyframe = True
                    continue
                if self.assemble_gsc2_pixels and self._g2_tiles:
                    try:
                        decoded = [
                            (tx, ty, tw, th, self._decode_gsc2_tile(pt, tw, th, pay))
                            for pt, tx, ty, tw, th, pay in self._g2_tiles
                        ]
                    except ValueError:
                        if frame_id != self._g2_bad_fid:
                            self.errors += 1
                            self._g2_bad_fid = frame_id
                        self._g2_tiles = None
                        self.needs_keyframe = True
                        continue
                    for tx, ty, tw, th, raw in decoded:
                        self._blit_gsc2_tile(tx, ty, tw, th, raw)
                self._g2_wire_bytes += HEADER2.size
                px_out = bytes(self._g2_canvas) if self.assemble_gsc2_pixels else None
                snap = 1 if (flags & GSC2_FLAG_SNAPSHOT) else 0
                if flags & GSC2_FLAG_KEYFRAME:
                    self.needs_keyframe = False
                frames.append(DecodedFrame(
                    frame_id, snap, self._g2_w, self._g2_h, px_out,
                    proto=2, flags=flags, tiles=self._g2_tiles,
                    dirty_tiles=len(self._g2_tiles), cap_us=h,
                    wire_bytes=self._g2_wire_bytes,
                ))
                self._g2_tiles = None
                self.last_event = 'frame'
        return bytes(logs), frames


def rgb565_png(width, height, pixels):
    if not 1 <= width <= MAX_WIDTH_V2 or not 1 <= height <= MAX_HEIGHT_V2 or len(pixels) != width * height * 2:
        raise ValueError('Invalid screen dimensions/pixel length')
    low, high = pixels[::2], pixels[1::2]
    count = width * height
    rgb = bytearray(count * 3)
    rgb[::3] = high.translate(_RED)
    # Green's two halves span the input bytes. Their expanded bit masks do not overlap.
    green_high = int.from_bytes(high.translate(_GREEN_HIGH), 'little')
    green_low = int.from_bytes(low.translate(_GREEN_LOW), 'little')
    rgb[1::3] = (green_high | green_low).to_bytes(count, 'little')
    rgb[2::3] = low.translate(_BLUE)
    row_bytes = width * 3
    scanlines = b''.join(b'\0' + rgb[offset:offset + row_bytes]
                         for offset in range(0, len(rgb), row_bytes))
    def chunk(name, data):
        return struct.pack('>I', len(data)) + name + data + struct.pack('>I', binascii.crc32(name + data))
    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)) +
            chunk(b'IDAT', zlib.compress(scanlines, 3)) + chunk(b'IEND', b''))


_RED = bytes((value & 0xf8) | (value >> 5) for value in range(256))
_GREEN_HIGH = bytes(((value & 7) << 5) | ((value & 7) >> 1) for value in range(256))
_GREEN_LOW = bytes((value >> 5) << 2 for value in range(256))
_BLUE = bytes(((value & 31) << 3) | ((value & 31) >> 2) for value in range(256))


def pack_ws_frame(seq: int, frame) -> bytes:
    """Serialize a GSC1/GSC2 frame into the compact VFM2 binary WebSocket message."""
    frame_id, snapshot, width, height, pixels = frame
    proto = getattr(frame, 'proto', 1)
    flags = getattr(frame, 'flags', 1 if snapshot else 0)
    tiles = getattr(frame, 'tiles', None)
    cap_us = getattr(frame, 'cap_us', 0)

    if proto == 2 and tiles is not None:
        hdr = WS_FRAME_HDR.pack(
            WS_FRAME_MAGIC, seq & 0xFFFFFFFF, frame_id & 0xFFFFFFFF,
            width, height, 2, flags & 0xFF, len(tiles), min(65535, int(cap_us)), 0,
        )
        if not tiles:
            return hdr
        parts = [hdr]
        for codec, tx, ty, tw, th, payload in tiles:
            parts.append(WS_TILE_HDR.pack(codec, 0, tx, ty, tw, th, len(payload)))
            parts.append(payload)
        return b''.join(parts)

    # Full-frame RGB565 payload (GSC1 or initial WebSocket keyframe sync)
    hdr = WS_FRAME_HDR.pack(
        WS_FRAME_MAGIC, seq & 0xFFFFFFFF, frame_id & 0xFFFFFFFF,
        width, height, 1, flags & 0xFF, 1, min(65535, int(cap_us)), 0,
    )
    return hdr + WS_TILE_HDR.pack(GSC2_PKT_TILE_RAW, 0, 0, 0, width, height, len(pixels)) + pixels


class ScreenStore:
    def __init__(self, directory, archive_interval=0):
        self.directory = Path(directory)
        self.archive_interval = archive_interval
        self.last_archive_at = float('-inf')
        self.lock = threading.Lock()
        self.png = None
        self.raw_pixels = None
        self.raw_dims = (0, 0)
        self.raw_frame_id = 0
        self.info = {'frames': 0, 'state': 'waiting for a real framebuffer frame'}
        self._ws_listeners = set()
        self._ws_lock = threading.Lock()

    def add_ws_listener(self, fn):
        with self._ws_lock:
            self._ws_listeners.add(fn)

    def remove_ws_listener(self, fn):
        with self._ws_lock:
            self._ws_listeners.discard(fn)

    def broadcast_ws(self, binary_payload: bytes):
        with self._ws_lock:
            listeners = tuple(self._ws_listeners)
        for fn in listeners:
            try:
                fn(binary_payload)
            except Exception:
                pass

    def get_png(self):
        with self.lock:
            if self.png is not None:
                return self.png
            raw, dims = self.raw_pixels, self.raw_dims
        if raw is None or dims[0] <= 0 or dims[1] <= 0:
            return None
        png = rgb565_png(dims[0], dims[1], raw)
        with self.lock:
            if self.raw_pixels is raw:
                self.png = png
        return png

    def update(self, **fields):
        with self.lock:
            self.info.update(fields)

    def _publish_info_locked(self):
        self.directory.mkdir(exist_ok=True)
        temporary = self.directory / 'screen.json.tmp'
        temporary.write_text(json.dumps(self.info, indent=2), encoding='utf-8')
        temporary.replace(self.directory / 'screen.json')

    def set_state(self, state):
        with self.lock:
            self.info['state'] = state
            try:
                self._publish_info_locked()
            except OSError as error:
                self.info['archive_error'] = str(error)

    def receive(self, frame):
        frame_id, snapshot, width, height, pixels = frame
        png = rgb565_png(width, height, pixels)
        latest = self.directory / 'latest.png'
        with self.lock:
            self.png = png
            self.raw_pixels = pixels
            self.raw_dims = (width, height)
            self.raw_frame_id = frame_id
            seq = self.info['frames'] + 1
            self.info.update({'frames': seq, 'frame_id': frame_id,
                         'width': width, 'height': height, 'snapshot': bool(snapshot),
                         'received_utc': datetime.now(timezone.utc).isoformat(),
                         'state': 'snapshot received' if snapshot else 'live frame received', 'latest_png': str(latest.resolve()),
                         'source': 'actual panel framebuffer, RGB565'})
        self.broadcast_ws(pack_ws_frame(seq, frame))
        if snapshot or time.monotonic() - self.last_archive_at >= self.archive_interval:
            self.archive_latest(snapshot_id=frame_id if snapshot else None)
        return latest

    def archive_latest(self, snapshot_id=None):
        png = self.get_png()
        if png is None:
            return
        self.last_archive_at = time.monotonic()
        try:
            self.directory.mkdir(exist_ok=True)
            if snapshot_id is not None:
                (self.directory / f'screen-{snapshot_id:08x}.png').write_bytes(png)
            temporary = self.directory / 'latest.tmp'
            temporary.write_bytes(png)
            temporary.replace(self.directory / 'latest.png')
            with self.lock:
                self.info.pop('archive_error', None)
                self._publish_info_locked()
        except OSError as error:
            self.update(archive_error=str(error))


def _integer(value, low, high, label):
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f'{label} must be an integer in {low}..{high}.')
    return value


def keyboard_usage(code):
    """KeyboardEvent.code to USB HID keyboard page; layout stays on the device."""
    if isinstance(code, str) and re.fullmatch(r'Key[A-Z]', code):
        return ord(code[-1]) - ord('A') + 4
    if isinstance(code, str) and re.fullmatch(r'Digit[0-9]', code):
        return 39 if code[-1] == '0' else 29 + int(code[-1])
    if isinstance(code, str) and re.fullmatch(r'F(?:[1-9]|1[0-2])', code):
        return 57 + int(code[1:])
    special = {'Enter': 40, 'Escape': 41, 'Backspace': 42, 'Tab': 43, 'Space': 44,
               'Minus': 45, 'Equal': 46, 'BracketLeft': 47, 'BracketRight': 48,
               'Backslash': 49, 'Semicolon': 51, 'Quote': 52, 'Backquote': 53,
               'Comma': 54, 'Period': 55, 'Slash': 56, 'CapsLock': 57,
               'PrintScreen': 70, 'ScrollLock': 71, 'Pause': 72, 'Insert': 73,
               'Home': 74, 'PageUp': 75, 'Delete': 76, 'End': 77, 'PageDown': 78,
               'ArrowRight': 79, 'ArrowLeft': 80, 'ArrowDown': 81, 'ArrowUp': 82,
               'NumLock': 83, 'NumpadDivide': 84, 'NumpadMultiply': 85,
               'NumpadSubtract': 86, 'NumpadAdd': 87, 'NumpadEnter': 88,
               'Numpad0': 98, 'NumpadDecimal': 99, 'ContextMenu': 101,
               'ControlLeft': 224, 'ShiftLeft': 225, 'AltLeft': 226, 'MetaLeft': 227,
               'ControlRight': 228, 'ShiftRight': 229, 'AltRight': 230, 'MetaRight': 231}
    if isinstance(code, str) and re.fullmatch(r'Numpad[1-9]', code):
        return 88 + int(code[-1])
    try:
        return special[code]
    except (KeyError, TypeError):
        raise ValueError('Unsupported physical keyboard key.') from None


class ScreenControl:
    """Bounded UI mailbox with instant TX wake notification and multi-touch support."""
    LIMIT = 128
    LEASE = 2.5

    def __init__(self, store):
        self.store = store
        self.lock = threading.Lock()
        self.tx_event = threading.Event()
        self.queue = deque()
        self.connection = 'diagnostic'
        self.available = False
        self.capabilities = {'touch': False, 'keyboard': False, 'buttons': False}
        self.enabled = False
        self.last_client = 0
        self.next_keepalive = 0
        self.touch_active = False
        self.proto = 2
        self.settings = {'max_size': 1280, 'max_fps': 60, 'control': False, 'proto': 2}
        self._publish('Waiting for the device input capability report')

    def _publish(self, message=None):
        fields = dict(connection=self.connection, input_available=self.available,
                      input_capabilities=dict(self.capabilities), settings=dict(self.settings))
        if message is not None:
            fields['input_status'] = message
        self.store.update(**fields)

    def _release(self):
        self.queue = deque(c for c in self.queue if not c.startswith('input.'))
        if self.available and self.connection == 'diagnostic':
            self.queue.appendleft('input.release')
            self.tx_event.set()
        self.touch_active = False

    def set_connection(self, connection):
        with self.lock:
            self.queue.clear()
            self.enabled = self.settings['control'] = False
            self.touch_active = False
            if connection != self.connection:
                self.available = False
                self.capabilities = dict.fromkeys(self.capabilities, False)
                self.next_keepalive = 0
                self.proto = 1
                self.settings['proto'] = 1
            self.connection = connection
            self._publish('Control paused: ' + connection)

    def shutdown(self):
        self.set_connection('disconnected')

    def observe(self, line):
        with self.lock:
            if line.startswith('GIULIA INPUT:'):
                values = dict(re.findall(r'(available|touch|keyboard|buttons)=([01])\b', line))
                if 'available' in values:
                    self.available = values['available'] == '1'
                    self.capabilities = {k: values.get(k) == '1' for k in self.capabilities}
                    if not self.available:
                        self._release()
                        self.enabled = self.settings['control'] = False
                self._publish(line)
            elif line.startswith('GIULIA SCREEN:'):
                size = re.search(r'max_size=(\d+)', line)
                fps = re.search(r'max_fps=(\d+)', line)
                proto = re.search(r'proto=(\d+)', line)
                changed = False
                if size and fps:
                    self.settings.update(max_size=int(size[1]), max_fps=int(fps[1]))
                    changed = True
                if proto:
                    self.proto = int(proto[1])
                    self.settings['proto'] = self.proto
                    changed = True
                if changed:
                    self._publish()
                if 'unavailable' in line or 'requires ' in line or 'invalid' in line:
                    self.store.set_state(line)

    def request_status(self):
        with self.lock:
            if self.connection == 'diagnostic' and 'input.status' not in self.queue:
                if len(self.queue) < self.LIMIT:
                    self.queue.append('input.status')
                    self.tx_event.set()

    def request_keyframe(self):
        with self.lock:
            if self.connection == 'diagnostic' and 'screen.keyframe' not in self.queue:
                if len(self.queue) < self.LIMIT:
                    self.queue.append('screen.keyframe')
                    self.tx_event.set()

    def handle(self, payload):
        if not isinstance(payload, dict) or not isinstance(payload.get('action'), str):
            raise ValueError('Expected a screen control action.')
        action = payload['action']
        with self.lock:
            if self.connection != 'diagnostic':
                raise ValueError('Screen controls are paused while ' + self.connection + '.')
            if action == 'control':
                enabled = payload.get('enabled')
                if type(enabled) is not bool:
                    raise ValueError('enabled must be a boolean.')
                if enabled and not self.available:
                    raise ValueError('Device input service has not reported ready; use a new GUI kernel.')
                if not enabled:
                    self._release()
                self.enabled = self.settings['control'] = enabled
                self.last_client = time.monotonic()
                self._publish('Desktop control enabled' if enabled else 'Desktop control disabled')
                return {'queued': True, 'enabled': enabled}
            if action == 'release':
                self._release()
                return {'queued': True}
            if action == 'heartbeat':
                if self.enabled:
                    self.last_client = time.monotonic()
                return {'queued': False}
            if action in ('start', 'stop', 'snapshot', 'keyframe'):
                commands = ['screen.' + action]
                if action == 'start':
                    commands.append('input.status')
                if action == 'stop':
                    self._release()
                    self.enabled = self.settings['control'] = False
                    self._publish('Desktop control disabled')
            elif action == 'proto':
                ver = _integer(payload.get('proto'), 1, 2, 'Protocol version')
                commands = [f'screen.proto {ver}']
            elif action == 'configure':
                size = _integer(payload.get('max_size'), 160, 2780, 'Maximum size')
                fps = _integer(payload.get('max_fps'), 1, 60, 'Maximum FPS')
                commands = [f'screen.configure {size} {fps}']
                self.queue = deque(c for c in self.queue if not c.startswith('screen.configure '))
            else:
                if not self.enabled or not self.available:
                    raise ValueError('Enable desktop control after the device input service is ready.')
                commands = self._input_commands(action, payload)
            coalesced = (
                (action == 'touch' and payload.get('phase') == 'move' and
                 self.queue and self.queue[-1].startswith('input.touch move ')) or
                (action == 'mt' and payload.get('points') and
                 self.queue and self.queue[-1].startswith('input.mt ') and self.queue[-1] != 'input.mt 0')
            )
            if len(self.queue) + (0 if coalesced else len(commands)) > self.LIMIT:
                self._release()
                self.enabled = self.settings['control'] = False
                self._publish('Input queue full; held input released. Enable control to retry.')
                raise ValueError('Screen input queue full; control paused and held input released.')
            if coalesced:
                self.queue[-1] = commands[0]
            else:
                self.queue.extend(commands)
            self.tx_event.set()
            if action == 'touch':
                self.touch_active = payload['phase'] in ('down', 'move')
            elif action == 'mt':
                self.touch_active = len(payload.get('points') or ()) > 0
            if action in ('touch', 'mt', 'key', 'scroll'):
                self.last_client = time.monotonic()
            return {'queued': True, 'commands': len(commands)}

    def _input_commands(self, action, payload):
        if action == 'mt':
            if not self.capabilities['touch']:
                raise ValueError('The device touch input service is unavailable.')
            pts = payload.get('points')
            if not isinstance(pts, list) or len(pts) > 5:
                raise ValueError('Multi-touch points must be a list of 0..5 contacts.')
            if not pts:
                return ['input.mt 0']
            seen = set()
            tokens = ['input.mt', str(len(pts))]
            for pt in pts:
                if not isinstance(pt, dict):
                    raise ValueError('Invalid multi-touch contact.')
                slot = _integer(pt.get('slot'), 0, 4, 'Touch slot')
                if slot in seen:
                    raise ValueError('Duplicate multi-touch slot.')
                seen.add(slot)
                x = _integer(pt.get('x'), 0, 65535, 'Touch X')
                y = _integer(pt.get('y'), 0, 65535, 'Touch Y')
                tokens.extend((str(slot), str(x), str(y)))
            return [' '.join(tokens)]
        if action in ('touch', 'scroll'):
            if not self.capabilities['touch']:
                raise ValueError('The device touch input service is unavailable.')
            x = _integer(payload.get('x'), 0, 65535, 'Touch X')
            y = _integer(payload.get('y'), 0, 65535, 'Touch Y')
            if action == 'touch':
                phase = payload.get('phase')
                if phase not in ('down', 'move', 'up', 'cancel'):
                    raise ValueError('Unknown touch phase.')
                if phase == 'down' and self.touch_active:
                    raise ValueError('A pointer gesture is already active.')
                if phase == 'move' and not self.touch_active:
                    raise ValueError('A pointer gesture must start with down.')
                return [f'input.touch {phase} {x} {y}']
            if self.touch_active:
                raise ValueError('Finish the pointer drag before scrolling.')
            dx, dy = payload.get('delta_x', 0), payload.get('delta_y', 0)
            if any(type(n) not in (int, float) or not math.isfinite(n) or abs(n) > 10000 for n in (dx, dy)):
                raise ValueError('Scroll deltas must be finite and within 10000.')
            end_x = max(0, min(65535, x - round(dx * 80)))
            end_y = max(0, min(65535, y - round(dy * 80)))
            return [f'input.touch down {x} {y}', *[
                f'input.touch move {round(x + (end_x-x)*i/6)} {round(y + (end_y-y)*i/6)}'
                for i in range(1, 7)], f'input.touch up {end_x} {end_y}']
        if action == 'key':
            pressed = payload.get('pressed')
            if type(pressed) is not bool:
                raise ValueError('pressed must be a boolean.')
            key = payload.get('key')
            if key is not None:
                if key not in ('home', 'back', 'power', 'volumeup', 'volumedown'):
                    raise ValueError('Unknown device button.')
                if not self.capabilities['keyboard' if key == 'back' else 'buttons']:
                    raise ValueError('The device button input service is unavailable.')
                return [f'input.button {key} {int(pressed)}']
            if not self.capabilities['keyboard']:
                raise ValueError('The device keyboard service is unavailable.')
            usage = keyboard_usage(payload.get('code'))
            modifiers = _integer(payload.get('modifiers', 0), 0, 255, 'Keyboard modifiers')
            return [f'input.key {usage} {int(pressed)} {modifiers}']
        raise ValueError('Unknown screen control action.')

    def poll(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            if self.connection != 'diagnostic':
                return None
            if self.enabled and now - self.last_client >= self.LEASE:
                self._release()
                self.enabled = self.settings['control'] = False
                self._publish('Viewer heartbeat expired; held input released')
            if self.queue:
                cmd = self.queue.popleft()
                if not self.queue:
                    self.tx_event.clear()
                return cmd
            self.tx_event.clear()
            if self.enabled and now >= self.next_keepalive:
                self.next_keepalive = now + 1
                return 'input.keepalive'
            return None


def _ws_encode_frame(opcode: int, payload: bytes) -> bytes:
    n = len(payload)
    first = 0x80 | (opcode & 0x0F)
    if n < 126:
        return struct.pack('!BB', first, n) + payload
    if n < 65536:
        return struct.pack('!BBH', first, 126, n) + payload
    return struct.pack('!BBQ', first, 127, n) + payload


def _recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError('WebSocket EOF')
        buf.extend(chunk)
    return bytes(buf)


def _ws_read_frame(sock: socket.socket, max_len: int = 16384):
    hdr = _recv_exact(sock, 2)
    b0, b1 = hdr[0], hdr[1]
    opcode = b0 & 0x0F
    masked = (b1 & 0x80) != 0
    length = b1 & 0x7F
    if length == 126:
        length = struct.unpack('!H', _recv_exact(sock, 2))[0]
    elif length == 127:
        length = struct.unpack('!Q', _recv_exact(sock, 8))[0]
    if length > max_len:
        raise ValueError('WebSocket frame too large')
    mask = _recv_exact(sock, 4) if masked else b''
    data = bytearray(_recv_exact(sock, length)) if length else bytearray()
    if masked and length:
        for i in range(length):
            data[i] ^= mask[i & 3]
    return opcode, bytes(data)


class _WsClient:
    """Coalescing WebSocket outbound sender so slow tabs never stall USB RX."""

    def __init__(self, sock: socket.socket):
        self.sock = sock
        self.lock = threading.Lock()
        self.cond = threading.Condition(self.lock)
        self.queue = deque()
        self.closed = False
        self.sender = threading.Thread(target=self._run, name='ws-send', daemon=True)
        self.sender.start()

    def send_binary(self, data: bytes):
        with self.cond:
            if self.closed:
                return
            # Bound queue to avoid memory buildup on paused tabs; preserve GSC2 delta order
            # by keeping recent packets up to 12 frames (or dropping only full GSC1 frames).
            if len(self.queue) >= 16:
                if len(data) >= 24 and data[16] == 1:
                    self.queue.clear()
                else:
                    return
            self.queue.append((0x2, data))
            self.cond.notify()

    def send_text(self, text: str):
        with self.cond:
            if self.closed:
                return
            self.queue.append((0x1, text.encode('utf-8')))
            self.cond.notify()

    def send_pong(self, payload: bytes):
        with self.cond:
            if self.closed:
                return
            self.queue.appendleft((0xA, payload[:125]))
            self.cond.notify()

    def _run(self):
        try:
            while True:
                with self.cond:
                    while not self.closed and not self.queue:
                        self.cond.wait(timeout=1.0)
                    if self.closed:
                        return
                    opcode, payload = self.queue.popleft()
                self.sock.sendall(_ws_encode_frame(opcode, payload))
        except OSError:
            self.close()

    def close(self):
        with self.cond:
            self.closed = True
            self.queue.clear()
            self.cond.notify_all()


VIEWER_HTML_PATH = Path(__file__).with_name('debug_screen_viewer.html')


class _ViewerHTTPServer(ThreadingHTTPServer):
    daemon_threads = True

    def handle_error(self, request, client_address):
        exc = sys.exc_info()[1]
        if isinstance(exc, (ConnectionResetError, BrokenPipeError, ConnectionAbortedError, TimeoutError)):
            return
        super().handle_error(request, client_address)


class ScreenViewer:
    def __init__(self, store, control=None):
        self.store = store
        self.control = control or ScreenControl(store)
        self.token = secrets.token_urlsafe(32)
        self._ws_clients = set()
        self._ws_clients_lock = threading.Lock()
        viewer = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = 'HTTP/1.1'

            def _trusted_host(handler):
                return handler.headers.get('Host') == f'127.0.0.1:{handler.server.server_port}'

            def _reply(handler, status, payload, mime='application/json', frame_count=None):
                handler.send_response(status)
                handler.send_header('Content-Type', mime)
                handler.send_header('Content-Length', str(len(payload)))
                handler.send_header('Cache-Control', 'no-store')
                handler.send_header('X-Content-Type-Options', 'nosniff')
                handler.send_header('Referrer-Policy', 'no-referrer')
                handler.send_header('Connection', 'keep-alive')
                if frame_count is not None:
                    handler.send_header('X-Screen-Frames', str(frame_count))
                handler.send_header(
                    'Content-Security-Policy',
                    "default-src 'self'; connect-src 'self' ws://127.0.0.1:*; "
                    "script-src 'self' 'unsafe-inline'; style-src 'self' 'unsafe-inline'; "
                    "img-src 'self' data: blob:; frame-ancestors 'none'; base-uri 'none'",
                )
                handler.end_headers()
                if payload:
                    handler.wfile.write(payload)

            def _handle_websocket(handler, query):
                expected_origin = f'http://127.0.0.1:{handler.server.server_port}'
                origin = handler.headers.get('Origin')
                qs = parse_qs(query, keep_blank_values=False)
                tok = (qs.get('token') or [''])[0]
                ws_key = handler.headers.get('Sec-WebSocket-Key', '').strip()
                if (not handler._trusted_host() or
                        (origin is not None and origin != expected_origin) or
                        not secrets.compare_digest(tok, viewer.token) or
                        not ws_key):
                    handler.send_error(403)
                    return
                accept = base64.b64encode(
                    hashlib.sha1(ws_key.encode('ascii') + WS_MAGIC_GUID).digest()
                ).decode('ascii')
                resp = (
                    'HTTP/1.1 101 Switching Protocols\r\n'
                    'Upgrade: websocket\r\n'
                    'Connection: Upgrade\r\n'
                    f'Sec-WebSocket-Accept: {accept}\r\n\r\n'
                ).encode('ascii')
                sock = handler.connection
                try:
                    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                except OSError:
                    pass
                sock.sendall(resp)
                sock.settimeout(30.0)
                handler.close_connection = True

                client = _WsClient(sock)
                with viewer._ws_clients_lock:
                    viewer._ws_clients.add(client)
                store.add_ws_listener(client.send_binary)
                try:
                    # Push immediate keyframe snapshot of latest framebuffer if already available
                    with store.lock:
                        raw = store.raw_pixels
                        dims = store.raw_dims
                        fid = store.raw_frame_id
                        seq = store.info.get('frames', 0)
                    if raw is not None and dims[0] > 0 and dims[1] > 0:
                        init_fr = DecodedFrame(fid or 1, 0, dims[0], dims[1], raw, proto=1)
                        client.send_binary(pack_ws_frame(seq, init_fr))
                    while not client.closed:
                        try:
                            opcode, data = _ws_read_frame(sock)
                        except socket.timeout:
                            continue
                        if opcode == 0x8:  # Close
                            break
                        if opcode == 0x9:  # Ping
                            client.send_pong(data)
                            continue
                        if opcode == 0xA:  # Pong
                            continue
                        if opcode == 0x1:  # Text JSON control message
                            try:
                                msg = json.loads(data.decode('utf-8'))
                                req_id = msg.pop('_id', None) if isinstance(msg, dict) else None
                                result = viewer.control.handle(msg)
                                if req_id is not None:
                                    client.send_text(json.dumps({'type': 'ack', '_id': req_id, 'ok': True, 'result': result}))
                            except (ValueError, UnicodeError, RecursionError) as err:
                                client.send_text(json.dumps({
                                    'type': 'error',
                                    '_id': req_id if 'req_id' in locals() else None,
                                    'error': str(err),
                                }))
                except (OSError, ValueError, ConnectionError):
                    pass
                finally:
                    store.remove_ws_listener(client.send_binary)
                    with viewer._ws_clients_lock:
                        viewer._ws_clients.discard(client)
                    client.close()

            def do_GET(handler):
                if not handler._trusted_host():
                    handler.send_error(403)
                    return
                path, _, query = handler.path.partition('?')
                if path == '/ws' and handler.headers.get('Upgrade', '').lower() == 'websocket':
                    handler._handle_websocket(query)
                    return
                frame_count = None
                status = 200
                if path == '/':
                    payload = VIEWER_HTML_PATH.read_bytes().replace(b'__VIEWER_TOKEN__', viewer.token.encode('ascii'))
                    mime = 'text/html; charset=utf-8'
                    handler._reply(status, payload, mime, frame_count)
                    return
                if path == '/status':
                    with store.lock:
                        payload = json.dumps(store.info).encode()
                    handler._reply(200, payload, 'application/json')
                    return
                if path == '/frame.png':
                    with store.lock:
                        frame_count = store.info['frames']
                        has_img = (store.png is not None) or (store.raw_pixels is not None)
                    after = re.fullmatch(r'after=(\d{1,16})', query)
                    if after and (not has_img or int(after[1]) == frame_count):
                        handler._reply(204, b'', 'image/png', frame_count)
                        return
                    png = store.get_png()
                    if png is not None:
                        handler._reply(200, png, 'image/png', frame_count)
                        return
                    handler.send_error(404)
                    return
                handler.send_error(404)

            def do_POST(handler):
                if handler.path != '/control':
                    handler.send_error(404)
                    return
                origin = handler.headers.get('Origin')
                expected = f'http://127.0.0.1:{handler.server.server_port}'
                token = handler.headers.get('X-Screen-Token', '')
                if not handler._trusted_host() or (origin is not None and origin != expected) or not secrets.compare_digest(token, viewer.token):
                    handler.send_error(403)
                    return
                try:
                    length = int(handler.headers.get('Content-Length', '0'))
                    if not 0 < length <= 4096 or handler.headers.get('Transfer-Encoding'):
                        raise ValueError('Screen control payload must be 1..4096 bytes.')
                    if handler.headers.get_content_type() != 'application/json':
                        raise ValueError('Expected application/json.')
                    payload = json.loads(handler.rfile.read(length))
                    result = viewer.control.handle(payload)
                except (ValueError, UnicodeError, RecursionError) as error:
                    handler._reply(400, json.dumps({'error': str(error)}).encode())
                    return
                handler._reply(202, json.dumps(result).encode())

            def log_message(handler, *_args):
                pass

            def setup(handler):
                super().setup()
                handler.connection.settimeout(5)
                try:
                    handler.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                except OSError:
                    pass

        self.server = _ViewerHTTPServer(('127.0.0.1', 0), Handler)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.url = f'http://127.0.0.1:{self.server.server_port}/'

    def open(self):
        webbrowser.open(self.url)

    def close(self):
        with self._ws_clients_lock:
            clients = list(self._ws_clients)
        for c in clients:
            c.close()
            try:
                c.sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                c.sock.close()
            except OSError:
                pass
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)
