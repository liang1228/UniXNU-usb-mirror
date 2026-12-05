import argparse
import binascii
import json
import os
import re
import struct
import subprocess
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch
from urllib.request import ProxyHandler, build_opener

LOCAL_OPENER = build_opener(ProxyHandler({}))


def urlopen(url):
    return LOCAL_OPENER.open(url)

import sys

HOST_DIR = Path(__file__).resolve().parents[1]
if str(HOST_DIR) not in sys.path:
    sys.path.insert(0, str(HOST_DIR))

import violin_mirror as mirror  # noqa: E402


class MirrorTests(unittest.TestCase):
    def test_firmware_reply_with_console_prefix_and_reconnect(self):
        store = mirror.debug_screen.ScreenStore('.')
        control = mirror.MirrorControl(store)
        reply = 'GIULIA INPUT: available=1 touch=1 keyboard=0 buttons=1'
        control.observe('[XRING_BL] ' + reply + ' other console text')
        self.assertFalse(control.available)
        control.observe('[XRING_BL] ' + reply)
        self.assertEqual(store.info['input_capabilities'], {'touch': True, 'keyboard': False, 'buttons': True})
        control.handle({'action': 'control', 'enabled': True})
        control.handle({'action': 'touch', 'phase': 'down', 'x': 4, 'y': 5})
        control.set_connection('disconnected')
        control.set_connection('diagnostic')
        self.assertFalse(control.available)
        self.assertIsNone(control.poll())
        with self.assertRaisesRegex(ValueError, 'has not reported ready'):
            control.handle({'action': 'control', 'enabled': True})
        control.observe(reply)
        self.assertTrue(control.handle({'action': 'control', 'enabled': True})['enabled'])

    def test_short_write_is_observable_before_issuing_another_command(self):
        serial = Mock()
        serial.write.return_value = 3
        with self.assertRaisesRegex(OSError, 'Short USB command write'):
            mirror.write_command(serial, 'input.release')
        serial.write.assert_called_once_with(b'input.release\r\n')

    def test_slow_preview_coalesces_live_frames_and_saves_snapshot(self):
        with tempfile.TemporaryDirectory() as directory:
            store = mirror.debug_screen.ScreenStore(directory)
            receive = store.receive
            running, resume = threading.Event(), threading.Event()

            def slow_first(frame):
                if frame[0] == 1:
                    running.set()
                    self.assertTrue(resume.wait(3))
                receive(frame)

            store.receive = Mock(side_effect=slow_first)
            publisher = mirror.FramePublisher(store)
            try:
                publisher.submit((1, 0, 1, 1, b'\0\xf8'))
                self.assertTrue(running.wait(3))
                for fid, snapshot in ((2, 0), (3, 0), (4, 1), (5, 0)):
                    publisher.submit((fid, snapshot, 1, 1, b'\0\xf8'))
            finally:
                resume.set()
                publisher.close()
            self.assertEqual([call.args[0][0] for call in store.receive.call_args_list], [1, 4, 5])
            self.assertEqual(store.info['wire_frames'], 4)
            self.assertEqual(store.info['preview_drops'], 2)
            self.assertTrue((Path(directory) / 'screen-00000004.png').exists())

    def test_viewer_poll_returns_metadata_for_exact_image(self):
        with tempfile.TemporaryDirectory() as directory:
            store = mirror.debug_screen.ScreenStore(directory)
            viewer = mirror.start_viewer(store)
            try:
                self.assertEqual(viewer.url, 'http://127.0.0.1:8765/')
                with urlopen(viewer.url) as response:
                    self.assertEqual(response.status, 200)
                with self.assertRaisesRegex(mirror.ViewerBindError, r'Cannot listen at http://127\.0\.0\.1:8765/'):
                    mirror.start_viewer(store)
                with urlopen(viewer.url + 'frame.png?after=0') as response:
                    self.assertEqual(response.status, 204)
                store.receive((1, 0, 1, 1, b'\0\xf8'))
                with urlopen(viewer.url + 'frame.png?after=0') as response:
                    self.assertEqual(response.headers['X-Screen-Frames'], '1')
                    self.assertEqual(response.read(), store.png)
                with urlopen(viewer.url + 'frame.png?after=1') as response:
                    self.assertEqual(response.status, 204)
            finally:
                viewer.close()
            restarted = mirror.start_viewer(store)
            try:
                self.assertEqual(restarted.url, viewer.url)
                with urlopen(restarted.url + 'status') as response:
                    self.assertEqual(json.load(response)['frames'], 1)
            finally:
                restarted.close()

    def test_image_remains_available_when_archive_replacement_is_denied(self):
        with tempfile.TemporaryDirectory() as directory:
            store = mirror.debug_screen.ScreenStore(directory)
            with patch.object(Path, 'replace', side_effect=PermissionError('image is locked')):
                store.receive((1, 0, 1, 1, b'\0\xf8'))
            self.assertTrue(store.png.startswith(b'\x89PNG'))
            self.assertEqual(store.info['frames'], 1)
            self.assertIn('image is locked', store.info['archive_error'])
            store.archive_latest()
            self.assertEqual((Path(directory) / 'latest.png').read_bytes(), store.png)
            self.assertNotIn('archive_error', store.info)

    def test_win32_serial_clears_inherited_flow_control_and_null_strip_dcb_bits(self):
        import ctypes
        import violin_live_log as live_log

        captured = {}

        class FakeK32:
            class _Fn:
                def __init__(self, fn):
                    self.fn = fn
                def __call__(self, *a):
                    return self.fn(*a)

            def __init__(self):
                self.CreateFileW = self._Fn(lambda *a: 123)
                self.SetupComm = self._Fn(lambda *a: 1)
                self.GetCommState = self._Fn(self._get_comm)
                self.SetCommState = self._Fn(self._set_comm)
                self.SetCommTimeouts = self._Fn(lambda *a: 1)
                self.EscapeCommFunction = self._Fn(lambda *a: 1)
                self.CloseHandle = self._Fn(lambda *a: 1)

            def _get_comm(self, h, dcb_ptr):
                # Inherit dirty fParity(0x2), fOutxCtsFlow(0x4), fOutX(0x100), fInX(0x200), fNull(0x800)
                dcb = ctypes.cast(dcb_ptr, ctypes.POINTER(live_log.Win32Serial.DCB)).contents
                dcb.fBits = 0x0002 | 0x0004 | 0x0100 | 0x0200 | 0x0800 | 0x2020
                return 1

            def _set_comm(self, h, dcb_ptr):
                dcb = ctypes.cast(dcb_ptr, ctypes.POINTER(live_log.Win32Serial.DCB)).contents
                captured['fBits'] = dcb.fBits
                return 1

        with patch('ctypes.WinDLL', return_value=FakeK32()):
            ser = live_log.Win32Serial('COM99')
            ser.close()
        self.assertEqual(captured['fBits'], live_log.Win32Serial.CLEAN_BINARY_FBITS)
        self.assertEqual(captured['fBits'], 0x0001 | 0x0010 | 0x1000)

    def test_fast_screen_store_matches_reference_png_and_never_holds_lock_during_disk_replace(self):
        pixels = bytes((i * 37) & 0xFF for i in range(64 * 48 * 2))
        self.assertEqual(mirror.fast_rgb565_png(64, 48, pixels),
                         mirror.debug_screen.rgb565_png(64, 48, pixels))
        with tempfile.TemporaryDirectory() as directory:
            store = mirror.FastScreenStore(directory, archive_interval=0)
            lock_free_during_replace = []
            orig_replace = Path.replace

            def check_replace(path_self, target):
                acquired = store.lock.acquire(blocking=False)
                if acquired:
                    store.lock.release()
                lock_free_during_replace.append((path_self.name, acquired))
                return orig_replace(path_self, target)

            with patch.object(Path, 'replace', autospec=True, side_effect=check_replace):
                store.receive((1, 0, 64, 48, pixels))
            self.assertTrue(lock_free_during_replace)
            self.assertTrue(all(ok for _, ok in lock_free_during_replace), lock_free_during_replace)

    def test_frame_publisher_submit_never_blocks_on_store_lock(self):
        with tempfile.TemporaryDirectory() as directory:
            store = mirror.FastScreenStore(directory, archive_interval=60)
            publisher = mirror.FramePublisher(store)
            try:
                with store.lock:
                    # Must not deadlock when store.lock is held by another thread/archive pass.
                    publisher.submit((1, 0, 1, 1, b'\0\xf8'))
            finally:
                publisher.close()
            self.assertEqual(store.info['wire_frames'], 1)

    def test_gsc2_wire_rle565_and_multitouch_control(self):
        ds = mirror.debug_screen
        # Build a 130x70 GSC2 keyframe (RLE solid blue) + 1-tile delta (raw/rle green) + 0-tile static + stop
        def mk_pkt(fid, ptype, flags, x, y, w, h, pay=b''):
            pcrc = binascii.crc32(pay) if pay else 0
            hdr = ds.HEADER2.pack(ds.MAGIC2, fid, ptype, flags, x, y, w, h, len(pay), pcrc, 0)
            hcrc = binascii.crc32(hdr[8:28])
            return hdr[:28] + struct.pack('<I', hcrc) + pay

        # RLE565 for 64x32=2048 pixels of 0x001F (16 runs of 128 pixels)
        rle_blue_full = (b'\x7f\x1f\x00') * 16
        self.assertEqual(ds.decode_rle565(rle_blue_full, 2048), b'\x1f\x00' * 2048)

        stream = bytearray()
        stream.extend(mk_pkt(1, ds.GSC2_PKT_FRAME_BEGIN, ds.GSC2_FLAG_KEYFRAME, 64, 32, 1, 0))
        stream.extend(mk_pkt(1, ds.GSC2_PKT_TILE_RLE565, ds.GSC2_FLAG_KEYFRAME, 0, 0, 64, 32, rle_blue_full))
        stream.extend(mk_pkt(1, ds.GSC2_PKT_PAD, 0, 0, 0, 0, 0))
        stream.extend(mk_pkt(1, ds.GSC2_PKT_FRAME_END, ds.GSC2_FLAG_KEYFRAME, 64, 32, 1, 350))
        # Frame 2: 0-tile static frame
        stream.extend(mk_pkt(2, ds.GSC2_PKT_FRAME_BEGIN, 0, 64, 32, 0, 0))
        stream.extend(mk_pkt(2, ds.GSC2_PKT_FRAME_END, 0, 64, 32, 0, 0))
        stream.extend(mk_pkt(3, ds.GSC2_PKT_STREAM_STOP, 0, 0, 0, 0, 0))

        wire = ds.ScreenWire()
        logs, frames = wire.feed(bytes(stream))
        self.assertEqual(wire.errors, 0)
        self.assertEqual(wire.stops, 1)
        self.assertEqual(logs, b'')
        self.assertEqual(len(frames), 2)
        self.assertEqual(frames[0].proto, 2)
        self.assertEqual(frames[0].dirty_tiles, 1)
        self.assertEqual(frames[0].cap_us, 350)
        self.assertEqual(frames[0][4], b'\x1f\x00' * 2048)
        self.assertEqual(frames[1].dirty_tiles, 0)
        self.assertEqual(frames[1][4], frames[0][4])
        self.assertFalse(wire.needs_keyframe)

        # Atomic commit + auto-keyframe recovery: drop 1 of 2 dirty tiles on frame 4 ->
        # canvas MUST NOT tear half-way, zero frames emitted, needs_keyframe becomes True!
        rle_red_full = (b'\x7f\x00\xf8') * 16
        broken = bytearray()
        broken.extend(mk_pkt(4, ds.GSC2_PKT_FRAME_BEGIN, 0, 128, 32, 2, 0))
        broken.extend(mk_pkt(4, ds.GSC2_PKT_TILE_RLE565, 0, 0, 0, 64, 32, rle_red_full))
        # Tile (64,0) dropped in transit before FRAME_END!
        broken.extend(mk_pkt(4, ds.GSC2_PKT_FRAME_END, 0, 128, 32, 2, 200))
        wire2 = ds.ScreenWire()
        # First establish clean 128x32 blue keyframe
        kf = bytearray()
        kf.extend(mk_pkt(1, ds.GSC2_PKT_FRAME_BEGIN, ds.GSC2_FLAG_KEYFRAME, 128, 32, 2, 0))
        kf.extend(mk_pkt(1, ds.GSC2_PKT_TILE_RLE565, ds.GSC2_FLAG_KEYFRAME, 0, 0, 64, 32, rle_blue_full))
        kf.extend(mk_pkt(1, ds.GSC2_PKT_TILE_RLE565, ds.GSC2_FLAG_KEYFRAME, 64, 0, 64, 32, rle_blue_full))
        kf.extend(mk_pkt(1, ds.GSC2_PKT_FRAME_END, ds.GSC2_FLAG_KEYFRAME, 128, 32, 2, 100))
        _, kf_frames = wire2.feed(bytes(kf))
        self.assertEqual(len(kf_frames), 1)
        clean_canvas = bytes(wire2._g2_canvas)
        _, bad_frames = wire2.feed(bytes(broken))
        self.assertEqual(bad_frames, [])
        self.assertTrue(wire2.needs_keyframe)
        self.assertEqual(bytes(wire2._g2_canvas), clean_canvas)  # Zero half-frame tearing!
        # Feeding a recovery keyframe clears needs_keyframe cleanly
        _, rec_frames = wire2.feed(bytes(kf))
        self.assertEqual(len(rec_frames), 1)
        self.assertFalse(wire2.needs_keyframe)

        # Multi-touch input.mt + 60 FPS configure + screen.proto 2 + request_keyframe
        store = ds.ScreenStore('.')
        ctl = mirror.MirrorControl(store)
        ctl.observe('GIULIA INPUT: available=1 touch=1 keyboard=0 buttons=1')
        ctl.observe('GIULIA SCREEN: proto=2 max_width=1920 max_fps=60 codecs=raw,rle565,tile')
        self.assertEqual(ctl.proto, 2)
        ctl.request_keyframe()
        ctl.request_keyframe()  # deduplicated
        self.assertEqual(ctl.poll(), 'screen.keyframe')
        self.assertIsNone(ctl.poll())
        ctl.handle({'action': 'configure', 'max_size': 1600, 'max_fps': 60})
        self.assertEqual(ctl.poll(), 'screen.configure 1600 60')
        ctl.handle({'action': 'control', 'enabled': True})
        ctl.handle({'action': 'mt', 'points': [{'slot': 0, 'x': 1000, 'y': 2000}, {'slot': 1, 'x': 5000, 'y': 6000}]})
        # Consecutive non-empty mt coalesces in queue
        ctl.handle({'action': 'mt', 'points': [{'slot': 0, 'x': 1500, 'y': 2500}, {'slot': 1, 'x': 5500, 'y': 6500}]})
        self.assertEqual(ctl.poll(), 'input.mt 2 0 1500 2500 1 5500 6500')
        ctl.handle({'action': 'mt', 'points': []})
        self.assertEqual(ctl.poll(), 'input.mt 0')

    def test_websocket_frame_push_and_control_roundtrip(self):
        import base64
        import socket
        ds = mirror.debug_screen
        with tempfile.TemporaryDirectory() as directory:
            store = mirror.FastScreenStore(directory, archive_interval=60)
            ctl = mirror.MirrorControl(store)
            ctl.observe('GIULIA INPUT: available=1 touch=1 keyboard=0 buttons=1')
            viewer = mirror.start_viewer(store, ctl)
            try:
                store.receive((1, 0, 2, 2, b'\x00\xf8' * 4))
                sock = socket.create_connection(('127.0.0.1', 8765), timeout=3)
                try:
                    key = base64.b64encode(b'0123456789abcdef').decode('ascii')
                    req = (
                        f'GET /ws?token={viewer.token} HTTP/1.1\r\n'
                        'Host: 127.0.0.1:8765\r\n'
                        'Origin: http://127.0.0.1:8765\r\n'
                        'Upgrade: websocket\r\n'
                        'Connection: Upgrade\r\n'
                        f'Sec-WebSocket-Key: {key}\r\n'
                        'Sec-WebSocket-Version: 13\r\n\r\n'
                    ).encode('ascii')
                    sock.sendall(req)
                    hdr = b''
                    while b'\r\n\r\n' not in hdr:
                        hdr += sock.recv(4096)
                    self.assertIn(b'101 Switching Protocols', hdr)

                    # Receive immediate VFM2 binary initial keyframe
                    op, bin_msg = ds._ws_read_frame(sock)
                    self.assertEqual(op, 0x2)
                    self.assertEqual(bin_msg[:4], ds.WS_FRAME_MAGIC)
                    _, seq, fid, w, h, proto, _, tcnt, _, _ = ds.WS_FRAME_HDR.unpack_from(bin_msg, 0)
                    self.assertEqual((seq, fid, w, h, proto, tcnt), (1, 1, 2, 2, 1, 1))

                    # Send masked JSON control frame over WebSocket and verify ack
                    payload = json.dumps({'action': 'control', 'enabled': True, '_id': 7}).encode('utf-8')
                    mask = b'\x12\x34\x56\x78'
                    masked = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
                    sock.sendall(struct.pack('!BB', 0x81, 0x80 | len(payload)) + mask + masked)
                    op2, txt_msg = ds._ws_read_frame(sock)
                    self.assertEqual(op2, 0x1)
                    ack = json.loads(txt_msg.decode('utf-8'))
                    self.assertTrue(ack['ok'])
                    self.assertEqual(ack['_id'], 7)
                    self.assertTrue(ctl.enabled)
                finally:
                    sock.close()
            finally:
                viewer.close()

    @unittest.skipUnless(os.environ.get('VIOLIN_MIRROR_EVIDENCE'), 'set VIOLIN_MIRROR_EVIDENCE to enable Chrome integration')
    def test_unattended_suite_restores_home_or_reports_touch_failure_and_stops_stream(self):
        import run_usb_mirror_suite as suite

        root = Path(os.environ['VIOLIN_MIRROR_EVIDENCE']).resolve() / 'unattended'
        root.mkdir(parents=True, exist_ok=True)
        for name, color in (('lock', b'\0\0'), ('home', b'\x1f\0'), ('settings', b'\xe0\x07')):
            (root / f'{name}.png').write_bytes(mirror.debug_screen.rgb565_png(480, 320, color * (480 * 320)))
        for name, scenario in (
            ('home', dict(action='home', before='lock.png', after='home.png')),
            ('touch', {'before': 'home.png', 'after': 'settings.png', 'from': [0.63, 0.10], 'to': [0.63, 0.10]}),
        ):
            (root / f'{name}.json').write_text(json.dumps(dict(scenario, sampleMs=2000, minPreviewFps=12)), encoding='utf-8')

        for name, starts_locked, works, expected in (
            ('pass', True, True, 0), ('already-home', False, True, 0), ('no-ui-response', True, False, 1),
        ):
            with self.subTest(name=name):
                client = FakeSerial(threading.Event(), starts_locked=starts_locked)
                client.change_screen = works
                args = suite.parse_args(['--out-dir', str(root / name), '--home', str(root / 'home.json'),
                    '--touch', str(root / 'touch.json'), '--wait-sec', '5'])
                with patch.object(mirror, 'Win32Serial', return_value=client), patch.object(suite, 'find_target_port', return_value='FAKE'):
                    rc = suite.run_suite(args, fixture=True)
                report = json.loads((root / name / 'summary.json').read_text(encoding='utf-8'))
                self.assertEqual(rc, expected, report)
                self.assertEqual(report['steps']['unlock']['status'], 'passed' if starts_locked else 'already_at_target')
                self.assertEqual(report['steps']['touch']['status'], 'passed' if works else 'failed')
                self.assertEqual(report['steps']['return_home']['status'], 'passed' if works else 'already_at_target')
                self.assertFalse(client.contact)
                self.assertFalse(client.locked)
                self.assertFalse(client.show_after)
                self.assertFalse(client.streaming)
                self.assertTrue(report['cleanup']['stream_stop_confirmed'])
                self.assertTrue(report['cleanup']['input_release_sent'])

        args = suite.parse_args(['--out-dir', str(root / 'no-device'), '--home', str(root / 'home.json'),
            '--touch', str(root / 'touch.json'), '--wait-sec', '1'])
        with patch.object(suite, 'find_target_port', return_value=None), patch.object(mirror, 'Win32Serial') as open_port:
            self.assertEqual(suite.run_suite(args, fixture=True), 2)
        open_port.assert_not_called()
        report = json.loads((root / 'no-device' / 'summary.json').read_text(encoding='utf-8'))
        self.assertEqual(report['status'], 'blocked')
        self.assertTrue(report['cleanup']['mirror_closed'])

        args = suite.parse_args(['--out-dir', str(root / 'lost-usb'), '--home', str(root / 'home.json'),
            '--touch', str(root / 'touch.json'), '--wait-sec', '5'])
        client = FakeSerial(threading.Event())
        client.disconnect_on_touch = True
        with patch.object(mirror, 'Win32Serial', return_value=client), patch.object(suite, 'find_target_port',
                side_effect=lambda: None if client.disconnected else 'FAKE'):
            self.assertEqual(suite.run_suite(args, fixture=True), 1)
        report = json.loads((root / 'lost-usb' / 'summary.json').read_text(encoding='utf-8'))
        self.assertEqual(report['steps']['touch']['status'], 'failed')
        self.assertEqual(report['steps']['return_home']['status'], 'blocked')
        self.assertEqual(client.button_events, 0)
        self.assertTrue(report['cleanup']['mirror_closed'])
        self.assertFalse(report['cleanup']['stream_stop_confirmed'])

    @unittest.skipUnless(os.environ.get('VIOLIN_MIRROR_EVIDENCE'), 'set VIOLIN_MIRROR_EVIDENCE to enable Chrome integration')
    def test_agent_uses_browser_and_requires_device_and_visual_evidence(self):
        out = Path(os.environ['VIOLIN_MIRROR_EVIDENCE']).resolve()
        out.mkdir(parents=True, exist_ok=True)
        stop, ready = threading.Event(), threading.Event()
        worker_errors = []
        client = FakeSerial(threading.Event())
        urls = []

        def on_viewer_ready(viewer):
            urls.append(viewer.url)
            ready.set()

        def host():
            try:
                mirror.run_mirror(argparse.Namespace(out_dir=out / 'fixture', port='FAKE', max_size=480, max_fps=30,
                    no_browser=True, no_autostart=False, print_log=False, log=None),
                    stop_event=stop, viewer_ready=on_viewer_ready)
            except Exception as error:
                worker_errors.append(error)
                ready.set()

        def verify(name, scenario):
            path = out / f'{name}.json'
            path.write_text(json.dumps(scenario), encoding='utf-8')
            result = subprocess.run(['node', str(mirror.HERE / 'verify_usb_mirror.mjs'), '--url', urls[0],
                '--scenario', str(path), '--out-dir', str(out / name), '--fixture'], capture_output=True, text=True, timeout=45)
            self.assertTrue((out / name / 'report.json').is_file(), result.stderr)
            return result, json.loads((out / name / 'report.json').read_text())

        for name, pixels in [('fixture-before', client.before), ('fixture-after', client.after)]:
            (out / f'{name}.png').write_bytes(mirror.debug_screen.rgb565_png(480, 320, pixels))
        scenario = dict(before='fixture-before.png', after='fixture-after.png', from_=[0.75, 0.65],
                        to=[0.30, 0.35], minPreviewFps=18)
        scenario['from'] = scenario.pop('from_')
        with patch.object(mirror, 'Win32Serial', return_value=client):
            thread = threading.Thread(target=host)
            thread.start()
            try:
                self.assertTrue(ready.wait(3))
                self.assertFalse(worker_errors)
                result, negative = verify('wrong-start', dict(scenario, before=scenario['after'], after=scenario['before']))
                self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
                self.assertFalse(negative['checks']['expected_before'])
                self.assertEqual(client.touch_events, 0)
                client.change_screen = False
                result, negative = verify('touch-only', scenario)
                self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
                self.assertTrue(negative['checks'].get('device_touch_events'), (client.input_commands, negative))
                self.assertFalse(negative['checks']['expected_after'])
                client.change_screen = True
                result, passed = verify('passed', scenario)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertTrue(passed['passed'])
                self.assertTrue(passed['checks']['control_disabled'])
                self.assertGreaterEqual(client.releases, 2)
                self.assertGreater(client.moves, 0)
                touch_events = client.touch_events
                result, home = verify('home', dict(action='home', before=scenario['after'],
                    after=scenario['before'], minPreviewFps=18))
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertTrue(home['checks']['device_button_events'])
                self.assertEqual(home['device']['buttons_delta'], 2)
                self.assertEqual(client.touch_events, touch_events)
            finally:
                stop.set()
                thread.join(5)
            self.assertFalse(thread.is_alive())
            self.assertFalse(worker_errors)


class FakeSerial:
    """Emit stock status replies and CRC-framed pixels through the normal host read loop."""

    def __init__(self, stop, starts_locked=False):
        self.stop = stop
        self.before = b'\x1f\x00' * (480 * 320)
        self.after = b'\xe0\x07' * (480 * 320)
        self.lock = bytes(480 * 320 * 2)
        self.locked = starts_locked
        self.fid = self.touch_events = self.button_events = self.releases = self.moves = 0
        self.contact = self.show_after = self.streaming = False
        self.change_screen = True
        self.disconnect_on_touch = self.disconnected = False
        self.next_frame = 0
        self.input_commands = []
        self.read_offset = 0
        self.replies = bytearray()
        self.pending = b''

    def close(self):
        pass

    def write(self, data):
        for command in data.decode().splitlines():
            if command == 'input.status':
                self.replies.extend(b'[XRING_BL] GIULIA INPUT: available=1 touch=1 keyboard=0 buttons=1\r\n')
            elif command.startswith('screen.configure '):
                self.replies.extend(b'GIULIA SCREEN: configured max_size=480 max_fps=30 width=480 height=320\r\n')
            elif command == 'screen.start':
                self.streaming = True
            elif command == 'screen.stop':
                self.streaming = False
                self.replies.extend(b'GIULIA SCREEN: stopped\r\n')
                screen = mirror.debug_screen
                header = screen.HEADER.pack(screen.MAGIC, self.fid + 1, 2, 0, 0, 0, 0, 0, 0, 0, 0)
                self.replies.extend(header[:40] + struct.pack('<I', binascii.crc32(header[8:40])))
            elif command == 'status':
                self.replies.extend((f'[XRING_BL] [VIOLIN_USB_CMD] cfg=1 dtr=1 spd=0 tx=0/0 rx=0/0 log=0/0 '
                    f'scr={int(self.streaming)} fr={self.fid} cap_us=1000 touch={self.touch_events} '
                    f'btn={self.button_events} err=0\r\n').encode())
            elif command == 'input.release':
                self.contact = False
                self.releases += 1
            elif command in ('input.button home 1', 'input.button home 0'):
                self.button_events += 1
                if command.endswith(' 0'):
                    self.locked = False
                    self.show_after = False
            elif touch := re.fullmatch(r'input.touch (down|move|up|cancel) (\d+) (\d+)', command):
                self.input_commands.append(command)
                self.touch_events += 1
                if touch[1] == 'down':
                    self.contact = True
                elif touch[1] == 'move':
                    self.moves += 1
                elif self.contact:
                    self.contact = False
                    self.show_after = self.change_screen and touch[1] == 'up'
                    self.disconnected = self.disconnect_on_touch and touch[1] == 'up'
        return len(data)

    def read(self, count):
        if self.stop.is_set():
            raise KeyboardInterrupt
        if self.disconnected:
            raise OSError('Simulated USB disconnect')
        if self.pending and self.read_offset < len(self.pending):
            start = self.read_offset
            self.read_offset += count
            return self.pending[start:self.read_offset]
        if self.replies:
            reply = bytes(self.replies)
            self.replies.clear()
            return reply
        now = time.monotonic()
        if not self.streaming or now < self.next_frame:
            time.sleep(0.001)
            return b''
        self.next_frame = now + 1/30
        self.fid += 1
        pixels = self.lock if self.locked else (self.after if self.show_after else self.before)
        self.pending = frame_packets(self.fid, pixels)
        self.read_offset = count
        return self.pending[:count]


def frame_packets(fid, pixels):
    screen = mirror.debug_screen
    frame_crc = binascii.crc32(pixels)
    encoded = bytearray()
    for offset in range(0, len(pixels), screen.MAX_CHUNK):
        payload = pixels[offset:offset + screen.MAX_CHUNK]
        header = screen.HEADER.pack(screen.MAGIC, fid, 0, 480, 320, len(pixels), offset,
                                    len(payload), binascii.crc32(payload), frame_crc, 0)
        encoded.extend(header[:40] + struct.pack('<I', binascii.crc32(header[8:40])) + payload)
    return bytes(encoded)


if __name__ == '__main__':
    unittest.main()
