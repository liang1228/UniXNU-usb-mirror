#!/usr/bin/env python3
"""Run unattended USB screen mirror & reverse-control acceptance against a booted UniXNU device."""
import argparse
import base64
from datetime import datetime
import json
import os
from pathlib import Path
import queue
import re
import subprocess
import sys
import threading

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import violin_mirror as mirror  # noqa: E402

DEFAULT_SERIAL = os.environ.get('VIOLIN_USB_SERIAL', '').strip()
DEFAULT_OUT_BASE = mirror.ROOT / 'out' / 'unattended'


def find_target_port(serial=None):
    """Locate the COM port for VID_1209&PID_564C, optionally pinned to a specific USB serial."""
    target_serial = (DEFAULT_SERIAL if serial is None else serial).strip()
    if target_serial and not re.fullmatch(r'[A-Za-z0-9._-]{1,64}', target_serial):
        raise ValueError(f'Invalid USB serial format: {target_serial!r}')
    if target_serial:
        match_expr = f"$parent -eq 'USB\\VID_1209&PID_564C\\{target_serial}'"
    else:
        match_expr = "$parent -like 'USB\\VID_1209&PID_564C\\*'"
    probe = rf"""
        Get-PnpDevice -PresentOnly -Class Ports | ForEach-Object {{
            if ($_.FriendlyName -match '\((COM\d+)\)$') {{
                $port = $Matches[1]
                $parent = (Get-PnpDeviceProperty -InstanceId $_.InstanceId -KeyName DEVPKEY_Device_Parent -ErrorAction SilentlyContinue).Data
                if ({match_expr}) {{ $port }}
            }}
        }}
    """
    encoded_probe = base64.b64encode(probe.encode('utf-16-le')).decode('ascii')
    try:
        result = subprocess.run(
            ['pwsh', '-NoProfile', '-NonInteractive', '-EncodedCommand', encoded_probe],
            capture_output=True, text=True, timeout=10, check=True,
        )
    except subprocess.TimeoutExpired:
        print('[USB_SUITE] Windows PnP query timed out; waiting for the target port.', flush=True)
        return None
    ports = result.stdout.split()
    if not ports:
        return None
    if len(ports) != 1 or not re.fullmatch(r'COM\d+', ports[0]):
        label = target_serial or 'VID_1209&PID_564C'
        raise RuntimeError(f'Expected one COM port for {label}, received {ports!r}')
    return ports[0]


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out-dir', type=Path, help='New evidence directory for this run')
    parser.add_argument('--home', type=Path, required=True, help='Home unlock scenario JSON (action=home)')
    parser.add_argument('--touch', type=Path, required=True, help='Touch interaction scenario JSON (action=touch)')
    parser.add_argument('--serial', default=DEFAULT_SERIAL, help='Optional USB device serial to pin (or set VIOLIN_USB_SERIAL)')
    parser.add_argument('--wait-sec', type=int, default=120, help='Maximum initial USB and recognized screen wait')
    parser.add_argument('--chrome', type=Path, help='Chrome executable override')
    args = parser.parse_args(argv)
    if not 1 <= args.wait_sec <= 240:
        parser.error('--wait-sec must be between 1 and 240')
    return args


def run_step(args, out, url, scenario, wait_sec, fixture, connection=None, accept_target=False):
    out.mkdir()
    command = [
        'node', str(mirror.HERE / 'verify_usb_mirror.mjs'),
        '--url', url, '--scenario', str(scenario),
        '--out-dir', str(out), '--wait-ms', str(wait_sec * 1000), '--wait-start',
    ]
    if fixture:
        command.append('--fixture')
    if args.chrome:
        command.extend(['--chrome', str(args.chrome)])
    if accept_target:
        command.append('--accept-already-after')
    if connection is not None:
        command.extend(['--connection-id', str(connection)])
    report_path = out / 'report.json'
    try:
        with (out / 'browser.log').open('w', encoding='utf-8') as log:
            child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
            try:
                code = child.wait(timeout=wait_sec + 32)
            finally:
                if child.poll() is None:
                    try:
                        subprocess.run(['taskkill', '/PID', str(child.pid), '/T', '/F'],
                                       capture_output=True, timeout=5)
                    finally:
                        if child.poll() is None:
                            child.kill()
                        child.wait(timeout=5)
        report = json.loads(report_path.read_text(encoding='utf-8'))
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        return {'status': 'error', 'error': str(exc), 'browser_log': str(out / 'browser.log')}

    checks = report.get('checks', {})
    status = 'failed'
    if code == 0 and report.get('already_at_target'):
        status = 'already_at_target'
    elif code == 0 and report.get('passed'):
        status = 'passed'
    elif not report.get('input_attempted'):
        status = 'blocked'
    return {
        'status': status,
        'report': str(report_path),
        'error': report.get('error'),
        'connection_id': report.get('connection_id'),
        'checks': checks,
        'fps': report.get('fps', {}),
    }


def run_suite(args, *, fixture=False):
    stamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    out = (args.out_dir or (DEFAULT_OUT_BASE / stamp)).resolve()
    out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()):
        raise ValueError(f'Evidence directory is already in use: {out}')
    print(f'[USB_SUITE] Evidence: {out}', flush=True)
    serial = (getattr(args, 'serial', '') or '').strip()
    summary = {
        'status': 'blocked',
        'source': 'simulated USB' if fixture else 'UniXNU USB',
        'serial': None if (fixture or not serial) else serial,
        'steps': {},
        'cleanup': {},
    }
    steps = summary['steps']
    stop = threading.Event()
    ready = queue.Queue()
    viewer = worker = None
    host_errors = []
    host_args = argparse.Namespace(
        out_dir=out / 'mirror', port=None, max_size=480, max_fps=30,
        no_browser=True, no_autostart=False, print_log=False, log=None,
    )

    def port_finder():
        return find_target_port(serial) if serial else find_target_port()

    def serve():
        try:
            mirror.run_mirror(host_args, stop_event=stop, viewer_ready=ready.put, find_port=port_finder)
        except Exception as exc:
            host_errors.append(str(exc))
            ready.put(None)

    try:
        home = json.loads(args.home.read_text(encoding='utf-8'))
        touch = json.loads(args.touch.read_text(encoding='utf-8'))
        if (not isinstance(home, dict) or not isinstance(touch, dict) or
                home.get('action') != 'home' or touch.get('action', 'touch') != 'touch'):
            raise ValueError('The suite requires a Home scenario and a touch scenario.')
        for scenario, path in ((home, args.home), (touch, args.touch)):
            for direction in ('before', 'after'):
                if not (path.parent / scenario[direction]).is_file():
                    raise ValueError(f'Missing {direction} reference for {path}')
        restore = out / 'return-home-scenario.json'
        restore.write_text(
            json.dumps({
                'action': 'home',
                'before': str((args.touch.parent / touch['after']).resolve()),
                'after': str((args.touch.parent / touch['before']).resolve()),
                'region': touch.get('region', [0, 0, 1, 1]),
                'maxDistance': touch.get('maxDistance', 0.06),
                'minPreviewFps': touch['minPreviewFps'],
            }, indent=2) + '\n',
            encoding='utf-8',
        )

        worker = threading.Thread(target=serve, name='usb-mirror', daemon=True)
        worker.start()
        viewer = ready.get(timeout=8)
        if viewer is None:
            raise RuntimeError('The USB mirror did not start.')
        unlock = run_step(args, out / 'unlock', viewer.url, args.home, args.wait_sec, fixture, accept_target=True)
        steps['unlock'] = unlock
        if unlock['status'] != 'blocked':
            summary['status'] = 'failed'
        unlocked = unlock['status'] in ('passed', 'already_at_target') or (
            unlock.get('checks', {}).get('expected_after') and unlock['checks'].get('control_disabled'))
        if unlocked and unlock.get('connection_id') is not None:
            connection = unlock['connection_id']
            steps['touch'] = run_step(args, out / 'touch', viewer.url, args.touch, 15, fixture, connection)
            steps['return_home'] = run_step(
                args, out / 'return-home', viewer.url, restore, 15, fixture, connection, accept_target=True,
            )
            if (unlock['status'] in ('passed', 'already_at_target') and steps['touch']['status'] == 'passed'
                    and steps['return_home']['status'] == 'passed'):
                summary['status'] = 'passed'
    except (OSError, ValueError, KeyError, RuntimeError, queue.Empty, KeyboardInterrupt) as exc:
        summary['error'] = str(exc) or type(exc).__name__
    finally:
        stop.set()
        if worker is not None:
            worker.join(timeout=12)
            summary['cleanup']['mirror_closed'] = not worker.is_alive()
        if viewer is not None and not worker.is_alive():
            with viewer.store.lock:
                summary['cleanup'].update(viewer.store.info.get('shutdown', {}))
        if host_errors:
            summary['host_errors'] = host_errors
        if summary['status'] == 'passed' and (host_errors or not all(
                summary['cleanup'].get(key) for key in ('mirror_closed', 'input_release_sent', 'stream_stop_confirmed'))):
            summary['status'] = 'failed'
        pending = out / 'summary.json.tmp'
        pending.write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
        pending.replace(out / 'summary.json')
        print(f"[USB_SUITE] {summary['status']} — {out / 'summary.json'}", flush=True)
    return {'passed': 0, 'failed': 1, 'blocked': 2}[summary['status']]


if __name__ == '__main__':
    raise SystemExit(run_suite(parse_args()))
