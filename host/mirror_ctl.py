"""CLI helper for driving violin_mirror.py (http://127.0.0.1:8765/) reverse-control API."""
import json
import os
from pathlib import Path
import re
import sys
import time
import urllib.request

BASE = os.environ.get("VIOLIN_MIRROR_URL", "http://127.0.0.1:8765").rstrip("/")
OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def get_token():
    html = OPENER.open(BASE + "/", timeout=5).read().decode("utf-8", "replace")
    for pat in (
        r"const\s+TOKEN\s*=\s*'([^']+)'",
        r'const\s+TOKEN\s*=\s*"([^"]+)"',
        r'X-Screen-Token[\'"\s:]+[\'"]([A-Za-z0-9_-]{16,})[\'"]',
        r'token\s*[:=]\s*[\'"]([A-Za-z0-9_-]{16,})[\'"]',
    ):
        m = re.search(pat, html, re.IGNORECASE)
        if m:
            return m.group(1)
    raise RuntimeError("Could not extract viewer token from HTML")


def get_status():
    return json.loads(OPENER.open(BASE + "/status", timeout=5).read().decode("utf-8"))


def save_frame(path):
    data = OPENER.open(BASE + "/frame.png", timeout=5).read()
    Path(path).write_bytes(data)
    return len(data)


def post_ctl(token, payload):
    body = json.dumps(payload).encode("utf-8")
    req = urllib.request.Request(
        BASE + "/control",
        data=body,
        method="POST",
        headers={
            "Content-Type": "application/json",
            "Origin": BASE,
            "X-Screen-Token": token,
        },
    )
    with OPENER.open(req, timeout=5) as resp:
        return json.loads(resp.read().decode("utf-8"))


def wait_ready(timeout_sec=100):
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        try:
            st = get_status()
            if (
                st.get("connection") == "diagnostic"
                and st.get("input_available")
                and st.get("frames", 0) > 2
            ):
                return st
        except Exception:
            pass
        time.sleep(1)
    raise TimeoutError("Timed out waiting for USB mirror diagnostic connection + live frames + input")


def main():
    cmd = sys.argv[1]
    if cmd == "wait":
        st = wait_ready(int(sys.argv[2]) if len(sys.argv) > 2 else 100)
        print(json.dumps(st, indent=2))
        return
    if cmd == "status":
        print(json.dumps(get_status(), indent=2))
        return
    if cmd == "frame":
        n = save_frame(sys.argv[2])
        print(f"SAVED {sys.argv[2]} ({n} bytes)")
        return

    tok = get_token()
    if cmd == "home":
        post_ctl(tok, {"action": "control", "enabled": True})
        time.sleep(0.15)
        post_ctl(tok, {"action": "key", "key": "home", "pressed": True})
        time.sleep(0.12)
        post_ctl(tok, {"action": "key", "key": "home", "pressed": False})
        time.sleep(0.15)
        post_ctl(tok, {"action": "control", "enabled": False})
        print("HOME sent")
    elif cmd == "tap":
        u, v = float(sys.argv[2]), float(sys.argv[3])
        x, y = round(u * 65535), round(v * 65535)
        post_ctl(tok, {"action": "control", "enabled": True})
        time.sleep(0.12)
        post_ctl(tok, {"action": "touch", "phase": "down", "x": x, "y": y})
        time.sleep(0.09)
        post_ctl(tok, {"action": "touch", "phase": "up", "x": x, "y": y})
        time.sleep(0.12)
        post_ctl(tok, {"action": "control", "enabled": False})
        print(f"TAP ({u:.4f}, {v:.4f}) -> ({x}, {y}) sent")
    elif cmd == "tap_multi":
        # Usage: mirror_ctl.py tap_multi u1,v1 u2,v2 ... (keeps control enabled across rapid taps)
        pairs = [tuple(map(float, arg.split(","))) for arg in sys.argv[2:]]
        post_ctl(tok, {"action": "control", "enabled": True})
        time.sleep(0.12)
        try:
            for u, v in pairs:
                x, y = round(u * 65535), round(v * 65535)
                post_ctl(tok, {"action": "touch", "phase": "down", "x": x, "y": y})
                time.sleep(0.06)
                post_ctl(tok, {"action": "touch", "phase": "up", "x": x, "y": y})
                time.sleep(0.14)
        finally:
            post_ctl(tok, {"action": "control", "enabled": False})
        print(f"TAP_MULTI {len(pairs)} taps sent")
    elif cmd == "swipe":
        u1, v1, u2, v2 = map(float, sys.argv[2:6])
        steps = 8
        post_ctl(tok, {"action": "control", "enabled": True})
        time.sleep(0.12)
        post_ctl(tok, {"action": "touch", "phase": "down", "x": round(u1 * 65535), "y": round(v1 * 65535)})
        for i in range(1, steps + 1):
            time.sleep(0.035)
            uu = u1 + (u2 - u1) * i / steps
            vv = v1 + (v2 - v1) * i / steps
            post_ctl(tok, {"action": "touch", "phase": "move", "x": round(uu * 65535), "y": round(vv * 65535)})
        time.sleep(0.04)
        post_ctl(tok, {"action": "touch", "phase": "up", "x": round(u2 * 65535), "y": round(v2 * 65535)})
        time.sleep(0.12)
        post_ctl(tok, {"action": "control", "enabled": False})
        print(f"SWIPE ({u1:.3f},{v1:.3f}) -> ({u2:.3f},{v2:.3f}) sent")
    else:
        raise ValueError(f"Unknown command: {cmd}")


if __name__ == "__main__":
    main()
