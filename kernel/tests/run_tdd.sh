#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
INC_DIR="${REPO_ROOT}/kernel/include"
TMP_DIR="$(mktemp -d)"
trap 'rm -rf "${TMP_DIR}"' EXIT

CC_BIN="${CC:-gcc}"
CFLAGS=(-std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -I"${INC_DIR}")

echo "[TDD] Compiling and running test_xring_usb_screen_core..."
"${CC_BIN}" "${CFLAGS[@]}" "${SCRIPT_DIR}/test_xring_usb_screen_core.c" -o "${TMP_DIR}/test_xring_usb_screen_core"
"${TMP_DIR}/test_xring_usb_screen_core" --emit-stream "${TMP_DIR}/interop.gsc1"
"${TMP_DIR}/test_xring_usb_screen_core" --emit-stream-v2 "${TMP_DIR}/interop.gsc2"

echo "[TDD] Compiling and running test_xring_dwc3_cdc_core..."
"${CC_BIN}" "${CFLAGS[@]}" "${SCRIPT_DIR}/test_xring_dwc3_cdc_core.c" -o "${TMP_DIR}/test_xring_dwc3_cdc_core"
"${TMP_DIR}/test_xring_dwc3_cdc_core"

echo "[TDD] Verifying C11 GSC1 + GSC2 streams -> Python host/debug_screen.py ScreenWire interop..."
python3 - "${REPO_ROOT}/host" "${TMP_DIR}/interop.gsc1" "${TMP_DIR}/interop.gsc2" <<'PY'
import pathlib, struct, sys
host_dir, s1_path, s2_path = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2]), pathlib.Path(sys.argv[3])
sys.path.insert(0, str(host_dir))
import debug_screen

# 1. GSC1 interop
wire = debug_screen.ScreenWire()
logs, frames = wire.feed(s1_path.read_bytes())
assert wire.errors == 0, f"Unexpected GSC1 wire errors: {wire.errors}"
assert wire.stops == 1, f"Expected 1 GSC1 stop packet, got {wire.stops}"
assert len(frames) == 1, f"Expected 1 decoded GSC1 frame, got {len(frames)}"
fid, snap, w, h, pixels = frames[0]
assert (fid, snap, w, h) == (1, 0, 64, 48), frames[0][:4]
png = debug_screen.rgb565_png(w, h, pixels)
assert png.startswith(b"\x89PNG\r\n\x1a\n"), "Invalid PNG header"
log_text = logs.decode("utf-8")
assert "GIULIA INPUT: available=1 touch=1 keyboard=0 buttons=1" in log_text
assert "[VIOLIN_USB_LOG] mid-frame interleaved log" in log_text
assert "GIULIA SCREEN: stopped" in log_text
print(f"PASS: C11->Python GSC1 interop (frame={w}x{h}, png={len(png)}B, stops={wire.stops}, errors=0)")

# 2. GSC2 interop (keyframe + 1-tile edge delta + 0-tile static frame + PAD + stop)
wire2 = debug_screen.ScreenWire()
logs2, frames2 = wire2.feed(s2_path.read_bytes())
assert wire2.errors == 0, f"Unexpected GSC2 wire errors: {wire2.errors}"
assert wire2.stops == 1, f"Expected 1 GSC2 stop packet, got {wire2.stops}"
assert len(frames2) == 3, f"Expected 3 decoded GSC2 frames, got {len(frames2)}"
assert "[VIOLIN_USB_LOG] gsc2 interleaved" in logs2.decode("utf-8")

f1, f2, f3 = frames2
assert (f1[0], f1[2], f1[3], f1.proto, f1.dirty_tiles, f1.cap_us) == (1, 130, 70, 2, 9, 420)
assert (f2[0], f2[2], f2[3], f2.proto, f2.dirty_tiles, f2.cap_us) == (2, 130, 70, 2, 1, 420)
assert (f3[0], f3[2], f3[3], f3.proto, f3.dirty_tiles, f3.cap_us) == (3, 130, 70, 2, 0, 420)

def px_at(buf, w, x, y):
    off = (y * w + x) * 2
    return struct.unpack_from("<H", buf, off)[0]

# Frame 1: (0,0) Red, (50,50) Blue, (129,65) Blue
assert px_at(f1[4], 130, 0, 0) == 0xF800
assert px_at(f1[4], 130, 50, 50) == 0x001F
assert px_at(f1[4], 130, 129, 65) == 0x001F
# Frame 2 & Frame 3: bottom-right edge tile (129,65) turned Green, rest preserved
assert px_at(f2[4], 130, 0, 0) == 0xF800
assert px_at(f2[4], 130, 50, 50) == 0x001F
assert px_at(f2[4], 130, 129, 65) == 0x07E0
assert f3[4] == f2[4]
png2 = debug_screen.rgb565_png(130, 70, f2[4])
assert png2.startswith(b"\x89PNG\r\n\x1a\n")
print(f"PASS: C11->Python GSC2 interop (frames=3, dirty=[9,1,0], wire=[{f1.wire_bytes},{f2.wire_bytes},{f3.wire_bytes}]B, errors=0)")
PY
