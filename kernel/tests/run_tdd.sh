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

echo "[TDD] Compiling and running test_xring_dwc3_cdc_core..."
"${CC_BIN}" "${CFLAGS[@]}" "${SCRIPT_DIR}/test_xring_dwc3_cdc_core.c" -o "${TMP_DIR}/test_xring_dwc3_cdc_core"
"${TMP_DIR}/test_xring_dwc3_cdc_core"

echo "[TDD] Verifying C11 GSC1 stream -> Python host/debug_screen.py ScreenWire interop..."
python3 - "${REPO_ROOT}/host" "${TMP_DIR}/interop.gsc1" <<'PY'
import pathlib, sys
host_dir, stream_path = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
sys.path.insert(0, str(host_dir))
import debug_screen

wire = debug_screen.ScreenWire()
raw = pathlib.Path(stream_path).read_bytes()
logs, frames = wire.feed(raw)
assert wire.errors == 0, f"Unexpected wire errors: {wire.errors}"
assert wire.stops == 1, f"Expected 1 stop packet, got {wire.stops}"
assert len(frames) == 1, f"Expected 1 decoded frame, got {len(frames)}"
fid, snap, w, h, pixels = frames[0]
assert (fid, snap, w, h) == (1, 0, 64, 48), frames[0][:4]
png = debug_screen.rgb565_png(w, h, pixels)
assert png.startswith(b"\x89PNG\r\n\x1a\n"), "Invalid PNG header"
log_text = logs.decode("utf-8")
assert "GIULIA INPUT: available=1 touch=1 keyboard=0 buttons=1" in log_text
assert "[VIOLIN_USB_LOG] mid-frame interleaved log" in log_text
assert "GIULIA SCREEN: stopped" in log_text
print(f"PASS: C11->Python ScreenWire interop (frame={w}x{h}, png={len(png)}B, stops={wire.stops}, errors=0)")
PY
