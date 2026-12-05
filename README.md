# UniXNU-usb-mirror

Self-contained **high-FPS USB-C live screen mirroring (`GSC2` dirty-tile + RLE565), real-time console log streaming, low-latency multi-touch reverse-control, and Miuix HyperOS WebGL2 viewer** for **UniXNU** on Xiaomi Pad 7S Pro (`violin` / `O81A` / XRING O1).

> **中文简介**：面向 `UniXNU`（小米平板 7S Pro / `violin` / 玄戒 O1）的独立全栈 **USB-C 高清高帧投屏、串口日志与低延迟多点触控反控模块**。单条 USB 2.0 High-Speed CDC-ACM 虚拟串口免驱运行（Windows 原生 `usbser.sys`，Python 零第三方包依赖），支持 **`GSC2` 64×32 脏块 + RLE565 压缩 + 2×2 盒式锐化缩放**（最高 `1920×1282 @ 60 FPS`，兼容 `GSC1`）、**全双工 Overlapped 串口 + WebSocket 125 Hz 反控与多点触控（`input.mt` / `Ctrl+滚轮` 双指缩放）**，以及基于 **Miuix（小米澎湃 OS 设计语言）** 的深浅双色 WebGL2 实时渲染界面。

## Preview (Miuix WebGL2 Viewer)

### Light Mode (Default Mirroring · `1280×854 @ 60 FPS`)

![Miuix Light Mode](docs/assets/miuix-light.png)

### Dark Mode (Reverse Control Active · WebSocket 125 Hz Touch)

![Miuix Dark Mode](docs/assets/miuix-dark.png)

## Real-Hardware Benchmarks (Xiaomi Pad 7S Pro / XRING O1)

Measured over a single USB 2.0 High-Speed CDC-ACM link (`478.4 MB` total Bulk IN, `3,177` frames, `468` touch events, **`0` USB bus errors**, **`70%`** 8-core `FastFb` hit rate, **`3.84×`** end-to-end compression):

| Profile | Protocol | Resolution | Avg Capture (`cap_us`) | Avg Wire Bandwidth | Highlights |
| --- | --- | --- | --- | --- | --- |
| Legacy baseline | `GSC1` | `480×320` | `16,215 µs` | `~9.0 MB/s` | Pre-V2 single-threaded WC read |
| **V2 Default** | `GSC2` | `1280×854` | **`439 µs`** (`37×` faster) | **`1.24 MB/s`** (`0.01 MB/s` idle) | `59.5 fps` idle / `32.0 fps` full-swipe |
| **V2 HiDPI (2×2 Box)** | `GSC2` | `1600×1068` | **`491 µs`** (`33×` faster) | **`1.25 MB/s`** (`0.02 MB/s` idle) | **`57.8 fps`** real Chrome WebGL2 paint (`0` wire errors) |
| **V2 Max Resolution** | `GSC2` | `1920×1282` | **`2,128 µs`** (`7.6×` faster) | **`1.99 MB/s`** | `85.5 fps` active dirty-tile burst (`0` wire errors) |

## Architecture & Highlights

- **Single USB-C Cable, Zero Custom Host Drivers**: Exposes a standard USB 2.0 High-Speed CDC-ACM COM port (`VID=0x1209`, `PID=0x564C`, Windows built-in `usbser.sys`), multiplexing `GSC2`/`GSC1` frames, text/multi-touch reverse-control commands, and paced kernel console logs.
- **High-FPS `GSC2` Protocol & Triple-Buffered Kernel Capture (`kernel/`)**:
  - `kernel/include/XringUsbScreenCore.h`: ARMv8 hardware IEEE CRC32 (`crc32x`/`crc32w`/`crc32b`), 64-byte GPR `ldp`/`stp` WC burst reader, integer 2×2 box-filter downsampler (for sharp `1600×1068` half-native 3.2K), `GSC2` 64×32 dirty-tile diffing + QOI-inspired `RLE565` encoder, `XR_GSC2_PKT_PAD` ZLP guard, `input.mt` 5-slot multi-touch (`IDs 11..15 < 30`), and race-free `XrTouchMuxState` / `XrButtonMuxState`.
  - `kernel/include/XringDwc3CdcCore.h` & `XringDwc3Regs.h`: Polled non-coherent Synopsys DWC3 USB2-HS CDC-ACM engine (`32 KiB` DMA pool, Bulk IN `ISP_IMI = 0`, accurate `DEPEVT_STATUS_BUSERR` accounting).
  - `kernel/XringDwc3Cdc.cpp`: Triple-buffered (`currRgb565` / `prevRgb565` / `fastFbRgb565`) continuous 8-core `FastFb` piggyback capture, zero-capture static-frame skip (`64 B` heartbeat), `4604 B` TRB `usbser.sys`-safe packing overlapped with TRB flight, `500 µs`/`200 µs` zero-leeway wakeup, and stream-mode `kprintf` log pacing (feature-gated `XR_DWC3_ENABLE_OPT_EXTRAS`, default `0`).
- **Zero-Dependency Full-Duplex Host Stack & Miuix WebGL2 UI (`host/`)**:
  - `violin_live_log.py`: Pure `ctypes` `Win32Serial` with clean binary `DCB.fBits = 0x1011` and `overlapped=True` (`FILE_FLAG_OVERLAPPED` + separate RX/TX events + `CancelIoEx`) for full-duplex concurrent RX/TX.
  - `violin_mirror.py`: Dedicated `mirror-tx` + `mirror-pub` threads, automatic `screen.proto 2` negotiation (`--legacy-gsc1` override), zero-PNG live WebSocket push with lazy `/frame.png` encoding, and live `wire_bps`/`cap_us`/`compression_ratio` telemetry.
  - `debug_screen.py`: Unified `GSC1` + `GSC2` (`RLE565`) `ScreenWire` decoder, RFC 6455 `/ws` binary `VFM2` frame push + JSON reverse-control endpoint, and `ScreenControl` (`60 FPS`, `proto`, `keyframe`, `mt`).
  - `debug_screen_viewer.html`: Zero-dependency **Miuix (HyperOS)** Light/Dark/Auto UI (`Colors.kt` tokens, 16 px Squircle cards, 49×28 switches, capsule slider, frosted glass quick-dock), **WebGL2 `RGB565` `gl.texSubImage2D` dirty-tile GPU renderer** (with Canvas2D & HTTP `/frame.png` fallbacks), **125 Hz WebSocket pointermove**, native multi-touch + **`Ctrl+Wheel` pinch-to-zoom**, and **10 ms paced inertial wheel scrolling**.
  - `mirror_ctl.py`, `verify_usb_mirror.mjs`, `run_usb_mirror_suite.py`: CLI control and headless Chrome DevTools visual/telemetry acceptance harness.

## Repository Layout

```text
UniXNU-usb-mirror/
├── LICENSE                       # BSD-2-Clause-Patent
├── README.md
├── docs/
│   ├── assets/
│   │   ├── miuix-light.png       # Miuix WebGL2 viewer light-mode screenshot
│   │   └── miuix-dark.png        # Miuix WebGL2 viewer dark-mode screenshot
│   ├── protocol.md               # GSC1/GSC2 wire framing, RLE565, input.mt, USB HS invariants
│   ├── spec-v2-optimization.md   # V2 architecture & bottleneck elimination spec
│   └── kernel-integration.md     # Wiring display/FastFb/touch/button hooks into XNU
├── host/
│   ├── violin_mirror.py          # USB-C live screen mirror + WebSocket/HTTP server
│   ├── mirror_ctl.py             # CLI helper (tap, swipe, home, screenshot, status)
│   ├── violin_live_log.py        # Zero-dep overlapped Win32Serial & live log viewer
│   ├── debug_screen.py           # GSC1+GSC2 ScreenWire decoder, RFC 6455 /ws & ScreenControl
│   ├── debug_screen_viewer.html  # Miuix HyperOS WebGL2 + 125 Hz WebSocket viewer UI
│   ├── verify_usb_mirror.mjs     # Headless Chrome DevTools acceptance verifier
│   ├── run_usb_mirror_suite.py   # Unattended unlock/touch/return-home acceptance suite
│   └── tests/
│       └── test_violin_mirror.py # Host unit, GSC2/WS, regression & Chrome integration tests
├── kernel/
│   ├── include/
│   │   ├── XringUsbScreenCore.h  # Pure C11 GSC1/GSC2/RLE565/2x2 box + multi-touch core
│   │   ├── XringDwc3CdcCore.h    # Pure C11 DWC3 USB2-HS CDC-ACM gadget engine
│   │   └── XringDwc3Regs.h       # XRING O1 DWC3/USB register constants
│   ├── XringDwc3Cdc.cpp          # XNU arm64e kernel driver (triple-buffered FastFb)
│   └── tests/
│       ├── test_xring_usb_screen_core.c
│       ├── test_xring_dwc3_cdc_core.c
│       └── run_tdd.sh            # ASan+UBSan C11 tests + C11->Python GSC1/GSC2 interop
└── tests/
    └── run_all.ps1               # Combined Windows + Chrome + WSL verification runner
```

## Quick Start (Host Side)

### 1. Start Live Mirror & Miuix Web Reverse-Control UI

```powershell
# Auto-detects VID=1209 PID=564C COM port, negotiates GSC2 (1280x854 @ 60 FPS), opens http://127.0.0.1:8765/
python host/violin_mirror.py

# 3.2K Half-Native 2x2 box-filtered sharp mode at 60 FPS
python host/violin_mirror.py --max-size 1600 --max-fps 60

# Force legacy GSC1 protocol (for A/B testing or older kernels)
python host/violin_mirror.py --legacy-gsc1 --max-size 695 --max-fps 30
```

### 2. Drive Reverse Control via CLI (`mirror_ctl.py`)

```powershell
python host/mirror_ctl.py wait 60
python host/mirror_ctl.py status
python host/mirror_ctl.py frame out/snap.png
python host/mirror_ctl.py home
python host/mirror_ctl.py tap 0.50 0.50
python host/mirror_ctl.py swipe 0.50 0.96 0.50 0.35
```

### 3. Live Serial Console Only

```powershell
python host/violin_live_log.py --out out/usb-live.log
```

## Verification & Tests

```powershell
# Combined Windows Python + Headless Chrome + WSL C11 ASan/UBSan + GSC1/GSC2 interop
pwsh -NoProfile -File tests/run_all.ps1 -WithChrome
```

## License

Licensed under **BSD-2-Clause-Patent** (see [LICENSE](LICENSE)). `host/debug_screen.py` and `host/debug_screen_viewer.html` are derived from [`UniXNU/UniXNU`](https://github.com/UniXNU/UniXNU) under the same BSD-2-Clause-Patent license. No Apple or OEM proprietary firmware binaries are included.
