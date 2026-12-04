# UniXNU-usb-mirror

Self-contained **USB-C live screen mirroring, real-time console log streaming, and remote touch/button reverse-control module** for **UniXNU** on Xiaomi Pad 7S Pro (`violin` / `O81A` / XRING O1).

> **中文简介**：面向 `UniXNU`（小米平板 7S Pro / `violin` / 玄戒 O1）的独立全栈 **USB-C 实时投屏、串口日志与触控/按键反控模块**。单条 USB 2.0 High-Speed CDC-ACM 虚拟串口同时复用实时日志、`GSC1` 帧流与反向触控/实体按键注入（Windows 原生 `usbser.sys` 免驱，Python 零第三方包依赖），包含自包含浏览器查看器、CLI 控制工具、无头 Chrome 自动化验收套件，以及纯 C11 协议/USB 驱动核心与双端单测。

## Architecture & Highlights

- **Single USB-C Cable, Zero Custom Host Drivers**: Exposes a standard USB 2.0 High-Speed CDC-ACM COM port (`VID=0x1209`, `PID=0x564C`, Windows built-in `usbser.sys`), multiplexing kernel `kprintf` logs, `GSC1` RGB565 frames, and text control commands.
- **Zero-Dependency Windows Host Stack (`host/`)**:
  - `violin_mirror.py`: Localhost web server (`http://127.0.0.1:8765/`) with decoupled serial I/O vs. `FramePublisher` worker, 16-row chunked `fast_rgb565_png` (eliminates Python GIL stalls), lock-free NTFS archival (`FastScreenStore`), and `MirrorControl` prefix-tolerant reply parser.
  - `debug_screen.py` & `debug_screen_viewer.html`: Self-contained `GSC1` `ScreenWire` decoder, `ScreenControl` lease manager, and 30 Hz browser canvas viewer with touch/drag & hardware button controls (derived from `UniXNU/UniXNU` under BSD-2-Clause-Patent).
  - `violin_live_log.py`: Pure `ctypes` Win32 serial wrapper (`Win32Serial`) with clean binary `DCB.fBits = 0x1011`, reusable 64 KiB read buffer, and `VID_1209&PID_564C` auto-discovery.
  - `mirror_ctl.py`: Lightweight CLI automation helper (`wait`, `status`, `frame`, `home`, `tap`, `tap_multi`, `swipe`).
  - `verify_usb_mirror.mjs` & `run_usb_mirror_suite.py`: Node.js 22+ headless Chrome DevTools browser-driven visual & telemetry acceptance harness.
- **Pure C11 Protocol Core & XNU `arm64e` Driver (`kernel/`)**:
  - `kernel/include/XringUsbScreenCore.h`: IEEE CRC32, aspect-preserving BGRA8888→RGB565 capture, non-512B-aligned ZLP-safe TRB packer, `screen.*`/`input.*` command parser, 4-second dead-man release lease, iPadOS 27 `BKTouchContactSet`-compliant `XR_REMOTE_TOUCH_CONTACT_ID = 11` (`< 30`), and race-free `XrTouchMuxState` / `XrButtonMuxState`.
  - `kernel/include/XringDwc3CdcCore.h` & `XringDwc3Regs.h`: Polled non-coherent Synopsys DWC3 USB2-HS CDC-ACM engine with Bulk IN `ISP_IMI = 0` and short-transfer residual diagnostics.
  - `kernel/XringDwc3Cdc.cpp`: XNU kernel driver with feature-gated optional opt-pack extensions (`XR_DWC3_ENABLE_OPT_EXTRAS`, default `0`).

## Repository Layout

```text
UniXNU-usb-mirror/
├── LICENSE                       # BSD-2-Clause-Patent
├── README.md
├── docs/
│   ├── protocol.md               # GSC1 wire framing, commands, iPadOS 27 touch contract
│   └── kernel-integration.md     # Wiring display/touch/button hooks into XNU
├── host/
│   ├── violin_mirror.py          # USB-C live screen mirror + reverse-control web server
│   ├── mirror_ctl.py             # CLI helper (tap, swipe, home, screenshot, status)
│   ├── violin_live_log.py        # Zero-dep Win32Serial & standalone live log viewer
│   ├── debug_screen.py           # Self-contained GSC1 wire decoder & HTTP viewer backend
│   ├── debug_screen_viewer.html  # 30 Hz browser viewer UI
│   ├── verify_usb_mirror.mjs     # Headless Chrome DevTools acceptance verifier
│   ├── run_usb_mirror_suite.py   # Unattended unlock/touch/return-home acceptance suite
│   └── tests/
│       └── test_violin_mirror.py # Host unit, regression & Chrome fixture integration tests
├── kernel/
│   ├── include/
│   │   ├── XringUsbScreenCore.h  # Pure C11 GSC1 + remote input & mux core
│   │   ├── XringDwc3CdcCore.h    # Pure C11 DWC3 USB2-HS CDC-ACM gadget engine
│   │   └── XringDwc3Regs.h       # XRING O1 DWC3/USB register constants
│   ├── XringDwc3Cdc.cpp          # XNU arm64e kernel driver
│   └── tests/
│       ├── test_xring_usb_screen_core.c
│       ├── test_xring_dwc3_cdc_core.c
│       └── run_tdd.sh            # ASan+UBSan C11 tests + C11->Python GSC1 interop check
└── tests/
    └── run_all.ps1               # Combined Windows + WSL verification runner
```

## Quick Start (Host Side)

### 1. Start Live Mirror & Web Reverse-Control UI

```powershell
# Auto-detects VID=1209 PID=564C COM port and opens http://127.0.0.1:8765/
python host/violin_mirror.py

# Custom resolution / FPS ceiling / explicit COM port
python host/violin_mirror.py --port COM4 --max-size 695 --max-fps 30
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

### 4. Unattended Browser Acceptance Suite

```powershell
python host/run_usb_mirror_suite.py --home path/to/home-scenario.json --touch path/to/touch-scenario.json
# Optional: pin to a specific USB serial via --serial <SERIAL> or $env:VIOLIN_USB_SERIAL
```

## Verification & Tests

### Run Everything (PowerShell 7 + WSL)

```powershell
pwsh -NoProfile -File tests/run_all.ps1 -WithChrome
```

### Individual Suites

```powershell
# Host Python unit & regression tests (Windows / Linux / macOS)
python -m unittest discover -s host/tests -p 'test_*.py' -v

# C11 ASan+UBSan + C11->Python GSC1 interop (Linux / WSL)
bash kernel/tests/run_tdd.sh
```

## Using as a Submodule in `UniXNU-violin`

```sh
git clone --recurse-submodules https://github.com/liang1228/UniXNU-violin.git
# or in an existing checkout:
git submodule update --init --recursive
```

## License

Licensed under **BSD-2-Clause-Patent** (see [LICENSE](LICENSE)). `host/debug_screen.py` and `host/debug_screen_viewer.html` are derived from [`UniXNU/UniXNU`](https://github.com/UniXNU/UniXNU) under the same BSD-2-Clause-Patent license. No Apple or OEM proprietary firmware binaries are included.
