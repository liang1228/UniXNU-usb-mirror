# Spec: UniXNU-usb-mirror v2 — High-Res 60 FPS GSC2, Ultra-Low-Latency Reverse Control & Miuix UI

## 1. Objective

Upgrade the full-stack USB-C screen mirroring and reverse-control pipeline for Xiaomi Pad 7S Pro (`violin` / O81A / XRING O1) across four user-facing dimensions while preserving 100% wire/API backward compatibility with existing `GSC1`, `mirror_ctl.py`, and `verify_usb_mirror.mjs`:

1. **Resolution & Image Sharpness**: Raise maximum resolution from `1264×844` (nearest-neighbor) to **`1920×1282`** (with **`1280×854 @ 60 FPS`** as the default and **`1600×1068`** half-native 3.2K + 2×2 box filtering as the crisp HiDPI sweet spot).
2. **Frame Rate, Coherency & Bandwidth Efficiency**:
   - Raise FPS ceiling from `30` to **`60 FPS`** (`GSC1` default `30 FPS`).
   - Cut kernel capture latency from `16.2 ms (480p)` to **`0.44 ms (1280×854)` / `0.49 ms (1600×1068)`** via a **triple-buffered** (`currRgb565` / `prevRgb565` / `fastFbRgb565`) continuous 8-core `FastFb` piggyback capture path.
   - Add backward-compatible **`GSC2` 64×32 dirty-tile + QOI-style `RLE565`/cache compression**, ARMv8 hardware `crc32x/w/b`, atomic host `FRAME_END` tile commit with automatic `screen.keyframe` recovery, stream-mode `kprintf` log pacing (`<= 50 KB/s`), and **`4604 B` Bulk IN TRB packing** (staying strictly below Windows `usbser.sys`'s 16 KiB / 75% `12,288 B` high-water drop threshold even with two consecutive TRBs queued).
3. **Touch Responsiveness ("跟手性")**:
   - Browser → Host persistent **WebSocket (`/ws`)** with immediate `pointerdown`/`pointerup`, **`125 Hz` (8 ms)** coalesced `pointermove`, smooth 10 ms paced inertial wheel scrolling, and native multi-touch / `Ctrl+Wheel` pinch-to-zoom (`id = 11..15 < 30`).
   - Host **Overlapped full-duplex Win32 Serial (`FILE_FLAG_OVERLAPPED`)** with decoupled zero-stall RX reader thread and instant-wake TX writer thread (`< 0.5 ms` dispatch, never blocked behind `ReadFile`).
   - Kernel **zero-leeway `500 µs` / `200 µs`** CDC poll wakeup when DTR is active (replacing `IOSleep(2)` timer-leeway jitter).
4. **Miuix (HyperOS) Web UI**: Redesign `host/debug_screen_viewer.html` in faithful [`compose-miuix-ui/miuix`](https://github.com/compose-miuix-ui/miuix) design language (Light/Dark/Auto `Colors.kt` tokens, `TextStyles.kt` hierarchy, borderless 16 px cards, `SuperDropdown` popups, 49×28 Miuix switches, 28 px filled capsule slider, frosted floating dock, and **WebGL2 `RGB565` dirty-tile GPU rendering** with Canvas2D/HTTP fallbacks) while keeping zero third-party dependencies.

## 2. Protocol & Architecture

### 2.1 Backward-Compatible `GSC2` Wire Framing
- Default on connect remains **`GSC1`** (`\x00GSC1\r\n\x1a`) so upstream tools continue working without changes.
- Upgraded host negotiates **`screen.proto 2`** on connect:
  - Kernel replies: `GIULIA SCREEN: proto=2 max_width=1920 max_fps=60 codecs=raw,rle565,tile`
  - Legacy kernels reply `unknown command`; host stays transparently in `GSC1`.
- **`GSC2` 32-Byte Header** (little-endian):
  - `[0..7]` `magic` = `\x00GSC2\r\n\x1a`
  - `[8..11]` `frame_id` (`uint32`, monotonic non-zero)
  - `[12]` `pkt_type`: `0=FRAME_BEGIN`, `1=TILE_RAW_RGB565`, `2=TILE_RLE_RGB565`, `3=FRAME_END`, `4=STREAM_STOP`, `5=PAD`
  - `[13]` `flags`: `bit0=snapshot`, `bit1=keyframe`, `bit2=box_filtered`
  - `[14..15]` `x` (tile X px, or frame width on `BEGIN`/`END`)
  - `[16..17]` `y` (tile Y px, or frame height on `BEGIN`/`END`)
  - `[18..19]` `w` (tile width `1..64`, or dirty tile count on `BEGIN`/`END`)
  - `[20..21]` `h` (tile height `1..32`, or capture duration `cap_us` clamped to `65535` on `END`)
  - `[22..23]` `payload_len` (`0..4096`)
  - `[24..27]` `payload_crc` (IEEE 802.3 CRC32 of payload, or `0` if `payload_len == 0`)
  - `[28..31]` `header_crc` (IEEE 802.3 CRC32 of bytes `[8..27]`)
- **RLE565 + 64-Entry Hash Cache Tile Codec** (pure integer C11, 0% worst-case overhead via per-tile fallback to `TILE_RAW_RGB565`):
  - `0x00..0x7F`: repeat next `uint16_t` LE pixel `(ctrl + 1)` times (`1..128`)
  - `0x80..0xBF`: copy next `(ctrl & 0x3F) + 1` raw `uint16_t` LE pixels (`1..64`)
  - `0xC0..0xFF`: emit cached pixel `cache[ctrl & 0x3F]` (`idx = ((px * 0x9E37u) >> 10) & 0x3Fu`)
- **Bulk IN USB2-HS Sizing & `usbser.sys` Safety**:
  - `XR_CDC_DMA_TOTAL_BYTES = 32768u`, `XR_CDC_BULK_IN_MAX = 8192u`, active Bulk IN target capped at **`4604 B`** (`2 × 4604 = 9208 B < 12,288 B` Windows `usbser.sys` 75% `WdfIoTargetStop` threshold, and NEVER an exact multiple of `512 B` via `XR_GSC2_PKT_PAD`).
  - Bulk IN TRB error accounting checks strictly `DEPEVT_STATUS_BUSERR (1u << 0)` (`IOC|LST` on healthy transfers is not an error), with `ISP_IMI = 0`.
  - During active streaming, non-critical `kprintf` logs are paced to `<= 50 KB/s` (`kStreamLogMinIntervalUs = 20000`) while Priority-1 command replies remain lossless.
- **Host Atomic Commit & Self-Healing**:
  - `ScreenWire` buffers `GSC2` tiles per `frame_id` and commits to `_g2_canvas` only when `FRAME_END` verifies `len(tiles) == expected_dirty`.
  - Any CRC/header/incomplete-frame error triggers deduplicated automatic `screen.keyframe` recovery so dropped USB bytes never leave stale or black tiles on screen.

### 2.2 Triple-Buffered Fast Kernel Capture Path
- **Primary (Active Display)**: The display driver exposes `violin_display_get_front_gen()` and a lock-free piggyback downsample hook inside its 8-core `FastFb` worker while `srcVa` (`kIOMapCopybackCache`) is hot in L1/L2 cache (including 2×2 box filtering when `src >= 2×dst`). A third disjoint buffer (`fastFbRgb565`) with O(1) pointer swap keeps `FastFb` continuously armed while USB transmits `currRgb565`, raising FastFb hit rate to **70%** and lowering capture latency to **`0.44–0.49 ms`**.
- **Fallback (Static / Pre-Flip Screen)**: 64-byte sequential GPR `ldp`/`stp` burst row read into a cached scratch line buffer before downsampling.
- **Static Screen Zero-Copy Skip**: If `front_gen == last_sent_gen` in `GSC2` mode (and not a snapshot/keyframe/reconfigure), skip re-capture and emit a 64-byte `FRAME_BEGIN` + `FRAME_END` (`dirty=0`) pacing heartbeat.
- **ARMv8 Hardware IEEE CRC32**: Inline `crc32x`/`crc32w`/`crc32b` (poly `0xEDB88320`) on `__aarch64__`, verified bit-identical to the software LUT.

### 2.3 Multi-Touch & Control Commands
- Keep `input.touch <down|move|up|cancel> <x> <y>` and `input.button ...` unchanged.
- Add `input.mt <count 0..5> [<slot 0..4> <x 0..65535> <y 0..65535>]...` using remote contact IDs `11..15` (`static_assert` `< 30` `BKTouchContactSet` limit, disjoint from physical `1..10`).
- Add `screen.keyframe` command to request an immediate full-tile keyframe when a browser tab connects or recovers from transport errors.

## 3. Verification Commands

- Combined Windows Python + Headless Chrome + WSL C11 ASan/UBSan + GSC1/GSC2 interop suite:
  ```powershell
  pwsh -NoProfile -File tests/run_all.ps1 -WithChrome
  ```
- C11 ASan/UBSan + C11→Python GSC1/GSC2 interop only (Linux / WSL):
  ```bash
  bash kernel/tests/run_tdd.sh
  ```

## 4. Measured Real-Hardware Results (Xiaomi Pad 7S Pro / XRING O1)

| Profile | Protocol | Resolution | Avg Capture (`cap_us`) | Avg Wire Bandwidth | Wire Errors | Notes |
| --- | --- | --- | --- | --- | --- | --- |
| Legacy baseline | `GSC1` | `480×320` | `16,215 µs` | `~9.0 MB/s` | `0` | Pre-V2 single-threaded WC read |
| V2 Default | `GSC2` | `1280×854` | **`439 µs`** (`37×` faster) | **`1.24 MB/s`** (`0.01 MB/s` idle) | `0` USB `err` | `59.5 fps` idle / `32.0 fps` full-swipe |
| V2 HiDPI 2×2 Box | `GSC2` | `1600×1068` | **`491 µs`** (`33×` faster) | **`1.25 MB/s`** (`0.02 MB/s` idle) | `0` | **`57.8 fps`** real Chrome WebGL2 paint |
| V2 Max Res | `GSC2` | `1920×1282` | **`2,128 µs`** (`7.6×` faster) | **`1.99 MB/s`** | `0` | `85.5 fps` active tile burst |

- Aggregate kernel telemetry over full benchmark run (`478.4 MB` Bulk IN, `3,177` frames, `468` touch events):
  - `err=0` (`0` USB bus errors across `149,337` Bulk IN TRBs)
  - `fastfb=788 / wc=340` (**70%** 8-core FastFb cache-hot capture hit rate)
  - `wire=152.5 MB / raw=585.8 MB` (**3.84×** end-to-end compression ratio)

## 5. Boundaries & Invariants

- **Always**: Keep `[VIOLIN_USB_CMD]` status line ending untouched (`USB_STATUS` regex `$`); keep `ISP_IMI = 0` on Bulk IN TRBs; keep remote contact IDs `< 30`; keep Bulk IN TRBs `<= 4604 B` and non-512B-aligned; keep `host/debug_screen_viewer.html` DOM hooks (`#display` border/padding `0`, `#screen` WebGL2 `preserveDrawingBuffer: true`, `#control`, `[data-key="home"]`, `window.screenPreviewStats()`) intact.
- **Never**: Commit device serial numbers, local machine paths, or proprietary firmware binaries into this repository.
