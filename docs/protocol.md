# GSC1 & GSC2 Screen Mirroring & Remote Input Protocol

`UniXNU-usb-mirror` multiplexes high-FPS framebuffer streaming, sub-millisecond multi-touch/button reverse-control, and live kernel console logs over a single USB 2.0 High-Speed **CDC-ACM** virtual COM port (`VID=0x1209`, `PID=0x564C`, Windows built-in `usbser.sys`, zero custom host driver).

---

## 1. Protocol Negotiation & Capabilities

- Every fresh DTR connection defaults to backward-compatible **`GSC1`** (`proto=1`, up to `1264×2780`, `30 FPS`).
- Modern hosts send `screen.proto 2` on connect; the kernel replies:
  ```text
  GIULIA SCREEN: proto=2 max_width=1920 max_fps=60 codecs=raw,rle565,tile
  ```
- Dropping DTR resets the device cleanly back to `proto=1`, preserving 100% compatibility with legacy `GSC1` clients.

---

## 2. `GSC2` Dirty-Tile + RLE565 Wire Framing (`\x00GSC2\r\n\x1a`)

`GSC2` partitions each frame into **`64 × 32`** pixel tiles (up to `4096 B` raw RGB565 per tile) and transmits only changed tiles, automatically selecting **`RLE565`** compression when smaller than raw (with per-tile raw fallback). When the active DPU `frontGen` has not changed since the last frame, the kernel skips framebuffer capture completely and emits a 64-byte `FRAME_BEGIN` + `FRAME_END` heartbeat (`0` dirty tiles).

### 32-Byte Little-Endian Header

| Offset | Size | Field | Notes |
| --- | --- | --- | --- |
| `0` | 8 | `magic` | `\x00GSC2\r\n\x1a` |
| `8` | 4 | `frame_id` | Monotonic non-zero `uint32` |
| `12` | 1 | `pkt_type` | `0`=FRAME_BEGIN, `1`=TILE_RAW, `2`=TILE_RLE565, `3`=FRAME_END, `4`=STREAM_STOP, `5`=PAD |
| `13` | 1 | `flags` | bit0=SNAPSHOT, bit1=KEYFRAME, bit2=BOX_FILTER |
| `14` | 2 | `x` | `FRAME_BEGIN`/`END`: frame `width` (`1..1920`); `TILE`: tile `x0` |
| `16` | 2 | `y` | `FRAME_BEGIN`/`END`: frame `height` (`1..2780`); `TILE`: tile `y0` |
| `18` | 2 | `w` | `FRAME_BEGIN`/`END`: `dirty_tile_count`; `TILE`: tile `width` (`1..64`) |
| `20` | 2 | `h` | `FRAME_END`: kernel capture duration `cap_us` (clamped `0..65535`); `TILE`: tile `height` (`1..32`) |
| `22` | 2 | `pay_len` | Payload length (`0..4096` bytes) |
| `24` | 4 | `pay_crc` | IEEE 802.3 CRC32 of payload (`0` if `pay_len == 0`) |
| `28` | 4 | `hdr_crc` | IEEE 802.3 CRC32 of header bytes `[8..27]` |
| `32` | `pay_len` | `payload` | Raw RGB565 or `RLE565` byte stream |

### `RLE565` + 64-Entry Hash-Cache Tile Codec (QOI-Inspired)

Each opcode byte encodes one of four ultra-fast operations over little-endian `uint16` RGB565 pixels (running state `prev = 0`, 64-entry cache `cache[64] = {0}`, hash `((px * 2654435761u) >> 26) & 63u`):

| Top 2 Bits | Format | Semantics |
| --- | --- | --- |
| `00xxxxxx` (`0x00..0x3F`) | `1 B` | **RUN**: repeat `prev` pixel `(op & 0x3F) + 1` times (`1..64`) |
| `01xxxxxx` (`0x40..0x7F`) | `1 B` | **INDEX**: emit `cache[op & 0x3F]` |
| `10xxxxxx` (`0x80..0xBF`) | `1 + 2*N B` | **RAW**: emit `(op & 0x3F) + 1` (`1..64`) literal LE `uint16` pixels |
| `11rrggbb` (`0xC0..0xFF`) | `1 B` | **DIFF**: small signed delta `dr in -2..1`, `dg in -2..1`, `db in -2..1` on RGB565 channels |

---

## 3. Legacy `GSC1` Wire Framing (`\x00GSC1\r\n\x1a`)

| Offset | Size | Field | Notes |
| --- | --- | --- | --- |
| `0` | 8 | `magic` | `\x00GSC1\r\n\x1a` |
| `8` | 4 | `frame_id` | Monotonic non-zero `uint32` |
| `12` | 4 | `flags` | `0` = live frame, `1` = snapshot, `2` = stream-stopped control packet |
| `16` | 2 | `width` | Clamped to `1..1264` |
| `18` | 2 | `height` | Clamped to `1..2780` |
| `20` | 4 | `total` | `width * height * 2` (little-endian RGB565) |
| `24` | 4 | `offset` | Byte offset within frame |
| `28` | 4 | `chunk_size` | `1..1024` bytes |
| `32` | 4 | `chunk_crc` | IEEE 802.3 CRC32 of payload bytes |
| `36` | 4 | `frame_crc` | IEEE 802.3 CRC32 of entire frame |
| `40` | 4 | `header_crc` | IEEE 802.3 CRC32 of bytes `[8..39]` |
| `44` | `chunk_size` | `payload` | RGB565 pixel bytes |

---

## 4. USB 2.0 High-Speed & Host Integrity Invariants

1. **Zero-ZLP-Stall Bulk TRB Packing (`xr_gsc1_pack_bulk_trb` / `xr_gsc2_ensure_non_512_trb`)**: Never emits a Bulk IN TRB whose byte length is an exact multiple of 512 bytes (`XR_USB_HS_MPS`), avoiding `usbser.sys` ZLP stalls without separate ZLP TRBs.
2. **Windows `usbser.sys` 75% Watermark Headroom (`kBulkInTargetBytes = 4604 B`)**: `usbser.sys` ignores `SetupComm` and triggers `WdfIoTargetStop` at 75% (`12,288 B`) of its fixed 16 KiB RX buffer. Packing at `4604 B` (`9 × 512 - 4`) fits any raw `64×32` tile (`4128 B`) + headers while ensuring two back-to-back TRBs (`9208 B`) stay strictly below `12,288 B`. Background `kprintf` ring drains are paced (`<= 50 KB/s`) during live video so kernel log floods never starve video frames, while Priority-1 command replies remain lossless and immediate.
3. **DWC3 Bulk IN `ISP_IMI = 0` & `DEPEVT_STATUS_BUSERR` Only (`XringDwc3CdcCore.h`)**: Only OUT endpoints set `ISP_IMI`; Bulk IN TRBs clear `ISP_IMI` (matching Linux `dwc3_prepare_one_trb`), check `trb->size` residual for short completions, and count only `DEPEVT_STATUS_BUSERR (bit 0)` as `tx_evt_errors` (ignoring normal `IOC | LST | SHORT` bits).
4. **Triple-Buffered Capture & Hardware Acceleration**:
   - **8-Core `FastFb` Piggyback (`fastFbRgb565`)**: Disjoint 3rd RGB565 staging buffer stays continuously armed even during USB transmission, reading cached `srcVa` in parallel across display workers with O(1) pointer swap on commit.
   - **WC Fallback**: 64-byte GPR `ldp`/`stp` burst row reader + integer-only 2×2 box filter (when `src >= 2×dst`, e.g., `1600×1068` half-native 3.2K) + ARMv8 hardware `crc32x`/`crc32w`/`crc32b`.
5. **Win32 Clean Raw Binary DCB & Full-Duplex Overlapped I/O (`Win32Serial`)**: `CLEAN_BINARY_FBITS = 0x1011` prevents `\x00` stripping; `overlapped=True` (`FILE_FLAG_OVERLAPPED`) with dedicated RX/TX events allows instant touch/key writes without waiting for `ReadFile` timeout.
6. **Local Browser WebSocket (`VFM2`)**: `GET /ws` (RFC 6455, pure stdlib) pushes binary `VFM2` tile packets directly to the WebGL2 `RGB565` texture uploader (zero PNG encode/decode on live path) and accepts JSON reverse-control messages over the same persistent socket.

---

## 5. Text Control Commands (Bulk OUT)

Commands are newline-terminated (`\r\n` or `\n`):

- **Screen control**
  - `screen.proto <1|2>` — switch wire protocol (`GSC1` vs `GSC2`)
  - `screen.configure <max_size 160..2780> <max_fps 1..60>` (`GSC1` clamps width `<= 1264`, FPS `<= 30`; `GSC2` supports up to `1920` width & `60 FPS`)
  - `screen.start` / `screen.stop` / `screen.snapshot` / `screen.keyframe`
  - `screen.stats` — query `[XRING_DWC3_SCREEN]` live `cap_us`, dirty tiles, wire/raw bytes, and `fastfb`/`wc` counters
  - `display` — query active front framebuffer dimensions & capture latency
- **Remote input control**
  - `input.status` → responds `GIULIA INPUT: available=<0|1> touch=<0|1> keyboard=0 buttons=<0|1>`
  - `input.touch <down|move|up|cancel> <x 0..65535> <y 0..65535>`
  - `input.mt <count 0..5> [<slot 0..4> <x 0..65535> <y 0..65535>]...` — synchronized multi-touch frame (e.g., pinch-to-zoom)
  - `input.button <home|back|power|volumeup|volumedown> <0|1>`
  - `input.keepalive` — refreshes the 4-second dead-man lease (`XR_REMOTE_INPUT_LEASE_US`)
  - `input.release` — immediately releases held remote touches (all 5 slots) & buttons (also triggered automatically on DTR drop or 4s lease expiry)
- **Diagnostics & power**
  - `ping` / `status` / `usb` / `replay` / `help`
  - `reboot` / `reboot.fastboot` / `reboot.android` / `reboot.status`

---

## 6. iPadOS 27 (`24A446`) Remote Multi-Touch Contract

Binary audit of `BackBoardHIDTouchEventProcessor.framework` (`BKTouchContactSet::_contacts[30]`) confirmed that `kIOHIDEventFieldDigitizerIndex` (`pathIndex`) must strictly satisfy `0 <= pathIndex < 30` (out-of-range contact IDs are silently dropped by `backboardd`).

- Physical `NVT-36536` touch tracker uses IDs `1..10` (`XR_PHYS_TOUCH_MAX_ID = 10`).
- Remote USB multi-touch reserves **`XR_REMOTE_TOUCH_CONTACT_ID = 11..15`** (`XR_REMOTE_TOUCH_MAX_SLOTS = 5`, disjoint from physical contacts and strictly `< 30`).
- `XrTouchMuxState` and `XrButtonMuxState` separate physical and remote input sources so concurrent physical touches/buttons and remote USB inputs merge cleanly without clobbering or seqlock contention.
