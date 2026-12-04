# GSC1 Screen Mirroring & Remote Input Protocol

`UniXNU-usb-mirror` multiplexes real-time framebuffer streaming, remote touch/button injection, and live kernel console logs over a single USB 2.0 High-Speed **CDC-ACM** virtual COM port (`VID=0x1209`, `PID=0x564C`, Windows built-in `usbser.sys`, zero custom host driver).

## 1. Wire Framing (`GSC1`)

Binary screen packets are interleaved inside the CDC-ACM Bulk IN stream and cleanly separated from UTF-8 console logs by `host/debug_screen.py` (`ScreenWire`).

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

### USB 2.0 High-Speed Integrity Invariants

1. **Zero-ZLP-Stall Bulk TRB Packing (`xr_gsc1_pack_bulk_trb`)**: Never emits a Bulk IN TRB whose byte length is an exact multiple of 512 bytes (`XR_USB_HS_MPS`), avoiding `usbser.sys` ZLP stalls without needing separate ZLP TRBs.
2. **DWC3 Bulk IN `ISP_IMI = 0` (`XringDwc3CdcCore.h`)**: Only OUT endpoints set `ISP_IMI`; Bulk IN TRBs clear `ISP_IMI` (matching Linux `dwc3_prepare_one_trb`) and read back `trb->size` residual + `DEPEVT_STATUS` on `XFERCOMPLETE` to detect any short/error transfer.
3. **Win32 Clean Raw Binary DCB (`Win32Serial.CLEAN_BINARY_FBITS = 0x1011`)**: Clears inherited parity/XON-XOFF/CTS-flow/`fNull` bits so `\x00` bytes in `GSC1` magic and RGB565 pixels are never stripped or stalled.

## 2. Text Control Commands (Bulk OUT)

Commands are newline-terminated (`\r\n` or `\n`):

- **Screen control**
  - `screen.configure <max_size 160..2780> <max_fps 1..30>`
  - `screen.start` / `screen.stop` / `screen.snapshot`
  - `display` — query active front framebuffer dimensions & capture latency
- **Remote input control**
  - `input.status` → responds `GIULIA INPUT: available=<0|1> touch=<0|1> keyboard=0 buttons=<0|1>`
  - `input.touch <down|move|up|cancel> <x 0..65535> <y 0..65535>`
  - `input.button <home|back|power|volumeup|volumedown> <0|1>`
  - `input.keepalive` — refreshes the 4-second dead-man lease (`XR_REMOTE_INPUT_LEASE_US`)
  - `input.release` — immediately releases held remote touch & buttons (also triggered automatically on DTR drop or 4s lease expiry)
- **Diagnostics & power**
  - `ping` / `status` / `usb` / `replay` / `help`
  - `reboot` / `reboot.fastboot` / `reboot.android` / `reboot.status`

## 3. iPadOS 27 (`24A446`) Remote Touch Contract

Binary audit of `BackBoardHIDTouchEventProcessor.framework` (`BKTouchContactSet::_contacts[30]`) confirmed that `kIOHIDEventFieldDigitizerIndex` (`pathIndex`) must strictly satisfy `0 <= pathIndex < 30` (out-of-range contact IDs are silently dropped by `backboardd`).

- Physical `NVT-36536` touch tracker uses IDs `1..10` (`XR_PHYS_TOUCH_MAX_ID = 10`).
- Remote USB touch reserves **`XR_REMOTE_TOUCH_CONTACT_ID = 11`** (disjoint from physical contacts and strictly `< 30`).
- `XrTouchMuxState` and `XrButtonMuxState` separate physical and remote input sources so concurrent physical touches/buttons and remote USB inputs merge cleanly without clobbering or seqlock contention.
