# Kernel Integration Guide (XRING O1 / UniXNU-violin)

This module's kernel half (`kernel/include/` + `kernel/XringDwc3Cdc.cpp`) is a drop-in USB2-HS CDC-ACM + GSC1 screen mirror & remote HID input driver for `UniXNU-xring-o1-common` / `UniXNU-violin`.

## 1. Required Include Paths & SoC Base Headers

When compiling `kernel/XringDwc3Cdc.cpp` for `arm64e` XNU, add:

- `-I <UniXNU-usb-mirror>/kernel/include` (`XringUsbScreenCore.h`, `XringDwc3CdcCore.h`, `XringDwc3Regs.h`)
- `-I <UniXNU-xring-o1-common>/drivers/XringDwc3` (`XringDwc3.h`, `XringDwc3Core.h`, `XringUsbComboFirmware.h`)
- `-I <UniXNU-xring-o1-common>/drivers/XringGpio` and `drivers/XringI2c`

### Compile-Time Feature Gates

- Default standalone build (`XR_DWC3_ENABLE_OPT_EXTRAS=0`): includes CDC-ACM live log streaming, GSC1 screen mirroring, remote touch/button reverse control, diagnostics, and reboot commands with **zero** Wi-Fi/PCIe/USB-file link dependencies.
- Full `violin` opt-pack build: pass `-DXR_DWC3_ENABLE_OPT_EXTRAS=1` (or individually `-DXR_DWC3_ENABLE_WIFI_CMD=1` / `-DXR_DWC3_ENABLE_USB_FILE=1`).
- Custom USB serial string descriptor: pass `-DXR_CDC_USB_SERIAL=\"<serial>\"` (defaults to placeholder `"VIOLIN0000000001"`).

## 2. Required Board-Side Callbacks (`extern "C"`)

Provide these 3 thin board hooks (plus the lock-free `violin_usblog_{buf,cap,wr}` console ring and `violin_hid_driver_found` / `violin_btn_hid_stage` readiness flags):

### A. Read-Only Front Framebuffer Accessor (Display Driver)

```cpp
extern "C" bool violin_display_get_front_fb(
    const uint8_t **outVa, uint32_t *outW, uint32_t *outH, uint32_t *outStride);
```

Return the currently scanned-out BGRA8888/BGRX8888 virtual address (`outVa`), width, height, and byte stride without contending with the compositor write path.

### B. Race-Free Physical + Remote Touch Mux (Touch Driver)

Include `XringUsbScreenCore.h` and guard an `XrTouchMuxState` instance with a lightweight atomic spinlock so physical touch polling and CDC remote touch threads never race on the HID seqlock:

```cpp
extern "C" void violin_touch_publish_remote(
    unsigned count, const int *ids, const int *xs, const int *ys);
```

- Physical thread calls `xr_touch_mux_update_phys(...)`
- USB CDC thread calls `xr_touch_mux_update_remote(...)` (with `XR_REMOTE_TOUCH_CONTACT_ID = 11`)
- Both collect the merged contacts with `xr_touch_mux_collect(...)` and publish atomically to `ViolinHidInput`.

### C. Race-Free Physical + Remote Button Mux (PMIC Key Driver)

Include `XringUsbScreenCore.h` and guard an `XrButtonMuxState` instance:

```cpp
extern "C" void xring_pmic_publish_remote_buttons(uint8_t remoteMask);
```

- Physical PMIC polling calls `xr_btn_mux_update_phys(&mux, physMask)`
- USB CDC remote button commands call `xr_btn_mux_update_remote(&mux, remoteMask)`
- Publish the OR-merged bitmask (`HOME=0x01`, `POWER=0x02`, `VOL_UP=0x04`, `VOL_DOWN=0x08`) to `violin_buttons_publish(...)`.

## 3. Boot Argument Activation

Enable the CDC-ACM reverse-control gadget at runtime via kernel `boot-args`:

```text
xring-dwc3-cdc=1
```

On QEMU (`violin_qemu=1`) or without `xring-dwc3-cdc=1`, the driver stays inert with zero ~2.15 MiB screen staging allocation.
