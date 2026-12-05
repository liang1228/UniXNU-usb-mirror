// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * XringDwc3Cdc.cpp — XRING O1 Synopsys DWC_usb31 v2.00a USB2-HS CDC-ACM Live Log Driver
 *
 * Drop-in isolated replacement for XringDwc3.o:
 *   - Runs the live-verified 6-gate xring_dwc3_bring_up() (HSS1_CRG, LPIS_ACTRL, PTN3222,
 *     ComboPHY FW, USB_SCTRL, DWC3 CSFTRST)
 *   - When boot-arg xring-dwc3-cdc=1 is present (and violin_qemu != 1), initializes a
 *     polled USB 2.0 High-Speed CDC-ACM virtual COM port (VID 0x1209 / PID 0x564C, Windows
 *     usbser.sys compatible) backed by a 16 KiB WC non-coherent DMA pool with explicit
 *     DC CIVAC maintenance and zero GIC IRQ risk.
 *   - Streams XNU's 512 KiB lock-free console ring buffer (violin_usblog_buf/wr) in real time
 *     and handles interactive Bulk OUT commands (ping, status, replay, help, reboot, reboot.android).
 */

#include "XringDwc3.h"
#include "XringDwc3Core.h"
#include "XringDwc3CdcCore.h"

#ifndef XR_DWC3_ENABLE_OPT_EXTRAS
#define XR_DWC3_ENABLE_OPT_EXTRAS 0
#endif
#ifndef XR_DWC3_ENABLE_WIFI_CMD
#define XR_DWC3_ENABLE_WIFI_CMD XR_DWC3_ENABLE_OPT_EXTRAS
#endif
#ifndef XR_DWC3_ENABLE_USB_FILE
#define XR_DWC3_ENABLE_USB_FILE XR_DWC3_ENABLE_OPT_EXTRAS
#endif
#ifndef XR_DWC3_ENABLE_FASTFB_HOOK
#define XR_DWC3_ENABLE_FASTFB_HOOK XR_DWC3_ENABLE_OPT_EXTRAS
#endif
#if XR_DWC3_ENABLE_USB_FILE
#include "XringUsbFileCore.h"
#endif
#include "XringUsbScreenCore.h"
#include "XringUsbComboFirmware.h"
#include "XringGpio.h"
#include "XringI2c.h"

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSSharedPtr.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>

extern "C" {
void kprintf(const char *fmt, ...);
/* Lock-free 512 KiB console mirror defined in pe_serial.c */
extern uint8_t violin_usblog_buf[];
extern const uint32_t violin_usblog_cap;
extern volatile uint64_t violin_usblog_wr;
/* Live front scanout accessor (ViolinLegacyDisplayProbeV4.cpp) & HID input sinks */
bool violin_display_get_front_fb(const uint8_t **outVa, uint32_t *outW, uint32_t *outH, uint32_t *outStride);
#if XR_DWC3_ENABLE_FASTFB_HOOK
uint32_t violin_display_get_front_gen(void);
bool violin_display_mirror_request(uint8_t *dstRgb565, uint16_t dstW, uint16_t dstH, bool boxFilter);
int  violin_display_mirror_poll(uint32_t *outGen);
bool violin_display_mirror_cancel(uint32_t *outReadyGen);
#endif
#if XR_DWC3_ENABLE_WIFI_CMD
void xring_pcie1_format_status(char *buf, size_t cap);
void xring_wifi_format_status(char *buf, size_t cap);
int  xring_wifi_trigger_scan(void);
void xring_wifi_format_list(char *buf, size_t cap);
int  xring_wifi_join(const char *ssid, const char *pass);
int  xring_wifi_join_open(const char *ssid, const uint8_t bssid[6]);
void xring_wifi_leave(void);
#endif
#if XR_DWC3_ENABLE_USB_FILE
int  violin_usb_file_begin(const char *path, uint64_t expected_bytes, uint32_t expected_crc);
uint32_t violin_usb_file_ring_free(void);
uint32_t violin_usb_file_push(const uint8_t *data, uint32_t len);
void violin_usb_file_abort(void);
bool violin_usb_file_poll_reply(char *out, size_t cap);
void violin_usb_file_format_status(char *out, size_t cap);
int  violin_usb_app_install(const char *ipa_path);
int  violin_usb_app_status(void);
#endif
void violin_touch_publish_remote(unsigned count, const int *ids, const int *xs, const int *ys);
void xring_pmic_publish_remote_buttons(uint8_t remoteMask);
extern volatile uint32_t violin_hid_driver_found;
extern volatile uint32_t violin_btn_hid_stage;
/* Reboot request flag polled by bsd_init.c watchdog loop:
 *   0 = none, 1 = clean sync + reboot (fastboot/UEFI), 2 = clean sync + return to Android _a */
volatile uint32_t violin_usb_reboot_req = 0u;
volatile uint32_t xring_dwc3_stats[4] = {0u, 0u, 0u, 0u};
volatile uint32_t xring_dwc3_cdc_stats[4] = {0u, 0u, 0u, 0u};
}

namespace {

constexpr uint64_t kDmaMask64Aligned = 0x0000000FFFFFFFC0ULL;
constexpr uint32_t kReplyBufCap = 4096u;
constexpr uint32_t kCmdLineCap = 256u;
/* 9*512 - 4 = 4604 B: fits a full raw 64x32 RGB565 tile (4128 B) + BEGIN/PAD headers,
 * while 2 back-to-back TRBs (9208 B) remain strictly below Windows usbser.sys's 75% (12288 B)
 * 16 KiB RX ring WdfIoTargetStop watermark. */
constexpr size_t   kBulkInTargetBytes = 4604u;
constexpr size_t   kBulkInGsc1TargetBytes = 3580u;
constexpr uint64_t kStreamLogMinIntervalUs = 20000ULL; /* Pace kprintf ring drain to <= 50 KB/s during live video */
constexpr int kRemoteTouchContactId = XR_REMOTE_TOUCH_CONTACT_ID;
static_assert(kRemoteTouchContactId >= 1 &&
              kRemoteTouchContactId > XR_PHYS_TOUCH_MAX_ID &&
              (kRemoteTouchContactId + static_cast<int>(XR_REMOTE_TOUCH_MAX_SLOTS) - 1) < XR_BACKBOARD_MAX_PATH_INDEX,
              "All remote touch contact IDs (11..15) must stay disjoint from physical 1..10 and < BKTouchContactSet limit 30");

static int gCdcSleepToken = 0;

static inline void violinCdcSleepUs(uint32_t us)
{
    uint64_t deadline = 0ULL;
    clock_interval_to_deadline(us, kMicrosecondScale, &deadline);
    (void)assert_wait_deadline_with_leeway(
        &gCdcSleepToken, THREAD_UNINT,
        static_cast<wait_timeout_urgency_t>(TIMEOUT_URGENCY_SYS_CRITICAL | TIMEOUT_URGENCY_LEEWAY),
        deadline, 0ULL);
    (void)thread_block(THREAD_CONTINUE_NULL);
}

enum XrGsc2Phase : uint8_t {
    XR_GSC2_PHASE_BEGIN = 0u,
    XR_GSC2_PHASE_TILES = 1u,
    XR_GSC2_PHASE_END   = 2u,
    XR_GSC2_PHASE_DONE  = 3u,
};

struct XringScreenStaging {
    uint8_t *currRgb565;   /* XR_GSC2_MAX_FRAME_BYTES: actively transmitting / being captured */
    uint8_t *prevRgb565;   /* XR_GSC2_MAX_FRAME_BYTES: last committed GSC2 diff reference */
    uint8_t *fastFbRgb565; /* XR_GSC2_MAX_FRAME_BYTES: dedicated 3rd buffer for continuous 8-core FastFb capture */
    uint32_t colX[XR_GSC2_MAX_WIDTH];
    alignas(16) uint32_t rowScratch[2][XR_GSC_MAX_SRC_WIDTH];
    uint8_t  dirtyBits[XR_GSC2_DIRTY_BITS_BYTES];
    uint8_t  tileRaw[XR_GSC2_TILE_MAX_RAW];
    uint8_t  tileRle[XR_GSC2_TILE_MAX_RAW + 64u];
    uint8_t  txTrb[XR_CDC_BULK_IN_MAX];
};

struct XringDwc3Context {
    IOMemoryMap *maps[XR_USB_BLK_COUNT] = {};
    uintptr_t bases[XR_USB_BLK_COUNT] = {};
    uint64_t pas[XR_USB_BLK_COUNT] = {};
    uint64_t sizes[XR_USB_BLK_COUNT] = {};

    XringI2cBus i2c12;
    IOBufferMemoryDescriptor *dmaDesc = nullptr;
    uint64_t dmaPa = 0u;
    uint8_t *dmaVa = nullptr;

    XringDwc3State state = {};
    XringDwc3Cdc cdc = {};
    bool initialized = false;
    bool ready = false;
    bool cdcActive = false;
    volatile uint32_t stopThread = 0u;
    volatile uint32_t threadExited = 0u;

    /* Streaming & command state (owned exclusively by CDC poll thread) */
    uint64_t logRd = 0u;
    bool lastDtr = false;
    bool replayRequested = false;
    char cmdLine[kCmdLineCap] = {};
    uint32_t cmdLen = 0u;
    uint8_t replyBuf[kReplyBufCap] = {};
    uint32_t replyHead = 0u;
    uint32_t replyTail = 0u;

    /* GSC1 + GSC2 remote screen mirroring & remote HID input state */
    XringScreenStaging *screenBuf = nullptr;
    bool screenStreamActive = false;
    bool screenSnapshotPending = false;
    bool screenStopPending = false;
    bool screenForceKeyframe = true;
    uint32_t screenProto = 1u; /* 1 = legacy GSC1 (default), 2 = GSC2 dirty-tile + RLE565 */
    uint32_t screenMaxSize = XR_GSC1_DEFAULT_MAX_SIZE;
    uint32_t screenMaxFps = XR_GSC1_DEFAULT_MAX_FPS;
    uint32_t screenNextFrameId = 0u;
    bool frameActive = false;
    uint32_t frameProto = 1u;
    uint32_t frameId = 0u;
    uint32_t frameFlags = 0u;
    uint16_t frameW = 0u;
    uint16_t frameH = 0u;
    uint32_t frameTotal = 0u;
    uint32_t frameOffset = 0u;
    uint32_t frameCrc = 0u;
    uint32_t frameTrbsSinceLog = 0u;

    /* GSC2 per-frame tile cursor & previous-frame diff state */
    bool     prevValid = false;
    uint16_t prevW = 0u;
    uint16_t prevH = 0u;
    uint32_t lastCapturedGen = 0u;
    bool     frameSwapOnDone = false;
    uint32_t frameCapGen = 0u;
    uint16_t gsc2TilesX = 0u;
    uint16_t gsc2TilesY = 0u;
    uint32_t gsc2TotalTiles = 0u;
    uint32_t gsc2DirtyCount = 0u;
    uint32_t gsc2TileIdx = 0u;
    uint8_t  gsc2Phase = XR_GSC2_PHASE_DONE;

    /* Pre-packed Bulk IN TRB (packed in parallel while previous TRB is in flight) */
    uint32_t txPrepackedLen = 0u;
    uint32_t txPrepackedNextOff = 0u;
    uint32_t txPrepackedNextTile = 0u;
    uint8_t  txPrepackedNextPhase = XR_GSC2_PHASE_DONE;

    /* FastFb piggyback armed state (disarmed before touching currRgb565) */
    bool     fastFbArmed = false;
    uint16_t fastFbArmedW = 0u;
    uint16_t fastFbArmedH = 0u;
    bool     fastFbArmedBox = false;

    uint64_t lastCaptureUs = 0ULL;
    uint64_t lastCapDurUs = 0ULL;
    uint64_t lastStreamLogUs = 0ULL;
    uint32_t screenFramesSent = 0u;
    uint64_t screenWirePayloadBytes = 0ULL;
    uint64_t screenRawTileBytes = 0ULL;
    uint32_t screenFastFbHits = 0u;
    uint32_t screenWcFallbacks = 0u;
    uint32_t remoteTouchEvents = 0u;
    uint32_t remoteBtnEvents = 0u;
    XrRemoteInputState remoteInput = {};

    /* Binary USB file upload state (owned by CDC poll thread) */
    bool fileRxActive = false;
    uint64_t fileRxRemain = 0ULL;
};

static XringDwc3Context gUsb;

inline uint32_t mmioRd32(uintptr_t addr)
{
    uint32_t v = *reinterpret_cast<volatile uint32_t *>(addr);
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}

inline void mmioWr32(uintptr_t addr, uint32_t v)
{
    __asm__ volatile("dsb st" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(addr) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

inline void cleanInvalidateDmaRange(const void *va, size_t len)
{
    uintptr_t p = reinterpret_cast<uintptr_t>(va) & ~static_cast<uintptr_t>(63u);
    uintptr_t end = reinterpret_cast<uintptr_t>(va) + len;
    __asm__ volatile("dsb sy" ::: "memory");
    for (; p < end; p += 64u) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

bool lookupArmIoReg(const char *nodePath, uint64_t *outPa, uint64_t *outSz)
{
    IORegistryEntry *soc = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
    if (soc == nullptr) {
        return false;
    }
    IORegistryEntry *node = IORegistryEntry::fromPath(nodePath, gIODTPlane);
    if (node == nullptr) {
        soc->release();
        return false;
    }

    OSData *ranges = OSDynamicCast(OSData, soc->getProperty("ranges"));
    OSData *reg = OSDynamicCast(OSData, node->getProperty("reg"));
    uint64_t bus[3] = {};
    uint64_t region[2] = {};
    bool ok = (ranges != nullptr) && (ranges->getLength() >= sizeof(bus)) &&
              (reg != nullptr) && (reg->getLength() >= sizeof(region));
    if (ok) {
        memcpy(bus, ranges->getBytesNoCopy(), sizeof(bus));
        memcpy(region, reg->getBytesNoCopy(), sizeof(region));
    }
    soc->release();
    node->release();
    if (!ok) {
        return false;
    }
    if (region[0] < bus[0] || (region[0] - bus[0]) > bus[2] ||
        region[1] == 0u || region[1] > bus[2] - (region[0] - bus[0])) {
        return false;
    }
    *outPa = bus[1] + (region[0] - bus[0]);
    *outSz = region[1];
    return true;
}

bool mapBlockFromAdt(XringUsbBlock blk, const char *adtPath, uint64_t minSize)
{
    uint64_t pa = 0u, sz = 0u;
    if (!lookupArmIoReg(adtPath, &pa, &sz) || sz < minSize) {
        return false;
    }
    uint64_t pagePa = pa & ~0xFFFULL;
    uint64_t pageOff = pa - pagePa;
    uint64_t mapSz = ((pageOff + sz) + 0xFFFULL) & ~0xFFFULL;

    OSSharedPtr<IOMemoryDescriptor> desc(
        IOMemoryDescriptor::withPhysicalAddress(pagePa, mapSz, kIODirectionInOut), OSNoRetain);
    if (!desc) {
        return false;
    }
    IOMemoryMap *map = desc->map(kIOMapAnywhere | kIOMapInhibitCache);
    if (map == nullptr) {
        return false;
    }

    size_t idx = static_cast<size_t>(blk);
    gUsb.maps[idx] = map;
    gUsb.bases[idx] = static_cast<uintptr_t>(map->getVirtualAddress()) + static_cast<uintptr_t>(pageOff);
    gUsb.pas[idx] = pa;
    gUsb.sizes[idx] = sz;
    return true;
}

uint32_t cbMmioRead32(void *ctx, XringUsbBlock blk, uint32_t off)
{
    auto *u = static_cast<XringDwc3Context *>(ctx);
    size_t idx = static_cast<size_t>(blk);
    if (idx >= XR_USB_BLK_COUNT || u->bases[idx] == 0u || (static_cast<uint64_t>(off) + 4u) > u->sizes[idx]) {
        return 0u;
    }
    return mmioRd32(u->bases[idx] + off);
}

void cbMmioWrite32(void *ctx, XringUsbBlock blk, uint32_t off, uint32_t val)
{
    auto *u = static_cast<XringDwc3Context *>(ctx);
    size_t idx = static_cast<size_t>(blk);
    if (idx >= XR_USB_BLK_COUNT || u->bases[idx] == 0u || (static_cast<uint64_t>(off) + 4u) > u->sizes[idx]) {
        return;
    }
    mmioWr32(u->bases[idx] + off, val);
}

void cbDelayUs(void *ctx, uint32_t us)
{
    (void)ctx;
    if (us > 0u) {
        IODelay(us);
    }
}

bool cbGpioSetOutput(void *ctx, uint32_t gpio, bool high)
{
    (void)ctx;
    return xring_gpio_set_output(gpio, high);
}

bool cbI2cRead8(void *ctx, uint8_t addr7, uint8_t reg, uint8_t *outVal)
{
    auto *u = static_cast<XringDwc3Context *>(ctx);
    return u->i2c12.isReady() && u->i2c12.readReg8(addr7, reg, outVal);
}

bool cbI2cWrite8(void *ctx, uint8_t addr7, uint8_t reg, uint8_t val)
{
    auto *u = static_cast<XringDwc3Context *>(ctx);
    return u->i2c12.isReady() && u->i2c12.writeReg8(addr7, reg, val);
}

XringDwc3Ops makeKernelOps()
{
    XringDwc3Ops ops = {};
    ops.ctx = &gUsb;
    ops.mmio_read32 = cbMmioRead32;
    ops.mmio_write32 = cbMmioWrite32;
    ops.delay_us = cbDelayUs;
    ops.gpio_set_output = cbGpioSetOutput;
    ops.i2c_read8 = cbI2cRead8;
    ops.i2c_write8 = cbI2cWrite8;
    return ops;
}

void queueReply(XringDwc3Context *u, const char *msg)
{
    if (!msg) return;
    while (*msg) {
        uint32_t next = (u->replyTail + 1u) % kReplyBufCap;
        if (next == u->replyHead) break;
        u->replyBuf[u->replyTail] = static_cast<uint8_t>(*msg++);
        u->replyTail = next;
    }
}

inline uint64_t readMonotonicUs()
{
    uint64_t cnt = 0ULL, frq = 0ULL;
    __asm__ volatile("mrs %0, cntpct_el0" : "=r"(cnt));
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(frq));
    if (frq == 0ULL) frq = 38400000ULL;
    return (cnt / frq) * 1000000ULL + ((cnt % frq) * 1000000ULL) / frq;
}

inline uint32_t nextGsc1FrameId(XringDwc3Context *u)
{
    ++u->screenNextFrameId;
    if (u->screenNextFrameId == 0u) u->screenNextFrameId = 1u;
    return u->screenNextFrameId;
}

bool ensureScreenStaging(XringDwc3Context *u)
{
    if (u->screenBuf != nullptr) return true;
    auto *st = static_cast<XringScreenStaging *>(IOMallocZero(sizeof(XringScreenStaging)));
    if (st == nullptr) {
        kprintf("[XRING_DWC3_SCREEN] FAIL: IOMallocZero(staging=%zu) failed\n", sizeof(XringScreenStaging));
        return false;
    }
    st->currRgb565 = static_cast<uint8_t *>(IOMallocZero(XR_GSC2_MAX_FRAME_BYTES));
    if (st->currRgb565 == nullptr) {
        IOFree(st, sizeof(XringScreenStaging));
        kprintf("[XRING_DWC3_SCREEN] FAIL: IOMallocZero(curr=%u) failed\n", XR_GSC2_MAX_FRAME_BYTES);
        return false;
    }
    st->prevRgb565 = static_cast<uint8_t *>(IOMallocZero(XR_GSC2_MAX_FRAME_BYTES));
    if (st->prevRgb565 == nullptr) {
        IOFree(st->currRgb565, XR_GSC2_MAX_FRAME_BYTES);
        IOFree(st, sizeof(XringScreenStaging));
        kprintf("[XRING_DWC3_SCREEN] FAIL: IOMallocZero(prev=%u) failed\n", XR_GSC2_MAX_FRAME_BYTES);
        return false;
    }
    st->fastFbRgb565 = static_cast<uint8_t *>(IOMallocZero(XR_GSC2_MAX_FRAME_BYTES));
    if (st->fastFbRgb565 == nullptr) {
        IOFree(st->prevRgb565, XR_GSC2_MAX_FRAME_BYTES);
        IOFree(st->currRgb565, XR_GSC2_MAX_FRAME_BYTES);
        IOFree(st, sizeof(XringScreenStaging));
        kprintf("[XRING_DWC3_SCREEN] FAIL: IOMallocZero(fastfb=%u) failed\n", XR_GSC2_MAX_FRAME_BYTES);
        return false;
    }
    u->screenBuf = st;
    return true;
}

bool disarmFastFbMirror(XringDwc3Context *u, uint32_t *outReadyGen)
{
    if (outReadyGen != nullptr) *outReadyGen = 0u;
    if (!u->fastFbArmed) return false;
    u->fastFbArmed = false;
#if XR_DWC3_ENABLE_FASTFB_HOOK
    return violin_display_mirror_cancel(outReadyGen);
#else
    return false;
#endif
}

bool calcActiveDims(const XringDwc3Context *u, uint32_t sw, uint32_t sh, uint16_t *dw, uint16_t *dh)
{
    if (u->screenProto >= 2u) {
        return xr_gsc2_calc_dims(sw, sh, u->screenMaxSize, XR_GSC2_MAX_FRAME_BYTES, dw, dh);
    }
    return xr_gsc1_calc_dims(sw, sh, u->screenMaxSize, XR_GSC1_MAX_FRAME_BYTES, dw, dh);
}

void armFastFbMirrorIfIdle(XringDwc3Context *u)
{
#if XR_DWC3_ENABLE_FASTFB_HOOK
    /* fastFbRgb565 is a dedicated 3rd staging buffer completely disjoint from currRgb565
     * (transmitting over USB) and prevRgb565 (GSC2 diff reference), so FastFb can stay
     * continuously armed even while a frame is actively streaming over USB. */
    if (!u->screenStreamActive || u->fastFbArmed || u->screenBuf == nullptr ||
        u->screenBuf->fastFbRgb565 == nullptr) {
        return;
    }
    const uint8_t *va = nullptr;
    uint32_t sw = 0u, sh = 0u, stride = 0u;
    if (!violin_display_get_front_fb(&va, &sw, &sh, &stride)) {
        return;
    }
    uint16_t dw = 0u, dh = 0u;
    if (!calcActiveDims(u, sw, sh, &dw, &dh)) {
        return;
    }
    bool useBox = (u->screenProto >= 2u) && (sw >= static_cast<uint32_t>(dw) * 2u) &&
                  (sh >= static_cast<uint32_t>(dh) * 2u);
    if (violin_display_mirror_request(u->screenBuf->fastFbRgb565, dw, dh, useBox)) {
        u->fastFbArmed = true;
        u->fastFbArmedW = dw;
        u->fastFbArmedH = dh;
        u->fastFbArmedBox = useBox;
    }
#else
    (void)u;
#endif
}

void abortActiveFrame(XringDwc3Context *u)
{
    (void)disarmFastFbMirror(u, nullptr);
    u->frameActive = false;
    u->txPrepackedLen = 0u;
    u->gsc2Phase = XR_GSC2_PHASE_DONE;
    u->frameSwapOnDone = false;
}

void applyRemoteInputActions(XringDwc3Context *u, uint32_t actions)
{
    if ((actions & XR_INPUT_ACT_TOUCH_DOWN) != 0u) {
        unsigned cnt = u->remoteInput.mt_count;
        if (cnt == 0u) {
            int id = kRemoteTouchContactId;
            int hx = u->remoteInput.touch_x;
            int hy = u->remoteInput.touch_y;
            violin_touch_publish_remote(1u, &id, &hx, &hy);
        } else {
            violin_touch_publish_remote(cnt, u->remoteInput.mt_ids,
                                        u->remoteInput.mt_xs, u->remoteInput.mt_ys);
        }
        ++u->remoteTouchEvents;
        if (u->remoteTouchEvents <= 16u) {
            kprintf("[XRING_DWC3_INPUT] touch #%u active=1 cnt=%u id0=%d hid=(%d,%d)\n",
                    u->remoteTouchEvents, cnt ? cnt : 1u,
                    cnt ? u->remoteInput.mt_ids[0] : kRemoteTouchContactId,
                    u->remoteInput.touch_x, u->remoteInput.touch_y);
        }
    } else if ((actions & XR_INPUT_ACT_TOUCH_UP) != 0u) {
        violin_touch_publish_remote(0u, nullptr, nullptr, nullptr);
        ++u->remoteTouchEvents;
        if (u->remoteTouchEvents <= 16u) {
            kprintf("[XRING_DWC3_INPUT] touch #%u active=0 id=%d\n",
                    u->remoteTouchEvents, kRemoteTouchContactId);
        }
    }
    if ((actions & XR_INPUT_ACT_BUTTONS) != 0u) {
        xring_pmic_publish_remote_buttons(u->remoteInput.btn_mask);
        ++u->remoteBtnEvents;
    }
}

void replyInputStatus(XringDwc3Context *u)
{
    uint32_t touchOk = (__atomic_load_n(&violin_hid_driver_found, __ATOMIC_ACQUIRE) != 0u) ? 1u : 0u;
    uint32_t btnOk = (__atomic_load_n(&violin_btn_hid_stage, __ATOMIC_ACQUIRE) >= 4u) ? 1u : 0u;
    uint32_t avail = (touchOk != 0u || btnOk != 0u) ? 1u : 0u;
    char out[128];
    snprintf(out, sizeof(out),
             "GIULIA INPUT: available=%u touch=%u keyboard=0 buttons=%u\r\n",
             avail, touchOk, btnOk);
    queueReply(u, out);
}

bool captureFrontFramebuffer(XringDwc3Context *u, bool isSnapshot, uint64_t nowUs)
{
    if (!ensureScreenStaging(u)) return false;
    const uint8_t *va = nullptr;
    uint32_t sw = 0u, sh = 0u, stride = 0u;
    if (!violin_display_get_front_fb(&va, &sw, &sh, &stride)) {
        return false;
    }
    uint16_t dw = 0u, dh = 0u;
    if (!calcActiveDims(u, sw, sh, &dw, &dh)) {
        return false;
    }

    uint32_t frontGen = 0u;
#if XR_DWC3_ENABLE_FASTFB_HOOK
    frontGen = violin_display_get_front_gen();
#endif
    bool useBox = (u->screenProto >= 2u) && (sw >= static_cast<uint32_t>(dw) * 2u) &&
                  (sh >= static_cast<uint32_t>(dh) * 2u);
    uint64_t t0 = readMonotonicUs();

    if (u->screenProto >= 2u) {
        bool dimsChanged = (!u->prevValid || u->prevW != dw || u->prevH != dh);
        bool wantKeyframe = isSnapshot || u->screenForceKeyframe || dimsChanged;

        /* Fast zero-capture skip when DPU generation has not changed at all */
        if (!wantKeyframe && frontGen != 0u && frontGen == u->lastCapturedGen) {
            u->lastCapDurUs = 0ULL;
            u->lastCaptureUs = nowUs;
            u->frameProto = 2u;
            u->frameId = nextGsc1FrameId(u);
            u->frameFlags = useBox ? XR_GSC2_FLAG_BOX_FILTER : 0u;
            u->frameW = dw;
            u->frameH = dh;
            u->frameTotal = static_cast<uint32_t>(dw) * static_cast<uint32_t>(dh) * 2u;
            u->gsc2TilesX = static_cast<uint16_t>(xr_gsc2_tile_count_x(dw));
            u->gsc2TilesY = static_cast<uint16_t>(xr_gsc2_tile_count_y(dh));
            u->gsc2TotalTiles = static_cast<uint32_t>(u->gsc2TilesX) * static_cast<uint32_t>(u->gsc2TilesY);
            u->gsc2DirtyCount = 0u;
            u->gsc2TileIdx = 0u;
            u->gsc2Phase = XR_GSC2_PHASE_BEGIN;
            u->frameSwapOnDone = false;
            u->frameCapGen = frontGen;
            u->txPrepackedLen = 0u;
            u->frameTrbsSinceLog = 0u;
            u->frameActive = true;
            return true;
        }

        /* Check if 8-core FastFb piggyback capture already completed into fastFbRgb565 */
        bool gotFastFb = false;
        uint32_t readyGen = 0u;
        if (u->fastFbArmed) {
            bool dimsMatch = (u->fastFbArmedW == dw && u->fastFbArmedH == dh && u->fastFbArmedBox == useBox);
            bool ready = disarmFastFbMirror(u, &readyGen);
            if (ready && dimsMatch && (!isSnapshot || readyGen == frontGen)) {
                uint8_t *tmp = u->screenBuf->currRgb565;
                u->screenBuf->currRgb565 = u->screenBuf->fastFbRgb565;
                u->screenBuf->fastFbRgb565 = tmp;
                gotFastFb = true;
                frontGen = readyGen ? readyGen : frontGen;
                ++u->screenFastFbHits;
            }
        }
        if (!gotFastFb) {
            (void)xr_gsc_capture_bgra_to_rgb565_ex(
                va, sw, sh, stride, u->screenBuf->currRgb565, dw, dh,
                u->screenBuf->colX, useBox, false,
                u->screenBuf->rowScratch[0], u->screenBuf->rowScratch[1]);
            ++u->screenWcFallbacks;
        }
        /* Re-arm 8-core FastFb immediately on the disjoint 3rd buffer before USB streaming starts */
        armFastFbMirrorIfIdle(u);

        uint32_t dirty = xr_gsc2_diff_tiles(
            u->screenBuf->currRgb565, u->screenBuf->prevRgb565,
            dw, dh, wantKeyframe,
            u->screenBuf->dirtyBits, sizeof(u->screenBuf->dirtyBits));
        u->lastCapDurUs = readMonotonicUs() - t0;
        u->lastCaptureUs = nowUs;
        u->frameProto = 2u;
        u->frameId = nextGsc1FrameId(u);
        uint32_t fl = 0u;
        if (isSnapshot) fl |= XR_GSC2_FLAG_SNAPSHOT;
        if (wantKeyframe) fl |= XR_GSC2_FLAG_KEYFRAME;
        if (useBox) fl |= XR_GSC2_FLAG_BOX_FILTER;
        u->frameFlags = fl;
        u->frameW = dw;
        u->frameH = dh;
        u->frameTotal = static_cast<uint32_t>(dw) * static_cast<uint32_t>(dh) * 2u;
        u->gsc2TilesX = static_cast<uint16_t>(xr_gsc2_tile_count_x(dw));
        u->gsc2TilesY = static_cast<uint16_t>(xr_gsc2_tile_count_y(dh));
        u->gsc2TotalTiles = static_cast<uint32_t>(u->gsc2TilesX) * static_cast<uint32_t>(u->gsc2TilesY);
        u->gsc2DirtyCount = dirty;
        u->gsc2TileIdx = 0u;
        u->gsc2Phase = XR_GSC2_PHASE_BEGIN;
        u->frameSwapOnDone = (dirty > 0u) || wantKeyframe;
        u->frameCapGen = frontGen;
        if (wantKeyframe) u->screenForceKeyframe = false;
        u->txPrepackedLen = 0u;
        u->frameTrbsSinceLog = 0u;
        u->frameActive = true;
        return true;
    }

    /* Legacy GSC1 path (still accelerated via FastFb piggyback, 64B WC row burst & HW CRC32) */
    uint32_t fcrc = 0u;
    bool gotFastFb = false;
    uint32_t readyGen = 0u;
    if (u->fastFbArmed) {
        bool dimsMatch = (u->fastFbArmedW == dw && u->fastFbArmedH == dh && !u->fastFbArmedBox);
        bool ready = disarmFastFbMirror(u, &readyGen);
        if (ready && dimsMatch) {
            uint8_t *tmp = u->screenBuf->currRgb565;
            u->screenBuf->currRgb565 = u->screenBuf->fastFbRgb565;
            u->screenBuf->fastFbRgb565 = tmp;
            gotFastFb = true;
            fcrc = xr_gsc1_crc32(u->screenBuf->currRgb565, static_cast<size_t>(dw) * static_cast<size_t>(dh) * 2u);
            ++u->screenFastFbHits;
        }
    }
    if (!gotFastFb) {
        fcrc = xr_gsc_capture_bgra_to_rgb565_ex(
            va, sw, sh, stride, u->screenBuf->currRgb565, dw, dh,
            u->screenBuf->colX, false, true,
            u->screenBuf->rowScratch[0], nullptr);
        ++u->screenWcFallbacks;
    }
    armFastFbMirrorIfIdle(u);
    u->lastCapDurUs = readMonotonicUs() - t0;
    u->lastCaptureUs = nowUs;
    u->frameProto = 1u;
    u->frameId = nextGsc1FrameId(u);
    u->frameFlags = isSnapshot ? XR_GSC1_FLAG_SNAPSHOT : XR_GSC1_FLAG_LIVE;
    u->frameW = dw;
    u->frameH = dh;
    u->frameTotal = static_cast<uint32_t>(dw) * static_cast<uint32_t>(dh) * 2u;
    u->frameOffset = 0u;
    u->frameCrc = fcrc;
    u->txPrepackedLen = 0u;
    u->frameTrbsSinceLog = 0u;
    u->frameActive = true;
    return true;
}

bool packNextFrameTrb(XringDwc3Context *u)
{
    if (!u->frameActive || u->screenBuf == nullptr || u->txPrepackedLen > 0u) {
        return u->txPrepackedLen > 0u;
    }
    uint8_t *dst = u->screenBuf->txTrb;
    const size_t cap = kBulkInTargetBytes;

    if (u->frameProto == 1u) {
        uint32_t nextOff = u->frameOffset;
        size_t gsc1Cap = (cap > kBulkInGsc1TargetBytes) ? kBulkInGsc1TargetBytes : cap;
        size_t packed = xr_gsc1_pack_bulk_trb(
            dst, gsc1Cap, 7u,
            u->frameId, u->frameFlags, u->frameW, u->frameH, u->frameTotal, u->frameCrc,
            u->screenBuf->currRgb565, &nextOff);
        if (packed == 0u) {
            u->frameActive = false;
            return false;
        }
        u->txPrepackedLen = static_cast<uint32_t>(packed);
        u->txPrepackedNextOff = nextOff;
        return true;
    }

    /* GSC2 streaming packer: FRAME_BEGIN -> dirty TILE_RLE565/TILE_RAW -> FRAME_END */
    size_t packed = 0u;
    uint8_t phase = u->gsc2Phase;
    uint32_t tidx = u->gsc2TileIdx;
    const size_t reservePad = XR_GSC2_HEADER_LEN; /* keep room for 32B non-512 PAD if ever needed */
    const size_t usableCap = (cap > reservePad) ? (cap - reservePad) : cap;

    if (phase == XR_GSC2_PHASE_BEGIN) {
        size_t n = xr_gsc2_build_packet(
            dst + packed, usableCap - packed, u->frameId,
            XR_GSC2_PKT_FRAME_BEGIN, static_cast<uint8_t>(u->frameFlags & 0xFFu),
            u->frameW, u->frameH, static_cast<uint16_t>(u->gsc2DirtyCount), 0u,
            nullptr, 0u);
        if (n == 0u) {
            u->frameActive = false;
            return false;
        }
        packed += n;
        phase = (u->gsc2DirtyCount > 0u) ? XR_GSC2_PHASE_TILES : XR_GSC2_PHASE_END;
    }

    if (phase == XR_GSC2_PHASE_TILES) {
        while (tidx < u->gsc2TotalTiles) {
            if ((u->screenBuf->dirtyBits[tidx >> 3u] & (1u << (tidx & 7u))) == 0u) {
                ++tidx;
                continue;
            }
            uint16_t tx = static_cast<uint16_t>(tidx % u->gsc2TilesX);
            uint16_t ty = static_cast<uint16_t>(tidx / u->gsc2TilesX);
            uint16_t x0 = 0u, y0 = 0u, tw = 0u, th = 0u;
            size_t rawLen = xr_gsc2_extract_tile_raw(
                u->screenBuf->currRgb565, u->frameW, u->frameH, tx, ty,
                &x0, &y0, &tw, &th, u->screenBuf->tileRaw, sizeof(u->screenBuf->tileRaw));
            if (rawLen == 0u) {
                ++tidx;
                continue;
            }
            size_t rleCap = (rawLen > 8u) ? (rawLen - 8u) : 0u;
            size_t rleLen = (rleCap >= 4u)
                ? xr_gsc2_encode_rle565(u->screenBuf->tileRaw, static_cast<uint32_t>(tw) * static_cast<uint32_t>(th),
                                        u->screenBuf->tileRle, rleCap)
                : 0u;
            bool useRle = (rleLen > 0u && rleLen < rawLen);
            const uint8_t *pay = useRle ? u->screenBuf->tileRle : u->screenBuf->tileRaw;
            uint16_t payLen = static_cast<uint16_t>(useRle ? rleLen : rawLen);
            size_t pktNeed = XR_GSC2_HEADER_LEN + static_cast<size_t>(payLen);

            if (packed > 0u && (packed + pktNeed) > usableCap) {
                break; /* Send current TRB; pack this tile in the next TRB */
            }
            size_t n = xr_gsc2_build_packet(
                dst + packed, cap - packed, u->frameId,
                useRle ? XR_GSC2_PKT_TILE_RLE565 : XR_GSC2_PKT_TILE_RAW,
                static_cast<uint8_t>(u->frameFlags & 0xFFu),
                x0, y0, tw, th, pay, payLen);
            if (n == 0u) break;
            packed += n;
            u->screenRawTileBytes += rawLen;
            u->screenWirePayloadBytes += payLen;
            ++tidx;
            if (packed >= usableCap) break;
        }
        while (tidx < u->gsc2TotalTiles &&
               (u->screenBuf->dirtyBits[tidx >> 3u] & (1u << (tidx & 7u))) == 0u) {
            ++tidx;
        }
        if (tidx >= u->gsc2TotalTiles) {
            phase = XR_GSC2_PHASE_END;
        }
    }

    if (phase == XR_GSC2_PHASE_END && (packed + XR_GSC2_HEADER_LEN) <= usableCap) {
        uint16_t capUsClamped = (u->lastCapDurUs > 65535ULL) ? 65535u : static_cast<uint16_t>(u->lastCapDurUs);
        size_t n = xr_gsc2_build_packet(
            dst + packed, usableCap - packed, u->frameId,
            XR_GSC2_PKT_FRAME_END, static_cast<uint8_t>(u->frameFlags & 0xFFu),
            u->frameW, u->frameH, static_cast<uint16_t>(u->gsc2DirtyCount), capUsClamped,
            nullptr, 0u);
        if (n > 0u) {
            packed += n;
            phase = XR_GSC2_PHASE_DONE;
        }
    }

    packed = xr_gsc2_ensure_non_512_trb(dst, packed, cap, u->frameId);
    if (packed == 0u) {
        u->frameActive = false;
        return false;
    }
    u->txPrepackedLen = static_cast<uint32_t>(packed);
    u->txPrepackedNextTile = tidx;
    u->txPrepackedNextPhase = phase;
    return true;
}

void handleCommand(XringDwc3Context *u, const char *line)
{
    while (*line == ' ' || *line == '\t') ++line;
    if (*line == '\0') return;

    char out[320];
    XrUsbParsedCmd cmd = {};
    if (xr_usb_cmd_parse(line, &cmd)) {
        uint64_t nowUs = readMonotonicUs();
        switch (cmd.kind) {
        case XR_CMD_SCREEN_START: {
            const uint8_t *va = nullptr;
            uint32_t sw = 0u, sh = 0u, stride = 0u;
            if (!violin_display_get_front_fb(&va, &sw, &sh, &stride)) {
                queueReply(u, "GIULIA SCREEN: unavailable (no framebuffer)\r\n");
                return;
            }
            if (!ensureScreenStaging(u)) {
                queueReply(u, "GIULIA SCREEN: unavailable (oom)\r\n");
                return;
            }
            uint16_t dw = 0u, dh = 0u;
            (void)calcActiveDims(u, sw, sh, &dw, &dh);
            u->screenStopPending = false;
            u->screenStreamActive = true;
            u->screenForceKeyframe = true;
            u->lastCaptureUs = 0ULL; /* capture immediately on next pumpTx */
            snprintf(out, sizeof(out),
                     "GIULIA SCREEN: started max_size=%u max_fps=%u width=%u height=%u proto=%u\r\n",
                     u->screenMaxSize, u->screenMaxFps, dw, dh, u->screenProto);
            queueReply(u, out);
            return;
        }
        case XR_CMD_SCREEN_STOP:
            u->screenStreamActive = false;
            u->screenSnapshotPending = false;
            abortActiveFrame(u);
            u->screenStopPending = true;
            applyRemoteInputActions(u, xr_remote_input_release_all(&u->remoteInput));
            queueReply(u, "GIULIA SCREEN: stopped\r\n");
            return;
        case XR_CMD_SCREEN_SNAPSHOT: {
            const uint8_t *va = nullptr;
            uint32_t sw = 0u, sh = 0u, stride = 0u;
            if (!violin_display_get_front_fb(&va, &sw, &sh, &stride)) {
                queueReply(u, "GIULIA SCREEN: unavailable (no framebuffer)\r\n");
                return;
            }
            if (!ensureScreenStaging(u)) {
                queueReply(u, "GIULIA SCREEN: unavailable (oom)\r\n");
                return;
            }
            u->screenSnapshotPending = true;
            queueReply(u, "GIULIA SCREEN: snapshot queued\r\n");
            return;
        }
        case XR_CMD_SCREEN_CONFIGURE: {
            u->screenMaxSize = cmd.u0;
            u->screenMaxFps = cmd.u1;
            u->screenForceKeyframe = true;
            u->prevValid = false;
            (void)disarmFastFbMirror(u, nullptr);
            const uint8_t *va = nullptr;
            uint32_t sw = 3200u, sh = 2136u, stride = 0u;
            (void)violin_display_get_front_fb(&va, &sw, &sh, &stride);
            uint16_t dw = 0u, dh = 0u;
            (void)calcActiveDims(u, sw, sh, &dw, &dh);
            snprintf(out, sizeof(out),
                     "GIULIA SCREEN: configured max_size=%u max_fps=%u width=%u height=%u proto=%u\r\n",
                     u->screenMaxSize, u->screenMaxFps, dw, dh, u->screenProto);
            queueReply(u, out);
            return;
        }
        case XR_CMD_SCREEN_PROTO: {
            u->screenProto = (cmd.u0 >= 2u) ? 2u : 1u;
            u->screenForceKeyframe = true;
            u->prevValid = false;
            abortActiveFrame(u);
            if (u->screenProto == 2u) {
                snprintf(out, sizeof(out),
                         "GIULIA SCREEN: proto=2 max_width=%u max_fps=%u codecs=raw,rle565,tile\r\n",
                         XR_GSC2_MAX_WIDTH, XR_GSC2_MAX_FPS);
            } else {
                snprintf(out, sizeof(out),
                         "GIULIA SCREEN: proto=1 max_width=%u max_fps=%u codecs=raw\r\n",
                         XR_GSC1_MAX_WIDTH, XR_GSC1_LEGACY_MAX_FPS);
            }
            queueReply(u, out);
            return;
        }
        case XR_CMD_SCREEN_KEYFRAME:
            u->screenForceKeyframe = true;
            queueReply(u, "GIULIA SCREEN: keyframe queued\r\n");
            return;
        case XR_CMD_SCREEN_STATS:
            snprintf(out, sizeof(out),
                     "[XRING_DWC3_SCREEN] proto=%u w=%u h=%u fps=%u cap_us=%llu dirty=%u/%u wire=%llu raw=%llu fastfb=%u wc=%u\r\n",
                     u->screenProto, u->frameW, u->frameH, u->screenMaxFps,
                     static_cast<unsigned long long>(u->lastCapDurUs),
                     u->gsc2DirtyCount, u->gsc2TotalTiles,
                     static_cast<unsigned long long>(u->screenWirePayloadBytes),
                     static_cast<unsigned long long>(u->screenRawTileBytes),
                     u->screenFastFbHits, u->screenWcFallbacks);
            queueReply(u, out);
            return;
        case XR_CMD_INPUT_STATUS:
            replyInputStatus(u);
            return;
        case XR_CMD_INPUT_TOUCH: {
            uint32_t acts = xr_remote_input_apply_touch(&u->remoteInput, cmd.u0, cmd.u1, cmd.u2, nowUs);
            applyRemoteInputActions(u, acts);
            return;
        }
        case XR_CMD_INPUT_MT: {
            uint32_t acts = xr_remote_input_apply_mt(&u->remoteInput, cmd.u0,
                                                     cmd.mt_slots, cmd.mt_x, cmd.mt_y, nowUs);
            applyRemoteInputActions(u, acts);
            return;
        }
        case XR_CMD_INPUT_BUTTON: {
            uint32_t acts = xr_remote_input_apply_button(&u->remoteInput, cmd.u0, cmd.u1, nowUs);
            applyRemoteInputActions(u, acts);
            return;
        }
        case XR_CMD_INPUT_RELEASE:
            applyRemoteInputActions(u, xr_remote_input_release_all(&u->remoteInput));
            return;
        case XR_CMD_INPUT_KEEPALIVE:
            xr_remote_input_keepalive(&u->remoteInput, nowUs);
            return;
        default:
            break;
        }
    }

    if (strcmp(line, "ping") == 0) {
        queueReply(u, "[VIOLIN_USB_CMD] pong\r\n");
    } else if (strcmp(line, "help") == 0 || strcmp(line, "features") == 0) {
        queueReply(u,
            "[VIOLIN_USB_CMD] commands: ping | status | display"
#if XR_DWC3_ENABLE_WIFI_CMD
            " | pcie.status | wifi.status | wifi.scan | wifi.list | wifi.join <ssid> [pass] | wifi.join-open <bssid> <ssid> | wifi.leave"
#endif
#if XR_DWC3_ENABLE_USB_FILE
            " | file.put <sz> <crc> <path> | file.status | file.abort | app.install <path> | app.status"
#endif
            " | usb | replay | screen.start | screen.stop | screen.snapshot | screen.configure <sz> <fps> | screen.proto <1|2> | screen.keyframe | screen.stats | input.status | input.touch | input.mt | input.button | input.release | reboot | reboot.fastboot | reboot.android\r\n");
#if XR_DWC3_ENABLE_USB_FILE
    } else if (strncmp(line, "file.put ", 9u) == 0) {
        uint64_t fsz = 0ULL;
        uint32_t fcrc = 0u;
        char fpath[XR_USB_FILE_PATH_MAX] = {};
        if (!xr_usb_file_parse_put(line, &fsz, &fcrc, fpath, sizeof(fpath))) {
            queueReply(u, "[VIOLIN_USB_FILE] ERR bad_args (usage: file.put <size> <crc32_hex> /private/var/tmp/<name>)\r\n");
        } else {
            int rc = violin_usb_file_begin(fpath, fsz, fcrc);
            if (rc == 0) {
                u->fileRxActive = true;
                u->fileRxRemain = fsz;
                u->cdc.bulk_out_large = true;
                u->cdc.bulk_out_paused = false;
                u->screenStreamActive = false;
                abortActiveFrame(u);
                snprintf(out, sizeof(out), "[VIOLIN_USB_FILE] READY bytes=%llu crc=0x%08x path=%s\r\n",
                         static_cast<unsigned long long>(fsz), fcrc, fpath);
                queueReply(u, out);
            } else {
                snprintf(out, sizeof(out), "[VIOLIN_USB_FILE] ERR begin=%d path=%s\r\n", rc, fpath);
                queueReply(u, out);
            }
        }
    } else if (strcmp(line, "file.status") == 0) {
        violin_usb_file_format_status(out, sizeof(out));
        queueReply(u, out);
    } else if (strcmp(line, "file.abort") == 0) {
        violin_usb_file_abort();
        u->fileRxActive = false;
        u->fileRxRemain = 0ULL;
        u->cdc.bulk_out_large = false;
        u->cdc.bulk_out_paused = false;
        queueReply(u, "[VIOLIN_USB_FILE] ABORT_REQ\r\n");
    } else if (strncmp(line, "app.install ", 12u) == 0) {
        char ipath[XR_USB_FILE_PATH_MAX] = {};
        if (!xr_usb_file_parse_install(line, ipath, sizeof(ipath))) {
            queueReply(u, "[VIOLIN_USB_APP] ERR bad_args (usage: app.install /private/var/tmp/<name>.ipa)\r\n");
        } else {
            int rc = violin_usb_app_install(ipath);
            snprintf(out, sizeof(out), "[VIOLIN_USB_APP] QUEUED rc=%d path=%s\r\n", rc, ipath);
            queueReply(u, out);
        }
    } else if (strcmp(line, "app.status") == 0) {
        (void)violin_usb_app_status();
#endif /* XR_DWC3_ENABLE_USB_FILE */
#if XR_DWC3_ENABLE_WIFI_CMD
    } else if (strcmp(line, "pcie") == 0 || strcmp(line, "pcie.status") == 0) {
        xring_pcie1_format_status(out, sizeof(out));
        queueReply(u, out);
    } else if (strcmp(line, "wifi") == 0 || strcmp(line, "wifi.status") == 0) {
        xring_wifi_format_status(out, sizeof(out));
        queueReply(u, out);
    } else if (strcmp(line, "wifi.scan") == 0) {
        int rc = xring_wifi_trigger_scan();
        snprintf(out, sizeof(out), "[VIOLIN_USB_CMD] wifi.scan queued rc=%d\r\n", rc);
        queueReply(u, out);
    } else if (strcmp(line, "wifi.list") == 0) {
        char listBuf[3584];
        xring_wifi_format_list(listBuf, sizeof(listBuf));
        queueReply(u, listBuf);
    } else if (strncmp(line, "wifi.join-open ", 15u) == 0) {
        const char *args = line + 15u;
        uint8_t bssid[6];
        if (!xr_usb_wifi_parse_open_target(args, bssid)) {
            queueReply(u, "[VIOLIN_USB_CMD] wifi.join-open invalid target\r\n");
            return;
        }
        const char *ssid = args + 18u;
        int rc = xring_wifi_join_open(ssid, bssid);
        snprintf(out, sizeof(out), "[VIOLIN_USB_CMD] wifi.join-open bssid=%.17s ssid=\"%s\" rc=%d\r\n",
                 args, ssid, rc);
        queueReply(u, out);
    } else if (strncmp(line, "wifi.join ", 10u) == 0) {
        const char *p = line + 10u;
        while (*p == ' ') ++p;
        char ssid[33] = {};
        char pass[65] = {};
        size_t si = 0u;
        while (*p && *p != ' ' && si < 32u) ssid[si++] = *p++;
        while (*p == ' ') ++p;
        size_t pi = 0u;
        while (*p && pi < 64u) pass[pi++] = *p++;
        int rc = xring_wifi_join(ssid, pi > 0u ? pass : nullptr);
        memset(pass, 0, sizeof(pass));
        snprintf(out, sizeof(out), "[VIOLIN_USB_CMD] wifi.join ssid=\"%s\" pass_len=%zu rc=%d\r\n", ssid, pi, rc);
        queueReply(u, out);
    } else if (strcmp(line, "wifi.leave") == 0) {
        xring_wifi_leave();
        queueReply(u, "[VIOLIN_USB_CMD] wifi.leave queued\r\n");
#endif /* XR_DWC3_ENABLE_WIFI_CMD */
    } else if (strcmp(line, "status") == 0 || strcmp(line, "info") == 0 || strcmp(line, "usb") == 0) {
        uint64_t wr = __atomic_load_n(&violin_usblog_wr, __ATOMIC_ACQUIRE);
        snprintf(out, sizeof(out),
            "[VIOLIN_USB_CMD] cfg=%u dtr=%u spd=%u tx=%u/%u rx=%u/%u log=%llu/%llu scr=%u fr=%u cap_us=%llu touch=%u btn=%u err=%u\r\n",
            u->cdc.configured ? 1u : 0u, u->cdc.dtr ? 1u : 0u, u->cdc.connect_speed,
            u->cdc.tx_packets, u->cdc.tx_bytes, u->cdc.rx_packets, u->cdc.rx_bytes,
            static_cast<unsigned long long>(u->logRd), static_cast<unsigned long long>(wr),
            u->screenStreamActive ? 1u : 0u, u->screenFramesSent,
            static_cast<unsigned long long>(u->lastCapDurUs),
            u->remoteTouchEvents, u->remoteBtnEvents,
            u->cdc.cmd_errors + u->cdc.tx_short_completions + u->cdc.tx_evt_errors);
        queueReply(u, out);
    } else if (strcmp(line, "display") == 0) {
        const uint8_t *va = nullptr;
        uint32_t sw = 0u, sh = 0u, stride = 0u;
        bool ok = violin_display_get_front_fb(&va, &sw, &sh, &stride);
        snprintf(out, sizeof(out),
            "[VIOLIN_USB_CMD] display ok=%u %ux%u stride=%u max_size=%u max_fps=%u sent=%u cap_us=%llu\r\n",
            ok ? 1u : 0u, sw, sh, stride, u->screenMaxSize, u->screenMaxFps,
            u->screenFramesSent, static_cast<unsigned long long>(u->lastCapDurUs));
        queueReply(u, out);
    } else if (strcmp(line, "replay") == 0) {
        u->replayRequested = true;
        queueReply(u, "[VIOLIN_USB_CMD] replaying ring buffer...\r\n");
    } else if (strcmp(line, "reboot") == 0 || strcmp(line, "reboot.fastboot") == 0) {
        applyRemoteInputActions(u, xr_remote_input_release_all(&u->remoteInput));
        u->screenStreamActive = false;
        abortActiveFrame(u);
        __atomic_store_n(&violin_usb_reboot_req, 1u, __ATOMIC_RELEASE);
        queueReply(u, "[VIOLIN_USB_CMD] clean sync + reboot scheduled (1s)\r\n");
        kprintf("[XRING_DWC3_CDC] remote reboot requested via USB serial\n");
    } else if (strcmp(line, "reboot.android") == 0) {
        applyRemoteInputActions(u, xr_remote_input_release_all(&u->remoteInput));
        u->screenStreamActive = false;
        abortActiveFrame(u);
        __atomic_store_n(&violin_usb_reboot_req, 2u, __ATOMIC_RELEASE);
        queueReply(u, "[VIOLIN_USB_CMD] clean sync + Return to Android (_a) scheduled (1s)\r\n");
        kprintf("[XRING_DWC3_CDC] remote Return-to-Android requested via USB serial\n");
    } else if (strcmp(line, "reboot.status") == 0) {
        snprintf(out, sizeof(out), "[VIOLIN_USB_CMD] reboot_req=%u\r\n",
                 __atomic_load_n(&violin_usb_reboot_req, __ATOMIC_ACQUIRE));
        queueReply(u, out);
    } else {
        snprintf(out, sizeof(out), "[VIOLIN_USB_CMD] unknown command '%s' (try: help)\r\n", line);
        queueReply(u, out);
    }
}

uint32_t cdcRd32(void *ctx, uint32_t off)
{
    return cbMmioRead32(ctx, XR_USB_BLK_DWC3, off);
}

void cdcWr32(void *ctx, uint32_t off, uint32_t val)
{
    cbMmioWrite32(ctx, XR_USB_BLK_DWC3, off, val);
}

void cdcDmaFlush(void *ctx, uint32_t dmaOff, uint32_t len)
{
    auto *u = static_cast<XringDwc3Context *>(ctx);
    if (u->dmaVa != nullptr && dmaOff + len <= XR_CDC_DMA_TOTAL_BYTES) {
        cleanInvalidateDmaRange(u->dmaVa + dmaOff, len);
    }
}

void cdcOnRx(void *ctx, const uint8_t *data, uint32_t len)
{
    auto *u = static_cast<XringDwc3Context *>(ctx);
    uint32_t pos = 0u;
    while (pos < len) {
#if XR_DWC3_ENABLE_USB_FILE
        if (u->fileRxActive) {
            uint64_t avail = len - pos;
            uint32_t take = (avail > u->fileRxRemain) ? static_cast<uint32_t>(u->fileRxRemain)
                                                      : static_cast<uint32_t>(avail);
            uint32_t off = 0u;
            uint32_t spins = 0u;
            while (off < take) {
                uint32_t pushed = violin_usb_file_push(data + pos + off, take - off);
                if (pushed > 0u) {
                    off += pushed;
                    spins = 0u;
                } else {
                    if (++spins > 2000u) {
                        violin_usb_file_abort();
                        u->fileRxActive = false;
                        u->fileRxRemain = 0ULL;
                        u->cdc.bulk_out_large = false;
                        u->cdc.bulk_out_paused = false;
                        return;
                    }
                    IODelay(50u);
                }
            }
            pos += take;
            u->fileRxRemain -= take;
            if (u->fileRxRemain == 0ULL) {
                u->fileRxActive = false;
                u->cdc.bulk_out_large = false;
                u->cdc.bulk_out_paused = false;
            } else if (violin_usb_file_ring_free() < 4096u) {
                u->cdc.bulk_out_paused = true;
            }
            continue;
        }
#endif /* XR_DWC3_ENABLE_USB_FILE */
        char c = static_cast<char>(data[pos++]);
        if (c == '\r' || c == '\n') {
            if (u->cmdLen > 0u) {
                u->cmdLine[u->cmdLen] = '\0';
                handleCommand(u, u->cmdLine);
                u->cmdLen = 0u;
            }
        } else if (c >= 0x20 && c <= 0x7E && u->cmdLen + 1u < kCmdLineCap) {
            u->cmdLine[u->cmdLen++] = c;
        }
    }
}

void cdcOnState(void *ctx, bool cfg, bool dtr, uint32_t spd)
{
    auto *u = static_cast<XringDwc3Context *>(ctx);
    bool online = (cfg && dtr);
    if (online && !u->lastDtr) {
        /* Host just opened COM port -> rewind to earliest retained log byte */
        uint64_t wr = __atomic_load_n(&violin_usblog_wr, __ATOMIC_ACQUIRE);
        uint64_t cap = static_cast<uint64_t>(violin_usblog_cap);
        u->logRd = (wr > cap) ? (wr - cap) : 0ULL;
    } else if (!online && u->lastDtr) {
        /* Host closed COM port or USB disconnected -> abort screen stream, file rx & release remote input */
        u->screenStreamActive = false;
        u->screenSnapshotPending = false;
        u->screenStopPending = false;
        u->screenProto = 1u; /* Reset to default GSC1 for clean reconnect */
        u->prevValid = false;
        u->screenForceKeyframe = true;
        abortActiveFrame(u);
#if XR_DWC3_ENABLE_USB_FILE
        if (u->fileRxActive) {
            violin_usb_file_abort();
            u->fileRxActive = false;
            u->fileRxRemain = 0ULL;
            u->cdc.bulk_out_large = false;
            u->cdc.bulk_out_paused = false;
        }
#endif /* XR_DWC3_ENABLE_USB_FILE */
        applyRemoteInputActions(u, xr_remote_input_release_all(&u->remoteInput));
    }
    u->lastDtr = online;
    kprintf("[XRING_DWC3_CDC] state cfg=%u dtr=%u spd=%u setups=%u\n",
            cfg ? 1u : 0u, dtr ? 1u : 0u, spd, u->cdc.setups);
}

bool trySendLogChunk(XringDwc3Context *u, uint32_t maxWant)
{
    uint64_t wr = __atomic_load_n(&violin_usblog_wr, __ATOMIC_ACQUIRE);
    uint64_t cap = static_cast<uint64_t>(violin_usblog_cap);
    if (cap == 0ULL || wr <= u->logRd) {
        return false;
    }
    if ((wr - u->logRd) > cap) {
        u->logRd = wr - cap;
    }
    uint64_t avail = wr - u->logRd;
    uint32_t want = (avail > maxWant) ? maxWant : static_cast<uint32_t>(avail);
    uint32_t startIdx = static_cast<uint32_t>(u->logRd % cap);
    uint32_t contig = static_cast<uint32_t>(cap) - startIdx;
    if (want > contig) {
        want = contig;
    }
    if ((want % XR_USB_HS_MPS) == 0u && want > 4u) {
        want -= 4u;
    }
    uint32_t sent = xring_dwc3_cdc_try_tx(&u->cdc, violin_usblog_buf + startIdx, want);
    if (sent > 0u) {
        u->logRd += sent;
        return true;
    }
    return false;
}

void pumpTx(XringDwc3Context *u, uint64_t nowUs)
{
    if (!u->cdc.configured || !u->cdc.dtr || u->cdc.bulk_in_busy) {
        return;
    }

    if (u->replayRequested) {
        u->replayRequested = false;
        uint64_t wr = __atomic_load_n(&violin_usblog_wr, __ATOMIC_ACQUIRE);
        uint64_t cap = static_cast<uint64_t>(violin_usblog_cap);
        u->logRd = (wr > cap) ? (wr - cap) : 0ULL;
    }

    /* Priority 1: interactive command replies (always sent between complete GSC1 packets) */
    if (u->replyHead != u->replyTail) {
        uint8_t tmp[508];
        uint32_t n = 0u;
        uint32_t h = u->replyHead;
        while (h != u->replyTail && n < sizeof(tmp)) {
            tmp[n++] = u->replyBuf[h];
            h = (h + 1u) % kReplyBufCap;
        }
        uint32_t sent = xring_dwc3_cdc_try_tx(&u->cdc, tmp, n);
        if (sent > 0u) {
            u->replyHead = (u->replyHead + sent) % kReplyBufCap;
        }
        return;
    }

    /* Priority 2: pending GSC1/GSC2 stop control packet */
    if (u->screenStopPending) {
        uint8_t stopPkt[XR_GSC1_HEADER_LEN];
        size_t slen = 0u;
        if (u->screenProto >= 2u) {
            slen = xr_gsc2_build_packet(stopPkt, sizeof(stopPkt), nextGsc1FrameId(u),
                                        XR_GSC2_PKT_STREAM_STOP, 0u, 0u, 0u, 0u, 0u, nullptr, 0u);
        } else {
            slen = xr_gsc1_build_stop_packet(stopPkt, sizeof(stopPkt), nextGsc1FrameId(u));
        }
        if (slen > 0u) {
            uint32_t sent = xring_dwc3_cdc_try_tx(&u->cdc, stopPkt, static_cast<uint32_t>(slen));
            if (sent == slen) {
                u->screenStopPending = false;
            }
        } else {
            u->screenStopPending = false;
        }
        return;
    }

    /* Priority 3: capture next screen frame when snapshot queued or stream interval elapsed */
    if (!u->frameActive) {
        if (u->screenSnapshotPending) {
            u->screenSnapshotPending = false;
            (void)captureFrontFramebuffer(u, true, nowUs);
        } else if (u->screenStreamActive) {
            uint64_t minIntervalUs = 1000000ULL / static_cast<uint64_t>(u->screenMaxFps ? u->screenMaxFps : 1u);
            if (u->lastCaptureUs == 0ULL || nowUs < u->lastCaptureUs ||
                (nowUs - u->lastCaptureUs) >= minIntervalUs) {
                (void)captureFrontFramebuffer(u, false, nowUs);
            } else {
                armFastFbMirrorIfIdle(u);
            }
        }
    }

    /* Priority 4: transmit active GSC1/GSC2 frame (up to 4604 B per Bulk IN TRB, pre-packed in
     * parallel with previous TRB flight), pacing background kprintf logs during live streaming
     * so runaway kernel log floods (e.g. AppleImage4) never overflow Windows usbser.sys. */
    if (u->frameActive && u->screenBuf != nullptr) {
        if (u->frameTrbsSinceLog >= 24u &&
            (u->lastStreamLogUs == 0ULL || nowUs < u->lastStreamLogUs ||
             (nowUs - u->lastStreamLogUs) >= kStreamLogMinIntervalUs)) {
            u->frameTrbsSinceLog = 0u;
            uint64_t wr = __atomic_load_n(&violin_usblog_wr, __ATOMIC_ACQUIRE);
            if (wr > u->logRd && (wr - u->logRd) > 65536ULL) {
                u->logRd = wr - 16384ULL;
            }
            if (trySendLogChunk(u, 1020u)) {
                u->lastStreamLogUs = nowUs;
                return;
            }
        }
        if (u->txPrepackedLen == 0u && !packNextFrameTrb(u)) {
            return;
        }
        uint32_t packed = u->txPrepackedLen;
        uint32_t sent = xring_dwc3_cdc_try_tx(&u->cdc, u->screenBuf->txTrb, packed);
        if (sent == packed) {
            u->txPrepackedLen = 0u;
            ++u->frameTrbsSinceLog;
            bool done = false;
            if (u->frameProto == 1u) {
                u->frameOffset = u->txPrepackedNextOff;
                done = (u->frameOffset >= u->frameTotal);
            } else {
                u->gsc2TileIdx = u->txPrepackedNextTile;
                u->gsc2Phase = u->txPrepackedNextPhase;
                done = (u->gsc2Phase == XR_GSC2_PHASE_DONE);
            }
            if (done) {
                u->frameActive = false;
                ++u->screenFramesSent;
                if (u->frameProto >= 2u && u->frameSwapOnDone) {
                    uint8_t *tmp = u->screenBuf->prevRgb565;
                    u->screenBuf->prevRgb565 = u->screenBuf->currRgb565;
                    u->screenBuf->currRgb565 = tmp;
                    u->prevValid = true;
                    u->prevW = u->frameW;
                    u->prevH = u->frameH;
                    u->lastCapturedGen = u->frameCapGen;
                    u->frameSwapOnDone = false;
                }
                armFastFbMirrorIfIdle(u);
            }
        }
        return;
    }

    /* Priority 5: lock-free kernel console ring buffer (paced while live screen stream is active) */
    if (u->screenStreamActive) {
        if (u->lastStreamLogUs == 0ULL || nowUs < u->lastStreamLogUs ||
            (nowUs - u->lastStreamLogUs) >= kStreamLogMinIntervalUs) {
            uint64_t wr = __atomic_load_n(&violin_usblog_wr, __ATOMIC_ACQUIRE);
            if (wr > u->logRd && (wr - u->logRd) > 65536ULL) {
                u->logRd = wr - 16384ULL;
            }
            if (trySendLogChunk(u, 1020u)) {
                u->lastStreamLogUs = nowUs;
            }
        }
        return;
    }
    (void)trySendLogChunk(u, 3580u);
}

void cdcPollThread(void *arg, wait_result_t)
{
    auto *u = static_cast<XringDwc3Context *>(arg);
    uint32_t burst = 0u;
    uint32_t ticks = 0u;
    bool diagLogged = false;
    while (__atomic_load_n(&u->stopThread, __ATOMIC_ACQUIRE) == 0u) {
        uint64_t nowUs = readMonotonicUs();
        uint32_t evts = xring_dwc3_cdc_poll(&u->cdc, 32u);
#if XR_DWC3_ENABLE_USB_FILE
        if (u->cdc.bulk_out_paused && !u->cdc.bulk_out_busy &&
            (!u->fileRxActive || violin_usb_file_ring_free() >= 16384u)) {
            u->cdc.bulk_out_paused = false;
            xring_dwc3_cdc_arm_bulk_out(&u->cdc);
        }
        {
            char fileReply[512];
            if (violin_usb_file_poll_reply(fileReply, sizeof(fileReply))) {
                queueReply(u, fileReply);
            }
        }
#else
        if (u->cdc.bulk_out_paused && !u->cdc.bulk_out_busy) {
            u->cdc.bulk_out_paused = false;
            xring_dwc3_cdc_arm_bulk_out(&u->cdc);
        }
#endif /* XR_DWC3_ENABLE_USB_FILE */
        applyRemoteInputActions(u, xr_remote_input_check_lease(&u->remoteInput, nowUs));
        pumpTx(u, nowUs);
        /* Overlap packing of the NEXT Bulk IN TRB while DWC3 hardware streams the current TRB! */
        if (u->cdc.bulk_in_busy && u->frameActive && u->txPrepackedLen == 0u) {
            (void)packNextFrameTrb(u);
        }
        xring_dwc3_cdc_stats[0] = (u->cdc.configured ? 1u : 0u) | (u->cdc.dtr ? 2u : 0u) | (u->cdc.connect_speed << 8u);
        xring_dwc3_cdc_stats[1] = u->cdc.setups;
        xring_dwc3_cdc_stats[2] = u->cdc.tx_bytes;
        xring_dwc3_cdc_stats[3] = u->cdc.rx_bytes;

        ++ticks;
        if (!diagLogged && ticks == 1000u) {
            diagLogged = true;
            uint8_t ptnDev = 0u, ptnLnk = 0u, ptnLc1 = 0u;
            (void)cbI2cRead8(u, XR_USB_PTN3222_ADDR7, XR_PTN_REG_DEVICE_STATUS, &ptnDev);
            (void)cbI2cRead8(u, XR_USB_PTN3222_ADDR7, XR_PTN_REG_LINK_STATUS, &ptnLnk);
            (void)cbI2cRead8(u, XR_USB_PTN3222_ADDR7, XR_PTN_REG_LINK_CONTROL1, &ptnLc1);
            kprintf("[XRING_DWC3_DIAG] dctl=0x%08x dsts=0x%08x gsts=0x%08x gctl=0x%08x u2=0x%08x evcnt=0x%x tca=(p0=0x%08x,tcpc=0x%x) ptn=(dev=0x%02x,lnk=0x%02x,lc1=0x%02x) rst=%u conn=%u set=%u\n",
                    cdcRd32(u, XR_DWC3_DCTL), cdcRd32(u, XR_DWC3_DSTS), cdcRd32(u, XR_DWC3_GSTS),
                    cdcRd32(u, XR_DWC3_GCTL), cdcRd32(u, XR_DWC3_GUSB2PHYCFG0),
                    cdcRd32(u, XR_DWC3_GEVNTCOUNT0),
                    cbMmioRead32(u, XR_USB_BLK_COMBOPHY_TCA, 0x50u),
                    cbMmioRead32(u, XR_USB_BLK_COMBOPHY_TCA, 0x14u),
                    ptnDev, ptnLnk, ptnLc1, u->cdc.resets, u->cdc.connect_dones, u->cdc.setups);
            kprintf("[XRING_DWC3_SCTRL] vbus=0x%x bval=0x%x pipe=0x%x eusb_en=0x%x eusb_rst=0x%x rptr=0x%x xcvr=0x%x byp=0x%x flip=0x%x clkst=(0x%x,0x%x) div=(0x%x,0x%x)\n",
                    cbMmioRead32(u, XR_USB_BLK_USB_SCTRL, 0x0040u),
                    cbMmioRead32(u, XR_USB_BLK_USB_SCTRL, 0x00A4u),
                    cbMmioRead32(u, XR_USB_BLK_USB_SCTRL, 0x0038u),
                    cbMmioRead32(u, XR_USB_BLK_USB_SCTRL, 0x0138u),
                    cbMmioRead32(u, XR_USB_BLK_USB_SCTRL, 0x0174u),
                    cbMmioRead32(u, XR_USB_BLK_USB_SCTRL, 0x0160u),
                    cbMmioRead32(u, XR_USB_BLK_USB_SCTRL, 0x017Cu),
                    cbMmioRead32(u, XR_USB_BLK_USB_SCTRL, 0x02BCu),
                    cbMmioRead32(u, XR_USB_BLK_USB_SCTRL, 0x02B4u),
                    cbMmioRead32(u, XR_USB_BLK_HSS1_CRG, XR_HSS1_CLKST0),
                    cbMmioRead32(u, XR_USB_BLK_HSS1_CRG, XR_HSS1_CLKST2),
                    cbMmioRead32(u, XR_USB_BLK_HSS1_CRG, 0x0044u),
                    cbMmioRead32(u, XR_USB_BLK_HSS1_CRG, 0x0048u));
            kprintf("[XRING_DWC3_TXDIAG] gsbus0=0x%08x gtxthr=0x%08x txf2=0x%08x guctl=0x%08x tx_short=%u tx_err=%u\n",
                    cdcRd32(u, XR_DWC3_GSBUSCFG0), cdcRd32(u, XR_DWC3_GTXTHRCFG),
                    cdcRd32(u, XR_DWC3_GTXFIFOSIZ2), cdcRd32(u, XR_DWC3_GUCTL),
                    u->cdc.tx_short_completions, u->cdc.tx_evt_errors);
        }

        if (u->frameActive || u->screenStopPending || u->fileRxActive) {
            /* High-throughput USB2-HS Bulk IN/OUT pumping with tight 10us polls and
             * zero-leeway 200us yields every ~800us so UI/GPU threads never starve. */
            if (burst < 80u) {
                ++burst;
                IODelay(10u);
            } else {
                burst = 0u;
                violinCdcSleepUs(200u);
            }
        } else if (evts > 0u && burst < 16u) {
            ++burst;
            IODelay(50u);
        } else if (u->cdc.configured && u->cdc.dtr) {
            /* Zero-leeway 500us wakeup when connected: <0.5ms touch RX latency & crisp 60 FPS pacing */
            burst = 0u;
            violinCdcSleepUs(500u);
        } else {
            burst = 0u;
            IOSleep(2u);
        }
    }
    __atomic_store_n(&u->threadExited, 1u, __ATOMIC_RELEASE);
}

void publishStats()
{
    xring_dwc3_stats[0] = gUsb.state.stage;
    xring_dwc3_stats[1] = gUsb.state.dwc3_ver_number;
    xring_dwc3_stats[2] = gUsb.state.ptn_chip_id;
    xring_dwc3_stats[3] = static_cast<uint32_t>(gUsb.state.last_error);
}

void releaseResources()
{
    if (gUsb.dmaDesc != nullptr) {
        gUsb.dmaDesc->complete();
        gUsb.dmaDesc->release();
        gUsb.dmaDesc = nullptr;
        gUsb.dmaPa = 0u;
        gUsb.dmaVa = nullptr;
    }
    for (size_t i = 0; i < XR_USB_BLK_COUNT; i++) {
        if (gUsb.maps[i] != nullptr) {
            gUsb.maps[i]->release();
            gUsb.maps[i] = nullptr;
            gUsb.bases[i] = 0u;
            gUsb.pas[i] = 0u;
            gUsb.sizes[i] = 0u;
        }
    }
}

} // namespace

extern "C" bool xring_dwc3_boot_init(void)
{
    if (gUsb.initialized) {
        return gUsb.ready;
    }
    gUsb.initialized = true;

    uint32_t enableArg = 0u;
    if (!PE_parse_boot_argn("xring-dwc3", &enableArg, sizeof(enableArg)) || enableArg == 0u) {
        kprintf("[XRING_DWC3] disabled (pass xring-dwc3=1 to enable USB2-HS Device bring-up)\n");
        return false;
    }

    uint32_t runArg = 0u;
    uint32_t cdcArg = 0u;
    uint32_t isQemu = 0u;
    (void)PE_parse_boot_argn("xring-dwc3-run", &runArg, sizeof(runArg));
    (void)PE_parse_boot_argn("xring-dwc3-cdc", &cdcArg, sizeof(cdcArg));
    (void)PE_parse_boot_argn("violin_qemu", &isQemu, sizeof(isQemu));

    if (!mapBlockFromAdt(XR_USB_BLK_HSS1_CRG, "/arm-io/hss1-crg", 0x40u) ||
        !mapBlockFromAdt(XR_USB_BLK_LPIS_ACTRL, "/arm-io/lpis-actrl", 0x500u) ||
        !mapBlockFromAdt(XR_USB_BLK_USB_SCTRL, "/arm-io/usb-sctrl", 0x300u) ||
        !mapBlockFromAdt(XR_USB_BLK_DWC3, "/arm-io/dwc3", 0xD000u) ||
        !mapBlockFromAdt(XR_USB_BLK_COMBOPHY_APB, "/arm-io/usb-combophy-apb", XR_USB_COMBOPHY_APB_SIZE) ||
        !mapBlockFromAdt(XR_USB_BLK_COMBOPHY_TCA, "/arm-io/usb-combophy-tca", XR_USB_TCA_TIMEOUT_REG + 4u)) {
        kprintf("[XRING_DWC3] skipped (missing USB register window in ADT)\n");
        releaseResources();
        return false;
    }

    (void)xring_gpio_probe_all();
    bool hasPtnPath = gUsb.i2c12.initFromAdt("/arm-io/i2c12", XR_USB_I2C12_PERI_CRG_BIT, "i2c12-ptn3222");

    gUsb.dmaDesc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task,
        static_cast<IOOptionBits>(kIODirectionInOut) |
        static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous) |
        static_cast<IOOptionBits>(kIOMapWriteCombineCache),
        XR_CDC_DMA_TOTAL_BYTES,
        kDmaMask64Aligned);
    if (gUsb.dmaDesc == nullptr || gUsb.dmaDesc->prepare() != kIOReturnSuccess) {
        kprintf("[XRING_DWC3] failed to allocate non-coherent DMA pool (%u B)\n", XR_CDC_DMA_TOTAL_BYTES);
        releaseResources();
        return false;
    }
    gUsb.dmaVa = static_cast<uint8_t *>(gUsb.dmaDesc->getBytesNoCopy());
    IOByteCount segLen = 0u;
    gUsb.dmaPa = gUsb.dmaDesc->getPhysicalSegment(0u, &segLen);
    if (gUsb.dmaVa == nullptr || segLen < XR_CDC_DMA_TOTAL_BYTES ||
        !xring_dwc3_validate_event_buffer(gUsb.dmaPa, XR_CDC_EVNT_BUF_BYTES)) {
        kprintf("[XRING_DWC3] invalid DMA segment pa=0x%llx len=%llu\n",
                static_cast<unsigned long long>(gUsb.dmaPa),
                static_cast<unsigned long long>(segLen));
        releaseResources();
        return false;
    }
    memset(gUsb.dmaVa, 0, XR_CDC_DMA_TOTAL_BYTES);
    cleanInvalidateDmaRange(gUsb.dmaVa, XR_CDC_DMA_TOTAL_BYTES);

    const bool wantCdc = (cdcArg != 0u) && (isQemu == 0u);

    XringDwc3Ops ops = makeKernelOps();
    XringDwc3Config cfg = {};
    cfg.evnt_buf_pa = gUsb.dmaPa + XR_CDC_OFF_EVNT_BUF;
    cfg.evnt_buf_size = XR_CDC_EVNT_BUF_BYTES;
    cfg.combophy_firmware = g_combophy_firmware;
    cfg.combophy_words = sizeof(g_combophy_firmware) / sizeof(g_combophy_firmware[0]);
    cfg.configure_ptn3222 = hasPtnPath;
    cfg.enable_acpu_irq = false;
    cfg.assert_run_stop = (!wantCdc) && (runArg != 0u);

    XringDwc3Status rc = XR_DWC3_OK;
    if (!wantCdc) {
        rc = xring_dwc3_bring_up(&ops, &cfg, &gUsb.state);
    } else {
        /*
         * Exact Android 17 (6.18.21 xring_usb + xring_usb_phy + xring-dwc3) USB Device bring-up:
         *   1. Clean reset (GPIO_154 LOW, HSS1_RST0_W1C SCTRL_APB+USB_VCC)
         *   2. Enable all 12 HSS1_CRG clocks -> deassert USBSYS_APB_N -> LPIS_ACTRL bus idle exit
         *      -> deassert SCTRL_APB_N + USB_VCC_N + USBCTRL_TPC_N
         *   3. hsphy_init: GPIO_154 HIGH -> 2ms -> PTN3222 5-reg device tune
         *      -> clear IDDQ/PWRDN -> clear PLL_CPBIAS[6:0] -> EUSB_RST_W1C=1 -> EUSB_SOFT_ENABLE=1
         *      (NOTE: do NOT force UTMI_CLK_FORCE_EN; official hsphy_enable_setting leaves it 0)
         *   4. combophy_init: USB_TYPEC_FLIP_INVERT=1 -> wait PWR_EN -> PWR_STABLE -> LANE0_PWR_PRESENT
         *      -> APB0_IF_MODE=1 -> SRAM_BOOT=0 -> COMBOPHY_RST_W1C=1 -> TCA_TIMEOUT=0xFFFFF
         *      -> wait SRAM_INIT_DONE -> load 32 KiB FW -> SRAM_EXT_LD_DONE=1
         *      -> VBUS_VALID_CC=1 (+ DEBO_BYPASS=1) -> CTRL_RST_N_W1S=1
         *   5. combophy phy_toggle_mode(USB_MODE) BEFORE touching DWC3 registers!
         *      (TCA_TCPC = 0x19: TCPC_VALID | CONN_ORIENTATION | USB_MODE)
         *   6. Stock xring-dwc3 dwc3_core_init():
         *      - DCTL.CSFTRST ONLY (NEVER pulse GCTL.CORESOFTRESET or PHYSOFTRST — pulsing
         *        PHYSOFTRST on DWC_usb31 v2.00a wipes the already-initialized eUSB2 PHY & breaks
         *        eUSB2-to-PTN3222 peripheral connect signaling!)
         *      - Apply XRING O1 quirks (GBMUCTL ACTIVE_ID_EN=0, GCTL DSBLCLKGTNG=1 + PRTCAPDIR=2,
         *        GUCTL1 HW_LPM_HLE_DIS|CAP_DIS, GUSB2PHYCFG0 PHYIF=0 USBTRDTIM=9 SUSPHY=0 ENBLSLPM=0,
         *        GUSB3PIPECTL0 SUSPHY=0)
         *      - Program GEVNT0, DCFG (HS), DEVTEN; CDC init arms EP0 and sets DCTL=(dctl & ~BIT19)|RUN_STOP.
         */
        gUsb.state.stage = 0u;
        gUsb.state.last_error = XR_DWC3_OK;

        /*
         * CRITICAL GPIO MAPPING FIX (verified against running-fdt.dts:1588,1666):
         *   bank0=0..31 (32), bank1=32..63 (32), bank2=64..80 (ONLY 17 pins!),
         *   bank3=81..112 (32), bank4=113..144 (32), bank5=145..170 -> GPIO_154 is BANK 5 BIT 9!
         *   XringGpio.cpp divides by 32 unconditionally, so passing 154 drove bank4 bit 26 (GPIO_139)
         *   and left bank5 bit 9 (GPIO_154) LOW, locking PTN3222 in Deep Standby (lc1=0x01, lnk=0x00)!
         *   Raw XringGpio index for bank5 bit 9 is (5 * 32 + 9) = 169u.
         */
        constexpr uint32_t kPtnResetGpioRaw = (5u * 32u) + 9u;
        uint32_t g154Lo = 9u, g154Hi = 9u;

        /* Step 1: Clean hardware reset pulse on PTN3222 (GPIO_154 = bank5 bit 9) & USB subsystem */
        if (hasPtnPath) {
            (void)xring_gpio_set_output(kPtnResetGpioRaw, false);
            IODelay(2000u);
            (void)xring_gpio_read_pin(kPtnResetGpioRaw, &g154Lo);
        }
        /* Enable parent SC_GT gates in HSS1_CRG_CLKDIV1 (bit12: pclk_usb_eusb_apb) & CLKDIV2 (bit13: usb_bus_early) */
        if (gUsb.sizes[XR_USB_BLK_HSS1_CRG] >= 0x50u) {
            cbMmioWrite32(&gUsb, XR_USB_BLK_HSS1_CRG, 0x0044u, (1u << 28) | (1u << 12));
            cbMmioWrite32(&gUsb, XR_USB_BLK_HSS1_CRG, 0x0048u, (1u << 29) | (1u << 13));
        }
        cbMmioWrite32(&gUsb, XR_USB_BLK_HSS1_CRG, XR_HSS1_CLKGT0_W1S, XR_HSS1_CLKGT0_USB_MASK);
        cbMmioWrite32(&gUsb, XR_USB_BLK_HSS1_CRG, XR_HSS1_CLKGT2_W1S, XR_HSS1_CLKGT2_USB_MASK);
        IODelay(100u);
        if ((cbMmioRead32(&gUsb, XR_USB_BLK_HSS1_CRG, XR_HSS1_CLKGT0_RO) & XR_HSS1_CLKGT0_SCTRL_APB_BIT) == 0u) {
            rc = XR_DWC3_ERR_CLK_GATE;
        }
        if (rc == XR_DWC3_OK) {
            /* Assert SCTRL_APB (bit 9) + USB_VCC (bit 14) briefly like plat_sys_reset */
            cbMmioWrite32(&gUsb, XR_USB_BLK_HSS1_CRG, XR_HSS1_RST0_W1C, (1u << 9) | (1u << 14));
            IODelay(200u);
            /* Deassert USBSYS_APB_N (bits 10..13) */
            cbMmioWrite32(&gUsb, XR_USB_BLK_HSS1_CRG, XR_HSS1_RST0_W1S, 0x00003C00u);
            IODelay(50u);
            gUsb.state.stage = 1u;

            /* Step 2: LPIS_ACTRL HSS1 USB bus idle exit */
            uint32_t idle = cbMmioRead32(&gUsb, XR_USB_BLK_LPIS_ACTRL, XR_LPIS_HSS1_BUS_PDOM_IDLE);
            if ((idle & XR_LPIS_USB_IDLE_STATUS_MASK) != 0u) {
                cbMmioWrite32(&gUsb, XR_USB_BLK_LPIS_ACTRL, XR_LPIS_HSS1_BUS_PDOM_REQ, XR_LPIS_USB_IDLEREQ_BMBW);
                bool exited = false;
                for (uint32_t i = 0u; i < 1000u; ++i) {
                    idle = cbMmioRead32(&gUsb, XR_USB_BLK_LPIS_ACTRL, XR_LPIS_HSS1_BUS_PDOM_IDLE);
                    if ((idle & XR_LPIS_USB_IDLE_STATUS_MASK) == 0u) {
                        exited = true;
                        break;
                    }
                    IODelay(10u);
                }
                if (!exited) {
                    rc = XR_DWC3_ERR_BUS_IDLE_TIMEOUT;
                }
            }
        }
        if (rc == XR_DWC3_OK) {
            gUsb.state.stage = 2u;
            /* Release all HSS1 USB resets (SCTRL_APB, USBSYS_APB, USB_VCC, USBCTRL_TPC) */
            cbMmioWrite32(&gUsb, XR_USB_BLK_HSS1_CRG, XR_HSS1_RST0_W1S, XR_HSS1_RST0_USB_MASK);
            IODelay(200u);
            uint32_t rst0 = cbMmioRead32(&gUsb, XR_USB_BLK_HSS1_CRG, XR_HSS1_RST0_RO);
            if ((rst0 & XR_HSS1_RST0_USB_MASK) != XR_HSS1_RST0_USB_MASK) {
                rc = XR_DWC3_ERR_RST_GATE;
            }
        }
        if (rc == XR_DWC3_OK) {
            gUsb.state.stage = 3u;
            /* Step 3: PTN3222 release (real GPIO_154 = bank5 bit 9 HIGH) + ID verify + wake + 5-reg device tune */
            if (hasPtnPath) {
                if (!xring_gpio_set_output(kPtnResetGpioRaw, true)) {
                    rc = XR_DWC3_ERR_PTN_GPIO;
                } else {
                    IODelay(5000u);
                    (void)xring_gpio_read_pin(kPtnResetGpioRaw, &g154Hi);
                    uint8_t rev = 0u, cid0 = 0u, cid1 = 0u, cid2 = 0u, lc1Pre = 0xFFu, lc1Post = 0xFFu;
                    if (!cbI2cRead8(&gUsb, XR_USB_PTN3222_ADDR7, XR_PTN_REG_REVISION_ID, &rev) ||
                        !cbI2cRead8(&gUsb, XR_USB_PTN3222_ADDR7, XR_PTN_REG_CHIP_ID_0, &cid0) ||
                        !cbI2cRead8(&gUsb, XR_USB_PTN3222_ADDR7, XR_PTN_REG_CHIP_ID_1, &cid1) ||
                        !cbI2cRead8(&gUsb, XR_USB_PTN3222_ADDR7, XR_PTN_REG_CHIP_ID_2, &cid2)) {
                        rc = XR_DWC3_ERR_PTN_I2C;
                    } else {
                        uint32_t chip_id = ((uint32_t)cid2 << 16u) | ((uint32_t)cid1 << 8u) | (uint32_t)cid0;
                        gUsb.state.ptn_rev_id = rev;
                        gUsb.state.ptn_chip_id = chip_id;
                        if (chip_id != XR_PTN3222_EXPECTED_CHIP_ID) {
                            rc = XR_DWC3_ERR_PTN_ID;
                        } else {
                            (void)cbI2cRead8(&gUsb, XR_USB_PTN3222_ADDR7, XR_PTN_REG_LINK_CONTROL1, &lc1Pre);
                            if (lc1Pre != 0x00u) {
                                /* Wake from Deep Standby (0x01) -> Soft Reset + Auto-Negotiation (0x00) */
                                (void)cbI2cWrite8(&gUsb, XR_USB_PTN3222_ADDR7, XR_PTN_REG_RESET_CONTROL, 0x01u);
                                IODelay(2000u);
                                (void)cbI2cWrite8(&gUsb, XR_USB_PTN3222_ADDR7, XR_PTN_REG_LINK_CONTROL1, 0x00u);
                                IODelay(500u);
                            }
                            for (uint32_t i = 0u; i < XR_PTN3222_DEVICE_TUNE_COUNT; ++i) {
                                if (!cbI2cWrite8(&gUsb, XR_USB_PTN3222_ADDR7,
                                                 kXringPtn3222DeviceTune[i].reg,
                                                 kXringPtn3222DeviceTune[i].val)) {
                                    rc = XR_DWC3_ERR_PTN_I2C;
                                    break;
                                }
                            }
                            (void)cbI2cRead8(&gUsb, XR_USB_PTN3222_ADDR7, XR_PTN_REG_LINK_CONTROL1, &lc1Post);
                            kprintf("[XRING_DWC3_PTN] g154=(lo=%u,hi=%u) lc1=(0x%02x->0x%02x)\n",
                                    g154Lo, g154Hi, lc1Pre, lc1Post);
                        }
                    }
                }
            }
        }
        if (rc == XR_DWC3_OK) {
            gUsb.state.stage = 4u;
            uint32_t ver = cbMmioRead32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_VERSION);
            gUsb.state.sctrl_version = ver;
            if (ver == 0u || ver == 0xFFFFFFFFu) {
                rc = XR_DWC3_ERR_SCTRL_DEAD;
            }
        }
        if (rc == XR_DWC3_OK) {
            /* hsphy_enable_setting (exact match to xring_usb_phy.ko) */
            uint32_t reg = cbMmioRead32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_TEST_IDDQ);
            cbMmioWrite32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_TEST_IDDQ, reg & ~1u);
            reg = cbMmioRead32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_PHY_TEST_MODE);
            cbMmioWrite32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_PHY_TEST_MODE, reg & ~XR_USBS_PHY_TEST_PWRDN_BIT);

            reg = cbMmioRead32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_PHY_PLL_CPBIAS);
            cbMmioWrite32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_PHY_PLL_CPBIAS, reg & ~XR_USBS_PLL_CPBIAS_MASK);
            cbMmioWrite32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_EUSB_RST_W1C, 1u);
            reg = cbMmioRead32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_EUSB_SOFT_ENABLE);
            cbMmioWrite32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_EUSB_SOFT_ENABLE, reg | 1u);
            IODelay(100u);

            /* Step 4: combophy_init (exact match to xr-usb-combophy.c:873-897) */
            reg = cbMmioRead32(&gUsb, XR_USB_BLK_USB_SCTRL, 0x02B4u); /* USB_TYPEC_FLIP_INVERT */
            cbMmioWrite32(&gUsb, XR_USB_BLK_USB_SCTRL, 0x02B4u, reg | 1u);

            rc = xring_dwc3_start_combophy(&ops, &cfg);
        }
        if (rc == XR_DWC3_OK) {
            /*
             * ASIC VBUS valid (exact match to xr-usb-reset-plat.h:55 & xr-usb-combophy.c:810):
             *   Do NOT clear BIT(0) (USB_VBUS_VALID_SEL) like FPGA code did! Set BIT(1) (CC)
             *   preserving POR SEL, then verify UTMISRP_BVALID (0x00A4 bit 5) and try SEL=1 if 0.
             */
            uint32_t debo = cbMmioRead32(&gUsb, XR_USB_BLK_USB_SCTRL, 0x0008u);
            cbMmioWrite32(&gUsb, XR_USB_BLK_USB_SCTRL, 0x0008u, debo | 1u);
            uint32_t vbusPor = cbMmioRead32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_VBUS_VALID_CC_SEL);
            cbMmioWrite32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_VBUS_VALID_CC_SEL, vbusPor | XR_USBS_VBUS_CC_BIT);
            IODelay(100u);
            uint32_t bvalPor = cbMmioRead32(&gUsb, XR_USB_BLK_USB_SCTRL, 0x00A4u);
            uint32_t bvalSel1 = bvalPor;
            if ((bvalPor & (1u << 5)) == 0u) {
                cbMmioWrite32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_VBUS_VALID_CC_SEL,
                              vbusPor | XR_USBS_VBUS_SEL_BIT | XR_USBS_VBUS_CC_BIT);
                IODelay(100u);
                bvalSel1 = cbMmioRead32(&gUsb, XR_USB_BLK_USB_SCTRL, 0x00A4u);
                if ((bvalSel1 & (1u << 5)) == 0u) {
                    /* Restore stock ASIC value (POR | CC) if SEL=1 didn't assert BVALID either */
                    cbMmioWrite32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_VBUS_VALID_CC_SEL,
                                  vbusPor | XR_USBS_VBUS_CC_BIT);
                }
            }
            kprintf("[XRING_DWC3_VBUS] por=0x%x final=0x%x bval_por=0x%x bval_sel1=0x%x\n",
                    vbusPor, cbMmioRead32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_VBUS_VALID_CC_SEL),
                    bvalPor, bvalSel1);

            /* Mask both ADSP and ACPU IRQs (polled CDC mode) */
            uint32_t reg = cbMmioRead32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_INTR_MASK);
            cbMmioWrite32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_INTR_MASK,
                          reg | XR_USBS_INTR_ADSP_MASK_BIT | XR_USBS_INTR_ACPU_MASK_BIT);

            cbMmioWrite32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_CTRL_RST_N_W1S, 1u);
            IODelay(1000u);
            if ((cbMmioRead32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_CTRL_RST_N_RO) & 1u) == 0u) {
                rc = XR_DWC3_ERR_CTRL_RST;
            }
        }
        if (rc == XR_DWC3_OK) {
            gUsb.state.sctrl_debug = cbMmioRead32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_DEBUG_STATUS);
            gUsb.state.sctrl_pclk_ready = cbMmioRead32(&gUsb, XR_USB_BLK_USB_SCTRL, XR_USBS_PIPE_MX_PCLK_READY);
            gUsb.state.stage = 5u;

            /* Step 5: ComboPHY TCA phy_toggle_mode(USB_MODE) BEFORE touching DWC3! */
            const uint32_t kUpcsPhyStatus = (1u << 8) | (1u << 24);
            bool phyInitDone = false;
            for (uint32_t i = 0u; i < 30u; ++i) {
                if ((cbMmioRead32(&gUsb, XR_USB_BLK_COMBOPHY_TCA, 0x50u) & kUpcsPhyStatus) != kUpcsPhyStatus) {
                    phyInitDone = true;
                    break;
                }
                IODelay(1000u);
            }
            uint32_t tcaEn = cbMmioRead32(&gUsb, XR_USB_BLK_COMBOPHY_TCA, 0x04u);
            cbMmioWrite32(&gUsb, XR_USB_BLK_COMBOPHY_TCA, 0x04u, tcaEn | 0x3u);
            uint32_t tcaNcSts = 0u;
            for (uint32_t i = 0u; i < 200u; ++i) {
                tcaNcSts = cbMmioRead32(&gUsb, XR_USB_BLK_COMBOPHY_TCA, 0x08u);
                if ((tcaNcSts & 0x3u) != 0u) break;
                IODelay(1000u);
            }
            if ((tcaNcSts & 0x3u) != 0u) {
                cbMmioWrite32(&gUsb, XR_USB_BLK_COMBOPHY_TCA, 0x08u, tcaNcSts & 0x3u);
            }
            uint32_t dbg2 = cbMmioRead32(&gUsb, XR_USB_BLK_COMBOPHY_TCA, 0x30u);
            cbMmioWrite32(&gUsb, XR_USB_BLK_COMBOPHY_TCA, 0x30u, dbg2 | (1u << 18) | (1u << 2));
            /* Match xr-usb-combophy.c:668: is_invert_set -> BIT(3) | USB_MODE(1) | TCPC_VALID(BIT4) = 0x19 */
            uint32_t tcpc = cbMmioRead32(&gUsb, XR_USB_BLK_COMBOPHY_TCA, 0x14u);
            tcpc = (tcpc & ~0x1Fu) | (1u << 3) | (1u << 0) | (1u << 4);
            cbMmioWrite32(&gUsb, XR_USB_BLK_COMBOPHY_TCA, 0x14u, tcpc);
            uint32_t tcaUsbSts = 0u;
            for (uint32_t i = 0u; i < 200u; ++i) {
                tcaUsbSts = cbMmioRead32(&gUsb, XR_USB_BLK_COMBOPHY_TCA, 0x08u);
                if ((tcaUsbSts & 0x3u) != 0u) break;
                IODelay(1000u);
            }
            if ((tcaUsbSts & 0x3u) != 0u) {
                cbMmioWrite32(&gUsb, XR_USB_BLK_COMBOPHY_TCA, 0x08u, tcaUsbSts & 0x3u);
            }
            kprintf("[XRING_DWC3_TCA] phy_init=%u nc=0x%x usb=0x%x tcpc=0x%x\n",
                    phyInitDone ? 1u : 0u, tcaNcSts, tcaUsbSts,
                    cbMmioRead32(&gUsb, XR_USB_BLK_COMBOPHY_TCA, 0x14u));

            /* Step 6: Stock xring-dwc3 dwc3_core_init() (DCTL.CSFTRST ONLY — NO PHYSOFTRST!) */
            uint32_t ver_num = cdcRd32(&gUsb, XR_DWC3_USB31_VER_NUMBER);
            uint32_t ver_type = cdcRd32(&gUsb, XR_DWC3_USB31_VER_TYPE);
            gUsb.state.dwc3_ver_number = ver_num;
            gUsb.state.dwc3_ver_type = ver_type;
            if (ver_num != XR_DWC3_EXPECTED_VER_NUMBER || ver_type != XR_DWC3_EXPECTED_VER_TYPE) {
                rc = XR_DWC3_ERR_DWC3_ID;
            }
        }
        if (rc == XR_DWC3_OK) {
            gUsb.state.dwc3_gsnpsid = cdcRd32(&gUsb, XR_DWC3_GSNPSID);
            gUsb.state.dwc3_hwparams0 = cdcRd32(&gUsb, XR_DWC3_GHWPARAMS0);
            gUsb.state.dwc3_hwparams3 = cdcRd32(&gUsb, XR_DWC3_GHWPARAMS3);
            gUsb.state.dwc3_num_eps = xring_dwc3_decode_num_eps(gUsb.state.dwc3_hwparams3);
            gUsb.state.stage = 6u;

            /* Exact stock dwc3_core_soft_reset(): clear RUN_STOP + ULSTCHNGREQ[8:5], assert CSFTRST */
            uint32_t dctl = cdcRd32(&gUsb, XR_DWC3_DCTL);
            dctl &= ~(XR_DWC3_DCTL_RUN_STOP | (0xFu << 5));
            dctl |= XR_DWC3_DCTL_CSFTRST;
            cdcWr32(&gUsb, XR_DWC3_DCTL, dctl);
            bool resetDone = false;
            for (uint32_t i = 0u; i < 200u; ++i) {
                dctl = cdcRd32(&gUsb, XR_DWC3_DCTL);
                if ((dctl & XR_DWC3_DCTL_CSFTRST) == 0u) {
                    resetDone = true;
                    break;
                }
                IODelay(1000u);
            }
            gUsb.state.dwc3_dctl = dctl;
            if (!resetDone) {
                rc = XR_DWC3_ERR_CSFTRST_TIMEOUT;
            }
        }
        if (rc == XR_DWC3_OK) {
            gUsb.state.stage = 7u;
            /* Mandatory XRING O1 DWC3 quirks (xr-usb-hsphy.c:287-308 + dwc3_core_init) */
            uint32_t reg = cdcRd32(&gUsb, XR_DWC3_GBMUCTL);
            cdcWr32(&gUsb, XR_DWC3_GBMUCTL, reg & ~XR_DWC3_GBMUCTL_ACTIVE_ID_EN);

            reg = cdcRd32(&gUsb, XR_DWC3_GCTL);
            reg |= XR_DWC3_GCTL_DSBLCLKGTNG;
            reg = (reg & ~XR_DWC3_GCTL_PRTCAPDIR_MASK) | (XR_DWC3_GCTL_PRTCAP_DEVICE << XR_DWC3_GCTL_PRTCAPDIR_SHIFT);
            cdcWr32(&gUsb, XR_DWC3_GCTL, reg);

            reg = cdcRd32(&gUsb, XR_DWC3_GUCTL1);
            reg |= (XR_DWC3_GUCTL1_HW_LPM_HLE_DIS | XR_DWC3_GUCTL1_HW_LPM_CAP_DIS);
            cdcWr32(&gUsb, XR_DWC3_GUCTL1, reg);

            /* 8-bit UTMI turnaround time (phy_type="utmi": PHYIF=0, USBTRDTIM=9, SUSPHY=0, ENBLSLPM=0) */
            uint32_t u2 = cdcRd32(&gUsb, XR_DWC3_GUSB2PHYCFG0);
            u2 &= ~((1u << 3) | (0xFu << 10) | XR_DWC3_GUSB2PHYCFG_SUSPHY | XR_DWC3_GUSB2PHYCFG_ENBLSLPM);
            u2 |= (9u << 10);
            cdcWr32(&gUsb, XR_DWC3_GUSB2PHYCFG0, u2);

            uint32_t u3 = cdcRd32(&gUsb, XR_DWC3_GUSB3PIPECTL0);
            u3 &= ~XR_DWC3_GUSB3PIPECTL_SUSPHY;
            cdcWr32(&gUsb, XR_DWC3_GUSB3PIPECTL0, u3);

            gUsb.state.dwc3_gctl = cdcRd32(&gUsb, XR_DWC3_GCTL);
            gUsb.state.dwc3_gusb2phycfg0 = cdcRd32(&gUsb, XR_DWC3_GUSB2PHYCFG0);
            gUsb.state.dwc3_gusb3pipectl0 = cdcRd32(&gUsb, XR_DWC3_GUSB3PIPECTL0);

            /* Event Buffer 0 */
            cdcWr32(&gUsb, XR_DWC3_GEVNTADRLO0, static_cast<uint32_t>(cfg.evnt_buf_pa & 0xFFFFFFFFULL));
            cdcWr32(&gUsb, XR_DWC3_GEVNTADRHI0, static_cast<uint32_t>(cfg.evnt_buf_pa >> 32u));
            cdcWr32(&gUsb, XR_DWC3_GEVNTSIZ0, (cfg.evnt_buf_size & XR_DWC3_GEVNTSIZ_SIZE_MASK) | XR_DWC3_GEVNTSIZ_INTMASK);
            cdcWr32(&gUsb, XR_DWC3_GEVNTCOUNT0, 0u);

            /* DCFG: USB 2.0 High-Speed (0), Device Address = 0, IntrNum = 0 */
            uint32_t dcfg = cdcRd32(&gUsb, XR_DWC3_DCFG);
            dcfg &= ~(XR_DWC3_DCFG_DEVSPD_MASK | XR_DWC3_DCFG_DEVADDR_MASK | (0x1Fu << 12));
            dcfg |= XR_DWC3_DCFG_DEVSPD_HS;
            cdcWr32(&gUsb, XR_DWC3_DCFG, dcfg);
            cdcWr32(&gUsb, XR_DWC3_DEVTEN, XR_DWC3_DEVTEN_BASIC_MASK);

            gUsb.state.dwc3_dsts = cdcRd32(&gUsb, XR_DWC3_DSTS);
            gUsb.state.stage = 9u;
        }
        gUsb.state.last_error = rc;
    }
    publishStats();

    if (rc != XR_DWC3_OK) {
        kprintf("[XRING_DWC3] bring-up failed stage=%u err=%d sctrl=0x%08x ver=0x%08x ptn=0x%06x\n",
                gUsb.state.stage, static_cast<int>(rc), gUsb.state.sctrl_version,
                gUsb.state.dwc3_ver_number, gUsb.state.ptn_chip_id);
        return false;
    }

    gUsb.ready = true;
    kprintf("[XRING_DWC3] ready stage=%u ver=0x%08x/%08x gsnpsid=0x%08x eps=%u ptn=0x%06x(rev=0x%02x) evnt=0x%llx dsts=0x%08x run=%u cdc=%u\n",
            gUsb.state.stage, gUsb.state.dwc3_ver_number, gUsb.state.dwc3_ver_type,
            gUsb.state.dwc3_gsnpsid, gUsb.state.dwc3_num_eps, gUsb.state.ptn_chip_id,
            gUsb.state.ptn_rev_id, static_cast<unsigned long long>(gUsb.dmaPa),
            gUsb.state.dwc3_dsts, runArg != 0u ? 1u : 0u, wantCdc ? 1u : 0u);

    if (wantCdc) {
        XringDwc3CdcOps cdcOps = {};
        cdcOps.ctx = &gUsb;
        cdcOps.dwc3_rd32 = cdcRd32;
        cdcOps.dwc3_wr32 = cdcWr32;
        cdcOps.delay_us = cbDelayUs;
        cdcOps.dma_clean_inv = cdcDmaFlush;
        cdcOps.on_rx_data = cdcOnRx;
        cdcOps.on_state_change = cdcOnState;
        if (xring_dwc3_cdc_init(&gUsb.cdc, &cdcOps, gUsb.dmaVa, gUsb.dmaPa)) {
            thread_t thr = nullptr;
            if (kernel_thread_start(cdcPollThread, &gUsb, &thr) == KERN_SUCCESS) {
                thread_deallocate(thr);
                gUsb.cdcActive = true;
                kprintf("[XRING_DWC3_CDC] ACTIVE USB2-HS CDC-ACM serial (VID=1209 PID=564C) ring=%uB\n",
                        violin_usblog_cap);
            } else {
                kprintf("[XRING_DWC3_CDC] FAIL: kernel_thread_start\n");
            }
        } else {
            kprintf("[XRING_DWC3_CDC] FAIL: xring_dwc3_cdc_init err=%u\n", gUsb.cdc.cmd_errors);
        }
    }
    return true;
}

extern "C" bool xring_dwc3_quiesce_device(void)
{
    if (!gUsb.ready) {
        return false;
    }
    if (gUsb.cdcActive) {
        __atomic_store_n(&gUsb.stopThread, 1u, __ATOMIC_RELEASE);
        for (uint32_t i = 0u; i < 100u && __atomic_load_n(&gUsb.threadExited, __ATOMIC_ACQUIRE) == 0u; ++i) {
            IOSleep(2u);
        }
        gUsb.cdcActive = false;
    }
    XringDwc3Ops ops = makeKernelOps();
    XringDwc3Status rc = xring_dwc3_quiesce(&ops, &gUsb.state);
    publishStats();
    if (rc != XR_DWC3_OK) {
        kprintf("[XRING_DWC3] quiesce failed err=%d dsts=0x%08x\n",
                static_cast<int>(rc), gUsb.state.dwc3_dsts);
        return false;
    }
    kprintf("[XRING_DWC3] quiesced cleanly dsts=0x%08x cdc_tx=%u cdc_rx=%u\n",
            gUsb.state.dwc3_dsts, gUsb.cdc.tx_bytes, gUsb.cdc.rx_bytes);
    return true;
}

extern "C" uint64_t xring_dwc3_event_buffer_pa(void)
{
    return gUsb.ready ? gUsb.dmaPa : 0ULL;
}

extern "C" uint32_t xring_dwc3_event_buffer_size(void)
{
    return gUsb.ready ? XR_CDC_EVNT_BUF_BYTES : 0u;
}
