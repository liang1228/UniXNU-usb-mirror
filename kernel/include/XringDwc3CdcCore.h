// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * XringDwc3CdcCore.h — Pure C11 Polled Synopsys DWC_usb31 v2.00a USB2-HS CDC-ACM Gadget Engine
 *
 * Designed for non-coherent XRING O1 USB (no SMMU, no dma-coherent) with explicit cache
 * maintenance hooks and zero GIC IRQ dependencies. Exposes a standard USB 2.0 High-Speed
 * CDC-ACM virtual COM port (Windows built-in usbser.sys, zero custom host driver) for:
 *   - Real-time kernel kprintf/PE_putc log streaming over Bulk IN (EP2 IN, phys EP5)
 *   - Interactive control commands over Bulk OUT (EP2 OUT, phys EP4):
 *       ping, status, replay, help, reboot.fastboot, reboot.android
 *
 * All register offsets, DEPCMD opcodes, DEPCFG bitfields, TRB flags, and Event Buffer words
 * match references/violin-v-oss/platform/O1/DWC_usb31_header.h and Linux drivers/usb/dwc3/.
 */
#ifndef XRING_DWC3_CDC_CORE_H
#define XRING_DWC3_CDC_CORE_H

#include "XringDwc3Regs.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

static inline int xr_usb_wifi_hex_digit(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static inline bool xr_usb_wifi_parse_open_target(const char *args, uint8_t bssid[6])
{
    const size_t len = strlen(args);
    if (len < 19u || len > 50u || args[17] != ' ') return false;
    uint8_t nonzero = 0u;
    for (size_t i = 0u; i < 6u; ++i) {
        const size_t offset = 3u * i;
        const int high = xr_usb_wifi_hex_digit(args[offset]);
        const int low = xr_usb_wifi_hex_digit(args[offset + 1u]);
        if (high < 0 || low < 0 || (i < 5u && args[offset + 2u] != ':')) return false;
        bssid[i] = (uint8_t)(16 * high + low);
        nonzero |= bssid[i];
    }
    return nonzero != 0u && (bssid[0] & 1u) == 0u;
}

/* ---- DWC3 Global TX / Bus Diagnostic Registers (DWC_usb31_header.h) ---- */
#ifndef XR_DWC3_GSBUSCFG0
#define XR_DWC3_GSBUSCFG0               0xC100u
#endif
#ifndef XR_DWC3_GTXTHRCFG
#define XR_DWC3_GTXTHRCFG               0xC108u
#endif
#ifndef XR_DWC3_GUCTL
#define XR_DWC3_GUCTL                   0xC12Cu
#endif
#ifndef XR_DWC3_GTXFIFOSIZ2
#define XR_DWC3_GTXFIFOSIZ2             0xC308u
#endif

/* ---- DWC3 Device Endpoint Command Registers (base + 0xC800 + phys_ep * 0x10) ---- */
#define XR_DWC3_DEPCMDPAR2(ep)          (0xC800u + ((uint32_t)(ep) * 0x10u))
#define XR_DWC3_DEPCMDPAR1(ep)          (0xC804u + ((uint32_t)(ep) * 0x10u))
#define XR_DWC3_DEPCMDPAR0(ep)          (0xC808u + ((uint32_t)(ep) * 0x10u))
#define XR_DWC3_DEPCMD(ep)              (0xC80Cu + ((uint32_t)(ep) * 0x10u))

/* DEPCMD opcodes & flags */
#define XR_DWC3_DEPCMD_SETEPCONFIG      0x01u
#define XR_DWC3_DEPCMD_SETTRANSFRES     0x02u
#define XR_DWC3_DEPCMD_SETSTALL         0x04u
#define XR_DWC3_DEPCMD_CLEARSTALL       0x05u
#define XR_DWC3_DEPCMD_STARTTRANSFER    0x06u
#define XR_DWC3_DEPCMD_UPDATETRANSFER   0x07u
#define XR_DWC3_DEPCMD_ENDTRANSFER      0x08u
#define XR_DWC3_DEPCMD_DEPSTARTCFG      0x09u

#define XR_DWC3_DEPCMD_CMDIOC           (1u << 8)
#define XR_DWC3_DEPCMD_CMDACT           (1u << 10)
#define XR_DWC3_DEPCMD_HIPRI_FORCERM    (1u << 11)
#define XR_DWC3_DEPCMD_PARAM(x)         (((uint32_t)(x) & 0xFFFFu) << 16)
#define XR_DWC3_DEPCMD_GET_RSC_IDX(x)   (((x) >> 16) & 0x7Fu)
#define XR_DWC3_DEPCMD_STATUS(x)        (((x) >> 12) & 0x0Fu)

/* DEPCFG parameter 0 */
#define XR_DWC3_DEPCFG_EP_TYPE(n)       (((uint32_t)(n) & 0x3u) << 1)
#define XR_DWC3_DEPCFG_MPS(n)           (((uint32_t)(n) & 0x7FFu) << 3)
#define XR_DWC3_DEPCFG_FIFO_NUM(n)      (((uint32_t)(n) & 0x1Fu) << 17)
#define XR_DWC3_DEPCFG_BURST_SIZE(n)    (((uint32_t)(n) & 0xFu) << 22)
#define XR_DWC3_DEPCFG_ACTION_INIT      (0u << 30)
#define XR_DWC3_DEPCFG_ACTION_MODIFY    (2u << 30)

/* DEPCFG parameter 1 */
#define XR_DWC3_DEPCFG_INT_NUM(n)       ((uint32_t)(n) & 0x1Fu)
#define XR_DWC3_DEPCFG_XFER_CMPL_EN     (1u << 8)
#define XR_DWC3_DEPCFG_XFER_INPROG_EN   (1u << 9)
#define XR_DWC3_DEPCFG_XFER_NRDY_EN     (1u << 10)
#define XR_DWC3_DEPCFG_BINTERVAL_M1(n)  (((uint32_t)(n) & 0xFFu) << 16)
#define XR_DWC3_DEPCFG_EP_NUMBER(n)     (((uint32_t)(n) & 0x1Fu) << 25)

#define XR_DWC3_EPTYPE_CONTROL          0u
#define XR_DWC3_EPTYPE_ISOC             1u
#define XR_DWC3_EPTYPE_BULK             2u
#define XR_DWC3_EPTYPE_INTR             3u

/* TRB fields */
#define XR_DWC3_TRB_SIZE_MASK           0x00FFFFFFu
#define XR_DWC3_TRB_CTRL_HWO            (1u << 0)
#define XR_DWC3_TRB_CTRL_LST            (1u << 1)
#define XR_DWC3_TRB_CTRL_ISP_IMI        (1u << 10)
#define XR_DWC3_TRB_CTRL_IOC            (1u << 11)
#define XR_DWC3_TRBCTL(n)               (((uint32_t)(n) & 0x3Fu) << 4)
#define XR_DWC3_TRBCTL_NORMAL           XR_DWC3_TRBCTL(1u)
#define XR_DWC3_TRBCTL_CONTROL_SETUP    XR_DWC3_TRBCTL(2u)
#define XR_DWC3_TRBCTL_CONTROL_STATUS2  XR_DWC3_TRBCTL(3u)
#define XR_DWC3_TRBCTL_CONTROL_STATUS3  XR_DWC3_TRBCTL(4u)
#define XR_DWC3_TRBCTL_CONTROL_DATA     XR_DWC3_TRBCTL(5u)

/* Event Buffer words */
#define XR_DWC3_EVT_IS_DEVSPEC          (1u << 0)
#define XR_DWC3_DEVT_TYPE(e)            (((e) >> 1) & 0x7Fu)
#define XR_DWC3_DEVT_EVENT(e)           (((e) >> 8) & 0x0Fu)
#define XR_DWC3_DEVT_DISCONNECT         0u
#define XR_DWC3_DEVT_USBRESET           1u
#define XR_DWC3_DEVT_CONNECTDONE        2u
#define XR_DWC3_DEVT_LINKSTCHG          3u
#define XR_DWC3_DEVT_WAKEUP             4u
#define XR_DWC3_DEVT_SUSPEND            6u

#define XR_DWC3_DEPEVT_EPNUM(e)         (((e) >> 1) & 0x1Fu)
#define XR_DWC3_DEPEVT_EVENT(e)         (((e) >> 6) & 0x0Fu)
#define XR_DWC3_DEPEVT_STATUS(e)        (((e) >> 12) & 0x0Fu)
/* Linux drivers/usb/dwc3/core.h DEPEVT_STATUS_* bit definitions (EventStatus[15:12]) */
#define XR_DWC3_DEPEVT_STATUS_BUSERR    (1u << 0)
#define XR_DWC3_DEPEVT_STATUS_SHORT     (1u << 1)
#define XR_DWC3_DEPEVT_STATUS_IOC       (1u << 2)
#define XR_DWC3_DEPEVT_STATUS_LST       (1u << 3)
#define XR_DWC3_DEPEVT_XFERCOMPLETE     1u
#define XR_DWC3_DEPEVT_XFERINPROGRESS   2u
#define XR_DWC3_DEPEVT_XFERNOTREADY     3u
#define XR_DWC3_DEPEVT_EPCMDCMPLT       7u
#define XR_DWC3_DEPEVT_CTRL_DATA        1u
#define XR_DWC3_DEPEVT_CTRL_STATUS      2u

#define XR_DWC3_DSTS_CONNECTSPD_MASK    0x7u
#define XR_DWC3_DSTS_SPEED_HS           0u
#define XR_DWC3_DSTS_SPEED_FS           1u

/* Physical endpoint numbers for CDC-ACM */
#define XR_CDC_PEP_EP0_OUT              0u
#define XR_CDC_PEP_EP0_IN               1u
#define XR_CDC_PEP_INTR_IN              3u /* USB EP1 IN  (0x81), TxFIFO 1 */
#define XR_CDC_PEP_BULK_OUT             4u /* USB EP2 OUT (0x02), RxFIFO 0 */
#define XR_CDC_PEP_BULK_IN              5u /* USB EP2 IN  (0x82), TxFIFO 2 */

/* DMA Pool Layout inside a single 32 KiB physically contiguous WC buffer (64B-aligned slots):
 *   0x0000..0x0FFF : Event Buffer 0 (4096 B)
 *   0x1000..0x10FF : TRBs (64 B each so zero cache-line sharing!):
 *                      +0x00: EP0 Setup/Out TRB
 *                      +0x40: EP0 In TRB
 *                      +0x80: Bulk IN TRB
 *                      +0xC0: Bulk OUT TRB
 *   0x1100..0x113F : EP0 Setup Packet buffer (64 B)
 *   0x1200..0x13FF : EP0 Data buffer (512 B)
 *   0x1400..0x1BFF : Bulk OUT RX buffer (2048 B)
 *   0x2000..0x3FFF : Bulk IN TX buffer (8192 B; callers keep TRBs <= 4604 B so 2 back-to-back TRBs stay < 12 KiB usbser.sys watermark)
 */
#define XR_CDC_DMA_TOTAL_BYTES          32768u
#define XR_CDC_OFF_EVNT_BUF             0x0000u
#define XR_CDC_EVNT_BUF_BYTES           4096u
#define XR_CDC_OFF_TRB_EP0_OUT          0x1000u
#define XR_CDC_OFF_TRB_EP0_IN           0x1040u
#define XR_CDC_OFF_TRB_BULK_IN          0x1080u
#define XR_CDC_OFF_TRB_BULK_OUT         0x10C0u
#define XR_CDC_OFF_SETUP_BUF            0x1100u
#define XR_CDC_OFF_EP0_DATA             0x1200u
#define XR_CDC_EP0_DATA_MAX             512u
#define XR_CDC_OFF_BULK_OUT_BUF         0x1400u
#define XR_CDC_BULK_OUT_MAX             2048u
#define XR_CDC_OFF_BULK_IN_BUF          0x2000u
#define XR_CDC_BULK_IN_MAX              8192u

typedef struct {
    uint32_t bpl;
    uint32_t bph;
    uint32_t size;
    uint32_t ctrl;
} XringDwc3Trb;

typedef enum {
    XR_EP0_IDLE = 0,
    XR_EP0_SETUP_PHASE,
    XR_EP0_DATA_IN,
    XR_EP0_DATA_OUT,
    XR_EP0_STATUS_IN,
    XR_EP0_STATUS_OUT,
} XringEp0Phase;

typedef struct {
    void *ctx;
    uint32_t (*dwc3_rd32)(void *ctx, uint32_t off);
    void (*dwc3_wr32)(void *ctx, uint32_t off, uint32_t val);
    void (*delay_us)(void *ctx, uint32_t us);
    void (*dma_clean_inv)(void *ctx, uint32_t dma_off, uint32_t len);
    void (*on_rx_data)(void *ctx, const uint8_t *data, uint32_t len);
    void (*on_state_change)(void *ctx, bool configured, bool dtr, uint32_t speed);
} XringDwc3CdcOps;

typedef struct {
    XringDwc3CdcOps ops;
    uint8_t *dma_va;
    uint64_t dma_pa;
    uint32_t evnt_pos;

    XringEp0Phase ep0_phase;
    bool ep0_three_stage;
    bool ep0_expect_set_line_coding;
    bool ep0_status_armed;
    uint16_t ep0_mps;
    uint16_t bulk_mps;
    uint8_t dev_addr;
    uint8_t config_val;
    bool configured;
    bool dtr;
    bool rts;
    uint32_t connect_speed;

    uint8_t ep0_out_rsc;
    uint8_t ep0_in_rsc;
    uint8_t bulk_in_rsc;
    uint8_t bulk_out_rsc;
    bool bulk_in_busy;
    bool bulk_out_busy;
    bool bulk_out_paused;
    bool bulk_out_large;
    uint32_t bulk_in_pending_len;
    uint32_t bulk_out_pending_len;

    uint8_t line_coding[7]; /* 115200 8N1 default */

    /* Telemetry counters */
    uint32_t resets;
    uint32_t connect_dones;
    uint32_t disconnects;
    uint32_t setups;
    uint32_t tx_packets;
    uint32_t tx_bytes;
    uint32_t rx_packets;
    uint32_t rx_bytes;
    uint32_t cmd_errors;
    uint32_t tx_short_completions;
    uint32_t tx_evt_errors;
} XringDwc3Cdc;

/* ---- Standard USB 2.0 + CDC-ACM Descriptors (with IAD for Windows 10/11 usbser.inf) ---- */
static const uint8_t kXringCdcDevDesc[18] = {
    18u, 0x01u,             /* bLength, DEVICE */
    0x00u, 0x02u,           /* bcdUSB 2.00 */
    0xEFu, 0x02u, 0x01u,    /* bDeviceClass=Misc(0xEF), SubClass=Common(2), Protocol=IAD(1) */
    64u,                    /* bMaxPacketSize0 */
    0x09u, 0x12u,           /* idVendor  = 0x1209 (pid.codes) */
    0x4Cu, 0x56u,           /* idProduct = 0x564C ("VL" Violin Live Serial) */
    0x00u, 0x01u,           /* bcdDevice = 1.00 */
    1u, 2u, 3u,             /* iManufacturer, iProduct, iSerialNumber */
    1u,                     /* bNumConfigurations */
};

static const uint8_t kXringCdcDevQualDesc[10] = {
    10u, 0x06u,             /* bLength, DEVICE_QUALIFIER */
    0x00u, 0x02u,           /* bcdUSB 2.00 */
    0xEFu, 0x02u, 0x01u,    /* Misc / IAD */
    64u,                    /* bMaxPacketSize0 */
    1u,                     /* bNumConfigurations */
    0u,                     /* bReserved */
};

static const uint8_t kXringCdcCfgDescHs[75] = {
    /* Configuration Descriptor (9 B) */
    9u, 0x02u, 75u, 0u, 2u, 1u, 0u, 0xC0u, 250u,
    /* Interface Association Descriptor (8 B): binds IF0+IF1 -> USB\Class_02&SubClass_02&Prot_01 */
    8u, 0x0Bu, 0u, 2u, 0x02u, 0x02u, 0x01u, 0u,
    /* Interface 0: CDC Communication Control (9 B) */
    9u, 0x04u, 0u, 0u, 1u, 0x02u, 0x02u, 0x01u, 0u,
    /* CDC Header Functional Descriptor (5 B) */
    5u, 0x24u, 0x00u, 0x10u, 0x01u,
    /* CDC Call Management Functional Descriptor (5 B) */
    5u, 0x24u, 0x01u, 0x00u, 0x01u,
    /* CDC ACM Functional Descriptor (4 B): supports Line Coding + Control Line State */
    4u, 0x24u, 0x02u, 0x02u,
    /* CDC Union Functional Descriptor (5 B): Control=IF0, Subordinate=IF1 */
    5u, 0x24u, 0x06u, 0x00u, 0x01u,
    /* Endpoint 1 IN: Interrupt (7 B) */
    7u, 0x05u, 0x81u, 0x03u, 16u, 0u, 8u,
    /* Interface 1: CDC Data (9 B) */
    9u, 0x04u, 1u, 0u, 2u, 0x0Au, 0x00u, 0x00u, 0u,
    /* Endpoint 2 OUT: Bulk (7 B, 512 B HS; MPS at offset 65..66) */
    7u, 0x05u, 0x02u, 0x02u, 0x00u, 0x02u, 0u,
    /* Endpoint 2 IN: Bulk (7 B, 512 B HS; MPS at offset 72..73) */
    7u, 0x05u, 0x82u, 0x02u, 0x00u, 0x02u, 0u,
};

static inline bool xring_dwc3_cdc_ep_cmd(XringDwc3Cdc *cdc, uint32_t pep, uint32_t cmd,
                                         uint32_t par0, uint32_t par1, uint32_t par2,
                                         uint32_t *out_cmd_reg)
{
    cdc->ops.dwc3_wr32(cdc->ops.ctx, XR_DWC3_DEPCMDPAR2(pep), par2);
    cdc->ops.dwc3_wr32(cdc->ops.ctx, XR_DWC3_DEPCMDPAR1(pep), par1);
    cdc->ops.dwc3_wr32(cdc->ops.ctx, XR_DWC3_DEPCMDPAR0(pep), par0);
    cdc->ops.dwc3_wr32(cdc->ops.ctx, XR_DWC3_DEPCMD(pep), cmd | XR_DWC3_DEPCMD_CMDACT);

    for (uint32_t i = 0u; i < 20000u; ++i) {
        uint32_t v = cdc->ops.dwc3_rd32(cdc->ops.ctx, XR_DWC3_DEPCMD(pep));
        if ((v & XR_DWC3_DEPCMD_CMDACT) == 0u) {
            if (out_cmd_reg != NULL) {
                *out_cmd_reg = v;
            }
            if (XR_DWC3_DEPCMD_STATUS(v) != 0u) {
                cdc->cmd_errors++;
                return false;
            }
            return true;
        }
        cdc->ops.delay_us(cdc->ops.ctx, 1u);
    }
    cdc->cmd_errors++;
    return false;
}

static inline bool xring_dwc3_cdc_config_ep(XringDwc3Cdc *cdc, uint32_t pep, uint32_t ep_type,
                                            uint32_t mps, uint32_t fifo_num, uint32_t binterval_m1,
                                            uint32_t action, bool nrdy_en, bool set_xfer_res)
{
    uint32_t p0 = XR_DWC3_DEPCFG_EP_TYPE(ep_type) |
                  XR_DWC3_DEPCFG_MPS(mps) |
                  XR_DWC3_DEPCFG_FIFO_NUM(fifo_num) |
                  XR_DWC3_DEPCFG_BURST_SIZE(0u) |
                  action;
    uint32_t p1 = XR_DWC3_DEPCFG_INT_NUM(0u) |
                  XR_DWC3_DEPCFG_XFER_CMPL_EN |
                  (nrdy_en ? XR_DWC3_DEPCFG_XFER_NRDY_EN : 0u) |
                  XR_DWC3_DEPCFG_BINTERVAL_M1(binterval_m1) |
                  XR_DWC3_DEPCFG_EP_NUMBER(pep);
    if (!xring_dwc3_cdc_ep_cmd(cdc, pep, XR_DWC3_DEPCMD_SETEPCONFIG, p0, p1, 0u, NULL)) {
        return false;
    }
    if (set_xfer_res) {
        if (!xring_dwc3_cdc_ep_cmd(cdc, pep, XR_DWC3_DEPCMD_SETTRANSFRES, 1u, 0u, 0u, NULL)) {
            return false;
        }
    }
    return true;
}

static inline bool xring_dwc3_cdc_start_trb(XringDwc3Cdc *cdc, uint32_t pep, uint32_t trb_off,
                                            uint32_t buf_off, uint32_t len, uint32_t trb_ctl,
                                            uint8_t *out_rsc)
{
    XringDwc3Trb *trb = (XringDwc3Trb *)(void *)(cdc->dma_va + trb_off);
    uint64_t buf_pa = cdc->dma_pa + (uint64_t)buf_off;
    uint64_t trb_pa = cdc->dma_pa + (uint64_t)trb_off;

    trb->bpl = (uint32_t)(buf_pa & 0xFFFFFFFFULL);
    trb->bph = (uint32_t)(buf_pa >> 32u);
    trb->size = len & XR_DWC3_TRB_SIZE_MASK;
    /* Match Linux dwc3_prepare_one_trb(): ISP_IMI applies to OUT endpoints, never Bulk/Ctrl IN. */
    uint32_t isp_flag = ((pep & 1u) == 0u) ? XR_DWC3_TRB_CTRL_ISP_IMI : 0u;
    trb->ctrl = trb_ctl | XR_DWC3_TRB_CTRL_HWO | XR_DWC3_TRB_CTRL_LST |
                XR_DWC3_TRB_CTRL_IOC | isp_flag;

    if (len > 0u) {
        cdc->ops.dma_clean_inv(cdc->ops.ctx, buf_off, len);
    }
    cdc->ops.dma_clean_inv(cdc->ops.ctx, trb_off, 64u);

    uint32_t cmd_res = 0u;
    bool ok = xring_dwc3_cdc_ep_cmd(cdc, pep, XR_DWC3_DEPCMD_STARTTRANSFER,
                                    (uint32_t)(trb_pa >> 32u),
                                    (uint32_t)(trb_pa & 0xFFFFFFFFULL),
                                    0u, &cmd_res);
    if (ok && out_rsc != NULL) {
        *out_rsc = (uint8_t)XR_DWC3_DEPCMD_GET_RSC_IDX(cmd_res);
    }
    return ok;
}

static inline void xring_dwc3_cdc_end_xfer(XringDwc3Cdc *cdc, uint32_t pep, uint8_t *rsc, bool *busy)
{
    if (*busy && *rsc != 0u) {
        uint32_t cmd = XR_DWC3_DEPCMD_ENDTRANSFER | XR_DWC3_DEPCMD_HIPRI_FORCERM |
                       XR_DWC3_DEPCMD_PARAM(*rsc);
        (void)xring_dwc3_cdc_ep_cmd(cdc, pep, cmd, 0u, 0u, 0u, NULL);
        cdc->ops.delay_us(cdc->ops.ctx, 100u);
    }
    *rsc = 0u;
    *busy = false;
}

static inline void xring_dwc3_cdc_arm_ep0_setup(XringDwc3Cdc *cdc)
{
    cdc->ep0_phase = XR_EP0_SETUP_PHASE;
    cdc->ep0_three_stage = false;
    cdc->ep0_expect_set_line_coding = false;
    cdc->ep0_status_armed = false;
    memset(cdc->dma_va + XR_CDC_OFF_SETUP_BUF, 0, 16u);
    (void)xring_dwc3_cdc_start_trb(cdc, XR_CDC_PEP_EP0_OUT, XR_CDC_OFF_TRB_EP0_OUT,
                                   XR_CDC_OFF_SETUP_BUF, 8u, XR_DWC3_TRBCTL_CONTROL_SETUP,
                                   &cdc->ep0_out_rsc);
}

static inline void xring_dwc3_cdc_arm_bulk_out(XringDwc3Cdc *cdc)
{
    if (!cdc->configured || cdc->bulk_out_busy || cdc->bulk_out_paused) {
        return;
    }
    uint32_t rx_len = (cdc->bulk_out_large && cdc->bulk_mps >= 512u)
                          ? XR_CDC_BULK_OUT_MAX
                          : (uint32_t)cdc->bulk_mps;
    if (rx_len == 0u || rx_len > XR_CDC_BULK_OUT_MAX) {
        rx_len = 512u;
    }
    if (xring_dwc3_cdc_start_trb(cdc, XR_CDC_PEP_BULK_OUT, XR_CDC_OFF_TRB_BULK_OUT,
                                 XR_CDC_OFF_BULK_OUT_BUF, rx_len, XR_DWC3_TRBCTL_NORMAL,
                                 &cdc->bulk_out_rsc)) {
        cdc->bulk_out_busy = true;
        cdc->bulk_out_pending_len = rx_len;
    }
}

static inline void xring_dwc3_cdc_disable_data_eps(XringDwc3Cdc *cdc)
{
    xring_dwc3_cdc_end_xfer(cdc, XR_CDC_PEP_BULK_IN, &cdc->bulk_in_rsc, &cdc->bulk_in_busy);
    xring_dwc3_cdc_end_xfer(cdc, XR_CDC_PEP_BULK_OUT, &cdc->bulk_out_rsc, &cdc->bulk_out_busy);
    cdc->bulk_in_pending_len = 0u;
    cdc->bulk_out_pending_len = 0u;
    cdc->bulk_out_paused = false;
    cdc->bulk_out_large = false;
    uint32_t ena = cdc->ops.dwc3_rd32(cdc->ops.ctx, XR_DWC3_DALEPENA);
    cdc->ops.dwc3_wr32(cdc->ops.ctx, XR_DWC3_DALEPENA, ena & 0x3u);
    bool was_cfg = cdc->configured;
    cdc->configured = false;
    cdc->config_val = 0u;
    cdc->dtr = false;
    cdc->rts = false;
    if (was_cfg && cdc->ops.on_state_change != NULL) {
        cdc->ops.on_state_change(cdc->ops.ctx, false, false, cdc->connect_speed);
    }
}

static inline bool xring_dwc3_cdc_enable_data_eps(XringDwc3Cdc *cdc)
{
    /* DEPSTARTCFG with XferRscIdx=2 on EP0 preserves EP0/EP1 resources (0 and 1). */
    if (!xring_dwc3_cdc_ep_cmd(cdc, XR_CDC_PEP_EP0_OUT,
                               XR_DWC3_DEPCMD_DEPSTARTCFG | XR_DWC3_DEPCMD_PARAM(2u),
                               0u, 0u, 0u, NULL)) {
        return false;
    }
    uint32_t bmps = (cdc->connect_speed == XR_DWC3_DSTS_SPEED_FS) ? 64u : 512u;
    cdc->bulk_mps = (uint16_t)bmps;
    if (!xring_dwc3_cdc_config_ep(cdc, XR_CDC_PEP_INTR_IN, XR_DWC3_EPTYPE_INTR,
                                  16u, 1u, 7u, XR_DWC3_DEPCFG_ACTION_INIT, false, true)) {
        return false;
    }
    if (!xring_dwc3_cdc_config_ep(cdc, XR_CDC_PEP_BULK_OUT, XR_DWC3_EPTYPE_BULK,
                                  bmps, 0u, 0u, XR_DWC3_DEPCFG_ACTION_INIT, false, true)) {
        return false;
    }
    if (!xring_dwc3_cdc_config_ep(cdc, XR_CDC_PEP_BULK_IN, XR_DWC3_EPTYPE_BULK,
                                  bmps, 2u, 0u, XR_DWC3_DEPCFG_ACTION_INIT, false, true)) {
        return false;
    }
    uint32_t ena = cdc->ops.dwc3_rd32(cdc->ops.ctx, XR_DWC3_DALEPENA);
    ena |= (1u << XR_CDC_PEP_INTR_IN) | (1u << XR_CDC_PEP_BULK_OUT) | (1u << XR_CDC_PEP_BULK_IN);
    cdc->ops.dwc3_wr32(cdc->ops.ctx, XR_DWC3_DALEPENA, ena);
    cdc->configured = true;
    cdc->config_val = 1u;
    xring_dwc3_cdc_arm_bulk_out(cdc);
    if (cdc->ops.on_state_change != NULL) {
        cdc->ops.on_state_change(cdc->ops.ctx, true, cdc->dtr, cdc->connect_speed);
    }
    return true;
}

static inline bool xring_dwc3_cdc_init(XringDwc3Cdc *cdc, const XringDwc3CdcOps *ops,
                                       uint8_t *dma_va, uint64_t dma_pa)
{
    if (cdc == NULL || ops == NULL || dma_va == NULL || dma_pa == 0ULL ||
        (dma_pa & 63ULL) != 0ULL || ops->dwc3_rd32 == NULL || ops->dwc3_wr32 == NULL ||
        ops->delay_us == NULL || ops->dma_clean_inv == NULL) {
        return false;
    }
    memset(cdc, 0, sizeof(*cdc));
    cdc->ops = *ops;
    cdc->dma_va = dma_va;
    cdc->dma_pa = dma_pa;
    cdc->ep0_mps = 64u;
    cdc->bulk_mps = 512u;
    /* Default CDC Line Coding: 115200 bps, 1 stop bit, no parity, 8 data bits */
    cdc->line_coding[0] = 0x00u;
    cdc->line_coding[1] = 0xC2u;
    cdc->line_coding[2] = 0x01u;
    cdc->line_coding[3] = 0x00u;
    cdc->line_coding[4] = 0x00u;
    cdc->line_coding[5] = 0x00u;
    cdc->line_coding[6] = 0x08u;

    memset(dma_va, 0, XR_CDC_DMA_TOTAL_BYTES);
    cdc->ops.dma_clean_inv(cdc->ops.ctx, 0u, XR_CDC_DMA_TOTAL_BYTES);

    /* Configure EP0 OUT (0) & EP0 IN (1) BEFORE RUN_STOP */
    if (!xring_dwc3_cdc_ep_cmd(cdc, XR_CDC_PEP_EP0_OUT,
                               XR_DWC3_DEPCMD_DEPSTARTCFG | XR_DWC3_DEPCMD_PARAM(0u),
                               0u, 0u, 0u, NULL)) {
        return false;
    }
    if (!xring_dwc3_cdc_config_ep(cdc, XR_CDC_PEP_EP0_OUT, XR_DWC3_EPTYPE_CONTROL,
                                  64u, 0u, 0u, XR_DWC3_DEPCFG_ACTION_INIT, true, true)) {
        return false;
    }
    if (!xring_dwc3_cdc_config_ep(cdc, XR_CDC_PEP_EP0_IN, XR_DWC3_EPTYPE_CONTROL,
                                  64u, 0u, 0u, XR_DWC3_DEPCFG_ACTION_INIT, true, true)) {
        return false;
    }
    cdc->ops.dwc3_wr32(cdc->ops.ctx, XR_DWC3_DALEPENA, 0x3u);
    xring_dwc3_cdc_arm_ep0_setup(cdc);

    /* Enable Device events, clear KEEP_CONNECT (BIT19) and assert DCTL.RUN_STOP (matching stock xring-dwc3.ko) */
    cdc->ops.dwc3_wr32(cdc->ops.ctx, XR_DWC3_DEVTEN, XR_DWC3_DEVTEN_BASIC_MASK);
    uint32_t dctl = cdc->ops.dwc3_rd32(cdc->ops.ctx, XR_DWC3_DCTL);
    cdc->ops.dwc3_wr32(cdc->ops.ctx, XR_DWC3_DCTL, (dctl & ~(1u << 19)) | XR_DWC3_DCTL_RUN_STOP);
    return true;
}

static inline uint32_t xring_dwc3_cdc_build_string_desc(uint8_t idx, uint8_t *dst, uint32_t cap)
{
    if (idx == 0u) {
        if (cap < 4u) return 0u;
        dst[0] = 4u;
        dst[1] = 0x03u;
        dst[2] = 0x09u;
        dst[3] = 0x04u; /* en-US */
        return 4u;
    }
#ifndef XR_CDC_USB_MANUFACTURER
#define XR_CDC_USB_MANUFACTURER "UniXNU"
#endif
#ifndef XR_CDC_USB_PRODUCT
#define XR_CDC_USB_PRODUCT "Violin XNU Live Serial"
#endif
#ifndef XR_CDC_USB_SERIAL
#define XR_CDC_USB_SERIAL "VIOLIN0000000001"
#endif
    const char *s = NULL;
    if (idx == 1u) s = XR_CDC_USB_MANUFACTURER;
    else if (idx == 2u) s = XR_CDC_USB_PRODUCT;
    else if (idx == 3u) s = XR_CDC_USB_SERIAL;
    else return 0u;

    uint32_t slen = (uint32_t)strlen(s);
    uint32_t blen = 2u + slen * 2u;
    if (blen > cap) return 0u;
    dst[0] = (uint8_t)blen;
    dst[1] = 0x03u;
    for (uint32_t i = 0u; i < slen; ++i) {
        dst[2u + i * 2u] = (uint8_t)s[i];
        dst[3u + i * 2u] = 0u;
    }
    return blen;
}

static inline void xring_dwc3_cdc_ep0_stall(XringDwc3Cdc *cdc)
{
    (void)xring_dwc3_cdc_ep_cmd(cdc, XR_CDC_PEP_EP0_OUT, XR_DWC3_DEPCMD_SETSTALL, 0u, 0u, 0u, NULL);
    xring_dwc3_cdc_arm_ep0_setup(cdc);
}

static inline void xring_dwc3_cdc_handle_setup(XringDwc3Cdc *cdc)
{
    cdc->ops.dma_clean_inv(cdc->ops.ctx, XR_CDC_OFF_SETUP_BUF, 64u);
    const uint8_t *s = cdc->dma_va + XR_CDC_OFF_SETUP_BUF;
    uint8_t bmReqType = s[0];
    uint8_t bRequest  = s[1];
    uint16_t wValue   = (uint16_t)s[2] | ((uint16_t)s[3] << 8u);
    uint16_t wIndex   = (uint16_t)s[4] | ((uint16_t)s[5] << 8u);
    uint16_t wLength  = (uint16_t)s[6] | ((uint16_t)s[7] << 8u);
    (void)wIndex;
    cdc->setups++;

    uint8_t *ep0_buf = cdc->dma_va + XR_CDC_OFF_EP0_DATA;
    uint32_t resp_len = 0u;
    bool handled = false;
    bool is_in = (bmReqType & 0x80u) != 0u;
    uint8_t req_type = (bmReqType >> 5u) & 0x3u; /* 0=Std, 1=Class */

    if (req_type == 0u) {
        /* Standard USB Device Requests */
        switch (bRequest) {
        case 0x00u: /* GET_STATUS */
            if (is_in && wLength >= 2u) {
                ep0_buf[0] = ((bmReqType & 0x1Fu) == 0u) ? 0x01u : 0x00u; /* Self-powered */
                ep0_buf[1] = 0x00u;
                resp_len = 2u;
                handled = true;
            }
            break;
        case 0x01u: /* CLEAR_FEATURE */
        case 0x03u: /* SET_FEATURE */
            if (!is_in && wLength == 0u) {
                handled = true;
            }
            break;
        case 0x05u: /* SET_ADDRESS */
            if (!is_in && wLength == 0u) {
                uint8_t addr = (uint8_t)(wValue & 0x7Fu);
                uint32_t dcfg = cdc->ops.dwc3_rd32(cdc->ops.ctx, XR_DWC3_DCFG);
                dcfg = (dcfg & ~XR_DWC3_DCFG_DEVADDR_MASK) | ((uint32_t)addr << 3u);
                cdc->ops.dwc3_wr32(cdc->ops.ctx, XR_DWC3_DCFG, dcfg);
                cdc->dev_addr = addr;
                handled = true;
            }
            break;
        case 0x06u: /* GET_DESCRIPTOR */
            if (is_in) {
                uint8_t dtype = (uint8_t)(wValue >> 8u);
                uint8_t didx  = (uint8_t)(wValue & 0xFFu);
                if (dtype == 0x01u) {
                    memcpy(ep0_buf, kXringCdcDevDesc, sizeof(kXringCdcDevDesc));
                    resp_len = sizeof(kXringCdcDevDesc);
                    handled = true;
                } else if (dtype == 0x02u || dtype == 0x07u) {
                    memcpy(ep0_buf, kXringCdcCfgDescHs, sizeof(kXringCdcCfgDescHs));
                    ep0_buf[1] = dtype;
                    bool full_speed = (dtype == 0x02u)
                        ? (cdc->connect_speed == XR_DWC3_DSTS_SPEED_FS)
                        : (cdc->connect_speed != XR_DWC3_DSTS_SPEED_FS);
                    if (full_speed) {
                        /* Patch Bulk OUT (offset 65..66) and Bulk IN (offset 72..73) MPS to 64 B */
                        ep0_buf[65] = 64u; ep0_buf[66] = 0u;
                        ep0_buf[72] = 64u; ep0_buf[73] = 0u;
                    }
                    resp_len = sizeof(kXringCdcCfgDescHs);
                    handled = true;
                } else if (dtype == 0x03u) {
                    resp_len = xring_dwc3_cdc_build_string_desc(didx, ep0_buf, XR_CDC_EP0_DATA_MAX);
                    handled = (resp_len > 0u);
                } else if (dtype == 0x06u) {
                    memcpy(ep0_buf, kXringCdcDevQualDesc, sizeof(kXringCdcDevQualDesc));
                    resp_len = sizeof(kXringCdcDevQualDesc);
                    handled = true;
                }
            }
            break;
        case 0x08u: /* GET_CONFIGURATION */
            if (is_in && wLength >= 1u) {
                ep0_buf[0] = cdc->config_val;
                resp_len = 1u;
                handled = true;
            }
            break;
        case 0x09u: /* SET_CONFIGURATION */
            if (!is_in && wLength == 0u) {
                uint8_t cfg = (uint8_t)(wValue & 0xFFu);
                if (cfg == 0u) {
                    xring_dwc3_cdc_disable_data_eps(cdc);
                    handled = true;
                } else if (cfg == 1u) {
                    if (cdc->configured) {
                        xring_dwc3_cdc_disable_data_eps(cdc);
                    }
                    handled = xring_dwc3_cdc_enable_data_eps(cdc);
                }
            }
            break;
        case 0x0Au: /* GET_INTERFACE */
            if (is_in && wLength >= 1u) {
                ep0_buf[0] = 0u;
                resp_len = 1u;
                handled = true;
            }
            break;
        case 0x0Bu: /* SET_INTERFACE */
            if (!is_in && wLength == 0u) {
                handled = true;
            }
            break;
        default:
            break;
        }
    } else if (req_type == 1u) {
        /* CDC ACM Class Requests */
        switch (bRequest) {
        case 0x20u: /* SET_LINE_CODING (7 bytes OUT) */
            if (!is_in && wLength == 7u) {
                cdc->ep0_expect_set_line_coding = true;
                handled = true;
            }
            break;
        case 0x21u: /* GET_LINE_CODING (7 bytes IN) */
            if (is_in && wLength >= 7u) {
                memcpy(ep0_buf, cdc->line_coding, 7u);
                resp_len = 7u;
                handled = true;
            }
            break;
        case 0x22u: /* SET_CONTROL_LINE_STATE (DTR=bit0, RTS=bit1) */
            if (!is_in && wLength == 0u) {
                bool new_dtr = (wValue & 0x01u) != 0u;
                bool new_rts = (wValue & 0x02u) != 0u;
                bool changed = (new_dtr != cdc->dtr);
                cdc->dtr = new_dtr;
                cdc->rts = new_rts;
                if (changed && cdc->ops.on_state_change != NULL) {
                    cdc->ops.on_state_change(cdc->ops.ctx, cdc->configured, cdc->dtr, cdc->connect_speed);
                }
                handled = true;
            }
            break;
        case 0x23u: /* SEND_BREAK */
            if (!is_in && wLength == 0u) {
                handled = true;
            }
            break;
        default:
            break;
        }
    }

    if (!handled) {
        xring_dwc3_cdc_ep0_stall(cdc);
        return;
    }

    if (wLength == 0u) {
        /* 2-stage control transfer: wait for XferNotReady on EP0 IN to start STATUS2 */
        cdc->ep0_three_stage = false;
        cdc->ep0_phase = XR_EP0_STATUS_IN;
        cdc->ep0_status_armed = false;
    } else if (is_in) {
        uint32_t send_len = (resp_len < (uint32_t)wLength) ? resp_len : (uint32_t)wLength;
        cdc->ep0_three_stage = true;
        cdc->ep0_phase = XR_EP0_DATA_IN;
        cdc->ep0_status_armed = false;
        (void)xring_dwc3_cdc_start_trb(cdc, XR_CDC_PEP_EP0_IN, XR_CDC_OFF_TRB_EP0_IN,
                                       XR_CDC_OFF_EP0_DATA, send_len, XR_DWC3_TRBCTL_CONTROL_DATA,
                                       &cdc->ep0_in_rsc);
    } else {
        /* DWC3 requires OUT control data TRB length to be rounded up to EP0 MPS (64 B). */
        uint32_t recv_len = ((uint32_t)wLength + 63u) & ~63u;
        if (recv_len == 0u || recv_len > XR_CDC_EP0_DATA_MAX) {
            xring_dwc3_cdc_ep0_stall(cdc);
            return;
        }
        cdc->ep0_three_stage = true;
        cdc->ep0_phase = XR_EP0_DATA_OUT;
        cdc->ep0_status_armed = false;
        (void)xring_dwc3_cdc_start_trb(cdc, XR_CDC_PEP_EP0_OUT, XR_CDC_OFF_TRB_EP0_OUT,
                                       XR_CDC_OFF_EP0_DATA, recv_len, XR_DWC3_TRBCTL_CONTROL_DATA,
                                       &cdc->ep0_out_rsc);
    }
}

static inline void xring_dwc3_cdc_handle_depevt(XringDwc3Cdc *cdc, uint32_t evt)
{
    uint32_t pep    = XR_DWC3_DEPEVT_EPNUM(evt);
    uint32_t evtype = XR_DWC3_DEPEVT_EVENT(evt);
    uint32_t status = XR_DWC3_DEPEVT_STATUS(evt);

    if (pep == XR_CDC_PEP_EP0_OUT || pep == XR_CDC_PEP_EP0_IN) {
        if (evtype == XR_DWC3_DEPEVT_XFERCOMPLETE) {
            if (cdc->ep0_phase == XR_EP0_SETUP_PHASE && pep == XR_CDC_PEP_EP0_OUT) {
                xring_dwc3_cdc_handle_setup(cdc);
            } else if (cdc->ep0_phase == XR_EP0_DATA_IN && pep == XR_CDC_PEP_EP0_IN) {
                cdc->ep0_phase = XR_EP0_STATUS_OUT;
                cdc->ep0_status_armed = false;
            } else if (cdc->ep0_phase == XR_EP0_DATA_OUT && pep == XR_CDC_PEP_EP0_OUT) {
                if (cdc->ep0_expect_set_line_coding) {
                    cdc->ops.dma_clean_inv(cdc->ops.ctx, XR_CDC_OFF_EP0_DATA, 64u);
                    memcpy(cdc->line_coding, cdc->dma_va + XR_CDC_OFF_EP0_DATA, 7u);
                    cdc->ep0_expect_set_line_coding = false;
                }
                cdc->ep0_phase = XR_EP0_STATUS_IN;
                cdc->ep0_status_armed = false;
            } else if ((cdc->ep0_phase == XR_EP0_STATUS_IN && pep == XR_CDC_PEP_EP0_IN) ||
                       (cdc->ep0_phase == XR_EP0_STATUS_OUT && pep == XR_CDC_PEP_EP0_OUT)) {
                xring_dwc3_cdc_arm_ep0_setup(cdc);
            }
        } else if (evtype == XR_DWC3_DEPEVT_XFERNOTREADY) {
            if ((status & 0x3u) == XR_DWC3_DEPEVT_CTRL_STATUS && !cdc->ep0_status_armed) {
                uint32_t ctl = cdc->ep0_three_stage ? XR_DWC3_TRBCTL_CONTROL_STATUS3
                                                    : XR_DWC3_TRBCTL_CONTROL_STATUS2;
                if (cdc->ep0_phase == XR_EP0_STATUS_IN && pep == XR_CDC_PEP_EP0_IN) {
                    cdc->ep0_status_armed = true;
                    (void)xring_dwc3_cdc_start_trb(cdc, XR_CDC_PEP_EP0_IN, XR_CDC_OFF_TRB_EP0_IN,
                                                   XR_CDC_OFF_EP0_DATA, 0u, ctl, &cdc->ep0_in_rsc);
                } else if (cdc->ep0_phase == XR_EP0_STATUS_OUT && pep == XR_CDC_PEP_EP0_OUT) {
                    cdc->ep0_status_armed = true;
                    (void)xring_dwc3_cdc_start_trb(cdc, XR_CDC_PEP_EP0_OUT, XR_CDC_OFF_TRB_EP0_OUT,
                                                   XR_CDC_OFF_EP0_DATA, 0u, ctl, &cdc->ep0_out_rsc);
                }
            }
        }
        return;
    }

    if (pep == XR_CDC_PEP_BULK_IN && evtype == XR_DWC3_DEPEVT_XFERCOMPLETE) {
        if (cdc->bulk_in_busy) {
            cdc->ops.dma_clean_inv(cdc->ops.ctx, XR_CDC_OFF_TRB_BULK_IN, 64u);
            const XringDwc3Trb *trb = (const XringDwc3Trb *)(const void *)(cdc->dma_va + XR_CDC_OFF_TRB_BULK_IN);
            uint32_t rem = trb->size & XR_DWC3_TRB_SIZE_MASK;
            uint32_t req_len = cdc->bulk_in_pending_len;
            uint32_t sent = (rem <= req_len) ? (req_len - rem) : 0u;
            if (rem != 0u) {
                cdc->tx_short_completions++;
            }
            /* Only DEPEVT_STATUS_BUSERR (bit 0) indicates a DMA/bus error; IOC (bit 2), LST (bit 3),
             * and SHORT (bit 1) are normal completion flags set on every healthy Bulk IN TRB. */
            if ((status & XR_DWC3_DEPEVT_STATUS_BUSERR) != 0u) {
                cdc->tx_evt_errors++;
            }
            cdc->tx_packets++;
            cdc->tx_bytes += sent;
            cdc->bulk_in_pending_len = 0u;
            cdc->bulk_in_busy = false;
        }
        return;
    }

    if (pep == XR_CDC_PEP_BULK_OUT && evtype == XR_DWC3_DEPEVT_XFERCOMPLETE) {
        if (cdc->bulk_out_busy) {
            cdc->ops.dma_clean_inv(cdc->ops.ctx, XR_CDC_OFF_TRB_BULK_OUT, 64u);
            const XringDwc3Trb *trb = (const XringDwc3Trb *)(const void *)(cdc->dma_va + XR_CDC_OFF_TRB_BULK_OUT);
            uint32_t rem = trb->size & XR_DWC3_TRB_SIZE_MASK;
            uint32_t req_len = cdc->bulk_out_pending_len;
            if (req_len == 0u || req_len > XR_CDC_BULK_OUT_MAX) req_len = (uint32_t)cdc->bulk_mps;
            if (req_len == 0u || req_len > XR_CDC_BULK_OUT_MAX) req_len = 512u;
            uint32_t got = (rem <= req_len) ? (req_len - rem) : 0u;
            cdc->bulk_out_busy = false;
            cdc->bulk_out_pending_len = 0u;
            if (got > 0u) {
                cdc->ops.dma_clean_inv(cdc->ops.ctx, XR_CDC_OFF_BULK_OUT_BUF, got);
                cdc->rx_packets++;
                cdc->rx_bytes += got;
                if (cdc->ops.on_rx_data != NULL) {
                    cdc->ops.on_rx_data(cdc->ops.ctx, cdc->dma_va + XR_CDC_OFF_BULK_OUT_BUF, got);
                }
            }
            xring_dwc3_cdc_arm_bulk_out(cdc);
        }
    }
}

static inline void xring_dwc3_cdc_handle_devt(XringDwc3Cdc *cdc, uint32_t evt)
{
    if (XR_DWC3_DEVT_TYPE(evt) != 0u) {
        return;
    }
    uint32_t dev_evt = XR_DWC3_DEVT_EVENT(evt);
    if (dev_evt == XR_DWC3_DEVT_DISCONNECT) {
        cdc->disconnects++;
        xring_dwc3_cdc_disable_data_eps(cdc);
    } else if (dev_evt == XR_DWC3_DEVT_USBRESET) {
        cdc->resets++;
        xring_dwc3_cdc_disable_data_eps(cdc);
        /* Reset device address to 0 per USB 2.0 spec */
        uint32_t dcfg = cdc->ops.dwc3_rd32(cdc->ops.ctx, XR_DWC3_DCFG);
        cdc->ops.dwc3_wr32(cdc->ops.ctx, XR_DWC3_DCFG, dcfg & ~XR_DWC3_DCFG_DEVADDR_MASK);
        cdc->dev_addr = 0u;
        if (cdc->ep0_phase != XR_EP0_SETUP_PHASE) {
            bool in_busy = (cdc->ep0_phase == XR_EP0_DATA_IN) ||
                           (cdc->ep0_phase == XR_EP0_STATUS_IN && cdc->ep0_status_armed);
            bool out_busy = (cdc->ep0_phase == XR_EP0_DATA_OUT) ||
                            (cdc->ep0_phase == XR_EP0_STATUS_OUT && cdc->ep0_status_armed);
            xring_dwc3_cdc_end_xfer(cdc, XR_CDC_PEP_EP0_IN, &cdc->ep0_in_rsc, &in_busy);
            xring_dwc3_cdc_end_xfer(cdc, XR_CDC_PEP_EP0_OUT, &cdc->ep0_out_rsc, &out_busy);
            xring_dwc3_cdc_arm_ep0_setup(cdc);
        }
    } else if (dev_evt == XR_DWC3_DEVT_CONNECTDONE) {
        cdc->connect_dones++;
        uint32_t dsts = cdc->ops.dwc3_rd32(cdc->ops.ctx, XR_DWC3_DSTS);
        cdc->connect_speed = dsts & XR_DWC3_DSTS_CONNECTSPD_MASK;
        cdc->ep0_mps = 64u;
        cdc->bulk_mps = (cdc->connect_speed == XR_DWC3_DSTS_SPEED_FS) ? 64u : 512u;
        (void)xring_dwc3_cdc_config_ep(cdc, XR_CDC_PEP_EP0_OUT, XR_DWC3_EPTYPE_CONTROL,
                                       cdc->ep0_mps, 0u, 0u, XR_DWC3_DEPCFG_ACTION_MODIFY, true, false);
        (void)xring_dwc3_cdc_config_ep(cdc, XR_CDC_PEP_EP0_IN, XR_DWC3_EPTYPE_CONTROL,
                                       cdc->ep0_mps, 0u, 0u, XR_DWC3_DEPCFG_ACTION_MODIFY, true, false);
    }
}

/* Poll up to max_events from Event Buffer 0; returns count processed. */
static inline uint32_t xring_dwc3_cdc_poll(XringDwc3Cdc *cdc, uint32_t max_events)
{
    if (cdc == NULL || cdc->dma_va == NULL) {
        return 0u;
    }
    uint32_t processed = 0u;
    while (processed < max_events) {
        uint32_t count = cdc->ops.dwc3_rd32(cdc->ops.ctx, XR_DWC3_GEVNTCOUNT0) & 0xFFFCu;
        if (count == 0u) {
            break;
        }
        uint32_t nwords = count / 4u;
        if (nwords > (max_events - processed)) {
            nwords = max_events - processed;
        }
        for (uint32_t i = 0u; i < nwords; ++i) {
            uint32_t off = XR_CDC_OFF_EVNT_BUF + cdc->evnt_pos;
            cdc->ops.dma_clean_inv(cdc->ops.ctx, off & ~63u, 64u);
            uint32_t evt = *(const uint32_t *)(const void *)(cdc->dma_va + off);
            cdc->evnt_pos = (cdc->evnt_pos + 4u) & (XR_CDC_EVNT_BUF_BYTES - 1u);
            /* Acknowledge 4 bytes consumed to DWC3 hardware immediately */
            cdc->ops.dwc3_wr32(cdc->ops.ctx, XR_DWC3_GEVNTCOUNT0, 4u);

            if ((evt & XR_DWC3_EVT_IS_DEVSPEC) != 0u) {
                xring_dwc3_cdc_handle_devt(cdc, evt);
            } else {
                xring_dwc3_cdc_handle_depevt(cdc, evt);
            }
            processed++;
        }
    }
    return processed;
}

/* Queue a Bulk IN log chunk when configured and Bulk IN is idle.
 * Returns number of bytes accepted (0 if not ready/busy).
 * Automatically avoids exact-multiple-of-MPS lengths so Windows usbser.sys
 * delivers every chunk immediately without waiting for a Zero-Length Packet.
 */
static inline uint32_t xring_dwc3_cdc_try_tx(XringDwc3Cdc *cdc, const uint8_t *data, uint32_t len)
{
    if (cdc == NULL || data == NULL || len == 0u || !cdc->configured || cdc->bulk_in_busy) {
        return 0u;
    }
    uint32_t mps = (cdc->bulk_mps != 0u) ? (uint32_t)cdc->bulk_mps : 512u;
    uint32_t max_chunk = XR_CDC_BULK_IN_MAX - 1u; /* 4095 B max */
    uint32_t n = (len > max_chunk) ? max_chunk : len;
    if (n > 1u && (n % mps) == 0u) {
        n -= 1u;
    }
    memcpy(cdc->dma_va + XR_CDC_OFF_BULK_IN_BUF, data, n);
    if (!xring_dwc3_cdc_start_trb(cdc, XR_CDC_PEP_BULK_IN, XR_CDC_OFF_TRB_BULK_IN,
                                  XR_CDC_OFF_BULK_IN_BUF, n, XR_DWC3_TRBCTL_NORMAL,
                                  &cdc->bulk_in_rsc)) {
        return 0u;
    }
    cdc->bulk_in_busy = true;
    cdc->bulk_in_pending_len = n;
    return n;
}

#ifdef __cplusplus
}
#endif

#endif /* XRING_DWC3_CDC_CORE_H */
