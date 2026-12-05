// SPDX-License-Identifier: BSD-2-Clause-Patent
/* Host ASan/UBSan unit test for XringDwc3CdcCore.h */
#include "XringDwc3CdcCore.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

typedef struct {
    uint32_t dcfg;
    uint32_t dctl;
    uint32_t devten;
    uint32_t dsts;
    uint32_t dalepena;
    uint32_t evnt_count;
    uint32_t evnt_wr_pos;
    uint32_t depcmd[16];
    uint32_t depcmd_par0[16];
    uint32_t depcmd_par1[16];
    uint32_t depcmd_par2[16];
    uint32_t last_cmd_ep;
    uint32_t last_cmd_type;
    uint32_t dma_flushes;
    uint8_t *dma_va;
    uint64_t dma_pa;

    uint8_t rx_capture[1024];
    uint32_t rx_capture_len;
    bool state_cfg;
    bool state_dtr;
    uint32_t state_changes;
} FakeDwc3;

static uint32_t fake_rd32(void *ctx, uint32_t off)
{
    FakeDwc3 *f = (FakeDwc3 *)ctx;
    if (off == XR_DWC3_DCFG) return f->dcfg;
    if (off == XR_DWC3_DCTL) return f->dctl;
    if (off == XR_DWC3_DEVTEN) return f->devten;
    if (off == XR_DWC3_DSTS) return f->dsts;
    if (off == XR_DWC3_DALEPENA) return f->dalepena;
    if (off == XR_DWC3_GEVNTCOUNT0) return f->evnt_count;
    if (off >= 0xC800u && off < 0xC900u) {
        uint32_t ep = (off - 0xC800u) / 0x10u;
        uint32_t r = (off - 0xC800u) % 0x10u;
        if (r == 0xCu) return f->depcmd[ep];
    }
    return 0u;
}

static void fake_wr32(void *ctx, uint32_t off, uint32_t val)
{
    FakeDwc3 *f = (FakeDwc3 *)ctx;
    if (off == XR_DWC3_DCFG) { f->dcfg = val; return; }
    if (off == XR_DWC3_DCTL) { f->dctl = val; return; }
    if (off == XR_DWC3_DEVTEN) { f->devten = val; return; }
    if (off == XR_DWC3_DALEPENA) { f->dalepena = val; return; }
    if (off == XR_DWC3_GEVNTCOUNT0) {
        assert(f->evnt_count >= val);
        f->evnt_count -= val;
        return;
    }
    if (off >= 0xC800u && off < 0xC900u) {
        uint32_t ep = (off - 0xC800u) / 0x10u;
        uint32_t r = (off - 0xC800u) % 0x10u;
        if (r == 0x0u) f->depcmd_par2[ep] = val;
        else if (r == 0x4u) f->depcmd_par1[ep] = val;
        else if (r == 0x8u) f->depcmd_par0[ep] = val;
        else if (r == 0xCu) {
            uint32_t cmd = val & 0xFu;
            f->last_cmd_ep = ep;
            f->last_cmd_type = cmd;
            uint32_t rsc = (cmd == XR_DWC3_DEPCMD_STARTTRANSFER) ? (ep + 1u) : 0u;
            /* Complete immediately (CMDACT=0, STATUS=0, RSC in [22:16]) */
            f->depcmd[ep] = (val & ~XR_DWC3_DEPCMD_CMDACT) | (rsc << 16u);
        }
    }
}

static void fake_delay(void *ctx, uint32_t us) { (void)ctx; (void)us; }

static void fake_dma_flush(void *ctx, uint32_t off, uint32_t len)
{
    FakeDwc3 *f = (FakeDwc3 *)ctx;
    assert(off + len <= XR_CDC_DMA_TOTAL_BYTES);
    f->dma_flushes++;
}

static void fake_on_rx(void *ctx, const uint8_t *data, uint32_t len)
{
    FakeDwc3 *f = (FakeDwc3 *)ctx;
    assert(f->rx_capture_len + len <= sizeof(f->rx_capture));
    memcpy(f->rx_capture + f->rx_capture_len, data, len);
    f->rx_capture_len += len;
}

static void fake_on_state(void *ctx, bool cfg, bool dtr, uint32_t spd)
{
    FakeDwc3 *f = (FakeDwc3 *)ctx;
    (void)spd;
    f->state_cfg = cfg;
    f->state_dtr = dtr;
    f->state_changes++;
}

static void push_evt(FakeDwc3 *f, uint32_t evt)
{
    *(uint32_t *)(void *)(f->dma_va + XR_CDC_OFF_EVNT_BUF + f->evnt_wr_pos) = evt;
    f->evnt_wr_pos = (f->evnt_wr_pos + 4u) & (XR_CDC_EVNT_BUF_BYTES - 1u);
    f->evnt_count += 4u;
}

static uint32_t mk_devt(uint32_t dev_evt)
{
    return XR_DWC3_EVT_IS_DEVSPEC | ((dev_evt & 0xFu) << 8u);
}

static uint32_t mk_depevt(uint32_t pep, uint32_t evtype, uint32_t status)
{
    return ((pep & 0x1Fu) << 1u) | ((evtype & 0xFu) << 6u) | ((status & 0xFu) << 12u);
}

static void send_setup(FakeDwc3 *f, XringDwc3Cdc *cdc,
                       uint8_t bmReq, uint8_t bReq, uint16_t wVal, uint16_t wIdx, uint16_t wLen)
{
    uint8_t *s = f->dma_va + XR_CDC_OFF_SETUP_BUF;
    s[0] = bmReq; s[1] = bReq;
    s[2] = (uint8_t)(wVal & 0xFFu); s[3] = (uint8_t)(wVal >> 8u);
    s[4] = (uint8_t)(wIdx & 0xFFu); s[5] = (uint8_t)(wIdx >> 8u);
    s[6] = (uint8_t)(wLen & 0xFFu); s[7] = (uint8_t)(wLen >> 8u);
    push_evt(f, mk_depevt(XR_CDC_PEP_EP0_OUT, XR_DWC3_DEPEVT_XFERCOMPLETE, 0u));
    assert(xring_dwc3_cdc_poll(cdc, 8u) == 1u);
}

int main(void)
{
    {
        uint8_t bssid[6];
        const uint8_t expected[6] = {0x02, 0x00, 0x5e, 0x00, 0x53, 0x01};
        assert(xr_usb_wifi_parse_open_target("02:00:5e:00:53:01 test network", bssid));
        assert(memcmp(bssid, expected, sizeof(expected)) == 0);
        assert(!xr_usb_wifi_parse_open_target("02:00:5e:00:53:01 ", bssid));
        assert(!xr_usb_wifi_parse_open_target("02:00:5e:00:53:0 test", bssid));
        assert(!xr_usb_wifi_parse_open_target("02:00-5e:00:53:01 test", bssid));
        assert(!xr_usb_wifi_parse_open_target("01:00:00:00:00:00 test", bssid));
        assert(!xr_usb_wifi_parse_open_target("00:00:00:00:00:00 test", bssid));
    }
    uint8_t *dma = (uint8_t *)aligned_alloc(64u, XR_CDC_DMA_TOTAL_BYTES);
    assert(dma != NULL);
    FakeDwc3 f;
    memset(&f, 0, sizeof(f));
    f.dma_va = dma;
    f.dma_pa = 0x120000000ULL;
    f.dsts = XR_DWC3_DSTS_SPEED_HS;

    XringDwc3CdcOps ops = {
        .ctx = &f,
        .dwc3_rd32 = fake_rd32,
        .dwc3_wr32 = fake_wr32,
        .delay_us = fake_delay,
        .dma_clean_inv = fake_dma_flush,
        .on_rx_data = fake_on_rx,
        .on_state_change = fake_on_state,
    };

    XringDwc3Cdc cdc;
    assert(xring_dwc3_cdc_init(&cdc, &ops, dma, f.dma_pa));
    assert((f.dctl & XR_DWC3_DCTL_RUN_STOP) != 0u);
    assert(f.dalepena == 0x3u);
    assert(cdc.ep0_phase == XR_EP0_SETUP_PHASE);

    /* 0. Configurable USB serial string descriptor (default placeholder, no hardcoded hardware ID) */
    {
        uint8_t sdesc[64];
        uint32_t slen = xring_dwc3_cdc_build_string_desc(3u, sdesc, sizeof(sdesc));
        assert(slen == 2u + (uint32_t)strlen(XR_CDC_USB_SERIAL) * 2u);
        assert(sdesc[1] == 0x03u && sdesc[2] == (uint8_t)XR_CDC_USB_SERIAL[0]);
    }

    /* 1. USB Reset + ConnectDone (HS) */
    push_evt(&f, mk_devt(XR_DWC3_DEVT_USBRESET));
    push_evt(&f, mk_devt(XR_DWC3_DEVT_CONNECTDONE));
    assert(xring_dwc3_cdc_poll(&cdc, 8u) == 2u);
    assert(cdc.resets == 1u && cdc.connect_dones == 1u);
    assert(cdc.bulk_mps == 512u);

    /* 2. GET_DESCRIPTOR(Device) -> 18 B IN + STATUS3 OUT */
    send_setup(&f, &cdc, 0x80u, 0x06u, 0x0100u, 0u, 18u);
    assert(cdc.ep0_phase == XR_EP0_DATA_IN);
    const XringDwc3Trb *in_trb = (const XringDwc3Trb *)(const void *)(dma + XR_CDC_OFF_TRB_EP0_IN);
    assert(in_trb->size == 18u);
    assert((in_trb->ctrl & (0x3Fu << 4u)) == XR_DWC3_TRBCTL_CONTROL_DATA);
    assert(dma[XR_CDC_OFF_EP0_DATA + 4] == 0xEFu); /* Misc/IAD class for Windows usbser.inf */
    push_evt(&f, mk_depevt(XR_CDC_PEP_EP0_IN, XR_DWC3_DEPEVT_XFERCOMPLETE, 0u));
    push_evt(&f, mk_depevt(XR_CDC_PEP_EP0_OUT, XR_DWC3_DEPEVT_XFERNOTREADY, XR_DWC3_DEPEVT_CTRL_STATUS));
    push_evt(&f, mk_depevt(XR_CDC_PEP_EP0_OUT, XR_DWC3_DEPEVT_XFERCOMPLETE, 0u));
    assert(xring_dwc3_cdc_poll(&cdc, 8u) == 3u);
    assert(cdc.ep0_phase == XR_EP0_SETUP_PHASE);

    /* 3. SET_ADDRESS(7) -> immediate DCFG update + STATUS2 IN */
    send_setup(&f, &cdc, 0x00u, 0x05u, 7u, 0u, 0u);
    assert(cdc.dev_addr == 7u);
    assert(((f.dcfg >> 3u) & 0x7Fu) == 7u);
    assert(cdc.ep0_phase == XR_EP0_STATUS_IN);
    push_evt(&f, mk_depevt(XR_CDC_PEP_EP0_IN, XR_DWC3_DEPEVT_XFERNOTREADY, XR_DWC3_DEPEVT_CTRL_STATUS));
    assert(xring_dwc3_cdc_poll(&cdc, 8u) == 1u);
    assert((in_trb->ctrl & (0x3Fu << 4u)) == XR_DWC3_TRBCTL_CONTROL_STATUS2);
    push_evt(&f, mk_depevt(XR_CDC_PEP_EP0_IN, XR_DWC3_DEPEVT_XFERCOMPLETE, 0u));
    assert(xring_dwc3_cdc_poll(&cdc, 8u) == 1u);
    assert(cdc.ep0_phase == XR_EP0_SETUP_PHASE);

    /* 4. GET_DESCRIPTOR(Config, 75 B with IAD) */
    send_setup(&f, &cdc, 0x80u, 0x06u, 0x0200u, 0u, 255u);
    assert(in_trb->size == 75u);
    assert(dma[XR_CDC_OFF_EP0_DATA + 9] == 8u && dma[XR_CDC_OFF_EP0_DATA + 10] == 0x0Bu); /* IAD */
    assert(dma[XR_CDC_OFF_EP0_DATA + 65] == 0x00u && dma[XR_CDC_OFF_EP0_DATA + 66] == 0x02u); /* 512 B HS */
    push_evt(&f, mk_depevt(XR_CDC_PEP_EP0_IN, XR_DWC3_DEPEVT_XFERCOMPLETE, 0u));
    push_evt(&f, mk_depevt(XR_CDC_PEP_EP0_OUT, XR_DWC3_DEPEVT_XFERNOTREADY, XR_DWC3_DEPEVT_CTRL_STATUS));
    push_evt(&f, mk_depevt(XR_CDC_PEP_EP0_OUT, XR_DWC3_DEPEVT_XFERCOMPLETE, 0u));
    assert(xring_dwc3_cdc_poll(&cdc, 8u) == 3u);

    /* 5. SET_CONFIGURATION(1) -> enables EP3/EP4/EP5 + arms Bulk OUT */
    send_setup(&f, &cdc, 0x00u, 0x09u, 1u, 0u, 0u);
    assert(cdc.configured && cdc.config_val == 1u);
    assert(f.dalepena == ((1u << 0) | (1u << 1) | (1u << 3) | (1u << 4) | (1u << 5)));
    assert(cdc.bulk_out_busy);
    push_evt(&f, mk_depevt(XR_CDC_PEP_EP0_IN, XR_DWC3_DEPEVT_XFERNOTREADY, XR_DWC3_DEPEVT_CTRL_STATUS));
    push_evt(&f, mk_depevt(XR_CDC_PEP_EP0_IN, XR_DWC3_DEPEVT_XFERCOMPLETE, 0u));
    assert(xring_dwc3_cdc_poll(&cdc, 8u) == 2u);

    /* 6. SET_LINE_CODING (3-stage OUT) + SET_CONTROL_LINE_STATE (DTR=1) */
    send_setup(&f, &cdc, 0x21u, 0x20u, 0u, 0u, 7u);
    assert(cdc.ep0_phase == XR_EP0_DATA_OUT);
    const XringDwc3Trb *out_trb = (const XringDwc3Trb *)(const void *)(dma + XR_CDC_OFF_TRB_EP0_OUT);
    assert(out_trb->size == 64u); /* MPS-rounded OUT */
    uint8_t lc[7] = { 0x00u, 0x84u, 0x03u, 0x00u, 0x00u, 0x00u, 0x08u }; /* 230400 8N1 */
    memcpy(dma + XR_CDC_OFF_EP0_DATA, lc, 7u);
    push_evt(&f, mk_depevt(XR_CDC_PEP_EP0_OUT, XR_DWC3_DEPEVT_XFERCOMPLETE, 0u));
    push_evt(&f, mk_depevt(XR_CDC_PEP_EP0_IN, XR_DWC3_DEPEVT_XFERNOTREADY, XR_DWC3_DEPEVT_CTRL_STATUS));
    push_evt(&f, mk_depevt(XR_CDC_PEP_EP0_IN, XR_DWC3_DEPEVT_XFERCOMPLETE, 0u));
    assert(xring_dwc3_cdc_poll(&cdc, 8u) == 3u);
    assert(memcmp(cdc.line_coding, lc, 7u) == 0);

    send_setup(&f, &cdc, 0x21u, 0x22u, 0x0003u, 0u, 0u);
    assert(cdc.dtr && cdc.rts && f.state_dtr);
    push_evt(&f, mk_depevt(XR_CDC_PEP_EP0_IN, XR_DWC3_DEPEVT_XFERNOTREADY, XR_DWC3_DEPEVT_CTRL_STATUS));
    push_evt(&f, mk_depevt(XR_CDC_PEP_EP0_IN, XR_DWC3_DEPEVT_XFERCOMPLETE, 0u));
    assert(xring_dwc3_cdc_poll(&cdc, 8u) == 2u);

    /* 7. Bulk IN TX ZLP avoidance (512 B -> trims to 511 B!) + DWC3 IN TRB ISP_IMI must be 0 */
    uint8_t tx_buf[512];
    memset(tx_buf, 'A', sizeof(tx_buf));
    uint32_t sent = xring_dwc3_cdc_try_tx(&cdc, tx_buf, 512u);
    assert(sent == 511u);
    assert(cdc.bulk_in_busy);
    XringDwc3Trb *bin = (XringDwc3Trb *)(void *)(dma + XR_CDC_OFF_TRB_BULK_IN);
    assert((bin->ctrl & XR_DWC3_TRB_CTRL_ISP_IMI) == 0u);
    assert((bin->ctrl & XR_DWC3_TRB_CTRL_IOC) != 0u);
    assert(xring_dwc3_cdc_try_tx(&cdc, tx_buf, 10u) == 0u); /* Busy */
    bin->size = 0u; /* Hardware writes 0 residual on full completion */
    /* Normal DWC3 XferComplete sets IOC (bit 2) | LST (bit 3) — must NOT increment tx_evt_errors! */
    push_evt(&f, mk_depevt(XR_CDC_PEP_BULK_IN, XR_DWC3_DEPEVT_XFERCOMPLETE,
                           XR_DWC3_DEPEVT_STATUS_IOC | XR_DWC3_DEPEVT_STATUS_LST));
    assert(xring_dwc3_cdc_poll(&cdc, 8u) == 1u);
    assert(!cdc.bulk_in_busy && cdc.tx_packets == 1u && cdc.tx_bytes == 511u);
    assert(cdc.tx_short_completions == 0u && cdc.tx_evt_errors == 0u);

    /* 7b. Bulk IN residual & event status accounting (detect short/BUSERR completions) */
    uint32_t sent2 = xring_dwc3_cdc_try_tx(&cdc, tx_buf, 300u);
    assert(sent2 == 300u && cdc.bulk_in_busy);
    bin->size = 100u; /* Simulated 100 B unsent residual */
    push_evt(&f, mk_depevt(XR_CDC_PEP_BULK_IN, XR_DWC3_DEPEVT_XFERCOMPLETE,
                           XR_DWC3_DEPEVT_STATUS_BUSERR | XR_DWC3_DEPEVT_STATUS_IOC));
    assert(xring_dwc3_cdc_poll(&cdc, 8u) == 1u);
    assert(!cdc.bulk_in_busy && cdc.tx_packets == 2u && cdc.tx_bytes == 711u);
    assert(cdc.tx_short_completions == 1u && cdc.tx_evt_errors == 1u);

    /* 7c. High-throughput 7676 B & 8192 B Bulk IN TRB sizing (ZLP-safe, within 8 KiB DMA window) */
    uint8_t big_tx[XR_CDC_BULK_IN_MAX];
    memset(big_tx, 0x5Au, sizeof(big_tx));
    uint32_t sent3 = xring_dwc3_cdc_try_tx(&cdc, big_tx, 7676u);
    assert(sent3 == 7676u && cdc.bulk_in_busy);
    bin->size = 0u;
    push_evt(&f, mk_depevt(XR_CDC_PEP_BULK_IN, XR_DWC3_DEPEVT_XFERCOMPLETE, 0u));
    assert(xring_dwc3_cdc_poll(&cdc, 8u) == 1u);
    assert(!cdc.bulk_in_busy && cdc.tx_bytes == 711u + 7676u);

    uint32_t sent4 = xring_dwc3_cdc_try_tx(&cdc, big_tx, XR_CDC_BULK_IN_MAX);
    assert(sent4 == XR_CDC_BULK_IN_MAX - 1u && (sent4 % 512u) != 0u);
    bin->size = 0u;
    push_evt(&f, mk_depevt(XR_CDC_PEP_BULK_IN, XR_DWC3_DEPEVT_XFERCOMPLETE, 0u));
    assert(xring_dwc3_cdc_poll(&cdc, 8u) == 1u);
    assert(!cdc.bulk_in_busy);

    /* 8. Bulk OUT RX ("ping\n" = 5 bytes -> residual = 512 - 5 = 507); OUT TRB keeps ISP_IMI */
    memcpy(dma + XR_CDC_OFF_BULK_OUT_BUF, "ping\n", 5u);
    XringDwc3Trb *bout = (XringDwc3Trb *)(void *)(dma + XR_CDC_OFF_TRB_BULK_OUT);
    assert((bout->ctrl & XR_DWC3_TRB_CTRL_ISP_IMI) != 0u);
    bout->size = 512u - 5u;
    push_evt(&f, mk_depevt(XR_CDC_PEP_BULK_OUT, XR_DWC3_DEPEVT_XFERCOMPLETE, 0u));
    assert(xring_dwc3_cdc_poll(&cdc, 8u) == 1u);
    assert(f.rx_capture_len == 5u && memcmp(f.rx_capture, "ping\n", 5u) == 0);
    assert(cdc.bulk_out_busy); /* Re-armed automatically */

    /* 9. Disconnect cleanup */
    push_evt(&f, mk_devt(XR_DWC3_DEVT_DISCONNECT));
    assert(xring_dwc3_cdc_poll(&cdc, 8u) == 1u);
    assert(!cdc.configured && !cdc.dtr && f.dalepena == 0x3u);
    assert(cdc.cmd_errors == 0u);

    free(dma);
    printf("PASS test_xring_dwc3_cdc_core: setups=%u tx=%u/%u rx=%u/%u flushes=%u\n",
           cdc.setups, cdc.tx_packets, cdc.tx_bytes, cdc.rx_packets, cdc.rx_bytes, f.dma_flushes);
    return 0;
}
