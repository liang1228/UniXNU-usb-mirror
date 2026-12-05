// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "XringUsbScreenCore.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void test_crc32(void)
{
    const uint8_t vec[] = "123456789";
    uint32_t c1 = xr_gsc1_crc32(vec, 9u);
    assert(c1 == 0xCBF43926u);

    uint32_t c2 = xr_gsc1_crc32_update(0u, vec, 4u);
    c2 = xr_gsc1_crc32_update(c2, vec + 4u, 5u);
    assert(c2 == 0xCBF43926u);
}

static void test_calc_dims(void)
{
    uint16_t w = 0u, h = 0u;
    assert(xr_gsc1_calc_dims(3200u, 2136u, 695u, XR_GSC1_MAX_FRAME_BYTES, &w, &h));
    assert(w == 695u && h == 464u);

    assert(xr_gsc1_calc_dims(3200u, 2136u, 480u, XR_GSC1_MAX_FRAME_BYTES, &w, &h));
    assert(w == 480u && h == 320u);

    assert(xr_gsc1_calc_dims(3200u, 2136u, 2780u, XR_GSC1_MAX_FRAME_BYTES, &w, &h));
    assert(w == 1264u && h == 844u);
    assert((uint32_t)w * (uint32_t)h * 2u <= XR_GSC1_MAX_FRAME_BYTES);

    /* GSC2 supports half-native 1600x1068 and 1920x1282 */
    assert(xr_gsc2_calc_dims(3200u, 2136u, 1600u, XR_GSC2_MAX_FRAME_BYTES, &w, &h));
    assert(w == 1600u && h == 1068u);
    assert((uint32_t)w * (uint32_t)h * 2u <= XR_GSC2_MAX_FRAME_BYTES);

    assert(xr_gsc2_calc_dims(3200u, 2136u, 1920u, XR_GSC2_MAX_FRAME_BYTES, &w, &h));
    assert(w == 1920u && h == 1282u);
    assert((uint32_t)w * (uint32_t)h * 2u <= XR_GSC2_MAX_FRAME_BYTES);

    /* Tight buffer capacity forces proportional shrink */
    assert(xr_gsc1_calc_dims(3200u, 2136u, 1264u, 100000u, &w, &h));
    assert((uint32_t)w * (uint32_t)h * 2u <= 100000u);
    assert(w > 200u && h > 130u);

    /* Portrait source */
    assert(xr_gsc1_calc_dims(1200u, 2400u, 1200u, 1200u * 2400u * 2u, &w, &h));
    assert(w == 600u && h == 1200u);

    /* Invalid inputs */
    assert(!xr_gsc1_calc_dims(0u, 2136u, 695u, XR_GSC1_MAX_FRAME_BYTES, &w, &h));
    assert(!xr_gsc1_calc_dims(3200u, 0u, 695u, XR_GSC1_MAX_FRAME_BYTES, &w, &h));
}

static void test_capture_bgra_to_rgb565_and_box(void)
{
    /* 4x2 BGRA8888 source with stride=20 (padded) */
    uint8_t src[2 * 20];
    memset(src, 0, sizeof(src));
    uint32_t *row0 = (uint32_t *)(void *)(src + 0);
    uint32_t *row1 = (uint32_t *)(void *)(src + 20);
    /* Little-endian BGRA8888: 0xAARRGGBB */
    row0[0] = 0xFFFF0000u; /* Red */
    row0[1] = 0xFF00FF00u; /* Green */
    row0[2] = 0xFF0000FFu; /* Blue */
    row0[3] = 0xFFFFFFFFu; /* White */
    row1[0] = 0xFF000000u; /* Black */
    row1[1] = 0xFFFF0000u;
    row1[2] = 0xFF00FF00u;
    row1[3] = 0xFF0000FFu;

    uint8_t dst[4 * 2 * 2];
    uint32_t col_x[XR_GSC2_MAX_WIDTH];
    uint32_t crc = xr_gsc1_capture_bgra_to_rgb565(src, 4u, 2u, 20u, dst, 4u, 2u, col_x);
    assert(crc == xr_gsc1_crc32(dst, sizeof(dst)));

    uint16_t px[8];
    for (size_t i = 0u; i < 8u; ++i) {
        px[i] = (uint16_t)(dst[i * 2u] | ((uint16_t)dst[i * 2u + 1u] << 8u));
    }
    assert(px[0] == 0xF800u);
    assert(px[1] == 0x07E0u);
    assert(px[2] == 0x001Fu);
    assert(px[3] == 0xFFFFu);
    assert(px[4] == 0x0000u);
    assert(px[5] == 0xF800u);
    assert(px[6] == 0x07E0u);
    assert(px[7] == 0x001Fu);

    /* 2x2 box-filter downscale (4x2 -> 2x1) with row-burst scratch */
    uint8_t box_dst[2 * 1 * 2];
    uint32_t r0[64], r1[64];
    uint32_t box_crc = xr_gsc_capture_bgra_to_rgb565_ex(
        src, 4u, 2u, 20u, box_dst, 2u, 1u, col_x, true, true, r0, r1);
    assert(box_crc == xr_gsc1_crc32(box_dst, sizeof(box_dst)));
    /* Block 0: R(255,0,0), G(0,255,0), K(0,0,0), R(255,0,0) -> avg R=128, G=64, B=0 -> RGB565=(16<<11)|(16<<5)|0 = 0x8200 */
    uint16_t b0 = (uint16_t)(box_dst[0] | ((uint16_t)box_dst[1] << 8u));
    assert(b0 == 0x8200u);
}

static void test_pack_no_512_zlp_and_reconstruct(void)
{
    const uint16_t cases[][2] = {
        { 234u, 1u },  /* 468 B -> 44 + 468 = 512! */
        { 490u, 1u },  /* 980 B -> 44 + 980 = 1024! */
        { 695u, 464u },
        { 16u, 16u },
    };

    for (size_t ci = 0u; ci < sizeof(cases) / sizeof(cases[0]); ++ci) {
        uint16_t w = cases[ci][0];
        uint16_t h = cases[ci][1];
        uint32_t total = (uint32_t)w * (uint32_t)h * 2u;
        uint8_t *frame = (uint8_t *)malloc(total);
        uint8_t *recon = (uint8_t *)calloc(1u, total);
        assert(frame && recon);
        for (uint32_t i = 0u; i < total; ++i) frame[i] = (uint8_t)((i * 37u + ci * 13u) & 0xFFu);
        uint32_t fcrc = xr_gsc1_crc32(frame, total);

        uint8_t trb[7676];
        uint32_t off = 0u;
        uint32_t trb_count = 0u;
        while (off < total) {
            size_t n = xr_gsc1_pack_bulk_trb(trb, sizeof(trb), 7u,
                                             (uint32_t)(ci + 1u), XR_GSC1_FLAG_LIVE,
                                             w, h, total, fcrc, frame, &off);
            assert(n > 0u && n <= sizeof(trb));
            assert((n % XR_USB_HS_MPS) != 0u);
            ++trb_count;

            size_t pos = 0u;
            while (pos < n) {
                assert(pos + XR_GSC1_HEADER_LEN <= n);
                assert(memcmp(trb + pos, XR_GSC1_MAGIC, XR_GSC1_MAGIC_LEN) == 0);
                uint32_t p_off = (uint32_t)trb[pos + 24u] | ((uint32_t)trb[pos + 25u] << 8u) |
                                 ((uint32_t)trb[pos + 26u] << 16u) | ((uint32_t)trb[pos + 27u] << 24u);
                uint32_t p_sz  = (uint32_t)trb[pos + 28u] | ((uint32_t)trb[pos + 29u] << 8u) |
                                 ((uint32_t)trb[pos + 30u] << 16u) | ((uint32_t)trb[pos + 31u] << 24u);
                uint32_t p_crc = (uint32_t)trb[pos + 32u] | ((uint32_t)trb[pos + 33u] << 8u) |
                                 ((uint32_t)trb[pos + 34u] << 16u) | ((uint32_t)trb[pos + 35u] << 24u);
                uint32_t h_crc = (uint32_t)trb[pos + 40u] | ((uint32_t)trb[pos + 41u] << 8u) |
                                 ((uint32_t)trb[pos + 42u] << 16u) | ((uint32_t)trb[pos + 43u] << 24u);
                assert(h_crc == xr_gsc1_crc32(trb + pos + 8u, 32u));
                assert(pos + XR_GSC1_HEADER_LEN + p_sz <= n);
                assert(p_crc == xr_gsc1_crc32(trb + pos + XR_GSC1_HEADER_LEN, p_sz));
                assert(p_off + p_sz <= total);
                memcpy(recon + p_off, trb + pos + XR_GSC1_HEADER_LEN, p_sz);
                pos += XR_GSC1_HEADER_LEN + p_sz;
            }
            assert(pos == n);
        }
        assert(trb_count > 0u);
        assert(memcmp(frame, recon, total) == 0);
        free(frame);
        free(recon);
    }

    uint8_t stop_pkt[64];
    size_t slen = xr_gsc1_build_stop_packet(stop_pkt, sizeof(stop_pkt), 42u);
    assert(slen == XR_GSC1_HEADER_LEN);
    assert(memcmp(stop_pkt, XR_GSC1_MAGIC, XR_GSC1_MAGIC_LEN) == 0);
    assert(stop_pkt[12] == XR_GSC1_FLAG_STOP);
}

static void test_gsc2_rle565_and_tile_diff(void)
{
    uint8_t raw[XR_GSC2_TILE_MAX_RAW];
    uint8_t enc[XR_GSC2_TILE_MAX_RAW + 64u];
    uint8_t dec[XR_GSC2_TILE_MAX_RAW];

    /* 1. Solid tile compresses dramatically (< 100 B from 4096 B) */
    for (uint32_t i = 0u; i < XR_GSC2_TILE_MAX_PIXELS; ++i) {
        raw[i * 2u] = 0x1Fu;
        raw[i * 2u + 1u] = 0x34u;
    }
    size_t n = xr_gsc2_encode_rle565(raw, XR_GSC2_TILE_MAX_PIXELS, enc, sizeof(enc));
    assert(n > 0u && n < 80u);
    assert(xr_gsc2_decode_rle565(enc, n, dec, XR_GSC2_TILE_MAX_PIXELS));
    assert(memcmp(raw, dec, XR_GSC2_TILE_MAX_RAW) == 0);

    /* 2. Text/UI checkerboard pattern hits 64-entry color cache (< 60% of raw) */
    for (uint32_t i = 0u; i < XR_GSC2_TILE_MAX_PIXELS; ++i) {
        uint16_t px = (i % 5u == 0u) ? 0xFFFFu : ((i % 3u == 0u) ? 0x3482u : 0xF79Eu);
        raw[i * 2u] = (uint8_t)(px & 0xFFu);
        raw[i * 2u + 1u] = (uint8_t)(px >> 8u);
    }
    n = xr_gsc2_encode_rle565(raw, XR_GSC2_TILE_MAX_PIXELS, enc, sizeof(enc));
    assert(n > 0u && n < XR_GSC2_TILE_MAX_RAW * 6u / 10u);
    assert(xr_gsc2_decode_rle565(enc, n, dec, XR_GSC2_TILE_MAX_PIXELS));
    assert(memcmp(raw, dec, XR_GSC2_TILE_MAX_RAW) == 0);

    /* 3. High-entropy pseudorandom tile cleanly respects dst_cap without overflow */
    uint32_t rng = 0x12345678u;
    for (uint32_t i = 0u; i < XR_GSC2_TILE_MAX_PIXELS; ++i) {
        rng = rng * 1664525u + 1013904223u;
        raw[i * 2u] = (uint8_t)(rng & 0xFFu);
        raw[i * 2u + 1u] = (uint8_t)((rng >> 8u) & 0xFFu);
    }
    n = xr_gsc2_encode_rle565(raw, XR_GSC2_TILE_MAX_PIXELS, enc, XR_GSC2_TILE_MAX_RAW - 8u);
    if (n > 0u) {
        assert(xr_gsc2_decode_rle565(enc, n, dec, XR_GSC2_TILE_MAX_PIXELS));
        assert(memcmp(raw, dec, XR_GSC2_TILE_MAX_RAW) == 0);
    }

    /* 4. Non-tile-aligned frame (130x70 -> 3x3 = 9 tiles) dirty-tile diffing */
    const uint16_t fw = 130u, fh = 70u;
    const size_t fbytes = (size_t)fw * (size_t)fh * 2u;
    uint8_t *prev = (uint8_t *)calloc(1u, fbytes);
    uint8_t *curr = (uint8_t *)calloc(1u, fbytes);
    uint8_t dirty[XR_GSC2_DIRTY_BITS_BYTES];
    assert(prev && curr);

    assert(xr_gsc2_diff_tiles(curr, prev, fw, fh, false, dirty, sizeof(dirty)) == 0u);
    assert(xr_gsc2_diff_tiles(curr, prev, fw, fh, true, dirty, sizeof(dirty)) == 9u);

    /* Mutate 1 pixel in tile (2, 1) -> x=129, y=40 (edge tile!) */
    curr[(40u * fw + 129u) * 2u] = 0xAAu;
    uint32_t dcnt = xr_gsc2_diff_tiles(curr, prev, fw, fh, false, dirty, sizeof(dirty));
    assert(dcnt == 1u);
    uint32_t expected_idx = 1u * 3u + 2u;
    assert((dirty[expected_idx >> 3u] & (1u << (expected_idx & 7u))) != 0u);

    uint16_t ox = 0u, oy = 0u, tw = 0u, th = 0u;
    size_t tlen = xr_gsc2_extract_tile_raw(curr, fw, fh, 2u, 1u, &ox, &oy, &tw, &th, raw, sizeof(raw));
    assert(ox == 128u && oy == 32u && tw == 2u && th == 32u && tlen == 2u * 32u * 2u);

    /* 5. GSC2 non-512B PAD guarantee */
    uint8_t trb[1024];
    memset(trb, 0, sizeof(trb));
    size_t padded = xr_gsc2_ensure_non_512_trb(trb, 512u, sizeof(trb), 7u);
    assert(padded == 512u + XR_GSC2_HEADER_LEN);
    assert((padded % XR_USB_HS_MPS) != 0u);
    assert(memcmp(trb + 512u, XR_GSC2_MAGIC, XR_GSC2_MAGIC_LEN) == 0);
    assert(trb[512u + 12u] == XR_GSC2_PKT_PAD);

    free(prev);
    free(curr);
}

static void test_cmd_parse_and_input_lease(void)
{
    XrUsbParsedCmd c;
    assert(xr_usb_cmd_parse("screen.start", &c) && c.kind == XR_CMD_SCREEN_START);
    assert(xr_usb_cmd_parse("  screen.stop  ", &c) && c.kind == XR_CMD_SCREEN_STOP);
    assert(xr_usb_cmd_parse("screen.snapshot", &c) && c.kind == XR_CMD_SCREEN_SNAPSHOT);
    assert(xr_usb_cmd_parse("screen.keyframe", &c) && c.kind == XR_CMD_SCREEN_KEYFRAME);
    assert(xr_usb_cmd_parse("screen.stats", &c) && c.kind == XR_CMD_SCREEN_STATS);
    assert(xr_usb_cmd_parse("screen.proto 2", &c) && c.kind == XR_CMD_SCREEN_PROTO && c.u0 == 2u);
    assert(xr_usb_cmd_parse("screen.proto 1", &c) && c.kind == XR_CMD_SCREEN_PROTO && c.u0 == 1u);
    assert(!xr_usb_cmd_parse("screen.proto 3", &c));
    assert(xr_usb_cmd_parse("screen.configure 1600 60", &c) &&
           c.kind == XR_CMD_SCREEN_CONFIGURE && c.u0 == 1600u && c.u1 == 60u);
    assert(!xr_usb_cmd_parse("screen.configure 100 15", &c));
    assert(!xr_usb_cmd_parse("screen.configure 960 61", &c));
    assert(!xr_usb_cmd_parse("screen.configure 960", &c));

    assert(xr_usb_cmd_parse("input.status", &c) && c.kind == XR_CMD_INPUT_STATUS);
    assert(xr_usb_cmd_parse("input.release", &c) && c.kind == XR_CMD_INPUT_RELEASE);
    assert(xr_usb_cmd_parse("input.keepalive", &c) && c.kind == XR_CMD_INPUT_KEEPALIVE);

    assert(xr_usb_cmd_parse("input.touch down 32768 65535", &c) &&
           c.kind == XR_CMD_INPUT_TOUCH && c.u0 == XR_TOUCH_DOWN && c.u1 == 32768u && c.u2 == 65535u);
    assert(xr_usb_cmd_parse("input.touch move 0 100", &c) &&
           c.kind == XR_CMD_INPUT_TOUCH && c.u0 == XR_TOUCH_MOVE && c.u1 == 0u && c.u2 == 100u);
    assert(xr_usb_cmd_parse("input.touch up 10 20", &c) && c.u0 == XR_TOUCH_UP);
    assert(xr_usb_cmd_parse("input.touch cancel 0 0", &c) && c.u0 == XR_TOUCH_CANCEL);
    assert(!xr_usb_cmd_parse("input.touch down 65536 0", &c));
    assert(!xr_usb_cmd_parse("input.touch hover 0 0", &c));

    /* Multi-touch parsing & duplicate/bounds rejection */
    assert(xr_usb_cmd_parse("input.mt 2 0 10000 20000 1 50000 40000", &c) &&
           c.kind == XR_CMD_INPUT_MT && c.u0 == 2u &&
           c.mt_slots[0] == 0u && c.mt_x[0] == 10000u && c.mt_y[0] == 20000u &&
           c.mt_slots[1] == 1u && c.mt_x[1] == 50000u && c.mt_y[1] == 40000u);
    assert(xr_usb_cmd_parse("input.mt 0", &c) && c.kind == XR_CMD_INPUT_MT && c.u0 == 0u);
    assert(!xr_usb_cmd_parse("input.mt 2 0 100 200 0 300 400", &c)); /* duplicate slot */
    assert(!xr_usb_cmd_parse("input.mt 1 5 100 200", &c));          /* slot >= 5 */
    assert(!xr_usb_cmd_parse("input.mt 6 0 0 0 1 0 0 2 0 0 3 0 0 4 0 0 0 0 0", &c));

    assert(xr_usb_cmd_parse("input.button home 1", &c) &&
           c.kind == XR_CMD_INPUT_BUTTON && c.u0 == XR_BTN_MASK_HOME && c.u1 == 1u);
    assert(xr_usb_cmd_parse("input.button volumeup 0", &c) &&
           c.u0 == XR_BTN_MASK_VOL_UP && c.u1 == 0u);
    assert(xr_usb_cmd_parse("input.button volumedown 1", &c) &&
           c.u0 == XR_BTN_MASK_VOL_DOWN && c.u1 == 1u);
    assert(xr_usb_cmd_parse("input.button power 1", &c) &&
           c.u0 == XR_BTN_MASK_POWER && c.u1 == 1u);
    assert(!xr_usb_cmd_parse("input.button home 2", &c));
    assert(!xr_usb_cmd_parse("input.button menu 1", &c));
    assert(!xr_usb_cmd_parse("unknown.cmd", &c));

    XrRemoteInputState st;
    xr_remote_input_init(&st);
    uint32_t act = xr_remote_input_apply_touch(&st, XR_TOUCH_DOWN, 65535u, 32768u, 1000000ULL);
    assert(act == XR_INPUT_ACT_TOUCH_DOWN && st.touch_active && st.mt_count == 1u &&
           st.mt_ids[0] == XR_REMOTE_TOUCH_CONTACT_ID && st.touch_x == 32767 && st.touch_y == 16384);

    /* Apply 2-finger pinch via input.mt */
    uint8_t slots[2] = { 0u, 1u };
    uint16_t xs[2] = { 20000u, 40000u };
    uint16_t ys[2] = { 30000u, 30000u };
    act = xr_remote_input_apply_mt(&st, 2u, slots, xs, ys, 2000000ULL);
    assert(act == XR_INPUT_ACT_TOUCH_DOWN && st.mt_count == 2u);
    assert(st.mt_ids[0] == 11 && st.mt_ids[1] == 12);
    assert(st.mt_xs[0] == 10000 && st.mt_xs[1] == 20000);

    assert(xr_remote_input_check_lease(&st, 5999999ULL) == XR_INPUT_ACT_NONE);
    xr_remote_input_keepalive(&st, 5500000ULL);
    assert(xr_remote_input_check_lease(&st, 9499999ULL) == XR_INPUT_ACT_NONE);

    act = xr_remote_input_apply_button(&st, XR_BTN_MASK_VOL_UP, 1u, 9500000ULL);
    assert(act == XR_INPUT_ACT_BUTTONS && st.btn_mask == XR_BTN_MASK_VOL_UP);

    /* Lease expires after 4.0s -> releases BOTH multi-touch and button */
    act = xr_remote_input_check_lease(&st, 13500000ULL);
    assert(act == (XR_INPUT_ACT_TOUCH_UP | XR_INPUT_ACT_BUTTONS));
    assert(!st.touch_active && st.mt_count == 0u && st.btn_mask == 0u);
    assert(xr_remote_input_check_lease(&st, 20000000ULL) == XR_INPUT_ACT_NONE);
}

static void test_remote_contact_id_and_input_mux(void)
{
    assert(XR_BACKBOARD_MAX_PATH_INDEX == 30);
    assert(XR_PHYS_TOUCH_MAX_ID == 10);
    assert(XR_REMOTE_TOUCH_CONTACT_ID >= 1);
    assert(XR_REMOTE_TOUCH_CONTACT_ID > XR_PHYS_TOUCH_MAX_ID);
    assert(XR_REMOTE_TOUCH_CONTACT_ID + (int)XR_REMOTE_TOUCH_MAX_SLOTS - 1 < XR_BACKBOARD_MAX_PATH_INDEX);

    XrTouchMuxState tmux;
    xr_touch_mux_init(&tmux);

    int ids[XR_TOUCH_MUX_MAX_SLOTS];
    int xs[XR_TOUCH_MUX_MAX_SLOTS];
    int ys[XR_TOUCH_MUX_MAX_SLOTS];

    int rid = XR_REMOTE_TOUCH_CONTACT_ID;
    int rx = 20643, ry = 3277;
    xr_touch_mux_update_remote(&tmux, 1u, &rid, &rx, &ry);
    unsigned n = xr_touch_mux_collect(&tmux, ids, xs, ys, XR_TOUCH_MUX_MAX_SLOTS);
    assert(n == 1u && ids[0] == XR_REMOTE_TOUCH_CONTACT_ID && xs[0] == 20643 && ys[0] == 3277);

    int pids[2] = { 1, 2 };
    int pxs[2] = { 1000, 2000 };
    int pys[2] = { 3000, 4000 };
    xr_touch_mux_update_phys(&tmux, 2u, pids, pxs, pys);
    n = xr_touch_mux_collect(&tmux, ids, xs, ys, XR_TOUCH_MUX_MAX_SLOTS);
    assert(n == 3u);
    assert(ids[0] == 1 && ids[1] == 2 && ids[2] == XR_REMOTE_TOUCH_CONTACT_ID);

    xr_touch_mux_update_phys(&tmux, 0u, NULL, NULL, NULL);
    n = xr_touch_mux_collect(&tmux, ids, xs, ys, XR_TOUCH_MUX_MAX_SLOTS);
    assert(n == 1u && ids[0] == XR_REMOTE_TOUCH_CONTACT_ID);

    xr_touch_mux_update_phys(&tmux, 1u, pids, pxs, pys);
    xr_touch_mux_update_remote(&tmux, 0u, NULL, NULL, NULL);
    n = xr_touch_mux_collect(&tmux, ids, xs, ys, XR_TOUCH_MUX_MAX_SLOTS);
    assert(n == 1u && ids[0] == 1);

    int ten_ids[10], ten_xs[10], ten_ys[10];
    for (int i = 0; i < 10; ++i) {
        ten_ids[i] = i + 1;
        ten_xs[i] = i * 100;
        ten_ys[i] = i * 200;
    }
    xr_touch_mux_update_phys(&tmux, 10u, ten_ids, ten_xs, ten_ys);
    xr_touch_mux_update_remote(&tmux, 1u, &rid, &rx, &ry);
    n = xr_touch_mux_collect(&tmux, ids, xs, ys, XR_TOUCH_MUX_MAX_SLOTS);
    assert(n == XR_TOUCH_MUX_MAX_SLOTS);

    XrButtonMuxState bmux;
    xr_btn_mux_init(&bmux);
    assert(xr_btn_mux_update_phys(&bmux, XR_BTN_MASK_VOL_UP) == XR_BTN_MASK_VOL_UP);
    assert(xr_btn_mux_update_remote(&bmux, XR_BTN_MASK_HOME) == (XR_BTN_MASK_VOL_UP | XR_BTN_MASK_HOME));
    assert(xr_btn_mux_update_phys(&bmux, 0u) == XR_BTN_MASK_HOME);
    assert(xr_btn_mux_update_remote(&bmux, 0u) == 0u);
}

static void emit_interop_stream(const char *path)
{
    FILE *fp = fopen(path, "wb");
    assert(fp != NULL);

    const char *log0 = "GIULIA INPUT: available=1 touch=1 keyboard=0 buttons=1\r\n"
                       "[VIOLIN_USB_LOG] before frame\r\n";
    fwrite(log0, 1u, strlen(log0), fp);

    const uint32_t sw = 128u, sh = 96u;
    uint8_t *src = (uint8_t *)malloc(sw * sh * 4u);
    assert(src != NULL);
    for (uint32_t y = 0u; y < sh; ++y) {
        for (uint32_t x = 0u; x < sw; ++x) {
            uint8_t *p = src + (y * sw + x) * 4u;
            p[0] = (uint8_t)((x * 2u) & 0xFFu);
            p[1] = (uint8_t)((y * 2u) & 0xFFu);
            p[2] = (uint8_t)(((x + y) * 2u) & 0xFFu);
            p[3] = 0xFFu;
        }
    }

    uint16_t dw = 64u, dh = 48u;
    uint32_t total = (uint32_t)dw * (uint32_t)dh * 2u;
    uint8_t *rgb = (uint8_t *)malloc(total);
    uint32_t col_x[XR_GSC2_MAX_WIDTH];
    assert(rgb != NULL);
    uint32_t fcrc = xr_gsc1_capture_bgra_to_rgb565(src, sw, sh, sw * 4u, rgb, dw, dh, col_x);

    uint8_t trb[7676];
    uint32_t off = 0u;
    int injected_mid = 0;
    while (off < total) {
        size_t n = xr_gsc1_pack_bulk_trb(trb, sizeof(trb), 7u, 1u, XR_GSC1_FLAG_LIVE,
                                         dw, dh, total, fcrc, rgb, &off);
        assert(n > 0u && (n % XR_USB_HS_MPS) != 0u);
        fwrite(trb, 1u, n, fp);
        if (!injected_mid) {
            const char *mid = "[VIOLIN_USB_LOG] mid-frame interleaved log\r\n";
            fwrite(mid, 1u, strlen(mid), fp);
            injected_mid = 1;
        }
    }

    uint8_t stop_pkt[XR_GSC1_HEADER_LEN];
    size_t slen = xr_gsc1_build_stop_packet(stop_pkt, sizeof(stop_pkt), 2u);
    assert(slen == XR_GSC1_HEADER_LEN);
    fwrite(stop_pkt, 1u, slen, fp);

    const char *log1 = "GIULIA SCREEN: stopped\r\n";
    fwrite(log1, 1u, strlen(log1), fp);

    free(rgb);
    free(src);
    fclose(fp);
}

static void emit_interop_stream_v2(const char *path)
{
    FILE *fp = fopen(path, "wb");
    assert(fp != NULL);

    const uint16_t dw = 130u, dh = 70u; /* Non-tile-aligned edge tiles: 3x3 = 9 tiles */
    const size_t fbytes = (size_t)dw * (size_t)dh * 2u;
    uint8_t *f1 = (uint8_t *)malloc(fbytes);
    uint8_t *f2 = (uint8_t *)malloc(fbytes);
    uint8_t dirty[XR_GSC2_DIRTY_BITS_BYTES];
    uint8_t tile_raw[XR_GSC2_TILE_MAX_RAW];
    uint8_t tile_rle[XR_GSC2_TILE_MAX_RAW + 64u];
    uint8_t pkt[XR_GSC2_HEADER_LEN + XR_GSC2_TILE_MAX_RAW];
    assert(f1 && f2);

    /* Frame 1: solid blue with red top-left corner */
    for (uint32_t y = 0u; y < dh; ++y) {
        for (uint32_t x = 0u; x < dw; ++x) {
            uint16_t px = (x < 32u && y < 16u) ? 0xF800u : 0x001Fu;
            f1[(y * dw + x) * 2u] = (uint8_t)(px & 0xFFu);
            f1[(y * dw + x) * 2u + 1u] = (uint8_t)(px >> 8u);
        }
    }
    memcpy(f2, f1, fbytes);
    /* Frame 2: only bottom-right edge tile (2, 2) turns green! */
    for (uint32_t y = 64u; y < dh; ++y) {
        for (uint32_t x = 128u; x < dw; ++x) {
            f2[(y * dw + x) * 2u] = 0xE0u;
            f2[(y * dw + x) * 2u + 1u] = 0x07u;
        }
    }

    const uint8_t *frames[3] = { f1, f2, f2 }; /* keyframe, 1-tile delta, 0-tile static */
    const uint8_t *prevs[3]  = { NULL, f1, f2 };
    const uint8_t fls[3]     = { XR_GSC2_FLAG_KEYFRAME | XR_GSC2_FLAG_BOX_FILTER, 0u, 0u };

    for (uint32_t fi = 0u; fi < 3u; ++fi) {
        uint32_t fid = fi + 1u;
        uint32_t dcnt = xr_gsc2_diff_tiles(frames[fi], prevs[fi], dw, dh, fi == 0u, dirty, sizeof(dirty));
        size_t n = xr_gsc2_build_packet(pkt, sizeof(pkt), fid, XR_GSC2_PKT_FRAME_BEGIN, fls[fi],
                                        dw, dh, (uint16_t)dcnt, 0u, NULL, 0u);
        fwrite(pkt, 1u, n, fp);
        uint32_t tx_cnt = xr_gsc2_tile_count_x(dw);
        uint32_t ty_cnt = xr_gsc2_tile_count_y(dh);
        uint32_t tidx = 0u;
        for (uint32_t ty = 0u; ty < ty_cnt; ++ty) {
            for (uint32_t tx = 0u; tx < tx_cnt; ++tx, ++tidx) {
                if ((dirty[tidx >> 3u] & (1u << (tidx & 7u))) == 0u) continue;
                uint16_t ox, oy, tw, th;
                size_t rlen = xr_gsc2_extract_tile_raw(frames[fi], dw, dh, (uint16_t)tx, (uint16_t)ty,
                                                       &ox, &oy, &tw, &th, tile_raw, sizeof(tile_raw));
                size_t clen = xr_gsc2_encode_rle565(tile_raw, (uint32_t)tw * (uint32_t)th,
                                                    tile_rle, rlen > 8u ? rlen - 8u : 0u);
                bool use_rle = (clen > 0u && clen < rlen);
                n = xr_gsc2_build_packet(pkt, sizeof(pkt), fid,
                                         use_rle ? XR_GSC2_PKT_TILE_RLE565 : XR_GSC2_PKT_TILE_RAW,
                                         fls[fi], ox, oy, tw, th,
                                         use_rle ? tile_rle : tile_raw,
                                         (uint16_t)(use_rle ? clen : rlen));
                fwrite(pkt, 1u, n, fp);
            }
        }
        /* Emit a benign PAD packet + interleaved log + FRAME_END */
        n = xr_gsc2_build_packet(pkt, sizeof(pkt), fid, XR_GSC2_PKT_PAD, 0u, 0u, 0u, 0u, 0u, NULL, 0u);
        fwrite(pkt, 1u, n, fp);
        const char *mid = "[VIOLIN_USB_LOG] gsc2 interleaved\r\n";
        fwrite(mid, 1u, strlen(mid), fp);
        n = xr_gsc2_build_packet(pkt, sizeof(pkt), fid, XR_GSC2_PKT_FRAME_END, fls[fi],
                                 dw, dh, (uint16_t)dcnt, 420u, NULL, 0u);
        fwrite(pkt, 1u, n, fp);
    }

    size_t slen = xr_gsc2_build_packet(pkt, sizeof(pkt), 4u, XR_GSC2_PKT_STREAM_STOP, 0u, 0u, 0u, 0u, 0u, NULL, 0u);
    fwrite(pkt, 1u, slen, fp);

    free(f1);
    free(f2);
    fclose(fp);
}

int main(int argc, char **argv)
{
    test_crc32();
    test_calc_dims();
    test_capture_bgra_to_rgb565_and_box();
    test_pack_no_512_zlp_and_reconstruct();
    test_gsc2_rle565_and_tile_diff();
    test_cmd_parse_and_input_lease();
    test_remote_contact_id_and_input_mux();
    if (argc == 3 && strcmp(argv[1], "--emit-stream") == 0) {
        emit_interop_stream(argv[2]);
    } else if (argc == 3 && strcmp(argv[1], "--emit-stream-v2") == 0) {
        emit_interop_stream_v2(argv[2]);
    }
    printf("PASS: test_xring_usb_screen_core (all GSC1+GSC2+MT assertions passed)\n");
    return 0;
}
