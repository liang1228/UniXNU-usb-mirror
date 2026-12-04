// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * XringUsbScreenCore.h — Pure C11 GSC1 USB-C live screen mirroring & remote
 * touch/button input protocol core for Xiaomi Pad 7S Pro (violin / O81A).
 *
 * 100% wire-compatible with upstream UniXNU scripts/debug_screen.py and
 * scripts/debug_terminal.py:
 *   - GSC1 binary packets interleaved cleanly inside CDC-ACM Bulk IN stream
 *   - IEEE CRC32 per-chunk, per-frame, and 32-byte header CRC
 *   - Aspect-preserving BGRA8888 -> RGB565 downscaling clamped to
 *     MAX_WIDTH=1264, MAX_HEIGHT=2780 (debug_screen.py limits)
 *   - Zero-ZLP-stall chunk sizing (avoids exact 512-byte USB2-HS MPS multiples)
 *   - Remote touch/button command parser + 4-second dead-man lease state machine
 */
#ifndef XRING_USB_SCREEN_CORE_H
#define XRING_USB_SCREEN_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define XR_GSC1_MAGIC_LEN          8u
#define XR_GSC1_HEADER_LEN         44u
#define XR_GSC1_MAX_CHUNK          1024u
#define XR_GSC1_MAX_PACKET         (XR_GSC1_HEADER_LEN + XR_GSC1_MAX_CHUNK)
#define XR_GSC1_MAX_WIDTH          1264u
#define XR_GSC1_MAX_HEIGHT         2780u
#define XR_GSC1_MIN_CONFIG_SIZE    160u
#define XR_GSC1_MAX_CONFIG_SIZE    2780u
#define XR_GSC1_MIN_FPS            1u
#define XR_GSC1_MAX_FPS            30u
#define XR_GSC1_DEFAULT_MAX_SIZE   695u
#define XR_GSC1_DEFAULT_MAX_FPS    10u
#define XR_GSC1_MAX_FRAME_BYTES    (1264u * 848u * 2u) /* 2,143,744 B: covers 3200x2136 @ max w=1264 (1264x844) */

#define XR_GSC1_FLAG_LIVE          0u
#define XR_GSC1_FLAG_SNAPSHOT      1u
#define XR_GSC1_FLAG_STOP          2u

#define XR_USB_HS_MPS              512u
#define XR_REMOTE_INPUT_LEASE_US   4000000ULL /* 4.0 seconds */

/* Consumer Button bitmask matching ViolinHidInput Report ID 2 */
#define XR_BTN_MASK_HOME           0x01u
#define XR_BTN_MASK_POWER          0x02u
#define XR_BTN_MASK_VOL_UP         0x04u
#define XR_BTN_MASK_VOL_DOWN       0x08u

/* iPadOS 24A446 BackBoardHIDTouchEventProcessor BKTouchContactSet stores contacts
 * in a fixed 30-element array (_contacts[30]) and rejects kIOHIDEventFieldDigitizerIndex >= 30.
 * Physical NvtTouchTracker allocates tracking IDs 1..10, so reserve 11 for remote USB touch. */
#define XR_BACKBOARD_MAX_PATH_INDEX 30
#define XR_PHYS_TOUCH_MAX_ID        10
#define XR_REMOTE_TOUCH_CONTACT_ID  11
#define XR_TOUCH_MUX_MAX_SLOTS      10u

static const uint8_t XR_GSC1_MAGIC[XR_GSC1_MAGIC_LEN] = {
    0x00u, 0x47u, 0x53u, 0x43u, 0x31u, 0x0Du, 0x0Au, 0x1Au
};

/* Compact 16-entry nibble table for IEEE 802.3 CRC32 (poly 0xEDB88320).
 * 64 bytes of rodata, zero runtime init, ~4x faster than bitwise. */
static const uint32_t XR_CRC32_NIBBLE_LUT[16] = {
    0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu,
    0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
    0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu,
    0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu
};

static inline uint32_t xr_gsc1_crc32_update(uint32_t crc, const uint8_t *data, size_t len)
{
    uint32_t c = crc ^ 0xFFFFFFFFu;
    for (size_t i = 0u; i < len; ++i) {
        c ^= data[i];
        c = (c >> 4u) ^ XR_CRC32_NIBBLE_LUT[c & 0x0Fu];
        c = (c >> 4u) ^ XR_CRC32_NIBBLE_LUT[c & 0x0Fu];
    }
    return c ^ 0xFFFFFFFFu;
}

static inline uint32_t xr_gsc1_crc32(const uint8_t *data, size_t len)
{
    return xr_gsc1_crc32_update(0u, data, len);
}

static inline void xr_gsc1_put_le16(uint8_t *dst, uint16_t v)
{
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8u) & 0xFFu);
}

static inline void xr_gsc1_put_le32(uint8_t *dst, uint32_t v)
{
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8u) & 0xFFu);
    dst[2] = (uint8_t)((v >> 16u) & 0xFFu);
    dst[3] = (uint8_t)((v >> 24u) & 0xFFu);
}

/* Compute aspect-preserving scaled dimensions compatible with debug_screen.py
 * (1 <= out_w <= 1264, 1 <= out_h <= 2780, out_w * out_h * 2 <= buf_cap). */
static inline bool xr_gsc1_calc_dims(uint32_t src_w, uint32_t src_h,
                                     uint32_t max_size, uint32_t buf_cap,
                                     uint16_t *out_w, uint16_t *out_h)
{
    if (src_w == 0u || src_h == 0u || buf_cap < 2u || !out_w || !out_h) return false;
    if (max_size < XR_GSC1_MIN_CONFIG_SIZE) max_size = XR_GSC1_MIN_CONFIG_SIZE;
    if (max_size > XR_GSC1_MAX_CONFIG_SIZE) max_size = XR_GSC1_MAX_CONFIG_SIZE;

    uint32_t w = src_w;
    uint32_t h = src_h;
    uint32_t long_edge = (w >= h) ? w : h;
    if (long_edge > max_size) {
        if (w >= h) {
            w = max_size;
            h = (uint32_t)(((uint64_t)src_h * (uint64_t)w + (uint64_t)(src_w / 2u)) / (uint64_t)src_w);
        } else {
            h = max_size;
            w = (uint32_t)(((uint64_t)src_w * (uint64_t)h + (uint64_t)(src_h / 2u)) / (uint64_t)src_h);
        }
    }

    if (w > XR_GSC1_MAX_WIDTH) {
        w = XR_GSC1_MAX_WIDTH;
        h = (uint32_t)(((uint64_t)src_h * (uint64_t)w + (uint64_t)(src_w / 2u)) / (uint64_t)src_w);
    }
    if (h > XR_GSC1_MAX_HEIGHT) {
        h = XR_GSC1_MAX_HEIGHT;
        w = (uint32_t)(((uint64_t)src_w * (uint64_t)h + (uint64_t)(src_h / 2u)) / (uint64_t)src_h);
    }
    if (w < 1u) w = 1u;
    if (h < 1u) h = 1u;

    /* Shrink proportionally if frame bytes exceed staging buffer capacity. */
    while ((uint64_t)w * (uint64_t)h * 2ULL > (uint64_t)buf_cap) {
        if (w <= 1u && h <= 1u) return false;
        if (w >= h && w > 1u) {
            w = (w > 16u) ? (w - 8u) : (w - 1u);
            h = (uint32_t)(((uint64_t)src_h * (uint64_t)w + (uint64_t)(src_w / 2u)) / (uint64_t)src_w);
            if (h < 1u) h = 1u;
        } else if (h > 1u) {
            h = (h > 16u) ? (h - 8u) : (h - 1u);
            w = (uint32_t)(((uint64_t)src_w * (uint64_t)h + (uint64_t)(src_h / 2u)) / (uint64_t)src_h);
            if (w < 1u) w = 1u;
        }
    }

    *out_w = (uint16_t)w;
    *out_h = (uint16_t)h;
    return true;
}

/* Convert BGRA8888/BGRX8888 (little-endian: byte0=B, byte1=G, byte2=R) scanout
 * framebuffer to little-endian RGB565 using single 32-bit WC reads per sampled
 * pixel and precomputed column offsets (stored in caller-provided col_x[]).
 * Returns IEEE CRC32 of the entire RGB565 frame. */
static inline uint32_t xr_gsc1_capture_bgra_to_rgb565(
    const uint8_t *src_va, uint32_t src_w, uint32_t src_h, uint32_t src_stride,
    uint8_t *dst_rgb565, uint16_t dst_w, uint16_t dst_h,
    uint32_t *col_x_scratch)
{
    if (!src_va || !dst_rgb565 || !col_x_scratch ||
        src_w == 0u || src_h == 0u || dst_w == 0u || dst_h == 0u ||
        dst_w > XR_GSC1_MAX_WIDTH || src_stride < src_w * 4u) {
        return 0u;
    }

    for (uint32_t x = 0u; x < (uint32_t)dst_w; ++x) {
        uint32_t sx = (uint32_t)((((uint64_t)x * 2ULL + 1ULL) * (uint64_t)src_w) /
                                 ((uint64_t)dst_w * 2ULL));
        if (sx >= src_w) sx = src_w - 1u;
        col_x_scratch[x] = sx;
    }

    uint32_t crc = 0u;
    uint8_t *out = dst_rgb565;
    for (uint32_t y = 0u; y < (uint32_t)dst_h; ++y) {
        uint32_t sy = (uint32_t)((((uint64_t)y * 2ULL + 1ULL) * (uint64_t)src_h) /
                                 ((uint64_t)dst_h * 2ULL));
        if (sy >= src_h) sy = src_h - 1u;
        const uint32_t *row = (const uint32_t *)(const void *)(src_va + (size_t)sy * (size_t)src_stride);
        uint8_t *row_out = out;
        for (uint32_t x = 0u; x < (uint32_t)dst_w; ++x) {
            uint32_t px = row[col_x_scratch[x]];
            uint32_t b = px & 0xFFu;
            uint32_t g = (px >> 8u) & 0xFFu;
            uint32_t r = (px >> 16u) & 0xFFu;
            uint16_t rgb565 = (uint16_t)(((r & 0xF8u) << 8u) | ((g & 0xFCu) << 3u) | (b >> 3u));
            out[0] = (uint8_t)(rgb565 & 0xFFu);
            out[1] = (uint8_t)((rgb565 >> 8u) & 0xFFu);
            out += 2u;
        }
        crc = xr_gsc1_crc32_update(crc, row_out, (size_t)dst_w * 2u);
    }
    return crc;
}

/* Build a single GSC1 frame chunk packet into dst[0 .. 44 + chunk_size - 1].
 * Returns total packet bytes (44 + chunk_size), or 0 on invalid arguments. */
static inline size_t xr_gsc1_build_chunk_packet(
    uint8_t *dst, size_t dst_cap,
    uint32_t frame_id, uint32_t flags,
    uint16_t width, uint16_t height,
    uint32_t total, uint32_t offset, uint32_t chunk_size,
    uint32_t frame_crc, const uint8_t *payload)
{
    if (!dst || !payload || frame_id == 0u || width == 0u || height == 0u ||
        width > XR_GSC1_MAX_WIDTH || height > XR_GSC1_MAX_HEIGHT ||
        total != (uint32_t)width * (uint32_t)height * 2u ||
        chunk_size == 0u || chunk_size > XR_GSC1_MAX_CHUNK ||
        offset > total || chunk_size > (total - offset) ||
        dst_cap < XR_GSC1_HEADER_LEN + chunk_size) {
        return 0u;
    }

    uint32_t chunk_crc = xr_gsc1_crc32(payload, chunk_size);
    memcpy(dst, XR_GSC1_MAGIC, XR_GSC1_MAGIC_LEN);
    xr_gsc1_put_le32(dst + 8u, frame_id);
    xr_gsc1_put_le32(dst + 12u, flags);
    xr_gsc1_put_le16(dst + 16u, width);
    xr_gsc1_put_le16(dst + 18u, height);
    xr_gsc1_put_le32(dst + 20u, total);
    xr_gsc1_put_le32(dst + 24u, offset);
    xr_gsc1_put_le32(dst + 28u, chunk_size);
    xr_gsc1_put_le32(dst + 32u, chunk_crc);
    xr_gsc1_put_le32(dst + 36u, frame_crc);
    uint32_t header_crc = xr_gsc1_crc32(dst + 8u, 32u);
    xr_gsc1_put_le32(dst + 40u, header_crc);
    memcpy(dst + XR_GSC1_HEADER_LEN, payload, chunk_size);
    return XR_GSC1_HEADER_LEN + chunk_size;
}

/* Build a 44-byte GSC1 stop control packet (flags = 2). */
static inline size_t xr_gsc1_build_stop_packet(uint8_t *dst, size_t dst_cap, uint32_t frame_id)
{
    if (!dst || dst_cap < XR_GSC1_HEADER_LEN || frame_id == 0u) return 0u;
    memset(dst, 0, XR_GSC1_HEADER_LEN);
    memcpy(dst, XR_GSC1_MAGIC, XR_GSC1_MAGIC_LEN);
    xr_gsc1_put_le32(dst + 8u, frame_id);
    xr_gsc1_put_le32(dst + 12u, XR_GSC1_FLAG_STOP);
    uint32_t header_crc = xr_gsc1_crc32(dst + 8u, 32u);
    xr_gsc1_put_le32(dst + 40u, header_crc);
    return XR_GSC1_HEADER_LEN;
}

/* Pack 1..max_packets GSC1 chunks from an in-progress frame into out_buf
 * (size <= out_cap), advancing *io_offset. Ensures the returned transfer length
 * is NEVER an exact multiple of 512 bytes (USB2-HS Bulk MPS), preventing
 * Windows usbser.sys ZLP stalls without ever needing a separate ZLP TRB. */
static inline size_t xr_gsc1_pack_bulk_trb(
    uint8_t *out_buf, size_t out_cap, uint32_t max_packets,
    uint32_t frame_id, uint32_t flags,
    uint16_t width, uint16_t height, uint32_t total, uint32_t frame_crc,
    const uint8_t *frame_rgb565, uint32_t *io_offset)
{
    if (!out_buf || !frame_rgb565 || !io_offset || *io_offset >= total || max_packets == 0u) {
        return 0u;
    }

    size_t packed = 0u;
    uint32_t count = 0u;
    while (*io_offset < total && count < max_packets) {
        uint32_t rem = total - *io_offset;
        uint32_t csz = (rem > XR_GSC1_MAX_CHUNK) ? XR_GSC1_MAX_CHUNK : rem;
        if (packed + XR_GSC1_HEADER_LEN + csz > out_cap) break;

        /* Avoid ending this TRB on an exact 512-byte multiple:
         * if this would be the last packet in the TRB and (packed + 44 + csz) % 512 == 0,
         * trim chunk by 4 bytes (leaving 4+ bytes for the next chunk) when csz > 4. */
        bool will_be_last = (count + 1u >= max_packets) ||
                            (rem <= XR_GSC1_MAX_CHUNK) ||
                            (packed + XR_GSC1_HEADER_LEN + csz + XR_GSC1_HEADER_LEN + 1u > out_cap);
        if (will_be_last && ((packed + XR_GSC1_HEADER_LEN + csz) % XR_USB_HS_MPS) == 0u) {
            if (csz > 4u) {
                csz -= 4u;
            } else if (packed > 0u) {
                /* Defer this tiny tail chunk to next TRB so current TRB stays non-512-aligned. */
                break;
            }
        }

        size_t pkt_len = xr_gsc1_build_chunk_packet(
            out_buf + packed, out_cap - packed,
            frame_id, flags, width, height, total, *io_offset, csz,
            frame_crc, frame_rgb565 + *io_offset);
        if (pkt_len == 0u) break;
        packed += pkt_len;
        *io_offset += csz;
        ++count;
    }
    return packed;
}

/* =========================================================================
 * Remote Screen & Input Command Parser + Lease State Machine
 * ========================================================================= */

typedef enum XrUsbCmdKind {
    XR_CMD_UNKNOWN = 0,
    XR_CMD_SCREEN_START,
    XR_CMD_SCREEN_STOP,
    XR_CMD_SCREEN_SNAPSHOT,
    XR_CMD_SCREEN_CONFIGURE,
    XR_CMD_INPUT_STATUS,
    XR_CMD_INPUT_TOUCH,
    XR_CMD_INPUT_BUTTON,
    XR_CMD_INPUT_RELEASE,
    XR_CMD_INPUT_KEEPALIVE
} XrUsbCmdKind;

typedef enum XrTouchAction {
    XR_TOUCH_DOWN = 0,
    XR_TOUCH_MOVE = 1,
    XR_TOUCH_UP = 2,
    XR_TOUCH_CANCEL = 3
} XrTouchAction;

typedef struct XrUsbParsedCmd {
    XrUsbCmdKind kind;
    uint32_t u0; /* configure: max_size | touch: XrTouchAction | button: btn_bit */
    uint32_t u1; /* configure: max_fps  | touch: x (0..65535)  | button: pressed (0/1) */
    uint32_t u2; /*                     | touch: y (0..65535) */
} XrUsbParsedCmd;

static inline bool xr_usb_parse_u32_tok(const char **p, uint32_t *out)
{
    const char *s = *p;
    while (*s == ' ' || *s == '\t') ++s;
    if (*s < '0' || *s > '9') return false;
    uint64_t v = 0ULL;
    while (*s >= '0' && *s <= '9') {
        v = v * 10ULL + (uint64_t)(*s - '0');
        if (v > 0xFFFFFFFFULL) return false;
        ++s;
    }
    if (*s != '\0' && *s != ' ' && *s != '\t') return false;
    *p = s;
    *out = (uint32_t)v;
    return true;
}

static inline bool xr_usb_is_end(const char *s)
{
    while (*s == ' ' || *s == '\t') ++s;
    return *s == '\0';
}

static inline bool xr_usb_match_tok(const char **p, const char *tok)
{
    const char *s = *p;
    while (*s == ' ' || *s == '\t') ++s;
    size_t len = strlen(tok);
    if (strncmp(s, tok, len) != 0) return false;
    char next = s[len];
    if (next != '\0' && next != ' ' && next != '\t') return false;
    *p = s + len;
    return true;
}

static inline bool xr_usb_cmd_parse(const char *line, XrUsbParsedCmd *out)
{
    if (!line || !out) return false;
    memset(out, 0, sizeof(*out));
    const char *p = line;
    while (*p == ' ' || *p == '\t') ++p;

    if (xr_usb_match_tok(&p, "screen.start") && xr_usb_is_end(p)) {
        out->kind = XR_CMD_SCREEN_START;
        return true;
    }
    p = line;
    if (xr_usb_match_tok(&p, "screen.stop") && xr_usb_is_end(p)) {
        out->kind = XR_CMD_SCREEN_STOP;
        return true;
    }
    p = line;
    if (xr_usb_match_tok(&p, "screen.snapshot") && xr_usb_is_end(p)) {
        out->kind = XR_CMD_SCREEN_SNAPSHOT;
        return true;
    }
    p = line;
    if (xr_usb_match_tok(&p, "screen.configure")) {
        uint32_t msz = 0u, fps = 0u;
        if (xr_usb_parse_u32_tok(&p, &msz) && xr_usb_parse_u32_tok(&p, &fps) && xr_usb_is_end(p)) {
            if (msz < XR_GSC1_MIN_CONFIG_SIZE || msz > XR_GSC1_MAX_CONFIG_SIZE ||
                fps < XR_GSC1_MIN_FPS || fps > XR_GSC1_MAX_FPS) {
                return false;
            }
            out->kind = XR_CMD_SCREEN_CONFIGURE;
            out->u0 = msz;
            out->u1 = fps;
            return true;
        }
        return false;
    }
    p = line;
    if (xr_usb_match_tok(&p, "input.status") && xr_usb_is_end(p)) {
        out->kind = XR_CMD_INPUT_STATUS;
        return true;
    }
    p = line;
    if (xr_usb_match_tok(&p, "input.release") && xr_usb_is_end(p)) {
        out->kind = XR_CMD_INPUT_RELEASE;
        return true;
    }
    p = line;
    if (xr_usb_match_tok(&p, "input.keepalive") && xr_usb_is_end(p)) {
        out->kind = XR_CMD_INPUT_KEEPALIVE;
        return true;
    }
    p = line;
    if (xr_usb_match_tok(&p, "input.touch")) {
        uint32_t act = 0u;
        if (xr_usb_match_tok(&p, "down"))        act = XR_TOUCH_DOWN;
        else if (xr_usb_match_tok(&p, "move"))   act = XR_TOUCH_MOVE;
        else if (xr_usb_match_tok(&p, "up"))     act = XR_TOUCH_UP;
        else if (xr_usb_match_tok(&p, "cancel")) act = XR_TOUCH_CANCEL;
        else return false;

        uint32_t x = 0u, y = 0u;
        if (!xr_usb_parse_u32_tok(&p, &x) || !xr_usb_parse_u32_tok(&p, &y) || !xr_usb_is_end(p)) {
            return false;
        }
        if (x > 65535u || y > 65535u) return false;
        out->kind = XR_CMD_INPUT_TOUCH;
        out->u0 = act;
        out->u1 = x;
        out->u2 = y;
        return true;
    }
    p = line;
    if (xr_usb_match_tok(&p, "input.button")) {
        uint32_t bit = 0u;
        if (xr_usb_match_tok(&p, "home"))            bit = XR_BTN_MASK_HOME;
        else if (xr_usb_match_tok(&p, "back"))       bit = XR_BTN_MASK_HOME;
        else if (xr_usb_match_tok(&p, "power"))      bit = XR_BTN_MASK_POWER;
        else if (xr_usb_match_tok(&p, "volumeup"))   bit = XR_BTN_MASK_VOL_UP;
        else if (xr_usb_match_tok(&p, "volumedown")) bit = XR_BTN_MASK_VOL_DOWN;
        else return false;

        uint32_t pressed = 0u;
        if (!xr_usb_parse_u32_tok(&p, &pressed) || !xr_usb_is_end(p) || pressed > 1u) {
            return false;
        }
        out->kind = XR_CMD_INPUT_BUTTON;
        out->u0 = bit;
        out->u1 = pressed;
        return true;
    }
    return false;
}

typedef struct XrRemoteInputState {
    bool     touch_active;
    int      touch_x;
    int      touch_y;
    uint8_t  btn_mask;
    uint64_t last_activity_us;
} XrRemoteInputState;

#define XR_INPUT_ACT_NONE          0u
#define XR_INPUT_ACT_TOUCH_DOWN    (1u << 0u)
#define XR_INPUT_ACT_TOUCH_UP      (1u << 1u)
#define XR_INPUT_ACT_BUTTONS       (1u << 2u)

static inline void xr_remote_input_init(XrRemoteInputState *st)
{
    memset(st, 0, sizeof(*st));
}

/* Map debug_screen.py 0..65535 coordinates linearly to ViolinHidInput 0..32767. */
static inline int xr_remote_coord_to_hid(uint32_t c)
{
    if (c > 65535u) c = 65535u;
    return (int)(c >> 1u);
}

static inline uint32_t xr_remote_input_apply_touch(XrRemoteInputState *st,
                                                   uint32_t action,
                                                   uint32_t x, uint32_t y,
                                                   uint64_t now_us)
{
    st->last_activity_us = now_us;
    if (action == XR_TOUCH_DOWN || action == XR_TOUCH_MOVE) {
        st->touch_active = true;
        st->touch_x = xr_remote_coord_to_hid(x);
        st->touch_y = xr_remote_coord_to_hid(y);
        return XR_INPUT_ACT_TOUCH_DOWN;
    }
    if (st->touch_active) {
        st->touch_active = false;
        return XR_INPUT_ACT_TOUCH_UP;
    }
    return XR_INPUT_ACT_NONE;
}

static inline uint32_t xr_remote_input_apply_button(XrRemoteInputState *st,
                                                    uint32_t btn_bit,
                                                    uint32_t pressed,
                                                    uint64_t now_us)
{
    st->last_activity_us = now_us;
    uint8_t next = st->btn_mask;
    if (pressed != 0u) next = (uint8_t)(next | (btn_bit & 0x0Fu));
    else next = (uint8_t)(next & ~(btn_bit & 0x0Fu));
    if (next != st->btn_mask) {
        st->btn_mask = next;
        return XR_INPUT_ACT_BUTTONS;
    }
    return XR_INPUT_ACT_NONE;
}

static inline void xr_remote_input_keepalive(XrRemoteInputState *st, uint64_t now_us)
{
    st->last_activity_us = now_us;
}

static inline uint32_t xr_remote_input_release_all(XrRemoteInputState *st)
{
    uint32_t act = XR_INPUT_ACT_NONE;
    if (st->touch_active) {
        st->touch_active = false;
        act |= XR_INPUT_ACT_TOUCH_UP;
    }
    if (st->btn_mask != 0u) {
        st->btn_mask = 0u;
        act |= XR_INPUT_ACT_BUTTONS;
    }
    return act;
}

static inline uint32_t xr_remote_input_check_lease(XrRemoteInputState *st, uint64_t now_us)
{
    if (!st->touch_active && st->btn_mask == 0u) return XR_INPUT_ACT_NONE;
    if (now_us >= st->last_activity_us &&
        (now_us - st->last_activity_us) >= XR_REMOTE_INPUT_LEASE_US) {
        return xr_remote_input_release_all(st);
    }
    return XR_INPUT_ACT_NONE;
}

/* =========================================================================
 * Physical + Remote Input Multiplexers (race-free source separation)
 * ========================================================================= */

typedef struct XrTouchMuxState {
    unsigned phys_count;
    int      phys_ids[XR_TOUCH_MUX_MAX_SLOTS];
    int      phys_xs[XR_TOUCH_MUX_MAX_SLOTS];
    int      phys_ys[XR_TOUCH_MUX_MAX_SLOTS];
    unsigned remote_count;
    int      remote_ids[XR_TOUCH_MUX_MAX_SLOTS];
    int      remote_xs[XR_TOUCH_MUX_MAX_SLOTS];
    int      remote_ys[XR_TOUCH_MUX_MAX_SLOTS];
} XrTouchMuxState;

static inline void xr_touch_mux_init(XrTouchMuxState *m)
{
    memset(m, 0, sizeof(*m));
}

static inline void xr_touch_mux_update_phys(XrTouchMuxState *m, unsigned count,
                                            const int *ids, const int *xs, const int *ys)
{
    if (count > XR_TOUCH_MUX_MAX_SLOTS) count = XR_TOUCH_MUX_MAX_SLOTS;
    if (!ids || !xs || !ys) count = 0u;
    m->phys_count = count;
    for (unsigned i = 0u; i < count; ++i) {
        m->phys_ids[i] = ids[i];
        m->phys_xs[i] = xs[i];
        m->phys_ys[i] = ys[i];
    }
}

static inline void xr_touch_mux_update_remote(XrTouchMuxState *m, unsigned count,
                                              const int *ids, const int *xs, const int *ys)
{
    if (count > XR_TOUCH_MUX_MAX_SLOTS) count = XR_TOUCH_MUX_MAX_SLOTS;
    if (!ids || !xs || !ys) count = 0u;
    m->remote_count = count;
    for (unsigned i = 0u; i < count; ++i) {
        m->remote_ids[i] = ids[i];
        m->remote_xs[i] = xs[i];
        m->remote_ys[i] = ys[i];
    }
}

static inline unsigned xr_touch_mux_collect(const XrTouchMuxState *m,
                                            int *out_ids, int *out_xs, int *out_ys,
                                            unsigned max_slots)
{
    if (max_slots > XR_TOUCH_MUX_MAX_SLOTS) max_slots = XR_TOUCH_MUX_MAX_SLOTS;
    unsigned n = 0u;
    for (unsigned i = 0u; i < m->phys_count && n < max_slots; ++i, ++n) {
        out_ids[n] = m->phys_ids[i];
        out_xs[n] = m->phys_xs[i];
        out_ys[n] = m->phys_ys[i];
    }
    for (unsigned i = 0u; i < m->remote_count && n < max_slots; ++i, ++n) {
        out_ids[n] = m->remote_ids[i];
        out_xs[n] = m->remote_xs[i];
        out_ys[n] = m->remote_ys[i];
    }
    return n;
}

typedef struct XrButtonMuxState {
    uint8_t phys_mask;
    uint8_t remote_mask;
} XrButtonMuxState;

static inline void xr_btn_mux_init(XrButtonMuxState *m)
{
    memset(m, 0, sizeof(*m));
}

static inline uint8_t xr_btn_mux_update_phys(XrButtonMuxState *m, uint8_t phys_mask)
{
    m->phys_mask = (uint8_t)(phys_mask & 0x0Fu);
    return (uint8_t)((m->phys_mask | m->remote_mask) & 0x0Fu);
}

static inline uint8_t xr_btn_mux_update_remote(XrButtonMuxState *m, uint8_t remote_mask)
{
    m->remote_mask = (uint8_t)(remote_mask & 0x0Fu);
    return (uint8_t)((m->phys_mask | m->remote_mask) & 0x0Fu);
}

#ifdef __cplusplus
}
#endif

#endif /* XRING_USB_SCREEN_CORE_H */
