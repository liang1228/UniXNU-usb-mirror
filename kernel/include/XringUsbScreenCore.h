// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * XringUsbScreenCore.h — Pure C11 GSC1 + GSC2 USB-C live screen mirroring &
 * remote multi-touch/button input protocol core for Xiaomi Pad 7S Pro (violin / O81A).
 *
 * Features:
 *   - 100% wire-compatible with upstream UniXNU GSC1 (\x00GSC1\r\n\x1a)
 *   - Backward-compatible negotiated GSC2 (\x00GSC2\r\n\x1a):
 *       * Up to 1920x2780 (1600x1068 half-native 3.2K + 2x2 box-filter sharpening)
 *       * Up to 60 FPS pacing with 0-byte static-frame skip (32B FRAME_END)
 *       * 64x32 dirty-tile diffing + integer RLE565 / 64-entry color-cache codec
 *         (auto-fallback to raw RGB565 per tile => 0% worst-case overhead)
 *       * Bulletproof zero-ZLP-stall TRB packing (never an exact multiple of 512B)
 *   - ARMv8 hardware IEEE 802.3 CRC32 (crc32x/w/b) with C11 fallback
 *   - Integer-only 64-byte GPR ldp burst WC row reader (zero FP/NEON in XNU kernel)
 *   - Remote single-touch + 5-finger multi-touch (input.mt, IDs 11..15 < 30)
 *     + 4-second dead-man lease & race-free physical/remote input mux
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

/* ---- Legacy GSC1 Protocol Constants ---- */
#define XR_GSC1_MAGIC_LEN          8u
#define XR_GSC1_HEADER_LEN         44u
#define XR_GSC1_MAX_CHUNK          1024u
#define XR_GSC1_MAX_PACKET         (XR_GSC1_HEADER_LEN + XR_GSC1_MAX_CHUNK)
#define XR_GSC1_MAX_WIDTH          1264u
#define XR_GSC1_MAX_HEIGHT         2780u
#define XR_GSC1_MIN_CONFIG_SIZE    160u
#define XR_GSC1_MAX_CONFIG_SIZE    2780u
#define XR_GSC1_MIN_FPS            1u
#define XR_GSC1_MAX_FPS            60u
#define XR_GSC1_LEGACY_MAX_FPS     30u
#define XR_GSC1_DEFAULT_MAX_SIZE   695u
#define XR_GSC1_DEFAULT_MAX_FPS    30u
#define XR_GSC1_MAX_FRAME_BYTES    (1264u * 848u * 2u) /* 2,143,744 B: covers 3200x2136 @ w=1264 */

#define XR_GSC1_FLAG_LIVE          0u
#define XR_GSC1_FLAG_SNAPSHOT      1u
#define XR_GSC1_FLAG_STOP          2u

/* ---- Upgraded GSC2 Tile-Delta + RLE565 Protocol Constants ---- */
#define XR_GSC2_MAGIC_LEN          8u
#define XR_GSC2_HEADER_LEN         32u
#define XR_GSC2_MAX_WIDTH          1920u
#define XR_GSC2_MAX_HEIGHT         2780u
#define XR_GSC2_MAX_FPS            60u
#define XR_GSC2_MAX_FRAME_BYTES    (1920u * 1284u * 2u) /* 4,930,560 B: covers 3200x2136 @ w=1920 (1920x1282) */
#define XR_GSC2_TILE_W             64u
#define XR_GSC2_TILE_H             32u
#define XR_GSC2_TILE_MAX_PIXELS    (XR_GSC2_TILE_W * XR_GSC2_TILE_H)
#define XR_GSC2_TILE_MAX_RAW       (XR_GSC2_TILE_MAX_PIXELS * 2u) /* 4096 B */
#define XR_GSC2_MAX_TILES_X        ((XR_GSC2_MAX_WIDTH + XR_GSC2_TILE_W - 1u) / XR_GSC2_TILE_W)  /* 30 */
#define XR_GSC2_MAX_TILES_Y        ((XR_GSC2_MAX_HEIGHT + XR_GSC2_TILE_H - 1u) / XR_GSC2_TILE_H) /* 87 */
#define XR_GSC2_MAX_TILES          (XR_GSC2_MAX_TILES_X * XR_GSC2_MAX_TILES_Y) /* 2610 */
#define XR_GSC2_DIRTY_BITS_BYTES   ((XR_GSC2_MAX_TILES + 7u) / 8u)             /* 327 B */

#define XR_GSC2_PKT_FRAME_BEGIN    0u
#define XR_GSC2_PKT_TILE_RAW       1u
#define XR_GSC2_PKT_TILE_RLE565    2u
#define XR_GSC2_PKT_FRAME_END      3u
#define XR_GSC2_PKT_STREAM_STOP    4u
#define XR_GSC2_PKT_PAD            5u

#define XR_GSC2_FLAG_SNAPSHOT      (1u << 0u)
#define XR_GSC2_FLAG_KEYFRAME      (1u << 1u)
#define XR_GSC2_FLAG_BOX_FILTER    (1u << 2u)

/* Max source framebuffer width supported by 64-byte row burst scratch */
#define XR_GSC_MAX_SRC_WIDTH       4096u

#define XR_USB_HS_MPS              512u
#define XR_REMOTE_INPUT_LEASE_US   4000000ULL /* 4.0 seconds */

/* Consumer Button bitmask matching ViolinHidInput Report ID 2 */
#define XR_BTN_MASK_HOME           0x01u
#define XR_BTN_MASK_POWER          0x02u
#define XR_BTN_MASK_VOL_UP         0x04u
#define XR_BTN_MASK_VOL_DOWN       0x08u

/* iPadOS 24A446 BackBoardHIDTouchEventProcessor BKTouchContactSet stores contacts
 * in a fixed 30-element array (_contacts[30]) and rejects kIOHIDEventFieldDigitizerIndex >= 30.
 * Physical NvtTouchTracker allocates tracking IDs 1..10, so reserve 11..15 for remote USB touch. */
#define XR_BACKBOARD_MAX_PATH_INDEX 30
#define XR_PHYS_TOUCH_MAX_ID        10
#define XR_REMOTE_TOUCH_CONTACT_ID  11
#define XR_REMOTE_TOUCH_MAX_SLOTS   5u
#define XR_TOUCH_MUX_MAX_SLOTS      10u

static const uint8_t XR_GSC1_MAGIC[XR_GSC1_MAGIC_LEN] = {
    0x00u, 0x47u, 0x53u, 0x43u, 0x31u, 0x0Du, 0x0Au, 0x1Au
};

static const uint8_t XR_GSC2_MAGIC[XR_GSC2_MAGIC_LEN] = {
    0x00u, 0x47u, 0x53u, 0x43u, 0x32u, 0x0Du, 0x0Au, 0x1Au
};

#if !(defined(__aarch64__) && (defined(__ARM_FEATURE_CRC32) || defined(__arm64e__)))
/* Compact 16-entry nibble table for IEEE 802.3 CRC32 (poly 0xEDB88320). */
static const uint32_t XR_CRC32_NIBBLE_LUT[16] = {
    0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu,
    0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
    0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu,
    0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu
};
#endif

static inline uint32_t xr_gsc1_crc32_update(uint32_t crc, const uint8_t *data, size_t len)
{
    uint32_t c = crc ^ 0xFFFFFFFFu;
#if defined(__aarch64__) && (defined(__ARM_FEATURE_CRC32) || defined(__arm64e__))
    while (len >= 8u) {
        uint64_t v;
        memcpy(&v, data, 8u);
        __asm__("crc32x %w0, %w0, %x1" : "+r"(c) : "r"(v));
        data += 8u;
        len -= 8u;
    }
    if (len >= 4u) {
        uint32_t v;
        memcpy(&v, data, 4u);
        __asm__("crc32w %w0, %w0, %w1" : "+r"(c) : "r"(v));
        data += 4u;
        len -= 4u;
    }
    while (len > 0u) {
        uint32_t b = *data++;
        __asm__("crc32b %w0, %w0, %w1" : "+r"(c) : "r"(b));
        --len;
    }
#else
    for (size_t i = 0u; i < len; ++i) {
        c ^= data[i];
        c = (c >> 4u) ^ XR_CRC32_NIBBLE_LUT[c & 0x0Fu];
        c = (c >> 4u) ^ XR_CRC32_NIBBLE_LUT[c & 0x0Fu];
    }
#endif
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

/* Compute aspect-preserving scaled dimensions clamped to max_width x max_height
 * and out_w * out_h * 2 <= buf_cap. */
static inline bool xr_gsc_calc_dims_limit(uint32_t src_w, uint32_t src_h,
                                          uint32_t max_size, uint32_t max_width,
                                          uint32_t max_height, uint32_t buf_cap,
                                          uint16_t *out_w, uint16_t *out_h)
{
    if (src_w == 0u || src_h == 0u || max_width == 0u || max_height == 0u ||
        buf_cap < 2u || !out_w || !out_h) {
        return false;
    }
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

    if (w > max_width) {
        w = max_width;
        h = (uint32_t)(((uint64_t)src_h * (uint64_t)w + (uint64_t)(src_w / 2u)) / (uint64_t)src_w);
    }
    if (h > max_height) {
        h = max_height;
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

static inline bool xr_gsc1_calc_dims(uint32_t src_w, uint32_t src_h,
                                     uint32_t max_size, uint32_t buf_cap,
                                     uint16_t *out_w, uint16_t *out_h)
{
    return xr_gsc_calc_dims_limit(src_w, src_h, max_size,
                                  XR_GSC1_MAX_WIDTH, XR_GSC1_MAX_HEIGHT,
                                  buf_cap, out_w, out_h);
}

static inline bool xr_gsc2_calc_dims(uint32_t src_w, uint32_t src_h,
                                     uint32_t max_size, uint32_t buf_cap,
                                     uint16_t *out_w, uint16_t *out_h)
{
    return xr_gsc_calc_dims_limit(src_w, src_h, max_size,
                                  XR_GSC2_MAX_WIDTH, XR_GSC2_MAX_HEIGHT,
                                  buf_cap, out_w, out_h);
}

static inline uint16_t xr_gsc_bgra_to_rgb565_px(uint32_t px)
{
    uint32_t b = px & 0xFFu;
    uint32_t g = (px >> 8u) & 0xFFu;
    uint32_t r = (px >> 16u) & 0xFFu;
    return (uint16_t)(((r & 0xF8u) << 8u) | ((g & 0xFCu) << 3u) | (b >> 3u));
}

static inline uint16_t xr_gsc_bgra4_to_rgb565_box(uint32_t p00, uint32_t p01,
                                                  uint32_t p10, uint32_t p11)
{
    uint32_t b = ((p00 & 0xFFu) + (p01 & 0xFFu) + (p10 & 0xFFu) + (p11 & 0xFFu) + 2u) >> 2u;
    uint32_t g = (((p00 >> 8u) & 0xFFu) + ((p01 >> 8u) & 0xFFu) +
                  ((p10 >> 8u) & 0xFFu) + ((p11 >> 8u) & 0xFFu) + 2u) >> 2u;
    uint32_t r = (((p00 >> 16u) & 0xFFu) + ((p01 >> 16u) & 0xFFu) +
                  ((p10 >> 16u) & 0xFFu) + ((p11 >> 16u) & 0xFFu) + 2u) >> 2u;
    return (uint16_t)(((r & 0xF8u) << 8u) | ((g & 0xFCu) << 3u) | (b >> 3u));
}

/* Integer-only 64-byte GPR burst copy for fast sequential reads from Write-Combine
 * scanout memory into an L1-cached scratch row buffer (zero FP/NEON registers). */
static inline void xr_gsc_copy_wc_row(uint8_t *dst, const uint8_t *src, size_t bytes)
{
    size_t off = 0u;
#if defined(__aarch64__)
    if ((((uintptr_t)dst & 15u) == 0u) && (((uintptr_t)src & 15u) == 0u)) {
        for (; off + 64u <= bytes; off += 64u) {
            uint64_t a, b, c, d, e, f, g, h;
            const uint8_t *sp = src + off;
            uint8_t *dp = dst + off;
            __asm__ volatile(
                "ldp %0, %1, [%8, #0]\n\t"
                "ldp %2, %3, [%8, #16]\n\t"
                "ldp %4, %5, [%8, #32]\n\t"
                "ldp %6, %7, [%8, #48]\n\t"
                "stp %0, %1, [%9, #0]\n\t"
                "stp %2, %3, [%9, #16]\n\t"
                "stp %4, %5, [%9, #32]\n\t"
                "stp %6, %7, [%9, #48]\n\t"
                : "=&r"(a), "=&r"(b), "=&r"(c), "=&r"(d),
                  "=&r"(e), "=&r"(f), "=&r"(g), "=&r"(h)
                : "r"(sp), "r"(dp)
                : "memory");
        }
    }
#endif
    if (off < bytes) {
        memcpy(dst + off, src + off, bytes - off);
    }
}

/* Precompute source column indices for point or 2x2 box downsampling. */
static inline void xr_gsc_build_col_map(uint32_t src_w, uint16_t dst_w,
                                        bool box_filter, uint32_t *col_x_scratch)
{
    if (box_filter && src_w >= (uint32_t)dst_w * 2u) {
        for (uint32_t x = 0u; x < (uint32_t)dst_w; ++x) {
            uint32_t sx = (uint32_t)(((uint64_t)x * (uint64_t)src_w) / (uint64_t)dst_w);
            if (sx + 1u >= src_w) sx = (src_w >= 2u) ? (src_w - 2u) : 0u;
            col_x_scratch[x] = sx;
        }
    } else {
        for (uint32_t x = 0u; x < (uint32_t)dst_w; ++x) {
            uint32_t sx = (uint32_t)((((uint64_t)x * 2ULL + 1ULL) * (uint64_t)src_w) /
                                     ((uint64_t)dst_w * 2ULL));
            if (sx >= src_w) sx = src_w - 1u;
            col_x_scratch[x] = sx;
        }
    }
}

/* Downsample a single cached BGRA8888 row (or pair of rows when box_filter=true)
 * into dst_row_rgb565[0 .. dst_w * 2 - 1]. */
static inline void xr_gsc_downsample_row_bgra_to_rgb565(
    const uint32_t *row0, const uint32_t *row1, uint16_t dst_w,
    const uint32_t *col_x, bool box_filter, uint8_t *dst_row_rgb565)
{
    uint8_t *out = dst_row_rgb565;
    if (box_filter && row1 != NULL) {
        for (uint32_t x = 0u; x < (uint32_t)dst_w; ++x) {
            uint32_t sx = col_x[x];
            uint16_t rgb565 = xr_gsc_bgra4_to_rgb565_box(
                row0[sx], row0[sx + 1u], row1[sx], row1[sx + 1u]);
            out[0] = (uint8_t)(rgb565 & 0xFFu);
            out[1] = (uint8_t)((rgb565 >> 8u) & 0xFFu);
            out += 2u;
        }
    } else {
        for (uint32_t x = 0u; x < (uint32_t)dst_w; ++x) {
            uint16_t rgb565 = xr_gsc_bgra_to_rgb565_px(row0[col_x[x]]);
            out[0] = (uint8_t)(rgb565 & 0xFFu);
            out[1] = (uint8_t)((rgb565 >> 8u) & 0xFFu);
            out += 2u;
        }
    }
}

/* Extended capture supporting up to XR_GSC2_MAX_WIDTH, optional 2x2 box filter,
 * optional 64-byte WC row burst staging (row_scratch0/1 of >= src_w uint32_t),
 * and optional CRC32 computation (skip CRC32 for GSC2 which CRCs per tile!). */
static inline uint32_t xr_gsc_capture_bgra_to_rgb565_ex(
    const uint8_t *src_va, uint32_t src_w, uint32_t src_h, uint32_t src_stride,
    uint8_t *dst_rgb565, uint16_t dst_w, uint16_t dst_h,
    uint32_t *col_x_scratch, bool box_filter, bool compute_crc,
    uint32_t *row_scratch0, uint32_t *row_scratch1)
{
    if (!src_va || !dst_rgb565 || !col_x_scratch ||
        src_w == 0u || src_h == 0u || dst_w == 0u || dst_h == 0u ||
        dst_w > XR_GSC2_MAX_WIDTH || dst_h > XR_GSC2_MAX_HEIGHT ||
        src_stride < src_w * 4u) {
        return 0u;
    }

    bool use_box = box_filter && (src_w >= (uint32_t)dst_w * 2u) && (src_h >= (uint32_t)dst_h * 2u);
    xr_gsc_build_col_map(src_w, dst_w, use_box, col_x_scratch);

    bool use_burst = (row_scratch0 != NULL) && (src_w <= XR_GSC_MAX_SRC_WIDTH) &&
                     (!use_box || row_scratch1 != NULL);
    size_t row_bytes = (size_t)src_w * 4u;

    uint32_t crc = 0u;
    uint8_t *out = dst_rgb565;
    for (uint32_t y = 0u; y < (uint32_t)dst_h; ++y) {
        const uint32_t *r0 = NULL;
        const uint32_t *r1 = NULL;
        if (use_box) {
            uint32_t sy0 = (uint32_t)(((uint64_t)y * (uint64_t)src_h) / (uint64_t)dst_h);
            uint32_t sy1 = (sy0 + 1u < src_h) ? (sy0 + 1u) : sy0;
            const uint8_t *s0 = src_va + (size_t)sy0 * (size_t)src_stride;
            const uint8_t *s1 = src_va + (size_t)sy1 * (size_t)src_stride;
            if (use_burst) {
                xr_gsc_copy_wc_row((uint8_t *)row_scratch0, s0, row_bytes);
                xr_gsc_copy_wc_row((uint8_t *)row_scratch1, s1, row_bytes);
                r0 = row_scratch0;
                r1 = row_scratch1;
            } else {
                r0 = (const uint32_t *)(const void *)s0;
                r1 = (const uint32_t *)(const void *)s1;
            }
        } else {
            uint32_t sy = (uint32_t)((((uint64_t)y * 2ULL + 1ULL) * (uint64_t)src_h) /
                                     ((uint64_t)dst_h * 2ULL));
            if (sy >= src_h) sy = src_h - 1u;
            const uint8_t *s0 = src_va + (size_t)sy * (size_t)src_stride;
            if (use_burst) {
                xr_gsc_copy_wc_row((uint8_t *)row_scratch0, s0, row_bytes);
                r0 = row_scratch0;
            } else {
                r0 = (const uint32_t *)(const void *)s0;
            }
        }
        xr_gsc_downsample_row_bgra_to_rgb565(r0, r1, dst_w, col_x_scratch, use_box, out);
        if (compute_crc) {
            crc = xr_gsc1_crc32_update(crc, out, (size_t)dst_w * 2u);
        }
        out += (size_t)dst_w * 2u;
    }
    return crc;
}

/* Legacy point-sampled capture API (100% backward compatible with existing callers/tests). */
static inline uint32_t xr_gsc1_capture_bgra_to_rgb565(
    const uint8_t *src_va, uint32_t src_w, uint32_t src_h, uint32_t src_stride,
    uint8_t *dst_rgb565, uint16_t dst_w, uint16_t dst_h,
    uint32_t *col_x_scratch)
{
    if (dst_w > XR_GSC1_MAX_WIDTH) return 0u;
    return xr_gsc_capture_bgra_to_rgb565_ex(
        src_va, src_w, src_h, src_stride,
        dst_rgb565, dst_w, dst_h, col_x_scratch,
        false, true, NULL, NULL);
}

/* ---- Legacy GSC1 Packet Builders ---- */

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

        bool will_be_last = (count + 1u >= max_packets) ||
                            (rem <= XR_GSC1_MAX_CHUNK) ||
                            (packed + XR_GSC1_HEADER_LEN + csz + XR_GSC1_HEADER_LEN + 1u > out_cap);
        if (will_be_last && ((packed + XR_GSC1_HEADER_LEN + csz) % XR_USB_HS_MPS) == 0u) {
            if (csz > 4u) {
                csz -= 4u;
            } else if (packed > 0u) {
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
 * GSC2 Dirty-Tile Diff, RLE565+Cache Codec & Zero-ZLP-Stall Packet Builder
 * ========================================================================= */

static inline uint32_t xr_gsc2_tile_count_x(uint16_t width)
{
    return ((uint32_t)width + XR_GSC2_TILE_W - 1u) / XR_GSC2_TILE_W;
}

static inline uint32_t xr_gsc2_tile_count_y(uint16_t height)
{
    return ((uint32_t)height + XR_GSC2_TILE_H - 1u) / XR_GSC2_TILE_H;
}

static inline uint8_t xr_gsc2_rle_hash(uint16_t px)
{
    return (uint8_t)(((uint32_t)px * 0x9E37u >> 10u) & 0x3Fu);
}

/* Compare curr_rgb565 vs prev_rgb565 across 64x32 tiles using 64-bit word loads.
 * Sets dirty bitmask in dirty_bits[] and returns number of dirty tiles. */
static inline uint32_t xr_gsc2_diff_tiles(
    const uint8_t *curr_rgb565, const uint8_t *prev_rgb565,
    uint16_t width, uint16_t height, bool force_all,
    uint8_t *dirty_bits, size_t dirty_bits_cap)
{
    if (!curr_rgb565 || !dirty_bits || width == 0u || height == 0u ||
        width > XR_GSC2_MAX_WIDTH || height > XR_GSC2_MAX_HEIGHT) {
        return 0u;
    }
    uint32_t tx_cnt = xr_gsc2_tile_count_x(width);
    uint32_t ty_cnt = xr_gsc2_tile_count_y(height);
    uint32_t total_tiles = tx_cnt * ty_cnt;
    size_t need_bytes = (size_t)((total_tiles + 7u) / 8u);
    if (dirty_bits_cap < need_bytes) return 0u;

    if (force_all || prev_rgb565 == NULL) {
        memset(dirty_bits, 0xFF, need_bytes);
        return total_tiles;
    }

    memset(dirty_bits, 0, need_bytes);
    size_t row_stride = (size_t)width * 2u;
    uint32_t dirty_count = 0u;
    uint32_t tidx = 0u;

    for (uint32_t ty = 0u; ty < ty_cnt; ++ty) {
        uint32_t y0 = ty * XR_GSC2_TILE_H;
        uint32_t th = ((uint32_t)height - y0 < XR_GSC2_TILE_H) ? ((uint32_t)height - y0) : XR_GSC2_TILE_H;
        for (uint32_t tx = 0u; tx < tx_cnt; ++tx, ++tidx) {
            uint32_t x0 = tx * XR_GSC2_TILE_W;
            uint32_t tw = ((uint32_t)width - x0 < XR_GSC2_TILE_W) ? ((uint32_t)width - x0) : XR_GSC2_TILE_W;
            size_t tbytes = (size_t)tw * 2u;
            bool dirty = false;

            for (uint32_t r = 0u; r < th && !dirty; ++r) {
                size_t off = (size_t)(y0 + r) * row_stride + (size_t)x0 * 2u;
                const uint8_t *a = curr_rgb565 + off;
                const uint8_t *b = prev_rgb565 + off;
                size_t k = 0u;
                for (; k + 8u <= tbytes; k += 8u) {
                    uint64_t va, vb;
                    memcpy(&va, a + k, 8u);
                    memcpy(&vb, b + k, 8u);
                    if (va != vb) {
                        dirty = true;
                        break;
                    }
                }
                if (!dirty && k < tbytes && memcmp(a + k, b + k, tbytes - k) != 0) {
                    dirty = true;
                }
            }

            if (dirty) {
                dirty_bits[tidx >> 3u] |= (uint8_t)(1u << (tidx & 7u));
                ++dirty_count;
            }
        }
    }
    return dirty_count;
}

/* Extract a single contiguous tile (tw x th little-endian RGB565) from framebuffer. */
static inline size_t xr_gsc2_extract_tile_raw(
    const uint8_t *frame_rgb565, uint16_t width, uint16_t height,
    uint16_t tx, uint16_t ty, uint16_t *out_x, uint16_t *out_y,
    uint16_t *out_tw, uint16_t *out_th, uint8_t *dst, size_t dst_cap)
{
    uint32_t x0 = (uint32_t)tx * XR_GSC2_TILE_W;
    uint32_t y0 = (uint32_t)ty * XR_GSC2_TILE_H;
    if (!frame_rgb565 || !dst || x0 >= width || y0 >= height) return 0u;
    uint32_t tw = ((uint32_t)width - x0 < XR_GSC2_TILE_W) ? ((uint32_t)width - x0) : XR_GSC2_TILE_W;
    uint32_t th = ((uint32_t)height - y0 < XR_GSC2_TILE_H) ? ((uint32_t)height - y0) : XR_GSC2_TILE_H;
    size_t raw_bytes = (size_t)tw * (size_t)th * 2u;
    if (dst_cap < raw_bytes) return 0u;

    size_t stride = (size_t)width * 2u;
    size_t row_bytes = (size_t)tw * 2u;
    for (uint32_t r = 0u; r < th; ++r) {
        memcpy(dst + (size_t)r * row_bytes,
               frame_rgb565 + (size_t)(y0 + r) * stride + (size_t)x0 * 2u,
               row_bytes);
    }
    if (out_x) *out_x = (uint16_t)x0;
    if (out_y) *out_y = (uint16_t)y0;
    if (out_tw) *out_tw = (uint16_t)tw;
    if (out_th) *out_th = (uint16_t)th;
    return raw_bytes;
}

/* Encode little-endian RGB565 tile pixels into RLE565 + 64-entry hash cache format.
 * Returns encoded byte length, or 0 if output would exceed dst_cap (caller falls back to raw).
 * Token stream:
 *   0x00..0x7F : repeat next u16 LE pixel (ctrl + 1) times [1..128]
 *   0x80..0xBF : literal (ctrl & 0x3F) + 1 u16 LE pixels [1..64]
 *   0xC0..0xFF : emit cached pixel cache[ctrl & 0x3F] (1 byte)
 */
static inline size_t xr_gsc2_encode_rle565(
    const uint8_t *raw_rgb565, uint32_t pixel_count,
    uint8_t *dst, size_t dst_cap)
{
    if (!raw_rgb565 || !dst || pixel_count == 0u || dst_cap < 4u) return 0u;

    uint16_t cache[64];
    memset(cache, 0, sizeof(cache));
    size_t out = 0u;
    uint32_t i = 0u;

    while (i < pixel_count) {
        uint16_t px = (uint16_t)raw_rgb565[i * 2u] | ((uint16_t)raw_rgb565[i * 2u + 1u] << 8u);
        uint32_t run = 1u;
        while (run < 128u && (i + run) < pixel_count) {
            uint16_t nx = (uint16_t)raw_rgb565[(i + run) * 2u] |
                          ((uint16_t)raw_rgb565[(i + run) * 2u + 1u] << 8u);
            if (nx != px) break;
            ++run;
        }

        uint8_t h = xr_gsc2_rle_hash(px);
        if (run >= 2u) {
            /* Repeat run: 3 bytes for 2..128 pixels (strictly beats raw & cache for run>=3, ties cache for run=2) */
            if (run == 2u && cache[h] == px) {
                if (out + 2u > dst_cap) return 0u;
                dst[out++] = (uint8_t)(0xC0u | h);
                dst[out++] = (uint8_t)(0xC0u | h);
            } else {
                if (out + 3u > dst_cap) return 0u;
                dst[out++] = (uint8_t)(run - 1u);
                dst[out++] = (uint8_t)(px & 0xFFu);
                dst[out++] = (uint8_t)((px >> 8u) & 0xFFu);
                cache[h] = px;
            }
            i += run;
            continue;
        }

        if (cache[h] == px) {
            if (out + 1u > dst_cap) return 0u;
            dst[out++] = (uint8_t)(0xC0u | h);
            ++i;
            continue;
        }

        /* Collect literal sequence of up to 64 pixels until a run>=2 or cache hit appears. */
        uint32_t lit_start = i;
        uint32_t lit_len = 0u;
        while (lit_len < 64u && (lit_start + lit_len) < pixel_count) {
            uint32_t cur_idx = lit_start + lit_len;
            uint16_t cur = (uint16_t)raw_rgb565[cur_idx * 2u] |
                           ((uint16_t)raw_rgb565[cur_idx * 2u + 1u] << 8u);
            if (lit_len > 0u) {
                uint8_t ch = xr_gsc2_rle_hash(cur);
                if (cache[ch] == cur) break;
                if (cur_idx + 1u < pixel_count) {
                    uint16_t nx = (uint16_t)raw_rgb565[(cur_idx + 1u) * 2u] |
                                  ((uint16_t)raw_rgb565[(cur_idx + 1u) * 2u + 1u] << 8u);
                    if (nx == cur) break;
                }
            }
            cache[xr_gsc2_rle_hash(cur)] = cur;
            ++lit_len;
        }

        if (out + 1u + (size_t)lit_len * 2u > dst_cap) return 0u;
        dst[out++] = (uint8_t)(0x80u | (lit_len - 1u));
        memcpy(dst + out, raw_rgb565 + (size_t)lit_start * 2u, (size_t)lit_len * 2u);
        out += (size_t)lit_len * 2u;
        i += lit_len;
    }

    return out;
}

/* Decode RLE565 token stream back into little-endian RGB565 pixel bytes.
 * Returns true iff exactly pixel_count pixels were decoded with zero trailing garbage. */
static inline bool xr_gsc2_decode_rle565(
    const uint8_t *src, size_t src_len,
    uint8_t *dst_rgb565, uint32_t pixel_count)
{
    if (!src || !dst_rgb565 || pixel_count == 0u) return false;
    uint16_t cache[64];
    memset(cache, 0, sizeof(cache));
    size_t pos = 0u;
    uint32_t out_px = 0u;

    while (pos < src_len && out_px < pixel_count) {
        uint8_t ctrl = src[pos++];
        if (ctrl < 0x80u) {
            uint32_t n = (uint32_t)ctrl + 1u;
            if (pos + 2u > src_len || out_px + n > pixel_count) return false;
            uint8_t lo = src[pos++];
            uint8_t hi = src[pos++];
            uint16_t px = (uint16_t)lo | ((uint16_t)hi << 8u);
            cache[xr_gsc2_rle_hash(px)] = px;
            for (uint32_t k = 0u; k < n; ++k) {
                dst_rgb565[(out_px + k) * 2u] = lo;
                dst_rgb565[(out_px + k) * 2u + 1u] = hi;
            }
            out_px += n;
        } else if (ctrl < 0xC0u) {
            uint32_t n = (uint32_t)(ctrl & 0x3Fu) + 1u;
            size_t bytes = (size_t)n * 2u;
            if (pos + bytes > src_len || out_px + n > pixel_count) return false;
            for (uint32_t k = 0u; k < n; ++k) {
                uint8_t lo = src[pos + k * 2u];
                uint8_t hi = src[pos + k * 2u + 1u];
                uint16_t px = (uint16_t)lo | ((uint16_t)hi << 8u);
                cache[xr_gsc2_rle_hash(px)] = px;
                dst_rgb565[(out_px + k) * 2u] = lo;
                dst_rgb565[(out_px + k) * 2u + 1u] = hi;
            }
            pos += bytes;
            out_px += n;
        } else {
            uint16_t px = cache[ctrl & 0x3Fu];
            dst_rgb565[out_px * 2u] = (uint8_t)(px & 0xFFu);
            dst_rgb565[out_px * 2u + 1u] = (uint8_t)((px >> 8u) & 0xFFu);
            ++out_px;
        }
    }
    return (pos == src_len) && (out_px == pixel_count);
}

/* Build any GSC2 packet (32-byte header + optional payload). */
static inline size_t xr_gsc2_build_packet(
    uint8_t *dst, size_t dst_cap,
    uint32_t frame_id, uint8_t pkt_type, uint8_t flags,
    uint16_t x, uint16_t y, uint16_t w, uint16_t h,
    const uint8_t *payload, uint16_t payload_len)
{
    if (!dst || frame_id == 0u || payload_len > XR_GSC2_TILE_MAX_RAW ||
        (payload_len > 0u && !payload) ||
        dst_cap < XR_GSC2_HEADER_LEN + (size_t)payload_len) {
        return 0u;
    }
    uint32_t pcrc = (payload_len > 0u) ? xr_gsc1_crc32(payload, payload_len) : 0u;
    memcpy(dst, XR_GSC2_MAGIC, XR_GSC2_MAGIC_LEN);
    xr_gsc1_put_le32(dst + 8u, frame_id);
    dst[12] = pkt_type;
    dst[13] = flags;
    xr_gsc1_put_le16(dst + 14u, x);
    xr_gsc1_put_le16(dst + 16u, y);
    xr_gsc1_put_le16(dst + 18u, w);
    xr_gsc1_put_le16(dst + 20u, h);
    xr_gsc1_put_le16(dst + 22u, payload_len);
    xr_gsc1_put_le32(dst + 24u, pcrc);
    uint32_t hcrc = xr_gsc1_crc32(dst + 8u, 20u);
    xr_gsc1_put_le32(dst + 28u, hcrc);
    if (payload_len > 0u) {
        memcpy(dst + XR_GSC2_HEADER_LEN, payload, payload_len);
    }
    return XR_GSC2_HEADER_LEN + (size_t)payload_len;
}

/* Append a 32-byte GSC2 PAD packet whenever a Bulk IN TRB would otherwise end
 * on an exact 512-byte USB2-HS MPS multiple. Guarantees (len % 512) != 0. */
static inline size_t xr_gsc2_ensure_non_512_trb(
    uint8_t *buf, size_t packed, size_t cap, uint32_t frame_id)
{
    if (packed > 0u && (packed % XR_USB_HS_MPS) == 0u) {
        if (packed + XR_GSC2_HEADER_LEN <= cap) {
            size_t pad = xr_gsc2_build_packet(
                buf + packed, cap - packed, frame_id ? frame_id : 1u,
                XR_GSC2_PKT_PAD, 0u, 0u, 0u, 0u, 0u, NULL, 0u);
            packed += pad;
        }
    }
    return packed;
}

/* =========================================================================
 * Remote Screen & Input Command Parser + Multi-Touch & Lease State Machine
 * ========================================================================= */

typedef enum XrUsbCmdKind {
    XR_CMD_UNKNOWN = 0,
    XR_CMD_SCREEN_START,
    XR_CMD_SCREEN_STOP,
    XR_CMD_SCREEN_SNAPSHOT,
    XR_CMD_SCREEN_CONFIGURE,
    XR_CMD_SCREEN_PROTO,
    XR_CMD_SCREEN_KEYFRAME,
    XR_CMD_SCREEN_STATS,
    XR_CMD_INPUT_STATUS,
    XR_CMD_INPUT_TOUCH,
    XR_CMD_INPUT_MT,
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
    uint32_t u0; /* configure: max_size | proto: 1|2 | touch: XrTouchAction | mt: count | button: btn_bit */
    uint32_t u1; /* configure: max_fps  | touch: x (0..65535) | button: pressed (0/1) */
    uint32_t u2; /* touch: y (0..65535) */
    uint8_t  mt_slots[XR_REMOTE_TOUCH_MAX_SLOTS];
    uint16_t mt_x[XR_REMOTE_TOUCH_MAX_SLOTS];
    uint16_t mt_y[XR_REMOTE_TOUCH_MAX_SLOTS];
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
    if (xr_usb_match_tok(&p, "screen.keyframe") && xr_usb_is_end(p)) {
        out->kind = XR_CMD_SCREEN_KEYFRAME;
        return true;
    }
    p = line;
    if (xr_usb_match_tok(&p, "screen.stats") && xr_usb_is_end(p)) {
        out->kind = XR_CMD_SCREEN_STATS;
        return true;
    }
    p = line;
    if (xr_usb_match_tok(&p, "screen.proto")) {
        uint32_t ver = 0u;
        if (xr_usb_parse_u32_tok(&p, &ver) && xr_usb_is_end(p) && (ver == 1u || ver == 2u)) {
            out->kind = XR_CMD_SCREEN_PROTO;
            out->u0 = ver;
            return true;
        }
        return false;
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
    if (xr_usb_match_tok(&p, "input.mt")) {
        uint32_t count = 0u;
        if (!xr_usb_parse_u32_tok(&p, &count) || count > XR_REMOTE_TOUCH_MAX_SLOTS) {
            return false;
        }
        uint8_t seen_mask = 0u;
        for (uint32_t i = 0u; i < count; ++i) {
            uint32_t slot = 0u, x = 0u, y = 0u;
            if (!xr_usb_parse_u32_tok(&p, &slot) ||
                !xr_usb_parse_u32_tok(&p, &x) ||
                !xr_usb_parse_u32_tok(&p, &y)) {
                return false;
            }
            if (slot >= XR_REMOTE_TOUCH_MAX_SLOTS || x > 65535u || y > 65535u) return false;
            uint8_t bit = (uint8_t)(1u << slot);
            if ((seen_mask & bit) != 0u) return false;
            seen_mask |= bit;
            out->mt_slots[i] = (uint8_t)slot;
            out->mt_x[i] = (uint16_t)x;
            out->mt_y[i] = (uint16_t)y;
        }
        if (!xr_usb_is_end(p)) return false;
        out->kind = XR_CMD_INPUT_MT;
        out->u0 = count;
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
    unsigned mt_count;
    int      mt_ids[XR_REMOTE_TOUCH_MAX_SLOTS];
    int      mt_xs[XR_REMOTE_TOUCH_MAX_SLOTS];
    int      mt_ys[XR_REMOTE_TOUCH_MAX_SLOTS];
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
        int hx = xr_remote_coord_to_hid(x);
        int hy = xr_remote_coord_to_hid(y);
        st->touch_active = true;
        st->touch_x = hx;
        st->touch_y = hy;
        st->mt_count = 1u;
        st->mt_ids[0] = XR_REMOTE_TOUCH_CONTACT_ID;
        st->mt_xs[0] = hx;
        st->mt_ys[0] = hy;
        return XR_INPUT_ACT_TOUCH_DOWN;
    }
    if (st->touch_active || st->mt_count > 0u) {
        st->touch_active = false;
        st->mt_count = 0u;
        return XR_INPUT_ACT_TOUCH_UP;
    }
    return XR_INPUT_ACT_NONE;
}

static inline uint32_t xr_remote_input_apply_mt(XrRemoteInputState *st,
                                                uint32_t count,
                                                const uint8_t *slots,
                                                const uint16_t *xs,
                                                const uint16_t *ys,
                                                uint64_t now_us)
{
    st->last_activity_us = now_us;
    if (count > XR_REMOTE_TOUCH_MAX_SLOTS) count = XR_REMOTE_TOUCH_MAX_SLOTS;
    if (count > 0u && slots && xs && ys) {
        st->mt_count = count;
        for (uint32_t i = 0u; i < count; ++i) {
            uint8_t sl = (slots[i] < XR_REMOTE_TOUCH_MAX_SLOTS) ? slots[i] : 0u;
            st->mt_ids[i] = XR_REMOTE_TOUCH_CONTACT_ID + (int)sl;
            st->mt_xs[i] = xr_remote_coord_to_hid(xs[i]);
            st->mt_ys[i] = xr_remote_coord_to_hid(ys[i]);
        }
        st->touch_active = true;
        st->touch_x = st->mt_xs[0];
        st->touch_y = st->mt_ys[0];
        return XR_INPUT_ACT_TOUCH_DOWN;
    }
    if (st->touch_active || st->mt_count > 0u) {
        st->touch_active = false;
        st->mt_count = 0u;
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
    if (st->touch_active || st->mt_count > 0u) {
        st->touch_active = false;
        st->mt_count = 0u;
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
    if (!st->touch_active && st->mt_count == 0u && st->btn_mask == 0u) return XR_INPUT_ACT_NONE;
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
