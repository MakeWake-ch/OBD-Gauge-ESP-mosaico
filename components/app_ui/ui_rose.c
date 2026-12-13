// SPDX-License-Identifier: GPL-3.0-or-later
/* Compass canvas renderer: anti-aliased tick ring and calibration sectors. */

#include "ui_rose.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define N UI_ROSE_SIZE
#define CENTER ((float)N / 2.0f)
#define PI_F 3.14159265f
#define DEG_TO_RAD (PI_F / 180.0f)
#define RAD_TO_DEG (180.0f / PI_F)

/* Geometry (confirmed mockup): ring radius 150 around the canvas centre. */
#define RING_R 150.0f
#define RING_W 1.5f
#define TICK_MAJOR_IN 130.0f    /* every 30 deg */
#define TICK_MID_IN 138.0f      /* every 10 deg */
#define TICK_MINOR_IN 144.0f    /* every 5 deg */
#define TICK_MAJOR_W 3.0f
#define TICK_W 1.5f
/* Pixels outside this annulus are never touched by the ring renderers. */
#define ANNULUS_IN 124.0f
#define ANNULUS_OUT 160.0f
/* Fixed heading index: triangle pointing down onto the ring top. */
#define INDEX_TOP 5.0f
#define INDEX_TIP 22.0f
#define INDEX_HALF_W 11.0f
/* Calibration ring. */
#define SECTOR_R 150.0f
#define SECTOR_W 14.0f
#define SECTOR_GAP_DEG 2.0f
#define SECTORS 36

#define C_BG 0x000000u
#define C_RING 0x2C2C2Cu
#define C_MAJOR 0x8A8A8Au
#define C_MAJOR_DIM 0x555555u
#define C_TICK 0x444444u
#define C_INDEX 0xFFFFFFu
#define C_INDEX_DIM 0x555555u
#define C_SECTOR_ON 0x4BA82Eu
#define C_SECTOR_OFF 0x2C2C2Cu

typedef struct {
    uint8_t r, g, b;
} rgb_t;

static rgb_t rgb_of(uint32_t c)
{
    return (rgb_t) {(uint8_t)(c >> 16), (uint8_t)(c >> 8), (uint8_t)c};
}

static uint16_t pack565(rgb_t c)
{
    return (uint16_t)(((c.r >> 3) << 11) | ((c.g >> 2) << 5) | (c.b >> 3));
}

static rgb_t unpack565(uint16_t p)
{
    const uint8_t r = (uint8_t)((p >> 11) & 0x1F);
    const uint8_t g = (uint8_t)((p >> 5) & 0x3F);
    const uint8_t b = (uint8_t)(p & 0x1F);
    return (rgb_t) {(uint8_t)((r << 3) | (r >> 2)), (uint8_t)((g << 2) | (g >> 4)),
                    (uint8_t)((b << 3) | (b >> 2))};
}

static rgb_t lerp_rgb(rgb_t a, rgb_t b, float t)
{
    return (rgb_t) {
        (uint8_t)lroundf((float)a.r + ((float)b.r - (float)a.r) * t),
        (uint8_t)lroundf((float)a.g + ((float)b.g - (float)a.g) * t),
        (uint8_t)lroundf((float)a.b + ((float)b.b - (float)a.b) * t),
    };
}

static float clamp01(float v)
{
    return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

/* Coverage of a band [lo, hi] by a pixel at distance d (1 px AA). */
static float band(float d, float lo, float hi)
{
    return clamp01(fminf(d - lo, hi - d) + 0.5f);
}

bool ui_rose_init(ui_rose_t *r)
{
    if (!r) {
        return false;
    }
    r->pix = calloc((size_t)N * N, sizeof(uint16_t));
    return r->pix != NULL;
}

void ui_rose_deinit(ui_rose_t *r)
{
    if (r) {
        free(r->pix);
        r->pix = NULL;
    }
}

/* Clockwise angle from the top, degrees in [0, 360). */
static float screen_angle(float dx, float dy)
{
    float a = atan2f(dx, -dy) * RAD_TO_DEG;
    return a < 0.0f ? a + 360.0f : a;
}

static float wrap180(float a)
{
    a = fmodf(a, 360.0f);
    if (a > 180.0f) {
        a -= 360.0f;
    } else if (a < -180.0f) {
        a += 360.0f;
    }
    return a;
}

/* Coverage of the fixed index triangle (apex down) at pixel (x, y). */
static float index_coverage(float x, float y)
{
    const float h = INDEX_TIP - INDEX_TOP;
    if (y < INDEX_TOP - 1.0f || y > INDEX_TIP + 1.0f) {
        return 0.0f;
    }
    const float t = clamp01((INDEX_TIP - y) / h);   /* 1 at the base, 0 at the tip */
    const float half = INDEX_HALF_W * t;
    const float side = half - fabsf(x - CENTER);
    return clamp01(side + 0.5f) * clamp01(y - INDEX_TOP + 0.5f);
}

void ui_rose_render_ticks(ui_rose_t *r, float heading_deg, bool dim)
{
    if (!r || !r->pix) {
        return;
    }
    if (!isfinite(heading_deg)) {
        heading_deg = 0.0f;
    }
    const rgb_t bg = rgb_of(C_BG);
    const rgb_t ring = rgb_of(C_RING);
    const rgb_t major = rgb_of(dim ? C_MAJOR_DIM : C_MAJOR);
    const rgb_t tick = rgb_of(C_TICK);
    const rgb_t index = rgb_of(dim ? C_INDEX_DIM : C_INDEX);
    const int lo = (int)floorf(CENTER - ANNULUS_OUT);
    const int hi = (int)ceilf(CENTER + ANNULUS_OUT);
    for (int y = lo < 0 ? 0 : lo; y < (hi > N ? N : hi); ++y) {
        for (int x = lo < 0 ? 0 : lo; x < (hi > N ? N : hi); ++x) {
            const float px = (float)x + 0.5f, py = (float)y + 0.5f;
            const float dx = px - CENTER, dy = py - CENTER;
            const float d = sqrtf(dx * dx + dy * dy);
            rgb_t c = bg;
            const float ic = index_coverage(px, py);
            if (d >= ANNULUS_IN && d <= ANNULUS_OUT) {
                c = lerp_rgb(c, ring, band(d, RING_R - RING_W / 2.0f, RING_R + RING_W / 2.0f));
                /* Nearest 5 deg tick in bearing space. */
                const float bearing = screen_angle(dx, dy) + heading_deg;
                const float nearest = roundf(bearing / 5.0f) * 5.0f;
                const int tick_b = ((int)lroundf(nearest) % 360 + 360) % 360;
                const float off = d * sinf(fabsf(wrap180(bearing - nearest)) * DEG_TO_RAD);
                const bool is_major = tick_b % 30 == 0;
                const bool is_mid = tick_b % 10 == 0;
                const float inner = is_major ? TICK_MAJOR_IN : (is_mid ? TICK_MID_IN : TICK_MINOR_IN);
                const float w = is_major ? TICK_MAJOR_W : TICK_W;
                const float cov = band(d, inner, RING_R) * clamp01(w / 2.0f + 0.5f - off);
                c = lerp_rgb(c, is_major ? major : tick, cov);
            } else if (ic <= 0.0f) {
                continue; /* outside the ring and the index: untouched */
            }
            if (ic > 0.0f) {
                c = lerp_rgb(c, index, ic);
            }
            r->pix[(size_t)y * N + (size_t)x] = pack565(c);
        }
    }
}

void ui_rose_render_sectors(ui_rose_t *r, uint64_t covered)
{
    if (!r || !r->pix) {
        return;
    }
    const rgb_t bg = rgb_of(C_BG);
    const rgb_t on = rgb_of(C_SECTOR_ON);
    const rgb_t off = rgb_of(C_SECTOR_OFF);
    const float sector_deg = 360.0f / (float)SECTORS;
    const int lo = (int)floorf(CENTER - ANNULUS_OUT);
    const int hi = (int)ceilf(CENTER + ANNULUS_OUT);
    for (int y = lo < 0 ? 0 : lo; y < (hi > N ? N : hi); ++y) {
        for (int x = lo < 0 ? 0 : lo; x < (hi > N ? N : hi); ++x) {
            const float px = (float)x + 0.5f, py = (float)y + 0.5f;
            const float dx = px - CENTER, dy = py - CENTER;
            const float d = sqrtf(dx * dx + dy * dy);
            rgb_t c = bg;
            if (d >= ANNULUS_IN && d <= ANNULUS_OUT) {
                const float a = screen_angle(dx, dy);
                int s = (int)(a / sector_deg);
                s = s < 0 ? 0 : (s >= SECTORS ? SECTORS - 1 : s);
                const float within = a - (float)s * sector_deg;
                /* Distance (px) to the nearest sector edge, for the gaps. */
                const float edge = fminf(within, sector_deg - within) * DEG_TO_RAD * d;
                const float gap = SECTOR_GAP_DEG * DEG_TO_RAD * d / 2.0f;
                const float cov = band(d, SECTOR_R - SECTOR_W / 2.0f, SECTOR_R + SECTOR_W / 2.0f)
                                  * clamp01(edge - gap + 0.5f);
                c = lerp_rgb(c, ((covered >> s) & 1ull) ? on : off, cov);
            }
            r->pix[(size_t)y * N + (size_t)x] = pack565(c);
        }
    }
}

void ui_rose_label_center(float bearing_deg, float heading_deg, float radius_px,
                          int32_t *dx, int32_t *dy)
{
    const float a = (bearing_deg - (isfinite(heading_deg) ? heading_deg : 0.0f)) * DEG_TO_RAD;
    if (dx) {
        *dx = (int32_t)lroundf(radius_px * sinf(a));
    }
    if (dy) {
        *dy = (int32_t)lroundf(-radius_px * cosf(a));
    }
}

void ui_rose_copy(const ui_rose_t *r, uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                  void *dst, size_t stride_bytes, bool rgb888)
{
    if (!dst) {
        return;
    }
    for (uint16_t row = 0; row < h; ++row) {
        uint8_t *line = (uint8_t *)dst + (size_t)row * stride_bytes;
        const uint32_t sy = (uint32_t)y + row;
        for (uint16_t col = 0; col < w; ++col) {
            const uint32_t sx = (uint32_t)x + col;
            const uint16_t p = (r && r->pix && sx < N && sy < N) ? r->pix[sy * N + sx] : 0;
            if (rgb888) {
                const rgb_t c = unpack565(p);
                line[col * 3] = c.r;
                line[col * 3 + 1] = c.g;
                line[col * 3 + 2] = c.b;
            } else {
                memcpy(line + (size_t)col * 2, &p, sizeof(p));
            }
        }
    }
}
