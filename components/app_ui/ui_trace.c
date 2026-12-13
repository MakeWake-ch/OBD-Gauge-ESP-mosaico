// SPDX-License-Identifier: GPL-3.0-or-later
/* Canvas renderer: anti-aliased rings + fading trace line. */

#include "ui_trace.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define N UI_TRACE_SIZE
#define CENTER ((float)N / 2.0f)

/* Colours (confirmed design: dark theme, grey rings, light trace). */
#define C_BG 0x000000u
#define C_RING_MAJOR 0x5A5A5Au
#define C_RING_MID 0x3A3A3Au
#define C_RING_MINOR 0x2C2C2Cu
#define C_TRACE 0xE8F4FFu
#define RING_WIDTH 2.0f
#define CROSS_WIDTH 2.0f
/* Trace width (px) for the newest and the oldest segment. */
#define TRACE_W_NEW 4.0f
#define TRACE_W_OLD 1.5f
/* Opacity of the oldest segment, as a fraction of the newest. */
#define TRACE_MIN_INTENSITY 0.06f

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

static uint8_t lerp8(uint8_t a, uint8_t b, float t)
{
    return (uint8_t)lroundf((float)a + ((float)b - (float)a) * t);
}

static rgb_t lerp_rgb(rgb_t a, rgb_t b, float t)
{
    return (rgb_t) {lerp8(a.r, b.r, t), lerp8(a.g, b.g, t), lerp8(a.b, b.b, t)};
}

static float clamp01(float v)
{
    return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

static float coverage(float half_width, float distance)
{
    return clamp01(half_width + 0.5f - distance);
}

static void render_background(uint16_t *bg, float radius)
{
    const struct {
        float r;
        uint32_t color;
    } rings[] = {
        {radius, C_RING_MAJOR},
        {radius * 0.75f, C_RING_MINOR},
        {radius * 0.5f, C_RING_MID},
        {radius * 0.25f, C_RING_MINOR},
    };
    const rgb_t bgc = rgb_of(C_BG);
    const rgb_t cross = rgb_of(C_RING_MINOR);
    for (int y = 0; y < N; ++y) {
        for (int x = 0; x < N; ++x) {
            const float dx = (float)x + 0.5f - CENTER;
            const float dy = (float)y + 0.5f - CENTER;
            const float d = sqrtf(dx * dx + dy * dy);
            rgb_t c = bgc;
            /* Crosshair limited to the outer ring. */
            if (d <= radius) {
                const float a = fmaxf(coverage(CROSS_WIDTH / 2.0f, fabsf(dx)),
                                      coverage(CROSS_WIDTH / 2.0f, fabsf(dy)));
                c = lerp_rgb(c, cross, a);
            }
            for (size_t i = 0; i < sizeof(rings) / sizeof(rings[0]); ++i) {
                const float a = coverage(RING_WIDTH / 2.0f, fabsf(d - rings[i].r));
                if (a > 0.0f) {
                    c = lerp_rgb(c, rgb_of(rings[i].color), a);
                }
            }
            bg[y * N + x] = pack565(c);
        }
    }
}

bool ui_trace_init(ui_trace_t *t, float radius_px)
{
    if (!t) {
        return false;
    }
    memset(t, 0, sizeof(*t));
    if (!(radius_px > 0.0f) || radius_px + RING_WIDTH > CENTER) {
        return false;
    }
    const size_t bytes = (size_t)N * N * sizeof(uint16_t);
    t->bg = malloc(bytes);
    t->pix = malloc(bytes);
    if (!t->bg || !t->pix) {
        ui_trace_deinit(t);
        return false;
    }
    render_background(t->bg, radius_px);
    memcpy(t->pix, t->bg, bytes);
    t->dirty = (ui_trace_rect_t) {0, 0, N, N}; /* first frame: everything */
    return true;
}

void ui_trace_deinit(ui_trace_t *t)
{
    if (!t) {
        return;
    }
    free(t->pix);
    free(t->bg);
    memset(t, 0, sizeof(*t));
}

static ui_trace_rect_t rect_union(ui_trace_rect_t a, ui_trace_rect_t b)
{
    if (a.w <= 0 || a.h <= 0) {
        return b;
    }
    if (b.w <= 0 || b.h <= 0) {
        return a;
    }
    const int32_t x0 = a.x < b.x ? a.x : b.x;
    const int32_t y0 = a.y < b.y ? a.y : b.y;
    const int32_t x1 = (a.x + a.w) > (b.x + b.w) ? (a.x + a.w) : (b.x + b.w);
    const int32_t y1 = (a.y + a.h) > (b.y + b.h) ? (a.y + a.h) : (b.y + b.h);
    return (ui_trace_rect_t) {x0, y0, x1 - x0, y1 - y0};
}

static ui_trace_rect_t rect_clip(int32_t x0, int32_t y0, int32_t x1, int32_t y1)
{
    x0 = x0 < 0 ? 0 : x0;
    y0 = y0 < 0 ? 0 : y0;
    x1 = x1 > N ? N : x1;
    y1 = y1 > N ? N : y1;
    if (x1 <= x0 || y1 <= y0) {
        return (ui_trace_rect_t) {0, 0, 0, 0};
    }
    return (ui_trace_rect_t) {x0, y0, x1 - x0, y1 - y0};
}

static void restore_background(ui_trace_t *t, ui_trace_rect_t r)
{
    for (int32_t y = r.y; y < r.y + r.h; ++y) {
        memcpy(&t->pix[y * N + r.x], &t->bg[y * N + r.x], (size_t)r.w * sizeof(uint16_t));
    }
}

/* Distance from p to segment ab. */
static float seg_distance(float px, float py, float ax, float ay, float bx, float by)
{
    const float vx = bx - ax;
    const float vy = by - ay;
    const float len2 = vx * vx + vy * vy;
    float u = len2 > 0.0f ? ((px - ax) * vx + (py - ay) * vy) / len2 : 0.0f;
    u = clamp01(u);
    const float dx = px - (ax + u * vx);
    const float dy = py - (ay + u * vy);
    return sqrtf(dx * dx + dy * dy);
}

/* Draws one segment with "lighten" compositing against the background, so
 * overlapping joints never get brighter than a single stroke. */
static ui_trace_rect_t draw_segment(ui_trace_t *t, float ax, float ay, float bx, float by,
                                    float width, float intensity)
{
    const float hw = width / 2.0f;
    const ui_trace_rect_t r = rect_clip((int32_t)floorf(fminf(ax, bx) - hw - 1.0f),
                                        (int32_t)floorf(fminf(ay, by) - hw - 1.0f),
                                        (int32_t)ceilf(fmaxf(ax, bx) + hw + 2.0f),
                                        (int32_t)ceilf(fmaxf(ay, by) + hw + 2.0f));
    const rgb_t trace = rgb_of(C_TRACE);
    for (int32_t y = r.y; y < r.y + r.h; ++y) {
        for (int32_t x = r.x; x < r.x + r.w; ++x) {
            const float d = seg_distance((float)x + 0.5f, (float)y + 0.5f, ax, ay, bx, by);
            const float a = coverage(hw, d) * intensity;
            if (a <= 0.0f) {
                continue;
            }
            const size_t i = (size_t)y * N + (size_t)x;
            const rgb_t want = lerp_rgb(unpack565(t->bg[i]), trace, a);
            const rgb_t have = unpack565(t->pix[i]);
            const rgb_t out = {have.r > want.r ? have.r : want.r, have.g > want.g ? have.g : want.g,
                               have.b > want.b ? have.b : want.b};
            t->pix[i] = pack565(out);
        }
    }
    return r;
}

void ui_trace_render(ui_trace_t *t, const float *xs, const float *ys, uint32_t n)
{
    if (!t || !t->pix) {
        return;
    }
    restore_background(t, t->drawn);
    ui_trace_rect_t covered = {0, 0, 0, 0};
    if (xs && ys && n >= 2) {
        const uint32_t first = n > UI_TRACE_MAX_POINTS ? n - UI_TRACE_MAX_POINTS : 0;
        const uint32_t segments = n - 1 - first;
        for (uint32_t i = first; i + 1 < n; ++i) {
            if (!isfinite(xs[i]) || !isfinite(ys[i]) || !isfinite(xs[i + 1]) || !isfinite(ys[i + 1])) {
                continue;
            }
            /* age: 0 for the newest segment, 1 for the oldest */
            const float age = segments > 1 ? (float)(n - 2 - i) / (float)(segments - 1) : 0.0f;
            const float fresh = 1.0f - age;
            const float intensity = TRACE_MIN_INTENSITY + (1.0f - TRACE_MIN_INTENSITY) * fresh * fresh;
            const float width = TRACE_W_OLD + (TRACE_W_NEW - TRACE_W_OLD) * fresh;
            covered = rect_union(covered, draw_segment(t, xs[i], ys[i], xs[i + 1], ys[i + 1], width, intensity));
        }
    }
    t->dirty = rect_union(t->dirty, rect_union(t->drawn, covered));
    t->drawn = covered;
}

bool ui_trace_take_dirty(ui_trace_t *t, ui_trace_rect_t *out)
{
    if (!t || !out || t->dirty.w <= 0 || t->dirty.h <= 0) {
        return false;
    }
    *out = t->dirty;
    t->dirty = (ui_trace_rect_t) {0, 0, 0, 0};
    return true;
}

void ui_trace_copy(const ui_trace_t *t, uint16_t x, uint16_t y, uint16_t w, uint16_t h,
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
            /* Outside the buffer (should not happen): paint background. */
            const uint16_t p = (t && t->pix && sx < N && sy < N) ? t->pix[sy * N + sx] : 0;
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
