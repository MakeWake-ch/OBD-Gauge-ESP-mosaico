// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/*
 * Software renderer of the G-force target canvas: static rings/crosshair
 * background plus the fading, anti-aliased trace line. Pure C (no GSP), so
 * it is unit-tested on the host. Pixels are RGB565 in native byte order.
 *
 * Single owner: render and copy must not run concurrently. In app_ui both
 * run on the GSP render task (timer and canvas callback), so no lock is needed.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define UI_TRACE_SIZE 304   /* canvas width = height, multiple of 4 */
#define UI_TRACE_MAX_POINTS 72

typedef struct {
    int32_t x, y, w, h;
} ui_trace_rect_t;

typedef struct {
    uint16_t *pix;   /* displayed buffer, UI_TRACE_SIZE^2 */
    uint16_t *bg;    /* static background, UI_TRACE_SIZE^2 */
    ui_trace_rect_t drawn;  /* area covered by the trace currently in pix */
    ui_trace_rect_t dirty;  /* area to repaint on screen (union old/new) */
} ui_trace_t;

/* Allocates both buffers (~370 KB, PSRAM on device) and renders the
 * background into them. On failure nothing stays allocated. */
bool ui_trace_init(ui_trace_t *t, float radius_px);
void ui_trace_deinit(ui_trace_t *t);

/*
 * Replaces the trace. xs/ys are canvas pixel coordinates, oldest first; the
 * line fades (colour and width) from the newest point to the oldest.
 * n may be 0 (trace cleared). Points beyond UI_TRACE_MAX_POINTS are ignored
 * from the oldest side.
 */
void ui_trace_render(ui_trace_t *t, const float *xs, const float *ys, uint32_t n);

/* Returns true and the area to repaint since the previous call. */
bool ui_trace_take_dirty(ui_trace_t *t, ui_trace_rect_t *out);

/* Copies a canvas-local rectangle into a destination (RGB565 or RGB888). */
void ui_trace_copy(const ui_trace_t *t, uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                   void *dst, size_t stride_bytes, bool rgb888);
