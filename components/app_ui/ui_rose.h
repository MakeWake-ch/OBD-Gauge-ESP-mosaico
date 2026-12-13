// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/*
 * Software renderer of the compass canvas: rotating tick ring with the fixed
 * heading index, or the calibration ring of covered sectors. Letters are GSP
 * labels positioned by app_ui (ui_rose_label_center). Pure C, host-tested.
 * Pixels are RGB565 in native byte order. Single owner (GSP render task).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define UI_ROSE_SIZE 328       /* canvas width = height, multiple of 4 */

typedef struct {
    uint16_t *pix;             /* UI_ROSE_SIZE^2 */
} ui_rose_t;

/* Allocates the buffer (~215 KB, PSRAM on device), cleared to black. */
bool ui_rose_init(ui_rose_t *r);
void ui_rose_deinit(ui_rose_t *r);

/* Tick ring rotated so that heading_deg is at the top; dim greys it out. */
void ui_rose_render_ticks(ui_rose_t *r, float heading_deg, bool dim);
/* Calibration ring: 36 sectors, bit i of covered = sector [10i, 10i+10) deg
 * drawn clockwise from the top. */
void ui_rose_render_sectors(ui_rose_t *r, uint64_t covered);

/* Screen-space centre (relative to the rose centre) of a label placed at
 * bearing_deg on a circle of radius_px when the car heads heading_deg. */
void ui_rose_label_center(float bearing_deg, float heading_deg, float radius_px,
                          int32_t *dx, int32_t *dy);

void ui_rose_copy(const ui_rose_t *r, uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                  void *dst, size_t stride_bytes, bool rgb888);
