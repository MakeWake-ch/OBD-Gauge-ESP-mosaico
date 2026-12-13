// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/*
 * Pure model of the gauge pages (host-tested): page list editing, the
 * virtual page sequence after the motion pages, value scales, alert levels
 * and texts. No GSP, no FreeRTOS.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "app_ui_gauges.h"
#include "obd_pid.h"

/* ---------- page list ---------- */

void ui_gauges_default(app_ui_gauges_t *g);
/* Repairs an untrusted (loaded) config in place; returns false when
 * something had to be changed (then it is safe but different). */
bool ui_gauges_sanitize(app_ui_gauges_t *g);
/* Appends a page; false when already APP_UI_GAUGE_MAX. */
bool ui_gauges_add(app_ui_gauges_t *g, obd_value_id_t value, app_ui_gauge_style_t style);
/* Removes page i; false when it is the last one (one page always remains). */
bool ui_gauges_remove(app_ui_gauges_t *g, int index);
/* Next allowed red line, dir = +1 / -1, clamped to the allowed range. */
uint16_t ui_redline_step(uint16_t rpm, int dir);
/* Next brightness step up (dir > 0) or down, clamped. */
uint8_t ui_brightness_step(uint8_t percent, int dir);

/* Pages after the motion pages: the gauges, the OBD status page, then the
 * "+" page while fewer than APP_UI_GAUGE_MAX gauges exist. */
typedef enum {
    UI_VPAGE_GAUGE = 0,
    UI_VPAGE_OBD,
    UI_VPAGE_PLUS,
    UI_VPAGE_NONE,      /* unused slot */
} ui_vpage_kind_t;

#define UI_VPAGE_MAX (APP_UI_GAUGE_MAX + 1)   /* 8 gauges + OBD (no "+") */

int ui_vpage_count(const app_ui_gauges_t *g);
/* Page shown at start from the remembered one (untrusted): kept when it
 * still exists among first_slot + ui_vpage_count(g) pages, else the last
 * page when it was past the end, 0 when nothing was remembered (< 0). */
int ui_start_page(int remembered, int first_slot, const app_ui_gauges_t *g);
ui_vpage_kind_t ui_vpage_kind(const app_ui_gauges_t *g, int slot);

/* ---------- scales ---------- */

/* Tick ring variants drawn by the scene (one image per major count). */
#define UI_TICK_VARIANTS 8
extern const uint8_t ui_tick_counts[UI_TICK_VARIANTS];   /* 4,5,6,7,8,9,10,12 */
#define UI_SCALE_LABELS_MAX 13                           /* 12 intervals + 1 */

typedef struct {
    float min, max;          /* dial range */
    uint8_t intervals;       /* major intervals, one of ui_tick_counts */
    float label_div;         /* label = value / label_div (RPM: 1000) */
    float warn_from;         /* pastel yellow from here (NAN: none) */
    float danger_from;       /* red from here (NAN: none) */
    float cold_below;        /* "moteur froid" note under this (NAN: none) */
} ui_gauge_scale_t;

void ui_gauge_scale(obd_value_id_t id, uint16_t redline_rpm, ui_gauge_scale_t *out);
/* Position of v on the dial, 0..1 (clamped). */
float ui_gauge_fraction(const ui_gauge_scale_t *sc, float v);
/* 0 normal, 1 warning, 2 danger. */
int ui_gauge_level(const ui_gauge_scale_t *sc, float v);
/* Index in ui_tick_counts, -1 when the count has no variant. */
int ui_tick_variant(uint8_t intervals);
/* Text of major label i (0..intervals): "0".."7", "40", "-20". */
void ui_gauge_label(const ui_gauge_scale_t *sc, int i, char *buf, size_t len);
/* Angle of a dial fraction, degrees clockwise from the top (0..359): the
 * 270 deg dial starts bottom-left (225) and ends bottom-right (135). */
int32_t ui_gauge_angle(float fraction);
#define UI_DIAL_START_DEG 225
#define UI_DIAL_SWEEP_DEG 270

/* Value without unit: "3450", "13,5", "-5"; "--" when not finite. */
void ui_gauge_value_text(obd_value_id_t id, float v, char *buf, size_t len);
/* Every value once, in settings-menu order: the essentials first (engine,
 * temperatures, voltages), then air, throttle, mixture, fuel, exhaust,
 * torque and the diagnostic counters. */
extern const uint8_t ui_menu_value_order[OBD_V_COUNT];

/* Upper-case page title of a value ("RÉGIME", "EAU"). */
const char *ui_gauge_title(obd_value_id_t id);
/* Unit under the needle hub: "×1000 tr/min" for RPM, else the unit. */
const char *ui_gauge_dial_caption(obd_value_id_t id);
