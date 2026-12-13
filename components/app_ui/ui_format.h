// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/* Pure formatting / mapping helpers of app_ui (unit-tested on the host). */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "motion_pipeline.h"

#define UI_TEXT_MAX 48

/* "0,59" style (French decimal comma), always 2 decimals, absolute value.
 * Non-finite input prints "--". */
void ui_format_g(char *buf, size_t len, float g);
/* Caption under the longitudinal value. */
const char *ui_longitudinal_caption(float longitudinal_g);
/* Battery text ("72%", "--%"). */
void ui_format_battery(char *buf, size_t len, int percent);
/* Fill width in pixels for the battery icon (1..max_w). */
int32_t ui_battery_fill_width(int percent, int32_t max_w);
/* Fill colour as 0xRRGGBB. */
uint32_t ui_battery_color(int percent, bool charging);

/* Calibration panel texts for a motion status; returns false when hidden. */
typedef struct {
    char title[UI_TEXT_MAX];
    char line1[UI_TEXT_MAX];
    char line2[UI_TEXT_MAX];
} ui_calib_text_t;
bool ui_calibration_text(bool imu_ok, const motion_status_t *status, ui_calib_text_t *out);

/* Maps g to target pixels: center position of a point of the given scale. */
int32_t ui_g_to_px_x(float g, float scale_g);
int32_t ui_g_to_px_y(float g, float scale_g);
int32_t ui_clamp_i32(int32_t v, int32_t lo, int32_t hi);

/* Non-negative decimal with a French comma ("8,71"), "--" when not finite or
 * negative. decimals: 0..3. */
void ui_format_decimal(char *buf, size_t len, float value, int decimals);
/* Heading "247°", or "--°" when invalid. */
void ui_format_heading(char *buf, size_t len, bool valid, float heading_deg);
/* French 16-point compass name of a heading (N, NNE, ..., OSO, ..., NNO). */
const char *ui_cardinal16(float heading_deg);
/* Record time "8,92 s", or "--" for an empty slot (<= 0). */
void ui_format_record(char *buf, size_t len, float seconds);
