// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/* Gauge page configuration shared by app_ui and its store (no GSP types,
 * so device storage and host tests can use it). */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Gauge pages chosen by the user (persisted by the store source). */
#define APP_UI_GAUGE_MAX 8
#define APP_UI_REDLINE_MIN 3000
#define APP_UI_REDLINE_MAX 11500
#define APP_UI_REDLINE_STEP 250
#define APP_UI_REDLINE_DEFAULT 6500
/* Screen brightness (%): low for night driving, full in sunlight. */
#define APP_UI_BRIGHTNESS_MIN 10
#define APP_UI_BRIGHTNESS_MAX 100
#define APP_UI_BRIGHTNESS_STEP 10
#define APP_UI_BRIGHTNESS_DEFAULT 80

typedef enum {
    APP_UI_GAUGE_DIGITAL = 0,  /* big number inside a filling arc */
    APP_UI_GAUGE_NEEDLE = 1,   /* classic dial with a needle */
} app_ui_gauge_style_t;

typedef struct {
    uint8_t value;             /* obd_value_id_t */
    uint8_t style;             /* app_ui_gauge_style_t */
} app_ui_gauge_page_t;

typedef struct {
    uint8_t count;             /* 1..APP_UI_GAUGE_MAX */
    app_ui_gauge_page_t pages[APP_UI_GAUGE_MAX];
    uint16_t redline_rpm;      /* APP_UI_REDLINE_MIN..MAX, multiple of STEP */
    uint8_t brightness;        /* APP_UI_BRIGHTNESS_MIN..MAX %, multiple of STEP */
} app_ui_gauges_t;

#ifdef __cplusplus
}
#endif
