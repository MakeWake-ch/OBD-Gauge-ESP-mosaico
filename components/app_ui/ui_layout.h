// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/* Geometry shared with tools/gen_gauge_scene.py. Keep both in sync. */

#define UI_CX 240
#define UI_CY 240
#define UI_RADIUS 150
#define UI_DOT 26
#define UI_PEAK 8
/* Canvas (ui_trace) top-left on screen: centre - UI_TRACE_SIZE / 2. */
#define UI_TRACE_X0 88
#define UI_TRACE_Y0 88
#define UI_PAGE_DOT 7
#define UI_PAGE_DOT_STEP 12
#define UI_DOT_X_MIN 100
#define UI_DOT_X_MAX 380
#define UI_BATT_FILL_W 28
#define UI_BATT_FILL_X0 383
/* Compass rose centre (canvas ui_rose at centre - UI_ROSE_SIZE / 2). */
#define UI_ROSE_CX 240
#define UI_ROSE_CY 244

/* Gauge pages: digital style (arc, labels outside) and needle style. */
#define UI_D_CX 240
#define UI_D_CY 272
#define UI_D_LABEL_R 186
#define UI_D_LABEL_W 56
#define UI_D_LABEL_H 24
#define UI_N_CX 240
#define UI_N_CY 262
#define UI_N_LABEL_R 124
#define UI_N_LABEL_W 60
#define UI_N_LABEL_H 34

/* Settings menu: full-page scrolling list, one row template ("mrow"). */
#define UI_MENU_LIST_H 326
#define UI_MENU_PILL_X0 90    /* style pill: "Chiffre" half */
#define UI_MENU_PILL_X1 240   /* "Aiguille" half */
#define UI_MENU_ROW_H 62
#define UI_MENU_CARD 0x161616u   /* row card colour: a button disc of this colour is hidden */

/* Physical pages: the motion pages, then the generic slots (ui_scene_keys.h). */
enum {
    UI_PAGE_GFORCE = 0,
    UI_PAGE_TILT,       /* replaced the compass page (see README.md) */
    UI_PAGE_CHRONO,
    UI_PAGE_FIRST_SLOT, /* gauge / OBD status / "+" pages */
};
