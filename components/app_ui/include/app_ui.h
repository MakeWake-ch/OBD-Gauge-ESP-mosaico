// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/*
 * Portable UI controller of the gauge (device and simulator share it).
 * It only talks to GSP and to the data sources given at creation; it never
 * touches the BSP, FreeRTOS or NVS. Contracts are detailed in README.md.
 */

#include <stdbool.h>
#include <stdint.h>

#include "esp_gsp.h"
#include "motion_pipeline.h"
#include "app_ui_gauges.h"
#include "obd_view.h"

#ifdef __cplusplus
extern "C" {
#endif

#define APP_UI_BATTERY_UNKNOWN (-1)


/* Value copy of everything the screens display, produced by the sources. */
typedef struct {
    bool imu_ok;                   /* false: the motion sensor failed to start */
    motion_status_t motion;
    motion_gforce_view_t gforce;
    bool mag_ok;                   /* false: magnetometer missing or saturated */
    motion_compass_view_t compass;
    motion_chrono_view_t chrono;
    motion_tilt_view_t tilt;
    int battery_percent;           /* 0..100 or APP_UI_BATTERY_UNKNOWN */
    bool charging;
    bool external_power;           /* USB/car supply present (charging or full) */
    obd_view_t obd;                /* OBD link (state OFF when unavailable) */
} app_ui_snapshot_t;

/*
 * Data sources. All callbacks run on the GSP render task, must be short and
 * non-blocking (copy under a short lock at most) and must not call GSP.
 */
typedef struct {
    void (*read)(void *ctx, app_ui_snapshot_t *out);
    void (*recalibrate)(void *ctx);
    void (*reset_peaks)(void *ctx);
    /* Starts (true) or cancels (false) the compass calibration (may be NULL). */
    void (*compass_calibrate)(void *ctx, bool start);
    /* Confirms that the car points to the north (may be NULL). */
    void (*compass_align)(void *ctx);
    /* Inclinometer: reset the trip maximums / take the zero (may be NULL). */
    void (*tilt_reset_max)(void *ctx);
    void (*tilt_set_zero)(void *ctx);
    /* Cancels a chrono run or dismisses its result (may be NULL). */
    void (*chrono_dismiss)(void *ctx);
    /* Erases the chrono best times (may be NULL). */
    void (*chrono_clear_records)(void *ctx);
    /* Number of AI-button presses since the previous call (may be NULL). */
    uint32_t (*take_button_presses)(void *ctx);
    void *ctx;
    /* OBD link view (may be NULL: the OBD page then shows Bluetooth off).
     * Same rules as read; receives obd_ctx. */
    void (*read_obd)(void *obd_ctx, obd_view_t *out);
    /* OBD values to poll (OBD_VALUE_BIT masks): `focus` is on screen and
     * polled at full rate, `background` is polled slowly (trip min/max of
     * the other gauge pages). May be NULL. */
    void (*obd_set_wanted)(void *obd_ctx, obd_value_mask_t focus, obd_value_mask_t background);
    /* Trouble codes: read (clear false) or clear then read (modes 03 / 07 /
     * 04), served by the OBD session; result in obd_view_t.dtc. Must not
     * block. May be NULL (the codes card then reports it unavailable). */
    void (*obd_dtc_request)(void *obd_ctx, bool clear);
    void *obd_ctx;
    /* Gauge pages persistence (may be NULL: defaults, nothing saved).
     * load: called once at creation, false when nothing valid is stored.
     * save: called on the render task, must not block (copy, write later). */
    bool (*load_gauges)(void *store_ctx, app_ui_gauges_t *out);
    void (*save_gauges)(void *store_ctx, const app_ui_gauges_t *gauges);
    void *store_ctx;
    /* Last page shown, restored at start (may be NULL). Page index in the
     * page flow (motion pages, then gauge pages, OBD, "+"); same rules as
     * load_gauges / save_gauges, receives store_ctx. */
    bool (*load_page)(void *store_ctx, uint16_t *out);
    void (*save_page)(void *store_ctx, uint16_t page);
    /* Optional screen brightness (APP_UI_BRIGHTNESS_MIN..MAX %), called on the
     * render task (the display's only producer) at start and on change. */
    void (*set_brightness)(void *display_ctx, uint8_t percent);
    void *display_ctx;
} app_ui_sources_t;

typedef struct app_ui *app_ui_handle_t;

typedef struct {
    uint32_t refreshes;
    uint16_t page;
    esp_gsp_err_t last_error;
} app_ui_stats_t;

/* Borrows ui (must outlive the controller); copies *sources. */
esp_gsp_err_t app_ui_create(esp_gsp_handle_t ui, const app_ui_sources_t *sources,
                            app_ui_handle_t *out_handle);
esp_gsp_err_t app_ui_read_stats(app_ui_handle_t handle, app_ui_stats_t *out);
/* Not callable from callbacks; quiesce GSP dispatch first (see README.md). */
esp_gsp_err_t app_ui_destroy(app_ui_handle_t *handle);

#ifdef __cplusplus
}
#endif
