// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/*
 * Device data sources for app_ui: BMI270 motion pipeline, BQ27220 battery,
 * AI button (GPIO7) and calibration persistence in NVS. One sensor task owns
 * the hardware; the UI reads value copies under a short mutex.
 * See README.md for timing, ownership and error contracts.
 */

#include "app_ui.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct app_sensors *app_sensors_handle_t;

/*
 * Starts the sensor task. Requires nvs_flash_init() first. A missing IMU or
 * battery gauge is not fatal: the snapshot reports it (imu_ok, battery
 * unknown) so the UI can explain the problem instead of showing wrong data.
 */
esp_err_t app_sensors_start(app_sensors_handle_t *out_handle);
/* Fills UI data-source callbacks bound to this instance (lives until reboot). */
void app_sensors_ui_sources(app_sensors_handle_t handle, app_ui_sources_t *out);

#ifdef __cplusplus
}
#endif
