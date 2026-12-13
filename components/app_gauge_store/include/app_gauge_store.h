// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/* Persistence of the gauge pages chosen by the user (NVS). See README.md. */

#include "app_ui.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct app_gauge_store *app_gauge_store_handle_t;

/* Reads the saved pages and starts the low-priority writer task.
 * Call after nvs_flash_init(). */
esp_err_t app_gauge_store_start(app_gauge_store_handle_t *out_handle);

/* Fills load_gauges / save_gauges / load_page / save_page / store_ctx of
 * the UI sources. */
void app_gauge_store_ui_sources(app_gauge_store_handle_t handle, app_ui_sources_t *sources);

#ifdef __cplusplus
}
#endif
