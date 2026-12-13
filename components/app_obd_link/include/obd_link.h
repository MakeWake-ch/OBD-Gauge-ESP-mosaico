// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/*
 * Device OBD link: finds a BLE ELM327 adapter, initialises it, connects to
 * the car's ECU and polls the supported values. One session task owns the
 * adapter; the UI reads value copies through obd_link_read() (short mutex).
 * Never writes NVS (power can vanish at any time when the ignition is cut).
 */

#include "esp_err.h"
#include "obd_view.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct obd_link *obd_link_handle_t;

/* Starts Bluetooth and the session task. A failure leaves the rest of the
 * application running (the OBD page then reports Bluetooth unavailable). */
esp_err_t obd_link_start(obd_link_handle_t *out_handle);
/* Copies the current view; safe from any task, never blocks long. */
void obd_link_read(void *handle, obd_view_t *out);
/* Values to poll (OBD_VALUE_BIT masks): focus at full rate
 * (on screen), background slowly; the others are not requested, so the
 * shown ones refresh faster. Safe from any task. */
void obd_link_set_wanted(void *handle, obd_value_mask_t focus, obd_value_mask_t background);
/* Asks the session to read the trouble codes (modes 01 01, 03, 07), or to
 * clear them (mode 04, then a read). Served between two polls while the ECU
 * is connected; a clear request older than 5 s is dropped, never run late.
 * Progress and result: obd_view_t.dtc. Safe from any task. */
void obd_link_request_dtc(void *handle, bool clear);

#ifdef __cplusplus
}
#endif
