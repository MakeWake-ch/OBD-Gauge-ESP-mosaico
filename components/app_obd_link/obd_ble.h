// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/*
 * BLE serial transport to an ELM327-style adapter (NimBLE central), private
 * to app_obd_link. Single client: only the session task calls these blocking
 * functions; NimBLE callbacks run on the host task and only signal events or
 * push received bytes into the stream buffer.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"

/* Starts the NimBLE host; received notification bytes go into rx. */
esp_err_t obd_ble_init(StreamBufferHandle_t rx);
/* Waits until the host is synchronised with the controller. */
bool obd_ble_wait_ready(uint32_t timeout_ms);
/* Scans for scan_ms and selects the best adapter candidate (strongest known
 * name or OBD-like service). Copies its name; false when nothing was found. */
bool obd_ble_scan(uint32_t scan_ms, char *name, size_t name_len);
/* Connects to the selected candidate, discovers the serial service and
 * subscribes to its notifications. Blocks up to timeout_ms. */
bool obd_ble_connect(uint32_t timeout_ms, char *detail, size_t detail_len);
bool obd_ble_is_connected(void);
/* Sends bytes to the adapter (split to the ATT payload size). */
bool obd_ble_write(const void *data, size_t len);
/* Terminates the connection and waits for the disconnect event. */
void obd_ble_disconnect(void);
