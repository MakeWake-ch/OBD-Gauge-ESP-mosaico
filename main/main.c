// SPDX-License-Identifier: Apache-2.0
#include "app_config.h"
#include "app_display.h"
#include "app_gauge_store.h"
#include "app_sensors.h"
#include "app_ui.h"
#include "esp_iris.h"
#include "esp_log.h"
#include "iris_ota_support.h"
#include "iris_screen_mirror.h"
#include "mbedtls/platform_util.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "obd_link.h"
#include "ui_bundle.h"

static const char *TAG = "obd_gauge";

/* The composition root retains owned handles, never controller internals. */
static struct {
    esp_gsp_handle_t ui;
    app_sensors_handle_t sensors;
    app_ui_handle_t controller;
    obd_link_handle_t obd;
    app_gauge_store_handle_t gauge_store;
} application;

/* Used only if the sensor service cannot start: the UI then reports the IMU
 * as unavailable instead of showing stale or invented data. */
static void unavailable_read(void *ctx, app_ui_snapshot_t *out)
{
    (void)ctx;
    *out = (app_ui_snapshot_t) {.imu_ok = false, .battery_percent = APP_UI_BATTERY_UNKNOWN};
}

/* Runs on the GSP render task (app_ui contract): see app_display README. */
static void set_brightness(void *ctx, uint8_t percent)
{
    (void)ctx;
    const esp_err_t err = app_display_set_brightness(percent);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Brightness %u%% not applied (%s)", (unsigned)percent, esp_err_to_name(err));
    }
}

void app_main(void)
{
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_iris_boot_probe());
    ESP_ERROR_CHECK(nvs_flash_init());
    /* Recovery must remain reachable even when the UI bundle cannot be loaded. */
    iris_ota_support_start();

    /* Provision shared credentials in Vibe Mode; consume them through app_config.
     * This example reads saved configuration. Networking owns connection policy. */
    app_config_wifi_t wifi;
    const esp_err_t wifi_err = app_config_load_wifi(&wifi);
    if (wifi_err == ESP_OK) {
        ESP_LOGI(TAG, "Shared Wi-Fi configuration available");
        /* A device networking component can consume wifi here before it is cleared. */
    } else if (wifi_err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG, "Wi-Fi unconfigured; set it up in Vibe Mode");
    } else {
        ESP_LOGW(TAG, "Shared Wi-Fi configuration unavailable (%s); check Vibe Mode settings",
                 esp_err_to_name(wifi_err));
    }
    mbedtls_platform_zeroize(&wifi, sizeof(wifi));

    esp_gsp_config_t config;
    const esp_err_t err = ui_bundle_open(&config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GSP UI unavailable (0x%x); Recovery RPC remains active", err);
        return;
    }
    esp_gsp_esp_lcd_config_t display;
    const esp_err_t display_err = app_display_init(&display);
    if (display_err != ESP_OK) {
        ESP_LOGE(TAG, "Display unavailable (0x%x); Recovery RPC remains active", display_err);
        return;
    }
    ESP_ERROR_CHECK(iris_screen_mirror_init());
    ESP_ERROR_CHECK(esp_gsp_esp_lcd_start(&config, &display, &application.ui));
    ESP_ERROR_CHECK(iris_screen_mirror_attach(application.ui));
    app_ui_sources_t sources = {.read = unavailable_read};
    const esp_err_t sensors_err = app_sensors_start(&application.sensors);
    if (sensors_err == ESP_OK) {
        app_sensors_ui_sources(application.sensors, &sources);
    } else {
        ESP_LOGE(TAG, "Sensor service unavailable (%s)", esp_err_to_name(sensors_err));
    }
    sources.set_brightness = set_brightness;
    /* Without the store the default gauge pages are shown and not saved. */
    const esp_err_t store_err = app_gauge_store_start(&application.gauge_store);
    if (store_err == ESP_OK) {
        app_gauge_store_ui_sources(application.gauge_store, &sources);
    } else {
        ESP_LOGE(TAG, "Gauge page store unavailable (%s)", esp_err_to_name(store_err));
    }
    /* Without Bluetooth the OBD page says so; the other pages keep working. */
    const esp_err_t obd_err = obd_link_start(&application.obd);
    if (obd_err == ESP_OK) {
        sources.read_obd = obd_link_read;
        sources.obd_set_wanted = obd_link_set_wanted;
        sources.obd_dtc_request = obd_link_request_dtc;
        sources.obd_ctx = application.obd;
    } else {
        ESP_LOGE(TAG, "OBD link unavailable (%s)", esp_err_to_name(obd_err));
    }
    ESP_ERROR_CHECK(app_ui_create(application.ui, &sources, &application.controller));
    /* GSP retains the callback context. Device UI/controller live until reboot;
     * teardown requires quiescing GSP before app_ui_destroy(), then closing UI. */
    ESP_LOGI(TAG, "Gauge UI ready");
}
