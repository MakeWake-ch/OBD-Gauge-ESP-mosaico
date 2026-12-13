// SPDX-License-Identifier: GPL-3.0-or-later
/* Sensor task: IMU at 100 Hz, magnetometer at 10 Hz, battery at 1 Hz,
 * AI button polling, NVS persistence. */

#include "app_sensors.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "bsp/battery.h"
#include "bsp/esp_mosaico.h"
#include "bsp/imu.h"
#include "bsp/magnetometer.h"
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "motion_pipeline.h"
#include "nvs.h"

static const char *TAG = "app_sensors";

#define IMU_RATE_HZ 100
#define IMU_PERIOD_MS (1000 / IMU_RATE_HZ)
#define BATTERY_PERIOD_US (1000 * 1000)
#define BUTTON_DEBOUNCE_SAMPLES 3      /* 30 ms at 100 Hz */
#define IMU_MAX_CONSECUTIVE_ERRORS 50  /* 0.5 s of failed reads => report failure */
#define TASK_STACK_BYTES 6144     /* margin for float logging and NVS calls */
#define TASK_PRIORITY 5
/* On its own battery the board draws well over 50 mA (AMOLED, BLE); a current
 * above this means USB power: charging, or full and held by the charger. */
#define EXTERNAL_POWER_MIN_MA (-20)
#define NVS_NAMESPACE "gauge"
#define NVS_KEY_CALIB "motion_cal"
#define NVS_KEY_COMPASS "compass_cal"
#define NVS_KEY_CHRONO "chrono_rec"
#define NVS_KEY_TILT "tilt_zero"
/* v2: forward learning bounded to +/-50 deg; v1 blobs may hold a flipped yaw. */
#define CALIB_BLOB_VERSION 2u
/* v3: north alignment offset added to the calibration. */
#define COMPASS_BLOB_VERSION 3u
#define CHRONO_BLOB_VERSION 1u
#define TILT_BLOB_VERSION 1u
/* The compass page is hidden: the magnetometer is unusable inside the car
 * (board magnets, car steel, wiring). Its code is kept for a future GPS
 * module; set to true to read the magnetometer again. */
#define COMPASS_ENABLED false

/* Magnetometer: BMM150 #0 (right edge), 10 Hz. #1 has no measured axis
 * mapping yet, so it is never used (a wrong mapping would turn the rose the
 * wrong way without any visible sign). */
#define MAG_SENSOR BSP_MAGNETOMETER_0
#define MAG_EVERY_TICKS 10                 /* 100 Hz / 10 = 10 Hz */
#define MAG_OVERFLOW INT16_MIN             /* BSP integer output on overflow */
#define MAG_MAX_CONSECUTIVE_BAD 20         /* 2 s of saturated/failed reads */

/* Versioned NVS blobs: an incompatible layout is ignored, never misread. */
typedef struct {
    uint32_t version;
    motion_calibration_t calib;
} calib_blob_t;

/* The compass calibration only applies to the mounting frame it was made in. */
typedef struct {
    uint32_t version;
    motion_calibration_t mount;
    motion_compass_cal_t cal;
} compass_blob_t;

typedef struct {
    uint32_t version;
    motion_chrono_records_t records;
} chrono_blob_t;

/* The inclinometer zero only applies to the mounting frame it was taken in. */
typedef struct {
    uint32_t version;
    motion_calibration_t mount;
    motion_tilt_zero_t zero;
} tilt_blob_t;

struct app_sensors {
    SemaphoreHandle_t lock;          /* guards everything below */
    motion_pipeline_t pipeline;
    bool imu_ok;
    bool mag_ok;
    int battery_percent;
    bool charging;
    bool external_power;
    uint32_t button_presses;
    bool recalibrate_requested;
    bool reset_peaks_requested;
    int compass_request;             /* 0 none, 1 start, -1 cancel, 2 north */
    bool chrono_dismiss_requested;
    bool chrono_clear_requested;
    bool tilt_reset_max_requested;
    bool tilt_zero_requested;
};

static bool load_blob(const char *key, void *blob, size_t len)
{
    nvs_handle_t nvs;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs) != ESP_OK) {
        return false;
    }
    size_t got = len;
    const esp_err_t err = nvs_get_blob(nvs, key, blob, &got);
    nvs_close(nvs);
    return err == ESP_OK && got == len;
}

static void save_blob(const char *key, const void *blob, size_t len)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        err = nvs_set_blob(nvs, key, blob, len);
        if (err == ESP_OK) {
            err = nvs_commit(nvs);
        }
        nvs_close(nvs);
    }
    if (err != ESP_OK) {
        /* Not fatal: the value stays active until reboot. */
        ESP_LOGW(TAG, "%s not saved: %s", key, esp_err_to_name(err));
    }
}

static bool load_calibration(motion_calibration_t *out)
{
    calib_blob_t blob;
    if (!load_blob(NVS_KEY_CALIB, &blob, sizeof(blob)) || blob.version != CALIB_BLOB_VERSION) {
        return false;
    }
    *out = blob.calib;
    return true;
}

static void save_calibration(const motion_calibration_t *calib)
{
    const calib_blob_t blob = {.version = CALIB_BLOB_VERSION, .calib = *calib};
    save_blob(NVS_KEY_CALIB, &blob, sizeof(blob));
    ESP_LOGI(TAG, "calibration saved (yaw %.1f deg)", (double)(calib->yaw_rad * 57.29578f));
}

/* Restores the compass calibration (if made in this mounting frame) and the
 * chrono records into a freshly initialized pipeline. */
static void restore_extras(motion_pipeline_t *p, const motion_calibration_t *mount)
{
    compass_blob_t cb;
    const bool compass_ok = mount && load_blob(NVS_KEY_COMPASS, &cb, sizeof(cb))
                            && cb.version == COMPASS_BLOB_VERSION
                            && memcmp(&cb.mount, mount, sizeof(*mount)) == 0;
    chrono_blob_t rb;
    const bool records_ok = load_blob(NVS_KEY_CHRONO, &rb, sizeof(rb)) && rb.version == CHRONO_BLOB_VERSION;
    motion_pipeline_restore(p, compass_ok ? &cb.cal : NULL, records_ok ? &rb.records : NULL);
    tilt_blob_t tb;
    const bool tilt_ok = mount && load_blob(NVS_KEY_TILT, &tb, sizeof(tb)) && tb.version == TILT_BLOB_VERSION
                         && memcmp(&tb.mount, mount, sizeof(*mount)) == 0;
    if (tilt_ok) {
        motion_pipeline_restore_tilt_zero(p, &tb.zero);
    }
    ESP_LOGI(TAG, "chrono records %s, inclinometer zero %s", records_ok ? "restored" : "empty",
             tilt_ok ? "restored" : "none");
}

static void poll_battery(struct app_sensors *s, bool battery_ok)
{
    int percent = APP_UI_BATTERY_UNKNOWN;
    bool charging = false;
    bool external = false;
    bsp_battery_status_t st;
    if (battery_ok && bsp_battery_read(&st) == ESP_OK && st.state_of_charge <= 100) {
        percent = st.state_of_charge;
        charging = st.current_ma > 0; /* BQ27220: positive current = charging */
        external = st.current_ma > EXTERNAL_POWER_MIN_MA;
    }
    xSemaphoreTake(s->lock, portMAX_DELAY);
    s->battery_percent = percent;
    s->charging = charging;
    s->external_power = external;
    xSemaphoreGive(s->lock);
}

/* Returns true on a debounced release (active-low button). */
static bool poll_button(int *stable_level, int *same_count, int *last_raw)
{
    const int raw = gpio_get_level(BSP_BUTTON_AI_GPIO);
    *same_count = (raw == *last_raw) ? *same_count + 1 : 0;
    *last_raw = raw;
    if (*same_count < BUTTON_DEBOUNCE_SAMPLES || raw == *stable_level) {
        return false;
    }
    *stable_level = raw;
    return raw != BSP_BUTTON_ACTIVE_LEVEL; /* pressed -> released */
}

/* BMM150 -> BMI270 axes. tools/mag_axes.py (gyro kinematics) gives the axis
 * permutation imu = +/-(mag.y, mag.x, mag.z) and the rotation sense was
 * checked on the board. The overall sign does not matter: the iron parts
 * next to the sensor also rotate the field by a fixed angle (~57 deg on the
 * first board), which the north alignment step removes together with any
 * 180 deg ambiguity. Returns false on overflow. */
static bool read_mag(motion_vec3_t *out)
{
    struct bmm150_mag_data m;
    if (bsp_magnetometer_read(MAG_SENSOR, &m) != ESP_OK) {
        return false;
    }
    if (m.x == MAG_OVERFLOW || m.y == MAG_OVERFLOW || m.z == MAG_OVERFLOW) {
        return false; /* saturated by a nearby magnet */
    }
    *out = (motion_vec3_t) {(float)m.y, (float)m.x, (float)m.z};
    return true;
}

static void sensor_task(void *arg)
{
    struct app_sensors *s = arg;
    const bool battery_ok = bsp_battery_init() == ESP_OK;
    if (!battery_ok) {
        ESP_LOGW(TAG, "battery gauge unavailable");
    }
    int button_level = !BSP_BUTTON_ACTIVE_LEVEL;
    int button_same = 0;
    int button_raw = button_level;
    int imu_errors = 0;
    const bool mag_present = COMPASS_ENABLED && bsp_magnetometer_init(MAG_SENSOR) == ESP_OK;
    if (COMPASS_ENABLED && !mag_present) {
        ESP_LOGW(TAG, "magnetometer unavailable: compass disabled");
    }
    int mag_ticks = 0;
    int mag_bad = 0;
    int64_t mag_last_us = esp_timer_get_time();
    int64_t last_us = esp_timer_get_time();
    int64_t next_battery_us = 0;
    TickType_t wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(IMU_PERIOD_MS));
        const int64_t now_us = esp_timer_get_time();
        const float dt = (float)(now_us - last_us) * 1e-6f;
        last_us = now_us;

        motion_vec3_t a = {0};
        motion_vec3_t g = {0};
        bool sample_ok = s->imu_ok
                         && bsp_imu_get_accel(&a.x, &a.y, &a.z) == ESP_OK
                         && bsp_imu_get_gyro(&g.x, &g.y, &g.z) == ESP_OK;
        imu_errors = sample_ok ? 0 : imu_errors + 1;
        const bool pressed = poll_button(&button_level, &button_same, &button_raw);
        motion_vec3_t mag = {0};
        bool mag_sample = false;
        float mag_dt = 0.0f;
        if (mag_present && ++mag_ticks >= MAG_EVERY_TICKS) {
            mag_ticks = 0;
            mag_sample = read_mag(&mag);
            mag_dt = (float)(now_us - mag_last_us) * 1e-6f;
            if (mag_sample) {
                mag_last_us = now_us;
            }
            const int before = mag_bad;
            mag_bad = mag_sample ? 0 : mag_bad + 1;
            if (before < MAG_MAX_CONSECUTIVE_BAD && mag_bad == MAG_MAX_CONSECUTIVE_BAD) {
                ESP_LOGW(TAG, "magnetometer saturated or not answering");
            } else if (before >= MAG_MAX_CONSECUTIVE_BAD && mag_bad == 0) {
                ESP_LOGI(TAG, "magnetometer back");
            }
        }

        motion_calibration_t to_save;
        bool save = false;
        compass_blob_t compass_save;
        bool save_compass = false;
        chrono_blob_t chrono_save;
        bool save_chrono = false;
        tilt_blob_t tilt_save;
        bool save_tilt = false;
        xSemaphoreTake(s->lock, portMAX_DELAY);
        if (s->compass_request == 2) {
            motion_compass_view_t cv;
            motion_pipeline_compass_align(&s->pipeline);
            motion_pipeline_compass_view(&s->pipeline, &cv);
            ESP_LOGI(TAG, "compass north %s", cv.state == MOTION_COMPASS_READY ? "set" : "refused (turning)");
        } else if (s->compass_request != 0) {
            motion_pipeline_compass_calibrate(&s->pipeline, s->compass_request > 0);
        }
        s->compass_request = 0;
        if (s->chrono_dismiss_requested) {
            s->chrono_dismiss_requested = false;
            motion_pipeline_chrono_dismiss(&s->pipeline);
        }
        if (s->chrono_clear_requested) {
            s->chrono_clear_requested = false;
            motion_pipeline_chrono_clear_records(&s->pipeline);
        }
        if (s->tilt_reset_max_requested) {
            s->tilt_reset_max_requested = false;
            motion_pipeline_tilt_reset_max(&s->pipeline);
        }
        if (s->tilt_zero_requested) {
            s->tilt_zero_requested = false;
            motion_pipeline_tilt_set_zero(&s->pipeline);
        }
        if (mag_sample) {
            motion_pipeline_push_mag(&s->pipeline, mag, mag_dt);
        }
        s->mag_ok = mag_present && mag_bad < MAG_MAX_CONSECUTIVE_BAD;
        if (s->recalibrate_requested) {
            s->recalibrate_requested = false;
            motion_pipeline_recalibrate(&s->pipeline);
        }
        if (s->reset_peaks_requested) {
            s->reset_peaks_requested = false;
            motion_pipeline_reset_peaks(&s->pipeline);
        }
        if (sample_ok) {
            motion_pipeline_push(&s->pipeline, a, g, dt);
            save = motion_pipeline_take_calibration(&s->pipeline, &to_save);
            if (motion_pipeline_take_compass_calibration(&s->pipeline, &compass_save.cal)) {
                compass_save.version = COMPASS_BLOB_VERSION;
                compass_save.mount = s->pipeline.calib;
                save_compass = true;
            }
            if (motion_pipeline_take_tilt_zero(&s->pipeline, &tilt_save.zero)) {
                tilt_save.version = TILT_BLOB_VERSION;
                tilt_save.mount = s->pipeline.calib;
                save_tilt = true;
            }
            if (motion_pipeline_take_chrono_records(&s->pipeline, &chrono_save.records)) {
                chrono_save.version = CHRONO_BLOB_VERSION;
                save_chrono = true;
            }
        } else if (s->imu_ok && imu_errors >= IMU_MAX_CONSECUTIVE_ERRORS) {
            s->imu_ok = false; /* the UI shows "Capteur indisponible" */
        }
        if (pressed) {
            s->button_presses++;
        }
        xSemaphoreGive(s->lock);

        /* Flash writes outside the lock. */
        if (save) {
            save_calibration(&to_save);
        }
        if (save_compass) {
            save_blob(NVS_KEY_COMPASS, &compass_save, sizeof(compass_save));
            ESP_LOGI(TAG, "compass calibration saved (radius %.1f uT)", (double)compass_save.cal.radius_ut);
        }
        if (save_tilt) {
            save_blob(NVS_KEY_TILT, &tilt_save, sizeof(tilt_save));
            ESP_LOGI(TAG, "inclinometer zero saved (pitch %.1f, roll %.1f deg)",
                     (double)tilt_save.zero.pitch_deg, (double)tilt_save.zero.roll_deg);
        }
        if (save_chrono) {
            save_blob(NVS_KEY_CHRONO, &chrono_save, sizeof(chrono_save));
            ESP_LOGI(TAG, "chrono records saved (0-100 %.2f s, 100-0 %.2f s)",
                     (double)chrono_save.records.best_0_100[0], (double)chrono_save.records.best_100_0[0]);
        }
        if (now_us >= next_battery_us) {
            next_battery_us = now_us + BATTERY_PERIOD_US;
            poll_battery(s, battery_ok);
        }
        if (imu_errors == IMU_MAX_CONSECUTIVE_ERRORS) {
            ESP_LOGE(TAG, "IMU stopped answering");
        }
    }
}

/* ---- app_ui data sources (run on the GSP render task) ---- */

static void src_read(void *ctx, app_ui_snapshot_t *out)
{
    struct app_sensors *s = ctx;
    xSemaphoreTake(s->lock, portMAX_DELAY);
    out->imu_ok = s->imu_ok;
    out->mag_ok = s->mag_ok;
    motion_pipeline_status(&s->pipeline, &out->motion);
    motion_pipeline_view(&s->pipeline, &out->gforce);
    motion_pipeline_compass_view(&s->pipeline, &out->compass);
    motion_pipeline_chrono_view(&s->pipeline, &out->chrono);
    motion_pipeline_tilt_view(&s->pipeline, &out->tilt);
    out->battery_percent = s->battery_percent;
    out->charging = s->charging;
    out->external_power = s->external_power;
    xSemaphoreGive(s->lock);
}

static void src_recalibrate(void *ctx)
{
    struct app_sensors *s = ctx;
    xSemaphoreTake(s->lock, portMAX_DELAY);
    s->recalibrate_requested = true;
    xSemaphoreGive(s->lock);
    ESP_LOGI(TAG, "recalibration requested");
}

static void src_reset_peaks(void *ctx)
{
    struct app_sensors *s = ctx;
    xSemaphoreTake(s->lock, portMAX_DELAY);
    s->reset_peaks_requested = true;
    xSemaphoreGive(s->lock);
}

static void src_compass_calibrate(void *ctx, bool start)
{
    struct app_sensors *s = ctx;
    xSemaphoreTake(s->lock, portMAX_DELAY);
    s->compass_request = start ? 1 : -1;
    xSemaphoreGive(s->lock);
    ESP_LOGI(TAG, "compass calibration %s", start ? "requested" : "cancelled");
}

static void src_compass_align(void *ctx)
{
    struct app_sensors *s = ctx;
    xSemaphoreTake(s->lock, portMAX_DELAY);
    s->compass_request = 2;
    xSemaphoreGive(s->lock);
    ESP_LOGI(TAG, "compass north requested");
}

static void src_tilt_reset_max(void *ctx)
{
    struct app_sensors *s = ctx;
    xSemaphoreTake(s->lock, portMAX_DELAY);
    s->tilt_reset_max_requested = true;
    xSemaphoreGive(s->lock);
}

static void src_tilt_set_zero(void *ctx)
{
    struct app_sensors *s = ctx;
    xSemaphoreTake(s->lock, portMAX_DELAY);
    s->tilt_zero_requested = true;
    xSemaphoreGive(s->lock);
    ESP_LOGI(TAG, "inclinometer zero requested");
}

static void src_chrono_clear_records(void *ctx)
{
    struct app_sensors *s = ctx;
    xSemaphoreTake(s->lock, portMAX_DELAY);
    s->chrono_clear_requested = true;
    xSemaphoreGive(s->lock);
    ESP_LOGI(TAG, "chrono records cleared");
}

static void src_chrono_dismiss(void *ctx)
{
    struct app_sensors *s = ctx;
    xSemaphoreTake(s->lock, portMAX_DELAY);
    s->chrono_dismiss_requested = true;
    xSemaphoreGive(s->lock);
}

static uint32_t src_take_button_presses(void *ctx)
{
    struct app_sensors *s = ctx;
    xSemaphoreTake(s->lock, portMAX_DELAY);
    const uint32_t n = s->button_presses;
    s->button_presses = 0;
    xSemaphoreGive(s->lock);
    return n;
}

void app_sensors_ui_sources(app_sensors_handle_t handle, app_ui_sources_t *out)
{
    if (!out) {
        return;
    }
    *out = (app_ui_sources_t) {
        .read = src_read,
        .recalibrate = src_recalibrate,
        .reset_peaks = src_reset_peaks,
        .compass_calibrate = src_compass_calibrate,
        .compass_align = src_compass_align,
        .chrono_dismiss = src_chrono_dismiss,
        .chrono_clear_records = src_chrono_clear_records,
        .tilt_reset_max = src_tilt_reset_max,
        .tilt_set_zero = src_tilt_set_zero,
        .take_button_presses = src_take_button_presses,
        .ctx = handle,
    };
}

static esp_err_t start_imu(void)
{
    ESP_RETURN_ON_ERROR(bsp_imu_init(), TAG, "IMU init failed");
    bsp_imu_config_t cfg = BSP_IMU_CONFIG_DEFAULT(); /* 100 Hz, +/-4 g */
    const esp_err_t err = bsp_imu_start(&cfg);
    if (err != ESP_OK) {
        (void)bsp_imu_deinit();
    }
    return err;
}

esp_err_t app_sensors_start(app_sensors_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(out_handle, ESP_ERR_INVALID_ARG, TAG, "null handle");
    *out_handle = NULL;
    struct app_sensors *s = calloc(1, sizeof(*s));
    ESP_RETURN_ON_FALSE(s, ESP_ERR_NO_MEM, TAG, "no memory");
    s->lock = xSemaphoreCreateMutex();
    if (!s->lock) {
        free(s);
        return ESP_ERR_NO_MEM;
    }
    s->battery_percent = APP_UI_BATTERY_UNKNOWN;

    motion_calibration_t saved;
    const bool have_saved = load_calibration(&saved);
    if (!motion_pipeline_init(&s->pipeline, (float)IMU_RATE_HZ, have_saved ? &saved : NULL)) {
        vSemaphoreDelete(s->lock);
        free(s);
        return ESP_ERR_INVALID_STATE;
    }
    ESP_LOGI(TAG, "calibration %s", have_saved ? "restored from NVS" : "required");
    if (have_saved) {
        ESP_LOGI(TAG, "mounting: gravity (%.2f, %.2f, %.2f) g, forward yaw %.1f deg",
                 (double)saved.gravity.x, (double)saved.gravity.y, (double)saved.gravity.z,
                 (double)(saved.yaw_rad * 57.29578f));
    }
    restore_extras(&s->pipeline, have_saved ? &saved : NULL);

    const esp_err_t imu_err = start_imu();
    s->imu_ok = imu_err == ESP_OK;
    if (!s->imu_ok) {
        ESP_LOGE(TAG, "IMU unavailable: %s", esp_err_to_name(imu_err));
    }

    const gpio_config_t button = {
        .pin_bit_mask = 1ULL << BSP_BUTTON_AI_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    if (gpio_config(&button) != ESP_OK) {
        ESP_LOGW(TAG, "AI button unavailable");
    }

    if (xTaskCreate(sensor_task, "sensors", TASK_STACK_BYTES, s, TASK_PRIORITY, NULL) != pdPASS) {
        if (s->imu_ok) {
            (void)bsp_imu_deinit();
        }
        vSemaphoreDelete(s->lock);
        free(s);
        return ESP_ERR_NO_MEM;
    }
    *out_handle = s;
    return ESP_OK;
}
