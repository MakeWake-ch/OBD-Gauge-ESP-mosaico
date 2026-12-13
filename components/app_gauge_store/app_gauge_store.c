// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Gauge page list and last page shown, in NVS. The UI calls save from its
 * render task: the copy is handed to a low-priority task that writes it, so
 * a slow flash write never stalls the display. Writes only happen when the
 * user changed the pages or settled on another page.
 */

#include "app_gauge_store.h"

#include <stdlib.h>
#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"

static const char *TAG = "gauge_store";

#define NVS_NAMESPACE "gauge"
#define NVS_KEY_PAGES "pages"
#define NVS_KEY_LAST_PAGE "last_page"
/* v2: screen brightness added. v1 blobs are migrated (default brightness). */
#define BLOB_VERSION 2u
#define TASK_STACK_BYTES 3072
#define TASK_PRIORITY 2

/* Versioned blob: an incompatible layout is ignored, never misread. */
typedef struct {
    uint32_t version;
    app_ui_gauges_t gauges;
} pages_blob_t;

/* Layout of version 1 (before the brightness), kept to migrate it. */
typedef struct {
    uint32_t version;
    uint8_t count;
    app_ui_gauge_page_t pages[APP_UI_GAUGE_MAX];
    uint16_t redline_rpm;
} pages_blob_v1_t;
_Static_assert(sizeof(pages_blob_v1_t) == 24, "v1 blob layout is fixed");
_Static_assert(sizeof(pages_blob_t) != sizeof(pages_blob_v1_t), "versions must differ in size");

struct app_gauge_store {
    SemaphoreHandle_t lock;   /* guards everything below */
    bool loaded;              /* saved pages exist */
    app_ui_gauges_t current;  /* last loaded or saved pages */
    bool pending;             /* current not written yet */
    bool has_page;            /* a last page is known */
    uint16_t page;            /* last page shown */
    bool page_pending;        /* page not written yet */
    TaskHandle_t task;
};

static bool read_blob(pages_blob_t *blob)
{
    nvs_handle_t nvs;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs) != ESP_OK) {
        return false;
    }
    union {
        pages_blob_t v2;
        pages_blob_v1_t v1;
    } raw;
    size_t len = sizeof(raw);
    const esp_err_t err = nvs_get_blob(nvs, NVS_KEY_PAGES, &raw, &len);
    nvs_close(nvs);
    if (err != ESP_OK) {
        return false;
    }
    if (len == sizeof(raw.v2) && raw.v2.version == BLOB_VERSION) {
        *blob = raw.v2;
        return true;
    }
    if (len == sizeof(raw.v1) && raw.v1.version == 1u) {
        memset(blob, 0, sizeof(*blob));
        blob->version = BLOB_VERSION;
        blob->gauges.count = raw.v1.count;
        memcpy(blob->gauges.pages, raw.v1.pages, sizeof(raw.v1.pages));
        blob->gauges.redline_rpm = raw.v1.redline_rpm;
        blob->gauges.brightness = APP_UI_BRIGHTNESS_DEFAULT;
        return true; /* rewritten as v2 on the next save */
    }
    return false;
}

static bool read_page(uint16_t *page)
{
    nvs_handle_t nvs;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs) != ESP_OK) {
        return false;
    }
    const esp_err_t err = nvs_get_u16(nvs, NVS_KEY_LAST_PAGE, page);
    nvs_close(nvs);
    return err == ESP_OK; /* app_ui checks the page still exists */
}

static esp_err_t write_page(uint16_t page)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        err = nvs_set_u16(nvs, NVS_KEY_LAST_PAGE, page);
        if (err == ESP_OK) {
            err = nvs_commit(nvs);
        }
        nvs_close(nvs);
    }
    return err;
}

static esp_err_t write_blob(const pages_blob_t *blob)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        err = nvs_set_blob(nvs, NVS_KEY_PAGES, blob, sizeof(*blob));
        if (err == ESP_OK) {
            err = nvs_commit(nvs);
        }
        nvs_close(nvs);
    }
    return err;
}

static void writer_task(void *arg)
{
    struct app_gauge_store *s = arg;
    pages_blob_t blob = {.version = BLOB_VERSION};
    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        xSemaphoreTake(s->lock, portMAX_DELAY);
        const bool pending = s->pending;
        const bool page_pending = s->page_pending;
        const uint16_t page = s->page;
        blob.gauges = s->current;
        s->pending = false;
        s->page_pending = false;
        xSemaphoreGive(s->lock);
        /* Pages first: the remembered page index refers to them. */
        if (pending) {
            const esp_err_t err = write_blob(&blob);
            if (err == ESP_OK) {
                ESP_LOGI(TAG, "%u gauge pages saved", (unsigned)blob.gauges.count);
            } else {
                /* Not fatal: the pages stay active until reboot. */
                ESP_LOGW(TAG, "gauge pages not saved: %s", esp_err_to_name(err));
            }
        }
        if (page_pending) {
            const esp_err_t err = write_page(page);
            if (err == ESP_OK) {
                ESP_LOGD(TAG, "last page %u saved", (unsigned)page);
            } else {
                /* Not fatal: the start page is then an older one. */
                ESP_LOGW(TAG, "last page not saved: %s", esp_err_to_name(err));
            }
        }
    }
}

static bool src_load(void *ctx, app_ui_gauges_t *out)
{
    struct app_gauge_store *s = ctx;
    xSemaphoreTake(s->lock, portMAX_DELAY);
    const bool loaded = s->loaded;
    if (loaded) {
        *out = s->current;
    }
    xSemaphoreGive(s->lock);
    return loaded;
}

static void src_save(void *ctx, const app_ui_gauges_t *gauges)
{
    struct app_gauge_store *s = ctx;
    xSemaphoreTake(s->lock, portMAX_DELAY);
    s->current = *gauges;
    s->loaded = true;
    s->pending = true;
    xSemaphoreGive(s->lock);
    xTaskNotifyGive(s->task);
}

static bool src_load_page(void *ctx, uint16_t *out)
{
    struct app_gauge_store *s = ctx;
    xSemaphoreTake(s->lock, portMAX_DELAY);
    const bool has = s->has_page;
    if (has) {
        *out = s->page;
    }
    xSemaphoreGive(s->lock);
    return has;
}

static void src_save_page(void *ctx, uint16_t page)
{
    struct app_gauge_store *s = ctx;
    xSemaphoreTake(s->lock, portMAX_DELAY);
    s->page = page;
    s->has_page = true;
    s->page_pending = true;
    xSemaphoreGive(s->lock);
    xTaskNotifyGive(s->task);
}

esp_err_t app_gauge_store_start(app_gauge_store_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(out_handle, ESP_ERR_INVALID_ARG, TAG, "no handle");
    *out_handle = NULL;
    struct app_gauge_store *s = calloc(1, sizeof(*s));
    ESP_RETURN_ON_FALSE(s, ESP_ERR_NO_MEM, TAG, "no memory");
    s->lock = xSemaphoreCreateMutex();
    if (!s->lock) {
        free(s);
        return ESP_ERR_NO_MEM;
    }
    pages_blob_t blob;
    s->loaded = read_blob(&blob);
    if (s->loaded) {
        s->current = blob.gauges; /* app_ui sanitizes what it loads */
    }
    s->has_page = read_page(&s->page);
    ESP_LOGI(TAG, "gauge pages %s, last page %d", s->loaded ? "restored" : "default",
             s->has_page ? (int)s->page : -1);
    if (xTaskCreate(writer_task, "gauge_store", TASK_STACK_BYTES, s, TASK_PRIORITY, &s->task) != pdPASS) {
        vSemaphoreDelete(s->lock);
        free(s);
        return ESP_ERR_NO_MEM;
    }
    *out_handle = s;
    return ESP_OK;
}

void app_gauge_store_ui_sources(app_gauge_store_handle_t handle, app_ui_sources_t *sources)
{
    if (!handle || !sources) {
        return;
    }
    sources->load_gauges = src_load;
    sources->save_gauges = src_save;
    sources->load_page = src_load_page;
    sources->save_page = src_save_page;
    sources->store_ctx = handle;
}
