// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * OBD session task: adapter discovery, ELM327 initialisation, ECU connection
 * and round-robin polling of the supported values.
 *
 * Rules (see the plan): one command at a time, always read up to the '>'
 * prompt, validate every answer ("41 <pid>"), resynchronise after a timeout,
 * never show a value older than obd_value_stale_ms().
 *
 * Throughput: only the values the UI wants are polled (obd_sched shares the
 * link by refresh period), and mode 01 requests carry the ELM327 response
 * count ("010C1") so the adapter returns as soon as the ECU has answered
 * instead of waiting its full timeout for other ECUs (large gain on K-Line).
 */

#include "obd_link.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "obd_ble.h"
#include "obd_elm.h"
#include "obd_sched.h"

static const char *TAG = "obd_link";

#define TASK_STACK_BYTES 6144
#define TASK_PRIORITY 4
#define RX_BUFFER_BYTES 1024
#define BT_READY_TIMEOUT_MS 5000
#define SCAN_MS 5000
#define CONNECT_TIMEOUT_MS 10000
#define RESCAN_DELAY_MS 3000
#define RESCAN_DELAY_MAX_MS 15000
#define AT_TIMEOUT_MS 1500
#define RESET_TIMEOUT_MS 5000
/* First request: protocol search, K-Line 5-baud init and retries. */
#define ECU_SEARCH_TIMEOUT_MS 25000
#define PID_TIMEOUT_MS 2500
#define RESYNC_TIMEOUT_MS 1000
#define NO_ECU_RETRY_MS 5000
#define RATE_WINDOW_MS 2000
#define MAX_FAIL_STREAK 5          /* errors in a row before reconnecting the ECU */
#define MAX_NO_DATA_STREAK 6       /* NO DATA on every PID: ECU gone (ignition off) */
#define UNSUPPORTED_AFTER 3        /* NO DATA for one PID while others answer */
#define CMD_MAX 16
/* Trouble codes: modes 03 / 07 may span several frames, 04 erases memory. */
#define DTC_TIMEOUT_MS 5000
#define DTC_CLEAR_SETTLE_MS 500
#define DTC_CLEAR_EXPIRY_MS 5000   /* an old clear request is never executed */

typedef enum { DTC_REQ_NONE = 0, DTC_REQ_READ, DTC_REQ_CLEAR } dtc_request_t;

typedef enum { CMD_DONE, CMD_TIMEOUT, CMD_LINK_LOST } cmd_result_t;

struct obd_link {
    SemaphoreHandle_t lock;
    StreamBufferHandle_t rx;
    /* Guarded by lock. */
    obd_view_t view;
    int64_t stamp_ms[OBD_V_COUNT];
    obd_value_mask_t focus;        /* set by the UI */
    obd_value_mask_t background;
    dtc_request_t dtc_request;     /* set by the UI, taken by the session */
    int64_t dtc_request_ms;
    /* Session task only. */
    elm_rx_t resp;
    uint8_t supported[32];
    uint8_t misses[OBD_V_COUNT];
    obd_sched_t sched;
    obd_value_mask_t pollable;     /* supported PIDs + adapter battery */
    bool count_suffix;             /* adapter accepts "010C1" */
    int protocol;                  /* ELM protocol number (ATDPN), 0 unknown */
    uint16_t dtc_raw[OBD_DTC_MAX]; /* scratch of one mode 03 / 07 parse */
    obd_dtc_view_t dtc_work;       /* result being built (published under lock) */
    uint32_t ok_count;
    int64_t rate_t0_ms;
};

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

/* ---------------- view updates (session task) ---------------- */

static void set_state(struct obd_link *s, obd_link_state_t state, const char *detail)
{
    xSemaphoreTake(s->lock, portMAX_DELAY);
    s->view.state = state;
    snprintf(s->view.detail, sizeof(s->view.detail), "%s", detail ? detail : "");
    if (state != OBD_LINK_LIVE) {
        s->view.rate_hz = 0.0f;
        if (s->view.dtc.status == OBD_DTC_READING || s->view.dtc.status == OBD_DTC_CLEARING) {
            s->view.dtc.status = OBD_DTC_FAILED; /* never left "in progress" */
            snprintf(s->view.dtc.error, sizeof(s->view.dtc.error), "liaison OBD interrompue");
            s->view.dtc.generation++;
        }
    }
    xSemaphoreGive(s->lock);
}

static void set_text(struct obd_link *s, char *field, size_t len, const char *text)
{
    xSemaphoreTake(s->lock, portMAX_DELAY);
    snprintf(field, len, "%s", text);
    xSemaphoreGive(s->lock);
}

static void set_value(struct obd_link *s, obd_value_id_t id, float v)
{
    xSemaphoreTake(s->lock, portMAX_DELAY);
    s->view.values[id].value = v;
    s->view.values[id].state = OBD_VALUE_OK;
    s->stamp_ms[id] = now_ms();
    xSemaphoreGive(s->lock);
}

static void set_value_state(struct obd_link *s, obd_value_id_t id, obd_value_state_t st)
{
    xSemaphoreTake(s->lock, portMAX_DELAY);
    s->view.values[id].state = st;
    xSemaphoreGive(s->lock);
}

void obd_link_read(void *handle, obd_view_t *out)
{
    struct obd_link *s = handle;
    if (!s) {
        memset(out, 0, sizeof(*out));
        out->state = OBD_LINK_OFF;
        return;
    }
    const int64_t t = now_ms();
    xSemaphoreTake(s->lock, portMAX_DELAY);
    *out = s->view;
    for (int i = 0; i < OBD_V_COUNT; ++i) {
        if (out->values[i].state == OBD_VALUE_OK &&
            t - s->stamp_ms[i] > (int64_t)obd_value_stale_ms((obd_value_id_t)i)) {
            out->values[i].state = OBD_VALUE_STALE;
        }
    }
    xSemaphoreGive(s->lock);
}

void obd_link_set_wanted(void *handle, obd_value_mask_t focus, obd_value_mask_t background)
{
    struct obd_link *s = handle;
    if (!s) {
        return;
    }
    xSemaphoreTake(s->lock, portMAX_DELAY);
    s->focus = focus & OBD_VALUES_ALL;
    s->background = background & OBD_VALUES_ALL;
    xSemaphoreGive(s->lock);
}

/* Applies the UI's current wishes, restricted to what the car provides. */
static void apply_wanted(struct obd_link *s)
{
    xSemaphoreTake(s->lock, portMAX_DELAY);
    const obd_value_mask_t focus = s->focus, background = s->background;
    xSemaphoreGive(s->lock);
    obd_sched_enable(&s->sched, focus & s->pollable, background & s->pollable, now_ms());
}

/* ---------------- ELM327 commands ---------------- */

/* Log-friendly copy of a response (CR/LF shown as '|'). */
static const char *printable(const char *in, char *out, size_t len)
{
    size_t j = 0;
    for (size_t i = 0; in[i] && j + 1 < len; ++i) {
        const char c = in[i];
        out[j++] = (c == '\r' || c == '\n') ? '|' : (c < 32 || c > 126) ? '.' : c;
    }
    out[j] = '\0';
    return out;
}

/* Reads until the '>' prompt or the timeout. */
static cmd_result_t read_prompt(struct obd_link *s, uint32_t timeout_ms)
{
    const int64_t deadline = now_ms() + timeout_ms;
    uint8_t chunk[64];
    while (!s->resp.complete) {
        if (!obd_ble_is_connected()) {
            return CMD_LINK_LOST;
        }
        if (now_ms() >= deadline) {
            return CMD_TIMEOUT;
        }
        const size_t n = xStreamBufferReceive(s->rx, chunk, sizeof(chunk), pdMS_TO_TICKS(50));
        if (n > 0) {
            elm_rx_feed(&s->resp, chunk, n);
        }
    }
    return CMD_DONE;
}

/* After a timeout the adapter may still be busy: any byte interrupts it
 * ("STOPPED"); then wait for its prompt so the next answer is aligned. */
static void resync(struct obd_link *s)
{
    elm_rx_reset(&s->resp);
    (void)obd_ble_write("\r", 1);
    (void)read_prompt(s, RESYNC_TIMEOUT_MS);
    vTaskDelay(pdMS_TO_TICKS(50));
    (void)xStreamBufferReset(s->rx);
}

static cmd_result_t elm_cmd(struct obd_link *s, const char *cmd, uint32_t timeout_ms, elm_resp_kind_t *kind,
                            bool verbose)
{
    char line[CMD_MAX + 2];
    snprintf(line, sizeof(line), "%s\r", cmd);
    (void)xStreamBufferReset(s->rx);
    elm_rx_reset(&s->resp);
    if (!obd_ble_write(line, strlen(line))) {
        return CMD_LINK_LOST;
    }
    const cmd_result_t r = read_prompt(s, timeout_ms);
    char shown[96];
    if (r == CMD_TIMEOUT) {
        ESP_LOGW(TAG, "%s -> timeout (got '%s')", cmd, printable(s->resp.buf, shown, sizeof(shown)));
        resync(s);
        return r;
    }
    if (r != CMD_DONE) {
        return r;
    }
    *kind = s->resp.overflow ? ELM_RESP_ERROR : elm_classify(s->resp.buf, cmd);
    if (verbose || (*kind != ELM_RESP_DATA && *kind != ELM_RESP_NO_DATA)) {
        ESP_LOGI(TAG, "%s -> %s '%s'", cmd, elm_resp_name(*kind), printable(s->resp.buf, shown, sizeof(shown)));
    }
    return r;
}

static void read_battery(struct obd_link *s)
{
    elm_resp_kind_t k;
    float v;
    if (elm_cmd(s, "ATRV", AT_TIMEOUT_MS, &k, false) == CMD_DONE && elm_parse_voltage(s->resp.buf, &v)) {
        set_value(s, OBD_V_BATTERY, v);
    }
}

/* ---------------- session phases ---------------- */

static bool init_adapter(struct obd_link *s)
{
    set_state(s, OBD_LINK_ADAPTER_INIT, "");
    elm_resp_kind_t k = ELM_RESP_EMPTY;
    resync(s); /* flush whatever the adapter printed on connection */
    cmd_result_t r = CMD_TIMEOUT;
    for (int attempt = 0; attempt < 2 && r == CMD_TIMEOUT; ++attempt) {
        r = elm_cmd(s, "ATZ", RESET_TIMEOUT_MS, &k, true);
    }
    if (r != CMD_DONE) {
        set_state(s, OBD_LINK_ADAPTER_INIT, "l'adaptateur ne répond pas");
        return false;
    }
    char version[32] = "";
    if (elm_parse_version(s->resp.buf, version, sizeof(version))) {
        set_text(s, s->view.version, sizeof(s->view.version), version);
    }
    static const char *const setup[] = {"ATE0", "ATL0", "ATS0", "ATH0", "ATAT1", "ATSP0"};
    for (size_t i = 0; i < sizeof(setup) / sizeof(setup[0]); ++i) {
        r = elm_cmd(s, setup[i], AT_TIMEOUT_MS, &k, true);
        if (r == CMD_LINK_LOST) {
            return false;
        }
        if (r == CMD_TIMEOUT || (k != ELM_RESP_OK && k != ELM_RESP_UNKNOWN_CMD)) {
            /* "?" on an optional command is tolerated (some clones lack ATAT). */
            ESP_LOGW(TAG, "%s not accepted", setup[i]);
        }
    }
    if (!version[0] && elm_cmd(s, "ATI", AT_TIMEOUT_MS, &k, true) == CMD_DONE &&
        elm_parse_version(s->resp.buf, version, sizeof(version))) {
        set_text(s, s->view.version, sizeof(s->view.version), version);
    }
    read_battery(s);
    return true;
}

/* Values this car can provide: supported PIDs plus the adapter voltage. */
static void build_pollable(struct obd_link *s)
{
    s->pollable = 0;
    for (int i = 0; i < OBD_V_COUNT; ++i) {
        const obd_value_info_t *info = obd_value_info((obd_value_id_t)i);
        s->misses[i] = 0;
        if (info->pid == OBD_PID_NONE || elm_pid_supported(s->supported, info->pid)) {
            s->pollable |= OBD_VALUE_BIT(i);
        } else {
            set_value_state(s, (obd_value_id_t)i, OBD_VALUE_UNSUPPORTED);
        }
    }
}

/* Returns false when the BLE link is lost or the adapter must be re-initialised. */
static bool connect_ecu(struct obd_link *s)
{
    int timeouts = 0;
    for (;;) {
        set_state(s, OBD_LINK_ECU_CONNECTING, "");
        elm_resp_kind_t k = ELM_RESP_EMPTY;
        const cmd_result_t r = elm_cmd(s, "0100", ECU_SEARCH_TIMEOUT_MS, &k, true);
        if (r == CMD_LINK_LOST) {
            return false;
        }
        memset(s->supported, 0, sizeof(s->supported));
        if (r == CMD_DONE && k == ELM_RESP_DATA && elm_parse_supported(s->resp.buf, 0x00, s->supported)) {
            break;
        }
        if (r == CMD_TIMEOUT && ++timeouts >= 2) {
            return false;
        }
        const char *why = (k == ELM_RESP_BUS_INIT_ERROR) ? "échec d'init K-Line · contact mis ?"
                          : (k == ELM_RESP_UNABLE)       ? "aucun calculateur · contact mis ?"
                                                         : "pas de réponse du calculateur";
        set_state(s, OBD_LINK_NO_ECU, why);
        read_battery(s);
        for (int64_t until = now_ms() + NO_ECU_RETRY_MS; now_ms() < until;) {
            if (!obd_ble_is_connected()) {
                return false;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
    elm_resp_kind_t k;
    if (elm_cmd(s, "ATDPN", AT_TIMEOUT_MS, &k, true) == CMD_DONE) {
        const int p = elm_parse_protocol(s->resp.buf);
        s->protocol = p;
        set_text(s, s->view.protocol, sizeof(s->view.protocol), elm_protocol_name(p));
    }
    /* Bitmaps 0120, 0140, 0160 (PIDs up to 0x80: oil 0x5C, torque 0x61-0x63). */
    for (uint8_t base = 0x20; base <= 0x60; base += 0x20) {
        if (!elm_pid_supported(s->supported, base)) {
            break;
        }
        char cmd[8];
        snprintf(cmd, sizeof(cmd), "01%02X", base);
        if (elm_cmd(s, cmd, PID_TIMEOUT_MS, &k, true) == CMD_DONE && k == ELM_RESP_DATA) {
            (void)elm_parse_supported(s->resp.buf, base, s->supported);
        }
    }
    build_pollable(s);
    s->count_suffix = true; /* ELM327 >= v1.3; dropped on the first "?" */
    ESP_LOGI(TAG, "ECU connected, pollable values 0x%016llx", (unsigned long long)s->pollable);
    return true;
}

static void update_rate(struct obd_link *s)
{
    const int64_t t = now_ms();
    if (t - s->rate_t0_ms < RATE_WINDOW_MS) {
        return;
    }
    const float hz = (float)s->ok_count * 1000.0f / (float)(t - s->rate_t0_ms);
    xSemaphoreTake(s->lock, portMAX_DELAY);
    s->view.rate_hz = hz;
    xSemaphoreGive(s->lock);
    s->ok_count = 0;
    s->rate_t0_ms = t;
}

/* One mode 01 request. Returns false when the BLE link is lost. */
static bool poll_pid(struct obd_link *s, obd_value_id_t id, int *fail_streak, int *no_data_streak)
{
    const obd_value_info_t *info = obd_value_info(id);
    char cmd[8];
    snprintf(cmd, sizeof(cmd), s->count_suffix ? "01%02X1" : "01%02X", info->pid);
    elm_resp_kind_t k = ELM_RESP_EMPTY;
    const cmd_result_t r = elm_cmd(s, cmd, PID_TIMEOUT_MS, &k, false);
    if (r == CMD_LINK_LOST) {
        return false;
    }
    if (r == CMD_DONE && k == ELM_RESP_UNKNOWN_CMD && s->count_suffix) {
        ESP_LOGW(TAG, "adapter rejects the response count: plain requests");
        s->count_suffix = false;
        return true;
    }
    uint8_t data[8];
    float v;
    const size_t n = (r == CMD_DONE && k == ELM_RESP_DATA)
                         ? elm_parse_mode01(s->resp.buf, info->pid, data, sizeof(data)) : 0;
    if (n > 0 && obd_value_decode(id, data, n, &v)) {
        set_value(s, id, v);
        s->misses[id] = 0;
        s->ok_count++;
        *fail_streak = *no_data_streak = 0;
    } else if (r == CMD_DONE && k == ELM_RESP_NO_DATA) {
        (*no_data_streak)++;
        if (++s->misses[id] >= UNSUPPORTED_AFTER && *no_data_streak < UNSUPPORTED_AFTER) {
            ESP_LOGW(TAG, "PID %02X never answers: hidden", info->pid);
            set_value_state(s, id, OBD_VALUE_UNSUPPORTED);
            s->pollable &= ~OBD_VALUE_BIT(id);
        }
    } else {
        (*fail_streak)++;
    }
    return true;
}

/* ---------------- trouble codes ---------------- */

void obd_link_request_dtc(void *handle, bool clear)
{
    struct obd_link *s = handle;
    if (!s) {
        return;
    }
    xSemaphoreTake(s->lock, portMAX_DELAY);
    if (clear || s->dtc_request == DTC_REQ_NONE) {
        s->dtc_request = clear ? DTC_REQ_CLEAR : DTC_REQ_READ;
        s->dtc_request_ms = now_ms();
    }
    if (s->view.state == OBD_LINK_LIVE) {
        s->view.dtc.status = clear ? OBD_DTC_CLEARING : OBD_DTC_READING;
    }
    xSemaphoreGive(s->lock);
}

static void dtc_publish(struct obd_link *s, obd_dtc_status_t status, const char *error)
{
    xSemaphoreTake(s->lock, portMAX_DELAY);
    if (status == OBD_DTC_DONE) {
        const uint32_t generation = s->view.dtc.generation;
        s->view.dtc = s->dtc_work;
        s->view.dtc.generation = generation;
    }
    s->view.dtc.status = status;
    if (status == OBD_DTC_DONE || status == OBD_DTC_FAILED) {
        s->view.dtc.generation++;
    }
    snprintf(s->view.dtc.error, sizeof(s->view.dtc.error), "%s", error ? error : "");
    xSemaphoreGive(s->lock);
}

/* Appends codes of one kind; a pending code already stored is not repeated. */
static void dtc_add(struct obd_link *s, int n, size_t total, obd_dtc_kind_t kind)
{
    obd_dtc_view_t *w = &s->dtc_work;
    for (int i = 0; i < n; ++i) {
        bool seen = false;
        for (int j = 0; j < w->count; ++j) {
            seen = seen || w->codes[j].code == s->dtc_raw[i];
        }
        if (seen) {
            continue;
        }
        if (w->count >= OBD_DTC_MAX) {
            w->truncated = true;
            break;
        }
        w->codes[w->count++] = (obd_dtc_t) {s->dtc_raw[i], (uint8_t)kind};
    }
    if (total > (size_t)n) {
        w->truncated = true;
    }
}

/* Engine lamp, stored (03) then pending (07) codes. Returns false when the
 * BLE link is lost. */
static bool dtc_read(struct obd_link *s, bool cleared)
{
    const bool can = s->protocol >= 6 && s->protocol <= 9;
    memset(&s->dtc_work, 0, sizeof(s->dtc_work));
    s->dtc_work.cleared = cleared;
    elm_resp_kind_t k = ELM_RESP_EMPTY;
    cmd_result_t r = elm_cmd(s, "0101", PID_TIMEOUT_MS, &k, true);
    if (r == CMD_LINK_LOST) {
        return false;
    }
    uint8_t status[4];
    if (r == CMD_DONE && k == ELM_RESP_DATA && elm_parse_mode01(s->resp.buf, 0x01, status, sizeof(status)) >= 1) {
        s->dtc_work.mil_known = true;
        s->dtc_work.mil_on = (status[0] & 0x80u) != 0;
        s->dtc_work.mil_count = status[0] & 0x7Fu;
    }
    static const struct {
        const char *cmd;
        uint8_t mode;
        obd_dtc_kind_t kind;
    } reads[] = {{"03", 0x03, OBD_DTC_STORED}, {"07", 0x07, OBD_DTC_PENDING}};
    for (size_t i = 0; i < sizeof(reads) / sizeof(reads[0]); ++i) {
        r = elm_cmd(s, reads[i].cmd, DTC_TIMEOUT_MS, &k, true);
        if (r == CMD_LINK_LOST) {
            return false;
        }
        size_t total = 0;
        const int n = (r == CMD_DONE && k == ELM_RESP_DATA)
                          ? elm_parse_dtcs(s->resp.buf, reads[i].mode, can, s->dtc_raw, OBD_DTC_MAX, &total)
                          : -1;
        if (n >= 0) {
            dtc_add(s, n, total, reads[i].kind);
        } else if (reads[i].kind == OBD_DTC_STORED && !(r == CMD_DONE && k == ELM_RESP_NO_DATA)) {
            /* NO DATA to 03 means "no code" on some ECUs; anything else fails.
             * Mode 07 is optional (older ECUs): its failure is ignored. */
            dtc_publish(s, OBD_DTC_FAILED, "le calculateur ne donne pas ses codes");
            return true;
        }
    }
    ESP_LOGI(TAG, "trouble codes: %u (lamp %s, %u reported)", (unsigned)s->dtc_work.count,
             s->dtc_work.mil_on ? "on" : "off", (unsigned)s->dtc_work.mil_count);
    dtc_publish(s, OBD_DTC_DONE, NULL);
    return true;
}

static bool dtc_clear(struct obd_link *s)
{
    elm_resp_kind_t k = ELM_RESP_EMPTY;
    const cmd_result_t r = elm_cmd(s, "04", DTC_TIMEOUT_MS, &k, true);
    if (r == CMD_LINK_LOST) {
        return false;
    }
    uint8_t nrc = 0;
    const int ack = r == CMD_DONE ? elm_parse_clear(s->resp.buf, &nrc) : 0;
    if (ack > 0) {
        ESP_LOGW(TAG, "trouble codes cleared");
        vTaskDelay(pdMS_TO_TICKS(DTC_CLEAR_SETTLE_MS));
        return dtc_read(s, true);
    }
    char why[48];
    if (ack < 0 && nrc == 0x22) {
        snprintf(why, sizeof(why), "refusé : coupez le moteur, contact mis");
    } else if (ack < 0) {
        snprintf(why, sizeof(why), "refusé par le calculateur (%02X)", (unsigned)nrc);
    } else {
        snprintf(why, sizeof(why), "pas de confirmation du calculateur");
    }
    dtc_publish(s, OBD_DTC_FAILED, why);
    return true;
}

/* Serves a pending UI request between two polls. False: BLE link lost. */
static bool dtc_service(struct obd_link *s)
{
    xSemaphoreTake(s->lock, portMAX_DELAY);
    const dtc_request_t req = s->dtc_request;
    const int64_t age = now_ms() - s->dtc_request_ms;
    s->dtc_request = DTC_REQ_NONE;
    xSemaphoreGive(s->lock);
    if (req == DTC_REQ_NONE) {
        return true;
    }
    if (req == DTC_REQ_CLEAR && age > DTC_CLEAR_EXPIRY_MS) {
        dtc_publish(s, OBD_DTC_FAILED, "demande trop ancienne, recommencez");
        return true;
    }
    dtc_publish(s, req == DTC_REQ_CLEAR ? OBD_DTC_CLEARING : OBD_DTC_READING, NULL);
    return req == DTC_REQ_CLEAR ? dtc_clear(s) : dtc_read(s, false);
}

/* Polls until the ECU stops answering (true) or the link is lost (false). */
static bool poll_values(struct obd_link *s)
{
    const obd_value_mask_t pid_mask = OBD_VALUES_ALL & ~OBD_VALUE_BIT(OBD_V_BATTERY);
    const bool any_pid = (s->pollable & pid_mask) != 0;
    set_state(s, OBD_LINK_LIVE, any_pid ? "" : "aucune valeur connue n'est fournie");
    int fail_streak = 0, no_data_streak = 0;
    s->ok_count = 0;
    s->rate_t0_ms = now_ms();
    obd_sched_reset(&s->sched, 0, now_ms());
    apply_wanted(s);
    obd_link_request_dtc(s, false); /* the OBD page shows the code count */
    for (;;) {
        if (!obd_ble_is_connected()) {
            return false;
        }
        if (!dtc_service(s)) {
            return false;
        }
        if (any_pid && (s->pollable & pid_mask) == 0) {
            ESP_LOGW(TAG, "no polled value answers any more");
            return true; /* reconnect: rebuilds the list */
        }
        /* The UI may change what it shows at any time. */
        apply_wanted(s);
        const obd_value_id_t id = obd_sched_next(&s->sched, now_ms());
        if (id >= OBD_V_COUNT) {
            vTaskDelay(pdMS_TO_TICKS(100)); /* nothing wanted */
            continue;
        }
        obd_sched_mark(&s->sched, id, now_ms());
        if (id == OBD_V_BATTERY) {
            read_battery(s); /* measured by the adapter, no bus traffic */
            if (!any_pid) {
                vTaskDelay(pdMS_TO_TICKS(500));
            }
        } else if (!poll_pid(s, id, &fail_streak, &no_data_streak)) {
            return false;
        }
        if (fail_streak >= MAX_FAIL_STREAK || no_data_streak >= MAX_NO_DATA_STREAK) {
            ESP_LOGW(TAG, "ECU stopped answering (errors %d, no data %d)", fail_streak, no_data_streak);
            return true;
        }
        update_rate(s);
    }
}

static void session(struct obd_link *s)
{
    if (!init_adapter(s)) {
        return;
    }
    while (obd_ble_is_connected()) {
        if (!connect_ecu(s)) {
            return;
        }
        if (!poll_values(s)) {
            return;
        }
    }
}

static void link_task(void *arg)
{
    struct obd_link *s = arg;
    if (!obd_ble_wait_ready(BT_READY_TIMEOUT_MS)) {
        ESP_LOGE(TAG, "Bluetooth controller not ready");
        set_state(s, OBD_LINK_OFF, "Bluetooth indisponible");
        /* Keep waiting: the host may still sync after a reset. */
        while (!obd_ble_wait_ready(60000)) {
        }
    }
    uint32_t delay_ms = RESCAN_DELAY_MS;
    char name[32];
    char detail[64];
    for (;;) {
        set_state(s, OBD_LINK_SCANNING, "");
        if (!obd_ble_scan(SCAN_MS, name, sizeof(name))) {
            set_state(s, OBD_LINK_NOT_FOUND, "branchez l'adaptateur et mettez le contact");
            vTaskDelay(pdMS_TO_TICKS(delay_ms));
            delay_ms = delay_ms * 2 > RESCAN_DELAY_MAX_MS ? RESCAN_DELAY_MAX_MS : delay_ms * 2;
            continue;
        }
        delay_ms = RESCAN_DELAY_MS;
        set_text(s, s->view.adapter, sizeof(s->view.adapter), name);
        set_text(s, s->view.version, sizeof(s->view.version), "");
        set_text(s, s->view.protocol, sizeof(s->view.protocol), "");
        set_state(s, OBD_LINK_CONNECTING, "");
        ESP_LOGI(TAG, "connecting to '%s'", name);
        if (!obd_ble_connect(CONNECT_TIMEOUT_MS, detail, sizeof(detail))) {
            set_state(s, OBD_LINK_NOT_FOUND, detail);
            vTaskDelay(pdMS_TO_TICKS(RESCAN_DELAY_MS));
            continue;
        }
        session(s);
        const bool lost = !obd_ble_is_connected();
        obd_ble_disconnect();
        set_state(s, OBD_LINK_NOT_FOUND, lost ? "liaison Bluetooth perdue" : "adaptateur réinitialisé");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

esp_err_t obd_link_start(obd_link_handle_t *out_handle)
{
    if (!out_handle) {
        return ESP_ERR_INVALID_ARG;
    }
    *out_handle = NULL;
    struct obd_link *s = calloc(1, sizeof(*s));
    if (!s) {
        return ESP_ERR_NO_MEM;
    }
    s->lock = xSemaphoreCreateMutex();
    s->rx = xStreamBufferCreate(RX_BUFFER_BYTES, 1);
    if (!s->lock || !s->rx) {
        goto fail;
    }
    s->view.state = OBD_LINK_OFF;
    s->focus = OBD_VALUES_ALL; /* until the UI says what it shows */
    const esp_err_t err = obd_ble_init(s->rx);
    if (err != ESP_OK) {
        goto fail_err;
    }
    if (xTaskCreate(link_task, "obd_link", TASK_STACK_BYTES, s, TASK_PRIORITY, NULL) != pdPASS) {
        /* NimBLE stays initialised (no safe teardown while the host runs). */
        ESP_LOGE(TAG, "no memory for the session task");
        return ESP_ERR_NO_MEM;
    }
    *out_handle = s;
    return ESP_OK;

fail:
    if (s->rx) {
        vStreamBufferDelete(s->rx);
    }
    if (s->lock) {
        vSemaphoreDelete(s->lock);
    }
    free(s);
    return ESP_ERR_NO_MEM;
fail_err:
    vStreamBufferDelete(s->rx);
    vSemaphoreDelete(s->lock);
    free(s);
    return err;
}
