// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * NimBLE central transport to a BLE ELM327 adapter.
 *
 * UUIDs are not hard-coded per model: after connecting, every service is
 * discovered and the first one offering a notify characteristic and a write
 * characteristic is used (known serial services FFF0, FFE0, 18F0 and the
 * vLinker one are tried first).
 *
 * Ownership: the session task calls the blocking API; the NimBLE host task
 * runs every callback below. Shared fields are written by the host task and
 * read by the session task after it was signalled through the event group
 * (FreeRTOS event bits give the needed ordering); `connected` is atomic.
 */

#include "obd_ble.h"

#include <ctype.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/event_groups.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"

static const char *TAG = "obd_ble";

#define BIT_SYNC (1u << 0)
#define BIT_SCAN_DONE (1u << 1)
#define BIT_LINK_READY (1u << 2)
#define BIT_LINK_FAIL (1u << 3)
#define BIT_DISCONNECTED (1u << 4)

#define MAX_SEEN 24
#define MAX_SERVICES 16
#define MAX_CHARS 16
#define WANTED_MTU 247
#define UUID_CCCD 0x2902
#define DISCONNECT_WAIT_MS 3000

/* Serial services of common adapters, tried in this order. */
static const uint16_t known_services16[] = {0xFFF0, 0xFFE0, 0x18F0};
/* vLinker / Vgate: E7810A71-73AE-499D-8C15-FAA9AEF0C3F2 */
static const ble_uuid128_t vlinker_service = BLE_UUID128_INIT(
    0xF2, 0xC3, 0xF0, 0xAE, 0xA9, 0xFA, 0x15, 0x8C, 0x9D, 0x49, 0xAE, 0x73, 0x71, 0x0A, 0x81, 0xE7);
/* Standard services that never carry the serial link. */
static const uint16_t standard_services16[] = {0x1800, 0x1801, 0x180A, 0x180F};
/* Name fragments of OBD adapters (upper case). */
static const char *const adapter_names[] = {
    "OBD", "ELM", "KW9", "KONNWEI", "VLINK", "V-LINK", "VGATE", "ICAR", "VEEPEAK",
};

typedef struct {
    ble_addr_t addr;
    char name[32];
    int8_t rssi;
    bool known_name;
    bool known_service;
} seen_t;

typedef struct {
    uint16_t start, end;
    ble_uuid_any_t uuid;
} svc_t;

static struct {
    StreamBufferHandle_t rx;
    EventGroupHandle_t events;
    uint8_t own_addr_type;
    seen_t seen[MAX_SEEN];
    int seen_count;
    int selected;                 /* index in seen, -1 if none */
    atomic_bool connected;
    uint16_t conn;
    /* Discovery (host task only until BIT_LINK_*). */
    svc_t services[MAX_SERVICES];
    int service_count;
    int order[MAX_SERVICES];      /* services to try, best first */
    int order_count;
    int order_pos;
    struct ble_gatt_chr chars[MAX_CHARS];
    int char_count;
    uint16_t notify_handle, notify_end, write_handle, cccd_handle;
    bool write_no_rsp, use_indicate, security_tried;
    char fail[48];
} b;

static int gap_event(struct ble_gap_event *event, void *arg);
void ble_store_config_init(void); /* NimBLE store, declared by applications */

/* ---------------- host lifecycle ---------------- */

static void on_sync(void)
{
    if (ble_hs_util_ensure_addr(0) != 0 || ble_hs_id_infer_auto(0, &b.own_addr_type) != 0) {
        ESP_LOGE(TAG, "no usable BLE address");
        return;
    }
    xEventGroupSetBits(b.events, BIT_SYNC);
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "host reset (reason %d)", reason);
    xEventGroupClearBits(b.events, BIT_SYNC);
}

static void host_task(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

esp_err_t obd_ble_init(StreamBufferHandle_t rx)
{
    b.rx = rx;
    b.selected = -1;
    b.conn = BLE_HS_CONN_HANDLE_NONE;
    atomic_store(&b.connected, false);
    b.events = xEventGroupCreate();
    if (!b.events) {
        return ESP_ERR_NO_MEM;
    }
    const esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed: %s", esp_err_to_name(err));
        vEventGroupDelete(b.events);
        b.events = NULL;
        return err;
    }
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_store_config_init();
    nimble_port_freertos_init(host_task);
    return ESP_OK;
}

bool obd_ble_wait_ready(uint32_t timeout_ms)
{
    return xEventGroupWaitBits(b.events, BIT_SYNC, pdFALSE, pdTRUE, pdMS_TO_TICKS(timeout_ms)) & BIT_SYNC;
}

/* ---------------- scanning ---------------- */

static bool name_is_adapter(const char *name)
{
    char up[32];
    size_t i = 0;
    for (; name[i] && i + 1 < sizeof(up); ++i) {
        up[i] = (char)toupper((unsigned char)name[i]);
    }
    up[i] = '\0';
    for (size_t k = 0; k < sizeof(adapter_names) / sizeof(adapter_names[0]); ++k) {
        if (strstr(up, adapter_names[k])) {
            return true;
        }
    }
    return false;
}

static bool is_known_service16(uint16_t u)
{
    for (size_t i = 0; i < sizeof(known_services16) / sizeof(known_services16[0]); ++i) {
        if (known_services16[i] == u) {
            return true;
        }
    }
    return false;
}

static void note_report(const ble_addr_t *addr, int8_t rssi, const uint8_t *data, uint8_t len)
{
    struct ble_hs_adv_fields f;
    if (ble_hs_adv_parse_fields(&f, data, len) != 0) {
        return;
    }
    int idx = -1;
    for (int i = 0; i < b.seen_count; ++i) {
        if (ble_addr_cmp(&b.seen[i].addr, addr) == 0) {
            idx = i;
            break;
        }
    }
    if (idx < 0) {
        if (b.seen_count >= MAX_SEEN) {
            return;
        }
        idx = b.seen_count++;
        memset(&b.seen[idx], 0, sizeof(b.seen[idx]));
        b.seen[idx].addr = *addr;
    }
    seen_t *s = &b.seen[idx];
    s->rssi = rssi;
    if (f.name && f.name_len > 0) {
        const size_t n = f.name_len < sizeof(s->name) - 1 ? f.name_len : sizeof(s->name) - 1;
        memcpy(s->name, f.name, n);
        s->name[n] = '\0';
        s->known_name = name_is_adapter(s->name);
    }
    for (int i = 0; i < f.num_uuids16; ++i) {
        s->known_service |= is_known_service16(f.uuids16[i].value);
    }
    for (int i = 0; i < f.num_uuids128; ++i) {
        s->known_service |= ble_uuid_cmp(&f.uuids128[i].u, &vlinker_service.u) == 0;
    }
}

bool obd_ble_scan(uint32_t scan_ms, char *name, size_t name_len)
{
    b.seen_count = 0;
    b.selected = -1;
    xEventGroupClearBits(b.events, BIT_SCAN_DONE);
    /* Active scan: names are often only in the scan response. */
    const struct ble_gap_disc_params params = {.filter_duplicates = 0, .passive = 0};
    const int rc = ble_gap_disc(b.own_addr_type, (int32_t)scan_ms, &params, gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "scan start failed (%d)", rc);
        return false;
    }
    xEventGroupWaitBits(b.events, BIT_SCAN_DONE, pdTRUE, pdTRUE, pdMS_TO_TICKS(scan_ms + 2000));
    if (ble_gap_disc_active()) {
        (void)ble_gap_disc_cancel();
    }
    int best = -1, best_score = 0;
    for (int i = 0; i < b.seen_count; ++i) {
        const seen_t *s = &b.seen[i];
        const int score = (s->known_name ? 2 : 0) + (s->known_service ? 1 : 0);
        if (score > 0) {
            ESP_LOGI(TAG, "candidate '%s' rssi %d (name %d, service %d)", s->name, s->rssi,
                     s->known_name, s->known_service);
        }
        if (score > best_score || (score == best_score && score > 0 && s->rssi > b.seen[best].rssi)) {
            best = i;
            best_score = score;
        }
    }
    ESP_LOGI(TAG, "scan: %d devices, %s", b.seen_count, best >= 0 ? "adapter found" : "no adapter");
    if (best < 0) {
        return false;
    }
    b.selected = best;
    snprintf(name, name_len, "%s", b.seen[best].name[0] ? b.seen[best].name : "adaptateur sans nom");
    return true;
}

/* ---------------- GATT discovery ---------------- */

static void link_fail(const char *why)
{
    snprintf(b.fail, sizeof(b.fail), "%s", why);
    ESP_LOGW(TAG, "link setup failed: %s", why);
    xEventGroupSetBits(b.events, BIT_LINK_FAIL);
}

static int on_cccd_written(uint16_t conn, const struct ble_gatt_error *error, struct ble_gatt_attr *attr,
                           void *arg);

static void write_cccd(void)
{
    const uint8_t value[2] = {b.use_indicate ? 0x02 : 0x01, 0x00};
    if (ble_gattc_write_flat(b.conn, b.cccd_handle, value, sizeof(value), on_cccd_written, NULL) != 0) {
        link_fail("abonnement impossible");
    }
}

static int on_cccd_written(uint16_t conn, const struct ble_gatt_error *error, struct ble_gatt_attr *attr,
                           void *arg)
{
    (void)conn;
    (void)attr;
    (void)arg;
    if (error->status == 0) {
        ESP_LOGI(TAG, "subscribed (notify 0x%04x, write 0x%04x%s)", b.notify_handle, b.write_handle,
                 b.write_no_rsp ? " no-rsp" : "");
        xEventGroupSetBits(b.events, BIT_LINK_READY);
        return 0;
    }
    const bool auth = error->status == BLE_HS_ATT_ERR(BLE_ATT_ERR_INSUFFICIENT_AUTHEN) ||
                      error->status == BLE_HS_ATT_ERR(BLE_ATT_ERR_INSUFFICIENT_ENC);
    if (auth && !b.security_tried) {
        /* The adapter wants an encrypted link: pair, then retry (ENC_CHANGE). */
        b.security_tried = true;
        ESP_LOGI(TAG, "adapter requires pairing");
        if (ble_gap_security_initiate(b.conn) == 0) {
            return 0;
        }
    }
    link_fail("abonnement refusé");
    return 0;
}

static void try_next_service(void);

static int on_dsc(uint16_t conn, const struct ble_gatt_error *error, uint16_t chr_val_handle,
                  const struct ble_gatt_dsc *dsc, void *arg)
{
    (void)conn;
    (void)chr_val_handle;
    (void)arg;
    if (error->status == 0) {
        if (ble_uuid_u16(&dsc->uuid.u) == UUID_CCCD && b.cccd_handle == 0) {
            b.cccd_handle = dsc->handle;
        }
        return 0;
    }
    if (error->status != BLE_HS_EDONE) {
        link_fail("lecture des descripteurs impossible");
        return 0;
    }
    if (b.cccd_handle == 0) {
        b.cccd_handle = b.notify_handle + 1; /* usual layout */
    }
    write_cccd();
    return 0;
}

static void pick_chars(int svc_index)
{
    const svc_t *svc = &b.services[svc_index];
    int notify = -1, write = -1;
    for (int i = 0; i < b.char_count; ++i) {
        const uint8_t p = b.chars[i].properties;
        if (notify < 0 && (p & (BLE_GATT_CHR_PROP_NOTIFY | BLE_GATT_CHR_PROP_INDICATE))) {
            notify = i;
        }
        if (write < 0 && (p & (BLE_GATT_CHR_PROP_WRITE | BLE_GATT_CHR_PROP_WRITE_NO_RSP))) {
            write = i;
        }
    }
    if (notify < 0 || write < 0) {
        try_next_service();
        return;
    }
    const struct ble_gatt_chr *n = &b.chars[notify];
    const struct ble_gatt_chr *w = &b.chars[write];
    b.notify_handle = n->val_handle;
    b.use_indicate = !(n->properties & BLE_GATT_CHR_PROP_NOTIFY);
    b.write_handle = w->val_handle;
    /* Write without response is faster and is what the adapters' apps use. */
    b.write_no_rsp = (w->properties & BLE_GATT_CHR_PROP_WRITE_NO_RSP) != 0;
    b.notify_end = svc->end;
    for (int i = 0; i < b.char_count; ++i) {
        if (b.chars[i].def_handle > n->val_handle && b.chars[i].def_handle - 1 < b.notify_end) {
            b.notify_end = b.chars[i].def_handle - 1;
        }
    }
    char uuid[BLE_UUID_STR_LEN];
    ESP_LOGI(TAG, "serial service %s", ble_uuid_to_str(&svc->uuid.u, uuid));
    b.cccd_handle = 0;
    if (b.notify_end <= b.notify_handle) {
        b.cccd_handle = b.notify_handle + 1;
        write_cccd();
        return;
    }
    if (ble_gattc_disc_all_dscs(b.conn, b.notify_handle, b.notify_end, on_dsc, NULL) != 0) {
        link_fail("lecture des descripteurs impossible");
    }
}

static int on_chr(uint16_t conn, const struct ble_gatt_error *error, const struct ble_gatt_chr *chr, void *arg)
{
    (void)conn;
    const int svc_index = (int)(intptr_t)arg;
    if (error->status == 0) {
        if (b.char_count < MAX_CHARS) {
            b.chars[b.char_count++] = *chr;
        }
        return 0;
    }
    if (error->status == BLE_HS_EDONE) {
        pick_chars(svc_index);
    } else {
        try_next_service();
    }
    return 0;
}

static void try_next_service(void)
{
    if (b.order_pos >= b.order_count) {
        link_fail("aucun service série trouvé");
        return;
    }
    const int idx = b.order[b.order_pos++];
    b.char_count = 0;
    const svc_t *s = &b.services[idx];
    if (ble_gattc_disc_all_chrs(b.conn, s->start, s->end, on_chr, (void *)(intptr_t)idx) != 0) {
        try_next_service();
    }
}

static int service_rank(const svc_t *s)
{
    if (s->uuid.u.type == BLE_UUID_TYPE_16) {
        const uint16_t u = s->uuid.u16.value;
        for (size_t i = 0; i < sizeof(known_services16) / sizeof(known_services16[0]); ++i) {
            if (known_services16[i] == u) {
                return (int)i;
            }
        }
        for (size_t i = 0; i < sizeof(standard_services16) / sizeof(standard_services16[0]); ++i) {
            if (standard_services16[i] == u) {
                return -1; /* never */
            }
        }
    } else if (ble_uuid_cmp(&s->uuid.u, &vlinker_service.u) == 0) {
        return 3;
    }
    return 10; /* unknown vendor service: tried last */
}

static int on_svc(uint16_t conn, const struct ble_gatt_error *error, const struct ble_gatt_svc *svc, void *arg)
{
    (void)conn;
    (void)arg;
    if (error->status == 0) {
        if (b.service_count < MAX_SERVICES) {
            svc_t *s = &b.services[b.service_count++];
            s->start = svc->start_handle;
            s->end = svc->end_handle;
            s->uuid = svc->uuid;
        }
        return 0;
    }
    if (error->status != BLE_HS_EDONE) {
        link_fail("découverte des services impossible");
        return 0;
    }
    /* Order: by rank, ignoring standard services. */
    b.order_count = 0;
    for (int rank = 0; rank <= 10; ++rank) {
        for (int i = 0; i < b.service_count; ++i) {
            if (service_rank(&b.services[i]) == rank) {
                b.order[b.order_count++] = i;
            }
        }
    }
    b.order_pos = 0;
    try_next_service();
    return 0;
}

static int on_mtu(uint16_t conn, const struct ble_gatt_error *error, uint16_t mtu, void *arg)
{
    (void)conn;
    (void)arg;
    if (error->status == 0) {
        ESP_LOGI(TAG, "MTU %u", mtu);
    }
    return 0;
}

static void start_discovery(void)
{
    b.service_count = 0;
    b.security_tried = false;
    (void)ble_gattc_exchange_mtu(b.conn, on_mtu, NULL);
    if (ble_gattc_disc_all_svcs(b.conn, on_svc, NULL) != 0) {
        link_fail("découverte des services impossible");
    }
}

/* ---------------- GAP events ---------------- */

static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_DISC:
        note_report(&event->disc.addr, event->disc.rssi, event->disc.data, event->disc.length_data);
        return 0;
#if MYNEWT_VAL(BLE_EXT_ADV)
    case BLE_GAP_EVENT_EXT_DISC:
        note_report(&event->ext_disc.addr, event->ext_disc.rssi, event->ext_disc.data,
                    event->ext_disc.length_data);
        return 0;
#endif
    case BLE_GAP_EVENT_DISC_COMPLETE:
        xEventGroupSetBits(b.events, BIT_SCAN_DONE);
        return 0;
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status != 0) {
            link_fail("connexion refusée");
            return 0;
        }
        b.conn = event->connect.conn_handle;
        atomic_store(&b.connected, true);
        xEventGroupClearBits(b.events, BIT_DISCONNECTED);
        ESP_LOGI(TAG, "connected");
        start_discovery();
        return 0;
    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGW(TAG, "disconnected (reason 0x%x)", event->disconnect.reason);
        atomic_store(&b.connected, false);
        b.conn = BLE_HS_CONN_HANDLE_NONE;
        snprintf(b.fail, sizeof(b.fail), "liaison perdue");
        xEventGroupSetBits(b.events, BIT_DISCONNECTED | BIT_LINK_FAIL);
        return 0;
    case BLE_GAP_EVENT_ENC_CHANGE:
        ESP_LOGI(TAG, "encryption %s", event->enc_change.status == 0 ? "on" : "failed");
        if (event->enc_change.status == 0 && b.cccd_handle != 0) {
            write_cccd();
        } else if (event->enc_change.status != 0) {
            link_fail("appairage refusé");
        }
        return 0;
    case BLE_GAP_EVENT_NOTIFY_RX:
        if (event->notify_rx.attr_handle == b.notify_handle && b.rx) {
            uint8_t buf[256];
            uint16_t len = OS_MBUF_PKTLEN(event->notify_rx.om);
            if (len > sizeof(buf)) {
                len = sizeof(buf);
            }
            if (ble_hs_mbuf_to_flat(event->notify_rx.om, buf, len, &len) == 0) {
                (void)xStreamBufferSend(b.rx, buf, len, 0);
            }
        }
        return 0; /* NimBLE frees the mbuf */
    case BLE_GAP_EVENT_MTU:
        return 0;
    case BLE_GAP_EVENT_REPEAT_PAIRING: {
        /* Forget the old bond and pair again. */
        struct ble_gap_conn_desc desc;
        if (ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0) {
            (void)ble_store_util_delete_peer(&desc.peer_id_addr);
        }
        return BLE_GAP_REPEAT_PAIRING_RETRY;
    }
    default:
        return 0;
    }
}

/* ---------------- session-task API ---------------- */

bool obd_ble_connect(uint32_t timeout_ms, char *detail, size_t detail_len)
{
    if (b.selected < 0) {
        snprintf(detail, detail_len, "aucun adaptateur choisi");
        return false;
    }
    b.fail[0] = '\0';
    b.notify_handle = b.write_handle = b.cccd_handle = 0;
    xEventGroupClearBits(b.events, BIT_LINK_READY | BIT_LINK_FAIL);
    const int rc = ble_gap_connect(b.own_addr_type, &b.seen[b.selected].addr, (int32_t)timeout_ms, NULL,
                                   gap_event, NULL);
    if (rc != 0) {
        snprintf(detail, detail_len, "connexion impossible (%d)", rc);
        return false;
    }
    const EventBits_t bits = xEventGroupWaitBits(b.events, BIT_LINK_READY | BIT_LINK_FAIL, pdTRUE, pdFALSE,
                                                 pdMS_TO_TICKS(timeout_ms + 5000));
    if (bits & BIT_LINK_READY) {
        return true;
    }
    snprintf(detail, detail_len, "%s", b.fail[0] ? b.fail : "délai de connexion dépassé");
    obd_ble_disconnect();
    if (!(bits & BIT_LINK_FAIL)) {
        (void)ble_gap_conn_cancel();
    }
    return false;
}

bool obd_ble_is_connected(void)
{
    return atomic_load(&b.connected);
}

bool obd_ble_write(const void *data, size_t len)
{
    const uint8_t *p = data;
    const uint16_t conn = b.conn;
    if (!obd_ble_is_connected() || b.write_handle == 0) {
        return false;
    }
    const uint16_t mtu = ble_att_mtu(conn);
    const size_t chunk_max = mtu > 3 ? mtu - 3u : 20u;
    while (len > 0) {
        const size_t n = len < chunk_max ? len : chunk_max;
        const int rc = b.write_no_rsp ? ble_gattc_write_no_rsp_flat(conn, b.write_handle, p, (uint16_t)n)
                                      : ble_gattc_write_flat(conn, b.write_handle, p, (uint16_t)n, NULL, NULL);
        if (rc != 0) {
            ESP_LOGW(TAG, "write failed (%d)", rc);
            return false;
        }
        p += n;
        len -= n;
    }
    return true;
}

void obd_ble_disconnect(void)
{
    if (!obd_ble_is_connected()) {
        return;
    }
    if (ble_gap_terminate(b.conn, BLE_ERR_REM_USER_CONN_TERM) == 0) {
        xEventGroupWaitBits(b.events, BIT_DISCONNECTED, pdFALSE, pdTRUE, pdMS_TO_TICKS(DISCONNECT_WAIT_MS));
    }
}
