// SPDX-License-Identifier: GPL-3.0-or-later
/* OBD status page (in whichever slot follows the gauges): link status,
 * adapter details, two values and the trouble codes card. Values that are missing, stale or
 * unsupported are never shown as numbers. */

#include "app_ui_priv.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* Rows of the scene (gen_gauge_scene.py OBD_ROWS). */
static const obd_value_id_t rows[UI_OBD_ROWS] = {OBD_V_RPM, OBD_V_BATTERY};

void ui_obd_reset(ui_obd_cache_t *c)
{
    char *texts[] = {c->state, c->sub, c->proto, c->detail, c->rate};
    for (size_t i = 0; i < sizeof(texts) / sizeof(texts[0]); ++i) {
        ui_text_cache_reset(texts[i]);
    }
    for (int i = 0; i < UI_OBD_ROWS; ++i) {
        ui_text_cache_reset(c->value[i]);
    }
    ui_text_cache_reset(c->dtc_main);
    ui_text_cache_reset(c->dtc_sub);
    c->dtc_level = -1;
    for (int i = 0; i < 3; ++i) {
        c->dtc_vis[i] = -1;
    }
}

/* Codes card: count and lamp, sub line grey / yellow / red. */
static void render_dtc_card(struct app_ui *s, int slot)
{
    const ui_slot_keys_t *k = &ui_slot_keys[slot];
    ui_obd_cache_t *c = &s->slots[slot].obd;
    const int level = ui_dtc_summary(&s->snap.obd, true, s->text, sizeof(s->text), s->text2, sizeof(s->text2));
    ui_key_text(s, c->dtc_main, k->dtc_main, s->text);
    if (level != c->dtc_level) {
        ui_text_cache_reset(c->dtc_sub); /* another label: push the text again */
        c->dtc_level = level;
    }
    for (int i = 0; i < 3; ++i) {
        ui_key_visible(s, &c->dtc_vis[i], k->dtc_sub[i], i == level);
    }
    ui_key_text(s, c->dtc_sub, k->dtc_sub[level], s->text2);
}

const char *ui_obd_state_text(obd_link_state_t st)
{
    switch (st) {
    case OBD_LINK_SCANNING: return "Recherche de l'adaptateur…";
    case OBD_LINK_NOT_FOUND: return "Adaptateur introuvable";
    case OBD_LINK_CONNECTING: return "Connexion à l'adaptateur…";
    case OBD_LINK_ADAPTER_INIT: return "Initialisation ELM327…";
    case OBD_LINK_ECU_CONNECTING: return "Connexion au calculateur…";
    case OBD_LINK_NO_ECU: return "Pas de calculateur";
    case OBD_LINK_LIVE: return "Connecté";
    case OBD_LINK_OFF:
    default: return "Bluetooth indisponible";
    }
}

/* "2350 tr/min", "-5 °C", "12,6 V"; "--" or "n/d" when not displayable. */
static void format_value(char *buf, size_t len, obd_value_id_t id, const obd_value_t *v)
{
    if (v->state == OBD_VALUE_UNSUPPORTED) {
        snprintf(buf, len, "n/d");
        return;
    }
    if (v->state != OBD_VALUE_OK || !isfinite(v->value)) {
        snprintf(buf, len, "--");
        return;
    }
    char num[16];
    ui_gauge_value_text(id, v->value, num, sizeof(num));
    snprintf(buf, len, "%s %s", num, obd_value_info(id)->unit);
}

void ui_obd_render(struct app_ui *s, int slot)
{
    const ui_slot_keys_t *k = &ui_slot_keys[slot];
    ui_obd_cache_t *c = &s->slots[slot].obd;
    const obd_view_t *v = &s->snap.obd;
    ui_key_text(s, c->state, k->obd_state, ui_obd_state_text(v->state));

    char sub[sizeof(v->adapter) + sizeof(v->version) + 4] = "";
    if (v->state >= OBD_LINK_CONNECTING && v->adapter[0]) {
        snprintf(sub, sizeof(sub), "%s%s%s", v->adapter, v->version[0] ? " · " : "", v->version);
        sub[UI_TEXT_MAX - 1] = '\0'; /* fits the text cache (names are ASCII) */
    }
    ui_key_text(s, c->sub, k->obd_sub, sub);

    const char *proto = "";
    if (v->state == OBD_LINK_ECU_CONNECTING) {
        proto = "recherche du protocole (jusqu'à 20 s)";
    } else if (v->state == OBD_LINK_LIVE) {
        proto = v->protocol;
    }
    ui_key_text(s, c->proto, k->obd_proto, proto);

    for (int i = 0; i < UI_OBD_ROWS; ++i) {
        format_value(s->text, sizeof(s->text), rows[i], &v->values[rows[i]]);
        ui_key_text(s, c->value[i], k->obd_val[i], s->text);
    }
    render_dtc_card(s, slot);
    ui_key_text(s, c->detail, k->obd_detail, v->detail);

    if (v->state == OBD_LINK_LIVE) {
        char hz[16];
        ui_format_decimal(hz, sizeof(hz), v->rate_hz, 1);
        snprintf(s->text, sizeof(s->text), "%s requêtes/s", hz);
    } else {
        s->text[0] = '\0';
    }
    ui_key_text(s, c->rate, k->obd_rate, s->text);
}
