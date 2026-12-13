// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Trouble codes overlay (tap on the codes card of the OBD status page): a
 * full-page scrolling list of the stored and pending codes with a French
 * description (GSP list "dtc_list", row template "drow"), then Fermer /
 * Relire / Effacer. Clearing takes two taps within 3 s; the first one shows
 * what clearing implies. The OBD session does the requests (source
 * obd_dtc_request); this file only shows obd_view_t.dtc.
 */

#include "app_ui_priv.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>

#define CLEAR_CONFIRM_TICKS 90 /* ~3 s at 33 ms */

#define COLOR_DANGER 0xE53935u
#define COLOR_WARN 0xF2DC8Au   /* pastel yellow, never orange */

/* ---------- summary (OBD page card and overlay status) ---------- */

static void join(char *buf, size_t len, const char *part)
{
    const size_t used = strlen(buf);
    if (used + 1 < len) {
        snprintf(buf + used, len - used, "%s%s", used ? " · " : "", part);
    }
}

int ui_dtc_summary(const obd_view_t *v, bool compact, char *title, size_t title_len, char *sub, size_t sub_len)
{
    const obd_dtc_view_t *d = &v->dtc;
    sub[0] = '\0';
    snprintf(title, title_len, "Codes défaut");
    if (d->status == OBD_DTC_CLEARING) {
        snprintf(sub, sub_len, "effacement…");
        return 0;
    }
    if (d->status == OBD_DTC_READING && d->generation == 0) {
        snprintf(sub, sub_len, "lecture…");
        return 0;
    }
    if (d->status == OBD_DTC_FAILED) {
        snprintf(sub, sub_len, "%s", d->error);
        return 1;
    }
    if (d->status == OBD_DTC_IDLE) {
        snprintf(sub, sub_len, "%s", v->state == OBD_LINK_LIVE ? "toucher pour lire" : "calculateur non connecté");
        return 0;
    }
    unsigned stored = 0, pending = 0;
    for (int i = 0; i < d->count; ++i) {
        if (d->codes[i].kind == OBD_DTC_PENDING) {
            pending++;
        } else {
            stored++;
        }
    }
    char part[24];
    if (d->count == 0) {
        snprintf(title, title_len, "Codes défaut : aucun");
        if (d->mil_known && d->mil_on) {
            join(sub, sub_len, "voyant allumé");
            return 2;
        }
        join(sub, sub_len, d->cleared ? "codes effacés" : d->mil_known ? "voyant moteur éteint" : "");
        return 0;
    }
    snprintf(title, title_len, "Codes défaut : %u%s", (unsigned)d->count, d->truncated ? "+" : "");
    if (d->mil_known && d->mil_on) {
        join(sub, sub_len, compact ? "voyant" : "voyant allumé");
    }
    if (stored) {
        snprintf(part, sizeof(part), "%u mémorisé%s", stored, stored > 1 ? "s" : "");
        join(sub, sub_len, part);
    }
    if (pending) {
        snprintf(part, sizeof(part), "%u en attente", pending);
        join(sub, sub_len, part);
    }
    return (stored || (d->mil_known && d->mil_on)) ? 2 : 1;
}

/* ---------- rows (render task) ---------- */

static gsp_err_t bind_row(esp_gsp_handle_t gsp, esp_gsp_row_t row, uint32_t item, void *ctx)
{
    struct app_ui *s = ctx;
    const ui_dtc_t *d = &s->dtc;
    if (!d->open || item >= d->count) {
        return GSP_OK; /* closed: the list is parking, its rows are not shown */
    }
    s->dtc.repaint.pending = true;
    const obd_dtc_t *c = &d->codes[item];
    const bool pending = c->kind == OBD_DTC_PENDING;
    const uint32_t color = ui_native_color(pending ? COLOR_WARN : COLOR_DANGER);
    char code[OBD_DTC_TEXT_LEN];
    obd_dtc_format(c->code, code);
    obd_dtc_describe(c->code, s->text2, sizeof(s->text2));
    esp_gsp_err_t err = esp_gsp_row_set_color(gsp, row, GSP_GAUGE_TEMPLATE_DROW_DR_CODE_FG_COLOR_SLOT, color);
    if (err == ESP_GSP_OK) {
        err = esp_gsp_row_set_text(gsp, row, GSP_GAUGE_TEMPLATE_DROW_DR_CODE_TEXT_SLOT, code);
    }
    if (err == ESP_GSP_OK) {
        err = esp_gsp_row_set_color(gsp, row, GSP_GAUGE_TEMPLATE_DROW_DR_KIND_FG_COLOR_SLOT, color);
    }
    if (err == ESP_GSP_OK) {
        err = esp_gsp_row_set_text(gsp, row, GSP_GAUGE_TEMPLATE_DROW_DR_KIND_TEXT_SLOT,
                                   pending ? "en attente" : "mémorisé");
    }
    if (err == ESP_GSP_OK) {
        err = esp_gsp_row_set_text(gsp, row, GSP_GAUGE_TEMPLATE_DROW_DR_DESC_TEXT_SLOT, s->text2);
    }
    /* A failure is usually a row recycled meanwhile (stale token): the
     * framework binds it again; not counted as a rejected update. */
    return err == ESP_GSP_OK ? GSP_OK : GSP_ERR_INVALID_ARG;
}

/* Copies the codes of the snapshot into the rows (stable while shown). */
static void take_codes(struct app_ui *s)
{
    ui_dtc_t *d = &s->dtc;
    const obd_dtc_view_t *v = &s->snap.obd.dtc;
    d->generation = v->generation;
    d->count = v->count <= OBD_DTC_MAX ? v->count : OBD_DTC_MAX;
    memcpy(d->codes, v->codes, sizeof(d->codes[0]) * d->count);
    if (d->list != ESP_GSP_LIST_NONE) {
        ui_note(s, esp_gsp_list_set_total(s->ui, d->list, d->count));
        ui_note(s, esp_gsp_list_refresh(s->ui, d->list));
    }
}

static void request(struct app_ui *s, bool clear)
{
    if (s->src.obd_dtc_request && s->snap.obd.state == OBD_LINK_LIVE) {
        s->src.obd_dtc_request(s->src.obd_ctx, clear);
    }
}

/* ---------- open / close / render ---------- */

void ui_dtc_init(struct app_ui *s)
{
    memset(&s->dtc, 0, sizeof(s->dtc));
    ui_dtc_t *d = &s->dtc;
    d->vis = -1;
    d->list = ESP_GSP_LIST_NONE;
    char *texts[] = {d->status, d->empty, d->empty2, d->warn1, d->warn2, d->clear_txt};
    for (size_t i = 0; i < sizeof(texts) / sizeof(texts[0]); ++i) {
        ui_text_cache_reset(texts[i]);
    }
}

void ui_dtc_open(struct app_ui *s)
{
    ui_dtc_t *d = &s->dtc;
    d->open = true;
    d->open_page = s->page;
    d->clear_armed_until = 0;
    /* Visible first: a hidden list parks its rows and cannot fill them. */
    ui_key_visible(s, &d->vis, GSP_GAUGE_OBJ_KEY_DTC, true);
    if (d->list == ESP_GSP_LIST_NONE) {
        d->list = esp_gsp_list_bind_component(s->ui, GSP_GAUGE_OBJ_KEY_DTC_LIST, bind_row, s);
        if (d->list == ESP_GSP_LIST_NONE) {
            ui_note(s, ESP_GSP_ERR_NO_MEM);
        }
    }
    take_codes(s);
    if (d->list != ESP_GSP_LIST_NONE) {
        ui_note(s, esp_gsp_list_scroll_to(s->ui, d->list, 0));
    }
    request(s, false); /* always fresh codes on open */
    ui_dtc_render(s);
}

void ui_dtc_close(struct app_ui *s)
{
    ui_dtc_t *d = &s->dtc;
    d->open = false;
    d->clear_armed_until = 0;
    ui_key_visible(s, &d->vis, GSP_GAUGE_OBJ_KEY_DTC, false);
}

static void capitalize(char *text)
{
    if (text[0] >= 'a' && text[0] <= 'z') {
        text[0] = (char)toupper((unsigned char)text[0]);
    }
}

void ui_dtc_render(struct app_ui *s)
{
    ui_dtc_t *d = &s->dtc;
    if (!d->open) {
        return;
    }
    const obd_view_t *v = &s->snap.obd;
    const obd_dtc_view_t *dv = &v->dtc;
    if (dv->generation != d->generation) {
        take_codes(s);
    }
    if (d->clear_armed_until && s->tick > d->clear_armed_until) {
        d->clear_armed_until = 0;
    }
    const bool live = v->state == OBD_LINK_LIVE;

    /* Status line: progress or error first, else the summary. */
    char title[UI_TEXT_MAX];
    (void)ui_dtc_summary(v, false, title, sizeof(title), s->text, sizeof(s->text));
    if (dv->status == OBD_DTC_READING) {
        snprintf(s->text, sizeof(s->text), "lecture des codes…");
    } else if (!live && dv->status != OBD_DTC_DONE) {
        snprintf(s->text, sizeof(s->text), "calculateur non connecté");
    }
    capitalize(s->text);
    ui_key_text(s, d->status, GSP_GAUGE_OBJ_KEY_DTC_STATUS, s->text);

    /* Message in place of an empty list. */
    const char *empty = "", *empty2 = "";
    if (d->count == 0) {
        switch (dv->status) {
        case OBD_DTC_READING: empty = "Lecture…"; break;
        case OBD_DTC_CLEARING: empty = "Effacement…"; break;
        case OBD_DTC_FAILED: empty = "Lecture impossible"; empty2 = dv->error; break;
        case OBD_DTC_DONE:
            empty = "Aucun code défaut"; /* "codes effacés" is on the status line */
            break;
        case OBD_DTC_IDLE:
        default:
            empty = live ? "" : "Calculateur non connecté";
            empty2 = live ? "" : "mettez le contact";
            break;
        }
    }
    ui_key_text(s, d->empty, GSP_GAUGE_OBJ_KEY_DTC_EMPTY, empty);
    ui_key_text(s, d->empty2, GSP_GAUGE_OBJ_KEY_DTC_EMPTY2, empty2);

    const bool armed = d->clear_armed_until != 0;
    ui_key_text(s, d->warn1, GSP_GAUGE_OBJ_KEY_DTC_WARN1, armed ? "Contact mis, moteur arrêté. Efface aussi" : "");
    ui_key_text(s, d->warn2, GSP_GAUGE_OBJ_KEY_DTC_WARN2, armed ? "les tests antipollution. Toucher encore." : "");
    ui_key_text(s, d->clear_txt, GSP_GAUGE_OBJ_KEY_DTC_CLEAR_TXT, armed ? "Confirmer" : "Effacer");
}

/* ---------- actions ---------- */

static void clear_tapped(struct app_ui *s)
{
    ui_dtc_t *d = &s->dtc;
    const obd_dtc_status_t st = s->snap.obd.dtc.status;
    if (s->snap.obd.state != OBD_LINK_LIVE || st == OBD_DTC_READING || st == OBD_DTC_CLEARING) {
        return; /* nothing to clear now; the status line says why */
    }
    if (!d->clear_armed_until) {
        d->clear_armed_until = s->tick + CLEAR_CONFIRM_TICKS;
    } else {
        d->clear_armed_until = 0;
        request(s, true);
    }
    ui_dtc_render(s);
}

bool ui_dtc_event(struct app_ui *s, const esp_gsp_event_t *event)
{
    ui_dtc_t *d = &s->dtc;
    if (!d->open) {
        return false;
    }
    switch (event->action_id) {
    case GSP_GAUGE_ACT_ID_DTC_BG:
        return true; /* taps on the background or the rows do nothing */
    case GSP_GAUGE_ACT_ID_DTC_CLOSE:
        ui_dtc_close(s);
        return true;
    case GSP_GAUGE_ACT_ID_DTC_READ:
        d->clear_armed_until = 0;
        request(s, false);
        ui_dtc_render(s);
        return true;
    case GSP_GAUGE_ACT_ID_DTC_CLEAR:
        clear_tapped(s);
        return true;
    default:
        return false;
    }
}
