// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Gauge pages. The scene has UI_SLOTS generic pages after the motion pages;
 * each slot shows a gauge (digital or needle), the OBD status page or the
 * "+" page, following the user's page list (ui_gauge.h). Unused slots sit
 * after the last page and bounce back like the end of a list.
 *
 * GSP queue: the static content of a gauge (scale labels, ticks, zones) is
 * pushed as one property batch plus its texts, for at most one slot per
 * refresh, so the command queue never overflows.
 */

#include "app_ui_priv.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "obd_sched.h"
#include "ui_layout.h"

#define NO_CACHE INT32_MIN
#define TEXT_TICKS 3            /* gauge texts at ~10 Hz */
#define OBD_TICKS 6             /* OBD status page at ~5 Hz */
#define NEEDLE_GAIN 0.35f       /* needle smoothing per 33 ms tick (~80 ms lag) */
#define KIND_BUDGET 3           /* slot kind switches per refresh */
#define BOUNCE_TIMEOUT_TICKS 30 /* ~1 s for the end bounce animation */
#define PI_F 3.14159265f

/* ---------- key-based cached setters ---------- */

void ui_key_text(struct app_ui *s, char *cache, gsp_component_key_t key, const char *text)
{
    if (strcmp(cache, text) == 0) {
        return;
    }
    const esp_err_t err = esp_gsp_component_set_text(s->ui, key, text);
    ui_note(s, err);
    if (err == ESP_GSP_OK) {
        snprintf(cache, UI_TEXT_MAX, "%s", text);
    }
}

void ui_key_visible(struct app_ui *s, int *cache, gsp_component_key_t key, bool visible)
{
    if (*cache == (int)visible) {
        return;
    }
    const esp_err_t err = esp_gsp_component_set_visible(s->ui, key, visible);
    ui_note(s, err);
    if (err == ESP_GSP_OK) {
        *cache = visible;
    }
}

void ui_key_i32(struct app_ui *s, int32_t *cache, gsp_component_key_t key, gsp_property_key_t prop, int32_t v)
{
    if (*cache == v) {
        return;
    }
    const gsp_value_t value = {.type = GSP_VALUE_I32, .data = {.i32 = v}};
    const esp_err_t err = esp_gsp_component_set_property(s->ui, key, prop, &value);
    ui_note(s, err);
    if (err == ESP_GSP_OK) {
        *cache = v;
    }
}

typedef ui_batch_t batch_t;

static batch_t *batch_begin(struct app_ui *s)
{
    s->batch.n = 0;
    return &s->batch;
}

static void batch_i32(batch_t *b, gsp_component_key_t key, gsp_property_key_t prop, int32_t v)
{
    if (b->n < ESP_GSP_COMPONENT_BATCH_MAX) {
        b->up[b->n++] = (gsp_component_property_update_t) {key, prop, {.type = GSP_VALUE_I32, .data = {.i32 = v}}};
    }
}

static void batch_visible(batch_t *b, gsp_component_key_t key, bool visible)
{
    if (b->n < ESP_GSP_COMPONENT_BATCH_MAX) {
        b->up[b->n++] = (gsp_component_property_update_t) {
            key, GSP_GAUGE_PROP_KEY_VISIBLE, {.type = GSP_VALUE_BOOL, .data = {.boolean = visible}}};
    }
}

static bool batch_send(struct app_ui *s, const batch_t *b)
{
    if (b->n == 0) {
        return true;
    }
    const esp_err_t err = esp_gsp_component_set_properties(s->ui, b->up, b->n);
    ui_note(s, err);
    return err == ESP_GSP_OK;
}

/* ---------- state ---------- */

static void slot_reset(ui_slot_t *sl)
{
    memset(sl, 0, sizeof(*sl));
    sl->kind = -1;
    sl->vis_gauge = sl->vis_obd = sl->vis_plus = sl->vis_dig = sl->vis_ndl = sl->vis_mm = -1;
    sl->st_value = sl->st_style = -1;
    sl->tick_shown[0] = sl->tick_shown[1] = -1;
    sl->level = -1;
    sl->arc_w = sl->arc_c = sl->angle = NO_CACHE;
    char *texts[] = {sl->big, sl->small, sl->note, sl->status, sl->min, sl->max, sl->plus_count};
    for (size_t i = 0; i < sizeof(texts) / sizeof(texts[0]); ++i) {
        ui_text_cache_reset(texts[i]);
    }
    ui_obd_reset(&sl->obd);
}

void ui_gauge_init(struct app_ui *s)
{
    if (!s->src.load_gauges || !s->src.load_gauges(s->src.store_ctx, &s->gauges)) {
        ui_gauges_default(&s->gauges);
    }
    (void)ui_gauges_sanitize(&s->gauges);
    for (int k = 0; k < UI_SLOTS; ++k) {
        slot_reset(&s->slots[k]);
    }
    s->dots_shown = -1;
    s->dot_x = NO_CACHE;
    s->vis_batt = s->vis_volt = s->volt_level = -1;
    ui_text_cache_reset(s->volt);
    s->wanted_focus = s->wanted_bg = UINT64_MAX;
    ui_menu_init(s);
    ui_dtc_init(s);
    s->brightness_applied = -1;
}

/* On the render task, which is the display's only frame producer: the panel
 * command is serialized with frame transfers. */
static void apply_brightness(struct app_ui *s)
{
    if (s->src.set_brightness && s->brightness_applied != s->gauges.brightness) {
        s->src.set_brightness(s->src.display_ctx, s->gauges.brightness);
        s->brightness_applied = s->gauges.brightness;
    }
}

static int current_slot(const struct app_ui *s)
{
    return s->page >= UI_PAGE_FIRST_SLOT ? (int)s->page - UI_PAGE_FIRST_SLOT : -1;
}

/* ---------- static content of a slot ---------- */

static void apply_kind(struct app_ui *s, int k, ui_vpage_kind_t kind)
{
    ui_slot_t *sl = &s->slots[k];
    const ui_slot_keys_t *key = &ui_slot_keys[k];
    ui_key_visible(s, &sl->vis_gauge, key->gauge, kind == UI_VPAGE_GAUGE);
    ui_key_visible(s, &sl->vis_obd, key->obd, kind == UI_VPAGE_OBD);
    ui_key_visible(s, &sl->vis_plus, key->plus, kind == UI_VPAGE_PLUS);
    if (sl->vis_gauge == (kind == UI_VPAGE_GAUGE) && sl->vis_obd == (kind == UI_VPAGE_OBD) &&
        sl->vis_plus == (kind == UI_VPAGE_PLUS)) {
        sl->kind = kind;
    }
}

static bool static_current(const struct app_ui *s, int k)
{
    const ui_slot_t *sl = &s->slots[k];
    const app_ui_gauge_page_t *pg = &s->gauges.pages[k];
    return sl->st_value == pg->value && sl->st_style == pg->style &&
           (pg->value != OBD_V_RPM || sl->st_redline == s->gauges.redline_rpm);
}

/* Zone arc from fraction f0 to f1 of the dial (hidden when empty). */
static void batch_zone(batch_t *b, gsp_component_key_t key, float f0, float f1)
{
    const bool shown = f1 > f0;
    if (shown) {
        batch_i32(b, key, GSP_GAUGE_PROP_KEY_START_ANGLE, ui_gauge_angle(f0));
        batch_i32(b, key, GSP_GAUGE_PROP_KEY_VALUE, (int32_t)lroundf((f1 - f0) * 1000.0f));
    }
    batch_visible(b, key, shown);
}

static void apply_static(struct app_ui *s, int k)
{
    ui_slot_t *sl = &s->slots[k];
    const ui_slot_keys_t *key = &ui_slot_keys[k];
    const app_ui_gauge_page_t *pg = &s->gauges.pages[k];
    const obd_value_id_t id = (obd_value_id_t)pg->value;
    const int style = pg->style == APP_UI_GAUGE_NEEDLE ? APP_UI_GAUGE_NEEDLE : APP_UI_GAUGE_DIGITAL;
    const bool needle = style == APP_UI_GAUGE_NEEDLE;
    ui_gauge_scale_t sc;
    ui_gauge_scale(id, s->gauges.redline_rpm, &sc);
    const int variant = ui_tick_variant(sc.intervals);

    batch_t *b = batch_begin(s);
    const gsp_component_key_t *ticks = needle ? key->nticks : key->dticks;
    if (sl->tick_shown[style] >= 0 && sl->tick_shown[style] != variant) {
        batch_visible(b, ticks[sl->tick_shown[style]], false);
    }
    if (variant >= 0) {
        batch_visible(b, ticks[variant], true);
    }
    const gsp_component_key_t *labels = needle ? key->nlabel : key->dlabel;
    const float cx = needle ? UI_N_CX : UI_D_CX, cy = needle ? UI_N_CY : UI_D_CY;
    const float r = needle ? UI_N_LABEL_R : UI_D_LABEL_R;
    const int w = needle ? UI_N_LABEL_W : UI_D_LABEL_W, h = needle ? UI_N_LABEL_H : UI_D_LABEL_H;
    for (int i = 0; i < UI_SLOT_LABELS; ++i) {
        const bool used = i <= sc.intervals;
        if (used) {
            const float a = (UI_DIAL_START_DEG + UI_DIAL_SWEEP_DEG * (float)i / (float)sc.intervals) * PI_F / 180.0f;
            batch_i32(b, labels[i], GSP_GAUGE_PROP_KEY_X, (int32_t)lroundf(cx + r * sinf(a)) - w / 2);
            batch_i32(b, labels[i], GSP_GAUGE_PROP_KEY_Y, (int32_t)lroundf(cy - r * cosf(a)) - h / 2);
        }
        batch_visible(b, labels[i], used);
    }
    const gsp_component_key_t *zones = needle ? key->nzone : key->dzone;
    const float fd = isfinite(sc.danger_from) ? ui_gauge_fraction(&sc, sc.danger_from) : 1.0f;
    const float fw = isfinite(sc.warn_from) ? ui_gauge_fraction(&sc, sc.warn_from) : fd;
    batch_zone(b, zones[0], fw, fd);
    batch_zone(b, zones[1], fd, isfinite(sc.danger_from) ? 1.0f : fd);
    if (!batch_send(s, b)) {
        return; /* retried on a later refresh */
    }
    sl->tick_shown[style] = variant;

    bool ok = true;
    char buf[8];
    for (int i = 0; i <= sc.intervals && i < UI_SLOT_LABELS; ++i) {
        ui_gauge_label(&sc, i, buf, sizeof(buf));
        const esp_err_t err = esp_gsp_component_set_text(s->ui, labels[i], buf);
        ui_note(s, err);
        ok &= err == ESP_GSP_OK;
    }
    const esp_err_t err = needle ? esp_gsp_component_set_text(s->ui, key->ncap, ui_gauge_dial_caption(id))
                                 : esp_gsp_component_set_text(s->ui, key->unit, obd_value_info(id)->unit);
    ui_note(s, err);
    ok &= err == ESP_GSP_OK;
    ui_key_visible(s, &sl->vis_dig, key->dig, !needle);
    ui_key_visible(s, &sl->vis_ndl, key->ndl, needle);
    if (ok) {
        sl->st_value = pg->value;
        sl->st_style = style;
        sl->st_redline = s->gauges.redline_rpm;
        /* Dynamic content follows on the next render. */
        sl->level = -1;
        sl->arc_w = sl->arc_c = sl->angle = NO_CACHE;
        ui_text_cache_reset(sl->big);
        ui_text_cache_reset(sl->small);
    }
}

/* Brings slot contents in line with the page list: the visible slot and its
 * neighbours first, then the others; one gauge static update per refresh. */
static void prepare_slots(struct app_ui *s)
{
    int order[UI_SLOTS];
    int n = 0;
    const int c = current_slot(s) < 0 ? 0 : current_slot(s);
    const int first[] = {c, c + 1, c - 1};
    for (size_t i = 0; i < sizeof(first) / sizeof(first[0]); ++i) {
        if (first[i] >= 0 && first[i] < UI_SLOTS) {
            order[n++] = first[i];
        }
    }
    for (int k = 0; k < UI_SLOTS; ++k) {
        if (k != c && k != c + 1 && k != c - 1) {
            order[n++] = k;
        }
    }
    int kinds = 0;
    bool static_done = false;
    for (int i = 0; i < n; ++i) {
        const int k = order[i];
        const ui_vpage_kind_t kind = ui_vpage_kind(&s->gauges, k);
        if (s->slots[k].kind != (int)kind && kinds < KIND_BUDGET) {
            apply_kind(s, k, kind);
            kinds++;
        }
        if (kind == UI_VPAGE_GAUGE && !static_done && !static_current(s, k)) {
            apply_static(s, k);
            static_done = true;
        }
    }
}

/* ---------- dynamic content ---------- */

static void update_trip(struct app_ui *s)
{
    for (int i = 0; i < OBD_V_COUNT; ++i) {
        const obd_value_t *v = &s->snap.obd.values[i];
        if (v->state != OBD_VALUE_OK || !isfinite(v->value)) {
            continue;
        }
        if (!s->trip_valid[i]) {
            s->trip_min[i] = s->trip_max[i] = v->value;
            s->trip_valid[i] = true;
        } else {
            s->trip_min[i] = fminf(s->trip_min[i], v->value);
            s->trip_max[i] = fmaxf(s->trip_max[i], v->value);
        }
    }
}

static void set_level(struct app_ui *s, int k, int level, bool needle)
{
    ui_slot_t *sl = &s->slots[k];
    const ui_slot_keys_t *key = &ui_slot_keys[k];
    batch_t *b = batch_begin(s);
    for (int i = 0; i < 3; ++i) {
        if (needle) {
            batch_visible(b, key->needle[i], i == level);
            batch_visible(b, key->small[i], i == level);
        } else {
            batch_visible(b, key->big[i], i == level);
            if (i > 0) {
                batch_visible(b, key->arc[i], i == level);
            }
        }
    }
    if (batch_send(s, b)) {
        sl->level = level;
        sl->arc_c = sl->angle = NO_CACHE;
        ui_text_cache_reset(sl->big);
        ui_text_cache_reset(sl->small);
    }
}

static void render_gauge(struct app_ui *s, int k, bool texts)
{
    ui_slot_t *sl = &s->slots[k];
    const ui_slot_keys_t *key = &ui_slot_keys[k];
    if (sl->kind != UI_VPAGE_GAUGE || !static_current(s, k)) {
        return; /* prepare_slots() first */
    }
    const app_ui_gauge_page_t *pg = &s->gauges.pages[k];
    const obd_value_id_t id = (obd_value_id_t)pg->value;
    const bool needle = pg->style == APP_UI_GAUGE_NEEDLE;
    ui_gauge_scale_t sc;
    ui_gauge_scale(id, s->gauges.redline_rpm, &sc);
    const obd_value_t *v = &s->snap.obd.values[id];
    const bool ok = v->state == OBD_VALUE_OK && isfinite(v->value);
    const int level = ok ? ui_gauge_level(&sc, v->value) : 0;
    const float f = ok ? ui_gauge_fraction(&sc, v->value) : 0.0f;
    if (level != sl->level) {
        set_level(s, k, level, needle);
        if (level != sl->level) {
            return;
        }
    }
    if (needle) {
        sl->needle_f += (f - sl->needle_f) * NEEDLE_GAIN;
        if (fabsf(f - sl->needle_f) < 0.001f) {
            sl->needle_f = f;
        }
        ui_key_i32(s, &sl->angle, key->needle[level], GSP_GAUGE_PROP_KEY_ANGLE, ui_gauge_angle(sl->needle_f));
    } else {
        const int32_t fill = (int32_t)lroundf(f * 1000.0f);
        ui_key_i32(s, &sl->arc_w, key->arc[0], GSP_GAUGE_PROP_KEY_VALUE, level == 0 ? fill : 0);
        if (level > 0) {
            ui_key_i32(s, &sl->arc_c, key->arc[level], GSP_GAUGE_PROP_KEY_VALUE, fill);
        }
    }
    if (!texts) {
        return;
    }
    char num[16];
    ui_gauge_value_text(id, ok ? v->value : NAN, num, sizeof(num));
    if (needle) {
        ui_key_text(s, sl->small, key->small[level], num);
    } else {
        ui_key_text(s, sl->big, key->big[level], num);
    }
    const char *note = "";
    if (v->state == OBD_VALUE_UNSUPPORTED) {
        note = "non disponible sur ce véhicule";
    } else if (ok && isfinite(sc.cold_below) && v->value < sc.cold_below) {
        note = "moteur froid";
    }
    ui_key_text(s, sl->note, key->note, note);

    /* Trip min/max while connected, otherwise what the link is doing. */
    const bool live = s->snap.obd.state == OBD_LINK_LIVE;
    ui_key_visible(s, &sl->vis_mm, key->mm, live);
    ui_key_text(s, sl->status, key->status, live ? "" : ui_obd_state_text(s->snap.obd.state));
    if (live) {
        ui_gauge_value_text(id, s->trip_valid[id] ? s->trip_min[id] : NAN, num, sizeof(num));
        ui_key_text(s, sl->min, key->min, num);
        ui_gauge_value_text(id, s->trip_valid[id] ? s->trip_max[id] : NAN, num, sizeof(num));
        ui_key_text(s, sl->max, key->max, num);
    }
}

static void render_plus(struct app_ui *s, int k)
{
    snprintf(s->text, sizeof(s->text), "%d page%s de jauges sur %d", s->gauges.count,
             s->gauges.count > 1 ? "s" : "", APP_UI_GAUGE_MAX);
    ui_key_text(s, s->slots[k].plus_count, ui_slot_keys[k].plus_count, s->text);
}

/* ---------- pages, dots, OBD wishes ---------- */

static void update_wanted(struct app_ui *s)
{
    obd_value_mask_t focus = 0, bg = 0;
    for (int i = 0; i < s->gauges.count; ++i) {
        bg |= OBD_VALUE_BIT(s->gauges.pages[i].value);
    }
    const int k = current_slot(s);
    const ui_vpage_kind_t kind = ui_vpage_kind(&s->gauges, k);
    if (kind == UI_VPAGE_GAUGE) {
        focus |= OBD_VALUE_BIT(s->gauges.pages[k].value);
    } else if (kind == UI_VPAGE_OBD) {
        focus |= OBD_VALUE_BIT(OBD_V_RPM) | OBD_VALUE_BIT(OBD_V_SPEED) | OBD_VALUE_BIT(OBD_V_COOLANT) |
                 OBD_VALUE_BIT(OBD_V_BATTERY);
    }
    if (s->snap.external_power) {
        focus |= OBD_VALUE_BIT(OBD_V_BATTERY); /* car voltage in the header */
    }
    bg &= ~focus;
    if ((focus != s->wanted_focus || bg != s->wanted_bg) && s->src.obd_set_wanted) {
        s->src.obd_set_wanted(s->src.obd_ctx, focus, bg);
        s->wanted_focus = focus;
        s->wanted_bg = bg;
    }
}

static void layout_dots(struct app_ui *s, int total, int page)
{
    const int32_t x0 = UI_CX - ((total - 1) * UI_PAGE_DOT_STEP) / 2 - UI_PAGE_DOT / 2;
    if (s->dots_shown != total) {
        batch_t *b = batch_begin(s);
        for (int i = 0; i < UI_DOTS; ++i) {
            if (i < total) {
                batch_i32(b, ui_dot_keys[i], GSP_GAUGE_PROP_KEY_X, x0 + i * UI_PAGE_DOT_STEP);
            }
            batch_visible(b, ui_dot_keys[i], i < total);
        }
        if (batch_send(s, b)) {
            s->dots_shown = total;
        }
    }
    const int shown = page < total ? page : total - 1;
    ui_key_i32(s, &s->dot_x, GSP_GAUGE_OBJ_KEY_PAGE_DOT, GSP_GAUGE_PROP_KEY_X, x0 + shown * UI_PAGE_DOT_STEP);
}

void ui_gauge_track(struct app_ui *s, uint16_t page)
{
    const int total = UI_PAGE_FIRST_SLOT + ui_vpage_count(&s->gauges);
    if (page >= total) {
        /* Past the last page: bounce back once the finger is lifted. The
         * animation is requested once (repeating it restarts it); if it has
         * not landed after a while, jump. */
        bool dragging = false;
        (void)esp_gsp_page_flow_is_dragging(s->ui, GSP_GAUGE_OBJ_KEY_PAGES, &dragging);
        if (dragging) {
            s->bounce_tick = 0;
        } else if (s->bounce_tick == 0 || s->tick - s->bounce_tick > BOUNCE_TIMEOUT_TICKS) {
            const bool animated = s->bounce_tick == 0;
            ui_note(s, esp_gsp_page_flow_set_page(s->ui, GSP_GAUGE_OBJ_KEY_PAGES, (uint16_t)(total - 1), animated));
            s->bounce_tick = s->tick ? s->tick : 1;
        }
    } else {
        s->bounce_tick = 0;
    }
    if (s->dtc.open && page != s->dtc.open_page) {
        ui_dtc_close(s); /* the user swiped away */
    }
    if (s->menu.open && page != s->menu.open_page) {
        ui_menu_close(s); /* the user swiped away */
    }
    layout_dots(s, total, page);
    update_wanted(s);
}

const char *ui_gauge_page_title(struct app_ui *s, uint16_t page)
{
    const int k = (int)page - UI_PAGE_FIRST_SLOT;
    switch (ui_vpage_kind(&s->gauges, k)) {
    case UI_VPAGE_GAUGE: return ui_gauge_title((obd_value_id_t)s->gauges.pages[k].value);
    case UI_VPAGE_OBD: return "ÉTAT OBD";
    case UI_VPAGE_PLUS: return "AJOUTER";
    case UI_VPAGE_NONE:
    default: return "";
    }
}

void ui_gauge_render_header(struct app_ui *s)
{
    const obd_value_t *b = &s->snap.obd.values[OBD_V_BATTERY];
    const bool volt = s->snap.external_power && b->state == OBD_VALUE_OK && isfinite(b->value);
    ui_key_visible(s, &s->vis_batt, GSP_GAUGE_OBJ_KEY_BATT_BOX, !volt);
    ui_key_visible(s, &s->vis_volt, GSP_GAUGE_OBJ_KEY_VOLT_BOX, volt);
    if (!volt) {
        return;
    }
    /* Resting battery 12.4-12.7 V, charging 13.5-14.5 V. */
    const float v = b->value;
    const int level = (v < 11.5f || v > 15.2f) ? 2 : (v < 12.0f || v > 14.9f) ? 1 : 0;
    if (level != s->volt_level) {
        batch_t *bt = batch_begin(s);
        for (int i = 0; i < 3; ++i) {
            batch_visible(bt, ui_volt_keys[i], i == level);
        }
        if (!batch_send(s, bt)) {
            return;
        }
        s->volt_level = level;
        ui_text_cache_reset(s->volt);
    }
    char num[16];
    ui_format_decimal(num, sizeof(num), v, 1);
    snprintf(s->text, sizeof(s->text), "%s V", num);
    ui_key_text(s, s->volt, ui_volt_keys[level], s->text);
}

void ui_gauge_update(struct app_ui *s)
{
    apply_brightness(s);
    update_trip(s);
    prepare_slots(s);
}

void ui_gauge_refresh(struct app_ui *s)
{
    const int k = current_slot(s);
    if (k >= 0 && k < UI_SLOTS) {
        switch (ui_vpage_kind(&s->gauges, k)) {
        case UI_VPAGE_GAUGE:
            render_gauge(s, k, (s->tick % TEXT_TICKS) == 0);
            break;
        case UI_VPAGE_OBD:
            if ((s->tick % OBD_TICKS) == 0) {
                ui_obd_render(s, k);
            }
            break;
        case UI_VPAGE_PLUS:
            render_plus(s, k);
            break;
        case UI_VPAGE_NONE:
        default:
            break;
        }
    }
    if (s->menu.open && (s->tick % TEXT_TICKS) == 0) {
        ui_menu_render(s);
    }
    if (s->dtc.open && (s->tick % TEXT_TICKS) == 0) {
        ui_dtc_render(s);
    }
    if (s->menu.open) {
        ui_list_repaint(s, &s->menu.repaint, GSP_GAUGE_BIND_MENU_LIST_BG);
    }
    if (s->dtc.open) {
        ui_list_repaint(s, &s->dtc.repaint, GSP_GAUGE_BIND_DTC_LIST_BG);
    }
}

#define LIST_BG_NATIVE 0x0000u     /* BG, black */
#define LIST_BG_NATIVE_ALT 0x0001u /* lowest blue step: not visible */

void ui_list_repaint(struct app_ui *s, ui_list_repaint_t *r, uint16_t bind)
{
    if (!r->pending) {
        return;
    }
    r->pending = false;
    r->alt = !r->alt;
    ui_note(s, esp_gsp_set_color(s->ui, bind, r->alt ? LIST_BG_NATIVE_ALT : LIST_BG_NATIVE));
}

void ui_gauge_button(struct app_ui *s)
{
    if (s->dtc.open) {
        ui_dtc_close(s);
        return;
    }
    if (s->menu.open) {
        ui_menu_close(s);
        return;
    }
    const int k = current_slot(s);
    if (ui_vpage_kind(&s->gauges, k) == UI_VPAGE_GAUGE) {
        s->trip_valid[s->gauges.pages[k].value] = false; /* restart the trip min/max */
    }
}

bool ui_gauge_event(struct app_ui *s, const esp_gsp_event_t *event)
{
    if (event->type != ESP_GSP_EVENT_CALL) {
        return false;
    }
    if (ui_menu_event(s, event) || ui_dtc_event(s, event)) {
        return true;
    }
    for (int k = 0; k < UI_SLOTS; ++k) {
        if (event->action_id == ui_slot_long_act[k] && ui_vpage_kind(&s->gauges, k) == UI_VPAGE_GAUGE) {
            ui_menu_open(s, false, k);
            return true;
        }
        if (event->action_id == ui_slot_dtc_act[k] && ui_vpage_kind(&s->gauges, k) == UI_VPAGE_OBD) {
            ui_dtc_open(s);
            return true;
        }
        if (event->action_id == ui_slot_plus_act[k] && ui_vpage_kind(&s->gauges, k) == UI_VPAGE_PLUS) {
            ui_menu_open(s, true, -1);
            return true;
        }
    }
    return false;
}

void ui_gauge_config_changed(struct app_ui *s, int show_page)
{
    (void)ui_gauges_sanitize(&s->gauges);
    if (show_page >= 0) {
        ui_note(s, esp_gsp_page_flow_set_page(s->ui, GSP_GAUGE_OBJ_KEY_PAGES, (uint16_t)show_page, false));
        s->page = (uint16_t)show_page;
    }
    /* Slots, dots, title and OBD wishes follow on the next refreshes. */
    s->dots_shown = -1;
}
