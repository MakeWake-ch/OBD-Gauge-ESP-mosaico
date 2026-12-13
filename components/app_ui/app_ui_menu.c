// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Page settings overlay: the display style pill ("Chiffre" / "Aiguille")
 * on top, then a scrolling list, one column (GSP list "menu_list", row
 * template "mrow"). Edit mode (long press on a gauge page) changes the page
 * right away: style, value, delete (two taps). Brightness
 * and red line are global settings, shown in both modes. Add mode (tap on
 * the "+" page) creates a page on a value tap and shows it. The page list is
 * saved once, when the overlay closes.
 *
 * Values the car does not provide are listed after the others, greyed and
 * ignored. The row order is fixed while the menu is open.
 */

#include "app_ui_priv.h"

#include <stdio.h>
#include <string.h>

#include "ui_layout.h"

#define DELETE_CONFIRM_TICKS 90 /* ~3 s at 33 ms */

#define COLOR_WHITE 0xFFFFFFu
#define COLOR_GREY 0x8A8A8Au
#define COLOR_DISABLED 0x4A4A4Au
#define COLOR_ACCENT 0x4BA82Eu  /* Skoda green */
#define COLOR_DANGER 0xE53935u
#define COLOR_BUTTON 0x2E2E2Eu

/* Scene pixel format is RGB565 (mosaico gsp_bundle.cmake), rounded like the
 * scene compiler so a button disc of the card colour is invisible. */
#define native ui_native_color

static obd_value_mask_t unsupported_mask(const struct app_ui *s)
{
    obd_value_mask_t m = 0;
    for (int i = 0; i < OBD_V_COUNT; ++i) {
        if (s->snap.obd.values[i].state == OBD_VALUE_UNSUPPORTED) {
            m |= OBD_VALUE_BIT(i);
        }
    }
    return m;
}

static bool value_supported(const struct app_ui *s, int value)
{
    return !(s->menu.unsupported & OBD_VALUE_BIT(value));
}

/* ---------- row binding (render task) ---------- */

typedef struct {
    const char *name, *detail, *center;
    uint32_t name_color, detail_color, center_color;
    bool buttons;
} row_look_t;

static void describe_row(struct app_ui *s, const ui_menu_row_t *row, row_look_t *o, char *buf, size_t len)
{
    const ui_menu_t *m = &s->menu;
    *o = (row_look_t) {"", "", "", COLOR_WHITE, COLOR_GREY, COLOR_WHITE, false};
    switch (row->kind) {
    case UI_MROW_BRIGHTNESS:
    case UI_MROW_REDLINE:
        o->buttons = true;
        o->name = "−";
        o->detail = "+";
        o->detail_color = COLOR_WHITE;
        if (row->kind == UI_MROW_BRIGHTNESS) {
            snprintf(buf, len, "Luminosité %u %%", (unsigned)s->gauges.brightness);
        } else {
            snprintf(buf, len, "Zone rouge %u", (unsigned)s->gauges.redline_rpm);
        }
        o->center = buf;
        break;
    case UI_MROW_VALUE: {
        const obd_value_info_t *info = obd_value_info((obd_value_id_t)row->value);
        o->name = info->name;
        if (!value_supported(s, row->value)) {
            o->name_color = COLOR_DISABLED;
        } else if (!m->add_mode && row->value == m->value) {
            o->name_color = o->detail_color = COLOR_ACCENT;
            o->detail = "✓";
        } else {
            o->detail = info->unit;
        }
        break;
    }
    case UI_MROW_DELETE:
    default:
        o->center = m->delete_armed_until ? "Encore une fois" : "Supprimer cette page";
        o->center_color = COLOR_DANGER;
        break;
    }
}

static gsp_err_t bind_row(esp_gsp_handle_t gsp, esp_gsp_row_t row, uint32_t item, void *ctx)
{
    struct app_ui *s = ctx;
    if (!s->menu.open || item >= s->menu.row_count) {
        return GSP_OK; /* closed: the list is parking, its rows are not shown */
    }
    row_look_t look;
    s->menu.repaint.pending = true;
    describe_row(s, &s->menu.rows[item], &look, s->text, sizeof(s->text));
    const uint32_t btn = native(look.buttons ? COLOR_BUTTON : UI_MENU_CARD);
    esp_gsp_err_t err = esp_gsp_row_set_color(gsp, row, GSP_GAUGE_TEMPLATE_MROW_MR_BTN_L_COLOR_SLOT, btn);
    if (err == ESP_GSP_OK) {
        err = esp_gsp_row_set_color(gsp, row, GSP_GAUGE_TEMPLATE_MROW_MR_BTN_R_COLOR_SLOT, btn);
    }
    if (err == ESP_GSP_OK) {
        err = esp_gsp_row_set_color(gsp, row, GSP_GAUGE_TEMPLATE_MROW_MR_NAME_FG_COLOR_SLOT, native(look.name_color));
    }
    if (err == ESP_GSP_OK) {
        err = esp_gsp_row_set_text(gsp, row, GSP_GAUGE_TEMPLATE_MROW_MR_NAME_TEXT_SLOT, look.name);
    }
    if (err == ESP_GSP_OK) {
        err = esp_gsp_row_set_color(gsp, row, GSP_GAUGE_TEMPLATE_MROW_MR_DETAIL_FG_COLOR_SLOT,
                                    native(look.detail_color));
    }
    if (err == ESP_GSP_OK) {
        err = esp_gsp_row_set_text(gsp, row, GSP_GAUGE_TEMPLATE_MROW_MR_DETAIL_TEXT_SLOT, look.detail);
    }
    if (err == ESP_GSP_OK) {
        err = esp_gsp_row_set_color(gsp, row, GSP_GAUGE_TEMPLATE_MROW_MR_CENTER_FG_COLOR_SLOT,
                                    native(look.center_color));
    }
    if (err == ESP_GSP_OK) {
        err = esp_gsp_row_set_text(gsp, row, GSP_GAUGE_TEMPLATE_MROW_MR_CENTER_TEXT_SLOT, look.center);
    }
    /* A failure here is usually a row recycled meanwhile (stale token, seen
     * with the simulator's queued binds): the framework binds it again, so
     * it is not counted as a rejected update. */
    return err == ESP_GSP_OK ? GSP_OK : GSP_ERR_INVALID_ARG;
}

/* ---------- list content ---------- */

static void build_rows(struct app_ui *s)
{
    ui_menu_t *m = &s->menu;
    m->unsupported = unsupported_mask(s);
    uint16_t n = 0;
    m->rows[n++] = (ui_menu_row_t) {UI_MROW_BRIGHTNESS, 0};
    m->rows[n++] = (ui_menu_row_t) {UI_MROW_REDLINE, 0};
    /* What the car provides first, then the greyed rest. */
    for (int pass = 0; pass < 2; ++pass) {
        for (int i = 0; i < OBD_V_COUNT; ++i) {
            const uint8_t v = ui_menu_value_order[i];
            if (value_supported(s, v) == (pass == 0)) {
                m->rows[n++] = (ui_menu_row_t) {UI_MROW_VALUE, v};
            }
        }
    }
    if (!m->add_mode && s->gauges.count > 1) {
        m->rows[n++] = (ui_menu_row_t) {UI_MROW_DELETE, 0};
    }
    m->row_count = n;
}

static void refresh_rows(struct app_ui *s)
{
    if (s->menu.list != ESP_GSP_LIST_NONE) {
        ui_note(s, esp_gsp_list_refresh(s->ui, s->menu.list));
    }
}

static int row_of_value(const ui_menu_t *m, int value)
{
    for (int i = 0; i < m->row_count; ++i) {
        if (m->rows[i].kind == UI_MROW_VALUE && m->rows[i].value == value) {
            return i;
        }
    }
    return -1;
}

static void bind_list(struct app_ui *s)
{
    if (s->menu.list == ESP_GSP_LIST_NONE) {
        s->menu.list = esp_gsp_list_bind_component(s->ui, GSP_GAUGE_OBJ_KEY_MENU_LIST, bind_row, s);
        if (s->menu.list == ESP_GSP_LIST_NONE) {
            ui_note(s, ESP_GSP_ERR_NO_MEM);
        }
    }
}

/* ---------- open / close / render ---------- */

void ui_menu_init(struct app_ui *s)
{
    memset(&s->menu, 0, sizeof(s->menu));
    s->menu.vis = -1;
    s->menu.list = ESP_GSP_LIST_NONE;
    s->menu.pill_x = -1;
    ui_text_cache_reset(s->menu.title);
}

void ui_menu_open(struct app_ui *s, bool add_mode, int gauge_page)
{
    ui_menu_t *m = &s->menu;
    m->open = true;
    m->add_mode = add_mode;
    m->page = add_mode ? -1 : gauge_page;
    m->value = add_mode ? OBD_V_RPM : s->gauges.pages[gauge_page].value;
    m->style = add_mode ? APP_UI_GAUGE_DIGITAL : s->gauges.pages[gauge_page].style;
    m->dirty = false;
    m->delete_armed_until = 0;
    m->open_page = s->page;
    build_rows(s);
    /* Visible first: a hidden list parks its rows and cannot fill them. */
    ui_key_visible(s, &m->vis, GSP_GAUGE_OBJ_KEY_MENU, true);
    bind_list(s);
    if (m->list != ESP_GSP_LIST_NONE) {
        ui_note(s, esp_gsp_list_set_total(s->ui, m->list, m->row_count));
        refresh_rows(s);
        /* Edit mode: the current value in view, two rows below the top. */
        const int r = add_mode ? -1 : row_of_value(m, m->value);
        const int32_t y = r * UI_MENU_ROW_H;
        const bool hidden_below = (r + 1) * UI_MENU_ROW_H > UI_MENU_LIST_H;
        ui_note(s, esp_gsp_list_scroll_to(s->ui, m->list, hidden_below ? y - 2 * UI_MENU_ROW_H : 0));
    }
    ui_menu_render(s);
}

void ui_menu_close(struct app_ui *s)
{
    ui_menu_t *m = &s->menu;
    if (m->dirty && s->src.save_gauges) {
        s->src.save_gauges(s->src.store_ctx, &s->gauges);
    }
    m->dirty = false;
    m->open = false;
    m->delete_armed_until = 0;
    ui_key_visible(s, &m->vis, GSP_GAUGE_OBJ_KEY_MENU, false);
}

/* Periodic (TEXT_TICKS) and after changes: title, delete timeout, values
 * the car stopped (or started) providing. */
void ui_menu_render(struct app_ui *s)
{
    ui_menu_t *m = &s->menu;
    if (!m->open) {
        return;
    }
    ui_key_visible(s, &m->vis, GSP_GAUGE_OBJ_KEY_MENU, true);
    ui_key_text(s, m->title, GSP_GAUGE_OBJ_KEY_MENU_TITLE, m->add_mode ? "NOUVELLE PAGE" : "RÉGLAGES DE LA PAGE");
    ui_key_i32(s, &m->pill_x, GSP_GAUGE_OBJ_KEY_MENU_PILL, GSP_GAUGE_PROP_KEY_X,
               m->style == APP_UI_GAUGE_NEEDLE ? UI_MENU_PILL_X1 : UI_MENU_PILL_X0);
    bool changed = false;
    if (m->delete_armed_until && s->tick > m->delete_armed_until) {
        m->delete_armed_until = 0;
        changed = true;
    }
    const obd_value_mask_t unsupported = unsupported_mask(s);
    if (unsupported != m->unsupported) {
        m->unsupported = unsupported; /* greyed in place, order kept */
        changed = true;
    }
    if (changed) {
        refresh_rows(s);
    }
}

/* ---------- actions ---------- */

static void edited(struct app_ui *s)
{
    s->menu.dirty = true;
    ui_gauge_config_changed(s, -1);
    refresh_rows(s);
}

static void pick_value(struct app_ui *s, int value)
{
    ui_menu_t *m = &s->menu;
    if (!value_supported(s, value)) {
        return; /* greyed: the car does not provide it */
    }
    m->value = value;
    if (!m->add_mode) {
        s->gauges.pages[m->page].value = (uint8_t)value;
        edited(s);
        return;
    }
    if (ui_gauges_add(&s->gauges, (obd_value_id_t)value, (app_ui_gauge_style_t)m->style)) {
        m->dirty = true;
        ui_menu_close(s);
        ui_gauge_config_changed(s, UI_PAGE_FIRST_SLOT + s->gauges.count - 1);
    }
}

static void pick_style(struct app_ui *s, int style)
{
    ui_menu_t *m = &s->menu;
    if (style == m->style) {
        return;
    }
    m->style = style;
    if (!m->add_mode) {
        s->gauges.pages[m->page].style = (uint8_t)style;
        edited(s);
    }
    ui_menu_render(s); /* moves the pill */
}

static void delete_page(struct app_ui *s)
{
    ui_menu_t *m = &s->menu;
    if (m->add_mode || s->gauges.count <= 1) {
        return;
    }
    if (!m->delete_armed_until) {
        m->delete_armed_until = s->tick + DELETE_CONFIRM_TICKS;
        refresh_rows(s);
        return;
    }
    const int page = m->page;
    if (ui_gauges_remove(&s->gauges, page)) {
        m->dirty = true;
        ui_menu_close(s);
        const int show = page < s->gauges.count ? page : s->gauges.count - 1;
        ui_gauge_config_changed(s, UI_PAGE_FIRST_SLOT + show);
    }
}

/* zone: -1 left third, 0 middle, +1 right third of the row. */
static void row_tapped(struct app_ui *s, const ui_menu_row_t *row, int zone)
{
    switch (row->kind) {
    case UI_MROW_BRIGHTNESS:
        if (zone != 0) {
            /* Applied on the next refresh, saved when the menu closes. */
            s->gauges.brightness = ui_brightness_step(s->gauges.brightness, zone);
            s->menu.dirty = true;
            refresh_rows(s);
        }
        break;
    case UI_MROW_REDLINE:
        if (zone != 0) {
            s->gauges.redline_rpm = ui_redline_step(s->gauges.redline_rpm, zone);
            edited(s);
        }
        break;
    case UI_MROW_VALUE:
        pick_value(s, row->value);
        break;
    case UI_MROW_DELETE:
    default:
        delete_page(s);
        break;
    }
}

bool ui_menu_event(struct app_ui *s, const esp_gsp_event_t *event)
{
    ui_menu_t *m = &s->menu;
    if (!m->open) {
        return false;
    }
    const uint32_t act = event->action_id;
    if (act == GSP_GAUGE_ACT_ID_MENU_BG) {
        return true; /* taps on the background do nothing */
    }
    if (act == GSP_GAUGE_ACT_ID_MENU_CLOSE) {
        ui_menu_close(s);
        return true;
    }
    if (act == GSP_GAUGE_ACT_ID_MENU_STYLE_D || act == GSP_GAUGE_ACT_ID_MENU_STYLE_N) {
        pick_style(s, act == GSP_GAUGE_ACT_ID_MENU_STYLE_N ? APP_UI_GAUGE_NEEDLE : APP_UI_GAUGE_DIGITAL);
        return true;
    }
    const int zone = act == GSP_GAUGE_ACT_ID_MENU_ROW_L   ? -1
                     : act == GSP_GAUGE_ACT_ID_MENU_ROW_C ? 0
                     : act == GSP_GAUGE_ACT_ID_MENU_ROW_R ? 1
                                                          : 2;
    if (zone == 2) {
        return false;
    }
    if (event->list == m->list && event->item < m->row_count) {
        const ui_menu_row_t row = m->rows[event->item];
        row_tapped(s, &row, zone);
    }
    return true;
}
