// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/*
 * Private state of the app_ui controller, shared by its page renderers
 * (app_ui.c: core + G-force, app_ui_compass.c, app_ui_chrono.c). Everything
 * here runs on the GSP render task; see README.md for ownership.
 */

#include <stdbool.h>
#include <stdint.h>

#include "app_ui.h"
#include "ui_format.h"
#include "ui_gauge.h"
#include "ui_scene_keys.h"
#include "ui_rose.h"
#include "ui_trace.h"

#define UI_ROSE_LABELS 12   /* N, E, S, O + 8 numbers */

/* Last values pushed to GSP: setters are only called on change, keeping the
 * command queue short (GSP queue depth is limited). */
typedef struct {
    int32_t dot_x, dot_y;
    int32_t peak[MOTION_PEAK_COUNT];
    int32_t batt_w;
    uint32_t batt_color;
    int calib_visible;  /* -1 unknown, 0 hidden, 1 shown */
    float scale_g;
    char g_total[UI_TEXT_MAX], g_lat[UI_TEXT_MAX], g_long[UI_TEXT_MAX], g_cap[UI_TEXT_MAX];
    char peak_l[UI_TEXT_MAX], peak_r[UI_TEXT_MAX], batt[UI_TEXT_MAX];
    char title[UI_TEXT_MAX];
    ui_calib_text_t calib;
} ui_cache_t;

typedef struct {
    int32_t label_x[UI_ROSE_LABELS], label_y[UI_ROSE_LABELS];
    int vis_labels, vis_main, vis_cal, vis_head_ok, vis_head_dim, vis_warn;
    uint32_t bar_color[3];
    char heading[UI_TEXT_MAX], heading_dim[UI_TEXT_MAX], card[UI_TEXT_MAX];
    char quality[UI_TEXT_MAX], warn[UI_TEXT_MAX], hint[UI_TEXT_MAX];
    char cal_t1[UI_TEXT_MAX], cal_t2[UI_TEXT_MAX], cal_pct[UI_TEXT_MAX], cal_hint[UI_TEXT_MAX];
    char cal_ai[UI_TEXT_MAX];
    int rose_mode;          /* -1 none, 0 ticks, 1 dim ticks, 2 sectors */
    float rose_heading;
    uint64_t rose_sectors;
} ui_compass_cache_t;

typedef struct {
    int pitch_vis[3], roll_vis[3];          /* white / yellow / red value boxes */
    char pitch_txt[3][UI_TEXT_MAX], roll_txt[3][UI_TEXT_MAX];
    int32_t side_rot, rear_rot;
    uint32_t side_tint, rear_tint;
    char pitch_cap[UI_TEXT_MAX], pitch_max[UI_TEXT_MAX], roll_max[UI_TEXT_MAX];
} ui_tilt_cache_t;

typedef struct {
    int vis_arc_w, vis_arc_g, vis_dot, vis_big_w, vis_big_g;
    int32_t arc_w, arc_g;
    char badge[UI_TEXT_MAX], big_w[UI_TEXT_MAX], big_g[UI_TEXT_MAX], sub[UI_TEXT_MAX];
    char rec0[UI_TEXT_MAX], rec1[UI_TEXT_MAX], rec1_cap[UI_TEXT_MAX];
} ui_chrono_cache_t;

#define UI_OBD_ROWS 2

typedef struct {
    char state[UI_TEXT_MAX], sub[UI_TEXT_MAX], proto[UI_TEXT_MAX], detail[UI_TEXT_MAX], rate[UI_TEXT_MAX];
    char value[UI_OBD_ROWS][UI_TEXT_MAX];
    char dtc_main[UI_TEXT_MAX], dtc_sub[UI_TEXT_MAX];
    int dtc_level;            /* sub line shown: 0 grey, 1 yellow, 2 red, -1 unknown */
    int dtc_vis[3];
} ui_obd_cache_t;

/* GSP 1.5.1 repaints a list row label only over its new text: a shorter
 * text leaves the old one visible around it. After rows are bound, the
 * container behind the (transparent) list is switched between black and an
 * invisible near-black on the next tick, which repaints the whole list area. */
typedef struct {
    bool pending;   /* rows were bound since the last repaint */
    bool alt;       /* background currently the near-black variant */
} ui_list_repaint_t;

void ui_list_repaint(struct app_ui *s, ui_list_repaint_t *r, uint16_t bind);

/* Trouble codes overlay (app_ui_dtc.c). */
typedef struct {
    bool open;
    int open_page;                 /* physical page when opened (a swipe closes) */
    uint32_t clear_armed_until;    /* tick until a 2nd tap clears, 0 = not armed */
    uint32_t generation;           /* obd_dtc_view_t.generation shown */
    uint8_t count;                 /* rows of the list (copy: stable while shown) */
    obd_dtc_t codes[OBD_DTC_MAX];
    esp_gsp_list_t list;           /* bound once, ESP_GSP_LIST_NONE until then */
    ui_list_repaint_t repaint;
    int vis;
    char status[UI_TEXT_MAX], empty[UI_TEXT_MAX], empty2[UI_TEXT_MAX];
    char warn1[UI_TEXT_MAX], warn2[UI_TEXT_MAX], clear_txt[UI_TEXT_MAX];
} ui_dtc_t;

/* What one generic page slot shows, and what was pushed to GSP. */
typedef struct {
    int kind;                 /* ui_vpage_kind_t applied, -1 unknown */
    int vis_gauge, vis_obd, vis_plus, vis_dig, vis_ndl, vis_mm;
    /* Static gauge content (scale, ticks, labels, zones) applied for: */
    int st_value, st_style;   /* -1: to apply */
    uint16_t st_redline;
    int tick_shown[2];        /* tick image index visible per style, -1 none */
    int level;                /* colour set shown (0 white, 1 yellow, 2 red), -1 unknown */
    int32_t arc_w, arc_c;     /* white arc and coloured arc values */
    int32_t angle;            /* needle angle pushed */
    float needle_f;           /* smoothed needle position, 0..1 */
    char big[UI_TEXT_MAX], small[UI_TEXT_MAX], note[UI_TEXT_MAX], status[UI_TEXT_MAX];
    char min[UI_TEXT_MAX], max[UI_TEXT_MAX], plus_count[UI_TEXT_MAX];
    ui_obd_cache_t obd;
} ui_slot_t;

/* Rows of the settings list (app_ui_menu.c). */
typedef enum {
    UI_MROW_BRIGHTNESS = 0, /* "−" left third, "+" right third */
    UI_MROW_REDLINE,
    UI_MROW_VALUE,       /* one OBD value */
    UI_MROW_DELETE,      /* edit mode with more than one page, two taps */
} ui_mrow_kind_t;

typedef struct {
    uint8_t kind;   /* ui_mrow_kind_t */
    uint8_t value;  /* obd_value_id_t of UI_MROW_VALUE */
} ui_menu_row_t;

#define UI_MENU_ROWS_MAX (3 + OBD_V_COUNT)

/* Page settings overlay. */
typedef struct {
    bool open;
    bool add_mode;            /* chooser of the "+" page */
    int page;                 /* gauge page being edited */
    int value;                /* selected value (obd_value_id_t) */
    int style;                /* selected style */
    bool dirty;               /* config changed: save on close */
    uint32_t delete_armed_until; /* tick until a 2nd tap deletes, 0 = not armed */
    int open_page;            /* physical page when opened (a swipe closes) */
    /* Rows of the scrolling list, built when the menu opens (stable while
     * it is open: a value the car stops answering is greyed, not moved). */
    ui_menu_row_t rows[UI_MENU_ROWS_MAX];
    uint16_t row_count;
    obd_value_mask_t unsupported;  /* greyed values the rows were drawn with */
    esp_gsp_list_t list;           /* bound once, ESP_GSP_LIST_NONE until then */
    ui_list_repaint_t repaint;
    /* GSP caches */
    int vis;
    int32_t pill_x;
    char title[UI_TEXT_MAX];
} ui_menu_t;

/* Property batch scratch (one atomic GSP command), instance-owned: a full
 * batch is ~1 KB, too large for the render task stack. */
typedef struct {
    gsp_component_property_update_t up[ESP_GSP_COMPONENT_BATCH_MAX];
    size_t n;
} ui_batch_t;

struct app_ui {
    esp_gsp_handle_t ui;
    ui_batch_t batch;
    app_ui_sources_t src;
    void *timer;
    uint32_t tick;
    uint16_t page;
    app_ui_snapshot_t snap;  /* instance buffer: no large stack objects */
    ui_cache_t cache;
    ui_compass_cache_t cmp;
    ui_chrono_cache_t chr;
    ui_tilt_cache_t tilt;
    /* Gauge pages */
    app_ui_gauges_t gauges;
    ui_slot_t slots[UI_SLOTS];
    ui_menu_t menu;
    ui_dtc_t dtc;
    float trip_min[OBD_V_COUNT], trip_max[OBD_V_COUNT];
    bool trip_valid[OBD_V_COUNT];
    obd_value_mask_t wanted_focus, wanted_bg;
    int brightness_applied;                   /* % pushed to the display, -1 none */
    /* Last page remembered across power cycles (app_ui.c). */
    int start_page;                           /* to show on the first refresh, -1 done */
    int page_saved;                           /* last page handed to save_page, -1 none */
    uint16_t page_seen;                       /* page being watched before saving it */
    uint32_t page_seen_tick;                  /* tick it appeared */
    uint32_t bounce_tick;                     /* tick of the end bounce request, 0 none */
    int dots_shown;                           /* page dots laid out, -1 unknown */
    int32_t dot_x;                            /* current page dot */
    int vis_batt, vis_volt, volt_level;
    char volt[UI_TEXT_MAX];
    char text[UI_TEXT_MAX];
    char text2[UI_TEXT_MAX];
    ui_calib_text_t calib_text;
    ui_trace_t trace;                         /* canvas buffers, render-task owned */
    float trace_x[MOTION_TRAIL_LEN + 1];      /* canvas coordinates, oldest first */
    float trace_y[MOTION_TRAIL_LEN + 1];
    uint32_t trace_n;                         /* points in the last render */
    uint32_t trace_sig;                       /* signature of the last render */
    bool canvas_ready;
    ui_rose_t rose;                           /* compass canvas, render-task owned */
    bool rose_ready;
    app_ui_stats_t stats;
};

/* Cached GSP setters (app_ui.c). Each records errors in stats.last_error. */
void ui_note(struct app_ui *s, esp_err_t err);
void ui_set_text(struct app_ui *s, char *cache, const char *text,
                 esp_err_t (*setter)(esp_gsp_handle_t, const char *));
void ui_set_pos(struct app_ui *s, int32_t *cx, int32_t *cy, int32_t x, int32_t y,
                esp_err_t (*setter)(esp_gsp_handle_t, int32_t, int32_t));
void ui_set_int(struct app_ui *s, int32_t *cache, int32_t v,
                esp_err_t (*setter)(esp_gsp_handle_t, int32_t));
void ui_set_visible(struct app_ui *s, int *cache, bool visible,
                    esp_err_t (*setter)(esp_gsp_handle_t, bool));
void ui_set_color(struct app_ui *s, uint32_t *cache, uint32_t rgb,
                  esp_err_t (*setter)(esp_gsp_handle_t, uint32_t));
/* Marks a text cache as unknown so the next set always runs. */
void ui_text_cache_reset(char *cache);

/* Inclinometer page (app_ui_tilt.c). */
void ui_tilt_init(struct app_ui *s);
void ui_tilt_render(struct app_ui *s);
void ui_tilt_long_press(struct app_ui *s);
void ui_tilt_button(struct app_ui *s);

/* Compass page (app_ui_compass.c): NOT built while the page is hidden; kept
 * for a future GPS-assisted compass (needs build_compass_page() in the scene). */
esp_gsp_err_t ui_compass_init(struct app_ui *s);
void ui_compass_deinit(struct app_ui *s);
void ui_compass_render(struct app_ui *s);
void ui_compass_long_press(struct app_ui *s);
void ui_compass_button(struct app_ui *s);

/* Key-based cached setters (generic page slots). */
void ui_key_text(struct app_ui *s, char *cache, gsp_component_key_t key, const char *text);
void ui_key_visible(struct app_ui *s, int *cache, gsp_component_key_t key, bool visible);
void ui_key_i32(struct app_ui *s, int32_t *cache, gsp_component_key_t key, gsp_property_key_t prop,
                int32_t v);

/* OBD status page group of a slot (app_ui_obd.c). */
void ui_obd_reset(ui_obd_cache_t *c);
void ui_obd_render(struct app_ui *s, int slot);
const char *ui_obd_state_text(obd_link_state_t st);

/* Gauge page slots (app_ui_gauge.c). */
void ui_gauge_init(struct app_ui *s);
/* Physical page shown; handles the end bounce, dots and OBD wishes. */
void ui_gauge_track(struct app_ui *s, uint16_t page);
/* Every tick, any page: trip min/max, slot contents (one scale per tick). */
void ui_gauge_update(struct app_ui *s);
void ui_gauge_refresh(struct app_ui *s);           /* gauge pages and menu */
void ui_gauge_render_header(struct app_ui *s);     /* battery or car voltage */
const char *ui_gauge_page_title(struct app_ui *s, uint16_t page);
void ui_gauge_button(struct app_ui *s);
bool ui_gauge_event(struct app_ui *s, const esp_gsp_event_t *event);
/* Config changed (menu): re-apply slots and pages, optionally show page. */
void ui_gauge_config_changed(struct app_ui *s, int show_page);

/* Settings overlay (app_ui_menu.c). */
void ui_menu_init(struct app_ui *s);
void ui_menu_open(struct app_ui *s, bool add_mode, int gauge_page);
void ui_menu_close(struct app_ui *s);
void ui_menu_render(struct app_ui *s);
bool ui_menu_event(struct app_ui *s, const esp_gsp_event_t *event);

/* Trouble codes overlay (app_ui_dtc.c). */
void ui_dtc_init(struct app_ui *s);
void ui_dtc_open(struct app_ui *s);
void ui_dtc_close(struct app_ui *s);
void ui_dtc_render(struct app_ui *s);
bool ui_dtc_event(struct app_ui *s, const esp_gsp_event_t *event);
/* Card summary of the last read: main line, sub line and its level
 * (0 grey, 1 yellow, 2 red). Shared by the OBD page (compact: shorter lamp
 * word to fit the card) and the overlay. */
int ui_dtc_summary(const obd_view_t *v, bool compact, char *title, size_t title_len, char *sub, size_t sub_len);

/* Native (RGB565) colour of a 0xRRGGBB value, rounded like the scene
 * compiler (list row colour slots). */
static inline uint32_t ui_native_color(uint32_t rgb)
{
    const uint32_t r = ((rgb >> 16) & 0xFFu) * 31u + 127u;
    const uint32_t g = ((rgb >> 8) & 0xFFu) * 63u + 127u;
    const uint32_t b = (rgb & 0xFFu) * 31u + 127u;
    return ((r / 255u) << 11) | ((g / 255u) << 5) | (b / 255u);
}

/* Chrono page (app_ui_chrono.c). */
void ui_chrono_init(struct app_ui *s);
void ui_chrono_render(struct app_ui *s);
void ui_chrono_button(struct app_ui *s);
void ui_chrono_long_press(struct app_ui *s);
