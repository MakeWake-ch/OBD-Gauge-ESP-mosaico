// SPDX-License-Identifier: GPL-3.0-or-later
/* Gauge UI controller: refresh timer, page tracking, G-force rendering. */

/* Canvas APIs take the raw bind id (GSP docs: reference/api.md). Defined
 * before app_ui_priv.h, which includes bundle_gsp.h. */
#define GSP_BUNDLE_ENABLE_RAW_IDS 1
#include "app_ui_priv.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bundle_gsp.h"
#include "ui_layout.h"

#define REFRESH_MS 33           /* ~30 fps for the moving dot */
#define PAGE_POLL_TICKS 3       /* page index polled every ~100 ms */
#define SLOW_TICKS 15           /* texts and battery every ~0.5 s */
#define TILT_TICKS 3            /* silhouettes and angles at ~10 Hz */
#define CHRONO_TICKS 2          /* running time at ~15 Hz */
#define PAGE_SAVE_TICKS 60      /* ~2 s on a page before it is remembered */
#define NO_CACHE INT32_MIN

static const char *const motion_titles[UI_MOTION_PAGES] = {
    "FORCE G", "INCLINOMÈTRE", "CHRONO",
};

void ui_note(struct app_ui *s, esp_err_t err)
{
    if (err != ESP_GSP_OK) {
        s->stats.last_error = err;
    }
}

void ui_text_cache_reset(char *cache)
{
    /* Non-printable marker: the first set always runs. */
    cache[0] = '\x01';
    cache[1] = '\0';
}

void ui_set_text(struct app_ui *s, char *cache, const char *text,
                 esp_err_t (*setter)(esp_gsp_handle_t, const char *))
{
    if (strcmp(cache, text) == 0) {
        return;
    }
    const esp_err_t err = setter(s->ui, text);
    ui_note(s, err);
    if (err == ESP_GSP_OK) {
        snprintf(cache, UI_TEXT_MAX, "%s", text);
    }
}

void ui_set_pos(struct app_ui *s, int32_t *cx, int32_t *cy, int32_t x, int32_t y,
                esp_err_t (*setter)(esp_gsp_handle_t, int32_t, int32_t))
{
    if (*cx == x && *cy == y) {
        return;
    }
    const esp_err_t err = setter(s->ui, x, y);
    ui_note(s, err);
    if (err == ESP_GSP_OK) {
        *cx = x;
        *cy = y;
    }
}

void ui_set_int(struct app_ui *s, int32_t *cache, int32_t v,
                esp_err_t (*setter)(esp_gsp_handle_t, int32_t))
{
    if (*cache == v) {
        return;
    }
    const esp_err_t err = setter(s->ui, v);
    ui_note(s, err);
    if (err == ESP_GSP_OK) {
        *cache = v;
    }
}

void ui_set_visible(struct app_ui *s, int *cache, bool visible,
                    esp_err_t (*setter)(esp_gsp_handle_t, bool))
{
    if (*cache == (int)visible) {
        return;
    }
    const esp_err_t err = setter(s->ui, visible);
    ui_note(s, err);
    if (err == ESP_GSP_OK) {
        *cache = visible;
    }
}

void ui_set_color(struct app_ui *s, uint32_t *cache, uint32_t rgb,
                  esp_err_t (*setter)(esp_gsp_handle_t, uint32_t))
{
    if (*cache == rgb) {
        return;
    }
    const esp_err_t err = setter(s->ui, rgb);
    ui_note(s, err);
    if (err == ESP_GSP_OK) {
        *cache = rgb;
    }
}

/* Top-left of a disc of diameter d centred on a g point. The centre is
 * clamped to the target square, which keeps every disc inside the bounded
 * x/y ranges declared by gen_gauge_scene.py. */
static void disc_position(float gx, float gy, float scale, int32_t d, int32_t *x, int32_t *y)
{
    const int32_t cx = ui_clamp_i32(ui_g_to_px_x(gx, scale), UI_CX - UI_RADIUS, UI_CX + UI_RADIUS);
    const int32_t cy = ui_clamp_i32(ui_g_to_px_y(gy, scale), UI_CY - UI_RADIUS, UI_CY + UI_RADIUS);
    *x = cx - d / 2;
    *y = cy - d / 2;
}

/* Canvas callback (render task): copy the requested region of the buffer. */
static void draw_trace(const esp_gsp_canvas_surface_t *surface, void *ctx)
{
    const struct app_ui *s = ctx;
    ui_trace_copy(&s->trace, surface->x, surface->y, surface->width, surface->height,
                  surface->pixels, surface->stride_bytes,
                  surface->pixel_format == ESP_GSP_CANVAS_PIXEL_RGB888);
}

static float to_canvas_x(float g, float scale)
{
    return (float)(ui_g_to_px_x(g, scale) - UI_TRACE_X0);
}

static float to_canvas_y(float g, float scale)
{
    return (float)(ui_g_to_px_y(g, scale) - UI_TRACE_Y0);
}

static void render_dot_and_trace(struct app_ui *s, const motion_gforce_view_t *v)
{
    int32_t x, y;
    disc_position(v->dot_x, v->dot_y, v->scale_g, UI_DOT, &x, &y);
    ui_set_pos(s, &s->cache.dot_x, &s->cache.dot_y, x, y, gsp_gauge_dot_set_position);
    if (!s->canvas_ready) {
        return;
    }
    /* Trace = trail history (oldest first) ending at the live dot. */
    uint32_t n = v->trail_count <= MOTION_TRAIL_LEN ? v->trail_count : MOTION_TRAIL_LEN;
    for (uint32_t i = 0; i < n; ++i) {
        s->trace_x[i] = to_canvas_x(v->trail_x[i], v->scale_g);
        s->trace_y[i] = to_canvas_y(v->trail_y[i], v->scale_g);
    }
    if (n > 0) { /* no history (calibrating): no line at all */
        s->trace_x[n] = to_canvas_x(v->dot_x, v->scale_g);
        s->trace_y[n] = to_canvas_y(v->dot_y, v->scale_g);
        n++;
    }
    /* Skip the redraw when the line did not move by a whole pixel. */
    uint32_t sig = 2166136261u;
    for (uint32_t i = 0; i < n; ++i) {
        sig = (sig ^ (uint32_t)(int32_t)s->trace_x[i]) * 16777619u;
        sig = (sig ^ (uint32_t)(int32_t)s->trace_y[i]) * 16777619u;
    }
    if (n == s->trace_n && sig == s->trace_sig && s->stats.refreshes > 1) {
        return;
    }
    s->trace_n = n;
    s->trace_sig = sig;
    ui_trace_render(&s->trace, s->trace_x, s->trace_y, n);
    ui_trace_rect_t r;
    if (ui_trace_take_dirty(&s->trace, &r)) {
        const gsp_rect_t dirty = {r.x, r.y, r.x + r.w, r.y + r.h}; /* exclusive x2/y2 */
        ui_note(s, esp_gsp_canvas_invalidate_dirty(s->ui, GSP_GAUGE_BIND_TRACE, dirty));
    }
}

static void render_peaks(struct app_ui *s, const motion_gforce_view_t *v)
{
    const int32_t lo = UI_CX - UI_RADIUS - UI_PEAK / 2;
    const int32_t hi = UI_CX + UI_RADIUS - UI_PEAK / 2;
    const float sc = v->scale_g;
    const int32_t up = ui_clamp_i32(ui_g_to_px_y(v->peak[MOTION_PEAK_UP], sc) - UI_PEAK / 2, lo, hi);
    const int32_t down = ui_clamp_i32(ui_g_to_px_y(-v->peak[MOTION_PEAK_DOWN], sc) - UI_PEAK / 2, lo, hi);
    const int32_t left = ui_clamp_i32(ui_g_to_px_x(-v->peak[MOTION_PEAK_LEFT], sc) - UI_PEAK / 2, lo, hi);
    const int32_t right = ui_clamp_i32(ui_g_to_px_x(v->peak[MOTION_PEAK_RIGHT], sc) - UI_PEAK / 2, lo, hi);
    ui_set_int(s, &s->cache.peak[MOTION_PEAK_UP], up, gsp_gauge_peak_up_set_y);
    ui_set_int(s, &s->cache.peak[MOTION_PEAK_DOWN], down, gsp_gauge_peak_down_set_y);
    ui_set_int(s, &s->cache.peak[MOTION_PEAK_LEFT], left, gsp_gauge_peak_left_set_x);
    ui_set_int(s, &s->cache.peak[MOTION_PEAK_RIGHT], right, gsp_gauge_peak_right_set_x);
}

static void render_gforce_texts(struct app_ui *s, const motion_gforce_view_t *v)
{
    ui_format_g(s->text, sizeof(s->text), v->total_g);
    ui_set_text(s, s->cache.g_total, s->text, gsp_gauge_g_total_set_text);
    ui_format_g(s->text, sizeof(s->text), v->lateral_g);
    ui_set_text(s, s->cache.g_lat, s->text, gsp_gauge_g_lat_set_text);
    ui_format_g(s->text, sizeof(s->text), v->longitudinal_g);
    ui_set_text(s, s->cache.g_long, s->text, gsp_gauge_g_long_set_text);
    ui_set_text(s, s->cache.g_cap, ui_longitudinal_caption(v->longitudinal_g),
                    gsp_gauge_g_long_cap_set_text);
    ui_format_g(s->text, sizeof(s->text), v->peak[MOTION_PEAK_LEFT]);
    ui_set_text(s, s->cache.peak_l, s->text, gsp_gauge_peak_left_txt_set_text);
    ui_format_g(s->text, sizeof(s->text), v->peak[MOTION_PEAK_RIGHT]);
    ui_set_text(s, s->cache.peak_r, s->text, gsp_gauge_peak_right_txt_set_text);

    if (v->scale_g != s->cache.scale_g) {
        const bool wide = v->scale_g > 1.0f;
        esp_err_t err = gsp_gauge_ring_full_set_text(s->ui, wide ? "1,5 g" : "1,0 g");
        ui_note(s, err);
        if (err == ESP_GSP_OK) {
            err = gsp_gauge_ring_half_set_text(s->ui, wide ? "0,75" : "0,5");
            ui_note(s, err);
        }
        if (err == ESP_GSP_OK) {
            s->cache.scale_g = v->scale_g;
        }
    }
}

static void render_calibration(struct app_ui *s)
{
    ui_calib_text_t *t = &s->calib_text;
    const bool visible = ui_calibration_text(s->snap.imu_ok, &s->snap.motion, t);
    if (visible) {
        ui_set_text(s, s->cache.calib.title, t->title, gsp_gauge_calib_title_set_text);
        ui_set_text(s, s->cache.calib.line1, t->line1, gsp_gauge_calib_line1_set_text);
        ui_set_text(s, s->cache.calib.line2, t->line2, gsp_gauge_calib_line2_set_text);
    }
    ui_set_visible(s, &s->cache.calib_visible, visible, gsp_gauge_calib_panel_set_visible);
}

static void render_battery(struct app_ui *s)
{
    ui_gauge_render_header(s);
    if (s->vis_batt == 0) {
        return; /* car voltage shown instead */
    }
    ui_format_battery(s->text, sizeof(s->text), s->snap.battery_percent);
    ui_set_text(s, s->cache.batt, s->text, gsp_gauge_batt_txt_set_text);
    /* The mask's left edge marks the end of the visible fill. */
    ui_set_int(s, &s->cache.batt_w,
                    UI_BATT_FILL_X0 + ui_battery_fill_width(s->snap.battery_percent, UI_BATT_FILL_W),
                    gsp_gauge_batt_mask_set_x);
    ui_set_color(s, &s->cache.batt_color, ui_battery_color(s->snap.battery_percent, s->snap.charging),
                 gsp_gauge_batt_fill_set_color_rgb888);
}

/* Restores the remembered page once, on the render task (the page flow
 * exists by then). */
static void show_start_page(struct app_ui *s)
{
    if (s->start_page < 0) {
        return;
    }
    const int page = s->start_page;
    s->start_page = -1;
    if (page > 0) {
        ui_note(s, esp_gsp_page_flow_set_page(s->ui, GSP_GAUGE_OBJ_KEY_PAGES, (uint16_t)page, false));
        s->page = (uint16_t)page;
    }
}

/* Remembers the page once it has stayed on screen for a while: pages
 * crossed by a swipe are not written to flash. */
static void remember_page(struct app_ui *s, uint16_t page)
{
    if (!s->src.save_page) {
        return;
    }
    if (page != s->page_seen) {
        s->page_seen = page;
        s->page_seen_tick = s->tick;
        return;
    }
    if (page == s->page_saved || s->tick - s->page_seen_tick < PAGE_SAVE_TICKS ||
        page >= UI_PAGE_FIRST_SLOT + ui_vpage_count(&s->gauges)) {
        return; /* known, too recent, or past the end (bouncing back) */
    }
    s->src.save_page(s->src.store_ctx, page);
    s->page_saved = page;
}

static void track_page(struct app_ui *s)
{
    uint16_t page = s->page;
    const esp_err_t err = esp_gsp_page_flow_get_page(s->ui, GSP_GAUGE_OBJ_KEY_PAGES, &page);
    ui_note(s, err);
    if (err != ESP_GSP_OK || page >= UI_MOTION_PAGES + UI_SLOTS) {
        return;
    }
    s->page = page;
    s->stats.page = page;
    ui_gauge_track(s, page);
    remember_page(s, page);
    const char *title = page < UI_MOTION_PAGES ? motion_titles[page] : ui_gauge_page_title(s, page);
    ui_set_text(s, s->cache.title, title, gsp_gauge_title_set_text);
}

static void handle_button(struct app_ui *s)
{
    if (!s->src.take_button_presses || s->src.take_button_presses(s->src.ctx) == 0) {
        return;
    }
    if (s->page == UI_PAGE_GFORCE && s->src.reset_peaks) {
        s->src.reset_peaks(s->src.ctx);
    } else if (s->page == UI_PAGE_TILT) {
        ui_tilt_button(s);
    } else if (s->page == UI_PAGE_CHRONO) {
        ui_chrono_button(s);
    } else if (s->page >= UI_PAGE_FIRST_SLOT) {
        ui_gauge_button(s);
    }
}

static void refresh(esp_gsp_handle_t ui, void *ctx)
{
    (void)ui;
    struct app_ui *s = ctx;
    s->stats.refreshes++;
    show_start_page(s);
    const bool slow = (s->tick % SLOW_TICKS) == 0;
    if ((s->tick % PAGE_POLL_TICKS) == 0) {
        track_page(s);
    }
    s->tick++;
    handle_button(s);

    s->src.read(s->src.ctx, &s->snap);
    if (s->src.read_obd) {
        s->src.read_obd(s->src.obd_ctx, &s->snap.obd);
    } else {
        memset(&s->snap.obd, 0, sizeof(s->snap.obd));
    }
    if (slow) {
        render_battery(s);
    }
    ui_gauge_update(s);
    if (s->page == UI_PAGE_TILT) {
        if ((s->tick % TILT_TICKS) == 0) {
            ui_tilt_render(s);
        }
        return;
    }
    if (s->page == UI_PAGE_CHRONO) {
        if ((s->tick % CHRONO_TICKS) == 0) {
            ui_chrono_render(s);
        }
        return;
    }
    if (s->page >= UI_PAGE_FIRST_SLOT || s->menu.open || s->dtc.open) {
        ui_gauge_refresh(s);
        return;
    }
    if (s->page != UI_PAGE_GFORCE) {
        return; /* off-screen pages are not redrawn */
    }
    render_dot_and_trace(s, &s->snap.gforce);
    render_peaks(s, &s->snap.gforce);
    render_calibration(s);
    /* Numbers are readable at ~6 Hz; faster flicker is useless to a driver. */
    if ((s->tick % 5) == 0) {
        render_gforce_texts(s, &s->snap.gforce);
    }
}

static void on_event(esp_gsp_handle_t ui, const esp_gsp_event_t *event, void *ctx)
{
    (void)ui;
    struct app_ui *s = ctx;
    if (ui_gauge_event(s, event)) {
        return;
    }
    if (gsp_gauge_event_is_gforce_long(event) && s->src.recalibrate) {
        s->src.recalibrate(s->src.ctx);
    } else if (gsp_gauge_event_is_tilt_long(event)) {
        ui_tilt_long_press(s);
    } else if (gsp_gauge_event_is_chrono_long(event)) {
        ui_chrono_long_press(s);
    }
}

static void cache_reset(ui_cache_t *c)
{
    memset(c, 0, sizeof(*c));
    c->dot_x = c->dot_y = NO_CACHE;
    for (int i = 0; i < MOTION_PEAK_COUNT; ++i) {
        c->peak[i] = NO_CACHE;
    }
    c->batt_w = NO_CACHE;
    c->batt_color = UINT32_MAX;
    c->calib_visible = -1;
    c->scale_g = -1.0f;
    char *texts[] = {c->g_total, c->g_lat, c->g_long, c->g_cap, c->peak_l, c->peak_r, c->batt, c->title,
                     c->calib.title, c->calib.line1, c->calib.line2};
    for (size_t i = 0; i < sizeof(texts) / sizeof(texts[0]); ++i) {
        ui_text_cache_reset(texts[i]);
    }
}

esp_gsp_err_t app_ui_create(esp_gsp_handle_t ui, const app_ui_sources_t *sources,
                            app_ui_handle_t *out_handle)
{
    if (!out_handle) {
        return ESP_GSP_ERR_INVALID_ARG;
    }
    *out_handle = NULL;
    if (!ui || !sources || !sources->read) {
        return ESP_GSP_ERR_INVALID_ARG;
    }
    struct app_ui *s = calloc(1, sizeof(*s));
    if (!s) {
        return ESP_GSP_ERR_NO_MEM;
    }
    s->ui = ui;
    s->src = *sources;
    cache_reset(&s->cache);
    if (!ui_trace_init(&s->trace, (float)UI_RADIUS)) {
        free(s);
        return ESP_GSP_ERR_NO_MEM;
    }

    esp_gsp_err_t err = esp_gsp_canvas_set_draw_cb(ui, GSP_GAUGE_BIND_TRACE, draw_trace, s);
    if (err != ESP_GSP_OK) {
        ui_trace_deinit(&s->trace);
        free(s);
        return err;
    }
    s->canvas_ready = true;
    ui_chrono_init(s);
    ui_tilt_init(s);
    ui_gauge_init(s);
    uint16_t remembered = 0;
    const bool has_page = s->src.load_page && s->src.load_page(s->src.store_ctx, &remembered);
    s->start_page = ui_start_page(has_page ? remembered : -1, UI_PAGE_FIRST_SLOT, &s->gauges);
    s->page_saved = has_page ? s->start_page : -1;
    s->page_seen = (uint16_t)s->start_page;
    err = esp_gsp_on_event(ui, on_event, s);
    if (err != ESP_GSP_OK) {
        (void)esp_gsp_canvas_stop(ui, GSP_GAUGE_BIND_TRACE);
        ui_trace_deinit(&s->trace);
        free(s);
        return err;
    }
    /* Publish only a fully initialized context; callbacks may start now. */
    s->timer = esp_gsp_timer_create(ui, REFRESH_MS, refresh, s);
    if (!s->timer) {
        (void)esp_gsp_on_event(ui, NULL, NULL);
        (void)esp_gsp_canvas_stop(ui, GSP_GAUGE_BIND_TRACE);
        ui_trace_deinit(&s->trace);
        free(s);
        return ESP_GSP_ERR_NO_MEM;
    }
    *out_handle = s;
    return ESP_GSP_OK;
}

esp_gsp_err_t app_ui_read_stats(app_ui_handle_t handle, app_ui_stats_t *out)
{
    if (!handle || !out) {
        return ESP_GSP_ERR_INVALID_ARG;
    }
    *out = handle->stats;
    return ESP_GSP_OK;
}

esp_gsp_err_t app_ui_destroy(app_ui_handle_t *handle)
{
    if (!handle) {
        return ESP_GSP_ERR_INVALID_ARG;
    }
    struct app_ui *s = *handle;
    if (!s) {
        return ESP_GSP_OK;
    }
    esp_gsp_err_t err = esp_gsp_on_event(s->ui, NULL, NULL);
    if (err != ESP_GSP_OK) {
        return err;
    }
    if (s->timer) {
        err = esp_gsp_timer_delete(s->ui, s->timer);
        if (err != ESP_GSP_OK) {
            return err;
        }
        s->timer = NULL;
    }
    /* Host contract: called after the poll loop exits, so no canvas callback
     * can still be running when the buffers are released. */
    err = esp_gsp_canvas_stop(s->ui, GSP_GAUGE_BIND_TRACE);
    if (err != ESP_GSP_OK) {
        return err;
    }
    ui_trace_deinit(&s->trace);
    free(s);
    *handle = NULL;
    return ESP_GSP_OK;
}
