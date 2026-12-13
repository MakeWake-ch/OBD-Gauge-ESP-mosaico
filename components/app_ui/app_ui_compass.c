// SPDX-License-Identifier: GPL-3.0-or-later
/* Compass page: rotating rose (canvas + positioned letters), heading,
 * field-quality bars and the full-turn calibration view. */

#include "app_ui_priv.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define GSP_BUNDLE_ENABLE_RAW_IDS 1
#include "bundle_gsp.h"
#include "ui_layout.h"

#define NO_CACHE INT32_MIN
#define COLOR_GREEN 0x4BA82Eu
#define COLOR_WARN 0xE8A13Au
#define COLOR_TRACK 0x2C2C2Cu
/* Redraw the rose only when it turned by at least this much. */
#define ROSE_STEP_DEG 0.5f

typedef esp_err_t (*pos_setter_t)(esp_gsp_handle_t, int32_t, int32_t);

/* Letters of the rose: bearing, radius and box size (tools/gen_gauge_scene.py). */
static const struct {
    float bearing;
    float radius;
    int32_t w, h;
    pos_setter_t set;
} rose_labels[UI_ROSE_LABELS] = {
    {0.0f, 104.0f, 50, 46, gsp_gauge_rose_n_set_position},
    {90.0f, 110.0f, 40, 34, gsp_gauge_rose_e_set_position},
    {180.0f, 110.0f, 40, 34, gsp_gauge_rose_s_set_position},
    {270.0f, 110.0f, 40, 34, gsp_gauge_rose_o_set_position},
    {30.0f, 112.0f, 36, 20, gsp_gauge_rose_30_set_position},
    {60.0f, 112.0f, 36, 20, gsp_gauge_rose_60_set_position},
    {120.0f, 112.0f, 36, 20, gsp_gauge_rose_120_set_position},
    {150.0f, 112.0f, 36, 20, gsp_gauge_rose_150_set_position},
    {210.0f, 112.0f, 36, 20, gsp_gauge_rose_210_set_position},
    {240.0f, 112.0f, 36, 20, gsp_gauge_rose_240_set_position},
    {300.0f, 112.0f, 36, 20, gsp_gauge_rose_300_set_position},
    {330.0f, 112.0f, 36, 20, gsp_gauge_rose_330_set_position},
};

static esp_err_t (*const bar_setters[3])(esp_gsp_handle_t, uint32_t) = {
    gsp_gauge_cmp_bar0_set_color_rgb888,
    gsp_gauge_cmp_bar1_set_color_rgb888,
    gsp_gauge_cmp_bar2_set_color_rgb888,
};

static void draw_rose(const esp_gsp_canvas_surface_t *surface, void *ctx)
{
    const struct app_ui *s = ctx;
    ui_rose_copy(&s->rose, surface->x, surface->y, surface->width, surface->height,
                 surface->pixels, surface->stride_bytes,
                 surface->pixel_format == ESP_GSP_CANVAS_PIXEL_RGB888);
}

esp_gsp_err_t ui_compass_init(struct app_ui *s)
{
    ui_compass_cache_t *c = &s->cmp;
    memset(c, 0, sizeof(*c));
    for (int i = 0; i < UI_ROSE_LABELS; ++i) {
        c->label_x[i] = c->label_y[i] = NO_CACHE;
    }
    c->vis_labels = c->vis_main = c->vis_cal = -1;
    c->vis_head_ok = c->vis_head_dim = c->vis_warn = -1;
    for (int i = 0; i < 3; ++i) {
        c->bar_color[i] = UINT32_MAX;
    }
    char *texts[] = {c->heading, c->heading_dim, c->card, c->quality, c->warn, c->hint,
                     c->cal_t1, c->cal_t2, c->cal_pct, c->cal_hint, c->cal_ai};
    for (size_t i = 0; i < sizeof(texts) / sizeof(texts[0]); ++i) {
        ui_text_cache_reset(texts[i]);
    }
    c->rose_mode = -1;
    if (!ui_rose_init(&s->rose)) {
        return ESP_GSP_ERR_NO_MEM;
    }
    const esp_gsp_err_t err = esp_gsp_canvas_set_draw_cb(s->ui, GSP_GAUGE_BIND_ROSE, draw_rose, s);
    if (err != ESP_GSP_OK) {
        ui_rose_deinit(&s->rose);
        return err;
    }
    s->rose_ready = true;
    return ESP_GSP_OK;
}

void ui_compass_deinit(struct app_ui *s)
{
    if (s->rose_ready) {
        (void)esp_gsp_canvas_stop(s->ui, GSP_GAUGE_BIND_ROSE);
        s->rose_ready = false;
    }
    ui_rose_deinit(&s->rose);
}

/* mode: 0 ticks, 1 dim ticks, 2 sectors. */
static void update_rose(struct app_ui *s, int mode, float heading, uint64_t sectors)
{
    ui_compass_cache_t *c = &s->cmp;
    if (!s->rose_ready) {
        return;
    }
    bool redraw = mode != c->rose_mode;
    if (!redraw && mode == 2) {
        redraw = sectors != c->rose_sectors;
    } else if (!redraw) {
        const float d = fabsf(fmodf(heading - c->rose_heading + 540.0f, 360.0f) - 180.0f);
        redraw = d >= ROSE_STEP_DEG;
    }
    if (!redraw) {
        return;
    }
    if (mode == 2) {
        ui_rose_render_sectors(&s->rose, sectors);
    } else {
        ui_rose_render_ticks(&s->rose, heading, mode == 1);
    }
    c->rose_mode = mode;
    c->rose_heading = heading;
    c->rose_sectors = sectors;
    const gsp_rect_t all = {0, 0, UI_ROSE_SIZE, UI_ROSE_SIZE};
    ui_note(s, esp_gsp_canvas_invalidate_dirty(s->ui, GSP_GAUGE_BIND_ROSE, all));
}

static void update_labels(struct app_ui *s, float heading)
{
    ui_compass_cache_t *c = &s->cmp;
    for (int i = 0; i < UI_ROSE_LABELS; ++i) {
        int32_t dx, dy;
        ui_rose_label_center(rose_labels[i].bearing, heading, rose_labels[i].radius, &dx, &dy);
        ui_set_pos(s, &c->label_x[i], &c->label_y[i],
                   UI_ROSE_CX + dx - rose_labels[i].w / 2, UI_ROSE_CY + dy - rose_labels[i].h / 2,
                   rose_labels[i].set);
    }
}

static void set_bars(struct app_ui *s, int lit, uint32_t color)
{
    for (int i = 0; i < 3; ++i) {
        ui_set_color(s, &s->cmp.bar_color[i], i < lit ? color : COLOR_TRACK, bar_setters[i]);
    }
}

/* Main view (not calibrating). heading_ok: show the heading in white. */
static void show_main(struct app_ui *s, const char *heading, bool heading_ok, const char *card,
                      const char *quality, bool warn, const char *hint)
{
    ui_compass_cache_t *c = &s->cmp;
    ui_set_visible(s, &c->vis_cal, false, gsp_gauge_cmp_cal_set_visible);
    ui_set_visible(s, &c->vis_main, true, gsp_gauge_cmp_main_set_visible);
    ui_set_visible(s, &c->vis_labels, true, gsp_gauge_cmp_labels_set_visible);
    if (heading_ok) {
        ui_set_text(s, c->heading, heading, gsp_gauge_cmp_heading_set_text);
    } else {
        ui_set_text(s, c->heading_dim, heading, gsp_gauge_cmp_heading_dim_set_text);
    }
    ui_set_visible(s, &c->vis_head_ok, heading_ok, gsp_gauge_cmp_head_ok_set_visible);
    ui_set_visible(s, &c->vis_head_dim, !heading_ok, gsp_gauge_cmp_head_dim_set_visible);
    ui_set_text(s, c->card, card, gsp_gauge_cmp_card_set_text);
    if (warn) {
        ui_set_text(s, c->warn, quality, gsp_gauge_cmp_warn_set_text);
        ui_set_text(s, c->quality, "", gsp_gauge_cmp_quality_set_text);
    } else {
        ui_set_text(s, c->quality, quality, gsp_gauge_cmp_quality_set_text);
    }
    ui_set_visible(s, &c->vis_warn, warn, gsp_gauge_cmp_warn_box_set_visible);
    ui_set_text(s, c->hint, hint, gsp_gauge_cmp_hint_set_text);
}

static void show_calibration(struct app_ui *s, const motion_compass_view_t *v)
{
    ui_compass_cache_t *c = &s->cmp;
    ui_set_visible(s, &c->vis_main, false, gsp_gauge_cmp_main_set_visible);
    ui_set_visible(s, &c->vis_labels, false, gsp_gauge_cmp_labels_set_visible);
    ui_set_visible(s, &c->vis_cal, true, gsp_gauge_cmp_cal_set_visible);
    ui_set_text(s, c->cal_t1, v->fit_failed ? "Tour imprécis" : "Faites un tour",
                gsp_gauge_cal_title1_set_text);
    ui_set_text(s, c->cal_t2, v->fit_failed ? "recommencez" : "complet", gsp_gauge_cal_title2_set_text);
    char pct[16];
    ui_format_decimal(pct, sizeof(pct), v->progress * 100.0f, 0);
    snprintf(s->text2, sizeof(s->text2), "%s %%", pct);
    ui_set_text(s, c->cal_pct, s->text2, gsp_gauge_cal_pct_set_text);
    ui_set_text(s, c->cal_hint, v->fit_failed ? "loin des aimants, à vitesse lente"
                : "rond-point ou parking, à vitesse lente", gsp_gauge_cal_hint_set_text);
    ui_set_text(s, c->cal_ai, "AI : annuler", gsp_gauge_cal_ai_set_text);
    update_rose(s, 2, 0.0f, v->sectors);
}

/* Second step: the turn is done, the driver points the car to the north. */
static void show_alignment(struct app_ui *s, const motion_compass_view_t *v)
{
    ui_compass_cache_t *c = &s->cmp;
    ui_set_visible(s, &c->vis_main, false, gsp_gauge_cmp_main_set_visible);
    ui_set_visible(s, &c->vis_labels, false, gsp_gauge_cmp_labels_set_visible);
    ui_set_visible(s, &c->vis_cal, true, gsp_gauge_cmp_cal_set_visible);
    ui_set_text(s, c->cal_t1, "Orientez l'avant", gsp_gauge_cal_title1_set_text);
    ui_set_text(s, c->cal_t2, "vers le nord", gsp_gauge_cal_title2_set_text);
    ui_set_text(s, c->cal_pct, "", gsp_gauge_cal_pct_set_text);
    ui_set_text(s, c->cal_hint, v->steady ? "avec la boussole du téléphone"
                : "gardez l'avant immobile", gsp_gauge_cal_hint_set_text);
    ui_set_text(s, c->cal_ai, "AI : valider le nord", gsp_gauge_cal_ai_set_text);
    update_rose(s, 2, 0.0f, ~0ull);
}

void ui_compass_render(struct app_ui *s)
{
    const motion_compass_view_t *v = &s->snap.compass;
    const bool frame_ok = s->snap.imu_ok && s->snap.motion.state == MOTION_STATE_READY;

    if (!frame_ok) {
        show_main(s, "--°", false, "", "orientation non calibrée", false,
                  "calibrez d'abord sur l'écran Force G");
        set_bars(s, 0, COLOR_TRACK);
        update_rose(s, 1, 0.0f, 0);
        update_labels(s, 0.0f);
        return;
    }
    if (!s->snap.mag_ok) {
        show_main(s, "--°", false, "", "capteur indisponible", true,
                  "magnétomètre saturé ou absent");
        set_bars(s, 0, COLOR_TRACK);
        update_rose(s, 1, 0.0f, 0);
        update_labels(s, 0.0f);
        return;
    }
    if (v->state == MOTION_COMPASS_CALIBRATING) {
        show_calibration(s, v);
        return;
    }
    if (v->state == MOTION_COMPASS_ALIGNING) {
        show_alignment(s, v);
        return;
    }
    if (v->state == MOTION_COMPASS_UNCALIBRATED || !v->heading_valid) {
        const bool uncal = v->state == MOTION_COMPASS_UNCALIBRATED;
        show_main(s, "--°", false, "", uncal ? "non calibrée" : "mesure en cours", false,
                  uncal ? "appui long : calibrer" : "");
        set_bars(s, 0, COLOR_TRACK);
        update_rose(s, 1, 0.0f, 0);
        update_labels(s, 0.0f);
        return;
    }

    const bool disturbed = v->quality == MOTION_COMPASS_QUALITY_DISTURBED;
    ui_format_heading(s->text, sizeof(s->text), true, v->heading_deg);
    const char *quality = disturbed ? "champ perturbé"
                          : (v->quality == MOTION_COMPASS_QUALITY_GOOD ? "précision bonne" : "précision moyenne");
    show_main(s, s->text, !disturbed, ui_cardinal16(v->heading_deg), quality, disturbed,
              disturbed ? "éloignez les aimants / le métal" : "nord magnétique");
    if (disturbed) {
        set_bars(s, 1, COLOR_WARN);
    } else {
        set_bars(s, v->quality == MOTION_COMPASS_QUALITY_GOOD ? 3 : 2, COLOR_GREEN);
    }
    update_rose(s, disturbed ? 1 : 0, v->heading_deg, 0);
    update_labels(s, v->heading_deg);
}

void ui_compass_long_press(struct app_ui *s)
{
    if (s->page != UI_PAGE_COMPASS || !s->src.compass_calibrate) {
        return;
    }
    if (s->snap.imu_ok && s->snap.motion.state == MOTION_STATE_READY) {
        s->src.compass_calibrate(s->src.ctx, true);
    }
}

void ui_compass_button(struct app_ui *s)
{
    const motion_compass_state_t st = s->snap.compass.state;
    if (st == MOTION_COMPASS_CALIBRATING && s->src.compass_calibrate) {
        s->src.compass_calibrate(s->src.ctx, false);
    } else if (st == MOTION_COMPASS_ALIGNING && s->src.compass_align) {
        s->src.compass_align(s->src.ctx);
    }
}
