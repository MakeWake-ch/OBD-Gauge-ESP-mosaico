// SPDX-License-Identifier: GPL-3.0-or-later
/* Inclinometer page: station-wagon silhouettes rotated by pitch and roll,
 * values coloured by alert level, trip maximums. */

#include "app_ui_priv.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "bundle_gsp.h"
#include "ui_layout.h"

#define NO_CACHE INT32_MIN
#define COLOR_WHITE 0xFFFFFFu
#define COLOR_WARN 0xF2DC8Au    /* pastel yellow (no orange in this app) */
#define COLOR_DANGER 0xE53935u
#define MAX_ROTATION_DEG 60     /* scene bound of the silhouettes */

typedef esp_err_t (*vis_setter_t)(esp_gsp_handle_t, bool);
typedef esp_err_t (*text_setter_t)(esp_gsp_handle_t, const char *);

/* One value shown in three colours; only the active one is visible. */
typedef struct {
    vis_setter_t vis[3];
    text_setter_t text[3];
} tilt_value_t;

static const tilt_value_t pitch_value = {
    {gsp_gauge_pitch_val_w_box_set_visible, gsp_gauge_pitch_val_y_box_set_visible,
     gsp_gauge_pitch_val_r_box_set_visible},
    {gsp_gauge_pitch_val_w_set_text, gsp_gauge_pitch_val_y_set_text, gsp_gauge_pitch_val_r_set_text},
};
static const tilt_value_t roll_value = {
    {gsp_gauge_roll_val_w_box_set_visible, gsp_gauge_roll_val_y_box_set_visible,
     gsp_gauge_roll_val_r_box_set_visible},
    {gsp_gauge_roll_val_w_set_text, gsp_gauge_roll_val_y_set_text, gsp_gauge_roll_val_r_set_text},
};

static uint32_t level_color(motion_tilt_level_t level)
{
    return level == MOTION_TILT_LEVEL_DANGER ? COLOR_DANGER
           : (level == MOTION_TILT_LEVEL_WARN ? COLOR_WARN : COLOR_WHITE);
}

void ui_tilt_init(struct app_ui *s)
{
    ui_tilt_cache_t *c = &s->tilt;
    memset(c, 0, sizeof(*c));
    for (int i = 0; i < 3; ++i) {
        c->pitch_vis[i] = c->roll_vis[i] = -1;
        ui_text_cache_reset(c->pitch_txt[i]);
        ui_text_cache_reset(c->roll_txt[i]);
    }
    c->side_rot = c->rear_rot = NO_CACHE;
    c->side_tint = c->rear_tint = UINT32_MAX;
    ui_text_cache_reset(c->pitch_cap);
    ui_text_cache_reset(c->pitch_max);
    ui_text_cache_reset(c->roll_max);
}

static void show_value(struct app_ui *s, const tilt_value_t *v, int *vis, char (*txt)[UI_TEXT_MAX],
                       const char *text, motion_tilt_level_t level)
{
    const int active = (int)level;
    ui_set_text(s, txt[active], text, v->text[active]);
    for (int i = 0; i < 3; ++i) {
        ui_set_visible(s, &vis[i], i == active, v->vis[i]);
    }
}

/* "+8°", "-3°", "0°" */
static void format_pitch(char *buf, size_t len, float deg)
{
    const long d = lroundf(deg);
    snprintf(buf, len, d > 0 ? "+%ld°" : "%ld°", d);
}

/* "3° G", "18° D", "0°" (right side down = positive roll) */
static void format_roll(char *buf, size_t len, float deg)
{
    const long d = lroundf(deg);
    if (d == 0) {
        snprintf(buf, len, "0°");
    } else {
        snprintf(buf, len, "%ld° %s", d < 0 ? -d : d, d > 0 ? "D" : "G");
    }
}

void ui_tilt_render(struct app_ui *s)
{
    ui_tilt_cache_t *c = &s->tilt;
    const motion_tilt_view_t *v = &s->snap.tilt;
    const bool frame_ok = s->snap.imu_ok && s->snap.motion.state != MOTION_STATE_CALIBRATING;
    const bool ok = frame_ok && v->valid;
    if (!ok) {
        show_value(s, &pitch_value, c->pitch_vis, c->pitch_txt, "--°", MOTION_TILT_LEVEL_OK);
        show_value(s, &roll_value, c->roll_vis, c->roll_txt, "--°", MOTION_TILT_LEVEL_OK);
        const bool waiting = frame_ok && v->primed;
        ui_set_text(s, c->pitch_cap, waiting ? "arrêtez-vous un instant" : "calibrez sur l'écran Force G",
                    gsp_gauge_pitch_cap_set_text);
        ui_set_text(s, c->pitch_max, "", gsp_gauge_pitch_max_set_text);
        ui_set_text(s, c->roll_max, "", gsp_gauge_roll_max_set_text);
        ui_set_int(s, &c->side_rot, 0, gsp_gauge_tilt_side_set_rotation);
        ui_set_int(s, &c->rear_rot, 0, gsp_gauge_tilt_rear_set_rotation);
        return;
    }
    /* Silhouettes: GSP rotates clockwise. Nose up turns the side view
     * (front on the right) anticlockwise; right side down turns the rear
     * view clockwise. */
    const int32_t side = ui_clamp_i32((int32_t)lroundf(-v->pitch_deg), -MAX_ROTATION_DEG, MAX_ROTATION_DEG);
    const int32_t rear = ui_clamp_i32((int32_t)lroundf(v->roll_deg), -MAX_ROTATION_DEG, MAX_ROTATION_DEG);
    ui_set_int(s, &c->side_rot, side, gsp_gauge_tilt_side_set_rotation);
    ui_set_int(s, &c->rear_rot, rear, gsp_gauge_tilt_rear_set_rotation);
    ui_set_color(s, &c->side_tint, level_color(v->pitch_level), gsp_gauge_tilt_side_set_tint_rgb888);
    ui_set_color(s, &c->rear_tint, level_color(v->roll_level), gsp_gauge_tilt_rear_set_tint_rgb888);

    format_pitch(s->text, sizeof(s->text), v->pitch_deg);
    show_value(s, &pitch_value, c->pitch_vis, c->pitch_txt, s->text, v->pitch_level);
    format_roll(s->text, sizeof(s->text), v->roll_deg);
    show_value(s, &roll_value, c->roll_vis, c->roll_txt, s->text, v->roll_level);

    char pct[8];
    ui_format_decimal(pct, sizeof(pct), fminf(v->slope_pct, 999.0f), 0);
    snprintf(s->text2, sizeof(s->text2), "tangage · %s %%", pct);
    ui_set_text(s, c->pitch_cap, s->text2, gsp_gauge_pitch_cap_set_text);

    snprintf(s->text2, sizeof(s->text2), "max ↑ %ld°  ↓ %ld°", lroundf(v->max_up), lroundf(v->max_down));
    ui_set_text(s, c->pitch_max, s->text2, gsp_gauge_pitch_max_set_text);
    snprintf(s->text2, sizeof(s->text2), "max G %ld°  D %ld°", lroundf(v->max_left), lroundf(v->max_right));
    ui_set_text(s, c->roll_max, s->text2, gsp_gauge_roll_max_set_text);
}

void ui_tilt_long_press(struct app_ui *s)
{
    if (s->page == UI_PAGE_TILT && s->src.tilt_set_zero && s->snap.motion.state == MOTION_STATE_READY) {
        s->src.tilt_set_zero(s->src.ctx);
    }
}

void ui_tilt_button(struct app_ui *s)
{
    if (s->src.tilt_reset_max) {
        s->src.tilt_reset_max(s->src.ctx);
    }
}
