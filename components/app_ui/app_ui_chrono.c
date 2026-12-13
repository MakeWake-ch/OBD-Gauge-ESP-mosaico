// SPDX-License-Identifier: GPL-3.0-or-later
/* Chrono page: armed / running / result states of the 0-100 and 100-0
 * estimates, speed arc and best times. */

#include "app_ui_priv.h"

#include <stdio.h>
#include <string.h>

#include "bundle_gsp.h"
#include "ui_layout.h"

#define NO_CACHE INT32_MIN
#define ARC_MAX 1000          /* arc range in the scene (0..1000 = 0..100 km/h) */

void ui_chrono_init(struct app_ui *s)
{
    ui_chrono_cache_t *c = &s->chr;
    memset(c, 0, sizeof(*c));
    c->vis_arc_w = c->vis_arc_g = c->vis_dot = c->vis_big_w = c->vis_big_g = -1;
    c->arc_w = c->arc_g = NO_CACHE;
    char *texts[] = {c->badge, c->big_w, c->big_g, c->sub, c->rec0, c->rec1, c->rec1_cap};
    for (size_t i = 0; i < sizeof(texts) / sizeof(texts[0]); ++i) {
        ui_text_cache_reset(texts[i]);
    }
}

/* Big number: white (neutral) or green (ready / result). */
static void show_big(struct app_ui *s, const char *text, bool green)
{
    ui_chrono_cache_t *c = &s->chr;
    if (green) {
        ui_set_text(s, c->big_g, text, gsp_gauge_chr_big_g_set_text);
    } else {
        ui_set_text(s, c->big_w, text, gsp_gauge_chr_big_w_set_text);
    }
    ui_set_visible(s, &c->vis_big_g, green, gsp_gauge_chr_big_g_box_set_visible);
    ui_set_visible(s, &c->vis_big_w, !green, gsp_gauge_chr_big_w_box_set_visible);
}

/* Speed arc in 0..ARC_MAX; green for a result, white otherwise. */
static void show_arc(struct app_ui *s, int32_t value, bool green)
{
    ui_chrono_cache_t *c = &s->chr;
    value = ui_clamp_i32(value, 0, ARC_MAX);
    if (green) {
        ui_set_int(s, &c->arc_g, value, gsp_gauge_chr_arc_g_set_value);
    } else {
        ui_set_int(s, &c->arc_w, value, gsp_gauge_chr_arc_w_set_value);
    }
    ui_set_visible(s, &c->vis_arc_g, green, gsp_gauge_chr_arc_g_box_set_visible);
    ui_set_visible(s, &c->vis_arc_w, !green, gsp_gauge_chr_arc_w_box_set_visible);
}

static void show_records(struct app_ui *s, const motion_chrono_records_t *r)
{
    ui_chrono_cache_t *c = &s->chr;
    ui_format_record(s->text, sizeof(s->text), r->best_0_100[0]);
    ui_set_text(s, c->rec0, s->text, gsp_gauge_chr_rec0_set_text);
    ui_format_record(s->text, sizeof(s->text), r->best_100_0[0]);
    ui_set_text(s, c->rec1, s->text, gsp_gauge_chr_rec1_set_text);
    if (r->best_100_0[0] > 0.0f) {
        char num[16];
        ui_format_decimal(num, sizeof(num), r->dist_100_0[0], 0);
        snprintf(s->text2, sizeof(s->text2), "record 100-0 · %s m", num);
        ui_set_text(s, c->rec1_cap, s->text2, gsp_gauge_chr_rec1_cap_set_text);
    } else {
        ui_set_text(s, c->rec1_cap, "record 100-0", gsp_gauge_chr_rec1_cap_set_text);
    }
}

static void show_result(struct app_ui *s, const motion_chrono_result_t *r)
{
    ui_chrono_cache_t *c = &s->chr;
    const bool braking = r->kind == MOTION_CHRONO_100_0;
    const char *badge = braking ? (r->record ? "100-0 · RECORD !" : "FREINAGE 100-0")
                        : (r->record ? "RECORD !" : "0-100");
    ui_set_text(s, c->badge, badge, gsp_gauge_chr_badge_set_text);
    ui_format_decimal(s->text, sizeof(s->text), r->time_s, 2);
    show_big(s, s->text, true);
    char margin[8];   /* "99999,9" at most (ui_format_decimal) */
    ui_format_decimal(margin, sizeof(margin), r->margin_s, 1);
    if (braking) {
        char dist[8];
        ui_format_decimal(dist, sizeof(dist), r->distance_m, 0);
        snprintf(s->text2, sizeof(s->text2), "s · %s m · estimé ±%s s", dist, margin);
    } else {
        snprintf(s->text2, sizeof(s->text2), "secondes · estimé ±%s s", margin);
    }
    ui_set_text(s, c->sub, s->text2, gsp_gauge_chr_sub_set_text);
    show_arc(s, ARC_MAX, true);
    ui_set_visible(s, &c->vis_dot, false, gsp_gauge_chr_dot_set_visible);
}

void ui_chrono_render(struct app_ui *s)
{
    ui_chrono_cache_t *c = &s->chr;
    const motion_chrono_view_t *v = &s->snap.chrono;
    show_records(s, &v->records);

    if (!s->snap.imu_ok || s->snap.motion.state != MOTION_STATE_READY) {
        ui_set_text(s, c->badge, "", gsp_gauge_chr_badge_set_text);
        show_big(s, "--", false);
        ui_set_text(s, c->sub, "calibrez d'abord sur l'écran Force G", gsp_gauge_chr_sub_set_text);
        show_arc(s, 0, false);
        ui_set_visible(s, &c->vis_dot, false, gsp_gauge_chr_dot_set_visible);
        return;
    }
    switch (v->state) {
    case MOTION_CHRONO_RESULT:
        show_result(s, &v->result);
        return;
    case MOTION_CHRONO_RUNNING:
        ui_set_text(s, c->badge, "", gsp_gauge_chr_badge_set_text);
        ui_format_decimal(s->text, sizeof(s->text), v->elapsed_s, 2);
        show_big(s, s->text, false);
        char kmh[16];
        ui_format_decimal(kmh, sizeof(kmh), v->speed_kmh, 0);
        snprintf(s->text2, sizeof(s->text2), "%s km/h (est.)", kmh);
        ui_set_text(s, c->sub, s->text2, gsp_gauge_chr_sub_set_text);
        show_arc(s, (int32_t)(v->speed_kmh * (float)ARC_MAX / 100.0f), false);
        ui_set_visible(s, &c->vis_dot, false, gsp_gauge_chr_dot_set_visible);
        return;
    case MOTION_CHRONO_READY:
        ui_set_text(s, c->badge, "", gsp_gauge_chr_badge_set_text);
        show_big(s, "PRÊT", true);
        ui_set_text(s, c->sub, "partez quand vous voulez", gsp_gauge_chr_sub_set_text);
        show_arc(s, 0, false);
        ui_set_visible(s, &c->vis_dot, true, gsp_gauge_chr_dot_set_visible);
        return;
    case MOTION_CHRONO_WAITING:
    default:
        ui_set_text(s, c->badge, "", gsp_gauge_chr_badge_set_text);
        show_big(s, "--", false);
        ui_set_text(s, c->sub, "arrêtez-vous pour armer", gsp_gauge_chr_sub_set_text);
        show_arc(s, 0, false);
        ui_set_visible(s, &c->vis_dot, false, gsp_gauge_chr_dot_set_visible);
        return;
    }
}

void ui_chrono_long_press(struct app_ui *s)
{
    if (s->page == UI_PAGE_CHRONO && s->src.chrono_clear_records) {
        s->src.chrono_clear_records(s->src.ctx);
    }
}

void ui_chrono_button(struct app_ui *s)
{
    const motion_chrono_state_t st = s->snap.chrono.state;
    if (s->src.chrono_dismiss && (st == MOTION_CHRONO_RUNNING || st == MOTION_CHRONO_RESULT)) {
        s->src.chrono_dismiss(s->src.ctx);
    }
}
