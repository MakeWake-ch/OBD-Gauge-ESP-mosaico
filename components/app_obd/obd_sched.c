// SPDX-License-Identifier: GPL-3.0-or-later
/* Proportional-share request scheduler, see obd_sched.h. */

#include "obd_sched.h"

#include <stdbool.h>

static int64_t period_ms(const obd_sched_t *s, int id)
{
    const int64_t p = obd_value_info((obd_value_id_t)id)->refresh_ms;
    return (s->background & OBD_VALUE_BIT(id)) ? p * OBD_SCHED_BACKGROUND_FACTOR : p;
}

static void make_due(obd_sched_t *s, int id, int64_t now_ms)
{
    s->last_ms[id] = now_ms - period_ms(s, id);
}

void obd_sched_reset(obd_sched_t *s, obd_value_mask_t enabled, int64_t now_ms)
{
    s->enabled = enabled & OBD_VALUES_ALL;
    s->background = 0;
    for (int i = 0; i < OBD_V_COUNT; ++i) {
        make_due(s, i, now_ms);
    }
}

void obd_sched_enable(obd_sched_t *s, obd_value_mask_t focus, obd_value_mask_t background, int64_t now_ms)
{
    focus &= OBD_VALUES_ALL;
    background &= OBD_VALUES_ALL & ~focus;
    const obd_value_mask_t old_focus = s->enabled & ~s->background;
    /* Newly enabled values and values brought on screen are due at once. */
    const obd_value_mask_t due = ((focus | background) & ~s->enabled) | (focus & ~old_focus);
    s->enabled = focus | background;
    s->background = background;
    for (int i = 0; i < OBD_V_COUNT; ++i) {
        if (due & OBD_VALUE_BIT(i)) {
            make_due(s, i, now_ms);
        }
    }
}

/* a is more behind than b: age_a / period_a > age_b / period_b (integers). */
static bool more_behind(const obd_sched_t *s, int a, int b, int64_t now_ms)
{
    return (now_ms - s->last_ms[a]) * period_ms(s, b) > (now_ms - s->last_ms[b]) * period_ms(s, a);
}

obd_value_id_t obd_sched_next(const obd_sched_t *s, int64_t now_ms)
{
    /* Urgent first: a value on screen at half its stale age, the oldest
     * relative to that age. Then the value most behind its period (shares
     * proportional to 1/period when the link is saturated). */
    int urgent = -1, best = -1;
    obd_value_id_t fastest = OBD_V_COUNT;
    int64_t urgent_score = 0;
    for (int i = 0; i < OBD_V_COUNT; ++i) {
        if (!(s->enabled & OBD_VALUE_BIT(i))) {
            continue;
        }
        const bool on_screen = !(s->background & OBD_VALUE_BIT(i));
        if (on_screen) {
            const int64_t age = now_ms - s->last_ms[i];
            const int64_t half_stale = obd_value_stale_ms((obd_value_id_t)i) / 2;
            /* age / half_stale, in thousandths (no float, ages fit easily). */
            const int64_t score = age * 1000 / half_stale;
            if (score >= 1000 && (urgent < 0 || score > urgent_score)) {
                urgent = i;
                urgent_score = score;
            }
            if (fastest == OBD_V_COUNT || period_ms(s, i) < period_ms(s, fastest)) {
                fastest = (obd_value_id_t)i;
            }
        }
        if (best < 0 || more_behind(s, i, best, now_ms)) {
            best = i;
        }
    }
    if (urgent >= 0) {
        return (obd_value_id_t)urgent;
    }
    if (best >= 0 && now_ms - s->last_ms[best] < period_ms(s, best) && fastest != OBD_V_COUNT) {
        /* Nothing due (fast link): the spare request goes to the fastest
         * value on screen. */
        return fastest;
    }
    return best < 0 ? OBD_V_COUNT : (obd_value_id_t)best;
}

void obd_sched_mark(obd_sched_t *s, obd_value_id_t id, int64_t now_ms)
{
    if (id >= 0 && id < OBD_V_COUNT) {
        s->last_ms[id] = now_ms;
    }
}
