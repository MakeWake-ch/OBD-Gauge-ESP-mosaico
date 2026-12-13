// SPDX-License-Identifier: GPL-3.0-or-later
/* Filtered G-force, peaks, auto scale and trail for the G-force screen. */

#include "motion.h"

#include <math.h>
#include <string.h>

#define PI_F 3.14159265f
#define SCALE_NORMAL_G 1.0f
#define SCALE_WIDE_G 1.5f
/* Largest dt accepted in one step; longer gaps restart the filter. */
#define MAX_STEP_S 0.5f
/* Physical sanity bound for a road car, in g; larger values are glitches. */
#define MAX_PLAUSIBLE_G 3.0f

bool motion_gforce_init(motion_gforce_t *gf, float cutoff_hz, float trail_s, float peak_hold_s)
{
    if (!gf) {
        return false;
    }
    memset(gf, 0, sizeof(*gf));
    gf->scale_g = SCALE_NORMAL_G;
    if (!(cutoff_hz > 0.0f) || !(trail_s > 0.0f) || !(peak_hold_s > 0.0f)) {
        return false;
    }
    gf->cutoff_hz = cutoff_hz;
    gf->peak_hold_s = peak_hold_s;
    gf->trail_period_s = trail_s / (float)MOTION_TRAIL_LEN;
    return true;
}

/* Raises a peak, or lets it fall back to the current value once it has not
 * been exceeded for peak_hold_s. */
static void update_peak(motion_gforce_t *gf, motion_peak_dir_t dir, float value, float dt_s)
{
    const float current = value > 0.0f ? value : 0.0f;
    gf->peak_age_s[dir] += dt_s;
    if (current >= gf->peak[dir] || gf->peak_age_s[dir] >= gf->peak_hold_s) {
        gf->peak[dir] = current;
        gf->peak_age_s[dir] = 0.0f;
    }
}

static void update_peaks(motion_gforce_t *gf, float dt_s)
{
    const float x = gf->filt_x;
    const float y = gf->filt_y;
    update_peak(gf, MOTION_PEAK_UP, y, dt_s);
    update_peak(gf, MOTION_PEAK_DOWN, -y, dt_s);
    update_peak(gf, MOTION_PEAK_LEFT, -x, dt_s);
    update_peak(gf, MOTION_PEAK_RIGHT, x, dt_s);
    /* Wide scale while any displayed value or held peak exceeds 1 g; it
     * returns to 1 g by itself once those peaks expire. */
    bool wide = sqrtf(x * x + y * y) > SCALE_NORMAL_G;
    for (int i = 0; i < MOTION_PEAK_COUNT; ++i) {
        wide = wide || gf->peak[i] > SCALE_NORMAL_G;
    }
    gf->scale_g = wide ? SCALE_WIDE_G : SCALE_NORMAL_G;
}

static void push_trail(motion_gforce_t *gf, float dt_s)
{
    gf->trail_elapsed_s += dt_s;
    if (gf->trail_elapsed_s < gf->trail_period_s && gf->trail_count > 0) {
        return;
    }
    gf->trail_elapsed_s = 0.0f;
    gf->trail_x[gf->trail_head] = gf->filt_x;
    gf->trail_y[gf->trail_head] = gf->filt_y;
    gf->trail_head = (gf->trail_head + 1) % MOTION_TRAIL_LEN;
    if (gf->trail_count < MOTION_TRAIL_LEN) {
        gf->trail_count++;
    }
}

void motion_gforce_update(motion_gforce_t *gf, motion_vec3_t a, float dt_s)
{
    if (!gf || gf->cutoff_hz <= 0.0f) {
        return;
    }
    if (!isfinite(a.x) || !isfinite(a.y) || !isfinite(dt_s) || dt_s <= 0.0f
            || fabsf(a.x) > MAX_PLAUSIBLE_G || fabsf(a.y) > MAX_PLAUSIBLE_G) {
        return; /* drop glitches instead of drawing them */
    }
    /* Inertial-force convention: braking (a.y < 0) moves the dot up,
     * a left turn (a.x < 0) moves it right. */
    const float in_x = -a.x;
    const float in_y = -a.y;
    if (!gf->primed || dt_s > MAX_STEP_S) {
        gf->filt_x = in_x;
        gf->filt_y = in_y;
        gf->primed = true;
    } else {
        const float rc = 1.0f / (2.0f * PI_F * gf->cutoff_hz);
        const float alpha = dt_s / (rc + dt_s);
        gf->filt_x += alpha * (in_x - gf->filt_x);
        gf->filt_y += alpha * (in_y - gf->filt_y);
    }
    update_peaks(gf, dt_s);
    push_trail(gf, dt_s);
}

void motion_gforce_reset_peaks(motion_gforce_t *gf)
{
    if (!gf) {
        return;
    }
    memset(gf->peak, 0, sizeof(gf->peak));
    memset(gf->peak_age_s, 0, sizeof(gf->peak_age_s));
    gf->scale_g = SCALE_NORMAL_G;
}

/* Radial clamp: points outside the target are drawn on the outer ring. */
static float ring_factor(float x, float y, float limit)
{
    const float r = sqrtf(x * x + y * y);
    return r > limit ? limit / r : 1.0f;
}

void motion_gforce_view(const motion_gforce_t *gf, motion_gforce_view_t *out)
{
    if (!out) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->scale_g = SCALE_NORMAL_G;
    if (!gf) {
        return;
    }
    const float x = gf->filt_x;
    const float y = gf->filt_y;
    const float total = sqrtf(x * x + y * y);
    out->scale_g = gf->scale_g;
    out->lateral_g = fabsf(x);
    out->longitudinal_g = -y;
    out->total_g = total;
    /* Keep the dot on the outer ring when it would leave the target. */
    const float k = ring_factor(x, y, gf->scale_g);
    out->dot_x = x * k;
    out->dot_y = y * k;
    memcpy(out->peak, gf->peak, sizeof(out->peak));
    out->trail_count = gf->trail_count;
    /* Oldest first: the ring head is the next slot to overwrite. */
    const uint32_t start = gf->trail_count < MOTION_TRAIL_LEN ? 0 : gf->trail_head;
    for (uint32_t i = 0; i < gf->trail_count; ++i) {
        const uint32_t idx = (start + i) % MOTION_TRAIL_LEN;
        const float tk = ring_factor(gf->trail_x[idx], gf->trail_y[idx], gf->scale_g);
        out->trail_x[i] = gf->trail_x[idx] * tk;
        out->trail_y[i] = gf->trail_y[idx] * tk;
    }
}
