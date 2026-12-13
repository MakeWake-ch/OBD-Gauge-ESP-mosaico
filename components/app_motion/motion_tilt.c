// SPDX-License-Identifier: GPL-3.0-or-later
/* Inclinometer: gyro + accelerometer complementary filter (see motion_tilt.h). */

#include "motion_tilt.h"

#include <math.h>
#include <string.h>

#define RAD_TO_DEG 57.2957795f
#define DEG_TO_RAD 0.01745329f

/* Stationary: consecutive 0.5 s blocks whose mean (low-passed, so engine
 * vibration is gone) does not move, with low rotation and |a| close to 1 g.
 * Two quiet blocks = still; four = the filter has converged. */
#define LP_TAU_S 0.25f
#define BLOCK_S 0.5f
#define STILL_GYRO_DPS 1.0f
#define STILL_NORM_G 0.02f
#define STILL_BLOCK_DIFF_G 0.008f
/* A rolling car always shows slow body motion (1-3 Hz) that the low-pass
 * keeps; engine vibration (> 10 Hz) does not survive it. */
#define STILL_BLOCK_STD_G 0.004f
#define STILL_BLOCKS 2u
#define CONVERGED_BLOCKS 4u   /* 1 s of fast correction after STILL_BLOCKS */
/* Accelerometer weight (time constants). */
#define TAU_STILL_S 0.3f
#define TAU_DRIVE_S 8.0f
/* While driving, ignore accelerometer angles further than this from the
 * estimate (acceleration, braking or turn), and when |a| is far from 1 g. */
#define DRIVE_MAX_DIFF_DEG 4.0f
#define DRIVE_MAX_NORM_G 0.05f
/* Gyro bias learning while stationary. */
#define BIAS_TAU_S 3.0f
#define MAX_BIAS_DPS 5.0f
#define MAX_STEP_S 0.5f
#define MAX_PLAUSIBLE_G 3.0f
/* Alert thresholds (confirmed with the user). */
#define ROLL_WARN_DEG 15.0f
#define ROLL_DANGER_DEG 25.0f
#define SLOPE_WARN_PCT 25.0f
#define SLOPE_DANGER_PCT 40.0f
/* Display range: beyond this the angle is clamped (and certainly an alert). */
#define MAX_ANGLE_DEG 60.0f

void motion_tilt_init(motion_tilt_t *t, const motion_tilt_zero_t *zero)
{
    if (!t) {
        return;
    }
    memset(t, 0, sizeof(*t));
    if (zero && isfinite(zero->pitch_deg) && isfinite(zero->roll_deg)
            && fabsf(zero->pitch_deg) < 30.0f && fabsf(zero->roll_deg) < 30.0f) {
        t->zero = *zero;
    }
}

void motion_tilt_reset(motion_tilt_t *t)
{
    if (!t) {
        return;
    }
    const bool had_zero = t->zero.pitch_deg != 0.0f || t->zero.roll_deg != 0.0f;
    motion_tilt_init(t, NULL);
    t->zero_changed = had_zero; /* persist the cleared zero */
}

static float accel_pitch(motion_vec3_t a)
{
    return atan2f(a.y, sqrtf(a.x * a.x + a.z * a.z)) * RAD_TO_DEG;
}

static float accel_roll(motion_vec3_t a)
{
    return atan2f(-a.x, a.z) * RAD_TO_DEG;
}

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

void motion_tilt_push(motion_tilt_t *t, motion_vec3_t a, motion_vec3_t g, float dt)
{
    if (!t || !isfinite(a.x) || !isfinite(a.y) || !isfinite(a.z) || !isfinite(g.x) || !isfinite(g.y)
            || !isfinite(dt) || dt <= 0.0f || fabsf(a.x) > MAX_PLAUSIBLE_G
            || fabsf(a.y) > MAX_PLAUSIBLE_G || fabsf(a.z) > MAX_PLAUSIBLE_G) {
        return;
    }
    const float gyro_norm = sqrtf(g.x * g.x + g.y * g.y + g.z * g.z);
    if (!t->primed || dt > MAX_STEP_S) {
        t->pitch = accel_pitch(a);
        t->roll = accel_roll(a);
        t->lp[0] = a.x;
        t->lp[1] = a.y;
        t->lp[2] = a.z;
        t->lp_gyro = gyro_norm;
        t->blk_s = 0.0f;
        t->blk_n = 0;
        t->have_prev = false;
        t->quiet_blocks = 0;
        t->primed = true;
        return;
    }

    /* Low-pass (engine vibration) then stationary blocks. */
    const float k = dt / (LP_TAU_S + dt);
    t->lp[0] += k * (a.x - t->lp[0]);
    t->lp[1] += k * (a.y - t->lp[1]);
    t->lp[2] += k * (a.z - t->lp[2]);
    t->lp_gyro += k * (gyro_norm - t->lp_gyro);
    const motion_vec3_t lp = {t->lp[0], t->lp[1], t->lp[2]};
    for (int i = 0; i < 3; ++i) {
        t->blk_sum[i] += t->lp[i];
        t->blk_sum_sq[i] += t->lp[i] * t->lp[i];
    }
    t->blk_n++;
    t->blk_s += dt;
    t->blk_gyro_max = fmaxf(t->blk_gyro_max, t->lp_gyro);
    if (t->blk_s >= BLOCK_S) {
        float mean[3];
        float diff = 0.0f;
        float var = 0.0f;
        for (int i = 0; i < 3; ++i) {
            mean[i] = t->blk_sum[i] / (float)t->blk_n;
            diff = fmaxf(diff, fabsf(mean[i] - t->prev_mean[i]));
            var = fmaxf(var, t->blk_sum_sq[i] / (float)t->blk_n - mean[i] * mean[i]);
        }
        const float norm = sqrtf(mean[0] * mean[0] + mean[1] * mean[1] + mean[2] * mean[2]);
        const bool quiet = t->have_prev && diff < STILL_BLOCK_DIFF_G
                           && var < STILL_BLOCK_STD_G * STILL_BLOCK_STD_G
                           && t->blk_gyro_max < STILL_GYRO_DPS + fabsf(t->bias_x) + fabsf(t->bias_y)
                           && fabsf(norm - 1.0f) < STILL_NORM_G;
        t->quiet_blocks = quiet ? t->quiet_blocks + 1u : 0u;
        memcpy(t->prev_mean, mean, sizeof(mean));
        t->have_prev = true;
        t->blk_s = 0.0f;
        t->blk_n = 0;
        t->blk_gyro_max = 0.0f;
        memset(t->blk_sum, 0, sizeof(t->blk_sum));
        memset(t->blk_sum_sq, 0, sizeof(t->blk_sum_sq));
    }
    /* Blocks lag by up to 0.5 s: drop the stationary state at once when the
     * current sample leaves the last block mean or the car rotates. */
    if (t->have_prev) {
        float now_diff = 0.0f;
        for (int i = 0; i < 3; ++i) {
            now_diff = fmaxf(now_diff, fabsf(t->lp[i] - t->prev_mean[i]));
        }
        if (now_diff > 2.0f * STILL_BLOCK_DIFF_G
                || t->lp_gyro > STILL_GYRO_DPS + fabsf(t->bias_x) + fabsf(t->bias_y)) {
            t->quiet_blocks = 0;
        }
    }
    const bool still = t->quiet_blocks >= STILL_BLOCKS;

    if (still) {
        const float kb = dt / (BIAS_TAU_S + dt);
        t->bias_x = clampf(t->bias_x + kb * (g.x - t->bias_x), -MAX_BIAS_DPS, MAX_BIAS_DPS);
        t->bias_y = clampf(t->bias_y + kb * (g.y - t->bias_y), -MAX_BIAS_DPS, MAX_BIAS_DPS);
    }

    /* Gyro propagation (small-angle kinematics: road angles stay moderate). */
    t->pitch += (g.x - t->bias_x) * dt;
    t->roll += (g.y - t->bias_y) * dt;

    /* Accelerometer correction. */
    /* Low-passed acceleration in both cases: raw samples carry engine
     * vibration worth several degrees. */
    const float ap = accel_pitch(lp);
    const float ar = accel_roll(lp);
    const float dp = ap - t->pitch;
    const float dr = ar - t->roll;
    if (still) {
        const float kc = dt / (TAU_STILL_S + dt);
        t->pitch += kc * dp;
        t->roll += kc * dr;
    } else if (fabsf(sqrtf(lp.x * lp.x + lp.y * lp.y + lp.z * lp.z) - 1.0f) < DRIVE_MAX_NORM_G) {
        const float kc = dt / (TAU_DRIVE_S + dt);
        if (fabsf(dp) < DRIVE_MAX_DIFF_DEG) {
            t->pitch += kc * dp;
        }
        if (fabsf(dr) < DRIVE_MAX_DIFF_DEG) {
            t->roll += kc * dr;
        }
    }
    t->pitch = clampf(t->pitch, -90.0f, 90.0f);
    t->roll = clampf(t->roll, -90.0f, 90.0f);
    if (t->quiet_blocks >= CONVERGED_BLOCKS) {
        t->converged = true;
    }
    if (!t->converged) {
        return; /* no maximums from an unconverged estimate */
    }

    /* Trip maximums on the displayed (zeroed) angles. */
    const float p = t->pitch - t->zero.pitch_deg;
    const float r = t->roll - t->zero.roll_deg;
    t->max_up = fmaxf(t->max_up, clampf(p, 0.0f, MAX_ANGLE_DEG));
    t->max_down = fmaxf(t->max_down, clampf(-p, 0.0f, MAX_ANGLE_DEG));
    t->max_right = fmaxf(t->max_right, clampf(r, 0.0f, MAX_ANGLE_DEG));
    t->max_left = fmaxf(t->max_left, clampf(-r, 0.0f, MAX_ANGLE_DEG));
}

void motion_tilt_reset_max(motion_tilt_t *t)
{
    if (t) {
        t->max_up = t->max_down = t->max_left = t->max_right = 0.0f;
    }
}

void motion_tilt_set_zero(motion_tilt_t *t)
{
    if (!t || !t->converged) {
        return;
    }
    t->zero.pitch_deg = t->pitch;
    t->zero.roll_deg = t->roll;
    t->zero_changed = true;
    motion_tilt_reset_max(t);
}

static motion_tilt_level_t roll_level(float roll)
{
    const float r = fabsf(roll);
    return r >= ROLL_DANGER_DEG ? MOTION_TILT_LEVEL_DANGER
           : (r >= ROLL_WARN_DEG ? MOTION_TILT_LEVEL_WARN : MOTION_TILT_LEVEL_OK);
}

static motion_tilt_level_t slope_level(float pct)
{
    return pct >= SLOPE_DANGER_PCT ? MOTION_TILT_LEVEL_DANGER
           : (pct >= SLOPE_WARN_PCT ? MOTION_TILT_LEVEL_WARN : MOTION_TILT_LEVEL_OK);
}

void motion_tilt_view(const motion_tilt_t *t, motion_tilt_view_t *out)
{
    if (!out) {
        return;
    }
    memset(out, 0, sizeof(*out));
    if (!t || !t->primed) {
        return;
    }
    out->primed = true;
    if (!t->converged) {
        return;
    }
    out->valid = true;
    out->pitch_deg = clampf(t->pitch - t->zero.pitch_deg, -MAX_ANGLE_DEG, MAX_ANGLE_DEG);
    out->roll_deg = clampf(t->roll - t->zero.roll_deg, -MAX_ANGLE_DEG, MAX_ANGLE_DEG);
    out->slope_pct = fabsf(tanf(out->pitch_deg * DEG_TO_RAD)) * 100.0f;
    out->pitch_level = slope_level(out->slope_pct);
    out->roll_level = roll_level(out->roll_deg);
    out->max_up = t->max_up;
    out->max_down = t->max_down;
    out->max_left = t->max_left;
    out->max_right = t->max_right;
}

bool motion_tilt_take_zero(motion_tilt_t *t, motion_tilt_zero_t *out)
{
    if (!t || !out || !t->zero_changed) {
        return false;
    }
    *out = t->zero;
    t->zero_changed = false;
    return true;
}
