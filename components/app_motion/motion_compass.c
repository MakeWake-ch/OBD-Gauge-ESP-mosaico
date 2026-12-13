// SPDX-License-Identifier: GPL-3.0-or-later
/* Compass: full-turn ellipse calibration, heading and field quality. */

#include "motion_compass.h"

#include <math.h>
#include <string.h>

#define PI_F 3.14159265f
#define RAD_TO_DEG (180.0f / PI_F)
#define SECTOR_DEG (360.0f / (float)MOTION_COMPASS_SECTORS)
#define ALL_SECTORS ((1ull << MOTION_COMPASS_SECTORS) - 1ull)
/* A new calibration point is kept only after the field moved this much. */
#define POINT_SPACING_UT 1.5f
/* Before sectors mean anything the turn must span this much on both axes
 * (horizontal Earth field is ~21 uT in Switzerland: diameter ~42 uT). */
#define MIN_SPAN_UT 16.0f
/* Plausible horizontal field after correction, uT. */
#define RADIUS_MIN_UT 8.0f
#define RADIUS_MAX_UT 80.0f
/* Soft iron in a car is mild; a stronger distortion means a bad turn. */
#define MAX_AXIS_RATIO 1.8f
/* RMS of |corrected| / radius - 1 over the turn. */
#define MAX_FIT_RESIDUAL 0.12f
/* Heading low-pass time constant. */
#define HEADING_TAU_S 0.4f
#define MAX_STEP_S 1.0f
/* Field-strength deviation thresholds for the quality bars. */
#define QUALITY_GOOD_DEV 0.12f
#define QUALITY_FAIR_DEV 0.25f
/* North alignment only while the heading drifts less than this over the
 * steadiness window (about 1 s). */
#define ALIGN_MAX_RATE_DPS 3.0f
#define STEADY_WINDOW_S 1.0f
/* Raw readings beyond this are glitches (sensor range is +/-1300 uT). */
#define MAX_PLAUSIBLE_UT 2500.0f

float motion_compass_heading_deg(float right, float forward)
{
    /* North along forward -> 0 deg; north to the left (car heading east) -> 90. */
    float h = atan2f(-right, forward) * RAD_TO_DEG;
    if (h < 0.0f) {
        h += 360.0f;
    }
    return h >= 360.0f ? 0.0f : h;
}

bool motion_compass_cal_valid(const motion_compass_cal_t *cal)
{
    if (!cal) {
        return false;
    }
    const float v[] = {cal->center[0], cal->center[1], cal->soft[0][0], cal->soft[0][1],
                       cal->soft[1][0], cal->soft[1][1], cal->radius_ut, cal->north_deg
                      };
    for (size_t i = 0; i < sizeof(v) / sizeof(v[0]); ++i) {
        if (!isfinite(v[i])) {
            return false;
        }
    }
    const float det = cal->soft[0][0] * cal->soft[1][1] - cal->soft[0][1] * cal->soft[1][0];
    return det > 0.0f && cal->radius_ut >= RADIUS_MIN_UT && cal->radius_ut <= RADIUS_MAX_UT
           && fabsf(cal->north_deg) <= 360.0f;
}

static void reset_points(motion_compass_t *c)
{
    c->count = 0;
    c->head = 0;
    c->sectors = 0;
}

void motion_compass_init(motion_compass_t *c, const motion_compass_cal_t *saved)
{
    if (!c) {
        return;
    }
    memset(c, 0, sizeof(*c));
    if (motion_compass_cal_valid(saved)) {
        c->cal = *saved;
        c->has_cal = true;
        c->state = MOTION_COMPASS_READY;
        return;
    }
    c->state = MOTION_COMPASS_CALIBRATING;
}

void motion_compass_start_calibration(motion_compass_t *c)
{
    if (!c) {
        return;
    }
    if (c->state == MOTION_COMPASS_READY) {
        c->prev_cal = c->cal;
        c->has_prev = c->has_cal;
    }
    reset_points(c);
    c->fit_failed = false;
    c->state = MOTION_COMPASS_CALIBRATING;
}

void motion_compass_cancel_calibration(motion_compass_t *c)
{
    if (!c || (c->state != MOTION_COMPASS_CALIBRATING && c->state != MOTION_COMPASS_ALIGNING)) {
        return;
    }
    if (c->state == MOTION_COMPASS_ALIGNING) {
        /* The new turn is dropped: back to the previous complete calibration. */
        c->has_cal = c->has_prev;
        c->cal = c->prev_cal;
        c->primed = false;
    }
    reset_points(c);
    c->fit_failed = false;
    c->state = c->has_cal ? MOTION_COMPASS_READY : MOTION_COMPASS_UNCALIBRATED;
}

/* True once the heading drifted less than ALIGN_MAX_RATE_DPS over the last
 * STEADY_WINDOW_S (compared end to end, so sensor noise averages out). */
static bool heading_steady(const motion_compass_t *c)
{
    if (!c->primed || c->hist_count < 2) {
        return false;
    }
    const uint32_t newest = (c->hist_head + MOTION_COMPASS_STEADY_LEN - 1u) % MOTION_COMPASS_STEADY_LEN;
    float span = 0.0f;
    uint32_t i = newest;
    for (uint32_t n = 1; n < c->hist_count; ++n) {
        span += c->hist_dt[i];
        i = (i + MOTION_COMPASS_STEADY_LEN - 1u) % MOTION_COMPASS_STEADY_LEN;
        if (span >= STEADY_WINDOW_S) {
            const float drift = fabsf(fmodf(c->hist_deg[newest] - c->hist_deg[i] + 540.0f, 360.0f) - 180.0f);
            return drift <= ALIGN_MAX_RATE_DPS * span;
        }
    }
    return false; /* less than one window of history */
}

bool motion_compass_align_north(motion_compass_t *c)
{
    if (!c || c->state != MOTION_COMPASS_ALIGNING || !heading_steady(c)) {
        return false;
    }
    /* The car points north now: whatever we read becomes 0 deg. */
    c->cal.north_deg = -motion_compass_heading_deg(c->filt[0], c->filt[1]);
    c->has_prev = false;
    c->cal_changed = true;
    c->state = MOTION_COMPASS_READY;
    return true;
}

void motion_compass_invalidate(motion_compass_t *c)
{
    if (!c) {
        return;
    }
    c->has_cal = false;
    c->has_prev = false;
    c->primed = false;
    motion_compass_start_calibration(c);
}

/* Symmetric square root of a 2x2 symmetric positive-definite matrix. */
static bool sqrt_spd(const float q[2][2], float out[2][2])
{
    const float det = q[0][0] * q[1][1] - q[0][1] * q[1][0];
    if (!(det > 0.0f) || !(q[0][0] > 0.0f)) {
        return false;
    }
    const float s = sqrtf(det);
    const float t = sqrtf(q[0][0] + q[1][1] + 2.0f * s);
    if (!(t > 0.0f)) {
        return false;
    }
    out[0][0] = (q[0][0] + s) / t;
    out[0][1] = q[0][1] / t;
    out[1][0] = q[1][0] / t;
    out[1][1] = (q[1][1] + s) / t;
    return true;
}

/* Solves the 5x5 system a * x = b in place (Gaussian elimination, partial pivoting). */
static bool solve5(double a[5][5], double b[5], double x[5])
{
    for (int col = 0; col < 5; ++col) {
        int piv = col;
        for (int r = col + 1; r < 5; ++r) {
            if (fabs(a[r][col]) > fabs(a[piv][col])) {
                piv = r;
            }
        }
        if (fabs(a[piv][col]) < 1e-12) {
            return false;
        }
        if (piv != col) {
            for (int k = 0; k < 5; ++k) {
                const double t = a[col][k];
                a[col][k] = a[piv][k];
                a[piv][k] = t;
            }
            const double t = b[col];
            b[col] = b[piv];
            b[piv] = t;
        }
        for (int r = col + 1; r < 5; ++r) {
            const double f = a[r][col] / a[col][col];
            for (int k = col; k < 5; ++k) {
                a[r][k] -= f * a[col][k];
            }
            b[r] -= f * b[col];
        }
    }
    for (int r = 4; r >= 0; --r) {
        double s = b[r];
        for (int k = r + 1; k < 5; ++k) {
            s -= a[r][k] * x[k];
        }
        x[r] = s / a[r][r];
    }
    return true;
}

bool motion_compass_fit(const float *xs, const float *ys, uint32_t n, motion_compass_cal_t *out)
{
    if (!xs || !ys || !out || n < 8) {
        return false;
    }
    /* Condition the problem: centre on the mean and scale to unit size. */
    double mx = 0.0, my = 0.0;
    for (uint32_t i = 0; i < n; ++i) {
        mx += xs[i];
        my += ys[i];
    }
    mx /= n;
    my /= n;
    double rms = 0.0;
    for (uint32_t i = 0; i < n; ++i) {
        rms += (xs[i] - mx) * (xs[i] - mx) + (ys[i] - my) * (ys[i] - my);
    }
    rms = sqrt(rms / n);
    if (!(rms > 1e-3)) {
        return false;
    }
    /* Least squares on A x^2 + B xy + C y^2 + D x + E y = 1. */
    double ata[5][5] = {{0}};
    double atb[5] = {0};
    for (uint32_t i = 0; i < n; ++i) {
        const double x = (xs[i] - mx) / rms;
        const double y = (ys[i] - my) / rms;
        const double row[5] = {x * x, x * y, y * y, x, y};
        for (int r = 0; r < 5; ++r) {
            for (int k = 0; k < 5; ++k) {
                ata[r][k] += row[r] * row[k];
            }
            atb[r] += row[r];
        }
    }
    double p[5];
    if (!solve5(ata, atb, p)) {
        return false;
    }
    const double A = p[0], B = p[1], C = p[2], D = p[3], E = p[4];
    const double disc = 4.0 * A * C - B * B;
    if (!(disc > 0.0) || !(A > 0.0)) {
        return false; /* not an ellipse */
    }
    /* Centre: gradient of the quadratic form is zero. */
    const double cx = (B * E - 2.0 * C * D) / disc;
    const double cy = (B * D - 2.0 * A * E) / disc;
    /* (v-c)^T Q (v-c) = k with k = 1 + c^T Q c. */
    const double k = 1.0 + A * cx * cx + B * cx * cy + C * cy * cy;
    if (!(k > 0.0)) {
        return false;
    }
    const float q[2][2] = {
        {(float)(A / k), (float)(B / (2.0 * k))},
        {(float)(B / (2.0 * k)), (float)(C / k)},
    };
    /* Semi-axes from the eigenvalues of q: ratio check. */
    const float tr = q[0][0] + q[1][1];
    const float dq = q[0][0] * q[1][1] - q[0][1] * q[1][0];
    const float gap = sqrtf(fmaxf(tr * tr / 4.0f - dq, 0.0f));
    const float l_small = tr / 2.0f - gap;
    const float l_big = tr / 2.0f + gap;
    if (!(l_small > 0.0f) || sqrtf(l_big / l_small) > MAX_AXIS_RATIO) {
        return false;
    }
    float w[2][2];
    if (!sqrt_spd(q, w)) {
        return false;
    }
    /* Mean radius (geometric mean of semi-axes), back in uT. */
    const float radius_unit = 1.0f / sqrtf(sqrtf(dq));
    motion_compass_cal_t cal;
    cal.center[0] = (float)(mx + cx * rms);
    cal.center[1] = (float)(my + cy * rms);
    cal.radius_ut = radius_unit * (float)rms;
    cal.north_deg = 0.0f;
    /* soft = radius * sqrt(q) maps the unit-normalized ellipse to a circle of
     * that radius; q is in normalized units, which scale cancels here. */
    for (int r = 0; r < 2; ++r) {
        for (int k2 = 0; k2 < 2; ++k2) {
            cal.soft[r][k2] = w[r][k2] * radius_unit;
        }
    }
    if (!motion_compass_cal_valid(&cal)) {
        return false;
    }
    /* Residual check in physical units. */
    double res = 0.0;
    for (uint32_t i = 0; i < n; ++i) {
        const float dx = xs[i] - cal.center[0];
        const float dy = ys[i] - cal.center[1];
        const float ux = cal.soft[0][0] * dx + cal.soft[0][1] * dy;
        const float uy = cal.soft[1][0] * dx + cal.soft[1][1] * dy;
        const double e = sqrt((double)ux * ux + (double)uy * uy) / cal.radius_ut - 1.0;
        res += e * e;
    }
    if (sqrt(res / n) > MAX_FIT_RESIDUAL) {
        return false;
    }
    *out = cal;
    return true;
}

static uint32_t sector_of(float dx, float dy)
{
    const uint32_t s = (uint32_t)(motion_compass_heading_deg(dx, dy) / SECTOR_DEG);
    return s < MOTION_COMPASS_SECTORS ? s : MOTION_COMPASS_SECTORS - 1u;
}

/* Rebuilds the coverage from all points around the bounding-box centre. */
static void update_coverage(motion_compass_t *c)
{
    float min_x = INFINITY, max_x = -INFINITY, min_y = INFINITY, max_y = -INFINITY;
    for (uint32_t i = 0; i < c->count; ++i) {
        min_x = fminf(min_x, c->px[i]);
        max_x = fmaxf(max_x, c->px[i]);
        min_y = fminf(min_y, c->py[i]);
        max_y = fmaxf(max_y, c->py[i]);
    }
    c->sectors = 0;
    if (c->count == 0 || max_x - min_x < MIN_SPAN_UT || max_y - min_y < MIN_SPAN_UT) {
        return;
    }
    const float cx = (min_x + max_x) / 2.0f;
    const float cy = (min_y + max_y) / 2.0f;
    for (uint32_t i = 0; i < c->count; ++i) {
        c->sectors |= 1ull << sector_of(c->px[i] - cx, c->py[i] - cy);
    }
}

static void push_calibration(motion_compass_t *c, float x, float y)
{
    if (c->count > 0) {
        const float dx = x - c->last[0];
        const float dy = y - c->last[1];
        if (dx * dx + dy * dy < POINT_SPACING_UT * POINT_SPACING_UT) {
            return;
        }
    }
    c->last[0] = x;
    c->last[1] = y;
    c->px[c->head] = x;
    c->py[c->head] = y;
    c->head = (c->head + 1u) % MOTION_COMPASS_MAX_POINTS;
    if (c->count < MOTION_COMPASS_MAX_POINTS) {
        c->count++;
    }
    update_coverage(c);
    if (c->sectors != ALL_SECTORS) {
        return;
    }
    motion_compass_cal_t cal;
    if (motion_compass_fit(c->px, c->py, c->count, &cal)) {
        c->cal = cal;
        c->has_cal = true;
        c->fit_failed = false;
        c->primed = false;
        c->state = MOTION_COMPASS_ALIGNING; /* saved once the north is confirmed */
    } else {
        c->fit_failed = true; /* magnet nearby or a bumpy turn: collect again */
    }
    reset_points(c);
}

static void push_heading(motion_compass_t *c, float x, float y, float dt_s)
{
    const float dx = x - c->cal.center[0];
    const float dy = y - c->cal.center[1];
    const float ux = c->cal.soft[0][0] * dx + c->cal.soft[0][1] * dy;
    const float uy = c->cal.soft[1][0] * dx + c->cal.soft[1][1] * dy;
    const float norm = sqrtf(ux * ux + uy * uy);
    if (!c->primed || !(dt_s > 0.0f) || dt_s > MAX_STEP_S) {
        c->filt[0] = ux;
        c->filt[1] = uy;
        c->filt_norm = norm;
        c->hist_count = 0;
        c->hist_head = 0;
        c->primed = true;
        return;
    }
    const float alpha = dt_s / (HEADING_TAU_S + dt_s);
    c->filt[0] += alpha * (ux - c->filt[0]);
    c->filt[1] += alpha * (uy - c->filt[1]);
    c->filt_norm += alpha * (norm - c->filt_norm);
    c->hist_deg[c->hist_head] = motion_compass_heading_deg(c->filt[0], c->filt[1]);
    c->hist_dt[c->hist_head] = dt_s;
    c->hist_head = (c->hist_head + 1u) % MOTION_COMPASS_STEADY_LEN;
    if (c->hist_count < MOTION_COMPASS_STEADY_LEN) {
        c->hist_count++;
    }
}

void motion_compass_push(motion_compass_t *c, float right_ut, float forward_ut, float dt_s)
{
    if (!c || !isfinite(right_ut) || !isfinite(forward_ut)
            || fabsf(right_ut) > MAX_PLAUSIBLE_UT || fabsf(forward_ut) > MAX_PLAUSIBLE_UT) {
        return;
    }
    if (c->state == MOTION_COMPASS_CALIBRATING) {
        push_calibration(c, right_ut, forward_ut);
    }
    if (c->has_cal) {
        push_heading(c, right_ut, forward_ut, dt_s);
    }
}

static motion_compass_quality_t quality_of(const motion_compass_t *c)
{
    const float dev = fabsf(c->filt_norm / c->cal.radius_ut - 1.0f);
    if (dev <= QUALITY_GOOD_DEV) {
        return MOTION_COMPASS_QUALITY_GOOD;
    }
    return dev <= QUALITY_FAIR_DEV ? MOTION_COMPASS_QUALITY_FAIR : MOTION_COMPASS_QUALITY_DISTURBED;
}

void motion_compass_view(const motion_compass_t *c, motion_compass_view_t *out)
{
    if (!out) {
        return;
    }
    memset(out, 0, sizeof(*out));
    if (!c) {
        return;
    }
    out->state = c->state;
    out->fit_failed = c->fit_failed;
    out->sectors = c->sectors;
    out->steady = heading_steady(c);
    uint32_t covered = 0;
    for (uint32_t i = 0; i < MOTION_COMPASS_SECTORS; ++i) {
        covered += (uint32_t)((c->sectors >> i) & 1ull);
    }
    out->progress = c->state == MOTION_COMPASS_CALIBRATING
                    ? (float)covered / (float)MOTION_COMPASS_SECTORS : 1.0f;
    if (c->state == MOTION_COMPASS_READY && c->primed) {
        float h = motion_compass_heading_deg(c->filt[0], c->filt[1]) + c->cal.north_deg;
        h = fmodf(h + 720.0f, 360.0f);
        out->heading_valid = true;
        out->heading_deg = h >= 360.0f ? 0.0f : h;
        out->quality = quality_of(c);
    }
}

bool motion_compass_take_calibration(motion_compass_t *c, motion_compass_cal_t *out)
{
    if (!c || !out || !c->cal_changed) {
        return false;
    }
    *out = c->cal;
    c->cal_changed = false;
    return true;
}
