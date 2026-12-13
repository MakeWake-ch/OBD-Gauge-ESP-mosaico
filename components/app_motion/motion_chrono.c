// SPDX-License-Identifier: GPL-3.0-or-later
/* Estimated 0-100 / 100-0 km/h timer (see motion_chrono.h). */

#include "motion_chrono.h"

#include <math.h>
#include <string.h>

#define G_MS2 9.80665f
#define DEG_TO_RAD 0.01745329f
#define TARGET_MS (100.0f / 3.6f)
#define SAMPLE_HZ_MIN 20.0f
#define SAMPLE_HZ_MAX 400.0f

/* Stationary: 3 quiet blocks of 0.5 s on low-passed signals (engine idle
 * vibration is filtered out; cruising on a road still shows pitch/yaw
 * motion and longitudinal changes). */
#define BLOCK_S 0.5f
#define QUIET_BLOCKS 3u
#define LP_HZ 4.0f
#define QUIET_ACCEL_STD_G 0.012f
#define QUIET_GYRO_DPS 1.5f
/* Rest window used for the offsets (and skipped by the backward pass). */
#define REST_WINDOW_S (BLOCK_S * (float)QUIET_BLOCKS)

/* Start: corrected acceleration above this for START_SAMPLES samples; the
 * start time is moved back to where the acceleration began (above ONSET). */
#define START_G 0.06f
#define START_SAMPLES 5u
#define ONSET_G 0.015f
#define ONSET_LOOKBACK_S 0.5f
/* Run sanity. */
#define RUN_MAX_S 30.0f
#define FALSE_START_S 3.0f
#define FALSE_START_MS (3.0f / 3.6f)
#define ACCEL_SMOOTH_S 0.3f

/* Backward pass. */
#define STOP_MS (0.5f / 3.6f)          /* "stopped" below this */
#define BRAKE_G (-0.05f)               /* braking if smoothed accel below */
#define COAST_MAX_S 0.7f               /* longer non-braking gap = two brakings */
#define BRAKE_SMOOTH_S 0.25f

/* Margin: residual longitudinal offset after the rest correction (slope
 * change, pitch tracking, sensor drift), expressed as an acceleration. */
#define RESIDUAL_MS2 0.07f
#define MARGIN_MIN_S 0.1f

/* The body of a road car never pitches or rolls this fast (yaw is excluded:
 * a tight roundabout exceeds 30 deg/s). Faster means the board is being
 * handled or the mount is loose, so gravity leaks into the measurement. */
#define MAX_ROT_DPS 30.0f

#define RESULT_SHOW_S 15.0f
#define MAX_STEP_S 0.1f
#define MAX_PLAUSIBLE_G 3.0f

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

bool motion_chrono_init(motion_chrono_t *c, float sample_hz, const motion_chrono_records_t *saved)
{
    if (!c) {
        return false;
    }
    memset(c, 0, sizeof(*c));
    if (!(sample_hz >= SAMPLE_HZ_MIN && sample_hz <= SAMPLE_HZ_MAX)) {
        return false;
    }
    c->sample_hz = sample_hz;
    c->block_len = (uint32_t)(sample_hz * BLOCK_S);
    if (saved) {
        for (uint32_t i = 0; i < MOTION_CHRONO_RECORDS; ++i) {
            /* Keep only plausible stored values. */
            const float a = saved->best_0_100[i];
            const float b = saved->best_100_0[i];
            const float d = saved->dist_100_0[i];
            c->records.best_0_100[i] = (isfinite(a) && a > 1.0f && a < RUN_MAX_S) ? a : 0.0f;
            const bool b_ok = isfinite(b) && b > 0.5f && b < 20.0f && isfinite(d) && d > 0.0f && d < 500.0f;
            c->records.best_100_0[i] = b_ok ? b : 0.0f;
            c->records.dist_100_0[i] = b_ok ? d : 0.0f;
        }
    }
    return true;
}

void motion_chrono_reset(motion_chrono_t *c)
{
    if (!c || c->sample_hz <= 0.0f) {
        return;
    }
    const motion_chrono_records_t rec = c->records;
    const bool changed = c->records_changed;
    const float hz = c->sample_hz;
    (void)motion_chrono_init(c, hz, NULL);
    c->records = rec;
    c->records_changed = changed;
}

/* ---- history ring ---- */

static uint32_t ring_index(const motion_chrono_t *c, uint32_t age)
{
    /* age 0 = newest sample */
    return (c->ring_head + MOTION_CHRONO_RING - 1u - age) % MOTION_CHRONO_RING;
}

static void ring_push(motion_chrono_t *c, float a, float pitch, float rot, float dt)
{
    c->ring[c->ring_head] = (motion_chrono_sample_t) {a, pitch, rot, dt};
    c->ring_head = (c->ring_head + 1u) % MOTION_CHRONO_RING;
    if (c->ring_count < MOTION_CHRONO_RING) {
        c->ring_count++;
    }
}

/* Mean longitudinal accel and pitch rate over the newest n samples. */
static void ring_rest_offsets(const motion_chrono_t *c, uint32_t n, float *a, float *pitch)
{
    if (n > c->ring_count) {
        n = c->ring_count;
    }
    float sa = 0.0f, sp = 0.0f;
    for (uint32_t i = 0; i < n; ++i) {
        const motion_chrono_sample_t *s = &c->ring[ring_index(c, i)];
        sa += s->a;
        sp += s->pitch;
    }
    *a = n ? sa / (float)n : 0.0f;
    *pitch = n ? sp / (float)n : 0.0f;
}

/* ---- records ---- */

static bool insert_record(float *times, float *dists, float t, float d)
{
    for (uint32_t i = 0; i < MOTION_CHRONO_RECORDS; ++i) {
        if (times[i] <= 0.0f || t < times[i]) {
            for (uint32_t k = MOTION_CHRONO_RECORDS - 1u; k > i; --k) {
                times[k] = times[k - 1u];
                if (dists) {
                    dists[k] = dists[k - 1u];
                }
            }
            times[i] = t;
            if (dists) {
                dists[i] = d;
            }
            return i == 0;
        }
    }
    return false;
}

static void publish(motion_chrono_t *c, motion_chrono_kind_t kind, float t, float margin, float d)
{
    c->result = (motion_chrono_result_t) {
        .kind = kind, .time_s = t, .margin_s = margin, .distance_m = d,
    };
    if (kind == MOTION_CHRONO_0_100) {
        c->result.record = insert_record(c->records.best_0_100, NULL, t, 0.0f);
    } else {
        c->result.record = insert_record(c->records.best_100_0, c->records.dist_100_0, t, d);
    }
    c->records_changed = true;
    c->result_age_s = 0.0f;
    c->state = MOTION_CHRONO_RESULT;
}

static float margin_for(float duration_s, float accel_ms2)
{
    const float a = fabsf(accel_ms2) > 0.5f ? fabsf(accel_ms2) : 0.5f;
    return clampf(MARGIN_MIN_S + duration_s * RESIDUAL_MS2 / a, MARGIN_MIN_S, 5.0f);
}

/* ---- 100-0, backward from a stop ---- */

static void scan_braking(motion_chrono_t *c)
{
    const uint32_t rest_n = (uint32_t)(c->sample_hz * REST_WINDOW_S);
    if (c->ring_count <= rest_n + 1u) {
        return;
    }
    float bias_a, bias_p;
    ring_rest_offsets(c, rest_n, &bias_a, &bias_p);
    float v = 0.0f;          /* m/s, going back in time */
    float theta = 0.0f;      /* rad, pitch relative to the stop attitude */
    float smooth = 0.0f;     /* smoothed corrected accel, g */
    float since_stop = 0.0f; /* time from the stop moment back to the sample */
    float coast = 0.0f;
    float dist = 0.0f;
    bool stopped_found = false;
    for (uint32_t age = rest_n; age < c->ring_count; ++age) {
        const motion_chrono_sample_t *s = &c->ring[ring_index(c, age)];
        if (s->rot > MAX_ROT_DPS) {
            return; /* handled board or loose mount: no trustworthy braking */
        }
        const float a = s->a - bias_a - sinf(theta);
        const float v_prev = v;
        v -= a * G_MS2 * s->dt;           /* earlier speed */
        theta -= (s->pitch - bias_p) * DEG_TO_RAD * s->dt;
        const float k = s->dt / (BRAKE_SMOOTH_S + s->dt);
        smooth += k * (a - smooth);
        if (!stopped_found) {
            if (v > STOP_MS) {
                stopped_found = true;
            } else {
                continue;
            }
        }
        since_stop += s->dt;
        dist += 0.5f * (v + v_prev) * s->dt;
        if (v < 0.0f) {
            return; /* integration went negative: not a braking */
        }
        coast = smooth > BRAKE_G ? coast + s->dt : 0.0f;
        if (coast > COAST_MAX_S) {
            return; /* not one continuous braking from 100 km/h */
        }
        if (v >= TARGET_MS) {
            /* Interpolate the exact crossing inside this sample. */
            const float over = (v - TARGET_MS) / (v - v_prev);
            const float t = since_stop - over * s->dt;
            const float d = dist - over * s->dt * 0.5f * (v + TARGET_MS);
            publish(c, MOTION_CHRONO_100_0, t, margin_for(t, a * G_MS2), d);
            return;
        }
        if (since_stop > 20.0f) {
            return;
        }
    }
}

/* ---- stillness ---- */

static float block_var(float sum, float sum_sq, float n)
{
    const float mean = sum / n;
    return fmaxf(sum_sq / n - mean * mean, 0.0f);
}

static bool update_stillness(motion_chrono_t *c, float a, float z, float gyro_norm, float dt)
{
    if (!c->lp_primed) {
        c->lp_a = a;
        c->lp_z = z;
        c->lp_gyro = gyro_norm;
        c->lp_primed = true;
    } else {
        const float k = dt / (1.0f / (6.2831853f * LP_HZ) + dt);
        c->lp_a += k * (a - c->lp_a);
        c->lp_z += k * (z - c->lp_z);
        c->lp_gyro += k * (gyro_norm - c->lp_gyro);
    }
    c->block_sum += c->lp_a;
    c->block_sum_sq += c->lp_a * c->lp_a;
    c->block_sum_z += c->lp_z;
    c->block_sum_sq_z += c->lp_z * c->lp_z;
    c->block_gyro_max = fmaxf(c->block_gyro_max, c->lp_gyro);
    if (++c->block_n < c->block_len) {
        return false;
    }
    const float n = (float)c->block_n;
    const float var_max = QUIET_ACCEL_STD_G * QUIET_ACCEL_STD_G;
    /* Idle vibration is above LP_HZ and filtered out; a rolling car shows
     * low-frequency body motion (vertical), speed changes or rotation. */
    const bool quiet = block_var(c->block_sum, c->block_sum_sq, n) <= var_max
                       && block_var(c->block_sum_z, c->block_sum_sq_z, n) <= var_max
                       && c->block_gyro_max <= QUIET_GYRO_DPS;
    c->quiet_blocks = quiet ? c->quiet_blocks + 1u : 0u;
    c->block_n = 0;
    c->block_sum = c->block_sum_sq = c->block_gyro_max = 0.0f;
    c->block_sum_z = c->block_sum_sq_z = 0.0f;
    return true;
}

/* ---- run ---- */

static void start_run(motion_chrono_t *c)
{
    c->state = MOTION_CHRONO_RUNNING;
    c->elapsed_s = 0.0f;
    c->speed_ms = 0.0f;
    c->pitch_deg = 0.0f;
    c->accel_ms2 = 0.0f;
    /* Replay from the onset: the last samples where acceleration was rising. */
    const uint32_t max_back = (uint32_t)(c->sample_hz * ONSET_LOOKBACK_S);
    uint32_t back = START_SAMPLES;
    while (back < max_back && back < c->ring_count
            && c->ring[ring_index(c, back)].a - c->bias_a > ONSET_G) {
        back++;
    }
    for (uint32_t age = back; age-- > 0;) {
        const motion_chrono_sample_t *s = &c->ring[ring_index(c, age)];
        const float a = (s->a - c->bias_a) * G_MS2;
        c->speed_ms += a * s->dt;
        c->elapsed_s += s->dt;
        c->pitch_deg += (s->pitch - c->bias_pitch) * s->dt;
        c->accel_ms2 = a;
    }
}

static void step_run(motion_chrono_t *c, float a_g, float pitch_dps, float rot_dps, float dt)
{
    if (rot_dps > MAX_ROT_DPS) {
        c->state = MOTION_CHRONO_WAITING; /* not a car motion: drop the run */
        return;
    }
    c->pitch_deg += (pitch_dps - c->bias_pitch) * dt;
    const float a = (a_g - c->bias_a - sinf(c->pitch_deg * DEG_TO_RAD)) * G_MS2;
    const float v_prev = c->speed_ms;
    c->speed_ms += a * dt;
    c->elapsed_s += dt;
    const float k = dt / (ACCEL_SMOOTH_S + dt);
    c->accel_ms2 += k * (a - c->accel_ms2);
    if (c->speed_ms >= TARGET_MS && c->speed_ms > v_prev) {
        const float over = (c->speed_ms - TARGET_MS) / (c->speed_ms - v_prev);
        const float t = c->elapsed_s - over * dt;
        publish(c, MOTION_CHRONO_0_100, t, margin_for(t, c->accel_ms2), 0.0f);
        return;
    }
    const bool too_long = c->elapsed_s > RUN_MAX_S;
    const bool false_start = c->elapsed_s > FALSE_START_S && c->speed_ms < FALSE_START_MS;
    if (too_long || false_start || c->speed_ms < -FALSE_START_MS) {
        c->state = MOTION_CHRONO_WAITING; /* abandoned run: no result */
    }
}

void motion_chrono_push(motion_chrono_t *c, motion_vec3_t accel, motion_vec3_t gyro, float dt_s)
{
    if (!c || c->sample_hz <= 0.0f) {
        return;
    }
    if (!isfinite(accel.y) || !isfinite(gyro.x) || !isfinite(dt_s) || dt_s <= 0.0f
            || fabsf(accel.y) > MAX_PLAUSIBLE_G) {
        return;
    }
    if (dt_s > MAX_STEP_S) {
        /* A gap breaks the integration: drop the run and the history. */
        motion_chrono_reset(c);
        return;
    }
    const float gyro_norm = sqrtf(gyro.x * gyro.x + gyro.y * gyro.y + gyro.z * gyro.z);
    const float tilt_rate = sqrtf(gyro.x * gyro.x + gyro.y * gyro.y); /* pitch + roll */
    ring_push(c, accel.y, gyro.x, tilt_rate, dt_s);

    const bool was_stationary = c->stationary;
    const bool block_done = update_stillness(c, accel.y, accel.z, gyro_norm, dt_s);
    if (block_done) {
        c->stationary = c->quiet_blocks >= QUIET_BLOCKS;
        if (c->stationary) {
            /* Refresh the rest offsets (slope + sensor bias) while parked. */
            ring_rest_offsets(c, (uint32_t)(c->sample_hz * REST_WINDOW_S), &c->bias_a, &c->bias_pitch);
        }
    }
    const bool just_stopped = c->stationary && !was_stationary;

    switch (c->state) {
    case MOTION_CHRONO_RUNNING:
        step_run(c, accel.y, gyro.x, tilt_rate, dt_s);
        if (c->state == MOTION_CHRONO_RUNNING && just_stopped) {
            c->state = MOTION_CHRONO_WAITING;
        }
        break;
    case MOTION_CHRONO_RESULT:
        c->result_age_s += dt_s;
        if (c->result_age_s >= RESULT_SHOW_S) {
            c->state = c->stationary ? MOTION_CHRONO_READY : MOTION_CHRONO_WAITING;
        }
        break;
    case MOTION_CHRONO_READY:
        if (accel.y - c->bias_a > START_G) {
            c->above++;
            if (c->above >= START_SAMPLES) {
                c->above = 0;
                start_run(c);
                break;
            }
        } else {
            c->above = 0;
        }
        if (block_done && !c->stationary && c->above == 0u) {
            /* Moving without a clear start (creeping, bumps): disarm. */
            c->state = MOTION_CHRONO_WAITING;
        }
        break;
    case MOTION_CHRONO_WAITING:
    default:
        if (c->stationary) {
            c->state = MOTION_CHRONO_READY;
            c->above = 0;
        }
        break;
    }
    if (just_stopped && c->state != MOTION_CHRONO_RUNNING) {
        scan_braking(c);
    }
}

void motion_chrono_clear_records(motion_chrono_t *c)
{
    if (!c) {
        return;
    }
    memset(&c->records, 0, sizeof(c->records));
    c->records_changed = true;
    if (c->state == MOTION_CHRONO_RESULT) {
        c->result.record = false;
    }
}

void motion_chrono_dismiss(motion_chrono_t *c)
{
    if (!c) {
        return;
    }
    if (c->state == MOTION_CHRONO_RUNNING || c->state == MOTION_CHRONO_RESULT) {
        c->state = c->stationary ? MOTION_CHRONO_READY : MOTION_CHRONO_WAITING;
        c->above = 0;
    }
}

void motion_chrono_view(const motion_chrono_t *c, motion_chrono_view_t *out)
{
    if (!out) {
        return;
    }
    memset(out, 0, sizeof(*out));
    if (!c) {
        return;
    }
    out->state = c->state;
    out->records = c->records;
    if (c->state == MOTION_CHRONO_RUNNING) {
        out->elapsed_s = c->elapsed_s;
        out->speed_kmh = clampf(c->speed_ms * 3.6f, 0.0f, 999.0f);
    }
    if (c->state == MOTION_CHRONO_RESULT) {
        out->result = c->result;
    }
}

bool motion_chrono_take_records(motion_chrono_t *c, motion_chrono_records_t *out)
{
    if (!c || !out || !c->records_changed) {
        return false;
    }
    *out = c->records;
    c->records_changed = false;
    return true;
}
