// SPDX-License-Identifier: GPL-3.0-or-later
/* Calibration state machine wrapping the motion building blocks. */

#include "motion_pipeline.h"

#include <math.h>
#include <string.h>

#define SAMPLE_HZ_MIN 10.0f
#define SAMPLE_HZ_MAX 400.0f
#define STILL_WINDOW_S 2.0f
#define FORWARD_LEARN_S 1.5f   /* accumulated time of usable acceleration */
#define GFORCE_CUTOFF_HZ 5.0f
#define GFORCE_TRAIL_S 3.0f     /* fading line length */
#define PEAK_HOLD_S 60.0f       /* peaks expire after 1 min without a new record */

static void start_calibration(motion_pipeline_t *p)
{
    p->state = MOTION_STATE_CALIBRATING;
    p->frame.valid = false;
    p->still_rejected = false;
    /* Block length was validated in init; cannot fail here. */
    (void)motion_still_init(&p->still, (uint32_t)(p->sample_hz * STILL_WINDOW_S));
}

static void start_forward_learning(motion_pipeline_t *p)
{
    p->state = MOTION_STATE_LEARN_FORWARD;
    motion_forward_init(&p->forward, (uint32_t)(p->sample_hz * FORWARD_LEARN_S));
}

bool motion_pipeline_init(motion_pipeline_t *p, float sample_hz, const motion_calibration_t *saved)
{
    if (!p) {
        return false;
    }
    memset(p, 0, sizeof(*p));
    if (!(sample_hz >= SAMPLE_HZ_MIN && sample_hz <= SAMPLE_HZ_MAX)) {
        return false;
    }
    p->sample_hz = sample_hz;
    if (!motion_gforce_init(&p->gforce, GFORCE_CUTOFF_HZ, GFORCE_TRAIL_S, PEAK_HOLD_S)
            || !motion_chrono_init(&p->chrono, sample_hz, NULL)) {
        return false;
    }
    motion_compass_init(&p->compass, NULL);
    motion_tilt_init(&p->tilt, NULL);
    /* A saved yaw outside what forward learning can produce comes from an older
     * firmware or corruption: recalibrate rather than trust it. */
    const bool saved_ok = saved && fabsf(saved->yaw_rad) <= MOTION_FORWARD_MAX_YAW_RAD + 1e-3f;
    if (saved_ok && motion_frame_from_gravity(&saved->gravity, saved->yaw_rad, &p->frame)) {
        p->calib = *saved;
        p->state = MOTION_STATE_READY;
        return true;
    }
    start_calibration(p);
    return true;
}

static void push_calibrating(motion_pipeline_t *p, motion_vec3_t a, motion_vec3_t gyro)
{
    if (!motion_still_push(&p->still, a, gyro)) {
        return;
    }
    if (!motion_still_is_still(&p->still)) {
        p->still_rejected = true;
        return; /* a new block starts automatically */
    }
    const motion_vec3_t g = motion_still_mean(&p->still);
    if (!motion_frame_from_gravity(&g, 0.0f, &p->frame)) {
        p->still_rejected = true;
        return;
    }
    p->calib.gravity = g;
    p->calib.yaw_rad = 0.0f;
    p->still_rejected = false;
    start_forward_learning(p);
}

static void push_learning(motion_pipeline_t *p, motion_vec3_t car_a, motion_vec3_t gyro)
{
    const float yaw_rate = motion_frame_apply(&p->frame, gyro).z;
    motion_forward_push(&p->forward, car_a, yaw_rate);
    if (motion_forward_progress(&p->forward) < 1.0f) {
        return;
    }
    float yaw = 0.0f;
    if (!motion_forward_result(&p->forward, &yaw)
            || !motion_frame_from_gravity(&p->calib.gravity, yaw, &p->frame)) {
        start_forward_learning(p); /* inconsistent votes: try again */
        return;
    }
    p->calib.yaw_rad = yaw;
    p->state = MOTION_STATE_READY;
    p->calib_changed = true;
    motion_compass_invalidate(&p->compass); /* new frame: the old turn no longer applies */
    motion_chrono_reset(&p->chrono);
    motion_tilt_reset(&p->tilt);            /* the new frame is level by definition */
    motion_gforce_reset_peaks(&p->gforce); /* peaks from the provisional frame are wrong */
}

void motion_pipeline_push(motion_pipeline_t *p, motion_vec3_t a, motion_vec3_t gyro, float dt_s)
{
    if (!p || p->sample_hz <= 0.0f) {
        return;
    }
    if (p->state == MOTION_STATE_CALIBRATING) {
        push_calibrating(p, a, gyro);
        return;
    }
    const motion_vec3_t car_a = motion_frame_apply(&p->frame, a);
    if (p->state == MOTION_STATE_LEARN_FORWARD) {
        /* The inclinometer already works in the provisional frame (screen
         * facing the driver); it restarts when the forward axis is learned. */
        motion_tilt_push(&p->tilt, car_a, motion_frame_apply(&p->frame, gyro), dt_s);
        push_learning(p, car_a, gyro);
    } else {
        /* Chrono and inclinometer need the final frame (forward axis known). */
        const motion_vec3_t car_g = motion_frame_apply(&p->frame, gyro);
        motion_chrono_push(&p->chrono, car_a, car_g, dt_s);
        motion_tilt_push(&p->tilt, car_a, car_g, dt_s);
    }
    motion_gforce_update(&p->gforce, car_a, dt_s);
}

void motion_pipeline_restore(motion_pipeline_t *p, const motion_compass_cal_t *compass,
                             const motion_chrono_records_t *records)
{
    if (!p || p->sample_hz <= 0.0f) {
        return;
    }
    if (compass && p->state == MOTION_STATE_READY) {
        motion_compass_init(&p->compass, compass);
    }
    if (records) {
        (void)motion_chrono_init(&p->chrono, p->sample_hz, records);
    }
}

void motion_pipeline_restore_tilt_zero(motion_pipeline_t *p, const motion_tilt_zero_t *zero)
{
    if (p && zero && p->state == MOTION_STATE_READY) {
        motion_tilt_init(&p->tilt, zero);
    }
}

void motion_pipeline_tilt_view(const motion_pipeline_t *p, motion_tilt_view_t *out)
{
    if (!p || p->state == MOTION_STATE_CALIBRATING) {
        motion_tilt_view(NULL, out);
        return;
    }
    motion_tilt_view(&p->tilt, out);
}

void motion_pipeline_tilt_reset_max(motion_pipeline_t *p)
{
    if (p) {
        motion_tilt_reset_max(&p->tilt);
    }
}

void motion_pipeline_tilt_set_zero(motion_pipeline_t *p)
{
    if (p && p->state == MOTION_STATE_READY) {
        motion_tilt_set_zero(&p->tilt);
    }
}

bool motion_pipeline_take_tilt_zero(motion_pipeline_t *p, motion_tilt_zero_t *out)
{
    return p && motion_tilt_take_zero(&p->tilt, out);
}

void motion_pipeline_push_mag(motion_pipeline_t *p, motion_vec3_t mag_ut, float dt_s)
{
    if (!p || p->state != MOTION_STATE_READY) {
        return;
    }
    const motion_vec3_t car = motion_frame_apply(&p->frame, mag_ut);
    motion_compass_push(&p->compass, car.x, car.y, dt_s);
}

void motion_pipeline_compass_calibrate(motion_pipeline_t *p, bool start)
{
    if (!p) {
        return;
    }
    if (start) {
        motion_compass_start_calibration(&p->compass);
    } else {
        motion_compass_cancel_calibration(&p->compass);
    }
}

void motion_pipeline_compass_align(motion_pipeline_t *p)
{
    if (p) {
        (void)motion_compass_align_north(&p->compass);
    }
}

void motion_pipeline_compass_view(const motion_pipeline_t *p, motion_compass_view_t *out)
{
    motion_compass_view(p ? &p->compass : NULL, out);
}

bool motion_pipeline_take_compass_calibration(motion_pipeline_t *p, motion_compass_cal_t *out)
{
    return p && motion_compass_take_calibration(&p->compass, out);
}

void motion_pipeline_chrono_dismiss(motion_pipeline_t *p)
{
    if (p) {
        motion_chrono_dismiss(&p->chrono);
    }
}

void motion_pipeline_chrono_clear_records(motion_pipeline_t *p)
{
    if (p) {
        motion_chrono_clear_records(&p->chrono);
    }
}

void motion_pipeline_chrono_view(const motion_pipeline_t *p, motion_chrono_view_t *out)
{
    motion_chrono_view(p ? &p->chrono : NULL, out);
}

bool motion_pipeline_take_chrono_records(motion_pipeline_t *p, motion_chrono_records_t *out)
{
    return p && motion_chrono_take_records(&p->chrono, out);
}

void motion_pipeline_recalibrate(motion_pipeline_t *p)
{
    if (!p || p->sample_hz <= 0.0f) {
        return;
    }
    motion_gforce_reset_peaks(&p->gforce);
    motion_chrono_reset(&p->chrono);
    start_calibration(p);
}

void motion_pipeline_reset_peaks(motion_pipeline_t *p)
{
    if (p) {
        motion_gforce_reset_peaks(&p->gforce);
    }
}

void motion_pipeline_status(const motion_pipeline_t *p, motion_status_t *out)
{
    if (!out) {
        return;
    }
    memset(out, 0, sizeof(*out));
    if (!p) {
        return;
    }
    out->state = p->state;
    out->still_rejected = p->still_rejected;
    if (p->state == MOTION_STATE_CALIBRATING && p->still.block_len > 0) {
        out->progress = (float)p->still.count / (float)p->still.block_len;
    } else if (p->state == MOTION_STATE_LEARN_FORWARD) {
        out->progress = motion_forward_progress(&p->forward);
    } else {
        out->progress = 1.0f;
    }
}

void motion_pipeline_view(const motion_pipeline_t *p, motion_gforce_view_t *out)
{
    if (!p || !p->frame.valid) {
        motion_gforce_view(NULL, out);
        return;
    }
    motion_gforce_view(&p->gforce, out);
}

bool motion_pipeline_take_calibration(motion_pipeline_t *p, motion_calibration_t *out)
{
    if (!p || !out || !p->calib_changed) {
        return false;
    }
    *out = p->calib;
    p->calib_changed = false;
    return true;
}
