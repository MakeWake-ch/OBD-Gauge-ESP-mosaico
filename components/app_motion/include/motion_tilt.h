// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/*
 * Inclinometer: pitch (nose up > 0) and roll (right side down > 0) of the car,
 * in degrees, from the car-frame IMU samples.
 *
 * Complementary filter: the gyroscope follows every change (insensitive to
 * accelerations), the accelerometer slowly removes the gyro drift. While the
 * car is stationary the accelerometer is trusted quickly and the gyro bias is
 * learned. While driving, an accelerometer angle that disagrees by more than
 * a few degrees (acceleration, braking, turn) is ignored, so a long
 * acceleration does not read as a slope; small disagreements (drift) are
 * corrected slowly.
 *
 * The angles are only reported (valid) once the filter has converged during
 * a stop: at power-up or after a mounting calibration made while driving,
 * the screen shows "--" until the car stands still for a moment.
 *
 * Angles are relative to the mounting calibration (the car was level when
 * the mounting was calibrated) plus a user "zero" taken on flat ground.
 * Not thread-safe: one owner (sensor task).
 */

#include <stdbool.h>
#include <stdint.h>

#include "motion.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MOTION_TILT_LEVEL_OK = 0,
    MOTION_TILT_LEVEL_WARN,     /* roll >= 15 deg, slope >= 25 % */
    MOTION_TILT_LEVEL_DANGER,   /* roll >= 25 deg, slope >= 40 % */
} motion_tilt_level_t;

/* Persisted user zero (angles read on flat ground). */
typedef struct {
    float pitch_deg;
    float roll_deg;
} motion_tilt_zero_t;

typedef struct {
    bool valid;               /* converged at least once during a stop */
    bool primed;              /* samples received (valid may still be false) */
    float pitch_deg;          /* nose up > 0 */
    float roll_deg;           /* right side down > 0 */
    float slope_pct;          /* |tan(pitch)| * 100 */
    motion_tilt_level_t pitch_level;
    motion_tilt_level_t roll_level;
    float max_up, max_down;   /* deg, >= 0 */
    float max_left, max_right;
} motion_tilt_view_t;

typedef struct {
    bool primed;
    float pitch, roll;        /* deg, before the user zero */
    float bias_x, bias_y;     /* gyro bias, deg/s */
    float lp[3];              /* low-passed acceleration, g (engine vibration removed) */
    float lp_gyro;            /* low-passed gyro norm, deg/s */
    /* Stationary detection: consecutive 0.5 s blocks with the same mean. */
    float blk_s;
    uint32_t blk_n;
    float blk_sum[3];
    float blk_sum_sq[3];      /* within-block variance: road body motion */
    float blk_gyro_max;
    float prev_mean[3];
    bool have_prev;
    uint32_t quiet_blocks;
    bool converged;
    motion_tilt_zero_t zero;
    bool zero_changed;
    float max_up, max_down, max_left, max_right;
} motion_tilt_t;

void motion_tilt_init(motion_tilt_t *t, const motion_tilt_zero_t *zero);
/* Car-frame acceleration (g) and rotation rate (deg/s), time step (s). */
void motion_tilt_push(motion_tilt_t *t, motion_vec3_t car_accel_g, motion_vec3_t car_gyro_dps, float dt_s);
void motion_tilt_reset_max(motion_tilt_t *t);
/* The car stands on flat ground now: the current angles become zero. */
void motion_tilt_set_zero(motion_tilt_t *t);
/* Mounting changed: the filter and the user zero restart. */
void motion_tilt_reset(motion_tilt_t *t);
void motion_tilt_view(const motion_tilt_t *t, motion_tilt_view_t *out);
/* Returns true once after the zero changed (to persist). */
bool motion_tilt_take_zero(motion_tilt_t *t, motion_tilt_zero_t *out);

#ifdef __cplusplus
}
#endif
