// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/*
 * Calibration state machine + G-force processing fed with raw IMU samples.
 * Portable (no RTOS): the device sensor task and the simulator both drive it.
 * Not thread-safe; the owner serializes access (see README.md).
 */

#include "motion.h"
#include "motion_chrono.h"
#include "motion_compass.h"
#include "motion_tilt.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MOTION_STATE_CALIBRATING = 0, /* waiting for 2 s of stillness */
    MOTION_STATE_LEARN_FORWARD,   /* gravity known; waiting for a gentle straight acceleration */
    MOTION_STATE_READY,
} motion_state_t;

/* Persistable calibration (stored in NVS by the device adapter). */
typedef struct {
    motion_vec3_t gravity; /* sensor-frame gravity reaction at rest, g */
    float yaw_rad;         /* forward correction, see motion_frame_from_gravity() */
} motion_calibration_t;

typedef struct {
    motion_state_t state;
    float progress;        /* 0..1 within the current calibration step */
    bool still_rejected;   /* last stillness block failed: ask to keep the car still */
} motion_status_t;

typedef struct {
    float sample_hz;
    motion_state_t state;
    motion_calibration_t calib;
    motion_frame_t frame;
    motion_still_t still;
    motion_forward_t forward;
    motion_gforce_t gforce;
    motion_compass_t compass;
    motion_chrono_t chrono;
    motion_tilt_t tilt;
    bool still_rejected;
    bool calib_changed;
} motion_pipeline_t;

/*
 * sample_hz: nominal IMU rate (10..400). saved: previous calibration or NULL.
 * A valid saved calibration starts READY; otherwise calibration starts at once.
 */
bool motion_pipeline_init(motion_pipeline_t *p, float sample_hz, const motion_calibration_t *saved);
/*
 * Restores persisted compass calibration and chrono records after init.
 * The compass calibration is only meaningful in the mounting frame it was
 * made in: pass it only when it was saved with the same motion calibration.
 * Either pointer may be NULL.
 */
void motion_pipeline_restore(motion_pipeline_t *p, const motion_compass_cal_t *compass,
                             const motion_chrono_records_t *records);
/* Restores the inclinometer zero (same mounting-frame rule as the compass). */
void motion_pipeline_restore_tilt_zero(motion_pipeline_t *p, const motion_tilt_zero_t *zero);
/* Feeds one sample. dt_s is the measured time since the previous sample. */
void motion_pipeline_push(motion_pipeline_t *p, motion_vec3_t accel_g, motion_vec3_t gyro_dps, float dt_s);
/* Restarts the full calibration (gravity then forward). */
void motion_pipeline_recalibrate(motion_pipeline_t *p);
void motion_pipeline_reset_peaks(motion_pipeline_t *p);
void motion_pipeline_status(const motion_pipeline_t *p, motion_status_t *out);
/* G-force view; all zero (scale 1 g) while no mounting frame is known. */
void motion_pipeline_view(const motion_pipeline_t *p, motion_gforce_view_t *out);
/* Returns true once after each completed calibration, with the value to persist. */
bool motion_pipeline_take_calibration(motion_pipeline_t *p, motion_calibration_t *out);

/* Magnetic field in the IMU sensor frame (uT), about 10 Hz. Ignored until the
 * mounting frame is fully known (READY). */
void motion_pipeline_push_mag(motion_pipeline_t *p, motion_vec3_t mag_ut, float dt_s);
void motion_pipeline_compass_calibrate(motion_pipeline_t *p, bool start);
/* Confirms that the car points to the north (end of the compass calibration). */
void motion_pipeline_compass_align(motion_pipeline_t *p);
void motion_pipeline_compass_view(const motion_pipeline_t *p, motion_compass_view_t *out);
bool motion_pipeline_take_compass_calibration(motion_pipeline_t *p, motion_compass_cal_t *out);

/* Available from the gravity step on (provisional frame while the forward
 * axis is being learned); empty while calibrating the gravity. */
void motion_pipeline_tilt_view(const motion_pipeline_t *p, motion_tilt_view_t *out);
void motion_pipeline_tilt_reset_max(motion_pipeline_t *p);
/* The car stands on flat ground: current angles become zero. */
void motion_pipeline_tilt_set_zero(motion_pipeline_t *p);
bool motion_pipeline_take_tilt_zero(motion_pipeline_t *p, motion_tilt_zero_t *out);

void motion_pipeline_chrono_dismiss(motion_pipeline_t *p);
void motion_pipeline_chrono_clear_records(motion_pipeline_t *p);
void motion_pipeline_chrono_view(const motion_pipeline_t *p, motion_chrono_view_t *out);
bool motion_pipeline_take_chrono_records(motion_pipeline_t *p, motion_chrono_records_t *out);

#ifdef __cplusplus
}
#endif
