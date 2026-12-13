// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/*
 * Estimated 0-100 km/h and 100-0 km/h timer from the IMU alone (no GPS/OBD).
 *
 * 0-100: armed automatically while the car is stationary. The longitudinal
 * offset measured at rest (road slope + sensor bias) is removed, the pitch
 * change during the run is tracked with the gyroscope, and the corrected
 * acceleration is integrated until 100 km/h.
 *
 * 100-0: every time the car comes to rest, the buffered samples are
 * integrated backwards from the stop (speed known to be 0 there). If one
 * continuous braking started above 100 km/h, its time and distance from
 * 100 km/h are reported.
 *
 * Results are estimates; the margin shown comes from the residual sensor
 * offset over the run duration. Pitch/roll rates faster than a car body
 * can produce (board handled or loose mount) cancel a run and void a braking, since the
 * fixed-mount gravity correction no longer holds.
 * Not thread-safe: one owner (sensor task).
 */

#include <stdbool.h>
#include <stdint.h>

#include "motion.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOTION_CHRONO_RING 2500u    /* 25 s at 100 Hz for the backward pass */
#define MOTION_CHRONO_RECORDS 3u

typedef enum {
    MOTION_CHRONO_WAITING = 0, /* car moving: stop to arm */
    MOTION_CHRONO_READY,       /* stationary: starts on acceleration */
    MOTION_CHRONO_RUNNING,
    MOTION_CHRONO_RESULT,
} motion_chrono_state_t;

typedef enum {
    MOTION_CHRONO_0_100 = 0,
    MOTION_CHRONO_100_0,
} motion_chrono_kind_t;

typedef struct {
    motion_chrono_kind_t kind;
    float time_s;
    float margin_s;     /* +/- estimate */
    float distance_m;   /* 100-0 only */
    bool record;        /* new best time */
} motion_chrono_result_t;

/* Best times, ascending; 0 = empty slot. Persisted by the owner. */
typedef struct {
    float best_0_100[MOTION_CHRONO_RECORDS];
    float best_100_0[MOTION_CHRONO_RECORDS];
    float dist_100_0[MOTION_CHRONO_RECORDS];
} motion_chrono_records_t;

typedef struct {
    motion_chrono_state_t state;
    float elapsed_s;      /* RUNNING */
    float speed_kmh;      /* RUNNING, estimated */
    motion_chrono_result_t result; /* RESULT */
    motion_chrono_records_t records;
} motion_chrono_view_t;

typedef struct {
    float a;     /* longitudinal acceleration, g (car frame, raw) */
    float pitch; /* pitch rate, deg/s (car frame) */
    float rot;   /* pitch + roll rate norm, deg/s */
    float dt;
} motion_chrono_sample_t;

typedef struct {
    float sample_hz;
    motion_chrono_state_t state;
    /* stillness */
    uint32_t block_len;
    uint32_t block_n;
    float block_sum, block_sum_sq;       /* low-passed longitudinal */
    float block_sum_z, block_sum_sq_z;   /* low-passed vertical (body motion) */
    float block_gyro_max;
    uint32_t quiet_blocks;
    bool stationary;
    float lp_a;         /* low-passed longitudinal accel */
    float lp_z;         /* low-passed vertical accel */
    float lp_gyro;      /* low-passed gyro norm */
    bool lp_primed;
    /* rest references */
    float bias_a;
    float bias_pitch;
    /* run */
    uint32_t above;     /* consecutive samples above the start threshold */
    float elapsed_s;
    float speed_ms;
    float pitch_deg;
    float accel_ms2;    /* smoothed corrected acceleration */
    /* result */
    motion_chrono_result_t result;
    float result_age_s;
    motion_chrono_records_t records;
    bool records_changed;
    /* history for bias and backward integration (ring, oldest overwritten) */
    uint32_t ring_head;
    uint32_t ring_count;
    motion_chrono_sample_t ring[MOTION_CHRONO_RING];
} motion_chrono_t;

bool motion_chrono_init(motion_chrono_t *c, float sample_hz, const motion_chrono_records_t *saved);
/* Car-frame acceleration (g), car-frame rotation rate (deg/s), time step (s). */
void motion_chrono_push(motion_chrono_t *c, motion_vec3_t car_accel_g, motion_vec3_t car_gyro_dps,
                        float dt_s);
/* AI button: cancels a run or dismisses a result. */
void motion_chrono_dismiss(motion_chrono_t *c);
/* Erases the best times (user request); reported by take_records. */
void motion_chrono_clear_records(motion_chrono_t *c);
/* Mounting changed: drop the run and the history (not the records). */
void motion_chrono_reset(motion_chrono_t *c);
void motion_chrono_view(const motion_chrono_t *c, motion_chrono_view_t *out);
/* Returns true once after the records changed. */
bool motion_chrono_take_records(motion_chrono_t *c, motion_chrono_records_t *out);

#ifdef __cplusplus
}
#endif
