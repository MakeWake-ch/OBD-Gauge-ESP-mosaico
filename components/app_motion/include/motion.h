// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/*
 * Portable motion math for the gauge: no ESP-IDF, FreeRTOS or BSP dependency,
 * so the same code runs on the device, in the simulator and in host tests.
 * Contracts (units, ownership, threading) are detailed in README.md.
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Accelerations are in g, angular rates in degrees per second. */
typedef struct {
    float x;
    float y;
    float z;
} motion_vec3_t;

/* ---------------------------------------------------------------------------
 * Mounting frame: rotation from the sensor frame to the car frame.
 * Car frame: X = right, Y = forward, Z = up (right-handed).
 * ------------------------------------------------------------------------- */
typedef struct {
    float row[3][3]; /* car = row * sensor */
    bool valid;
} motion_frame_t;

/*
 * Builds the car frame from the gravity reaction measured at rest (the
 * accelerometer reads about +1 g pointing up) and a yaw correction in radians
 * (counter-clockwise seen from above). With yaw 0 the forward axis is the back
 * of the screen (-Z sensor), or the top of the screen (+Y) when lying flat.
 * Returns false and leaves *out invalid when gravity is not plausible.
 */
bool motion_frame_from_gravity(const motion_vec3_t *gravity, float yaw_rad, motion_frame_t *out);
motion_vec3_t motion_frame_apply(const motion_frame_t *frame, motion_vec3_t sensor);

/* ---------------------------------------------------------------------------
 * Stillness detector: evaluates consecutive blocks of samples. A block is still
 * when the accelerometer noise, rotation rate and gravity norm are all small.
 * ------------------------------------------------------------------------- */
#define MOTION_STILL_BLOCK_MAX 400u

typedef struct {
    uint32_t block_len;
    uint32_t count;
    motion_vec3_t sum;
    motion_vec3_t sum_sq;
    float gyro_max_dps;
    motion_vec3_t last_mean; /* mean of the last still block */
    bool last_still;
} motion_still_t;

/* block_len: samples per decision (for example 200 at 100 Hz = 2 s). */
bool motion_still_init(motion_still_t *still, uint32_t block_len);
/* Returns true when this sample completed a block; read the result with
 * motion_still_is_still() and the mean gravity with motion_still_mean(). */
bool motion_still_push(motion_still_t *still, motion_vec3_t accel_g, motion_vec3_t gyro_dps);
bool motion_still_is_still(const motion_still_t *still);
motion_vec3_t motion_still_mean(const motion_still_t *still);

/* ---------------------------------------------------------------------------
 * Forward-direction learning: while the driver accelerates gently in a straight
 * line, the horizontal acceleration points forward. Samples are expressed in a
 * provisional car frame (yaw 0); the result is the yaw correction to apply.
 * ------------------------------------------------------------------------- */
/* Largest yaw correction forward learning can produce (50 deg). */
#define MOTION_FORWARD_MAX_YAW_RAD 0.8727f

typedef struct {
    float sum_right;
    float sum_forward;
    uint32_t accepted;
    uint32_t required;
} motion_forward_t;

void motion_forward_init(motion_forward_t *learn, uint32_t required_samples);
/* Feed car-frame acceleration (provisional frame) and yaw rate. Ignored when
 * acceleration is too weak, the car is turning, or the acceleration points
 * more than 50 deg away from the provisional forward axis (braking, reverse).
 * The learned yaw is thus bounded to +/-50 deg. */
void motion_forward_push(motion_forward_t *learn, motion_vec3_t car_accel_g, float yaw_rate_dps);
float motion_forward_progress(const motion_forward_t *learn); /* 0..1 */
/* Returns true and the yaw correction once enough consistent samples exist. */
bool motion_forward_result(const motion_forward_t *learn, float *yaw_rad);

/* ---------------------------------------------------------------------------
 * G-force processing for the display.
 * Display convention (confirmed design): the dot follows the inertial force
 * felt by the occupants. Braking moves it up, a left turn moves it right.
 * ------------------------------------------------------------------------- */
/* Trail history for the fading line: 64 points over the trail duration. */
#define MOTION_TRAIL_LEN 64u

typedef enum {
    MOTION_PEAK_UP = 0,   /* braking */
    MOTION_PEAK_DOWN,     /* acceleration */
    MOTION_PEAK_LEFT,     /* right turn */
    MOTION_PEAK_RIGHT,    /* left turn */
    MOTION_PEAK_COUNT,
} motion_peak_dir_t;

typedef struct {
    float dot_x;              /* g, positive = right on screen */
    float dot_y;              /* g, positive = up on screen */
    float lateral_g;          /* |lateral| */
    float longitudinal_g;     /* signed: positive = accelerating, negative = braking */
    float total_g;            /* horizontal norm */
    float peak[MOTION_PEAK_COUNT];
    float scale_g;            /* outer ring value: 1.0 or 1.5 */
    uint32_t trail_count;     /* valid entries, oldest first */
    float trail_x[MOTION_TRAIL_LEN];
    float trail_y[MOTION_TRAIL_LEN];
} motion_gforce_view_t;

typedef struct {
    float cutoff_hz;
    float filt_x;
    float filt_y;
    bool primed;
    float peak[MOTION_PEAK_COUNT];
    float peak_age_s[MOTION_PEAK_COUNT]; /* time since each peak was last raised */
    float peak_hold_s;
    float scale_g;
    float trail_period_s;
    float trail_elapsed_s;
    uint32_t trail_head;
    uint32_t trail_count;
    float trail_x[MOTION_TRAIL_LEN];
    float trail_y[MOTION_TRAIL_LEN];
} motion_gforce_t;

/*
 * cutoff_hz: low-pass corner (about 5 Hz); trail_s: trail duration;
 * peak_hold_s: a peak not exceeded for this long falls back to the current
 * value (peaks never persist: RAM only, cleared by init/reboot).
 */
bool motion_gforce_init(motion_gforce_t *gf, float cutoff_hz, float trail_s, float peak_hold_s);
/* car_accel_g: acceleration in the car frame; dt_s: time since last sample. */
void motion_gforce_update(motion_gforce_t *gf, motion_vec3_t car_accel_g, float dt_s);
void motion_gforce_reset_peaks(motion_gforce_t *gf);
void motion_gforce_view(const motion_gforce_t *gf, motion_gforce_view_t *out);

#ifdef __cplusplus
}
#endif
