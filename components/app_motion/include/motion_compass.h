// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/*
 * Portable compass: hard/soft-iron calibration from one full turn of the car,
 * heading and a field-quality indicator. Input is the horizontal magnetic
 * field already expressed in the car frame (X right, Y forward), so tilt is
 * compensated by the fixed mounting frame (see motion.h). The board magnets
 * and the car body are fixed relative to the sensor: they appear as a constant
 * offset (hard iron) plus a mild ellipse distortion (soft iron) in that plane.
 *
 * A rotation of the field by nearby ferromagnetic parts (the board magnets)
 * cannot be seen in the turn: after the turn the driver points the car (or
 * the top edge of the board lying flat) to the north and confirms, which
 * stores a fixed north offset with the calibration.
 *
 * Not thread-safe: one owner (the sensor task), copies published to the UI.
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MOTION_COMPASS_SECTORS 36u        /* 10 deg sectors of the calibration ring */
#define MOTION_COMPASS_MAX_POINTS 256u
#define MOTION_COMPASS_STEADY_LEN 16u      /* heading history for the steadiness test */

/* Persistable calibration: corrected = soft * (field - center). */
typedef struct {
    float center[2];   /* uT, car-frame X/Y */
    float soft[2][2];
    float radius_ut;   /* horizontal field strength after correction */
    float north_deg;   /* added to the corrected heading (north alignment) */
} motion_compass_cal_t;

typedef enum {
    MOTION_COMPASS_UNCALIBRATED = 0, /* calibration cancelled, none stored */
    MOTION_COMPASS_CALIBRATING,      /* collecting a full turn */
    MOTION_COMPASS_ALIGNING,         /* turn done: waiting for "pointing north" */
    MOTION_COMPASS_READY,
} motion_compass_state_t;

typedef enum {
    MOTION_COMPASS_QUALITY_NONE = 0, /* no heading */
    MOTION_COMPASS_QUALITY_DISTURBED,
    MOTION_COMPASS_QUALITY_FAIR,
    MOTION_COMPASS_QUALITY_GOOD,
} motion_compass_quality_t;

typedef struct {
    motion_compass_state_t state;
    bool heading_valid;
    float heading_deg;        /* 0..<360, clockwise from magnetic north */
    motion_compass_quality_t quality;
    float progress;           /* calibration, 0..1 */
    uint64_t sectors;         /* bit i: sector [10i, 10i+10) deg covered */
    bool fit_failed;          /* last full turn was rejected: drive another one */
    bool steady;              /* heading not turning: the north can be confirmed */
} motion_compass_view_t;

typedef struct {
    motion_compass_state_t state;
    motion_compass_cal_t cal;
    motion_compass_cal_t prev_cal;   /* restored if the alignment is cancelled */
    bool has_prev;
    bool has_cal;
    bool cal_changed;
    bool fit_failed;
    /* heading */
    bool primed;
    float filt[2];       /* low-passed corrected field */
    float filt_norm;     /* low-passed |corrected| */
    /* Heading history (newest at hist_head - 1) to measure the drift over
     * about one second: sample-to-sample differences are dominated by noise. */
    float hist_deg[MOTION_COMPASS_STEADY_LEN];
    float hist_dt[MOTION_COMPASS_STEADY_LEN];
    uint32_t hist_head;
    uint32_t hist_count;
    /* calibration samples */
    uint32_t count;
    uint32_t head;
    float px[MOTION_COMPASS_MAX_POINTS];
    float py[MOTION_COMPASS_MAX_POINTS];
    float last[2];
    uint64_t sectors;
} motion_compass_t;

bool motion_compass_cal_valid(const motion_compass_cal_t *cal);
/* saved: previous calibration or NULL (then calibration starts at once). */
void motion_compass_init(motion_compass_t *c, const motion_compass_cal_t *saved);
void motion_compass_start_calibration(motion_compass_t *c);
/* Back to the previous calibration (READY) or UNCALIBRATED. Works while
 * collecting the turn or waiting for the north alignment. */
void motion_compass_cancel_calibration(motion_compass_t *c);
/* ALIGNING: the car points to the north now. Stores the offset, READY.
 * Returns false (no change) when not aligning, no heading yet, or the heading
 * is still turning (the filter lag would bias the offset). */
bool motion_compass_align_north(motion_compass_t *c);
/* Mounting frame changed: the calibration plane is different, start over. */
void motion_compass_invalidate(motion_compass_t *c);
/* Horizontal field in the car frame (uT) and time since the previous sample. */
void motion_compass_push(motion_compass_t *c, float right_ut, float forward_ut, float dt_s);
void motion_compass_view(const motion_compass_t *c, motion_compass_view_t *out);
/* Returns true once after each completed calibration (turn + alignment). */
bool motion_compass_take_calibration(motion_compass_t *c, motion_compass_cal_t *out);

/* Ellipse fit used by the calibration (exposed for tests). Returns false
 * when the points do not describe a plausible, well-conditioned ellipse. */
bool motion_compass_fit(const float *xs, const float *ys, uint32_t n, motion_compass_cal_t *out);

/* Heading in degrees (0..<360, clockwise) of the car for a corrected field. */
float motion_compass_heading_deg(float right, float forward);

#ifdef __cplusplus
}
#endif
