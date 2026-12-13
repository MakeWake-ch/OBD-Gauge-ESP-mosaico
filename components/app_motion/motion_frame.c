// SPDX-License-Identifier: GPL-3.0-or-later
/* Mounting frame, stillness detection and forward learning. */

#include "motion.h"

#include <math.h>
#include <string.h>

/* Gravity norm accepted for calibration, in g. */
#define GRAVITY_MIN_G 0.85f
#define GRAVITY_MAX_G 1.15f
/* Below this horizontal length the candidate forward axis is degenerate. */
#define FORWARD_MIN_PROJECTION 0.35f
/* Stillness limits: per-axis standard deviation and peak rotation rate. */
#define STILL_ACCEL_STD_MAX_G 0.02f
#define STILL_GYRO_MAX_DPS 3.0f
/* Forward learning: minimum horizontal acceleration and maximum yaw rate. */
#define FORWARD_ACCEL_MIN_G 0.08f
#define FORWARD_YAW_RATE_MAX_DPS 4.0f
/* Accumulated direction must be consistent: |mean vector| / mean |sample|. */
#define FORWARD_CONSISTENCY_MIN 0.85f
/* Only accelerations within +/-50 deg of the assumed forward axis vote:
 * braking (and accelerating in reverse) point backwards and are ignored, so
 * reversing out of a parking space cannot teach a flipped direction. The
 * learned yaw is therefore bounded to +/-50 deg around the mounting
 * assumption (screen facing the driver, or flat with its top edge forward). */
#define FORWARD_MIN_COS 0.6428f   /* cos(50 deg) */

static float vec_dot(motion_vec3_t a, motion_vec3_t b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static motion_vec3_t vec_scale(motion_vec3_t a, float k)
{
    return (motion_vec3_t) {a.x * k, a.y * k, a.z * k};
}

static motion_vec3_t vec_sub(motion_vec3_t a, motion_vec3_t b)
{
    return (motion_vec3_t) {a.x - b.x, a.y - b.y, a.z - b.z};
}

static motion_vec3_t vec_add(motion_vec3_t a, motion_vec3_t b)
{
    return (motion_vec3_t) {a.x + b.x, a.y + b.y, a.z + b.z};
}

static motion_vec3_t vec_cross(motion_vec3_t a, motion_vec3_t b)
{
    return (motion_vec3_t) {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    };
}

static float vec_norm(motion_vec3_t a)
{
    return sqrtf(vec_dot(a, a));
}

/* Component of candidate perpendicular to up, normalized; length before
 * normalization is returned through *len. */
static motion_vec3_t horizontal_unit(motion_vec3_t candidate, motion_vec3_t up, float *len)
{
    const motion_vec3_t h = vec_sub(candidate, vec_scale(up, vec_dot(candidate, up)));
    *len = vec_norm(h);
    return *len > 0.0f ? vec_scale(h, 1.0f / *len) : h;
}

bool motion_frame_from_gravity(const motion_vec3_t *gravity, float yaw_rad, motion_frame_t *out)
{
    if (!out) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    if (!gravity || !isfinite(yaw_rad)) {
        return false;
    }
    const float g = vec_norm(*gravity);
    if (!isfinite(g) || g < GRAVITY_MIN_G || g > GRAVITY_MAX_G) {
        return false;
    }
    const motion_vec3_t up = vec_scale(*gravity, 1.0f / g);

    /* Screen facing the driver: the back of the board points forward. */
    float len = 0.0f;
    motion_vec3_t fwd = horizontal_unit((motion_vec3_t) {0.0f, 0.0f, -1.0f}, up, &len);
    if (len < FORWARD_MIN_PROJECTION) {
        /* Lying flat: the top edge of the screen points forward. */
        fwd = horizontal_unit((motion_vec3_t) {0.0f, 1.0f, 0.0f}, up, &len);
        if (len < FORWARD_MIN_PROJECTION) {
            return false; /* unreachable for a unit up vector, kept defensive */
        }
    }

    /* Rotate counter-clockwise about up (Rodrigues, fwd is perpendicular to up). */
    const float c = cosf(yaw_rad);
    const float s = sinf(yaw_rad);
    fwd = vec_add(vec_scale(fwd, c), vec_scale(vec_cross(up, fwd), s));
    const motion_vec3_t right = vec_cross(fwd, up);

    const motion_vec3_t rows[3] = {right, fwd, up};
    for (int i = 0; i < 3; ++i) {
        out->row[i][0] = rows[i].x;
        out->row[i][1] = rows[i].y;
        out->row[i][2] = rows[i].z;
    }
    out->valid = true;
    return true;
}

motion_vec3_t motion_frame_apply(const motion_frame_t *frame, motion_vec3_t v)
{
    if (!frame || !frame->valid) {
        return (motion_vec3_t) {0.0f, 0.0f, 0.0f};
    }
    const float (*r)[3] = frame->row;
    return (motion_vec3_t) {
        r[0][0] * v.x + r[0][1] * v.y + r[0][2] * v.z,
        r[1][0] * v.x + r[1][1] * v.y + r[1][2] * v.z,
        r[2][0] * v.x + r[2][1] * v.y + r[2][2] * v.z,
    };
}

static void still_reset_block(motion_still_t *still)
{
    still->count = 0;
    still->sum = (motion_vec3_t) {0};
    still->sum_sq = (motion_vec3_t) {0};
    still->gyro_max_dps = 0.0f;
}

bool motion_still_init(motion_still_t *still, uint32_t block_len)
{
    if (!still) {
        return false;
    }
    memset(still, 0, sizeof(*still));
    if (block_len < 2 || block_len > MOTION_STILL_BLOCK_MAX) {
        return false;
    }
    still->block_len = block_len;
    return true;
}

static float axis_variance(float sum, float sum_sq, float n)
{
    const float mean = sum / n;
    const float var = sum_sq / n - mean * mean;
    return var > 0.0f ? var : 0.0f; /* rounding can make it slightly negative */
}

bool motion_still_push(motion_still_t *still, motion_vec3_t a, motion_vec3_t gyro)
{
    if (!still || still->block_len == 0) {
        return false;
    }
    if (!isfinite(a.x) || !isfinite(a.y) || !isfinite(a.z)) {
        /* A corrupt sample invalidates the block rather than poisoning it. */
        still_reset_block(still);
        still->last_still = false;
        return false;
    }
    still->sum = vec_add(still->sum, a);
    still->sum_sq = vec_add(still->sum_sq, (motion_vec3_t) {a.x * a.x, a.y * a.y, a.z * a.z});
    const float rate = vec_norm(gyro);
    if (!(rate <= still->gyro_max_dps)) { /* also catches NaN */
        still->gyro_max_dps = isfinite(rate) ? rate : INFINITY;
    }
    if (++still->count < still->block_len) {
        return false;
    }

    const float n = (float)still->count;
    const float var_max = STILL_ACCEL_STD_MAX_G * STILL_ACCEL_STD_MAX_G;
    const motion_vec3_t mean = vec_scale(still->sum, 1.0f / n);
    const float g = vec_norm(mean);
    still->last_still = axis_variance(still->sum.x, still->sum_sq.x, n) <= var_max
                        && axis_variance(still->sum.y, still->sum_sq.y, n) <= var_max
                        && axis_variance(still->sum.z, still->sum_sq.z, n) <= var_max
                        && still->gyro_max_dps <= STILL_GYRO_MAX_DPS
                        && g >= GRAVITY_MIN_G && g <= GRAVITY_MAX_G;
    if (still->last_still) {
        still->last_mean = mean;
    }
    still_reset_block(still);
    return true;
}

bool motion_still_is_still(const motion_still_t *still)
{
    return still && still->last_still;
}

motion_vec3_t motion_still_mean(const motion_still_t *still)
{
    return still ? still->last_mean : (motion_vec3_t) {0};
}

void motion_forward_init(motion_forward_t *learn, uint32_t required_samples)
{
    if (!learn) {
        return;
    }
    memset(learn, 0, sizeof(*learn));
    learn->required = required_samples > 0 ? required_samples : 1;
}

void motion_forward_push(motion_forward_t *learn, motion_vec3_t a, float yaw_rate_dps)
{
    if (!learn || learn->required == 0) {
        return;
    }
    const float h = sqrtf(a.x * a.x + a.y * a.y);
    if (!isfinite(h) || h < FORWARD_ACCEL_MIN_G || !(fabsf(yaw_rate_dps) <= FORWARD_YAW_RATE_MAX_DPS)) {
        return;
    }
    const float ux = a.x / h;
    const float uy = a.y / h;
    if (uy < FORWARD_MIN_COS) {
        return; /* braking, reversing or sideways: not a forward acceleration */
    }
    /* Unit vectors: every accepted sample votes equally for a direction. */
    learn->sum_right += ux;
    learn->sum_forward += uy;
    if (learn->accepted < UINT32_MAX) {
        learn->accepted++;
    }
}

float motion_forward_progress(const motion_forward_t *learn)
{
    if (!learn || learn->required == 0) {
        return 0.0f;
    }
    const float p = (float)learn->accepted / (float)learn->required;
    return p < 1.0f ? p : 1.0f;
}

bool motion_forward_result(const motion_forward_t *learn, float *yaw_rad)
{
    if (!learn || !yaw_rad || learn->accepted < learn->required || learn->accepted == 0) {
        return false;
    }
    const float n = (float)learn->accepted;
    const float mx = learn->sum_right / n;
    const float my = learn->sum_forward / n;
    if (sqrtf(mx * mx + my * my) < FORWARD_CONSISTENCY_MIN) {
        return false; /* directions disagree: braking/accelerating mix or turns */
    }
    /* Angle of the mean direction from +forward, counter-clockwise from above. */
    *yaw_rad = atan2f(-mx, my);
    return true;
}
