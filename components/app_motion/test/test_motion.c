// SPDX-License-Identifier: GPL-3.0-or-later
/* Host unit tests for app_motion. Build with test/CMakeLists.txt. */

#include "motion.h"
#include "motion_pipeline.h"

#include <math.h>
#include <stdio.h>

static int failures;
static int checks;

#define CHECK(cond) do { \
        ++checks; \
        if (!(cond)) { \
            ++failures; \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        } \
    } while (0)
#define CHECK_NEAR(a, b, tol) CHECK(fabsf((float)(a) - (float)(b)) <= (tol))

static const float PI = 3.14159265f;

static motion_vec3_t v3(float x, float y, float z)
{
    return (motion_vec3_t) {x, y, z};
}

/* Board standing upright, screen facing the driver: sensor +Y is up, the
 * screen normal (+Z) points backwards, so -Z points forward, +X is right. */
static void test_frame_upright(void)
{
    motion_frame_t f;
    CHECK(motion_frame_from_gravity(&(motion_vec3_t) {0, 1, 0}, 0.0f, &f));
    motion_vec3_t c = motion_frame_apply(&f, v3(0, 1, 0));
    CHECK_NEAR(c.z, 1.0f, 1e-5f);                  /* gravity -> up */
    c = motion_frame_apply(&f, v3(0, 0, -0.3f));    /* forward accel */
    CHECK_NEAR(c.y, 0.3f, 1e-5f);
    CHECK_NEAR(c.x, 0.0f, 1e-5f);
    c = motion_frame_apply(&f, v3(0.2f, 0, 0));     /* sensor +X */
    CHECK_NEAR(c.x, 0.2f, 1e-5f);                   /* -> right */
}

/* Lying flat, screen up: top edge (+Y) forward, +X right. */
static void test_frame_flat(void)
{
    motion_frame_t f;
    CHECK(motion_frame_from_gravity(&(motion_vec3_t) {0, 0, 1}, 0.0f, &f));
    motion_vec3_t c = motion_frame_apply(&f, v3(0, 0.4f, 0));
    CHECK_NEAR(c.y, 0.4f, 1e-5f);
    c = motion_frame_apply(&f, v3(0.4f, 0, 0));
    CHECK_NEAR(c.x, 0.4f, 1e-5f);
}

/* Tilted mount: any acceleration orthogonal to gravity stays horizontal. */
static void test_frame_tilted_keeps_gravity_vertical(void)
{
    const float a = 0.6f;
    const motion_vec3_t g = v3(0.0f, cosf(a), sinf(a));
    motion_frame_t f;
    CHECK(motion_frame_from_gravity(&g, 0.0f, &f));
    const motion_vec3_t c = motion_frame_apply(&f, g);
    CHECK_NEAR(c.x, 0.0f, 1e-5f);
    CHECK_NEAR(c.y, 0.0f, 1e-5f);
    CHECK_NEAR(c.z, 1.0f, 1e-5f);
}

static void test_frame_yaw(void)
{
    motion_frame_t f;
    /* Yaw +90 deg: the old "left" becomes forward. */
    CHECK(motion_frame_from_gravity(&(motion_vec3_t) {0, 0, 1}, PI / 2.0f, &f));
    const motion_vec3_t c = motion_frame_apply(&f, v3(-0.5f, 0, 0));
    CHECK_NEAR(c.y, 0.5f, 1e-5f);
    CHECK_NEAR(c.x, 0.0f, 1e-5f);
}

static void test_frame_rejects_bad_gravity(void)
{
    motion_frame_t f;
    CHECK(!motion_frame_from_gravity(&(motion_vec3_t) {0, 0, 0.5f}, 0.0f, &f));
    CHECK(!f.valid);
    CHECK(!motion_frame_from_gravity(&(motion_vec3_t) {0, 0, NAN}, 0.0f, &f));
    CHECK(!motion_frame_from_gravity(NULL, 0.0f, &f));
    const motion_vec3_t c = motion_frame_apply(&f, v3(1, 1, 1));
    CHECK(c.x == 0.0f && c.y == 0.0f && c.z == 0.0f);
}

static void test_still(void)
{
    motion_still_t s;
    CHECK(!motion_still_init(&s, 1));
    CHECK(motion_still_init(&s, 100));
    bool done = false;
    for (int i = 0; i < 100; ++i) {
        const float noise = (i % 2 ? 1.0f : -1.0f) * 0.005f;
        done = motion_still_push(&s, v3(noise, 0.98f, 0.1f), v3(0.5f, 0, 0));
    }
    CHECK(done);
    CHECK(motion_still_is_still(&s));
    CHECK_NEAR(motion_still_mean(&s).y, 0.98f, 1e-3f);

    /* Vibrations (car moving on a rough road) are not still. */
    for (int i = 0; i < 100; ++i) {
        const float shake = (i % 2 ? 1.0f : -1.0f) * 0.1f;
        motion_still_push(&s, v3(shake, 0.98f, 0.1f), v3(0, 0, 0));
    }
    CHECK(!motion_still_is_still(&s));
    /* Previous still mean is retained for the caller. */
    CHECK_NEAR(motion_still_mean(&s).y, 0.98f, 1e-3f);

    /* Rotation alone also breaks stillness. */
    for (int i = 0; i < 100; ++i) {
        motion_still_push(&s, v3(0, 1, 0), v3(0, 0, 10.0f));
    }
    CHECK(!motion_still_is_still(&s));

    /* A NaN sample resets the block without crashing. */
    CHECK(!motion_still_push(&s, v3(NAN, 0, 0), v3(0, 0, 0)));
    CHECK(!motion_still_is_still(&s));
}

static void test_forward_learning(void)
{
    motion_forward_t l;
    const float deg30 = PI / 6.0f;
    motion_forward_init(&l, 50);
    float yaw = 0.0f;
    /* Board turned 30 deg on its mount: forward acceleration shows up 30 deg
     * to the left of the provisional forward axis. */
    const motion_vec3_t fwd30 = v3(-0.2f * sinf(deg30), 0.2f * cosf(deg30), 0);
    for (int i = 0; i < 49; ++i) {
        motion_forward_push(&l, fwd30, 0.0f);
    }
    CHECK(!motion_forward_result(&l, &yaw));
    CHECK(motion_forward_progress(&l) < 1.0f);
    /* Weak, turning, braking and sideways samples are all ignored. */
    motion_forward_push(&l, v3(0, 0.02f, 0), 0.0f);
    motion_forward_push(&l, fwd30, 20.0f);
    motion_forward_push(&l, v3(0, -0.4f, 0), 0.0f);   /* braking */
    motion_forward_push(&l, v3(-0.3f, 0, 0), 0.0f);   /* pure lateral */
    CHECK(!motion_forward_result(&l, &yaw));
    motion_forward_push(&l, fwd30, 0.0f);
    CHECK(motion_forward_result(&l, &yaw));
    CHECK_NEAR(yaw, deg30, 0.02f);

    /* Applying the learned yaw maps that acceleration to forward. */
    motion_frame_t f;
    CHECK(motion_frame_from_gravity(&(motion_vec3_t) {0, 0, 1}, yaw, &f));
    const motion_vec3_t c = motion_frame_apply(&f, fwd30);
    CHECK_NEAR(c.y, 0.2f, 0.01f);
    CHECK_NEAR(c.x, 0.0f, 0.01f);

    /* Reversing out of a parking space (acceleration backwards), then braking
     * in reverse (acceleration forwards): only the latter votes, so the
     * learned direction is still forward, never flipped. */
    motion_forward_init(&l, 20);
    for (int i = 0; i < 100; ++i) {
        motion_forward_push(&l, v3(0, -0.15f, 0), 0.0f);
    }
    CHECK(motion_forward_progress(&l) == 0.0f);
    for (int i = 0; i < 20; ++i) {
        motion_forward_push(&l, v3(0.01f, 0.2f, 0), 0.0f);
    }
    CHECK(motion_forward_result(&l, &yaw));
    CHECK(fabsf(yaw) < 0.1f);
}

static void run_gforce(motion_gforce_t *gf, motion_vec3_t a, float seconds)
{
    const float dt = 0.01f;
    for (float t = 0; t < seconds; t += dt) {
        motion_gforce_update(gf, a, dt);
    }
}

static void test_gforce_convention_and_peaks(void)
{
    motion_gforce_t gf;
    motion_gforce_view_t v;
    CHECK(!motion_gforce_init(&gf, 0.0f, 2.0f, 60.0f));
    CHECK(motion_gforce_init(&gf, 5.0f, 2.0f, 60.0f));

    /* Braking at 0.8 g: dot up, longitudinal negative. */
    run_gforce(&gf, v3(0, -0.8f, 1), 2.0f);
    motion_gforce_view(&gf, &v);
    CHECK_NEAR(v.dot_y, 0.8f, 0.01f);
    CHECK_NEAR(v.dot_x, 0.0f, 0.01f);
    CHECK_NEAR(v.longitudinal_g, -0.8f, 0.01f);
    CHECK_NEAR(v.peak[MOTION_PEAK_UP], 0.8f, 0.01f);

    /* Left turn at 0.5 g: dot right. */
    run_gforce(&gf, v3(-0.5f, 0, 1), 2.0f);
    motion_gforce_view(&gf, &v);
    CHECK_NEAR(v.dot_x, 0.5f, 0.01f);
    CHECK_NEAR(v.lateral_g, 0.5f, 0.01f);
    CHECK_NEAR(v.peak[MOTION_PEAK_RIGHT], 0.5f, 0.01f);
    CHECK_NEAR(v.peak[MOTION_PEAK_UP], 0.8f, 0.01f); /* peaks are kept */
    CHECK(v.scale_g == 1.0f);

    /* Accelerating at 0.3 g: dot down. */
    run_gforce(&gf, v3(0, 0.3f, 1), 2.0f);
    motion_gforce_view(&gf, &v);
    CHECK_NEAR(v.dot_y, -0.3f, 0.01f);
    CHECK_NEAR(v.peak[MOTION_PEAK_DOWN], 0.3f, 0.01f);
    CHECK(v.trail_count == MOTION_TRAIL_LEN);

    motion_gforce_reset_peaks(&gf);
    motion_gforce_view(&gf, &v);
    CHECK(v.peak[MOTION_PEAK_UP] == 0.0f && v.peak[MOTION_PEAK_RIGHT] == 0.0f);
}

static void test_gforce_filter_and_scale(void)
{
    motion_gforce_t gf;
    motion_gforce_view_t v;
    CHECK(motion_gforce_init(&gf, 5.0f, 2.0f, 60.0f));
    run_gforce(&gf, v3(0, 0, 1), 1.0f);
    /* A single 2 g spike for 10 ms is mostly filtered out. */
    motion_gforce_update(&gf, v3(2.0f, 0, 1), 0.01f);
    motion_gforce_view(&gf, &v);
    CHECK(v.total_g < 0.7f);
    /* Glitches beyond the plausible range are dropped entirely. */
    motion_gforce_update(&gf, v3(8.0f, 0, 1), 0.01f);
    motion_gforce_update(&gf, v3(NAN, 0, 1), 0.01f);
    motion_gforce_view(&gf, &v);
    CHECK(v.total_g < 0.7f);

    /* Sustained 1.2 g switches to the wide scale; dot stays inside it. */
    run_gforce(&gf, v3(1.2f, 0, 1), 2.0f);
    motion_gforce_view(&gf, &v);
    CHECK(v.scale_g == 1.5f);
    CHECK_NEAR(v.total_g, 1.2f, 0.02f);
    run_gforce(&gf, v3(2.5f, 0, 1), 2.0f);
    motion_gforce_view(&gf, &v);
    CHECK(sqrtf(v.dot_x * v.dot_x + v.dot_y * v.dot_y) <= 1.5f + 1e-4f);
    for (uint32_t i = 0; i < v.trail_count; ++i) {
        CHECK(sqrtf(v.trail_x[i] * v.trail_x[i] + v.trail_y[i] * v.trail_y[i]) <= 1.5f + 1e-4f);
    }
    motion_gforce_reset_peaks(&gf);
    motion_gforce_view(&gf, &v);
    CHECK(v.scale_g == 1.0f);
}

/* Peaks expire after the hold time; the wide scale follows them. */
static void test_gforce_peak_expiry(void)
{
    motion_gforce_t gf;
    motion_gforce_view_t v;
    CHECK(motion_gforce_init(&gf, 5.0f, 3.0f, 60.0f));
    run_gforce(&gf, v3(0, -0.8f, 1), 2.0f);  /* braking peak 0.8, last raised t~2 s */
    run_gforce(&gf, v3(0, 0, 1), 10.0f);
    run_gforce(&gf, v3(1.2f, 0, 1), 2.0f);   /* 1.2 g turn, t~14 s: wide scale */
    run_gforce(&gf, v3(0, 0, 1), 44.0f);     /* calm driving until t=58 s */
    motion_gforce_view(&gf, &v);
    CHECK_NEAR(v.peak[MOTION_PEAK_UP], 0.8f, 0.02f);   /* still held */
    CHECK_NEAR(v.peak[MOTION_PEAK_LEFT], 1.2f, 0.02f);
    CHECK(v.scale_g == 1.5f);
    run_gforce(&gf, v3(0, 0, 1), 5.0f);      /* t=63 s: braking peak is 61 s old */
    motion_gforce_view(&gf, &v);
    CHECK(v.peak[MOTION_PEAK_UP] < 0.05f);
    CHECK_NEAR(v.peak[MOTION_PEAK_LEFT], 1.2f, 0.02f); /* 49 s old: still held */
    run_gforce(&gf, v3(0, 0, 1), 12.0f);     /* t=75 s: turn peak 61 s old */
    motion_gforce_view(&gf, &v);
    CHECK(v.peak[MOTION_PEAK_LEFT] < 0.05f);
    CHECK(v.scale_g == 1.0f);                /* back to 1 g by itself */

    /* A new record restarts the hold of that direction only. */
    run_gforce(&gf, v3(0, -0.5f, 1), 1.0f);
    run_gforce(&gf, v3(0, 0, 1), 59.0f - 0.5f);
    motion_gforce_view(&gf, &v);
    CHECK_NEAR(v.peak[MOTION_PEAK_UP], 0.5f, 0.02f);

    /* Re-initialising (what a reboot does) clears everything. */
    CHECK(motion_gforce_init(&gf, 5.0f, 3.0f, 60.0f));
    motion_gforce_view(&gf, &v);
    CHECK(v.peak[MOTION_PEAK_UP] == 0.0f && v.trail_count == 0 && v.scale_g == 1.0f);
    CHECK(!motion_gforce_init(&gf, 5.0f, 3.0f, 0.0f));
}

/* The trail keeps the last trail_s seconds, oldest first, without gaps. */
static void test_gforce_trail_history(void)
{
    motion_gforce_t gf;
    motion_gforce_view_t v;
    CHECK(motion_gforce_init(&gf, 50.0f, 3.0f, 60.0f));
    run_gforce(&gf, v3(0, 0, 1), 1.0f);
    motion_gforce_view(&gf, &v);
    CHECK(v.trail_count > 15 && v.trail_count < 30); /* ~21 points per second */
    run_gforce(&gf, v3(-0.5f, 0, 1), 3.5f);         /* longer than the trail */
    motion_gforce_view(&gf, &v);
    CHECK(v.trail_count == MOTION_TRAIL_LEN);
    CHECK_NEAR(v.trail_x[0], 0.5f, 0.02f);           /* old samples are gone */
    run_gforce(&gf, v3(0.5f, 0, 1), 1.0f);
    motion_gforce_view(&gf, &v);
    CHECK_NEAR(v.trail_x[0], 0.5f, 0.02f);           /* oldest: still the left turn */
    CHECK_NEAR(v.trail_x[MOTION_TRAIL_LEN - 1], -0.5f, 0.02f); /* newest */
}

static void test_null_safety(void)
{
    motion_gforce_view_t v;
    motion_gforce_update(NULL, v3(0, 0, 0), 0.01f);
    motion_gforce_reset_peaks(NULL);
    motion_gforce_view(NULL, &v);
    CHECK(v.scale_g == 1.0f && v.total_g == 0.0f);
    motion_gforce_view(NULL, NULL);
    CHECK(!motion_still_push(NULL, v3(0, 0, 0), v3(0, 0, 0)));
    float yaw;
    CHECK(!motion_forward_result(NULL, &yaw));
    CHECK(!motion_frame_from_gravity(&(motion_vec3_t) {0, 0, 1}, 0.0f, NULL));
}

/* Board upright facing the driver (gravity +Y, forward -Z) but turned 20 deg
 * to the left on its mount: real forward = (-sin20, 0, -cos20) in the sensor frame. */
static void test_pipeline_full_calibration(void)
{
    motion_pipeline_t p;
    motion_status_t st;
    motion_calibration_t cal;
    const float dt = 0.01f;
    CHECK(!motion_pipeline_init(&p, 5.0f, NULL));
    CHECK(motion_pipeline_init(&p, 100.0f, NULL));
    motion_pipeline_status(&p, &st);
    CHECK(st.state == MOTION_STATE_CALIBRATING);

    /* Car moving (vibrations): calibration must not complete. */
    for (int i = 0; i < 200; ++i) {
        motion_pipeline_push(&p, v3(0, 1, (i % 2) ? 0.15f : -0.15f), v3(0, 0, 0), dt);
    }
    motion_pipeline_status(&p, &st);
    CHECK(st.state == MOTION_STATE_CALIBRATING);
    CHECK(st.still_rejected);

    /* 2 s still: gravity captured. */
    for (int i = 0; i < 200; ++i) {
        motion_pipeline_push(&p, v3(0, 1, 0), v3(0, 0, 0), dt);
    }
    motion_pipeline_status(&p, &st);
    CHECK(st.state == MOTION_STATE_LEARN_FORWARD);
    CHECK(!motion_pipeline_take_calibration(&p, &cal));

    const float s20 = 0.34202f, c20 = 0.93969f;
    /* Gentle straight acceleration along the real forward axis for 2 s. */
    for (int i = 0; i < 200; ++i) {
        motion_pipeline_push(&p, v3(-0.2f * s20, 1, -0.2f * c20), v3(0, 0, 0), dt);
    }
    motion_pipeline_status(&p, &st);
    CHECK(st.state == MOTION_STATE_READY);
    CHECK(motion_pipeline_take_calibration(&p, &cal));
    CHECK(!motion_pipeline_take_calibration(&p, &cal)); /* only once */

    /* Braking (acceleration towards the rear) now shows the dot straight up. */
    motion_gforce_view_t v;
    const motion_vec3_t braking = v3(0.6f * s20, 1, 0.6f * c20);
    for (int i = 0; i < 200; ++i) {
        motion_pipeline_push(&p, braking, v3(0, 0, 0), dt);
    }
    motion_pipeline_view(&p, &v);
    CHECK_NEAR(v.dot_y, 0.6f, 0.02f);
    CHECK_NEAR(v.dot_x, 0.0f, 0.02f);

    /* Saved calibration restores READY immediately with the same result. */
    motion_pipeline_t q;
    CHECK(motion_pipeline_init(&q, 100.0f, &cal));
    motion_pipeline_status(&q, &st);
    CHECK(st.state == MOTION_STATE_READY);
    for (int i = 0; i < 200; ++i) {
        motion_pipeline_push(&q, braking, v3(0, 0, 0), dt);
    }
    motion_pipeline_view(&q, &v);
    CHECK_NEAR(v.dot_y, 0.6f, 0.02f);

    /* Recalibration hides the dot until gravity is known again. */
    motion_pipeline_recalibrate(&q);
    motion_pipeline_view(&q, &v);
    CHECK(v.total_g == 0.0f && v.dot_x == 0.0f && v.dot_y == 0.0f);
    motion_pipeline_status(&q, &st);
    CHECK(st.state == MOTION_STATE_CALIBRATING);

    /* A flipped saved yaw (older firmware) is ignored: recalibrate. */
    const motion_calibration_t flipped = {.gravity = {0, 1, 0}, .yaw_rad = -3.10f};
    CHECK(motion_pipeline_init(&q, 100.0f, &flipped));
    motion_pipeline_status(&q, &st);
    CHECK(st.state == MOTION_STATE_CALIBRATING);

    /* An implausible saved calibration is ignored. */
    const motion_calibration_t bad = {.gravity = {0, 0, 0}, .yaw_rad = 0};
    CHECK(motion_pipeline_init(&q, 100.0f, &bad));
    motion_pipeline_status(&q, &st);
    CHECK(st.state == MOTION_STATE_CALIBRATING);
}

int main(void)
{
    test_pipeline_full_calibration();
    test_frame_upright();
    test_frame_flat();
    test_frame_tilted_keeps_gravity_vertical();
    test_frame_yaw();
    test_frame_rejects_bad_gravity();
    test_still();
    test_forward_learning();
    test_gforce_convention_and_peaks();
    test_gforce_filter_and_scale();
    test_gforce_peak_expiry();
    test_gforce_trail_history();
    test_null_safety();
    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
