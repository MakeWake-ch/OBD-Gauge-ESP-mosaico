// SPDX-License-Identifier: GPL-3.0-or-later
/* Host unit tests for the inclinometer (motion_tilt). */

#include "motion_tilt.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int failures;
static int checks;

#define CHECK(cond) do { \
        ++checks; \
        if (!(cond)) { \
            ++failures; \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        } \
    } while (0)
#define CHECK_NEAR(a, b, tol) do { \
        const float va_ = (float)(a), vb_ = (float)(b); \
        ++checks; \
        if (!(fabsf(va_ - vb_) <= (tol))) { \
            ++failures; \
            printf("FAIL %s:%d: %s = %g, expected %g +/- %g\n", __FILE__, __LINE__, #a, \
                   (double)va_, (double)vb_, (double)(tol)); \
        } \
    } while (0)

#define HZ 100.0f
#define DT (1.0f / HZ)
static const float DEG = 3.14159265f / 180.0f;
static uint32_t rng = 7u;

static float noise(float amplitude)
{
    rng = rng * 1664525u + 1013904223u;
    return amplitude * ((float)(rng >> 8) / 8388608.0f - 1.0f);
}

/* Ground truth of the simulated car. */
typedef struct {
    float pitch, roll;      /* deg */
    float bias_x, bias_y;   /* gyro bias, deg/s */
    float vib;              /* engine vibration amplitude, g */
    float body;             /* road body motion (moving), g */
    float t;
} car_t;

/* One sample: pitch/roll rates (deg/s), longitudinal and lateral accel (g). */
static void step(motion_tilt_t *m, car_t *c, float pitch_rate, float roll_rate, float a_long, float a_lat)
{
    c->pitch += pitch_rate * DT;
    c->roll += roll_rate * DT;
    const float p = c->pitch * DEG, r = c->roll * DEG;
    const float vib = c->vib * sinf(2.0f * 3.14159265f * 27.0f * c->t);
    const float body = c->body * sinf(2.0f * 3.14159265f * 1.3f * c->t);
    const motion_vec3_t a = {
        -sinf(r) * cosf(p) + a_lat + vib * 0.5f + noise(0.004f),
        sinf(p) + a_long + vib + noise(0.004f),
        cosf(p) * cosf(r) + vib + body + noise(0.004f),
    };
    const motion_vec3_t g = {
        pitch_rate + c->bias_x + noise(0.2f) + body * 20.0f,
        roll_rate + c->bias_y + noise(0.2f),
        noise(0.2f),
    };
    motion_tilt_push(m, a, g, DT);
    c->t += DT;
}

static void run(motion_tilt_t *m, car_t *c, float seconds, float a_long, float a_lat)
{
    for (float t = 0.0f; t < seconds; t += DT) {
        step(m, c, 0.0f, 0.0f, a_long, a_lat);
    }
}

/* Rotates the car to the target angles in 2 s (as a real car does), then holds. */
static void tilt_to(motion_tilt_t *m, car_t *c, float pitch, float roll, float hold_s)
{
    const float pr = (pitch - c->pitch) / 2.0f, rr = (roll - c->roll) / 2.0f;
    for (int i = 0; i < 200; ++i) {
        step(m, c, pr, rr, 0.0f, 0.0f);
    }
    run(m, c, hold_s, 0.0f, 0.0f);
}

static motion_tilt_view_t view(const motion_tilt_t *m)
{
    motion_tilt_view_t v;
    motion_tilt_view(m, &v);
    return v;
}

static void test_static_tilt_and_bias(void)
{
    static motion_tilt_t m;
    motion_tilt_init(&m, NULL);
    car_t c = {.pitch = 10.0f, .roll = -5.0f, .bias_x = 0.4f, .bias_y = -0.3f, .vib = 0.05f};
    CHECK(!view(&m).valid);
    run(&m, &c, 6.0f, 0.0f, 0.0f);
    motion_tilt_view_t v = view(&m);
    CHECK(v.valid);
    CHECK_NEAR(v.pitch_deg, 10.0f, 0.5f);
    CHECK_NEAR(v.roll_deg, -5.0f, 0.5f);
    CHECK_NEAR(v.slope_pct, 17.6f, 1.0f);
    CHECK(v.pitch_level == MOTION_TILT_LEVEL_OK);
    CHECK_NEAR(m.bias_x, 0.4f, 0.1f);
    CHECK_NEAR(m.bias_y, -0.3f, 0.1f);
}

/* A long acceleration on flat ground must not read as a climb. */
static void test_acceleration_is_not_a_slope(void)
{
    static motion_tilt_t m;
    motion_tilt_init(&m, NULL);
    car_t c = {.vib = 0.05f, .bias_x = 0.3f};
    run(&m, &c, 6.0f, 0.0f, 0.0f);            /* stopped: learn the bias */
    c.body = 0.02f;
    run(&m, &c, 8.0f, 0.3f, 0.0f);            /* 0.3 g for 8 s */
    CHECK_NEAR(view(&m).pitch_deg, 0.0f, 1.5f);
    run(&m, &c, 4.0f, -0.6f, 0.0f);           /* hard braking */
    CHECK_NEAR(view(&m).pitch_deg, 0.0f, 1.5f);
    run(&m, &c, 6.0f, 0.0f, 0.4f);            /* long turn */
    CHECK_NEAR(view(&m).roll_deg, 0.0f, 1.5f);
}

/* Driving for minutes: the slow correction keeps the gyro drift bounded. */
static void test_no_drift_while_driving(void)
{
    static motion_tilt_t m;
    motion_tilt_init(&m, NULL);
    car_t c = {.vib = 0.05f, .bias_x = 0.5f, .bias_y = 0.5f};
    run(&m, &c, 6.0f, 0.0f, 0.0f);
    c.bias_x = 0.6f; /* temperature change after the stop */
    c.body = 0.02f;
    run(&m, &c, 120.0f, 0.0f, 0.0f);
    CHECK_NEAR(view(&m).pitch_deg, 0.0f, 1.5f);
    CHECK_NEAR(view(&m).roll_deg, 0.0f, 1.5f);
}

/* Driving onto a slope: the gyro follows the change at once. */
static void test_drive_onto_slope(void)
{
    static motion_tilt_t m;
    motion_tilt_init(&m, NULL);
    car_t c = {.vib = 0.05f};
    run(&m, &c, 6.0f, 0.0f, 0.0f);            /* parked: converge */
    c.body = 0.02f;                           /* driving */
    for (int i = 0; i < 200; ++i) {
        step(&m, &c, 4.0f, -3.0f, 0.0f, 0.0f);  /* 2 s: +8 deg pitch, -6 deg roll */
    }
    motion_tilt_view_t v = view(&m);
    CHECK_NEAR(v.pitch_deg, 8.0f, 1.0f);
    CHECK_NEAR(v.roll_deg, -6.0f, 1.0f);
    run(&m, &c, 10.0f, 0.0f, 0.0f);
    v = view(&m);
    CHECK_NEAR(v.pitch_deg, 8.0f, 0.7f);
    CHECK_NEAR(v.roll_deg, -6.0f, 0.7f);
    CHECK_NEAR(v.max_up, 8.0f, 1.0f);
    CHECK_NEAR(v.max_left, 6.0f, 1.0f);
    CHECK(v.max_down < 1.0f && v.max_right < 1.0f);
}

static void test_zero_levels_and_max(void)
{
    static motion_tilt_t m;
    motion_tilt_init(&m, NULL);
    car_t c = {.pitch = 2.0f, .roll = 1.5f, .vib = 0.03f};   /* support not straight */
    run(&m, &c, 4.0f, 0.0f, 0.0f);
    motion_tilt_set_zero(&m);
    motion_tilt_zero_t z;
    CHECK(motion_tilt_take_zero(&m, &z));
    CHECK(!motion_tilt_take_zero(&m, &z));
    CHECK_NEAR(z.pitch_deg, 2.0f, 0.5f);
    motion_tilt_view_t v = view(&m);
    CHECK(fabsf(v.pitch_deg) < 0.3f && fabsf(v.roll_deg) < 0.3f);

    /* Roll 18 deg (right side down): warning; 27 deg: danger. */
    tilt_to(&m, &c, 2.0f, 1.5f + 18.0f, 1.0f);
    v = view(&m);
    CHECK(v.roll_level == MOTION_TILT_LEVEL_WARN);
    CHECK(v.roll_deg > 0.0f);
    tilt_to(&m, &c, 2.0f, 1.5f + 27.0f, 1.0f);
    CHECK(view(&m).roll_level == MOTION_TILT_LEVEL_DANGER);
    /* Slope 30 % (16.7 deg): warning; 45 % (24.2 deg): danger. */
    tilt_to(&m, &c, 2.0f + 16.7f, 1.5f, 1.0f);
    CHECK(view(&m).pitch_level == MOTION_TILT_LEVEL_WARN);
    tilt_to(&m, &c, 2.0f + 24.2f, 1.5f, 1.0f);
    CHECK(view(&m).pitch_level == MOTION_TILT_LEVEL_DANGER);
    CHECK(view(&m).max_right > 25.0f);
    motion_tilt_reset_max(&m);
    CHECK(view(&m).max_right == 0.0f);

    /* Restored zero; implausible stored zero refused. */
    static motion_tilt_t m2;
    motion_tilt_init(&m2, &z);
    CHECK_NEAR(m2.zero.pitch_deg, z.pitch_deg, 1e-6f);
    const motion_tilt_zero_t bad = {NAN, 0.0f};
    motion_tilt_init(&m2, &bad);
    CHECK(m2.zero.pitch_deg == 0.0f);
}

/* Filter (re)started while accelerating: nothing is shown until a stop,
 * then the true angle. */
static void test_start_while_accelerating(void)
{
    static motion_tilt_t m;
    motion_tilt_init(&m, NULL);
    car_t c = {.vib = 0.05f, .body = 0.02f};
    run(&m, &c, 3.0f, 0.15f, 0.0f);
    motion_tilt_view_t v = view(&m);
    CHECK(v.primed);
    CHECK(!v.valid);
    run(&m, &c, 20.0f, 0.0f, 0.0f);       /* keeps driving: still unknown */
    CHECK(!view(&m).valid);
    c.body = 0.0f;
    run(&m, &c, 3.0f, 0.0f, 0.0f);        /* stops at the lights */
    v = view(&m);
    CHECK(v.valid);
    CHECK(fabsf(v.pitch_deg) < 0.7f);
    CHECK(v.max_up < 1.0f);               /* no maximum from the wrong start */
}

int main(void)
{
    test_static_tilt_and_bias();
    test_acceleration_is_not_a_slope();
    test_no_drift_while_driving();
    test_drive_onto_slope();
    test_zero_levels_and_max();
    test_start_while_accelerating();
    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
