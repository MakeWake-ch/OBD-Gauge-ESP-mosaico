// SPDX-License-Identifier: GPL-3.0-or-later
/* Host unit tests for the compass and the 0-100 / 100-0 chrono. */

#include "motion_chrono.h"
#include "motion_compass.h"
#include "motion_pipeline.h"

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

static const float PI = 3.14159265f;
static const float DEG = 3.14159265f / 180.0f;
static uint32_t rng = 1u;

static float noise(float amplitude)
{
    rng = rng * 1664525u + 1013904223u;
    return amplitude * ((float)(rng >> 8) / 8388608.0f - 1.0f);
}

static motion_vec3_t v3n(float x, float y, float z)
{
    return (motion_vec3_t) {x, y, z};
}

static float angle_diff(float a, float b)
{
    float d = fmodf(a - b + 540.0f, 360.0f) - 180.0f;
    return fabsf(d);
}

/* ------------------------------------------------------------------ compass */

/* Board magnets + car body: offset and a rotated ellipse (soft iron). */
typedef struct {
    float cx, cy;
    float sx, sy, rot;   /* axis scales and rotation of the distortion */
    float earth_h;       /* horizontal Earth field, uT */
    float twist_deg;     /* field rotation by nearby iron: invisible in a turn */
} field_model_t;

static const field_model_t MODEL = {295.0f, -610.0f, 1.25f, 0.85f, 0.5f, 21.0f, 57.0f};

/* Measured car-frame horizontal field when the car heads heading_deg. */
static void measure(const field_model_t *m, float heading_deg, float strength, float *x, float *y)
{
    const float h = (heading_deg + m->twist_deg) * DEG;
    /* North seen from the car: forward = cos h, right = -sin h. */
    float nx = -sinf(h) * m->earth_h * strength;
    float ny = cosf(h) * m->earth_h * strength;
    /* distortion: R(rot) * diag(sx, sy) * R(-rot) */
    const float c = cosf(m->rot), s = sinf(m->rot);
    const float u = c * nx + s * ny;
    const float v = -s * nx + c * ny;
    const float su = u * m->sx, sv = v * m->sy;
    *x = m->cx + c * su - s * sv + noise(0.4f);
    *y = m->cy + s * su + c * sv + noise(0.4f);
}

static void test_heading_convention(void)
{
    CHECK_NEAR(motion_compass_heading_deg(0.0f, 1.0f), 0.0f, 0.01f);    /* north ahead */
    CHECK_NEAR(motion_compass_heading_deg(-1.0f, 0.0f), 90.0f, 0.01f);  /* north on the left: east */
    CHECK_NEAR(motion_compass_heading_deg(0.0f, -1.0f), 180.0f, 0.01f);
    CHECK_NEAR(motion_compass_heading_deg(1.0f, 0.0f), 270.0f, 0.01f);
}

static void test_fit_recovers_ellipse(void)
{
    float xs[72], ys[72];
    for (int i = 0; i < 72; ++i) {
        measure(&MODEL, (float)i * 5.0f, 1.0f, &xs[i], &ys[i]);
    }
    motion_compass_cal_t cal;
    CHECK(motion_compass_fit(xs, ys, 72, &cal));
    CHECK_NEAR(cal.center[0], MODEL.cx, 0.6f);
    CHECK_NEAR(cal.center[1], MODEL.cy, 0.6f);
    /* After correction every heading has the same strength. */
    for (int i = 0; i < 72; i += 9) {
        const float dx = xs[i] - cal.center[0], dy = ys[i] - cal.center[1];
        const float ux = cal.soft[0][0] * dx + cal.soft[0][1] * dy;
        const float uy = cal.soft[1][0] * dx + cal.soft[1][1] * dy;
        CHECK_NEAR(sqrtf(ux * ux + uy * uy), cal.radius_ut, cal.radius_ut * 0.05f);
    }
}

static void test_fit_rejects_garbage(void)
{
    float xs[60], ys[60];
    for (int i = 0; i < 60; ++i) {
        xs[i] = noise(30.0f);
        ys[i] = noise(30.0f);
    }
    motion_compass_cal_t cal;
    CHECK(!motion_compass_fit(xs, ys, 60, &cal));
    /* A half turn cannot be fitted reliably either: the caller requires 36 sectors. */
    CHECK(!motion_compass_fit(xs, ys, 3, &cal));
}

static void drive_turn(motion_compass_t *c, float from_deg, float to_deg, float strength)
{
    const float step = to_deg > from_deg ? 2.0f : -2.0f;
    for (float h = from_deg; step > 0 ? h <= to_deg : h >= to_deg; h += step) {
        float x, y;
        measure(&MODEL, h, strength, &x, &y);
        motion_compass_push(c, x, y, 0.1f);
    }
}

static void test_compass_calibration_flow(void)
{
    static motion_compass_t c;
    motion_compass_init(&c, NULL);
    motion_compass_view_t v;
    motion_compass_view(&c, &v);
    CHECK(v.state == MOTION_COMPASS_CALIBRATING);
    CHECK(!v.heading_valid);

    drive_turn(&c, 0.0f, 180.0f, 1.0f);
    motion_compass_view(&c, &v);
    CHECK(v.state == MOTION_COMPASS_CALIBRATING);
    CHECK(v.progress > 0.3f && v.progress < 0.7f);

    drive_turn(&c, 180.0f, 370.0f, 1.0f);
    motion_compass_view(&c, &v);
    CHECK(v.state == MOTION_COMPASS_ALIGNING);
    CHECK(!v.heading_valid);
    motion_compass_cal_t cal;
    CHECK(!motion_compass_take_calibration(&c, &cal));   /* not saved before the north */

    /* Still turning: the north cannot be confirmed (filter lag). */
    CHECK(!motion_compass_align_north(&c));
    motion_compass_view(&c, &v);
    CHECK(!v.steady);

    /* The board magnets rotate the field by 57 deg: the turn cannot see it,
     * the north alignment removes it. The car points north while confirming,
     * with the noise of the real sensor (about 1 uT on a 21 uT field). */
    for (int i = 0; i < 30; ++i) {
        float x, y;
        measure(&MODEL, 0.0f, 1.0f, &x, &y);
        motion_compass_push(&c, x + noise(1.0f), y + noise(1.0f), 0.1f);
    }
    motion_compass_view(&c, &v);
    CHECK(v.steady);
    CHECK(motion_compass_align_north(&c));
    CHECK(!motion_compass_align_north(&c));
    motion_compass_view(&c, &v);
    CHECK(v.state == MOTION_COMPASS_READY);
    CHECK(motion_compass_take_calibration(&c, &cal));
    CHECK(!motion_compass_take_calibration(&c, &cal));

    /* Heading accuracy over the circle, after the filter settles. */
    for (float h = 0.0f; h < 360.0f; h += 30.0f) {
        for (int i = 0; i < 30; ++i) {
            float x, y;
            measure(&MODEL, h, 1.0f, &x, &y);
            motion_compass_push(&c, x, y, 0.1f);
        }
        motion_compass_view(&c, &v);
        CHECK(v.heading_valid);
        CHECK(angle_diff(v.heading_deg, h) < 3.0f);
        CHECK(v.quality == MOTION_COMPASS_QUALITY_GOOD);
    }

    /* A magnet nearby doubles the field: flagged as disturbed. */
    for (int i = 0; i < 40; ++i) {
        float x, y;
        measure(&MODEL, 90.0f, 2.0f, &x, &y);
        motion_compass_push(&c, x, y, 0.1f);
    }
    motion_compass_view(&c, &v);
    CHECK(v.quality == MOTION_COMPASS_QUALITY_DISTURBED);

    /* Restarting then cancelling keeps the previous calibration. */
    motion_compass_start_calibration(&c);
    motion_compass_cancel_calibration(&c);
    motion_compass_view(&c, &v);
    CHECK(v.state == MOTION_COMPASS_READY);
    /* Cancelling at the alignment step also restores the previous one. */
    motion_compass_start_calibration(&c);
    drive_turn(&c, 0.0f, 370.0f, 1.0f);
    motion_compass_view(&c, &v);
    CHECK(v.state == MOTION_COMPASS_ALIGNING);
    motion_compass_cancel_calibration(&c);
    for (int i = 0; i < 30; ++i) {
        float x, y;
        measure(&MODEL, 180.0f, 1.0f, &x, &y);
        motion_compass_push(&c, x, y, 0.1f);
    }
    motion_compass_view(&c, &v);
    CHECK(v.state == MOTION_COMPASS_READY);
    CHECK(angle_diff(v.heading_deg, 180.0f) < 3.0f);

    /* Restored calibration is READY at once. */
    static motion_compass_t c2;
    motion_compass_init(&c2, &cal);
    motion_compass_view(&c2, &v);
    CHECK(v.state == MOTION_COMPASS_READY);

    /* Cancel without any calibration: UNCALIBRATED. */
    motion_compass_init(&c2, NULL);
    motion_compass_cancel_calibration(&c2);
    motion_compass_view(&c2, &v);
    CHECK(v.state == MOTION_COMPASS_UNCALIBRATED);

    /* Invalid stored values are refused. */
    cal.radius_ut = NAN;
    CHECK(!motion_compass_cal_valid(&cal));
    CHECK(!motion_compass_cal_valid(NULL));
}

/* ------------------------------------------------------------------- chrono */

#define HZ 100.0f
#define DT (1.0f / HZ)

typedef struct {
    float slope_g;       /* constant longitudinal offset (slope + sensor bias) */
    float vibration_g;   /* engine vibration amplitude, 27 Hz */
    float body_g;        /* low-frequency body motion when rolling (vertical) */
    float pitch_deg;     /* current pitch relative to the start */
    float t;
    float speed;         /* m/s, ground truth */
    float distance;
} car_t;

/* One step: true longitudinal acceleration a_true (g), pitch rate (deg/s). */
static void car_step(motion_chrono_t *c, car_t *car, float a_true, float pitch_rate)
{
    car->pitch_deg += pitch_rate * DT;
    const float vib = car->vibration_g * sinf(2.0f * PI * 27.0f * car->t);
    const float body = car->body_g * sinf(2.0f * PI * 1.3f * car->t);
    const motion_vec3_t a = {
        noise(0.004f) + vib * 0.5f,
        a_true + car->slope_g + sinf(car->pitch_deg * DEG) + vib + noise(0.004f),
        1.0f + vib + body + noise(0.004f),
    };
    const motion_vec3_t g = {pitch_rate + noise(0.2f), noise(0.2f), noise(0.2f) + body * 20.0f};
    motion_chrono_push(c, a, g, DT);
    car->speed += a_true * 9.80665f * DT;
    if (car->speed < 0.0f) {
        car->speed = 0.0f;
    }
    car->distance += car->speed * DT;
    car->t += DT;
}

static void car_run(motion_chrono_t *c, car_t *car, float seconds, float a_true)
{
    for (float t = 0.0f; t < seconds; t += DT) {
        car_step(c, car, a_true, 0.0f);
    }
}

/* Brakes at decel_g until the car stops. */
static void car_brake_to_stop(motion_chrono_t *c, car_t *car, float decel_g)
{
    while (car->speed > 0.0f) {
        car_step(c, car, -decel_g, 0.0f);
    }
    car->body_g = 0.0f;
}

static motion_chrono_state_t state_of(const motion_chrono_t *c)
{
    motion_chrono_view_t v;
    motion_chrono_view(c, &v);
    return v.state;
}

static void test_chrono_zero_to_100(void)
{
    static motion_chrono_t c;
    CHECK(motion_chrono_init(&c, HZ, NULL));
    car_t car = {.slope_g = 0.03f, .vibration_g = 0.05f};
    CHECK(state_of(&c) == MOTION_CHRONO_WAITING);
    car_run(&c, &car, 3.0f, 0.0f);   /* idle at the lights, on a slope */
    CHECK(state_of(&c) == MOTION_CHRONO_READY);

    /* Launch at 0.35 g with the nose lifting 1.5 deg over 0.5 s. */
    const float a = 0.35f;
    for (int i = 0; i < 50; ++i) {
        car_step(&c, &car, a, 3.0f);
    }
    CHECK(state_of(&c) == MOTION_CHRONO_RUNNING);
    car.body_g = 0.02f;
    while (state_of(&c) == MOTION_CHRONO_RUNNING && car.t < 30.0f) {
        car_step(&c, &car, a, 0.0f);
    }
    motion_chrono_view_t v;
    motion_chrono_view(&c, &v);
    CHECK(v.state == MOTION_CHRONO_RESULT);
    CHECK(v.result.kind == MOTION_CHRONO_0_100);
    const float expected = (100.0f / 3.6f) / (a * 9.80665f);
    CHECK_NEAR(v.result.time_s, expected, 0.12f);
    CHECK(v.result.record);
    CHECK(v.result.margin_s > 0.1f && v.result.margin_s < 1.0f);
    CHECK_NEAR(v.records.best_0_100[0], v.result.time_s, 1e-6f);
    motion_chrono_records_t rec;
    CHECK(motion_chrono_take_records(&c, &rec));
    CHECK(!motion_chrono_take_records(&c, &rec));

    /* The AI button dismisses the result. */
    motion_chrono_dismiss(&c);
    CHECK(state_of(&c) == MOTION_CHRONO_WAITING);
}

static void test_chrono_hundred_to_zero(void)
{
    static motion_chrono_t c;
    CHECK(motion_chrono_init(&c, HZ, NULL));
    car_t car = {.slope_g = -0.02f, .vibration_g = 0.05f};
    car_run(&c, &car, 3.0f, 0.0f);
    car.body_g = 0.02f;
    car_run(&c, &car, 7.0f, 0.5f);        /* to ~123 km/h */
    car_run(&c, &car, 2.0f, 0.0f);        /* cruise */
    motion_chrono_dismiss(&c);            /* ignore the 0-100 result here */
    const float v0 = car.speed;
    const float decel = 0.8f;
    car_brake_to_stop(&c, &car, decel);
    car_run(&c, &car, 3.0f, 0.0f);        /* stopped: the scan runs */
    motion_chrono_view_t v;
    motion_chrono_view(&c, &v);
    CHECK(v.state == MOTION_CHRONO_RESULT);
    CHECK(v.result.kind == MOTION_CHRONO_100_0);
    const float target = 100.0f / 3.6f;
    CHECK(v0 > target);
    CHECK_NEAR(v.result.time_s, target / (decel * 9.80665f), 0.12f);
    CHECK_NEAR(v.result.distance_m, target * target / (2.0f * decel * 9.80665f), 2.0f);
    CHECK(v.records.best_100_0[0] > 0.0f);
}

static void test_chrono_no_braking_result_below_100(void)
{
    static motion_chrono_t c;
    CHECK(motion_chrono_init(&c, HZ, NULL));
    car_t car = {.vibration_g = 0.05f};
    car_run(&c, &car, 3.0f, 0.0f);
    car.body_g = 0.02f;
    car_run(&c, &car, 5.0f, 0.45f);       /* ~79 km/h: no 0-100 */
    CHECK(state_of(&c) == MOTION_CHRONO_RUNNING);
    car_brake_to_stop(&c, &car, 0.7f);
    car_run(&c, &car, 2.0f, 0.0f);
    motion_chrono_view_t v;
    motion_chrono_view(&c, &v);
    CHECK(v.state != MOTION_CHRONO_RESULT);
    CHECK(v.records.best_100_0[0] == 0.0f);
    CHECK(v.records.best_0_100[0] == 0.0f);
}

static void test_chrono_two_stage_braking_is_not_100_0(void)
{
    static motion_chrono_t c;
    CHECK(motion_chrono_init(&c, HZ, NULL));
    car_t car = {.vibration_g = 0.05f};
    car_run(&c, &car, 3.0f, 0.0f);
    car.body_g = 0.02f;
    car_run(&c, &car, 7.0f, 0.5f);        /* ~123 km/h */
    motion_chrono_dismiss(&c);
    car_run(&c, &car, 2.0f, -0.6f);       /* slow down to ~80 km/h */
    car_run(&c, &car, 3.0f, 0.0f);        /* cruise */
    car_brake_to_stop(&c, &car, 0.6f);
    car_run(&c, &car, 2.0f, 0.0f);
    motion_chrono_view_t v;
    motion_chrono_view(&c, &v);
    CHECK(v.records.best_100_0[0] == 0.0f);
}

static void test_chrono_cruise_does_not_arm(void)
{
    static motion_chrono_t c;
    CHECK(motion_chrono_init(&c, HZ, NULL));
    car_t car = {.vibration_g = 0.05f, .body_g = 0.03f, .speed = 20.0f};
    car_run(&c, &car, 10.0f, 0.0f);       /* steady 72 km/h on a normal road */
    CHECK(state_of(&c) == MOTION_CHRONO_WAITING);
}

static void test_chrono_false_start_and_cancel(void)
{
    static motion_chrono_t c;
    CHECK(motion_chrono_init(&c, HZ, NULL));
    car_t car = {.vibration_g = 0.05f};
    car_run(&c, &car, 3.0f, 0.0f);
    car_run(&c, &car, 0.15f, 0.1f);       /* clutch bite, then nothing */
    car_run(&c, &car, 0.15f, -0.1f);
    CHECK(state_of(&c) == MOTION_CHRONO_RUNNING);
    car_run(&c, &car, 4.0f, 0.0f);
    CHECK(state_of(&c) != MOTION_CHRONO_RUNNING);
    car_run(&c, &car, 2.0f, 0.0f);
    CHECK(state_of(&c) == MOTION_CHRONO_READY);

    car.body_g = 0.02f;
    car_run(&c, &car, 1.0f, 0.4f);
    CHECK(state_of(&c) == MOTION_CHRONO_RUNNING);
    motion_chrono_dismiss(&c);            /* AI button */
    CHECK(state_of(&c) != MOTION_CHRONO_RUNNING);
}

/* Board picked up and waved, then put down: the gravity leak would look like
 * a big braking. Fast rotations void it. */
static void test_chrono_handled_board_gives_no_result(void)
{
    static motion_chrono_t c;
    CHECK(motion_chrono_init(&c, HZ, NULL));
    car_t car = {.vibration_g = 0.02f};
    car_run(&c, &car, 3.0f, 0.0f);
    for (int i = 0; i < 800; ++i) {       /* 8 s tilted forward then back, 60 deg/s swings */
        const float rate = (i / 50) % 2 ? -60.0f : 60.0f;
        car_step(&c, &car, 0.0f, rate);
    }
    car.pitch_deg = 0.0f;
    car_run(&c, &car, 3.0f, 0.0f);
    motion_chrono_view_t v;
    motion_chrono_view(&c, &v);
    CHECK(v.state != MOTION_CHRONO_RESULT);
    CHECK(v.records.best_100_0[0] == 0.0f);
    CHECK(v.records.best_0_100[0] == 0.0f);

    /* Clearing the records is reported for persistence. */
    motion_chrono_records_t rec;
    (void)motion_chrono_take_records(&c, &rec);
    motion_chrono_clear_records(&c);
    CHECK(motion_chrono_take_records(&c, &rec));
    CHECK(rec.best_0_100[0] == 0.0f && rec.best_100_0[0] == 0.0f);
}

static void test_chrono_records_sorted_and_sanitized(void)
{
    motion_chrono_records_t saved;
    memset(&saved, 0, sizeof(saved));
    saved.best_0_100[0] = 7.5f;
    saved.best_0_100[1] = NAN;
    saved.best_100_0[0] = 3.2f;
    saved.dist_100_0[0] = 900.0f;         /* implausible: dropped */
    static motion_chrono_t c;
    CHECK(motion_chrono_init(&c, HZ, &saved));
    motion_chrono_view_t v;
    motion_chrono_view(&c, &v);
    CHECK_NEAR(v.records.best_0_100[0], 7.5f, 1e-6f);
    CHECK(v.records.best_0_100[1] == 0.0f);
    CHECK(v.records.best_100_0[0] == 0.0f);
    CHECK(!motion_chrono_init(&c, 5.0f, NULL));
}

/* ----------------------------------------------------------------- pipeline */

static void test_pipeline_compass_waits_for_frame(void)
{
    static motion_pipeline_t p;
    CHECK(motion_pipeline_init(&p, HZ, NULL));
    motion_pipeline_push_mag(&p, (motion_vec3_t) {10.0f, 20.0f, -40.0f}, 0.1f);
    motion_compass_view_t v;
    motion_pipeline_compass_view(&p, &v);
    CHECK(v.state == MOTION_COMPASS_CALIBRATING);
    CHECK(v.progress == 0.0f);

    /* With a saved mounting calibration the compass restores its own. */
    const motion_calibration_t mount = {{0.0f, 1.0f, 0.0f}, 0.0f};
    CHECK(motion_pipeline_init(&p, HZ, &mount));
    motion_compass_cal_t cal = {{1.0f, 2.0f}, {{1.0f, 0.0f}, {0.0f, 1.0f}}, 20.0f, 0.0f};
    motion_pipeline_restore(&p, &cal, NULL);
    motion_pipeline_compass_view(&p, &v);
    CHECK(v.state == MOTION_COMPASS_READY);
    /* Board upright: sensor -Z is forward. Field ahead -> heading 0. */
    for (int i = 0; i < 20; ++i) {
        motion_pipeline_push_mag(&p, (motion_vec3_t) {1.0f, -40.0f, -2.0f - 20.0f}, 0.1f);
    }
    motion_pipeline_compass_view(&p, &v);
    CHECK(v.heading_valid);
    CHECK(angle_diff(v.heading_deg, 0.0f) < 1.0f);
}

/* Board upright on the dashboard, only the gravity step done (the forward
 * axis needs driving): the inclinometer already reads the roll. */
static void test_pipeline_tilt_upright_before_forward(void)
{
    static motion_pipeline_t p;
    CHECK(motion_pipeline_init(&p, HZ, NULL));
    for (int i = 0; i < 500; ++i) {                         /* 5 s still, upright */
        motion_pipeline_push(&p, v3n(noise(0.003f), 1.0f + noise(0.003f), noise(0.003f)),
                             v3n(noise(0.2f), noise(0.2f), noise(0.2f)), DT);
    }
    motion_status_t st;
    motion_pipeline_status(&p, &st);
    CHECK(st.state == MOTION_STATE_LEARN_FORWARD);
    motion_tilt_view_t v;
    motion_pipeline_tilt_view(&p, &v);
    CHECK(v.valid);
    CHECK_NEAR(v.roll_deg, 0.0f, 0.5f);
    /* Turn the board 10 deg in the screen plane, right side down, in 1 s. */
    float roll = 0.0f;
    for (int i = 0; i < 400; ++i) {
        const float rate = i < 100 ? 10.0f : 0.0f;
        roll += rate * DT;
        const float r = roll * DEG;
        /* sensor X right, Y up, -Z forward; roll is about -Z */
        motion_pipeline_push(&p, v3n(-sinf(r) + noise(0.003f), cosf(r) + noise(0.003f), noise(0.003f)),
                             v3n(noise(0.2f), noise(0.2f), -rate + noise(0.2f)), DT);
    }
    motion_pipeline_tilt_view(&p, &v);
    CHECK_NEAR(v.roll_deg, 10.0f, 0.7f);
    CHECK_NEAR(v.pitch_deg, 0.0f, 0.7f);
}

int main(void)
{
    test_heading_convention();
    test_fit_recovers_ellipse();
    test_fit_rejects_garbage();
    test_compass_calibration_flow();
    test_chrono_zero_to_100();
    test_chrono_hundred_to_zero();
    test_chrono_no_braking_result_below_100();
    test_chrono_two_stage_braking_is_not_100_0();
    test_chrono_cruise_does_not_arm();
    test_chrono_false_start_and_cancel();
    test_chrono_handled_board_gives_no_result();
    test_chrono_records_sorted_and_sanitized();
    test_pipeline_compass_waits_for_frame();
    test_pipeline_tilt_upright_before_forward();
    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
