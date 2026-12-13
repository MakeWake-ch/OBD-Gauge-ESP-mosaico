// SPDX-License-Identifier: GPL-3.0-or-later
/* Host unit tests for the pure helpers of app_ui. */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "ui_format.h"
#include "ui_layout.h"

static int failures;
static int checks;

#define CHECK(cond) do { \
        ++checks; \
        if (!(cond)) { \
            ++failures; \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        } \
    } while (0)
#define CHECK_STR(a, b) CHECK(strcmp((a), (b)) == 0)

static void test_format_g(void)
{
    char b[16];
    ui_format_g(b, sizeof(b), 0.594f);
    CHECK_STR(b, "0,59");
    ui_format_g(b, sizeof(b), 0.595f);
    CHECK_STR(b, "0,60");
    ui_format_g(b, sizeof(b), -0.004f);   /* never "-0,00" */
    CHECK_STR(b, "0,00");
    ui_format_g(b, sizeof(b), -1.234f);   /* absolute value, direction is in the caption */
    CHECK_STR(b, "1,23");
    ui_format_g(b, sizeof(b), 1.0f);
    CHECK_STR(b, "1,00");
    ui_format_g(b, sizeof(b), 42.0f);     /* saturates */
    CHECK_STR(b, "9,99");
    ui_format_g(b, sizeof(b), NAN);
    CHECK_STR(b, "--");
    char tiny[3];
    ui_format_g(tiny, sizeof(tiny), 0.5f); /* truncated safely */
    CHECK(tiny[2] == '\0');
    ui_format_g(NULL, 4, 0.5f);
}

static void test_captions(void)
{
    CHECK_STR(ui_longitudinal_caption(-0.5f), "freinage ↑");
    CHECK_STR(ui_longitudinal_caption(0.5f), "accélération ↓");
    CHECK_STR(ui_longitudinal_caption(0.01f), "longitudinal");
    CHECK_STR(ui_longitudinal_caption(NAN), "longitudinal");
}

static void test_battery(void)
{
    char b[8];
    ui_format_battery(b, sizeof(b), 72);
    CHECK_STR(b, "72%");
    ui_format_battery(b, sizeof(b), -1);
    CHECK_STR(b, "--%");
    ui_format_battery(b, sizeof(b), 101);
    CHECK_STR(b, "--%");
    CHECK(ui_battery_fill_width(0, 28) == 1);
    CHECK(ui_battery_fill_width(100, 28) == 28);
    CHECK(ui_battery_fill_width(50, 28) == 14);
    CHECK(ui_battery_fill_width(-1, 28) == 28);
    CHECK(ui_battery_color(80, false) == 0x4BA82Eu);
    CHECK(ui_battery_color(10, false) == 0xE53935u);
    CHECK(ui_battery_color(10, true) == 0xFFFFFFu);
    CHECK(ui_battery_color(-1, false) == 0x8A8A8Au);
}

static void test_calibration_text(void)
{
    ui_calib_text_t t;
    motion_status_t st = {.state = MOTION_STATE_READY, .progress = 1.0f};
    CHECK(!ui_calibration_text(true, &st, &t));
    CHECK(ui_calibration_text(false, &st, &t)); /* IMU failure always shown */
    CHECK_STR(t.title, "Capteur indisponible");

    st = (motion_status_t) {.state = MOTION_STATE_CALIBRATING, .progress = 0.42f};
    CHECK(ui_calibration_text(true, &st, &t));
    CHECK_STR(t.title, "Calibration");
    CHECK_STR(t.line2, "42 %");
    st.still_rejected = true;
    st.progress = 0.1f;
    CHECK(ui_calibration_text(true, &st, &t));
    CHECK_STR(t.line2, "Mouvement détecté, on recommence");

    st = (motion_status_t) {.state = MOTION_STATE_LEARN_FORWARD, .progress = 1.7f};
    CHECK(ui_calibration_text(true, &st, &t));
    CHECK_STR(t.title, "Sens de marche");
    CHECK_STR(t.line2, "100 %"); /* clamped */
    CHECK(!ui_calibration_text(true, NULL, &t));
}

static void test_pixels(void)
{
    CHECK(ui_g_to_px_x(0.0f, 1.0f) == UI_CX);
    CHECK(ui_g_to_px_x(1.0f, 1.0f) == UI_CX + UI_RADIUS);
    CHECK(ui_g_to_px_x(-1.5f, 1.5f) == UI_CX - UI_RADIUS);
    CHECK(ui_g_to_px_y(1.0f, 1.0f) == UI_CY - UI_RADIUS); /* up on screen */
    CHECK(ui_g_to_px_y(0.5f, 1.0f) == UI_CY - UI_RADIUS / 2);
    CHECK(ui_g_to_px_x(NAN, 1.0f) == UI_CX);
    CHECK(ui_g_to_px_x(1.0f, 0.0f) == UI_CX);
    CHECK(ui_clamp_i32(5, 0, 3) == 3 && ui_clamp_i32(-5, 0, 3) == 0 && ui_clamp_i32(2, 0, 3) == 2);
}

static void test_phase2_formats(void)
{
    char b[24];
    ui_format_decimal(b, sizeof(b), 8.714f, 2);
    CHECK_STR(b, "8,71");
    ui_format_decimal(b, sizeof(b), 0.35f, 1);
    CHECK_STR(b, "0,4");
    ui_format_decimal(b, sizeof(b), 9.996f, 2);
    CHECK_STR(b, "10,00");
    ui_format_decimal(b, sizeof(b), 64.4f, 0);
    CHECK_STR(b, "64");
    ui_format_decimal(b, sizeof(b), NAN, 2);
    CHECK_STR(b, "--");
    ui_format_decimal(b, sizeof(b), -1.0f, 2);
    CHECK_STR(b, "--");
    ui_format_heading(b, sizeof(b), true, 247.4f);
    CHECK_STR(b, "247°");
    ui_format_heading(b, sizeof(b), true, 359.7f);
    CHECK_STR(b, "0°");
    ui_format_heading(b, sizeof(b), false, 12.0f);
    CHECK_STR(b, "--°");
    CHECK_STR(ui_cardinal16(0.0f), "N");
    CHECK_STR(ui_cardinal16(355.0f), "N");
    CHECK_STR(ui_cardinal16(247.0f), "OSO");
    CHECK_STR(ui_cardinal16(90.0f), "E");
    CHECK_STR(ui_cardinal16(200.0f), "SSO");
    CHECK_STR(ui_cardinal16(315.0f), "NO");
    ui_format_record(b, sizeof(b), 8.92f);
    CHECK_STR(b, "8,92 s");
    ui_format_record(b, sizeof(b), 0.0f);
    CHECK_STR(b, "--");
}

int main(void)
{
    test_format_g();
    test_captions();
    test_battery();
    test_calibration_text();
    test_pixels();
    test_phase2_formats();
    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
