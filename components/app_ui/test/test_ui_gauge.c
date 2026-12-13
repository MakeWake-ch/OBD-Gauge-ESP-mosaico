// SPDX-License-Identifier: GPL-3.0-or-later
/* Host tests of the gauge-page model (ui_gauge.c). */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "ui_gauge.h"

static int failures;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            fprintf(stderr, "%s:%d: FAILED %s\n", __FILE__, __LINE__, #cond);  \
            failures++;                                                        \
        }                                                                      \
    } while (0)

static void test_pages(void)
{
    app_ui_gauges_t g;
    ui_gauges_default(&g);
    CHECK(g.count == 2);
    CHECK(g.pages[0].value == OBD_V_RPM && g.pages[1].value == OBD_V_COOLANT);
    CHECK(g.redline_rpm == 6500);
    CHECK(ui_gauges_sanitize(&g));

    /* Sequence: gauges, OBD, "+". */
    CHECK(ui_vpage_count(&g) == 4);
    CHECK(ui_vpage_kind(&g, 0) == UI_VPAGE_GAUGE);
    CHECK(ui_vpage_kind(&g, 1) == UI_VPAGE_GAUGE);
    CHECK(ui_vpage_kind(&g, 2) == UI_VPAGE_OBD);
    CHECK(ui_vpage_kind(&g, 3) == UI_VPAGE_PLUS);
    CHECK(ui_vpage_kind(&g, 4) == UI_VPAGE_NONE);

    /* Start page: 3 motion pages, then RPM, water, OBD, "+" (0..6). */
    CHECK(ui_start_page(-1, 3, &g) == 0);
    CHECK(ui_start_page(0, 3, &g) == 0);
    CHECK(ui_start_page(4, 3, &g) == 4);
    CHECK(ui_start_page(6, 3, &g) == 6);
    CHECK(ui_start_page(9, 3, &g) == 6);      /* pages deleted meanwhile */
    CHECK(ui_start_page(65535, 3, &g) == 6);

    /* Up to 8 gauges, then no "+" page. */
    for (int i = 0; i < 6; ++i) {
        CHECK(ui_gauges_add(&g, OBD_V_SPEED, APP_UI_GAUGE_NEEDLE));
    }
    CHECK(g.count == APP_UI_GAUGE_MAX);
    CHECK(!ui_gauges_add(&g, OBD_V_SPEED, APP_UI_GAUGE_DIGITAL));
    CHECK(ui_vpage_count(&g) == 9);
    CHECK(ui_vpage_kind(&g, 8) == UI_VPAGE_OBD);
    CHECK(ui_vpage_kind(&g, 9) == UI_VPAGE_NONE);

    /* Removing keeps the order; the last page cannot be removed. */
    CHECK(ui_gauges_remove(&g, 0));
    CHECK(g.pages[0].value == OBD_V_COOLANT);
    while (g.count > 1) {
        CHECK(ui_gauges_remove(&g, g.count - 1));
    }
    CHECK(!ui_gauges_remove(&g, 0));
    CHECK(g.count == 1 && g.pages[0].value == OBD_V_COOLANT);

    /* Corrupt configs are repaired. */
    g.count = 0;
    CHECK(!ui_gauges_sanitize(&g));
    CHECK(g.count == 2);
    g.pages[1].value = 200;
    g.pages[0].style = 9;
    g.redline_rpm = 20000;
    CHECK(!ui_gauges_sanitize(&g));
    CHECK(g.pages[1].value == OBD_V_RPM && g.pages[0].style == APP_UI_GAUGE_DIGITAL);
    CHECK(g.redline_rpm == APP_UI_REDLINE_MAX);
    g.redline_rpm = 6600; /* not on the 250 grid */
    CHECK(!ui_gauges_sanitize(&g));
    CHECK(g.redline_rpm == 6500);

    CHECK(ui_redline_step(6500, +1) == 6750);
    CHECK(ui_redline_step(6500, -1) == 6250);
    CHECK(ui_redline_step(APP_UI_REDLINE_MAX, +1) == APP_UI_REDLINE_MAX);
    CHECK(ui_redline_step(APP_UI_REDLINE_MIN, -1) == APP_UI_REDLINE_MIN);
    CHECK(ui_brightness_step(100, -1) == 90);
    CHECK(ui_brightness_step(100, +1) == 100);
    CHECK(ui_brightness_step(10, -1) == 10);
    CHECK(ui_brightness_step(37, +1) == 40);   /* off-grid value snaps first */
    app_ui_gauges_t b;
    ui_gauges_default(&b);
    CHECK(b.brightness == APP_UI_BRIGHTNESS_DEFAULT);
    b.brightness = 0;                          /* blob without brightness */
    CHECK(!ui_gauges_sanitize(&b) && b.brightness == APP_UI_BRIGHTNESS_MIN);
}

static void test_scales(void)
{
    ui_gauge_scale_t sc;
    char buf[16];
    /* Every value has a drawable tick variant. */
    for (int id = 0; id < OBD_V_COUNT; ++id) {
        ui_gauge_scale((obd_value_id_t)id, 6500, &sc);
        CHECK(ui_tick_variant(sc.intervals) >= 0);
        CHECK(sc.max > sc.min);
        CHECK(sc.intervals + 1 <= UI_SCALE_LABELS_MAX);
        CHECK(ui_gauge_title((obd_value_id_t)id)[0] != '\0');
    }
    /* The menu lists every value exactly once. */
    int seen[OBD_V_COUNT] = {0};
    for (int i = 0; i < OBD_V_COUNT; ++i) {
        CHECK(ui_menu_value_order[i] < OBD_V_COUNT);
        if (ui_menu_value_order[i] < OBD_V_COUNT) {
            seen[ui_menu_value_order[i]]++;
        }
    }
    for (int i = 0; i < OBD_V_COUNT; ++i) {
        CHECK(seen[i] == 1);
    }
    /* Fractional steps get one decimal (O2 sensor 0..1,2 V). */
    ui_gauge_scale(OBD_V_O2_S1, 6500, &sc);
    ui_gauge_label(&sc, 1, buf, sizeof(buf));
    CHECK(strcmp(buf, "0,2") == 0);
    ui_gauge_scale(OBD_V_LAMBDA_S1, 6500, &sc);
    ui_gauge_label(&sc, 2, buf, sizeof(buf));
    CHECK(strcmp(buf, "1,0") == 0);
    ui_gauge_scale(OBD_V_OIL, 6500, &sc);
    ui_gauge_label(&sc, 6, buf, sizeof(buf));
    CHECK(strcmp(buf, "150") == 0);

    /* RPM: dial end follows the red line (petrol, diesel, tuned engines). */
    ui_gauge_scale(OBD_V_RPM, 6500, &sc);
    CHECK(sc.max == 7000 && sc.intervals == 7 && sc.danger_from == 6500);
    ui_gauge_label(&sc, 3, buf, sizeof(buf));
    CHECK(strcmp(buf, "3") == 0);
    ui_gauge_scale(OBD_V_RPM, 4500, &sc); /* diesel */
    CHECK(sc.max == 6000 && sc.intervals == 6);
    ui_gauge_scale(OBD_V_RPM, 8750, &sc);
    CHECK(sc.max == 10000 && sc.intervals == 10);
    ui_gauge_scale(OBD_V_RPM, 11500, &sc);
    CHECK(sc.max == 12000 && sc.intervals == 12);

    CHECK(ui_gauge_level(&sc, 11000) == 0);
    CHECK(ui_gauge_level(&sc, 11500) == 2);

    /* Coolant: yellow from 105, red from 115, cold note under 70. */
    ui_gauge_scale(OBD_V_COOLANT, 6500, &sc);
    CHECK(ui_gauge_level(&sc, 90) == 0);
    CHECK(ui_gauge_level(&sc, 108) == 1);
    CHECK(ui_gauge_level(&sc, 116) == 2);
    CHECK(ui_gauge_level(&sc, NAN) == 0);
    CHECK(sc.cold_below == 70);
    ui_gauge_label(&sc, 0, buf, sizeof(buf));
    CHECK(strcmp(buf, "30") == 0);
    ui_gauge_label(&sc, 5, buf, sizeof(buf));
    CHECK(strcmp(buf, "130") == 0);

    ui_gauge_scale(OBD_V_TIMING, 6500, &sc);
    ui_gauge_label(&sc, 0, buf, sizeof(buf));
    CHECK(strcmp(buf, "-20") == 0);

    /* Fractions are clamped. */
    ui_gauge_scale(OBD_V_SPEED, 6500, &sc);
    CHECK(fabsf(ui_gauge_fraction(&sc, 120) - 0.5f) < 1e-6f);
    CHECK(ui_gauge_fraction(&sc, -5) == 0.0f);
    CHECK(ui_gauge_fraction(&sc, 300) == 1.0f);
    CHECK(ui_gauge_fraction(&sc, NAN) == 0.0f);

    /* Dial angles: 225 (bottom-left) through 0 (top) to 135 (bottom-right). */
    CHECK(ui_gauge_angle(0.0f) == 225);
    CHECK(ui_gauge_angle(0.5f) == 0);
    CHECK(ui_gauge_angle(1.0f) == 135);
    CHECK(ui_gauge_angle(2.0f) == 135);
    CHECK(ui_gauge_angle(NAN) == 225);
}

static void test_texts(void)
{
    char buf[16];
    ui_gauge_value_text(OBD_V_RPM, 3450.25f, buf, sizeof(buf));
    CHECK(strcmp(buf, "3450") == 0); /* no thousands separator (user choice) */
    ui_gauge_value_text(OBD_V_BATTERY, 13.46f, buf, sizeof(buf));
    CHECK(strcmp(buf, "13,5") == 0);
    ui_gauge_value_text(OBD_V_IAT, -5.0f, buf, sizeof(buf));
    CHECK(strcmp(buf, "-5") == 0);
    ui_gauge_value_text(OBD_V_IAT, -0.2f, buf, sizeof(buf));
    CHECK(strcmp(buf, "0") == 0);
    ui_gauge_value_text(OBD_V_SPEED, NAN, buf, sizeof(buf));
    CHECK(strcmp(buf, "--") == 0);
    CHECK(strcmp(ui_gauge_dial_caption(OBD_V_RPM), "×1000 tr/min") == 0);
    CHECK(strcmp(ui_gauge_dial_caption(OBD_V_COOLANT), "°C") == 0);
}

int main(void)
{
    test_pages();
    test_scales();
    test_texts();
    if (failures) {
        fprintf(stderr, "%d check(s) failed\n", failures);
        return 1;
    }
    printf("test_ui_gauge: all checks passed\n");
    return 0;
}
