// SPDX-License-Identifier: GPL-3.0-or-later
/* Pure gauge-page model, see ui_gauge.h. */

#include "ui_gauge.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "ui_format.h"

const uint8_t ui_tick_counts[UI_TICK_VARIANTS] = {4, 5, 6, 7, 8, 9, 10, 12};

/* ---------- page list ---------- */

void ui_gauges_default(app_ui_gauges_t *g)
{
    memset(g, 0, sizeof(*g));
    g->count = 2;
    g->pages[0] = (app_ui_gauge_page_t) {OBD_V_RPM, APP_UI_GAUGE_DIGITAL};
    g->pages[1] = (app_ui_gauge_page_t) {OBD_V_COOLANT, APP_UI_GAUGE_DIGITAL};
    g->redline_rpm = APP_UI_REDLINE_DEFAULT;
    g->brightness = APP_UI_BRIGHTNESS_DEFAULT;
}

static uint8_t clamp_brightness(int b)
{
    if (b < APP_UI_BRIGHTNESS_MIN) {
        return APP_UI_BRIGHTNESS_MIN;
    }
    if (b > APP_UI_BRIGHTNESS_MAX) {
        return APP_UI_BRIGHTNESS_MAX;
    }
    return (uint8_t)(b - (b - APP_UI_BRIGHTNESS_MIN) % APP_UI_BRIGHTNESS_STEP);
}

uint8_t ui_brightness_step(uint8_t percent, int dir)
{
    return clamp_brightness((int)clamp_brightness(percent) +
                            (dir > 0 ? APP_UI_BRIGHTNESS_STEP : -APP_UI_BRIGHTNESS_STEP));
}

static uint16_t clamp_redline(uint16_t rpm)
{
    if (rpm < APP_UI_REDLINE_MIN) {
        return APP_UI_REDLINE_MIN;
    }
    if (rpm > APP_UI_REDLINE_MAX) {
        return APP_UI_REDLINE_MAX;
    }
    return (uint16_t)(rpm - (rpm - APP_UI_REDLINE_MIN) % APP_UI_REDLINE_STEP);
}

bool ui_gauges_sanitize(app_ui_gauges_t *g)
{
    bool ok = true;
    if (g->count < 1 || g->count > APP_UI_GAUGE_MAX) {
        ui_gauges_default(g);
        return false;
    }
    for (int i = 0; i < g->count; ++i) {
        if (g->pages[i].value >= OBD_V_COUNT) {
            g->pages[i].value = OBD_V_RPM;
            ok = false;
        }
        if (g->pages[i].style > APP_UI_GAUGE_NEEDLE) {
            g->pages[i].style = APP_UI_GAUGE_DIGITAL;
            ok = false;
        }
    }
    for (int i = g->count; i < APP_UI_GAUGE_MAX; ++i) {
        g->pages[i] = (app_ui_gauge_page_t) {0, 0};
    }
    const uint16_t rl = clamp_redline(g->redline_rpm);
    if (rl != g->redline_rpm) {
        g->redline_rpm = rl;
        ok = false;
    }
    const uint8_t b = clamp_brightness(g->brightness);
    if (b != g->brightness) {
        g->brightness = b;
        ok = false;
    }
    return ok;
}

bool ui_gauges_add(app_ui_gauges_t *g, obd_value_id_t value, app_ui_gauge_style_t style)
{
    if (g->count >= APP_UI_GAUGE_MAX || value < 0 || value >= OBD_V_COUNT) {
        return false;
    }
    g->pages[g->count++] = (app_ui_gauge_page_t) {(uint8_t)value, (uint8_t)style};
    return true;
}

bool ui_gauges_remove(app_ui_gauges_t *g, int index)
{
    if (g->count <= 1 || index < 0 || index >= g->count) {
        return false;
    }
    memmove(&g->pages[index], &g->pages[index + 1], (size_t)(g->count - index - 1) * sizeof(g->pages[0]));
    g->count--;
    g->pages[g->count] = (app_ui_gauge_page_t) {0, 0};
    return true;
}

uint16_t ui_redline_step(uint16_t rpm, int dir)
{
    const int next = (int)clamp_redline(rpm) + (dir > 0 ? APP_UI_REDLINE_STEP : -APP_UI_REDLINE_STEP);
    if (next < APP_UI_REDLINE_MIN) {
        return APP_UI_REDLINE_MIN;
    }
    return next > APP_UI_REDLINE_MAX ? APP_UI_REDLINE_MAX : (uint16_t)next;
}

int ui_vpage_count(const app_ui_gauges_t *g)
{
    return g->count + 1 + (g->count < APP_UI_GAUGE_MAX ? 1 : 0);
}

int ui_start_page(int remembered, int first_slot, const app_ui_gauges_t *g)
{
    const int total = first_slot + ui_vpage_count(g);
    if (remembered < 0) {
        return 0;
    }
    return remembered < total ? remembered : total - 1;
}

ui_vpage_kind_t ui_vpage_kind(const app_ui_gauges_t *g, int slot)
{
    if (slot < 0) {
        return UI_VPAGE_NONE;
    }
    if (slot < g->count) {
        return UI_VPAGE_GAUGE;
    }
    if (slot == g->count) {
        return UI_VPAGE_OBD;
    }
    if (slot == g->count + 1 && g->count < APP_UI_GAUGE_MAX) {
        return UI_VPAGE_PLUS;
    }
    return UI_VPAGE_NONE;
}

/* ---------- scales ---------- */

typedef struct {
    float min, max;
    uint8_t intervals;
    float warn_from, danger_from, cold_below;
} scale_row_t;

/* Ranges chosen for readable labels; one of ui_tick_counts intervals each. */
static const scale_row_t scale_rows[OBD_V_COUNT] = {
    [OBD_V_RPM] = {0, 7000, 7, NAN, 6500, NAN},              /* max from the red line */
    [OBD_V_SPEED] = {0, 240, 6, NAN, NAN, NAN},
    [OBD_V_COOLANT] = {30, 130, 5, 105, 115, 70},
    [OBD_V_LOAD] = {0, 100, 5, NAN, NAN, NAN},
    [OBD_V_MAP] = {0, 250, 5, NAN, NAN, NAN},
    [OBD_V_IAT] = {-20, 80, 5, 60, NAN, NAN},
    [OBD_V_MAF] = {0, 250, 5, NAN, NAN, NAN},
    [OBD_V_THROTTLE] = {0, 100, 5, NAN, NAN, NAN},
    [OBD_V_TIMING] = {-20, 60, 4, NAN, NAN, NAN},
    [OBD_V_BARO] = {50, 110, 6, NAN, NAN, NAN},
    [OBD_V_MODULE_VOLT] = {8, 16, 4, 14.8f, 15.5f, NAN},
    [OBD_V_BATTERY] = {8, 16, 4, 14.8f, 15.5f, NAN},
    [OBD_V_OIL] = {30, 150, 6, 120, 135, 60},
    [OBD_V_STFT1] = {-30, 30, 6, NAN, NAN, NAN},
    [OBD_V_LTFT1] = {-30, 30, 6, NAN, NAN, NAN},
    [OBD_V_STFT2] = {-30, 30, 6, NAN, NAN, NAN},
    [OBD_V_LTFT2] = {-30, 30, 6, NAN, NAN, NAN},
    [OBD_V_FUEL_PRESS] = {0, 600, 6, NAN, NAN, NAN},
    [OBD_V_O2_S1] = {0, 1.2f, 6, NAN, NAN, NAN},
    [OBD_V_O2_S2] = {0, 1.2f, 6, NAN, NAN, NAN},
    [OBD_V_O2_S3] = {0, 1.2f, 6, NAN, NAN, NAN},
    [OBD_V_O2_S4] = {0, 1.2f, 6, NAN, NAN, NAN},
    [OBD_V_RUNTIME] = {0, 120, 6, NAN, NAN, NAN},
    [OBD_V_DIST_MIL] = {0, 1000, 5, NAN, NAN, NAN},
    [OBD_V_RAIL_REL] = {0, 600, 6, NAN, NAN, NAN},
    [OBD_V_RAIL_GAUGE] = {0, 2000, 5, NAN, NAN, NAN},
    [OBD_V_LAMBDA_S1] = {0.6f, 1.4f, 4, NAN, NAN, NAN},
    [OBD_V_LAMBDA_S2] = {0.6f, 1.4f, 4, NAN, NAN, NAN},
    [OBD_V_LAMBDA_S3] = {0.6f, 1.4f, 4, NAN, NAN, NAN},
    [OBD_V_LAMBDA_S4] = {0.6f, 1.4f, 4, NAN, NAN, NAN},
    [OBD_V_EGR_CMD] = {0, 100, 5, NAN, NAN, NAN},
    [OBD_V_EGR_ERR] = {-100, 100, 4, NAN, NAN, NAN},
    [OBD_V_EVAP_PURGE] = {0, 100, 5, NAN, NAN, NAN},
    [OBD_V_FUEL_LEVEL] = {0, 100, 4, NAN, NAN, NAN},
    [OBD_V_WARMUPS] = {0, 250, 5, NAN, NAN, NAN},
    [OBD_V_DIST_CLR] = {0, 1000, 5, NAN, NAN, NAN},
    [OBD_V_EVAP_PRESS] = {-1000, 1000, 4, NAN, NAN, NAN},
    [OBD_V_CAT_B1S1] = {0, 1000, 5, 850, 950, NAN},
    [OBD_V_CAT_B2S1] = {0, 1000, 5, 850, 950, NAN},
    [OBD_V_CAT_B1S2] = {0, 1000, 5, 850, 950, NAN},
    [OBD_V_CAT_B2S2] = {0, 1000, 5, 850, 950, NAN},
    [OBD_V_ABS_LOAD] = {0, 200, 5, NAN, NAN, NAN},
    [OBD_V_CMD_LAMBDA] = {0.6f, 1.4f, 4, NAN, NAN, NAN},
    [OBD_V_REL_THROTTLE] = {0, 100, 5, NAN, NAN, NAN},
    [OBD_V_AMBIENT] = {-20, 50, 7, NAN, NAN, NAN},
    [OBD_V_THROTTLE_B] = {0, 100, 5, NAN, NAN, NAN},
    [OBD_V_THROTTLE_C] = {0, 100, 5, NAN, NAN, NAN},
    [OBD_V_PEDAL_D] = {0, 100, 5, NAN, NAN, NAN},
    [OBD_V_PEDAL_E] = {0, 100, 5, NAN, NAN, NAN},
    [OBD_V_PEDAL_F] = {0, 100, 5, NAN, NAN, NAN},
    [OBD_V_CMD_THROTTLE] = {0, 100, 5, NAN, NAN, NAN},
    [OBD_V_TIME_MIL] = {0, 1000, 5, NAN, NAN, NAN},
    [OBD_V_TIME_CLR] = {0, 1000, 5, NAN, NAN, NAN},
    [OBD_V_ETHANOL] = {0, 100, 5, NAN, NAN, NAN},
    [OBD_V_RAIL_ABS] = {0, 2000, 5, NAN, NAN, NAN},
    [OBD_V_REL_PEDAL] = {0, 100, 5, NAN, NAN, NAN},
    [OBD_V_INJ_TIMING] = {-20, 40, 6, NAN, NAN, NAN},
    [OBD_V_FUEL_RATE] = {0, 30, 6, NAN, NAN, NAN},
    [OBD_V_TORQUE_DEM] = {0, 100, 5, NAN, NAN, NAN},
    [OBD_V_TORQUE_ACT] = {0, 100, 5, NAN, NAN, NAN},
    [OBD_V_TORQUE_REF] = {0, 500, 5, NAN, NAN, NAN},
};

void ui_gauge_scale(obd_value_id_t id, uint16_t redline_rpm, ui_gauge_scale_t *out)
{
    if (id < 0 || id >= OBD_V_COUNT) {
        id = OBD_V_RPM;
    }
    const scale_row_t *r = &scale_rows[id];
    *out = (ui_gauge_scale_t) {r->min, r->max, r->intervals, 1.0f, r->warn_from, r->danger_from, r->cold_below};
    if (id == OBD_V_RPM) {
        /* Dial end: first whole thousand with a tick variant, at least
         * 500 rpm above the red line. */
        static const uint16_t ends[] = {6000, 7000, 8000, 9000, 10000, 12000};
        const uint16_t rl = clamp_redline(redline_rpm);
        uint16_t end = ends[sizeof(ends) / sizeof(ends[0]) - 1];
        for (size_t i = 0; i < sizeof(ends) / sizeof(ends[0]); ++i) {
            if (ends[i] >= rl + 500) {
                end = ends[i];
                break;
            }
        }
        out->max = end;
        out->intervals = (uint8_t)(end / 1000);
        out->label_div = 1000.0f;
        out->danger_from = rl;
    }
}

float ui_gauge_fraction(const ui_gauge_scale_t *sc, float v)
{
    if (!isfinite(v) || sc->max <= sc->min) {
        return 0.0f;
    }
    const float f = (v - sc->min) / (sc->max - sc->min);
    return f < 0.0f ? 0.0f : f > 1.0f ? 1.0f : f;
}

int ui_gauge_level(const ui_gauge_scale_t *sc, float v)
{
    if (!isfinite(v)) {
        return 0;
    }
    if (isfinite(sc->danger_from) && v >= sc->danger_from) {
        return 2;
    }
    if (isfinite(sc->warn_from) && v >= sc->warn_from) {
        return 1;
    }
    return 0;
}

int ui_tick_variant(uint8_t intervals)
{
    for (int i = 0; i < UI_TICK_VARIANTS; ++i) {
        if (ui_tick_counts[i] == intervals) {
            return i;
        }
    }
    return -1;
}

void ui_gauge_label(const ui_gauge_scale_t *sc, int i, char *buf, size_t len)
{
    const float step = (sc->max - sc->min) / (float)sc->intervals / sc->label_div;
    const float v = sc->min / sc->label_div + step * (float)i;
    /* Whole labels, one decimal when the step is a fraction (O2 0,2 V,
     * lambda 0,8). */
    const bool whole = fabsf(step - roundf(step)) < 1e-3f;
    if (whole) {
        snprintf(buf, len, "%d", (int)lroundf(v));
    } else {
        ui_format_decimal(buf, len, v, 1);
    }
}

int32_t ui_gauge_angle(float fraction)
{
    if (!(fraction > 0.0f)) {
        fraction = 0.0f;
    } else if (fraction > 1.0f) {
        fraction = 1.0f;
    }
    const int32_t a = UI_DIAL_START_DEG + (int32_t)lroundf(fraction * (float)UI_DIAL_SWEEP_DEG);
    return a % 360;
}

void ui_gauge_value_text(obd_value_id_t id, float v, char *buf, size_t len)
{
    const obd_value_info_t *info = obd_value_info(id);
    if (!info || !isfinite(v)) {
        snprintf(buf, len, "--");
        return;
    }
    char num[16];
    ui_format_decimal(num, sizeof(num), fabsf(v), info->decimals);
    const bool negative = v < 0.0f && strcmp(num, "0") != 0;
    snprintf(buf, len, "%s%s", negative ? "-" : "", num);
}

const uint8_t ui_menu_value_order[OBD_V_COUNT] = {
    OBD_V_RPM, OBD_V_SPEED, OBD_V_COOLANT, OBD_V_OIL, OBD_V_BATTERY, OBD_V_MODULE_VOLT,
    OBD_V_LOAD, OBD_V_ABS_LOAD, OBD_V_MAP, OBD_V_BARO, OBD_V_IAT, OBD_V_AMBIENT, OBD_V_MAF,
    OBD_V_TIMING, OBD_V_THROTTLE, OBD_V_REL_THROTTLE, OBD_V_CMD_THROTTLE, OBD_V_THROTTLE_B,
    OBD_V_THROTTLE_C, OBD_V_PEDAL_D, OBD_V_PEDAL_E, OBD_V_PEDAL_F, OBD_V_REL_PEDAL,
    OBD_V_STFT1, OBD_V_LTFT1, OBD_V_STFT2, OBD_V_LTFT2, OBD_V_O2_S1, OBD_V_O2_S2, OBD_V_O2_S3,
    OBD_V_O2_S4, OBD_V_LAMBDA_S1, OBD_V_LAMBDA_S2, OBD_V_LAMBDA_S3, OBD_V_LAMBDA_S4,
    OBD_V_CMD_LAMBDA, OBD_V_FUEL_LEVEL, OBD_V_FUEL_RATE, OBD_V_FUEL_PRESS, OBD_V_RAIL_REL,
    OBD_V_RAIL_GAUGE, OBD_V_RAIL_ABS, OBD_V_INJ_TIMING, OBD_V_ETHANOL, OBD_V_CAT_B1S1,
    OBD_V_CAT_B1S2, OBD_V_CAT_B2S1, OBD_V_CAT_B2S2, OBD_V_EGR_CMD, OBD_V_EGR_ERR,
    OBD_V_EVAP_PURGE, OBD_V_EVAP_PRESS, OBD_V_TORQUE_DEM, OBD_V_TORQUE_ACT, OBD_V_TORQUE_REF,
    OBD_V_RUNTIME, OBD_V_WARMUPS, OBD_V_DIST_MIL, OBD_V_TIME_MIL, OBD_V_DIST_CLR, OBD_V_TIME_CLR,
};

const char *ui_gauge_title(obd_value_id_t id)
{
    static const char *const titles[OBD_V_COUNT] = {
        [OBD_V_RPM] = "RÉGIME",
        [OBD_V_SPEED] = "VITESSE",
        [OBD_V_COOLANT] = "EAU",
        [OBD_V_LOAD] = "CHARGE",
        [OBD_V_MAP] = "PRESSION ADM.",
        [OBD_V_IAT] = "AIR ADMISSION",
        [OBD_V_MAF] = "DÉBIT D'AIR",
        [OBD_V_THROTTLE] = "PAPILLON",
        [OBD_V_TIMING] = "AVANCE",
        [OBD_V_BARO] = "PRESSION ATM.",
        [OBD_V_MODULE_VOLT] = "TENSION ECU",
        [OBD_V_BATTERY] = "BATTERIE",
        [OBD_V_OIL] = "HUILE",
        [OBD_V_STFT1] = "CORR. COURTE B1",
        [OBD_V_LTFT1] = "CORR. LONGUE B1",
        [OBD_V_STFT2] = "CORR. COURTE B2",
        [OBD_V_LTFT2] = "CORR. LONGUE B2",
        [OBD_V_FUEL_PRESS] = "PRESSION CARB.",
        [OBD_V_O2_S1] = "SONDE O2 1",
        [OBD_V_O2_S2] = "SONDE O2 2",
        [OBD_V_O2_S3] = "SONDE O2 3",
        [OBD_V_O2_S4] = "SONDE O2 4",
        [OBD_V_RUNTIME] = "TEMPS MOTEUR",
        [OBD_V_DIST_MIL] = "DIST. VOYANT",
        [OBD_V_RAIL_REL] = "RAMPE RELATIVE",
        [OBD_V_RAIL_GAUGE] = "PRESSION RAMPE",
        [OBD_V_LAMBDA_S1] = "LAMBDA 1",
        [OBD_V_LAMBDA_S2] = "LAMBDA 2",
        [OBD_V_LAMBDA_S3] = "LAMBDA 3",
        [OBD_V_LAMBDA_S4] = "LAMBDA 4",
        [OBD_V_EGR_CMD] = "EGR COMMANDÉE",
        [OBD_V_EGR_ERR] = "ERREUR EGR",
        [OBD_V_EVAP_PURGE] = "PURGE CANISTER",
        [OBD_V_FUEL_LEVEL] = "CARBURANT",
        [OBD_V_WARMUPS] = "CHAUFFES",
        [OBD_V_DIST_CLR] = "DIST. EFFACEMENT",
        [OBD_V_EVAP_PRESS] = "PRESSION EVAP",
        [OBD_V_CAT_B1S1] = "CATA B1 S1",
        [OBD_V_CAT_B2S1] = "CATA B2 S1",
        [OBD_V_CAT_B1S2] = "CATA B1 S2",
        [OBD_V_CAT_B2S2] = "CATA B2 S2",
        [OBD_V_ABS_LOAD] = "CHARGE ABSOLUE",
        [OBD_V_CMD_LAMBDA] = "LAMBDA COMMANDÉ",
        [OBD_V_REL_THROTTLE] = "PAPILLON REL.",
        [OBD_V_AMBIENT] = "AIR EXTÉRIEUR",
        [OBD_V_THROTTLE_B] = "PAPILLON B",
        [OBD_V_THROTTLE_C] = "PAPILLON C",
        [OBD_V_PEDAL_D] = "PÉDALE D",
        [OBD_V_PEDAL_E] = "PÉDALE E",
        [OBD_V_PEDAL_F] = "PÉDALE F",
        [OBD_V_CMD_THROTTLE] = "PAPILLON CMD",
        [OBD_V_TIME_MIL] = "TEMPS VOYANT",
        [OBD_V_TIME_CLR] = "TEMPS EFFACEMENT",
        [OBD_V_ETHANOL] = "ÉTHANOL",
        [OBD_V_RAIL_ABS] = "RAMPE ABSOLUE",
        [OBD_V_REL_PEDAL] = "PÉDALE RELATIVE",
        [OBD_V_INJ_TIMING] = "CALAGE INJECTION",
        [OBD_V_FUEL_RATE] = "CONSOMMATION",
        [OBD_V_TORQUE_DEM] = "COUPLE DEMANDÉ",
        [OBD_V_TORQUE_ACT] = "COUPLE RÉEL",
        [OBD_V_TORQUE_REF] = "COUPLE RÉF.",
    };
    return (id >= 0 && id < OBD_V_COUNT) ? titles[id] : "";
}

const char *ui_gauge_dial_caption(obd_value_id_t id)
{
    if (id == OBD_V_RPM) {
        return "×1000 tr/min";
    }
    const obd_value_info_t *info = obd_value_info(id);
    return info ? info->unit : "";
}
