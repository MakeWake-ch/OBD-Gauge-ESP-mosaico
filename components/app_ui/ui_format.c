// SPDX-License-Identifier: GPL-3.0-or-later
#include "ui_format.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "ui_layout.h"

#define LONGITUDINAL_DEADBAND_G 0.03f
#define BATTERY_LOW_PERCENT 15
#define COLOR_GREEN 0x4BA82Eu
#define COLOR_RED 0xE53935u
#define COLOR_WHITE 0xFFFFFFu
#define COLOR_GREY 0x8A8A8Au

static void copy_text(char *dst, size_t len, const char *src)
{
    if (!dst || len == 0) {
        return;
    }
    snprintf(dst, len, "%s", src ? src : "");
}

void ui_format_g(char *buf, size_t len, float g)
{
    if (!buf || len == 0) {
        return;
    }
    if (!isfinite(g)) {
        copy_text(buf, len, "--");
        return;
    }
    /* Round to hundredths in integers: no locale dependence, no "-0,00". */
    long hundredths = lroundf(fabsf(g) * 100.0f);
    if (hundredths > 999) {
        hundredths = 999;
    }
    snprintf(buf, len, "%ld,%02ld", hundredths / 100, hundredths % 100);
}

const char *ui_longitudinal_caption(float longitudinal_g)
{
    if (longitudinal_g <= -LONGITUDINAL_DEADBAND_G) {
        return "freinage ↑";
    }
    if (longitudinal_g >= LONGITUDINAL_DEADBAND_G) {
        return "accélération ↓";
    }
    return "longitudinal";
}

void ui_format_battery(char *buf, size_t len, int percent)
{
    if (!buf || len == 0) {
        return;
    }
    if (percent < 0 || percent > 100) {
        copy_text(buf, len, "--%");
        return;
    }
    snprintf(buf, len, "%d%%", percent);
}

int32_t ui_battery_fill_width(int percent, int32_t max_w)
{
    if (max_w < 1) {
        return 1;
    }
    if (percent < 0 || percent > 100) {
        return max_w; /* unknown: full outline, grey colour */
    }
    const int32_t w = (int32_t)((percent * max_w + 50) / 100);
    return ui_clamp_i32(w, 1, max_w);
}

uint32_t ui_battery_color(int percent, bool charging)
{
    if (percent < 0 || percent > 100) {
        return COLOR_GREY;
    }
    if (charging) {
        return COLOR_WHITE;
    }
    return percent <= BATTERY_LOW_PERCENT ? COLOR_RED : COLOR_GREEN;
}

bool ui_calibration_text(bool imu_ok, const motion_status_t *status, ui_calib_text_t *out)
{
    if (!out) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    if (!imu_ok) {
        copy_text(out->title, sizeof(out->title), "Capteur indisponible");
        copy_text(out->line1, sizeof(out->line1), "Accéléromètre non détecté");
        copy_text(out->line2, sizeof(out->line2), "Redémarrez l'appareil");
        return true;
    }
    if (!status || status->state == MOTION_STATE_READY) {
        return false;
    }
    int pct = (int)lroundf(status->progress * 100.0f);
    pct = pct < 0 ? 0 : (pct > 100 ? 100 : pct);
    if (status->state == MOTION_STATE_CALIBRATING) {
        copy_text(out->title, sizeof(out->title), "Calibration");
        copy_text(out->line1, sizeof(out->line1), "Gardez la voiture immobile");
        if (status->still_rejected && pct < 50) {
            copy_text(out->line2, sizeof(out->line2), "Mouvement détecté, on recommence");
        } else {
            snprintf(out->line2, sizeof(out->line2), "%d %%", pct);
        }
        return true;
    }
    copy_text(out->title, sizeof(out->title), "Sens de marche");
    copy_text(out->line1, sizeof(out->line1), "Accélérez doucement, tout droit");
    snprintf(out->line2, sizeof(out->line2), "%d %%", pct);
    return true;
}

static int32_t g_to_offset(float g, float scale_g)
{
    if (!isfinite(g) || !(scale_g > 0.0f)) {
        return 0;
    }
    return (int32_t)lroundf(g * (float)UI_RADIUS / scale_g);
}

int32_t ui_g_to_px_x(float g, float scale_g)
{
    return UI_CX + g_to_offset(g, scale_g);
}

int32_t ui_g_to_px_y(float g, float scale_g)
{
    return UI_CY - g_to_offset(g, scale_g); /* screen y grows downwards */
}

int32_t ui_clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

void ui_format_decimal(char *buf, size_t len, float value, int decimals)
{
    if (!buf || len == 0) {
        return;
    }
    if (!isfinite(value) || value < 0.0f || value >= 100000.0f) {
        copy_text(buf, len, "--");
        return;
    }
    decimals = decimals < 0 ? 0 : (decimals > 3 ? 3 : decimals);
    long scale = 1;
    for (int i = 0; i < decimals; ++i) {
        scale *= 10;
    }
    /* Integer rounding: no locale dependence. */
    const long scaled = lroundf(value * (float)scale);
    if (decimals == 0) {
        snprintf(buf, len, "%ld", scaled);
    } else {
        snprintf(buf, len, "%ld,%0*ld", scaled / scale, decimals, scaled % scale);
    }
}

void ui_format_heading(char *buf, size_t len, bool valid, float heading_deg)
{
    if (!buf || len == 0) {
        return;
    }
    if (!valid || !isfinite(heading_deg)) {
        copy_text(buf, len, "--°");
        return;
    }
    long deg = lroundf(heading_deg) % 360;
    deg = deg < 0 ? deg + 360 : deg;
    snprintf(buf, len, "%ld°", deg);
}

const char *ui_cardinal16(float heading_deg)
{
    static const char *const names[16] = {
        "N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE",
        "S", "SSO", "SO", "OSO", "O", "ONO", "NO", "NNO",
    };
    if (!isfinite(heading_deg)) {
        return "";
    }
    float h = fmodf(heading_deg, 360.0f);
    h = h < 0.0f ? h + 360.0f : h;
    return names[(int)((h + 11.25f) / 22.5f) % 16];
}

void ui_format_record(char *buf, size_t len, float seconds)
{
    if (!buf || len == 0) {
        return;
    }
    if (!(seconds > 0.0f) || !isfinite(seconds)) {
        copy_text(buf, len, "--");
        return;
    }
    char num[16];
    ui_format_decimal(num, sizeof(num), seconds, 2);
    snprintf(buf, len, "%s s", num);
}
