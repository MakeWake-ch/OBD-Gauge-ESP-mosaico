// SPDX-License-Identifier: GPL-3.0-or-later
/* Host unit tests for the compass canvas renderer. */

#include <math.h>
#include <stdio.h>

#include "ui_rose.h"

static int failures;
static int checks;

#define CHECK(cond) do { \
        ++checks; \
        if (!(cond)) { \
            ++failures; \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        } \
    } while (0)

#define C UI_ROSE_SIZE / 2

/* Green channel (6 bits) of a canvas pixel. */
static int green_at(const ui_rose_t *r, int x, int y)
{
    return (r->pix[y * UI_ROSE_SIZE + x] >> 5) & 0x3F;
}

static int luma_at(const ui_rose_t *r, int x, int y)
{
    const uint16_t p = r->pix[y * UI_ROSE_SIZE + x];
    return ((p >> 11) & 0x1F) * 2 + ((p >> 5) & 0x3F) + (p & 0x1F) * 2;
}

int main(void)
{
    ui_rose_t r;
    CHECK(ui_rose_init(&r));

    /* Heading 0: the major north tick sits under the index, at the top. */
    ui_rose_render_ticks(&r, 0.0f, false);
    const int y_tick = C - 140;
    CHECK(luma_at(&r, C, y_tick) > 60);
    /* Heading 15: no tick at the top at that radius (only a short 5 deg tick). */
    ui_rose_render_ticks(&r, 15.0f, false);
    CHECK(luma_at(&r, C, y_tick) < 20);
    /* The north tick moved 15 deg anticlockwise (to the left). */
    const int nx = C + (int)lroundf(140.0f * sinf(-15.0f * 3.14159265f / 180.0f));
    const int ny = C - (int)lroundf(140.0f * cosf(-15.0f * 3.14159265f / 180.0f));
    CHECK(luma_at(&r, nx, ny) > 40);
    /* The index stays white at the top whatever the heading. */
    CHECK(luma_at(&r, C, 10) > 100);
    /* Centre is untouched (labels live there). */
    CHECK(luma_at(&r, C, C) == 0);

    /* Sectors: only the first one (0-10 deg, just right of the top) is green. */
    ui_rose_render_sectors(&r, 1ull);
    const int sx = C + (int)lroundf(150.0f * sinf(5.0f * 3.14159265f / 180.0f));
    const int sy = C - (int)lroundf(150.0f * cosf(5.0f * 3.14159265f / 180.0f));
    CHECK(green_at(&r, sx, sy) > 30);
    const int ox = C + (int)lroundf(150.0f * sinf(95.0f * 3.14159265f / 180.0f));
    const int oy = C - (int)lroundf(150.0f * cosf(95.0f * 3.14159265f / 180.0f));
    CHECK(green_at(&r, ox, oy) > 0 && green_at(&r, ox, oy) < 15);   /* dark track */
    CHECK(luma_at(&r, C, 10) == 0);   /* no index in calibration mode */

    /* Label placement: N at heading 90 sits on the left. */
    int32_t dx, dy;
    ui_rose_label_center(0.0f, 90.0f, 104.0f, &dx, &dy);
    CHECK(dx == -104 && dy == 0);
    ui_rose_label_center(180.0f, 0.0f, 110.0f, &dx, &dy);
    CHECK(dx == 0 && dy == 110);

    ui_rose_deinit(&r);
    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
