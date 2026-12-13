// SPDX-License-Identifier: GPL-3.0-or-later
/* Host unit tests for the canvas trace renderer. */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ui_trace.h"

static int failures;
static int checks;

#define CHECK(cond) do { \
        ++checks; \
        if (!(cond)) { \
            ++failures; \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        } \
    } while (0)

#define N UI_TRACE_SIZE
#define C (N / 2)

static int brightness(const ui_trace_t *t, int x, int y)
{
    const uint16_t p = t->pix[y * N + x];
    return ((p >> 11) & 0x1F) + ((p >> 5) & 0x3F) / 2 + (p & 0x1F);
}

static void test_background(void)
{
    ui_trace_t t;
    CHECK(!ui_trace_init(&t, 0.0f));
    CHECK(!ui_trace_init(&t, 200.0f)); /* ring would not fit */
    CHECK(ui_trace_init(&t, 150.0f));
    CHECK(t.pix[0] == 0);                         /* corner: black */
    CHECK(brightness(&t, C, C + 150) > 0);        /* outer ring drawn */
    CHECK(brightness(&t, C + 75, C) > 0);         /* half ring / crosshair */
    CHECK(brightness(&t, C + 40, C + 40) == 0);   /* between rings: black */
    CHECK(brightness(&t, C, 0) == 0);             /* crosshair stops at the ring */
    ui_trace_rect_t r;
    CHECK(ui_trace_take_dirty(&t, &r));           /* first frame: full repaint */
    CHECK(r.x == 0 && r.y == 0 && r.w == N && r.h == N);
    CHECK(!ui_trace_take_dirty(&t, &r));
    ui_trace_deinit(&t);
    CHECK(t.pix == NULL && t.bg == NULL);
    ui_trace_deinit(&t);                          /* idempotent */
}

static void test_trace_fades_and_clears(void)
{
    ui_trace_t t;
    CHECK(ui_trace_init(&t, 150.0f));
    ui_trace_rect_t r;
    (void)ui_trace_take_dirty(&t, &r);

    /* Horizontal line from x=60 (oldest) to x=240 (newest) at y=100. */
    float xs[19], ys[19];
    for (int i = 0; i < 19; ++i) {
        xs[i] = 60.0f + 10.0f * (float)i;
        ys[i] = 100.0f;
    }
    ui_trace_render(&t, xs, ys, 19);
    const int newest = brightness(&t, 235, 100);
    const int oldest = brightness(&t, 65, 100);
    CHECK(newest > 0 && oldest > 0);
    CHECK(newest > oldest * 3);                    /* clearly fading */
    CHECK(brightness(&t, 150, 110) == 0);          /* thin: nothing 10 px away */
    CHECK(ui_trace_take_dirty(&t, &r));
    CHECK(r.x <= 60 && r.x + r.w >= 240 && r.y <= 98 && r.y + r.h >= 102 && r.h < 20);

    /* Clearing restores the exact background in the old area. */
    ui_trace_render(&t, xs, ys, 0);
    CHECK(memcmp(t.pix, t.bg, (size_t)N * N * 2) == 0);
    CHECK(ui_trace_take_dirty(&t, &r));            /* old area must be repainted */
    CHECK(r.w > 0);
    CHECK(!ui_trace_take_dirty(&t, &r));

    /* Off-canvas and non-finite points are safe. */
    float bx[3] = {-500.0f, 1000.0f, NAN};
    float by[3] = {-500.0f, 1000.0f, 5.0f};
    ui_trace_render(&t, bx, by, 3);
    ui_trace_render(&t, NULL, NULL, 5);
    ui_trace_render(NULL, xs, ys, 2);
    ui_trace_deinit(&t);
}

static void test_copy(void)
{
    ui_trace_t t;
    CHECK(ui_trace_init(&t, 150.0f));
    uint16_t out565[4 * 2];
    ui_trace_copy(&t, C - 2, C + 150, 4, 2, out565, 4 * 2, false);
    CHECK(out565[2] == t.pix[(C + 150) * N + C]);
    uint8_t out888[4 * 3];
    ui_trace_copy(&t, C, C + 150, 4, 1, out888, sizeof(out888), true);
    CHECK(out888[0] > 0 || out888[1] > 0);
    ui_trace_copy(&t, N - 1, N - 1, 4, 1, out565, 8, false); /* partially outside */
    CHECK(out565[1] == 0);
    ui_trace_deinit(&t);
}

int main(void)
{
    test_background();
    test_trace_fades_and_clears();
    test_copy();
    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
