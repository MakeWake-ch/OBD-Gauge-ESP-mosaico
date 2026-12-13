// SPDX-License-Identifier: GPL-3.0-or-later
/* Host tests of the ELM327 parser and PID formulas, with traces in the
 * formats seen from genuine adapters and v1.5 clones. */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../obd_dtc_table.h"
#include "obd_dtc.h"
#include "obd_elm.h"
#include "obd_pid.h"
#include "obd_sched.h"
#include "obd_view.h"

static int failures;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            fprintf(stderr, "%s:%d: FAILED %s\n", __FILE__, __LINE__, #cond);  \
            failures++;                                                        \
        }                                                                      \
    } while (0)

static void feed_str(elm_rx_t *rx, const char *s)
{
    elm_rx_feed(rx, (const uint8_t *)s, strlen(s));
}

static void test_rx_framing(void)
{
    elm_rx_t rx;
    elm_rx_reset(&rx);
    feed_str(&rx, "41 0C 1A");
    CHECK(!rx.complete);
    const uint8_t tail[] = {' ', 'F', '8', '\r', '\r', '>', 'X'};
    const size_t used = elm_rx_feed(&rx, tail, sizeof(tail));
    CHECK(rx.complete);
    CHECK(used == 6);
    CHECK(strcmp(rx.buf, "41 0C 1A F8\r\r") == 0);

    /* NUL bytes from clones are dropped. */
    elm_rx_reset(&rx);
    const uint8_t nul[] = {'O', 0, 'K', '\r', '>'};
    elm_rx_feed(&rx, nul, sizeof(nul));
    CHECK(rx.complete && strcmp(rx.buf, "OK\r") == 0);

    /* Overflow is reported, never silently truncated. */
    elm_rx_reset(&rx);
    static char big[ELM_RX_MAX + 20];
    memset(big, 'A', sizeof(big));
    elm_rx_feed(&rx, (const uint8_t *)big, sizeof(big));
    CHECK(rx.overflow && !rx.complete);
}

static void test_classify(void)
{
    CHECK(elm_classify("OK\r\r", "ATE0") == ELM_RESP_OK);
    CHECK(elm_classify("ATE0\rOK\r\r", "ATE0") == ELM_RESP_OK);      /* echo still on */
    CHECK(elm_classify("\r\rELM327 v1.5\r\r", "ATZ") == ELM_RESP_TEXT);
    CHECK(elm_classify("ATZ\r\r\rELM327 v1.5\r\r", "ATZ") == ELM_RESP_TEXT);
    CHECK(elm_classify("12.6V\r", "ATRV") == ELM_RESP_TEXT);
    CHECK(elm_classify("NO DATA\r\r", "0142") == ELM_RESP_NO_DATA);
    CHECK(elm_classify("SEARCHING...\rUNABLE TO CONNECT\r\r", "0100") == ELM_RESP_UNABLE);
    CHECK(elm_classify("BUS INIT: ...ERROR\r\r", "0100") == ELM_RESP_BUS_INIT_ERROR);
    CHECK(elm_classify("BUS INIT: ...OK\r41 00 BE 3E B8 11 \r\r", "0100") == ELM_RESP_DATA);
    CHECK(elm_classify("SEARCHING...\r41 00 BE 3E B8 11 \r\r", "0100") == ELM_RESP_DATA);
    CHECK(elm_classify("STOPPED\r\r", "010C") == ELM_RESP_STOPPED);
    CHECK(elm_classify("?\r\r", "ATXX") == ELM_RESP_UNKNOWN_CMD);
    CHECK(elm_classify("BUS ERROR\r", "010C") == ELM_RESP_BUS_ERROR);
    CHECK(elm_classify("CAN ERROR\r", "010C") == ELM_RESP_BUS_ERROR);
    CHECK(elm_classify("\r\r", "010C") == ELM_RESP_EMPTY);
    CHECK(elm_classify("410C1AF8\r", "010C") == ELM_RESP_DATA);     /* ATS0 */
}

static void test_mode01(void)
{
    uint8_t d[8];
    CHECK(elm_parse_mode01("41 0C 1A F8 \r\r", 0x0C, d, sizeof(d)) == 2);
    CHECK(d[0] == 0x1A && d[1] == 0xF8);
    CHECK(elm_parse_mode01("410C1AF8\r", 0x0C, d, sizeof(d)) == 2);
    CHECK(elm_parse_mode01("SEARCHING...\r41 0D 32\r", 0x0D, d, sizeof(d)) == 1 && d[0] == 0x32);
    /* Wrong PID or malformed lines are ignored. */
    CHECK(elm_parse_mode01("41 0D 32\r", 0x0C, d, sizeof(d)) == 0);
    CHECK(elm_parse_mode01("41 0C 1A F\r", 0x0C, d, sizeof(d)) == 0);
    CHECK(elm_parse_mode01("NO DATA\r", 0x0C, d, sizeof(d)) == 0);
    CHECK(elm_parse_mode01("7F 01 12\r", 0x0C, d, sizeof(d)) == 0);
    /* Two ECUs: the first answer is used. */
    CHECK(elm_parse_mode01("41 05 7B\r41 05 7C\r", 0x05, d, sizeof(d)) == 1 && d[0] == 0x7B);
    /* Echo line of the request does not match. */
    CHECK(elm_parse_mode01("010C\r41 0C 0B B8\r", 0x0C, d, sizeof(d)) == 2 && d[0] == 0x0B);
}

static void test_supported(void)
{
    uint8_t bm[32] = {0};
    /* BE 1F B8 13: PIDs 01 03 04 05 06 07 0C 0D 0E 0F 10 11 13 15 1C 1F 20 */
    CHECK(elm_parse_supported("BUS INIT: ...OK\r41 00 BE 1F B8 13\r", 0x00, bm));
    const uint8_t yes[] = {0x01, 0x03, 0x04, 0x05, 0x06, 0x07, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11, 0x13,
                           0x15, 0x1C, 0x1F, 0x20};
    for (size_t i = 0; i < sizeof(yes); ++i) {
        CHECK(elm_pid_supported(bm, yes[i]));
    }
    CHECK(!elm_pid_supported(bm, 0x02));
    CHECK(!elm_pid_supported(bm, 0x0B));
    CHECK(!elm_pid_supported(bm, 0x21));
    /* Second ECU bitmap is merged. */
    CHECK(elm_parse_supported("41 00 00 20 00 00\r", 0x00, bm));
    CHECK(elm_pid_supported(bm, 0x0B));
    /* Range 0x40: bit for 0x42. */
    CHECK(elm_parse_supported("41 40 40 00 00 00\r", 0x40, bm));
    CHECK(elm_pid_supported(bm, 0x42));
    uint8_t empty[32] = {0};
    CHECK(!elm_parse_supported("NO DATA\r", 0x20, empty));
}

static void test_misc_parsers(void)
{
    float v = 0.0f;
    CHECK(elm_parse_voltage("12.6V\r", &v) && fabsf(v - 12.6f) < 1e-3f);
    CHECK(elm_parse_voltage("ATRV\r14,1V\r", &v) && fabsf(v - 14.1f) < 1e-3f);
    CHECK(!elm_parse_voltage("?\r", &v));
    char ver[32];
    CHECK(elm_parse_version("ATZ\r\r\rELM327 v1.5\r\r", ver, sizeof(ver)) && strcmp(ver, "ELM327 v1.5") == 0);
    CHECK(!elm_parse_version("OK\r", ver, sizeof(ver)));
    CHECK(elm_parse_protocol("A3\r") == 3);
    CHECK(elm_parse_protocol("5\r") == 5);
    CHECK(elm_parse_protocol("A6\r") == 6);
    CHECK(elm_parse_protocol("AA\r") == 10);
    CHECK(elm_parse_protocol("?\r") == 0);
    CHECK(strcmp(elm_protocol_name(3), "ISO 9141-2") == 0);
    CHECK(strcmp(elm_protocol_name(99), "inconnu") == 0);
}

static void test_pid_formulas(void)
{
    float v;
    const uint8_t rpm[] = {0x1A, 0xF8};
    CHECK(obd_value_decode(OBD_V_RPM, rpm, 2, &v) && fabsf(v - 1726.0f) < 1e-3f);
    CHECK(!obd_value_decode(OBD_V_RPM, rpm, 1, &v));
    const uint8_t cool[] = {0x7B};
    CHECK(obd_value_decode(OBD_V_COOLANT, cool, 1, &v) && fabsf(v - 83.0f) < 1e-3f);
    const uint8_t full[] = {0xFF};
    CHECK(obd_value_decode(OBD_V_THROTTLE, full, 1, &v) && fabsf(v - 100.0f) < 1e-3f);
    const uint8_t maf[] = {0x01, 0x2C};
    CHECK(obd_value_decode(OBD_V_MAF, maf, 2, &v) && fabsf(v - 3.0f) < 1e-3f);
    const uint8_t adv[] = {0x90};
    CHECK(obd_value_decode(OBD_V_TIMING, adv, 1, &v) && fabsf(v - 8.0f) < 1e-3f);
    const uint8_t volt[] = {0x36, 0xB0};
    CHECK(obd_value_decode(OBD_V_MODULE_VOLT, volt, 2, &v) && fabsf(v - 14.0f) < 1e-3f);
    CHECK(!obd_value_decode(OBD_V_BATTERY, volt, 2, &v));
    CHECK(obd_value_for_pid(0x0D) == OBD_V_SPEED);
    CHECK(obd_value_for_pid(0x99) == OBD_V_COUNT);
    CHECK(obd_value_for_pid(OBD_PID_NONE) == OBD_V_COUNT);

    /* Added values (SAE J1979 examples). */
    const uint8_t oil[] = {0x82};
    CHECK(obd_value_decode(OBD_V_OIL, oil, 1, &v) && fabsf(v - 90.0f) < 1e-3f);
    CHECK(obd_value_for_pid(0x5C) == OBD_V_OIL);
    const uint8_t trim_lean[] = {0x80}, trim_rich[] = {0x70};
    CHECK(obd_value_decode(OBD_V_STFT1, trim_lean, 1, &v) && fabsf(v) < 1e-3f);
    CHECK(obd_value_decode(OBD_V_LTFT1, trim_rich, 1, &v) && fabsf(v + 12.5f) < 1e-3f);
    const uint8_t o2[] = {0x5A, 0xFF};
    CHECK(obd_value_decode(OBD_V_O2_S1, o2, 2, &v) && fabsf(v - 0.45f) < 1e-3f);
    CHECK(!obd_value_decode(OBD_V_O2_S1, o2, 1, &v));
    const uint8_t lambda[] = {0x80, 0x00, 0x80, 0x00};
    CHECK(obd_value_decode(OBD_V_LAMBDA_S1, lambda, 4, &v) && fabsf(v - 1.0f) < 1e-3f);
    CHECK(!obd_value_decode(OBD_V_LAMBDA_S1, lambda, 2, &v));
    const uint8_t cat[] = {0x1F, 0x40};  /* 8000 / 10 - 40 */
    CHECK(obd_value_decode(OBD_V_CAT_B1S1, cat, 2, &v) && fabsf(v - 760.0f) < 1e-2f);
    const uint8_t evap[] = {0xFF, 0x9C}; /* -100 / 4 */
    CHECK(obd_value_decode(OBD_V_EVAP_PRESS, evap, 2, &v) && fabsf(v + 25.0f) < 1e-3f);
    const uint8_t run[] = {0x0E, 0x10};  /* 3600 s */
    CHECK(obd_value_decode(OBD_V_RUNTIME, run, 2, &v) && fabsf(v - 60.0f) < 1e-3f);
    const uint8_t rate[] = {0x00, 0xC8}; /* 200 / 20 */
    CHECK(obd_value_decode(OBD_V_FUEL_RATE, rate, 2, &v) && fabsf(v - 10.0f) < 1e-3f);
    const uint8_t torque[] = {0xAF};     /* 175 - 125 */
    CHECK(obd_value_decode(OBD_V_TORQUE_ACT, torque, 1, &v) && fabsf(v - 50.0f) < 1e-3f);
    const uint8_t rail[] = {0x07, 0xD0}; /* 2000 x 10 kPa = 200 bar */
    CHECK(obd_value_decode(OBD_V_RAIL_GAUGE, rail, 2, &v) && fabsf(v - 200.0f) < 1e-2f);
    const uint8_t abs_load[] = {0x01, 0x7E}; /* 382 * 100 / 255 */
    CHECK(obd_value_decode(OBD_V_ABS_LOAD, abs_load, 2, &v) && fabsf(v - 149.8f) < 0.1f);

    /* Catalogue: each PID once, every value named, masks fit 64 bits. */
    for (int i = 0; i < OBD_V_COUNT; ++i) {
        const obd_value_info_t *info = obd_value_info((obd_value_id_t)i);
        CHECK(info && info->name && info->name[0] && info->unit && info->refresh_ms > 0);
        CHECK(info->pid == OBD_PID_NONE || obd_value_for_pid(info->pid) == (obd_value_id_t)i);
        CHECK(info->min < info->max);
    }
    volatile obd_value_mask_t all = OBD_VALUES_ALL; /* volatile: no constant-condition warning */
    CHECK((all & OBD_VALUE_BIT(OBD_V_COUNT - 1)) != 0);
    CHECK((all >> (OBD_V_COUNT - 1)) == 1u);
}

/* Simulates a link answering one request every step_ms; returns the count
 * per value and the longest gap between two requests of a value. */
static void run_sched(obd_value_mask_t enabled, int64_t step_ms, int64_t duration_ms, int counts[OBD_V_COUNT],
                      int64_t max_gap[OBD_V_COUNT])
{
    obd_sched_t sched;
    int64_t last[OBD_V_COUNT];
    obd_sched_reset(&sched, enabled, 0);
    for (int i = 0; i < OBD_V_COUNT; ++i) {
        counts[i] = 0;
        max_gap[i] = 0;
        last[i] = 0;
    }
    for (int64_t t = 0; t < duration_ms; t += step_ms) {
        const obd_value_id_t id = obd_sched_next(&sched, t);
        CHECK(id < OBD_V_COUNT && (enabled & OBD_VALUE_BIT(id)));
        if (id >= OBD_V_COUNT) {
            return;
        }
        obd_sched_mark(&sched, id, t);
        if (t - last[id] > max_gap[id]) {
            max_gap[id] = t - last[id];
        }
        last[id] = t;
        counts[id]++;
    }
}

static void test_sched(void)
{
    int counts[OBD_V_COUNT];
    int64_t gap[OBD_V_COUNT];
    const obd_value_mask_t page = OBD_VALUE_BIT(OBD_V_RPM) | OBD_VALUE_BIT(OBD_V_SPEED) |
                          OBD_VALUE_BIT(OBD_V_COOLANT) | OBD_VALUE_BIT(OBD_V_BATTERY);

    /* Bench measure on K-Line: ~3.5 requests/s. RPM gets most of the link,
     * nothing ever reaches its stale age. */
    run_sched(page, 285, 60000, counts, gap);
    const int total = counts[OBD_V_RPM] + counts[OBD_V_SPEED] + counts[OBD_V_COOLANT] + counts[OBD_V_BATTERY];
    CHECK(counts[OBD_V_RPM] * 2 > total);
    CHECK(counts[OBD_V_SPEED] > counts[OBD_V_COOLANT]);
    CHECK(gap[OBD_V_RPM] <= 3 * 285);
    for (int i = 0; i < OBD_V_COUNT; ++i) {
        if (page & OBD_VALUE_BIT(i)) {
            CHECK(gap[i] < (int64_t)obd_value_stale_ms((obd_value_id_t)i));
        } else {
            CHECK(counts[i] == 0);
        }
    }

    /* Slow link (2.5 requests/s) and six values: still no stale value. */
    const obd_value_mask_t many = page | OBD_VALUE_BIT(OBD_V_LOAD) | OBD_VALUE_BIT(OBD_V_IAT);
    run_sched(many, 400, 120000, counts, gap);
    for (int i = 0; i < OBD_V_COUNT; ++i) {
        if (many & OBD_VALUE_BIT(i)) {
            CHECK(counts[i] > 0);
            CHECK(gap[i] < (int64_t)obd_value_stale_ms((obd_value_id_t)i));
            if (gap[i] >= (int64_t)obd_value_stale_ms((obd_value_id_t)i)) {
                fprintf(stderr, "  value %d gap %lld\n", i, (long long)gap[i]);
            }
        }
    }

    /* Fast link: RPM close to its 150 ms target, coolant near 2 s. */
    run_sched(page, 50, 60000, counts, gap);
    CHECK(counts[OBD_V_RPM] >= 60000 / 150 - 5);
    CHECK(counts[OBD_V_COOLANT] <= 60000 / 2000 + 5);

    /* Enabling a value makes it due at once; nothing enabled -> none. */
    obd_sched_t s;
    obd_sched_reset(&s, OBD_VALUE_BIT(OBD_V_RPM), 0);
    obd_sched_mark(&s, OBD_V_RPM, 10);
    obd_sched_enable(&s, OBD_VALUE_BIT(OBD_V_RPM) | OBD_VALUE_BIT(OBD_V_COOLANT), 0, 20);
    CHECK(obd_sched_next(&s, 20) == OBD_V_COOLANT);
    obd_sched_enable(&s, 0, 0, 30);
    CHECK(obd_sched_next(&s, 30) == OBD_V_COUNT);

    /* Background values (other gauge pages): slow share, no spare
     * requests, and due at once when brought on screen. */
    obd_sched_reset(&s, 0, 0);
    obd_sched_enable(&s, OBD_VALUE_BIT(OBD_V_SPEED) | OBD_VALUE_BIT(OBD_V_BATTERY),
                     OBD_VALUE_BIT(OBD_V_RPM) | OBD_VALUE_BIT(OBD_V_COOLANT), 0);
    int bg_counts[OBD_V_COUNT] = {0};
    for (int64_t t = 0; t < 60000; t += 100) {
        const obd_value_id_t id = obd_sched_next(&s, t);
        CHECK(id < OBD_V_COUNT);
        obd_sched_mark(&s, id, t);
        bg_counts[id]++;
    }
    CHECK(bg_counts[OBD_V_SPEED] > bg_counts[OBD_V_RPM]);   /* spare requests go on screen */
    CHECK(bg_counts[OBD_V_RPM] >= 60000 / (150 * OBD_SCHED_BACKGROUND_FACTOR) - 5);
    CHECK(bg_counts[OBD_V_COOLANT] <= 60000 / (2000 * OBD_SCHED_BACKGROUND_FACTOR) + 3);
    obd_sched_enable(&s, OBD_VALUE_BIT(OBD_V_RPM), OBD_VALUE_BIT(OBD_V_SPEED), 60000);
    CHECK(obd_sched_next(&s, 60000) == OBD_V_RPM);

    /* Stale ages: never below the 3 s floor, slow values get 3 periods. */
    CHECK(obd_value_stale_ms(OBD_V_RPM) == OBD_STALE_MS);
    CHECK(obd_value_stale_ms(OBD_V_COOLANT) == 6000u);
    CHECK(obd_value_stale_ms(OBD_V_BATTERY) == 6000u);
}

static void test_dtc(void)
{
    char text[OBD_DTC_TEXT_LEN];
    char desc[OBD_DTC_DESC_LEN];
    obd_dtc_format(0x0301, text);
    CHECK(strcmp(text, "P0301") == 0);
    obd_dtc_format(0xC100, text);
    CHECK(strcmp(text, "U0100") == 0);
    obd_dtc_format(0x1234, text);
    CHECK(strcmp(text, "P1234") == 0);
    obd_dtc_format(0x4ABC, text);
    CHECK(strcmp(text, "C0ABC") == 0);

    obd_dtc_describe(0x0171, desc, sizeof(desc));
    CHECK(strcmp(desc, "Mélange trop pauvre B1") == 0);
    obd_dtc_describe(0x0420, desc, sizeof(desc));
    CHECK(strstr(desc, "Catalyseur B1") == desc);
    obd_dtc_describe(0x0303, desc, sizeof(desc));        /* family rule */
    CHECK(strcmp(desc, "Raté d'allumage cylindre 3") == 0);
    obd_dtc_describe(0x0264, desc, sizeof(desc));
    CHECK(strcmp(desc, "Injecteur cylindre 2, signal bas") == 0);
    obd_dtc_describe(0x0352, desc, sizeof(desc));
    CHECK(strcmp(desc, "Bobine d'allumage 2, circuit") == 0);
    obd_dtc_describe(0x1296, desc, sizeof(desc));        /* VAG P1296 */
    CHECK(strstr(desc, "Code constructeur") == desc);
    obd_dtc_describe(0x0999, desc, sizeof(desc));
    CHECK(strcmp(desc, "Description non disponible") == 0);
    CHECK(obd_dtc_is_manufacturer(0x3100) && !obd_dtc_is_manufacturer(0x3400));
    CHECK(obd_dtc_is_manufacturer(0xD000) && !obd_dtc_is_manufacturer(0xC100));

    /* Table: sorted, unique, every text fits a row. */
    for (size_t i = 0; i < obd_dtc_table_count; ++i) {
        CHECK(strlen(obd_dtc_table[i].text) < OBD_DTC_DESC_LEN);
        CHECK(i == 0 || obd_dtc_table[i - 1].code < obd_dtc_table[i].code);
    }

    /* K-Line (ISO 9141-2): 3 codes per line, zero padding, two lines. */
    uint16_t codes[OBD_DTC_MAX];
    size_t total = 0;
    CHECK(elm_parse_dtcs("43 01 71 03 01 00 00\r43 04 20 00 00 00 00\r\r>", 0x03, false, codes, OBD_DTC_MAX,
                         &total) == 3);
    CHECK(codes[0] == 0x0171 && codes[1] == 0x0301 && codes[2] == 0x0420 && total == 3);
    /* No code: one padded line still counts as an answer. */
    CHECK(elm_parse_dtcs("BUS INIT: ...OK\r43 00 00 00 00 00 00\r\r>", 0x03, false, codes, OBD_DTC_MAX, &total) == 0);
    CHECK(elm_parse_dtcs("NO DATA\r\r>", 0x07, false, codes, OBD_DTC_MAX, &total) == -1);
    /* Pending reply, spaces off, duplicate from a second ECU. */
    CHECK(elm_parse_dtcs("470171000000\r470171000000\r>", 0x07, false, codes, OBD_DTC_MAX, &total) == 1);
    CHECK(codes[0] == 0x0171);
    /* Truncation keeps the total. */
    CHECK(elm_parse_dtcs("43 01 71 03 01 04 20\r>", 0x03, false, codes, 2, &total) == 2 && total == 3);
    /* CAN single frame: count byte after the reply byte. */
    CHECK(elm_parse_dtcs("43 02 01 33 C1 00\r\r>", 0x03, true, codes, OBD_DTC_MAX, &total) == 2);
    CHECK(codes[0] == 0x0133 && codes[1] == 0xC100);
    /* CAN multi-frame (headers off): byte count line, numbered frames. */
    CHECK(elm_parse_dtcs("00E\r0: 43 06 01 71 01 72\r1: 03 01 03 02 03 03\r2: 04 20 00 00 00 00\r\r>", 0x03,
                         true, codes, OBD_DTC_MAX, &total) == 6);
    CHECK(codes[5] == 0x0420);

    /* Clear: confirmed, refused (engine running), nothing. */
    uint8_t nrc = 0;
    CHECK(elm_parse_clear("44\r\r>", &nrc) == 1);
    CHECK(elm_parse_clear("7F 04 22\r\r>", &nrc) == -1 && nrc == 0x22);
    CHECK(elm_parse_clear("NO DATA\r\r>", &nrc) == 0);
}

int main(void)
{
    test_dtc();
    test_rx_framing();
    test_classify();
    test_mode01();
    test_supported();
    test_misc_parsers();
    test_pid_formulas();
    test_sched();
    if (failures) {
        fprintf(stderr, "%d check(s) failed\n", failures);
        return 1;
    }
    printf("test_obd: all checks passed\n");
    return 0;
}
