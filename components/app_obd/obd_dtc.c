// SPDX-License-Identifier: GPL-3.0-or-later
/* Trouble code text and French descriptions of the common generic codes. */

#include "obd_dtc.h"

#include <stdio.h>
#include <string.h>

#include "obd_dtc_table.h"

void obd_dtc_format(uint16_t code, char out[OBD_DTC_TEXT_LEN])
{
    static const char letters[4] = {'P', 'C', 'B', 'U'};
    snprintf(out, OBD_DTC_TEXT_LEN, "%c%u%03X", letters[code >> 14], (unsigned)((code >> 12) & 0x3u),
             (unsigned)(code & 0x0FFFu));
}

bool obd_dtc_is_manufacturer(uint16_t code)
{
    const unsigned letter = code >> 14, first = (code >> 12) & 0x3u, second = (code >> 8) & 0xFu;
    if (letter == 0) { /* P */
        return first == 1 || (first == 3 && second <= 3);
    }
    return first == 1 || first == 2; /* C, B, U */
}

static const char *table_lookup(uint16_t code)
{
    size_t lo = 0, hi = obd_dtc_table_count;
    while (lo < hi) {
        const size_t mid = (lo + hi) / 2;
        if (obd_dtc_table[mid].code == code) {
            return obd_dtc_table[mid].text;
        }
        if (obd_dtc_table[mid].code < code) {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    return NULL;
}

/* Repeating per-cylinder families, written as rules instead of entries. The
 * code's hex digits read as decimal ("0301" is cylinder 1). */
static bool family(uint16_t code, char *out, size_t len)
{
    if (code >> 12) { /* only P0xxx */
        return false;
    }
    const unsigned d = ((code >> 8) & 0xFu) * 100u + ((code >> 4) & 0xFu) * 10u + (code & 0xFu);
    if (((code >> 4) & 0xFu) > 9 || (code & 0xFu) > 9) {
        return false; /* hex letters: not a decimal-looking code */
    }
    if (d >= 201 && d <= 212) {
        snprintf(out, len, "Injecteur cylindre %u, circuit", d - 200);
    } else if (d >= 261 && d <= 296) {
        static const char *const what[3] = {"signal bas", "signal haut", "débit"};
        snprintf(out, len, "Injecteur cylindre %u, %s", (d - 261) / 3 + 1, what[(d - 261) % 3]);
    } else if (d >= 301 && d <= 312) {
        snprintf(out, len, "Raté d'allumage cylindre %u", d - 300);
    } else if (d >= 351 && d <= 362) {
        snprintf(out, len, "Bobine d'allumage %u, circuit", d - 350);
    } else {
        return false;
    }
    return true;
}

void obd_dtc_describe(uint16_t code, char *out, size_t len)
{
    if (!out || len == 0) {
        return;
    }
    const char *text = table_lookup(code);
    if (text) {
        snprintf(out, len, "%s", text);
    } else if (!family(code, out, len)) {
        snprintf(out, len, "%s",
                 obd_dtc_is_manufacturer(code) ? "Code constructeur (propre à la marque)"
                                               : "Description non disponible");
    }
}
