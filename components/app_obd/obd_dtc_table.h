// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/* Private: French descriptions of the common generic trouble codes, sorted
 * by raw code (binary search; the host test checks the order and lengths). */

#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint16_t code;
    const char *text;
} obd_dtc_entry_t;

extern const obd_dtc_entry_t obd_dtc_table[];
extern const size_t obd_dtc_table_count;
