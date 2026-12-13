// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/*
 * Diagnostic trouble codes (SAE J2012 / ISO 15031-6), pure C: the 16-bit
 * code as sent in modes 03 / 07, its text form ("P0301") and a short French
 * description of the common generic codes.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Codes kept per read (stored + pending); more are counted as truncated. */
#define OBD_DTC_MAX 24
/* "P0301" plus the terminator. */
#define OBD_DTC_TEXT_LEN 6
/* Longest description, terminator included. */
#define OBD_DTC_DESC_LEN 48

typedef enum {
    OBD_DTC_STORED = 0,  /* mode 03: confirmed, lights the engine lamp */
    OBD_DTC_PENDING,     /* mode 07: seen in the current or last drive cycle */
} obd_dtc_kind_t;

typedef struct {
    uint16_t code;   /* raw: bits 15-14 letter (P C B U), then 3.5 hex digits */
    uint8_t kind;    /* obd_dtc_kind_t */
} obd_dtc_t;

/* "P0301", "U0100". */
void obd_dtc_format(uint16_t code, char out[OBD_DTC_TEXT_LEN]);
/* French description; "Code constructeur" for manufacturer ranges,
 * "Description non disponible" for unknown generic codes. Never empty. */
void obd_dtc_describe(uint16_t code, char *out, size_t len);
/* True for the manufacturer-specific ranges (P1xxx, P30xx-P33xx, B1/B2,
 * C1/C2, U1/U2). */
bool obd_dtc_is_manufacturer(uint16_t code);

#ifdef __cplusplus
}
#endif
