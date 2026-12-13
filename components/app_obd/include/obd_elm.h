// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/*
 * ELM327 text protocol helpers, pure C (no ESP-IDF): response framing up to
 * the '>' prompt, classification of the adapter's answers and parsing of
 * mode 01 data. Tolerates echo, spaces on/off, headers off, "SEARCHING...",
 * "BUS INIT: ...OK" prefixes and several ECUs answering (one line each).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ELM_RX_MAX 512

/* Accumulates adapter bytes until the '>' prompt. */
typedef struct {
    char buf[ELM_RX_MAX];
    size_t len;
    bool overflow;   /* bytes were dropped: the response must not be trusted */
    bool complete;   /* '>' received */
} elm_rx_t;

void elm_rx_reset(elm_rx_t *rx);
/* Feeds bytes; returns how many were consumed (stops right after '>').
 * NUL bytes (sent by some clones) are dropped. */
size_t elm_rx_feed(elm_rx_t *rx, const uint8_t *data, size_t len);

typedef enum {
    ELM_RESP_EMPTY = 0,      /* nothing but the prompt */
    ELM_RESP_OK,             /* "OK" */
    ELM_RESP_DATA,           /* hex data lines (parse with elm_parse_*) */
    ELM_RESP_TEXT,           /* other text: version, voltage, protocol... */
    ELM_RESP_NO_DATA,        /* "NO DATA": the ECU ignores this request */
    ELM_RESP_UNABLE,         /* "UNABLE TO CONNECT": no ECU answered (ignition off?) */
    ELM_RESP_BUS_INIT_ERROR, /* "BUS INIT: ...ERROR" (K-Line init failed) */
    ELM_RESP_BUS_ERROR,      /* BUS ERROR / BUS BUSY / FB ERROR / DATA ERROR / CAN ERROR / <RX ERROR */
    ELM_RESP_STOPPED,        /* "STOPPED": interrupted by a byte we sent */
    ELM_RESP_UNKNOWN_CMD,    /* "?" */
    ELM_RESP_ERROR,          /* "ERROR", "BUFFER FULL", "LV RESET", "ACT ALERT"... */
} elm_resp_kind_t;

/* Classifies a complete response. cmd (may be NULL) is the command that was
 * sent, used to skip its echo when ATE0 is not yet active. */
elm_resp_kind_t elm_classify(const char *resp, const char *cmd);
const char *elm_resp_name(elm_resp_kind_t kind);

/* Mode 01 answer to `pid`: copies the data bytes following "41 <pid>" of the
 * first matching line (at most max). Returns the byte count, 0 if none. */
size_t elm_parse_mode01(const char *resp, uint8_t pid, uint8_t *out, size_t max);

/* "Supported PIDs" answer (0100, 0120, 0140...): ORs the 4-byte bitmaps of
 * every answering ECU into bitmap (256 bits, bit n = PID n supported).
 * Returns false when no valid line was found. */
bool elm_parse_supported(const char *resp, uint8_t base_pid, uint8_t bitmap[32]);
bool elm_pid_supported(const uint8_t bitmap[32], uint8_t pid);

/* Mode 03 (stored) / 07 (pending) answer: collects the raw 16-bit codes of
 * every answering ECU, padding (0000) skipped, duplicates dropped. can:
 * CAN protocols (ELM 6-9) put a count byte after the reply byte and may
 * split the answer into numbered frames ("0: ..."). Stores at most max codes
 * in out; *total (may be NULL) gets every distinct code seen. Returns the
 * stored count, -1 when no answer line to `mode` was found. */
int elm_parse_dtcs(const char *resp, uint8_t mode, bool can, uint16_t *out, size_t max, size_t *total);
/* Mode 04 answer: 1 when an ECU confirmed ("44"), -1 when refused
 * ("7F 04 nrc", *nrc set; 0x22: conditions not correct, e.g. engine
 * running), 0 when neither was found. */
int elm_parse_clear(const char *resp, uint8_t *nrc);

/* "12.4V" / "12,4V" (ATRV). */
bool elm_parse_voltage(const char *resp, float *volts);
/* First line containing "ELM327" or "STN" (ATZ / ATI), copied to out. */
bool elm_parse_version(const char *resp, char *out, size_t len);
/* ATDPN answer ("A3", "3", "A6"): protocol number 1..12 (0 if unknown). */
int elm_parse_protocol(const char *resp);
/* Short French name of an ELM protocol number. */
const char *elm_protocol_name(int protocol);

#ifdef __cplusplus
}
#endif
