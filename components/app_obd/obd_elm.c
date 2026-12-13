// SPDX-License-Identifier: GPL-3.0-or-later
/* ELM327 response framing, classification and mode 01 parsing. */

#include "obd_elm.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINE_MAX_CHARS 160
#define MODE01_REPLY 0x41

void elm_rx_reset(elm_rx_t *rx)
{
    rx->len = 0;
    rx->buf[0] = '\0';
    rx->overflow = false;
    rx->complete = false;
}

size_t elm_rx_feed(elm_rx_t *rx, const uint8_t *data, size_t len)
{
    size_t i = 0;
    while (i < len && !rx->complete) {
        const char c = (char)data[i++];
        if (c == '>') {
            rx->complete = true;
        } else if (c == '\0') {
            continue;
        } else if (rx->len + 1 < sizeof(rx->buf)) {
            rx->buf[rx->len++] = c;
        } else {
            rx->overflow = true;
        }
    }
    rx->buf[rx->len] = '\0';
    return i;
}

/* Iterates the non-empty lines of a response (separators: CR, LF). Copies
 * the next line, trimmed, into line; returns false at the end. */
static bool next_line(const char **cursor, char *line, size_t len)
{
    const char *p = *cursor;
    for (;;) {
        while (*p == '\r' || *p == '\n') {
            p++;
        }
        if (*p == '\0') {
            *cursor = p;
            return false;
        }
        const char *end = p;
        while (*end != '\0' && *end != '\r' && *end != '\n') {
            end++;
        }
        while (p < end && isspace((unsigned char)*p)) {
            p++;
        }
        const char *last = end;
        while (last > p && isspace((unsigned char)last[-1])) {
            last--;
        }
        size_t n = (size_t)(last - p);
        if (n >= len) {
            n = len - 1;
        }
        memcpy(line, p, n);
        line[n] = '\0';
        p = end;
        if (n > 0) {
            *cursor = p;
            return true;
        }
    }
}

static bool starts_with(const char *s, const char *prefix)
{
    return strncmp(s, prefix, strlen(prefix)) == 0;
}

/* Removes the progress prefixes the adapter prints before data on the same
 * line ("SEARCHING...", "BUS INIT: ...OK"). Returns the remaining text. */
static const char *skip_progress(const char *line)
{
    for (;;) {
        if (starts_with(line, "SEARCHING...")) {
            line += strlen("SEARCHING...");
        } else if (starts_with(line, "BUS INIT:") && strstr(line, "OK")) {
            line = strstr(line, "OK") + 2;
        } else {
            break;
        }
        while (isspace((unsigned char)*line)) {
            line++;
        }
    }
    return line;
}

/* Hex line ("41 0C 1A F8" or "410C1AF8") to bytes; false if not pure hex. */
static size_t hex_line(const char *line, uint8_t *out, size_t max)
{
    size_t n = 0;
    int nibble = -1;
    for (const char *p = line; *p; ++p) {
        if (*p == ' ') {
            continue;
        }
        if (!isxdigit((unsigned char)*p)) {
            return 0;
        }
        const int v = isdigit((unsigned char)*p) ? *p - '0' : (toupper((unsigned char)*p) - 'A' + 10);
        if (nibble < 0) {
            nibble = v;
        } else {
            if (n >= max) {
                return 0;
            }
            out[n++] = (uint8_t)((nibble << 4) | v);
            nibble = -1;
        }
    }
    return nibble < 0 ? n : 0;
}

static bool is_echo(const char *line, const char *cmd)
{
    if (!cmd) {
        return false;
    }
    /* Echo may keep or drop spaces; compare ignoring spaces and case. */
    const char *a = line, *b = cmd;
    for (;;) {
        while (*a == ' ') {
            a++;
        }
        while (*b == ' ') {
            b++;
        }
        if (*a == '\0' || *b == '\0') {
            return *a == *b;
        }
        if (toupper((unsigned char)*a) != toupper((unsigned char)*b)) {
            return false;
        }
        a++;
        b++;
    }
}

static elm_resp_kind_t classify_line(const char *line)
{
    static const struct {
        const char *text;
        elm_resp_kind_t kind;
    } table[] = {
        {"NO DATA", ELM_RESP_NO_DATA},
        {"UNABLE TO CONNECT", ELM_RESP_UNABLE},
        {"BUS ERROR", ELM_RESP_BUS_ERROR},
        {"BUS BUSY", ELM_RESP_BUS_ERROR},
        {"FB ERROR", ELM_RESP_BUS_ERROR},
        {"DATA ERROR", ELM_RESP_BUS_ERROR},
        {"CAN ERROR", ELM_RESP_BUS_ERROR},
        {"<RX ERROR", ELM_RESP_BUS_ERROR},
        {"STOPPED", ELM_RESP_STOPPED},
        {"BUFFER FULL", ELM_RESP_ERROR},
        {"LV RESET", ELM_RESP_ERROR},
        {"ACT ALERT", ELM_RESP_ERROR},
        {"ERROR", ELM_RESP_ERROR},
    };
    if (starts_with(line, "BUS INIT:") && strstr(line, "ERROR")) {
        return ELM_RESP_BUS_INIT_ERROR;
    }
    for (size_t i = 0; i < sizeof(table) / sizeof(table[0]); ++i) {
        if (strstr(line, table[i].text)) {
            return table[i].kind;
        }
    }
    if (strcmp(line, "?") == 0) {
        return ELM_RESP_UNKNOWN_CMD;
    }
    if (strcmp(line, "OK") == 0) {
        return ELM_RESP_OK;
    }
    uint8_t tmp[LINE_MAX_CHARS / 2];
    return hex_line(line, tmp, sizeof(tmp)) > 0 ? ELM_RESP_DATA : ELM_RESP_TEXT;
}

elm_resp_kind_t elm_classify(const char *resp, const char *cmd)
{
    char line[LINE_MAX_CHARS];
    const char *cursor = resp;
    bool data = false, text = false, ok = false;
    while (next_line(&cursor, line, sizeof(line))) {
        if (is_echo(line, cmd)) {
            continue;
        }
        const char *rest = skip_progress(line);
        if (*rest == '\0') {
            continue;
        }
        const elm_resp_kind_t k = classify_line(rest);
        /* Errors win over everything, then data, text and OK. */
        if (k >= ELM_RESP_NO_DATA) {
            return k;
        }
        data |= k == ELM_RESP_DATA;
        text |= k == ELM_RESP_TEXT;
        ok |= k == ELM_RESP_OK;
    }
    return data ? ELM_RESP_DATA : text ? ELM_RESP_TEXT : ok ? ELM_RESP_OK : ELM_RESP_EMPTY;
}

const char *elm_resp_name(elm_resp_kind_t kind)
{
    switch (kind) {
    case ELM_RESP_EMPTY: return "empty";
    case ELM_RESP_OK: return "OK";
    case ELM_RESP_DATA: return "data";
    case ELM_RESP_TEXT: return "text";
    case ELM_RESP_NO_DATA: return "NO DATA";
    case ELM_RESP_UNABLE: return "UNABLE TO CONNECT";
    case ELM_RESP_BUS_INIT_ERROR: return "BUS INIT ERROR";
    case ELM_RESP_BUS_ERROR: return "bus error";
    case ELM_RESP_STOPPED: return "STOPPED";
    case ELM_RESP_UNKNOWN_CMD: return "?";
    case ELM_RESP_ERROR: return "ERROR";
    }
    return "?";
}

/* Calls fn for every mode 01 line answering pid (bytes after "41 pid"). */
typedef void (*mode01_fn)(const uint8_t *data, size_t n, void *ctx);

static size_t each_mode01(const char *resp, uint8_t pid, mode01_fn fn, void *ctx)
{
    char line[LINE_MAX_CHARS];
    uint8_t bytes[LINE_MAX_CHARS / 2];
    const char *cursor = resp;
    size_t count = 0;
    while (next_line(&cursor, line, sizeof(line))) {
        const size_t n = hex_line(skip_progress(line), bytes, sizeof(bytes));
        if (n >= 3 && bytes[0] == MODE01_REPLY && bytes[1] == pid) {
            fn(bytes + 2, n - 2, ctx);
            count++;
        }
    }
    return count;
}

typedef struct {
    uint8_t *out;
    size_t max;
    size_t n;
    bool done;
} first_ctx_t;

static void take_first(const uint8_t *data, size_t n, void *ctx)
{
    first_ctx_t *f = ctx;
    if (f->done) {
        return;
    }
    f->done = true;
    f->n = n < f->max ? n : f->max;
    memcpy(f->out, data, f->n);
}

size_t elm_parse_mode01(const char *resp, uint8_t pid, uint8_t *out, size_t max)
{
    first_ctx_t f = {out, max, 0, false};
    each_mode01(resp, pid, take_first, &f);
    return f.n;
}

typedef struct {
    uint8_t base;
    uint8_t *bitmap;
} bitmap_ctx_t;

static void or_bitmap(const uint8_t *data, size_t n, void *ctx)
{
    bitmap_ctx_t *b = ctx;
    if (n < 4) {
        return;
    }
    for (int bit = 0; bit < 32; ++bit) {
        if (data[bit / 8] & (0x80u >> (bit % 8))) {
            const unsigned pid = (unsigned)b->base + 1u + (unsigned)bit;
            if (pid <= 0xFF) {
                b->bitmap[pid / 8] |= (uint8_t)(1u << (pid % 8));
            }
        }
    }
}

bool elm_parse_supported(const char *resp, uint8_t base_pid, uint8_t bitmap[32])
{
    bitmap_ctx_t b = {base_pid, bitmap};
    return each_mode01(resp, base_pid, or_bitmap, &b) > 0;
}

bool elm_pid_supported(const uint8_t bitmap[32], uint8_t pid)
{
    return (bitmap[pid / 8] >> (pid % 8)) & 1u;
}

/* ---------- trouble codes (modes 03, 07, 04) ---------- */

typedef struct {
    uint16_t *out;
    size_t max, stored, total;
} dtc_acc_t;

static void add_dtc(dtc_acc_t *a, uint16_t code)
{
    if (code == 0) {
        return; /* padding: "P0000" is not a code */
    }
    for (size_t i = 0; i < a->stored; ++i) {
        if (a->out[i] == code) {
            return; /* reported by several ECUs or frames */
        }
    }
    a->total++;
    if (a->stored < a->max) {
        a->out[a->stored++] = code;
    }
}

static void add_pairs(dtc_acc_t *a, const uint8_t *data, size_t n)
{
    for (size_t i = 0; i + 1 < n; i += 2) {
        add_dtc(a, (uint16_t)((data[i] << 8) | data[i + 1]));
    }
}

/* "0: 43 02 01 33" (CAN multi-frame, headers off): frame number, then the
 * payload. Returns the payload or NULL when the line has no "N:" prefix. */
static const char *frame_payload(const char *line, int *index)
{
    const char *colon = strchr(line, ':');
    if (!colon || colon == line || colon - line > 2) {
        return NULL;
    }
    char *end;
    const long v = strtol(line, &end, 16);
    if (end != colon) {
        return NULL;
    }
    *index = (int)v;
    colon++;
    while (*colon == ' ') {
        colon++;
    }
    return colon;
}

/* CAN answer, [reply][count][pairs...], possibly over several frames: the
 * codes are taken as the bytes stream in (no reassembly buffer). */
typedef struct {
    size_t remaining;   /* codes still expected in the current message */
    bool have_high;
    uint8_t high;
} can_msg_t;

static void can_feed(can_msg_t *m, const uint8_t *data, size_t n, dtc_acc_t *a)
{
    for (size_t i = 0; i < n && m->remaining; ++i) {
        if (!m->have_high) {
            m->high = data[i];
            m->have_high = true;
        } else {
            add_dtc(a, (uint16_t)((m->high << 8) | data[i]));
            m->have_high = false;
            m->remaining--;
        }
    }
}

static void can_start(can_msg_t *m, const uint8_t *data, size_t n, dtc_acc_t *a)
{
    *m = (can_msg_t) {0};
    if (n >= 2) {
        m->remaining = data[1];
        can_feed(m, data + 2, n - 2, a);
    }
}

int elm_parse_dtcs(const char *resp, uint8_t mode, bool can, uint16_t *out, size_t max, size_t *total)
{
    const uint8_t reply = (uint8_t)(mode | 0x40u);
    dtc_acc_t a = {out, max, 0, 0};
    bool found = false;
    char line[LINE_MAX_CHARS];
    uint8_t bytes[LINE_MAX_CHARS / 2];
    can_msg_t msg = {0};
    int next_frame = -1;   /* expected CAN frame number, -1: none open */
    const char *cursor = resp;
    while (next_line(&cursor, line, sizeof(line))) {
        const char *text = skip_progress(line);
        int frame = -1;
        const char *payload = can ? frame_payload(text, &frame) : NULL;
        const size_t n = hex_line(payload ? payload : text, bytes, sizeof(bytes));
        if (n == 0) {
            continue; /* CAN byte-count line ("00E"), text, odd digits */
        }
        if (payload) {
            if (frame == 0) {
                next_frame = -1;
                if (bytes[0] == reply) {
                    found = true;
                    can_start(&msg, bytes, n, &a);
                    next_frame = 1;
                }
            } else if (frame == next_frame) {
                can_feed(&msg, bytes, n, &a);
                next_frame = (next_frame + 1) & 0xF;
            } else {
                next_frame = -1; /* lost frame: drop the rest of the message */
            }
            continue;
        }
        if (bytes[0] != reply) {
            continue;
        }
        found = true;
        if (can) {
            can_start(&msg, bytes, n, &a);
        } else {
            add_pairs(&a, bytes + 1, n - 1); /* K-Line / J1850: 3 codes per line */
        }
    }
    if (total) {
        *total = a.total;
    }
    return found ? (int)a.stored : -1;
}

int elm_parse_clear(const char *resp, uint8_t *nrc)
{
    char line[LINE_MAX_CHARS];
    uint8_t bytes[LINE_MAX_CHARS / 2];
    const char *cursor = resp;
    int result = 0;
    while (next_line(&cursor, line, sizeof(line))) {
        const size_t n = hex_line(skip_progress(line), bytes, sizeof(bytes));
        if (n >= 1 && bytes[0] == 0x44) {
            return 1; /* one ECU accepting is enough */
        }
        if (n >= 3 && bytes[0] == 0x7F && bytes[1] == 0x04) {
            if (nrc) {
                *nrc = bytes[2];
            }
            result = -1;
        }
    }
    return result;
}

bool elm_parse_voltage(const char *resp, float *volts)
{
    char line[LINE_MAX_CHARS];
    const char *cursor = resp;
    while (next_line(&cursor, line, sizeof(line))) {
        char *v = strchr(line, 'V');
        if (!v || v == line) {
            continue;
        }
        *v = '\0';
        for (char *p = line; *p; ++p) {
            if (*p == ',') {
                *p = '.';
            }
        }
        char *end = NULL;
        const float f = strtof(line, &end);
        if (end && *end == '\0' && f > 0.0f && f < 40.0f) {
            *volts = f;
            return true;
        }
    }
    return false;
}

bool elm_parse_version(const char *resp, char *out, size_t len)
{
    char line[LINE_MAX_CHARS];
    const char *cursor = resp;
    while (next_line(&cursor, line, sizeof(line))) {
        if (strstr(line, "ELM327") || strstr(line, "STN") || strstr(line, "OBDLink")) {
            snprintf(out, len, "%s", line);
            return true;
        }
    }
    return false;
}

int elm_parse_protocol(const char *resp)
{
    char line[LINE_MAX_CHARS];
    const char *cursor = resp;
    while (next_line(&cursor, line, sizeof(line))) {
        const char *p = line;
        if (*p == 'A' && p[1] != '\0') {
            p++; /* chosen automatically */
        }
        if (p[1] != '\0' || !isxdigit((unsigned char)*p)) {
            continue;
        }
        const int v = isdigit((unsigned char)*p) ? *p - '0' : toupper((unsigned char)*p) - 'A' + 10;
        if (v >= 1 && v <= 12) {
            return v;
        }
    }
    return 0;
}

const char *elm_protocol_name(int protocol)
{
    static const char *const names[] = {
        "inconnu", "J1850 PWM", "J1850 VPW", "ISO 9141-2", "KWP2000 (5 bauds)",
        "KWP2000 (rapide)", "CAN 11 bits 500k", "CAN 29 bits 500k", "CAN 11 bits 250k",
        "CAN 29 bits 250k", "J1939", "CAN utilisateur 1", "CAN utilisateur 2",
    };
    return (protocol >= 0 && protocol <= 12) ? names[protocol] : names[0];
}
