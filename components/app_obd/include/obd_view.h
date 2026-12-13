// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/* Value copy of the OBD link state shown by the UI (portable). */

#include <stdbool.h>
#include <stdint.h>

#include "obd_dtc.h"
#include "obd_pid.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Minimum age after which a value is shown as "--" (never a frozen value);
 * slow values get longer, see obd_value_stale_ms(). */
#define OBD_STALE_MS 3000u

typedef enum {
    OBD_LINK_OFF = 0,        /* Bluetooth not available */
    OBD_LINK_SCANNING,       /* looking for the adapter */
    OBD_LINK_NOT_FOUND,      /* no adapter seen; retrying */
    OBD_LINK_CONNECTING,     /* BLE connection + GATT discovery */
    OBD_LINK_ADAPTER_INIT,   /* ELM327 AT initialisation */
    OBD_LINK_ECU_CONNECTING, /* first request: protocol search / K-Line init */
    OBD_LINK_NO_ECU,         /* adapter OK but no ECU answer (ignition off?) */
    OBD_LINK_LIVE,           /* values flowing */
} obd_link_state_t;

typedef enum {
    OBD_VALUE_NONE = 0,      /* not received yet */
    OBD_VALUE_OK,
    OBD_VALUE_STALE,         /* last value older than obd_value_stale_ms() */
    OBD_VALUE_UNSUPPORTED,   /* the car does not provide it */
} obd_value_state_t;

typedef struct {
    float value;
    obd_value_state_t state;
} obd_value_t;

typedef enum {
    OBD_DTC_IDLE = 0,    /* not read in this session */
    OBD_DTC_READING,     /* modes 01 01, 03, 07 in progress */
    OBD_DTC_CLEARING,    /* mode 04 in progress (then a read) */
    OBD_DTC_DONE,        /* codes below are the last read */
    OBD_DTC_FAILED,      /* last request failed, see error */
} obd_dtc_status_t;

/* Trouble codes of the last read (stored first, then pending). */
typedef struct {
    obd_dtc_status_t status;
    uint32_t generation;     /* +1 on every finished read or clear */
    bool mil_known;          /* PID 01 01 answered */
    bool mil_on;             /* engine lamp commanded on */
    uint8_t mil_count;       /* stored codes reported by PID 01 01 */
    bool cleared;            /* the last finished operation was a clear */
    bool truncated;          /* more than OBD_DTC_MAX codes */
    uint8_t count;
    obd_dtc_t codes[OBD_DTC_MAX];
    char error[48];          /* French, set with OBD_DTC_FAILED */
} obd_dtc_view_t;

typedef struct {
    obd_link_state_t state;
    char adapter[32];        /* BLE name of the adapter */
    char version[32];        /* "ELM327 v1.5" */
    char protocol[32];       /* French protocol name */
    char detail[64];         /* last problem, French, empty if none */
    float rate_hz;           /* successful requests per second */
    obd_value_t values[OBD_V_COUNT];
    obd_dtc_view_t dtc;
} obd_view_t;

#ifdef __cplusplus
}
#endif
