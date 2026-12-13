// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/*
 * Catalogue of the OBD values the gauge knows: every numeric SAE J1979
 * mode 01 value useful on a gauge (bank-2 O2 sensors left out, the
 * Octavia ARX is an inline four), plus the adapter-measured battery
 * voltage. The car tells which PIDs it supports. Pure C.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    OBD_V_RPM = 0,
    OBD_V_SPEED,
    OBD_V_COOLANT,
    OBD_V_LOAD,
    OBD_V_MAP,
    OBD_V_IAT,
    OBD_V_MAF,
    OBD_V_THROTTLE,
    OBD_V_TIMING,
    OBD_V_BARO,
    OBD_V_MODULE_VOLT,
    OBD_V_BATTERY,     /* adapter pin 16 voltage (ATRV), not a PID */
    /* Ids are saved in the gauge pages: only append, never reorder. */
    OBD_V_OIL,
    OBD_V_STFT1,
    OBD_V_LTFT1,
    OBD_V_STFT2,
    OBD_V_LTFT2,
    OBD_V_FUEL_PRESS,
    OBD_V_O2_S1,       /* narrow-band O2 voltages, bank 1 sensors 1..4 */
    OBD_V_O2_S2,
    OBD_V_O2_S3,
    OBD_V_O2_S4,
    OBD_V_RUNTIME,
    OBD_V_DIST_MIL,
    OBD_V_RAIL_REL,
    OBD_V_RAIL_GAUGE,
    OBD_V_LAMBDA_S1,   /* wide-band equivalence ratio, sensors 1..4 */
    OBD_V_LAMBDA_S2,
    OBD_V_LAMBDA_S3,
    OBD_V_LAMBDA_S4,
    OBD_V_EGR_CMD,
    OBD_V_EGR_ERR,
    OBD_V_EVAP_PURGE,
    OBD_V_FUEL_LEVEL,
    OBD_V_WARMUPS,
    OBD_V_DIST_CLR,
    OBD_V_EVAP_PRESS,
    OBD_V_CAT_B1S1,
    OBD_V_CAT_B2S1,
    OBD_V_CAT_B1S2,
    OBD_V_CAT_B2S2,
    OBD_V_ABS_LOAD,
    OBD_V_CMD_LAMBDA,
    OBD_V_REL_THROTTLE,
    OBD_V_AMBIENT,
    OBD_V_THROTTLE_B,
    OBD_V_THROTTLE_C,
    OBD_V_PEDAL_D,
    OBD_V_PEDAL_E,
    OBD_V_PEDAL_F,
    OBD_V_CMD_THROTTLE,
    OBD_V_TIME_MIL,
    OBD_V_TIME_CLR,
    OBD_V_ETHANOL,
    OBD_V_RAIL_ABS,
    OBD_V_REL_PEDAL,
    OBD_V_INJ_TIMING,
    OBD_V_FUEL_RATE,
    OBD_V_TORQUE_DEM,
    OBD_V_TORQUE_ACT,
    OBD_V_TORQUE_REF,
    OBD_V_COUNT
} obd_value_id_t;

/* Set of values, one bit per obd_value_id_t (OBD_V_COUNT <= 64). */
typedef uint64_t obd_value_mask_t;
#define OBD_VALUE_BIT(id) ((obd_value_mask_t)1u << (unsigned)(id))
#define OBD_VALUES_ALL (~(obd_value_mask_t)0 >> (64 - OBD_V_COUNT))

#define OBD_PID_NONE 0x00

typedef struct {
    uint8_t pid;        /* mode 01 PID, OBD_PID_NONE for adapter values */
    uint8_t bytes;      /* data bytes expected */
    const char *name;   /* French label */
    const char *unit;
    float min, max;     /* plausible range; outside = rejected */
    int decimals;
    uint16_t refresh_ms; /* wanted refresh period: the poll share is 1/refresh_ms */
} obd_value_info_t;

const obd_value_info_t *obd_value_info(obd_value_id_t id);
/* Decodes the data bytes of a mode 01 answer; false when too short or the
 * result is outside the plausible range. */
bool obd_value_decode(obd_value_id_t id, const uint8_t *data, size_t n, float *out);
/* Age after which a value is no longer shown: max(OBD_STALE_MS, 3 periods),
 * so slow values (coolant, battery) are not blanked between two reads. */
uint32_t obd_value_stale_ms(obd_value_id_t id);
/* Value id served by a PID, or OBD_V_COUNT. */
obd_value_id_t obd_value_for_pid(uint8_t pid);

#ifdef __cplusplus
}
#endif
