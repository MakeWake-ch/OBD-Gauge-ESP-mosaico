// SPDX-License-Identifier: GPL-3.0-or-later
/* SAE J1979 mode 01 formulas of the values shown by the gauge. */

#include "obd_pid.h"

#include <math.h>

#include "obd_view.h"

static const obd_value_info_t infos[OBD_V_COUNT] = {
    [OBD_V_RPM] = {0x0C, 2, "Régime", "tr/min", 0.0f, 16383.75f, 0, 150},
    [OBD_V_SPEED] = {0x0D, 1, "Vitesse", "km/h", 0.0f, 255.0f, 0, 400},
    [OBD_V_COOLANT] = {0x05, 1, "Eau", "°C", -40.0f, 215.0f, 0, 2000},
    [OBD_V_LOAD] = {0x04, 1, "Charge", "%", 0.0f, 100.0f, 0, 400},
    [OBD_V_MAP] = {0x0B, 1, "Pression adm.", "kPa", 0.0f, 255.0f, 0, 300},
    [OBD_V_IAT] = {0x0F, 1, "Air admission", "°C", -40.0f, 215.0f, 0, 2000},
    [OBD_V_MAF] = {0x10, 2, "Débit d'air", "g/s", 0.0f, 655.35f, 1, 300},
    [OBD_V_THROTTLE] = {0x11, 1, "Papillon", "%", 0.0f, 100.0f, 0, 300},
    [OBD_V_TIMING] = {0x0E, 1, "Avance", "°", -64.0f, 63.5f, 1, 400},
    [OBD_V_BARO] = {0x33, 1, "Pression atm.", "kPa", 0.0f, 255.0f, 0, 10000},
    [OBD_V_MODULE_VOLT] = {0x42, 2, "Tension ECU", "V", 0.0f, 65.535f, 1, 2000},
    [OBD_V_BATTERY] = {OBD_PID_NONE, 0, "Batterie", "V", 0.0f, 40.0f, 1, 2000},
    [OBD_V_OIL] = {0x5C, 1, "Huile", "°C", -40.0f, 215.0f, 0, 2000},
    [OBD_V_STFT1] = {0x06, 1, "Correction courte B1", "%", -100.0f, 99.3f, 1, 400},
    [OBD_V_LTFT1] = {0x07, 1, "Correction longue B1", "%", -100.0f, 99.3f, 1, 2000},
    [OBD_V_STFT2] = {0x08, 1, "Correction courte B2", "%", -100.0f, 99.3f, 1, 400},
    [OBD_V_LTFT2] = {0x09, 1, "Correction longue B2", "%", -100.0f, 99.3f, 1, 2000},
    [OBD_V_FUEL_PRESS] = {0x0A, 1, "Pression carburant", "kPa", 0.0f, 765.0f, 0, 1000},
    [OBD_V_O2_S1] = {0x14, 2, "Sonde O2 1", "V", 0.0f, 1.275f, 2, 300},
    [OBD_V_O2_S2] = {0x15, 2, "Sonde O2 2", "V", 0.0f, 1.275f, 2, 300},
    [OBD_V_O2_S3] = {0x16, 2, "Sonde O2 3", "V", 0.0f, 1.275f, 2, 300},
    [OBD_V_O2_S4] = {0x17, 2, "Sonde O2 4", "V", 0.0f, 1.275f, 2, 300},
    [OBD_V_RUNTIME] = {0x1F, 2, "Temps moteur", "min", 0.0f, 1092.25f, 0, 10000},
    [OBD_V_DIST_MIL] = {0x21, 2, "Km voyant allumé", "km", 0.0f, 65535.0f, 0, 10000},
    [OBD_V_RAIL_REL] = {0x22, 2, "Rampe relative", "kPa", 0.0f, 5177.3f, 0, 400},
    [OBD_V_RAIL_GAUGE] = {0x23, 2, "Pression rampe", "bar", 0.0f, 6553.5f, 0, 400},
    [OBD_V_LAMBDA_S1] = {0x24, 4, "Lambda sonde 1", "λ", 0.0f, 2.0f, 2, 300},
    [OBD_V_LAMBDA_S2] = {0x25, 4, "Lambda sonde 2", "λ", 0.0f, 2.0f, 2, 300},
    [OBD_V_LAMBDA_S3] = {0x26, 4, "Lambda sonde 3", "λ", 0.0f, 2.0f, 2, 300},
    [OBD_V_LAMBDA_S4] = {0x27, 4, "Lambda sonde 4", "λ", 0.0f, 2.0f, 2, 300},
    [OBD_V_EGR_CMD] = {0x2C, 1, "EGR commandée", "%", 0.0f, 100.0f, 0, 1000},
    [OBD_V_EGR_ERR] = {0x2D, 1, "Erreur EGR", "%", -100.0f, 99.3f, 0, 1000},
    [OBD_V_EVAP_PURGE] = {0x2E, 1, "Purge canister", "%", 0.0f, 100.0f, 0, 1000},
    [OBD_V_FUEL_LEVEL] = {0x2F, 1, "Niveau carburant", "%", 0.0f, 100.0f, 0, 5000},
    [OBD_V_WARMUPS] = {0x30, 1, "Cycles de chauffe", "", 0.0f, 255.0f, 0, 10000},
    [OBD_V_DIST_CLR] = {0x31, 2, "Km depuis effacement", "km", 0.0f, 65535.0f, 0, 10000},
    [OBD_V_EVAP_PRESS] = {0x32, 2, "Pression EVAP", "Pa", -8192.0f, 8192.0f, 0, 1000},
    [OBD_V_CAT_B1S1] = {0x3C, 2, "Catalyseur B1 S1", "°C", -40.0f, 6513.5f, 0, 2000},
    [OBD_V_CAT_B2S1] = {0x3D, 2, "Catalyseur B2 S1", "°C", -40.0f, 6513.5f, 0, 2000},
    [OBD_V_CAT_B1S2] = {0x3E, 2, "Catalyseur B1 S2", "°C", -40.0f, 6513.5f, 0, 2000},
    [OBD_V_CAT_B2S2] = {0x3F, 2, "Catalyseur B2 S2", "°C", -40.0f, 6513.5f, 0, 2000},
    [OBD_V_ABS_LOAD] = {0x43, 2, "Charge absolue", "%", 0.0f, 25700.0f, 0, 400},
    [OBD_V_CMD_LAMBDA] = {0x44, 2, "Lambda commandé", "λ", 0.0f, 2.0f, 2, 400},
    [OBD_V_REL_THROTTLE] = {0x45, 1, "Papillon relatif", "%", 0.0f, 100.0f, 0, 300},
    [OBD_V_AMBIENT] = {0x46, 1, "Air extérieur", "°C", -40.0f, 215.0f, 0, 5000},
    [OBD_V_THROTTLE_B] = {0x47, 1, "Papillon B", "%", 0.0f, 100.0f, 0, 300},
    [OBD_V_THROTTLE_C] = {0x48, 1, "Papillon C", "%", 0.0f, 100.0f, 0, 300},
    [OBD_V_PEDAL_D] = {0x49, 1, "Pédale D", "%", 0.0f, 100.0f, 0, 300},
    [OBD_V_PEDAL_E] = {0x4A, 1, "Pédale E", "%", 0.0f, 100.0f, 0, 300},
    [OBD_V_PEDAL_F] = {0x4B, 1, "Pédale F", "%", 0.0f, 100.0f, 0, 300},
    [OBD_V_CMD_THROTTLE] = {0x4C, 1, "Papillon commandé", "%", 0.0f, 100.0f, 0, 300},
    [OBD_V_TIME_MIL] = {0x4D, 2, "Temps voyant allumé", "min", 0.0f, 65535.0f, 0, 10000},
    [OBD_V_TIME_CLR] = {0x4E, 2, "Temps depuis effacement", "min", 0.0f, 65535.0f, 0, 10000},
    [OBD_V_ETHANOL] = {0x52, 1, "Éthanol", "%", 0.0f, 100.0f, 0, 10000},
    [OBD_V_RAIL_ABS] = {0x59, 2, "Rampe absolue", "bar", 0.0f, 6553.5f, 0, 400},
    [OBD_V_REL_PEDAL] = {0x5A, 1, "Pédale relative", "%", 0.0f, 100.0f, 0, 300},
    [OBD_V_INJ_TIMING] = {0x5D, 2, "Calage injection", "°", -210.0f, 302.0f, 1, 400},
    [OBD_V_FUEL_RATE] = {0x5E, 2, "Consommation", "L/h", 0.0f, 3276.75f, 1, 400},
    [OBD_V_TORQUE_DEM] = {0x61, 1, "Couple demandé", "%", -125.0f, 130.0f, 0, 400},
    [OBD_V_TORQUE_ACT] = {0x62, 1, "Couple réel", "%", -125.0f, 130.0f, 0, 400},
    [OBD_V_TORQUE_REF] = {0x63, 2, "Couple de référence", "Nm", 0.0f, 65535.0f, 0, 10000},
};

_Static_assert(OBD_V_COUNT <= 64, "value masks (OBD_VALUE_BIT) are uint64_t");

const obd_value_info_t *obd_value_info(obd_value_id_t id)
{
    return (id >= 0 && id < OBD_V_COUNT) ? &infos[id] : NULL;
}

obd_value_id_t obd_value_for_pid(uint8_t pid)
{
    if (pid == OBD_PID_NONE) {
        return OBD_V_COUNT;
    }
    for (int i = 0; i < OBD_V_COUNT; ++i) {
        if (infos[i].pid == pid) {
            return (obd_value_id_t)i;
        }
    }
    return OBD_V_COUNT;
}

bool obd_value_decode(obd_value_id_t id, const uint8_t *d, size_t n, float *out)
{
    const obd_value_info_t *info = obd_value_info(id);
    if (!info || info->pid == OBD_PID_NONE || n < info->bytes) {
        return false;
    }
    const float a = d[0];
    const float ab = info->bytes >= 2 ? 256.0f * d[0] + d[1] : a;
    float v;
    switch (id) {
    case OBD_V_RPM: v = ab / 4.0f; break;
    case OBD_V_COOLANT:
    case OBD_V_IAT:
    case OBD_V_OIL:
    case OBD_V_AMBIENT: v = a - 40.0f; break;
    case OBD_V_LOAD:
    case OBD_V_THROTTLE:
    case OBD_V_EGR_CMD:
    case OBD_V_EVAP_PURGE:
    case OBD_V_FUEL_LEVEL:
    case OBD_V_REL_THROTTLE:
    case OBD_V_THROTTLE_B:
    case OBD_V_THROTTLE_C:
    case OBD_V_PEDAL_D:
    case OBD_V_PEDAL_E:
    case OBD_V_PEDAL_F:
    case OBD_V_CMD_THROTTLE:
    case OBD_V_ETHANOL:
    case OBD_V_REL_PEDAL: v = a * 100.0f / 255.0f; break;
    case OBD_V_ABS_LOAD: v = ab * 100.0f / 255.0f; break;
    case OBD_V_STFT1:
    case OBD_V_LTFT1:
    case OBD_V_STFT2:
    case OBD_V_LTFT2:
    case OBD_V_EGR_ERR: v = (a - 128.0f) * 100.0f / 128.0f; break;
    case OBD_V_FUEL_PRESS: v = 3.0f * a; break;
    case OBD_V_O2_S1:
    case OBD_V_O2_S2:
    case OBD_V_O2_S3:
    case OBD_V_O2_S4: v = a / 200.0f; break;
    case OBD_V_RUNTIME: v = ab / 60.0f; break; /* seconds -> minutes */
    case OBD_V_RAIL_REL: v = ab * 0.079f; break;
    case OBD_V_RAIL_GAUGE:
    case OBD_V_RAIL_ABS: v = ab / 10.0f; break; /* 10 kPa units -> bar */
    case OBD_V_LAMBDA_S1:
    case OBD_V_LAMBDA_S2:
    case OBD_V_LAMBDA_S3:
    case OBD_V_LAMBDA_S4:
    case OBD_V_CMD_LAMBDA: v = ab * 2.0f / 65536.0f; break;
    case OBD_V_EVAP_PRESS: v = (float)(int16_t)((d[0] << 8) | d[1]) / 4.0f; break;
    case OBD_V_CAT_B1S1:
    case OBD_V_CAT_B2S1:
    case OBD_V_CAT_B1S2:
    case OBD_V_CAT_B2S2: v = ab / 10.0f - 40.0f; break;
    case OBD_V_MAF: v = ab / 100.0f; break;
    case OBD_V_TIMING: v = a / 2.0f - 64.0f; break;
    case OBD_V_MODULE_VOLT: v = ab / 1000.0f; break;
    case OBD_V_INJ_TIMING: v = ab / 128.0f - 210.0f; break;
    case OBD_V_FUEL_RATE: v = ab / 20.0f; break;
    case OBD_V_TORQUE_DEM:
    case OBD_V_TORQUE_ACT: v = a - 125.0f; break;
    /* Raw A or 256A+B: speed, MAP, baro, distances, counters, times, torque. */
    default: v = ab; break;
    }
    if (!isfinite(v) || v < info->min || v > info->max) {
        return false;
    }
    *out = v;
    return true;
}

uint32_t obd_value_stale_ms(obd_value_id_t id)
{
    const obd_value_info_t *info = obd_value_info(id);
    const uint32_t three_periods = info ? 3u * info->refresh_ms : 0u;
    return three_periods > OBD_STALE_MS ? three_periods : OBD_STALE_MS;
}
