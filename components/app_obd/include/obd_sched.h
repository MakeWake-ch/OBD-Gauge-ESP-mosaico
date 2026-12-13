// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

/*
 * Request scheduler of the OBD session (pure C, single owner: the session
 * task). The bus answers one request at a time (K-Line: a few per second),
 * so each enabled value gets a share proportional to 1/refresh_ms (RPM much
 * more often than coolant), and a value on screen about to go stale is
 * served first so a slow link never blanks it. Background values (other
 * gauge pages, for their trip min/max) are polled OBD_SCHED_BACKGROUND_FACTOR
 * times slower and never get spare requests.
 */

#include <stdint.h>

#include "obd_pid.h"

#ifdef __cplusplus
extern "C" {
#endif

#define OBD_SCHED_BACKGROUND_FACTOR 8

typedef struct {
    obd_value_mask_t enabled;            /* OBD_VALUE_BIT mask of the values to poll */
    obd_value_mask_t background;         /* subset of enabled polled slowly */
    int64_t last_ms[OBD_V_COUNT];  /* last request time of each value */
} obd_sched_t;

/* Every enabled value is due at once (RPM first), all on screen. */
void obd_sched_reset(obd_sched_t *s, obd_value_mask_t enabled, int64_t now_ms);
/* Sets the values on screen (focus) and the slow ones (background, focus
 * wins on overlap). Newly enabled values and values just brought on screen
 * become due at once. */
void obd_sched_enable(obd_sched_t *s, obd_value_mask_t focus, obd_value_mask_t background, int64_t now_ms);
/* Value to request now, OBD_V_COUNT when none is enabled. */
obd_value_id_t obd_sched_next(const obd_sched_t *s, int64_t now_ms);
/* Records a request of id (answered or not). */
void obd_sched_mark(obd_sched_t *s, obd_value_id_t id, int64_t now_ms);

#ifdef __cplusplus
}
#endif
