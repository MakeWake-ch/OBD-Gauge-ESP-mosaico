// SPDX-License-Identifier: Apache-2.0
/*
 * Desktop adapter: drives the real app_ui controller and the real motion
 * pipeline with a synthetic drive (calibration, forward learning, then a loop
 * of accelerations, turns, braking, a stop, a 0-100 launch, a 100-0 braking
 * and a roundabout that calibrates the compass) plus a synthetic magnetic
 * field (Earth + board magnets). Single-threaded, as the bridge calls
 * everything from its poll loop.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_ui.h"
#include "gsp_sim_bridge.h"
#include "motion_pipeline.h"

#define SIM_RATE_HZ 100
#define SIM_UI_PERIOD_S 0.033f   /* app_ui refresh period */
#define SIM_LOOP_S 82.0f
#define SIM_NORTH_AT_S 3.0f       /* turn rate has decayed: the road now runs north */
#define SIM_FIELD_TWIST_DEG 57.0f  /* field rotation by the board iron, as measured */
#define SIM_MAG_PERIOD_S 0.1f    /* BMM150 at 10 Hz */
#define DEG_TO_RAD 0.01745329f
#define SIM_SMOOTH_S 0.6f        /* drivers blend inputs: smooth segment changes */

/* Simulated car acceleration (g, car frame) and yaw rate at time t. */
typedef struct {
    float t_end;   /* segment end, seconds within the loop */
    float right;   /* lateral acceleration (+ = towards the right) */
    float forward; /* longitudinal acceleration (+ = accelerating) */
    float yaw_dps;
    bool parked;   /* engine idle only: no low-frequency body motion */
    bool north;    /* the road turns north here: the sim confirms the compass north */
} sim_segment_t;

static const sim_segment_t drive_loop[] = {
    {3.0f, 0.00f, 0.00f, 0.0f, true},     /* parked: gravity calibration */
    {5.5f, 0.00f, 0.15f, 0.0f, false},    /* gentle straight start: forward learning */
    {8.0f, 0.00f, 0.35f, 0.0f, false},    /* firm acceleration */
    {10.0f, 0.00f, 0.00f, 0.0f, false},   /* cruise */
    {13.0f, -0.55f, 0.00f, 18.0f, false}, /* left turn */
    {14.5f, 0.00f, 0.00f, 0.0f, false},
    {16.5f, 0.00f, -0.75f, 0.0f, false},  /* hard braking */
    {18.0f, 0.00f, 0.10f, 0.0f, false},
    {21.0f, 0.62f, 0.05f, -20.0f, false}, /* right turn */
    {23.0f, 0.00f, 0.00f, 0.0f, false},
    {26.0f, -0.30f, -0.40f, 9.0f, false}, /* trail braking into a left turn */
    {29.0f, 1.20f, 0.00f, -30.0f, false}, /* very hard right turn: wide scale */
    {33.0f, 0.00f, 0.00f, 0.0f, true},    /* stop at the lights: chrono armed */
    {41.5f, 0.00f, 0.38f, 0.0f, false},   /* launch: 0-100 */
    {43.0f, 0.00f, 0.00f, 0.0f, false},
    {46.8f, 0.00f, -0.80f, 0.0f, false},  /* emergency braking: 100-0 */
    {52.0f, 0.00f, 0.00f, 0.0f, true},    /* stopped: backward 100-0 scan */
    {72.0f, -0.35f, 0.00f, 40.0f, false}, /* roundabouts: 800 deg, compass calibration */
    {SIM_LOOP_S, 0.00f, 0.00f, 0.0f, false, true}, /* straight, heading north */
};

static struct {
    app_ui_handle_t controller;
    motion_pipeline_t pipeline;
    float time_s;
    float right, forward, yaw;   /* smoothed vehicle state */
    float heading_deg;           /* true heading, for the magnetic field */
    float pitch_deg, roll_deg;   /* road slope and camber, for the inclinometer */
    float mag_elapsed_s;
    float north_s;               /* time spent on the northbound segment */
    uint32_t noise_state;
    bool calibrated_once;
} sim;

static float noise(float amplitude)
{
    sim.noise_state = sim.noise_state * 1664525u + 1013904223u;
    return amplitude * ((float)(sim.noise_state >> 8) / 8388608.0f - 1.0f);
}

static const sim_segment_t *segment_at(float t)
{
    /* After the first loop, skip the parked/learning segments. */
    float loop_t = fmodf(t, SIM_LOOP_S);
    if (sim.calibrated_once && loop_t < drive_loop[1].t_end) {
        loop_t = drive_loop[1].t_end;
    }
    for (size_t i = 0; i < sizeof(drive_loop) / sizeof(drive_loop[0]); ++i) {
        if (loop_t < drive_loop[i].t_end) {
            return &drive_loop[i];
        }
    }
    return &drive_loop[0];
}

/* Magnetic field seen by the board (IMU sensor frame, uT): Earth field in
 * Switzerland (21 uT horizontal, 43 uT down) plus the board magnets. */
static motion_vec3_t magnetic_field(void)
{
    const float h = (sim.heading_deg + SIM_FIELD_TWIST_DEG) * DEG_TO_RAD;
    const float right = -sinf(h) * 21.0f;
    const float forward = cosf(h) * 21.0f;
    const float up = -43.0f;
    /* Board upright facing the driver: sensor = (right, up, -forward). */
    return (motion_vec3_t) {right + 295.0f + noise(0.5f), up - 610.0f + noise(0.5f),
                            -forward - 340.0f + noise(0.5f)};
}

/* Road slope / camber targets (deg) along the loop: the northbound straight
 * climbs a hill with some camber, to exercise the inclinometer. */
static void road_tilt(float *pitch, float *roll)
{
    const float loop_t = fmodf(sim.time_s, SIM_LOOP_S);
    const bool hill = loop_t >= 74.0f && loop_t < 80.0f;
    *pitch = hill ? 9.0f : 0.0f;
    *roll = hill ? -6.0f : 0.0f;
}

/* Board upright facing the driver: sensor +X right, +Y up, -Z forward. */
static void step(float dt)
{
    const sim_segment_t *seg = segment_at(sim.time_s);
    const float k = dt / (SIM_SMOOTH_S + dt);
    const float north_before = sim.north_s;
    sim.north_s = seg->north ? sim.north_s + dt : 0.0f;
    if (north_before < SIM_NORTH_AT_S && sim.north_s >= SIM_NORTH_AT_S) {
        sim.heading_deg = 0.0f; /* after the roundabout the road runs north */
    }
    sim.right += k * (seg->right - sim.right);
    sim.forward += k * (seg->forward - sim.forward);
    sim.yaw += k * (seg->yaw_dps - sim.yaw);
    /* Idle: small engine vibration. Driving: road vibration plus the slow
     * body motion that tells the chrono the car is rolling. */
    const float n = seg->parked ? 0.004f : 0.03f;
    const float body = seg->parked ? 0.0f : 0.03f * sinf(2.0f * 3.14159265f * 1.3f * sim.time_s);
    float tp, tr;
    road_tilt(&tp, &tr);
    const float kt = dt / (1.0f + dt);              /* the car rolls onto the hill in ~1 s */
    const float pitch_rate = kt * (tp - sim.pitch_deg) / dt;
    const float roll_rate = kt * (tr - sim.roll_deg) / dt;
    sim.pitch_deg += pitch_rate * dt;
    sim.roll_deg += roll_rate * dt;
    const float p = sim.pitch_deg * DEG_TO_RAD, r = sim.roll_deg * DEG_TO_RAD;
    /* Car frame (right, forward, up) specific force, then to the sensor. */
    const float cx = sim.right - sinf(r) * cosf(p);
    const float cy = sim.forward + sinf(p);
    const float cz = cosf(p) * cosf(r) + body;
    const motion_vec3_t a = {cx + noise(n), cz + noise(n), -cy + noise(n)};
    const float body_pitch = seg->parked ? 0.0f : 2.0f * body * 20.0f;
    /* Pitch about car X (= sensor X), roll about car Y (= sensor -Z). */
    const motion_vec3_t g = {pitch_rate + body_pitch + noise(0.3f), sim.yaw + noise(0.3f),
                             -roll_rate + noise(0.3f)};
    motion_pipeline_push(&sim.pipeline, a, g, dt);
    /* Positive yaw (counter-clockwise) turns the heading to the left. */
    sim.heading_deg = fmodf(sim.heading_deg - sim.yaw * dt + 360.0f, 360.0f);
    sim.mag_elapsed_s += dt;
    if (sim.mag_elapsed_s >= SIM_MAG_PERIOD_S) {
        motion_pipeline_push_mag(&sim.pipeline, magnetic_field(), sim.mag_elapsed_s);
        sim.mag_elapsed_s = 0.0f;
    }
    sim.time_s += dt;
}

static void sim_read(void *ctx, app_ui_snapshot_t *out)
{
    (void)ctx;
    const float dt = 1.0f / SIM_RATE_HZ;
    for (float t = 0.0f; t < SIM_UI_PERIOD_S; t += dt) {
        step(dt);
    }
    motion_calibration_t cal;
    if (motion_pipeline_take_calibration(&sim.pipeline, &cal)) {
        sim.calibrated_once = true;
        fprintf(stderr, "gauge_backend: calibrated, yaw=%.1f deg\n", (double)(cal.yaw_rad * 57.29578f));
    }
    motion_compass_cal_t mag_cal;
    if (motion_pipeline_take_compass_calibration(&sim.pipeline, &mag_cal)) {
        fprintf(stderr, "gauge_backend: compass calibrated, radius=%.1f uT\n", (double)mag_cal.radius_ut);
    }
    motion_chrono_records_t records;
    if (motion_pipeline_take_chrono_records(&sim.pipeline, &records)) {
        fprintf(stderr, "gauge_backend: chrono 0-100 best=%.2f s, 100-0 best=%.2f s (%.0f m)\n",
                (double)records.best_0_100[0], (double)records.best_100_0[0],
                (double)records.dist_100_0[0]);
    }
    /* No AI button in the preview: confirm the north when the car faces it. */
    motion_compass_view_t cv;
    motion_pipeline_compass_view(&sim.pipeline, &cv);
    if (cv.state == MOTION_COMPASS_ALIGNING && sim.north_s > SIM_NORTH_AT_S + 2.0f && cv.steady) {
        motion_pipeline_compass_align(&sim.pipeline);
        fprintf(stderr, "gauge_backend: north confirmed (simulated AI press)\n");
    }
    motion_tilt_view_t tv;
    motion_pipeline_tilt_view(&sim.pipeline, &tv);
    /* Trace once per second on the hill, every 10 s elsewhere (the sim time
     * advances by 0.04 s per refresh: detect crossings, not modulo windows). */
    static float last_trace_s;
    const float hill_t = fmodf(sim.time_s, SIM_LOOP_S);
    const bool on_hill = hill_t >= 76.0f && hill_t < 80.0f;
    const float period = on_hill ? 1.0f : 10.0f;
    if (floorf(sim.time_s / period) != floorf(last_trace_s / period)) {
        last_trace_s = sim.time_s;
        if (tv.valid) {
            fprintf(stderr, "gauge_backend: tilt shown pitch %.1f roll %.1f, true %.1f %.1f\n",
                    (double)tv.pitch_deg, (double)tv.roll_deg, (double)sim.pitch_deg, (double)sim.roll_deg);
        } else {
            fprintf(stderr, "gauge_backend: tilt not shown yet (waiting for a stop)\n");
        }
    }
    /* Accuracy trace for headless runs: displayed vs simulated heading. */
    if (cv.state == MOTION_COMPASS_READY && cv.heading_valid && fmodf(sim.time_s, 10.0f) < SIM_UI_PERIOD_S) {
        fprintf(stderr, "gauge_backend: heading shown %.0f, true %.0f\n", (double)cv.heading_deg,
                (double)sim.heading_deg);
    }
    /* A rejected GSP update is otherwise silent (only kept in the stats). */
    static esp_gsp_err_t last_error;
    app_ui_stats_t stats;
    if (sim.controller && app_ui_read_stats(sim.controller, &stats) == ESP_GSP_OK &&
        stats.last_error != last_error) {
        last_error = stats.last_error;
        fprintf(stderr, "gauge_backend: GSP update rejected (%d), page %u\n", (int)last_error,
                (unsigned)stats.page);
    }
    out->imu_ok = true;
    out->mag_ok = true;
    motion_pipeline_status(&sim.pipeline, &out->motion);
    motion_pipeline_view(&sim.pipeline, &out->gforce);
    motion_pipeline_compass_view(&sim.pipeline, &out->compass);
    motion_pipeline_chrono_view(&sim.pipeline, &out->chrono);
    motion_pipeline_tilt_view(&sim.pipeline, &out->tilt);
    out->battery_percent = 80 - (int)(sim.time_s / 60.0f) % 70; /* slow drain */
    out->charging = false;
    /* Plugged in most of the time (car voltage in the header), on its own
     * battery for 20 s every minute. */
    out->external_power = fmodf(sim.time_s, 60.0f) < 40.0f;
}

/* Simulated OBD link: scan, connection, K-Line init, then live values
 * (speed integrated from the simulated drive); the battery goes stale for
 * a moment to show the "--" handling. */
/* Simulated trouble codes: two stored (lamp on), one pending; a request
 * answers after 2 s, a clear empties the memory. */
#define SIM_DTC_DELAY_S 2.0f
static struct {
    int op;              /* 0 none, 1 read, 2 clear */
    float due_s;
    bool cleared;
    bool done;
    uint32_t generation;
} sim_dtc;

static void sim_obd_dtc_request(void *ctx, bool clear)
{
    (void)ctx;
    sim_dtc.op = clear ? 2 : 1;
    sim_dtc.due_s = sim.time_s + SIM_DTC_DELAY_S;
    fprintf(stderr, "gauge_backend: DTC %s requested\n", clear ? "clear" : "read");
}

static void sim_fill_dtc(obd_dtc_view_t *d)
{
    if (sim_dtc.generation == 0 && sim_dtc.op == 0) {
        sim_obd_dtc_request(NULL, false); /* the session reads once on connect */
    }
    if (sim_dtc.op && sim.time_s >= sim_dtc.due_s) {
        sim_dtc.cleared = sim_dtc.cleared || sim_dtc.op == 2;
        sim_dtc.op = 0;
        sim_dtc.done = true;
        sim_dtc.generation++;
    }
    d->status = sim_dtc.op == 2 ? OBD_DTC_CLEARING : sim_dtc.op == 1 ? OBD_DTC_READING
                : sim_dtc.done  ? OBD_DTC_DONE : OBD_DTC_IDLE;
    d->generation = sim_dtc.generation;
    if (!sim_dtc.done) {
        return;
    }
    d->mil_known = true;
    d->cleared = sim_dtc.cleared;
    if (sim_dtc.cleared) {
        return;
    }
    d->mil_on = true;
    d->mil_count = 2;
    static const obd_dtc_t codes[] = {
        {0x0301, OBD_DTC_STORED}, {0x1296, OBD_DTC_STORED}, {0x0171, OBD_DTC_PENDING},
        {0x0420, OBD_DTC_PENDING}, {0x0135, OBD_DTC_PENDING},
    };
    d->count = (uint8_t)(sizeof(codes) / sizeof(codes[0]));
    memcpy(d->codes, codes, sizeof(codes));
}

static void sim_read_obd(void *ctx, obd_view_t *out)
{
    (void)ctx;
    static float speed_kmh;
    static float last_t;
    const float dt = sim.time_s - last_t;
    last_t = sim.time_s;
    speed_kmh += sim.forward * 9.81f * 3.6f * dt;
    if (speed_kmh < 0.0f || segment_at(sim.time_s)->parked) {
        speed_kmh = 0.0f;
    }
    memset(out, 0, sizeof(*out));
    const float t = sim.time_s;
    snprintf(out->adapter, sizeof(out->adapter), "OBDII");
    if (t < 3.0f) {
        out->state = OBD_LINK_SCANNING;
        return;
    }
    if (t < 4.5f) {
        out->state = OBD_LINK_CONNECTING;
        return;
    }
    snprintf(out->version, sizeof(out->version), "ELM327 v1.5");
    out->values[OBD_V_BATTERY] = (obd_value_t) {12.4f, OBD_VALUE_OK};
    if (t < 6.0f) {
        out->state = OBD_LINK_ADAPTER_INIT;
        return;
    }
    if (t < 12.0f) {
        out->state = OBD_LINK_ECU_CONNECTING;
        return;
    }
    out->state = OBD_LINK_LIVE;
    sim_fill_dtc(&out->dtc);
    snprintf(out->protocol, sizeof(out->protocol), "ISO 9141-2");
    out->rate_hz = 4.6f;
    /* Gears every 45 km/h: the launch revs into the red zone. */
    const float in_gear = speed_kmh < 1.0f ? 0.0f : fmodf(speed_kmh, 45.0f) + 8.0f;
    const float rpm = 850.0f + in_gear * 110.0f + fmaxf(sim.forward, 0.0f) * 1500.0f;
    const float loop_t = fmodf(t, SIM_LOOP_S);
    const float load = fminf(fmaxf(20.0f + sim.forward * 180.0f, 0.0f), 100.0f);
    out->values[OBD_V_RPM] = (obd_value_t) {rpm, OBD_VALUE_OK};
    out->values[OBD_V_SPEED] = (obd_value_t) {speed_kmh, OBD_VALUE_OK};
    /* Cold start, then a hot spell (yellow) on the roundabouts. */
    const float hot = (loop_t > 55.0f && loop_t < 70.0f) ? 18.0f : 0.0f;
    out->values[OBD_V_COOLANT] = (obd_value_t) {fminf(40.0f + t, 90.0f) + hot, OBD_VALUE_OK};
    out->values[OBD_V_LOAD] = (obd_value_t) {load, OBD_VALUE_OK};
    out->values[OBD_V_IAT] = (obd_value_t) {24.0f + speed_kmh * 0.05f, OBD_VALUE_OK};
    out->values[OBD_V_MAF] = (obd_value_t) {3.0f + rpm * load / 2500.0f, OBD_VALUE_OK};
    out->values[OBD_V_THROTTLE] = (obd_value_t) {fmaxf(load - 12.0f, 0.0f), OBD_VALUE_OK};
    out->values[OBD_V_TIMING] = (obd_value_t) {28.0f - load * 0.2f, OBD_VALUE_OK};
    out->values[OBD_V_BARO] = (obd_value_t) {96.0f, OBD_VALUE_OK};
    out->values[OBD_V_MODULE_VOLT] = (obd_value_t) {14.0f, OBD_VALUE_OK};
    const bool stale = fmodf(t, 30.0f) > 25.0f;
    out->values[OBD_V_BATTERY] = (obd_value_t) {14.1f, stale ? OBD_VALUE_STALE : OBD_VALUE_OK};
    out->values[OBD_V_MAP] = (obd_value_t) {0.0f, OBD_VALUE_UNSUPPORTED};
    /* Extra values an ARX-era ECU may give; the rest is unsupported. */
    out->values[OBD_V_OIL] = (obd_value_t) {fminf(30.0f + t * 0.8f, 96.0f) + hot * 0.5f, OBD_VALUE_OK};
    out->values[OBD_V_STFT1] = (obd_value_t) {2.3f * sinf(t * 0.7f), OBD_VALUE_OK};
    out->values[OBD_V_LTFT1] = (obd_value_t) {3.1f, OBD_VALUE_OK};
    out->values[OBD_V_O2_S1] = (obd_value_t) {0.45f + 0.4f * sinf(t * 3.0f), OBD_VALUE_OK};
    out->values[OBD_V_O2_S2] = (obd_value_t) {0.68f, OBD_VALUE_OK};
    out->values[OBD_V_RUNTIME] = (obd_value_t) {t / 60.0f, OBD_VALUE_OK};
    out->values[OBD_V_ABS_LOAD] = (obd_value_t) {load * 1.4f, OBD_VALUE_OK};
    out->values[OBD_V_CMD_LAMBDA] = (obd_value_t) {1.0f, OBD_VALUE_OK};
    out->values[OBD_V_AMBIENT] = (obd_value_t) {8.0f, OBD_VALUE_OK};
    out->values[OBD_V_PEDAL_D] = (obd_value_t) {load * 0.8f, OBD_VALUE_OK};
    out->values[OBD_V_PEDAL_E] = (obd_value_t) {load * 0.4f, OBD_VALUE_OK};
    out->values[OBD_V_CMD_THROTTLE] = (obd_value_t) {fmaxf(load - 10.0f, 0.0f), OBD_VALUE_OK};
    for (int i = OBD_V_OIL; i < OBD_V_COUNT; ++i) {
        if (out->values[i].state == OBD_VALUE_NONE) {
            out->values[i].state = OBD_VALUE_UNSUPPORTED;
        }
    }
}

/* Page list kept in memory for the session (the device saves it in NVS). */
static app_ui_gauges_t saved_gauges;
static bool has_saved;

static bool sim_load_gauges(void *ctx, app_ui_gauges_t *out)
{
    (void)ctx;
    if (has_saved) {
        *out = saved_gauges;
    }
    return has_saved;
}

static void sim_save_gauges(void *ctx, const app_ui_gauges_t *gauges)
{
    (void)ctx;
    saved_gauges = *gauges;
    has_saved = true;
    fprintf(stderr, "gauge_backend: gauges saved: %u pages, red line %u\n", (unsigned)gauges->count,
            (unsigned)gauges->redline_rpm);
    for (int i = 0; i < gauges->count; ++i) {
        fprintf(stderr, "gauge_backend:   page %d value %u style %u\n", i, (unsigned)gauges->pages[i].value,
                (unsigned)gauges->pages[i].style);
    }
}

/* Last page: the device keeps it in NVS. Here GAUGE_SIM_LAST_PAGE plays a
 * remembered page, to test the start page. */
static bool sim_load_page(void *ctx, uint16_t *out)
{
    (void)ctx;
    const char *env = getenv("GAUGE_SIM_LAST_PAGE");
    if (!env || !*env) {
        return false;
    }
    *out = (uint16_t)strtoul(env, NULL, 10);
    fprintf(stderr, "gauge_backend: last page loaded: %u\n", (unsigned)*out);
    return true;
}

static void sim_save_page(void *ctx, uint16_t page)
{
    (void)ctx;
    fprintf(stderr, "gauge_backend: last page saved: %u\n", (unsigned)page);
}

static void sim_set_brightness(void *ctx, uint8_t percent)
{
    (void)ctx;
    fprintf(stderr, "gauge_backend: brightness %u %%\n", (unsigned)percent);
}

static void sim_obd_set_wanted(void *ctx, obd_value_mask_t focus, obd_value_mask_t background)
{
    (void)ctx;
    fprintf(stderr, "gauge_backend: OBD wanted focus=0x%llx background=0x%llx\n",
            (unsigned long long)focus, (unsigned long long)background);
}

/* The esp-gsp 1.5.1 sim bridge does not implement the batch setter: apply
 * the entries one by one (atomicity does not matter in the preview). */
esp_gsp_err_t esp_gsp_component_set_properties(esp_gsp_handle_t gsp, const gsp_component_property_update_t *updates,
                                               size_t count)
{
    if (!updates && count) {
        return ESP_GSP_ERR_INVALID_ARG;
    }
    for (size_t i = 0; i < count; ++i) {
        const esp_gsp_err_t err =
            esp_gsp_component_set_property(gsp, updates[i].component, updates[i].property, &updates[i].value);
        if (err != ESP_GSP_OK) {
            fprintf(stderr, "gauge_backend: batch entry %u rejected: component 0x%08x property 0x%08x (%d)\n",
                    (unsigned)i, (unsigned)updates[i].component, (unsigned)updates[i].property, (int)err);
            return err;
        }
    }
    return ESP_GSP_OK;
}

static void sim_recalibrate(void *ctx)
{
    (void)ctx;
    motion_pipeline_recalibrate(&sim.pipeline);
    sim.calibrated_once = false;
    sim.time_s = 0.0f; /* replay the parked + learning segments */
    fprintf(stderr, "gauge_backend: recalibration requested\n");
}

static void sim_reset_peaks(void *ctx)
{
    (void)ctx;
    motion_pipeline_reset_peaks(&sim.pipeline);
}

static void sim_compass_calibrate(void *ctx, bool start)
{
    (void)ctx;
    motion_pipeline_compass_calibrate(&sim.pipeline, start);
    fprintf(stderr, "gauge_backend: compass calibration %s\n", start ? "started" : "cancelled");
}

static void sim_compass_align(void *ctx)
{
    (void)ctx;
    motion_pipeline_compass_align(&sim.pipeline);
}

static void sim_tilt_reset_max(void *ctx)
{
    (void)ctx;
    motion_pipeline_tilt_reset_max(&sim.pipeline);
}

static void sim_tilt_set_zero(void *ctx)
{
    (void)ctx;
    motion_pipeline_tilt_set_zero(&sim.pipeline);
    fprintf(stderr, "gauge_backend: inclinometer zero set\n");
}

static void sim_chrono_clear_records(void *ctx)
{
    (void)ctx;
    motion_pipeline_chrono_clear_records(&sim.pipeline);
}

static void sim_chrono_dismiss(void *ctx)
{
    (void)ctx;
    motion_pipeline_chrono_dismiss(&sim.pipeline);
}

esp_gsp_err_t gsp_bridge_app_init(esp_gsp_handle_t ui)
{
    sim.noise_state = 12345u;
    sim.heading_deg = 247.0f;   /* same start heading as the mockup */
    if (!motion_pipeline_init(&sim.pipeline, (float)SIM_RATE_HZ, NULL)) {
        return ESP_GSP_ERR_INVALID_ARG;
    }
    const app_ui_sources_t sources = {
        .read = sim_read,
        .recalibrate = sim_recalibrate,
        .reset_peaks = sim_reset_peaks,
        .compass_calibrate = sim_compass_calibrate,
        .compass_align = sim_compass_align,
        .chrono_dismiss = sim_chrono_dismiss,
        .chrono_clear_records = sim_chrono_clear_records,
        .tilt_reset_max = sim_tilt_reset_max,
        .tilt_set_zero = sim_tilt_set_zero,
        .take_button_presses = NULL,
        .ctx = NULL,
        .read_obd = sim_read_obd,
        .obd_ctx = NULL,
        .obd_set_wanted = sim_obd_set_wanted,
        .obd_dtc_request = sim_obd_dtc_request,
        .load_gauges = sim_load_gauges,
        .save_gauges = sim_save_gauges,
        .load_page = sim_load_page,
        .save_page = sim_save_page,
        .store_ctx = NULL,
        .set_brightness = sim_set_brightness,
    };
    return app_ui_create(ui, &sources, &sim.controller);
}

void gsp_bridge_app_deinit(esp_gsp_handle_t ui)
{
    (void)ui;
    app_ui_stats_t stats;
    if (app_ui_read_stats(sim.controller, &stats) == ESP_GSP_OK) {
        fprintf(stderr, "gauge_backend: refreshes=%u page=%u last_error=%d\n",
                (unsigned)stats.refreshes, (unsigned)stats.page, (int)stats.last_error);
    }
    /* The bridge calls deinit after poll exits; no callbacks can use the state. */
    const esp_gsp_err_t err = app_ui_destroy(&sim.controller);
    if (err != ESP_GSP_OK) {
        fprintf(stderr, "gauge_backend: cleanup failed (%d)\n", err);
    }
}
