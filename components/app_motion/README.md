# app_motion

Portable motion math for the gauge, in C. It depends on nothing but `libm`: no ESP-IDF, FreeRTOS or BSP. The same sources build for the device, the GSP simulator backend and the host tests.

## Responsibilities

**Mounting frame (`motion_frame_*`)**
- Rotation from the sensor frame to the car frame: X right, Y forward, Z up.
- It is built from the gravity reaction measured at rest, plus a yaw correction.
- With yaw 0, forward defaults to the back of the board (screen facing the driver). When the board lies flat, forward is the top edge of the screen.

**Stillness detection (`motion_still_*`)**
- Samples are evaluated in fixed blocks, at most `MOTION_STILL_BLOCK_MAX` samples each.
- A block counts as still when all of these hold:
  - per-axis accelerometer standard deviation ≤ 0.02 g;
  - peak rotation rate ≤ 3 °/s;
  - gravity norm between 0.85 and 1.15 g.

**Forward learning (`motion_forward_*`)**
- Input: unit votes of horizontal acceleration, in the provisional frame (yaw 0).
- A sample is used only if acceleration is ≥ 0.08 g and the yaw rate is ≤ 4 °/s.
- The result is refused when the votes disagree: if the length of the mean vector is below 0.85, no result is returned.

**G-force (`motion_gforce_*`)**
- First-order low-pass, four directional peaks, automatic scale (1.0 or 1.5 g)
  and a 64-point trail history used to draw the fading line.
- A peak falls back to the current value when it is not exceeded for
  `peak_hold_s` (60 s in the pipeline). The wide scale holds while any peak or
  the current value exceeds 1 g.
- Samples are dropped when NaN or above 3 g; gaps longer than 0.5 s restart
  the filter.
- Nothing is persisted: a re-init (reboot) clears peaks and trail.

**Inclinometer (`motion_tilt_*`)**
- Pitch (nose up > 0) and roll (right side down > 0) in degrees, relative to the mounting calibration plus a user zero taken on flat ground.
- Complementary filter: the gyroscope follows changes, the low-passed accelerometer removes the drift. Stationary = consecutive 0.5 s blocks with the same mean, low within-block variance (road body motion), low rotation and |a| close to 1 g; the state drops at once when the car moves. While stationary the accelerometer is trusted quickly and the gyro bias is learned; while driving, accelerometer angles more than 4 deg away (acceleration, braking, turns) are ignored and small differences are corrected slowly (8 s).
- Angles are only reported after converging during a stop (`valid`), so a start while moving shows "--" instead of a slope. Alert levels: roll >= 15 / 25 deg, slope >= 25 / 40 %.

**Chrono (`motion_chrono_*`)**
- Estimated 0-100 km/h: auto-armed when stationary, longitudinal offset (slope + bias) taken at rest, gyro pitch compensation, integration until 100 km/h with an estimated margin.
- Estimated 100-0 km/h: at each stop, backward integration from the stop over a 25 s ring buffer; reported only for one continuous braking started above 100 km/h. Pitch/roll rates above 30 deg/s (board handled, loose mount) void a run or a braking. Records: 3 best of each, persisted by the owner.

**Compass (`motion_compass_*`, currently not displayed)**
- Full-turn ellipse fit (hard + soft iron) in the car-frame horizontal plane, then a north alignment step (the board iron rotates the field by a fixed angle the turn cannot see). Kept for a future GPS-assisted compass.

**Pipeline (`motion_pipeline_*`)**
- Calibration state machine CALIBRATING -> LEARN_FORWARD -> READY feeding the
  G-force stage, the inclinometer (from LEARN_FORWARD on, in the provisional
  frame), the chrono (READY only) and the compass. A new mounting frame resets
  the chrono history, the inclinometer (and its zero) and the compass. The owner
  persists the calibration, chrono records, inclinometer zero and compass
  calibration (`take_*` / `restore*`).

## Conventions and units

- Accelerations are in **g**, rates in **°/s**, times in **seconds**, angles in **radians**. Yaw is counter-clockwise seen from above.
- **Display, as confirmed in the design:** the dot follows the inertial force.
  - Braking moves the dot up (`dot_y > 0`).
  - A left turn moves it right (`dot_x > 0`).
  - `longitudinal_g` is positive when accelerating.
- The sensor frame must be right-handed. The BMI270 axes reported by `bsp_imu_get_accel()` are.

## Ownership and threading

All state lives in caller-owned structs: nothing is global and nothing is allocated. The functions are not thread-safe. Use one owner per struct, normally the sensor task, and publish copies of `motion_gforce_view_t` to the UI. NULL arguments are tolerated: these calls do nothing or return false.

## Usage

```c
motion_frame_t frame;
motion_gforce_t gf;
motion_gforce_init(&gf, 5.0f, 3.0f, 60.0f);
if (motion_frame_from_gravity(&gravity_at_rest, saved_yaw, &frame)) {
    motion_gforce_update(&gf, motion_frame_apply(&frame, accel_g), dt_s);
}
motion_gforce_view_t view;
motion_gforce_view(&gf, &view);
```

## Tests

```sh
cmake -S components/app_motion/test -B build-test/app_motion
cmake --build build-test/app_motion
ctest --test-dir build-test/app_motion --output-on-failure
```

## Known limitation

On a slope, part of gravity leaks into the horizontal axes, roughly sin(slope) g: about 0.1 g on a 10 % grade. Gyroscope compensation is a later improvement.
