# app_sensors

The device-side data sources for `app_ui`. One FreeRTOS task, `sensors` (priority 5, 6 KB stack), owns the hardware.

## Responsibilities

- **IMU:** BMI270 via the BSP at 100 Hz, ±4 g. Every sample goes through the `motion_pipeline` (calibration, G-force, peaks, trace).
- **Battery:** BQ27220 read at 1 Hz. Charging is reported when the current is positive; external power (USB: charging, or full and held by the charger) when it is above -20 mA. On its own battery the board draws well over 50 mA. The UI then shows the car voltage instead of the Mosaico battery.
- **Magnetometer:** BMM150 #0 at 10 Hz, axes mapped to the BMI270 frame (measured with `tools/mag_axes.py`). **Disabled** (`COMPASS_ENABLED false`): inside the car the field is unusable (board magnets near saturation, car steel, wiring). The code stays for a future GPS-assisted compass. BMM150 #1 has no measured mapping and is never used.
- **AI button:** GPIO7, active low, sampled at 100 Hz with a 30 ms debounce. A press is counted on release.
- **Calibration persistence:** stored in NVS (namespace `gauge`, key `motion_cal`), as a versioned blob that is written only when a calibration completes.
  - An unknown version or size is ignored. It is never misread.
  - Only the calibration persists. Peaks and the trace are RAM only and are always cleared at boot.
- **Other persisted values** (same namespace, versioned blobs, written outside the lock):
  - `chrono_rec`: the 3 best 0-100 and 100-0 times (and 100-0 distances).
  - `tilt_zero`: the inclinometer zero, stored with the mounting calibration it was taken in and ignored for any other one.
  - `compass_cal` (v3): compass calibration with its north offset, same mounting rule (unused while the compass is disabled).

## Dependencies

`app_ui` (types), `app_motion`, `esp-mosaico-bsp`, `esp_driver_gpio`, `esp_timer`, `nvs_flash`.

`nvs_flash_init()` must already have been called.

## Concurrency

- **Mutex:** one mutex guards the pipeline and the published values.
- **UI calls:** UI callbacks (`read`, `recalibrate`, `reset_peaks`, chrono and inclinometer commands, `take_button_presses`) run on the GSP render task. They only copy data or set request flags under that mutex.
- **Request timing:** the sensor task applies requests at its next sample, at most 10 ms later.
- **Flash writes:** they happen outside the lock.

## Errors

- **IMU fails to start:** `imu_ok = false` from the first frame.
- **IMU stops answering:** after 50 consecutive failed reads (0.5 s), `imu_ok` becomes false. The UI then shows "Capteur indisponible" instead of stale values.
- **Battery gauge missing:** the battery is reported as unknown ("--%").
- **NVS write failure:** logged. The calibration stays active until reboot.
- **`app_sensors_start`:** returns `ESP_ERR_NO_MEM` or `ESP_ERR_INVALID_STATE` only for allocation or initialisation failures, after rolling back.

## Usage

```c
app_sensors_handle_t sensors;
ESP_ERROR_CHECK(app_sensors_start(&sensors));
app_ui_sources_t sources;
app_sensors_ui_sources(sensors, &sources);
```
