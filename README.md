# OBD Gauge for ESP-Mosaico

Live OBD2 gauges, G-force, inclinometer and 0-100 timer on the
[ESP-Mosaico](https://github.com/esp-mosaico/esp-mosaico-vibe) board, through a
Bluetooth LE ELM327 adapter. The on-screen interface is in French.

*Jauges OBD2 en direct, force G, inclinomètre et chrono 0-100 sur l'ESP-Mosaico, via un
adaptateur ELM327 Bluetooth LE. L'interface est en français.*

![Gauge pages](docs/images/cover_gauges.png)
![G-force, settings and OBD status pages](docs/images/cover_features.png)

This repository holds version **1.0.0**, the version published as a Mosaico Idea.

## Features

- **Gauge pages** (up to 8): one OBD2 value per page, big number or needle style.
  60+ standard SAE J1979 values (RPM, speed, coolant, oil temperature when the car
  provides it, boost, battery voltage...); unsupported values are greyed out.
  Adjustable red line, trip min/max, cold-engine hint.
- **État OBD**: adapter and protocol status, read and clear trouble codes (DTC).
- **Force G**, **Inclinomètre** and **Chrono** (estimated 0-100 / 100-0 km/h) from the
  board's IMU, with automatic mounting calibration.
- Pages, brightness and the last page shown are kept across power cycles.

Tested with KONNWEI KW906 / KW901 (BLE) on a 2004 Skoda Octavia 1.8T (ISO 9141-2).
Classic Bluetooth (SPP) adapters are not supported. Motion values are estimates;
do not interact with the device while driving.

## Building

The app builds inside the official ESP-Mosaico workspace, which provides the pinned
ESP-IDF, tools and board support:

```sh
git clone --recursive https://github.com/esp-mosaico/esp-mosaico-vibe
cd esp-mosaico-vibe/projects
git clone <this repository> obd_gauge
cd ..
python mosaico.py project sim --project projects/obd_gauge --interactive   # PC simulator
python mosaico.py iris system-update --project projects/obd_gauge         # install on the board
```

Follow the workspace documentation for the ESP-IDF setup (target `esp32s31`).

## License

Copyright (C) 2026 MakeWake.

This program is free software: you can redistribute it and/or modify it under the
terms of the GNU General Public License as published by the Free Software Foundation,
either version 3 of the License, or (at your option) any later version. See
[LICENSE](LICENSE).

Files derived from the ESP-Mosaico Hello World template (`components/app_config`,
`components/app_display`, `main/main.c`, `components/app_ui/host/platform_pc.c`) keep
their original Apache-2.0 license, as marked in their SPDX headers. The DejaVu fonts in
`components/app_ui/ui/fonts` keep their own license (see the LICENSE file there).
Dependencies fetched at build time (ESP-IDF, ESP-GSP, LVGL, NimBLE, board support and
registry components) keep their upstream licenses.

## Developer notes

The same GSP 1.5.1 scene and portable C UI run on PC and ESP-Mosaico.

From the workspace root:

```sh
python mosaico.py project sim --project projects/obd_gauge --interactive
python mosaico.py recover
python mosaico.py iris system-update --project projects/obd_gauge
```

Run `recover` before the first install on a blank or unverified device.
Use `system-update` for new apps or changed resources/layouts. Use `app-update`
only for code changes with an identical full partition table and resources.

To add an Iris UART link, run from the generated project directory with ESP-IDF
activated:

```sh
idf.py -B build-uart -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.application.defaults;sdkconfig.uart.defaults" build
```

For USB Serial/JTAG, replace `uart` with `usj` in the build directory and overlay
filename. These optional overlays retain the default transports. UART uses the
UART0 console pins at 115200 baud. Separate build directories keep each generated
`sdkconfig` independent; changing defaults does not override an existing config.

Application components:

- `components/app_config`: device-side shared configuration reads from Vibe Mode.
- `components/app_ui`: portable gauge UI controller, canvas trace renderer and formatting.
- `components/app_motion`: portable motion math (calibration, G-force, peaks, trail).
- `components/app_sensors`: device data sources (IMU, battery, AI button, NVS calibration).
- `components/app_display`: BSP-to-GSP display and optional touch policy.
- `components/app_obd`: portable OBD logic (ELM327 parsing, the catalogue of the 61 values: every numeric SAE J1979 mode 01 value useful on a gauge, oil temperature included, plus the adapter voltage; poll scheduler with 64-bit value masks; trouble codes: mode 03 / 07 parsing for K-Line and CAN, mode 04 clear reply, French descriptions of the common generic codes in `obd_dtc_table.c`, manufacturer codes such as VAG P1xxx shown as such).
- `components/app_obd_link`: device BLE link to the ELM327 adapter. It also serves trouble code requests (`obd_link_request_dtc`) between two polls: lamp (0101), stored (03) and pending (07) codes, read once per session and on demand; a clear (04) is refused by the ECU while the engine runs (`7F 04 22`).
- `components/app_gauge_store`: device persistence of the user's gauge pages (NVS).
- `main`: device startup and dependency composition only.
- `components/app_ui/host`: desktop adapter (synthetic drive) and its separate CMake build,
  reusing the same controller and motion code; excluded from the ESP32 build.
- `components/app_ui/ui/main.json`: scene generated by `tools/gen_gauge_scene.py`;
  generated bindings and bundles stay in the build.
- `tools/`: `run_host_tests.ps1` (unit tests), `sim.ps1` (simulator), `sim_drive.py`
  (scripted simulator run with screenshots), `gen_gauge_scene.py`.

`project sim` discovers a unique scene under `components/*/ui/main.json` (or the
older root `ui/main.json`). With multiple scenes, select one using `--scene PATH`,
relative to the project. This previews only that scene; omit `--scene` to run the
PC backend and its compiled application behavior.

Dependency direction is `main -> app_sensors -> app_ui -> app_motion`,
`app_ui -> ESP-GSP`, `app_sensors -> BSP`,
`main -> app_display -> BSP/ESP-GSP`, `main -> app_obd_link -> app_obd`,
`main -> app_gauge_store -> app_ui`, `app_ui -> app_obd`, and
`main -> app_config -> esp_mosaico_app_recovery`. No application component depends on
`main`; dependencies between application components follow the arrows above. Public headers live in `include/`; private state stays
in implementation files. Each component README includes its contract and usage.

Device startup reads the saved `wifi_ssid` and `wifi_password` through
`app_config_load_wifi()` and the public `mosaico_shared_get()` API. Configure Wi-Fi
in Vibe Mode; shared values live in `sysmeta/shared` and remain available when
switching to an application. Startup logs availability only and clears the
temporary credentials. Missing or invalid configuration leaves the UI running.
Hello World does not start a Wi-Fi connection; use the loaded snapshot when
adding a device networking component. An empty saved password means an open
network; a missing password key means configuration is incomplete.

For API keys, tokens and other shared strings, configure a custom key in
Vibe Mode > Settings > Shared information and follow the example in
[`app_config`](components/app_config/README.md). Default to this public read path
for user-provisioned shared configuration. Keep secrets out of source and logs,
and preserve NVS on errors. The PC backend does not access device configuration.
[`AGENTS.md`](AGENTS.md) carries these conventions into generated projects.

When adding behavior, keep `main` as a composition root. Add cohesive `app_*`
components only for independent responsibilities, declare public/private CMake
dependencies explicitly, and keep the graph acyclic. Avoid cross-module globals;
pass handles, context and value snapshots. Keep each public API comment within
three lines, describing its purpose and key preconditions/results. Put detailed
ownership, lifecycle, threading and timeout contracts in the component README;
document units and ranges beside fields.
Third-party dependencies retain upstream names. Pins and workspace overrides live
in `main/idf_component.yml` and the root CMake configuration. Apply local patches
in a dedicated dependency checkout and select it with `override_path`; never edit
`managed_components/` in place.

Git, editor and hook entry files stay at the root; format rules, project policy
and setup instructions live in `tools/quality/`. See its README to enable hooks.
The `tools/quality/policy.json` prefix rule checks local application component names.
Architecture and API semantics also require code review; formatter/static-analysis
success alone does not establish those contracts.
