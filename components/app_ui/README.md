# app_ui

Portable UI controller of the gauge. It is the same code on the device and in the GSP simulator. It depends only on the public ESP-GSP API, the bindings generated from `ui/main.json`, and `app_motion` types. It never includes the BSP, FreeRTOS, NVS or `main`.

## Files

| File | Role |
|---|---|
| `app_ui.c` | Refresh timer (33 ms), page tracking, rendering of the G-force page, events, cached GSP setters |
| `app_ui_tilt.c` | Inclinometer page (page 2): station-wagon silhouettes rotated and tinted by GSP, values, maximums |
| `app_ui_chrono.c` | Chrono page (page 3): ready / running / result states, speed arc, records |
| `app_ui_gauge.c` | Gauge page slots: digital / needle gauges, OBD status and "+" pages, page dots, end bounce, OBD wishes, header (battery or car voltage) |
| `app_ui_menu.c` | Page settings overlay (scrolling list): style, brightness, red line, value, delete; new-page chooser |
| `app_ui_obd.c` | OBD status page group of a slot: link, two values, trouble codes card |
| `app_ui_dtc.c` | Trouble codes overlay (scrolling list), read and two-tap clear |
| `ui_gauge.c` | Pure gauge model (host-tested): page list, scales, levels, angles, texts |
| `ui_scene_keys.h` | **Generated** with the scene: object keys and action ids of the slots, dots and menu |
| `app_ui_compass.c` | Compass page: **not built** while the compass is hidden (needs `build_compass_page()` in the scene and the file back in both CMake lists) |
| `app_ui_priv.h` | Controller state shared by the page files |
| `ui_rose.c` | Software renderer of the compass rose canvas (kept with the compass, host-tested) |
| `ui_format.c` | Pure text and number helpers: French decimal comma, captions, battery, calibration panel |
| `ui_trace.c` | Software renderer of the target canvas: anti-aliased rings, crosshair and the fading trace line |
| `ui_layout.h` | Geometry shared with `tools/gen_gauge_scene.py`. Keep the two in sync |
| `ui/main.json` | **Generated** by `python tools/gen_gauge_scene.py`. Do not edit by hand |
| `host/` | Desktop adapter that drives the real motion pipeline with a synthetic drive |
| `test/` | Host unit tests for `ui_format`, `ui_trace`, `ui_rose` and `ui_gauge` |

## Data flow

The data sources (`app_ui_sources_t`) supply value copies of the following:
- motion status;
- G-force view;
- battery level and external power;
- the OBD view (`read_obd`).

They also accept commands: recalibration, peak reset, the OBD values wanted (`obd_set_wanted`), a trouble codes read or clear (`obd_dtc_request`, answered through `obd_view_t.dtc`), loading / saving the gauge pages (`load_gauges` / `save_gauges`) and the last page shown (`load_page` / `save_page`: saved once a page has stayed ~2 s on screen, shown again at start; a page that no longer exists falls back to the last one). AI-button presses are pulled from the sources.

On the device they are implemented by `app_sensors`, `app_obd_link` and `app_gauge_store`. On the host, `host/platform_pc.c` implements them.

## Gauge pages

**Pages.** The scene has 3 motion pages and 9 generic slots (GSP page counts are compile-time). The slots follow the user's page list (`app_ui_gauges_t`, at most 8 gauge pages): the gauges, then the OBD status page, then "+" while fewer than 8. Unused slots sit after the end: settling on one bounces back to the last page (requested once, then a jump after ~1 s). The dots are laid out for the pages in use. Default pages: Régime and Eau, digital, red line 6500 rpm.

**Gauges.** Two styles per page: *Chiffre* (big number, 270° arc) and *Aiguille* (needle dial, smoothed at ~80 ms). Each value has a fixed scale (`ui_gauge_scale`); RPM scales to the user's red line (adjustable 3000-11500 rpm in 250 steps, shared by all RPM pages). Colours: white, pastel yellow (warning), red (danger), never orange. GSP cannot change a label or needle colour, so each has three copies and the right one is shown. Trip min / max (since boot; AI button resets the shown value) while the link is live, otherwise the link state.

**Static content** (tick image, scale labels, zones, unit) is pushed when a slot's page changes: one atomic property batch (instance-owned scratch) plus the label texts, for at most one slot per refresh, the visible slot first. The GSP queue depth is raised to 64 (`sdkconfig.defaults`).

**Settings overlay.** Long press on a gauge opens a full-page overlay: the display style on top (pill "Chiffre" / "Aiguille", the green half is the current one), then a list, one column, scrolled with the finger (GSP `list` `menu_list`, row template `mrow`, rows filled by `bind_row()` in `app_ui_menu.c`). Rows: screen brightness (10-100 % in steps of 10, global, applied at once through the `set_brightness` source on the render task), red line (global, used by RPM pages), then every OBD value of the catalogue (`ui_menu_value_order`), and delete (second tap within 3 s). Setting rows react to the left third (−) and right third (+) of the row. The values the car provides come first; the others follow, greyed and ignored. The order is fixed while the list is open: a value that stops answering is greyed in place. The current value is green with a ✓ and scrolled into view. Changes apply at once; the page list is saved when the overlay closes. Tap on "+": same list in add mode, a value tap creates the page and shows it. The "Fermer" button, a page swipe or the AI button close the overlay.

**Trouble codes.** The OBD status page shows the link, RPM, battery and a "Codes défaut" card (count, lamp, stored / pending; sub line grey, pastel yellow or red). A tap opens a full-page list (GSP `list` `dtc_list`, template `drow`): code (red stored, yellow pending), kind, French description (`obd_dtc_describe`). Opening requests a fresh read. Buttons: Fermer, Relire, Effacer. Effacer arms for ~3 s with a warning (ignition on, engine off; also resets the emission readiness tests); a second tap sends the clear, the session reads the codes again after it. A swipe or the AI button closes the list.

**OBD wishes.** The shown gauge value (or the status page rows) is the focus; the other gauge values are polled in the background; the car battery is in the focus when the Mosaico is on external power.

**Header.** On external power and with a fresh car battery voltage, the battery icon is replaced by the car voltage (yellow below 12.0 V or above 14.9 V, red below 11.5 V or above 15.2 V); otherwise the Mosaico battery is shown.

## G-force page

**Target canvas**
- A 304×304 canvas (bind `trace`, image at 88,88) shows the rings, the crosshair and the trace.
- The trace covers the last 3 s, as 64 points plus the live dot.
- Older segments are drawn thinner and darker until they vanish.

**Rendering**
- Two RGB565 buffers of about 370 KB are allocated in PSRAM at creation: the background and the displayed image.
- On each refresh, only the area of the previous trace is restored and only the new trace is drawn.
- Only the union of those two areas is invalidated.
- A frame whose trace did not move by a whole pixel is skipped.

**Live dot and peaks**
- The live dot and the four peak markers are GSP containers drawn on top of the canvas.
- Peaks expire after 60 s without a new record (`app_motion`), and the 1.5 g scale returns to 1 g by itself.
- Peaks and the trace live in RAM only, so a reboot always starts clean.

**Inputs**
- AI button: reset the peaks.
- Long press on the page: recalibrate.

## Inclinometer page

- Two dials (`tilt_dial.svg`) and two silhouettes (`wagon_side.svg`, `wagon_rear.svg`, generated by the scene script). GSP rotates them (`set_rotation`, degrees clockwise, bounded to +/-60) and tints them white / pastel yellow / red by alert level. No orange anywhere (user preference).
- Values: pitch in degrees and slope in %, roll in degrees with the lower side (G / D); trip maximums in green.
- AI button: reset the maximums. Long press: zero on flat ground (needs the full mounting calibration).
- "--" with "arrêtez-vous un instant" until the filter has converged during a stop.

## Chrono page

- AI button: cancel a run or dismiss a result. Long press: clear the records.

## Threading and ownership

Everything runs on the GSP render task: the refresh timer, the event callback and the canvas draw callback. The canvas buffers therefore need no lock.

`app_ui_create()` borrows `ui` and copies the sources. The controller claims the application event callback and the `trace` canvas.

## Errors

**Creation**
- `app_ui_create` returns `ESP_GSP_ERR_INVALID_ARG` or `ESP_GSP_ERR_NO_MEM`, or passes on the GSP error.
- Partial initialisation is rolled back: canvas stopped, buffers freed.

**Runtime**
- GSP setter errors are recorded in `app_ui_stats_t.last_error` and retried on the next change.
- Values are cached, so only changed values are pushed and the GSP queue stays short.

**Destruction**
- `app_ui_destroy` is meant for the host, after the poll loop has exited.
- On the device the controller lives until reboot.

## Usage

```c
app_ui_sources_t sources;
app_sensors_ui_sources(sensors, &sources);
app_ui_handle_t ui_ctrl;
ESP_ERROR_CHECK(app_ui_create(gsp, &sources, &ui_ctrl));
```

## Simulator and tests

```powershell
powershell -File tools/sim.ps1              # interactive browser preview
powershell -File tools/sim.ps1 -Headless 30 # bounded smoke run
powershell -File tools/run_host_tests.ps1   # all host unit tests
```

## Known GSP 1.5.1 constraints

- **Battery fill:** the simulator rejects a colour bind combined with a dynamic width on the same object. The fill therefore keeps a fixed width, and a sliding black mask reveals the level.
- **Canvas bind id:** canvas APIs need the raw bind id, so `app_ui.c` defines `GSP_BUNDLE_ENABLE_RAW_IDS` before including `bundle_gsp.h` (`ui_scene_keys.h` also enables it for action ids).
- **Writable visibility:** only objects authored `"hidden": true` (or with a visible bind) get a writable `visible` property; `"hidden": false` is dropped. The scene script starts every object app_ui shows by key hidden.
- **Arc zones:** `start_angle` must be declared bounded to be set at runtime.
- **Simulator batch:** the 1.5.1 sim bridge lacks `esp_gsp_component_set_properties`; `host/platform_pc.c` applies the entries one by one. The sim backend is slow (one RPC per GSP call), so allow a few seconds per step.
- **List rows:** a row template has at most 8 state slots, 4 of them text (`gspc` error otherwise). `mrow` uses 3 texts with colours and 2 button-disc colours; a disc of the card colour is invisible. `drow` uses 3 texts, 2 with colours. Row colours are native RGB565 (`ui_native_color()` in `app_ui_priv.h`). Labels drawn over an empty list must come after it in the scene. A row label shortened in place keeps the old text visible around the new one (repaint limited to the new text): each list sits, transparent, over a colour-bound container (`menu_list_bg`, `dtc_list_bg`) that `ui_list_repaint()` switches between black and an invisible near-black on the tick after rows are bound, to repaint the whole list area. A list itself accepts neither `bind` nor `bg_opacity`. Fill the list only once the overlay is visible: a hidden list parks its rows. The sim bridge queues row binds, so some arrive with a recycled (stale) row and fail harmlessly; it also redraws rows slowly (about 8 RPCs per row).
- **Scripted preview:** `python tools/sim_drive.py OUT_DIR pages|menu|dtc|long` (after a build, MSVC environment) drives the UI with real pointer input and saves screenshots.
