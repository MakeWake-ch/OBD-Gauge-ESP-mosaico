# app_gauge_store

Device persistence of the gauge settings (`app_ui_gauges_t`: page list, style
per page, red line, screen brightness) in NVS, namespace `gauge`, key `pages`,
and of the last page shown (key `last_page`, u16 page-flow index), restored
at the next start.

## Responsibilities

- Read the saved pages once at start; `load_gauges` returns that copy.
- `save_gauges` (called by app_ui on its render task when the settings overlay
  closes after a change) copies the pages and wakes a low-priority task that
  writes them. A flash write never blocks the display.
- `save_page` (called by app_ui once a page has stayed on screen ~2 s) is
  written the same way, after the pages when both are pending. The device can
  lose power at any time, so there is no save at shutdown: the page shown 2 s
  before power-off is the one restored.
- Nothing is written at boot, only after a user change.

The blob is versioned (`BLOB_VERSION` 2). A version 1 blob (before the
brightness) is migrated with the default brightness (80 %). A blob with another version or size is
ignored and app_ui falls back to its default pages (Régime and Eau, 6500 rpm).
app_ui sanitizes what it loads (unknown values, too many pages, red line out
of range), so a corrupt blob cannot break the UI.

## Dependencies

`app_ui` (types and sources), `nvs_flash`, FreeRTOS. `nvs_flash_init()` must
have run before `app_gauge_store_start()`.

## Thread safety

A mutex guards the copies; the load / save callbacks may be called from any
task. The handle lives until reboot (no stop function: the device UI never
tears down).

## Usage

```c
app_gauge_store_handle_t store;
if (app_gauge_store_start(&store) == ESP_OK) {
    app_gauge_store_ui_sources(store, &sources);
}
```

The PC simulator keeps the pages in memory instead (`app_ui/host/platform_pc.c`).
