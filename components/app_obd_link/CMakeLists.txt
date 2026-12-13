# Device-only OBD link: NimBLE transport + ELM327 session task.
idf_component_register(SRCS "obd_link.c" "obd_ble.c"
    INCLUDE_DIRS "include"
    REQUIRES app_obd
    PRIV_REQUIRES bt esp_timer log)
