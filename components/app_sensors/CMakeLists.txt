idf_component_register(SRCS "app_sensors.c"
    INCLUDE_DIRS "include"
    REQUIRES app_ui
    PRIV_REQUIRES app_motion esp-mosaico-bsp esp_driver_gpio esp_timer nvs_flash log)
