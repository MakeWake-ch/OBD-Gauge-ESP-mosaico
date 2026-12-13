idf_component_register(SRCS "app_gauge_store.c"
    INCLUDE_DIRS "include"
    REQUIRES app_ui
    PRIV_REQUIRES nvs_flash log)
