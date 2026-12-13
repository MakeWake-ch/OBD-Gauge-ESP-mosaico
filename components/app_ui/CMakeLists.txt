idf_component_register(SRCS "app_ui.c" "app_ui_tilt.c" "app_ui_chrono.c" "ui_format.c" "ui_trace.c" "ui_rose.c"
    "app_ui_obd.c" "app_ui_gauge.c" "app_ui_menu.c" "app_ui_dtc.c" "ui_gauge.c"
    INCLUDE_DIRS "include"
    REQUIRES esp-gsp app_motion app_obd)
include("${MOSAICO_UTILS_ROOT}/mosaico-tools/cmake/gsp_bundle.cmake")
mosaico_gsp_add_ui_bundle(${COMPONENT_LIB} "ui/main.json")
