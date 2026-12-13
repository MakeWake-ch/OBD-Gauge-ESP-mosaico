cmake_minimum_required(VERSION 3.20)
project(gauge_backend LANGUAGES C)

if(NOT ESP_GSP_COMPONENT_DIR AND DEFINED ENV{ESP_GSP_COMPONENT_DIR})
    set(ESP_GSP_COMPONENT_DIR "$ENV{ESP_GSP_COMPONENT_DIR}")
endif()
if(NOT ESP_GSP_COMPONENT_DIR)
    foreach(candidate IN ITEMS
            "${CMAKE_CURRENT_LIST_DIR}/../../../managed_components/espressif__esp-gsp")
        get_filename_component(candidate "${candidate}" ABSOLUTE)
        if(EXISTS "${candidate}/tools/sim_bridge/CMakeLists.txt")
            set(ESP_GSP_COMPONENT_DIR "${candidate}")
            break()
        endif()
    endforeach()
endif()
if(NOT EXISTS "${ESP_GSP_COMPONENT_DIR}/tools/sim_bridge/CMakeLists.txt")
    message(FATAL_ERROR
        "Install espressif/esp-gsp first, or set ESP_GSP_COMPONENT_DIR")
endif()

set(MOTION_DIR "${CMAKE_CURRENT_LIST_DIR}/../../app_motion")
set(OBD_DIR "${CMAKE_CURRENT_LIST_DIR}/../../app_obd")
add_subdirectory("${ESP_GSP_COMPONENT_DIR}/tools/sim_bridge" sim_bridge)
gsp_add_backend(gauge_backend
    SOURCES ../app_ui.c ../app_ui_tilt.c ../app_ui_chrono.c ../ui_format.c ../ui_trace.c ../ui_rose.c ../app_ui_obd.c
        ../app_ui_gauge.c ../app_ui_menu.c ../app_ui_dtc.c ../ui_gauge.c
        platform_pc.c
        ${MOTION_DIR}/motion_frame.c ${MOTION_DIR}/motion_gforce.c ${MOTION_DIR}/motion_pipeline.c
        ${MOTION_DIR}/motion_compass.c ${MOTION_DIR}/motion_chrono.c ${MOTION_DIR}/motion_tilt.c
        ${OBD_DIR}/obd_elm.c ${OBD_DIR}/obd_pid.c ${OBD_DIR}/obd_sched.c
        ${OBD_DIR}/obd_dtc.c ${OBD_DIR}/obd_dtc_table.c
    INCLUDE_DIRECTORIES ../include .. ${MOTION_DIR}/include ${OBD_DIR}/include
    SCENES ../ui/main.json)
