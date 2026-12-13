cmake_minimum_required(VERSION 3.16)
project(app_obd_tests LANGUAGES C)

# Host-only unit tests; never part of the ESP-IDF build.
add_executable(test_obd test_obd.c ../obd_elm.c ../obd_pid.c ../obd_sched.c ../obd_dtc.c ../obd_dtc_table.c)
target_include_directories(test_obd PRIVATE ../include)
set_property(TARGET test_obd PROPERTY C_STANDARD 11)
if(MSVC)
    target_compile_options(test_obd PRIVATE /W4 /WX /utf-8 /D_CRT_SECURE_NO_WARNINGS)
else()
    target_compile_options(test_obd PRIVATE -Wall -Wextra -Werror -Wshadow)
    target_link_libraries(test_obd PRIVATE m)
endif()

enable_testing()
add_test(NAME test_obd COMMAND test_obd)
