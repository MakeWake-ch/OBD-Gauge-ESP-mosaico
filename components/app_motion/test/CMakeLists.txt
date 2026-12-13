cmake_minimum_required(VERSION 3.16)
project(app_motion_tests LANGUAGES C)

# Host-only unit tests; never part of the ESP-IDF build.
add_executable(test_motion
    test_motion.c
    ../motion_frame.c
    ../motion_gforce.c
    ../motion_pipeline.c
    ../motion_compass.c
    ../motion_chrono.c
    ../motion_tilt.c)
target_include_directories(test_motion PRIVATE ../include)
set_property(TARGET test_motion PROPERTY C_STANDARD 11)
if(MSVC)
    target_compile_options(test_motion PRIVATE /W4 /WX)
else()
    target_compile_options(test_motion PRIVATE -Wall -Wextra -Werror -Wshadow -Wdouble-promotion)
    target_link_libraries(test_motion PRIVATE m)
endif()

enable_testing()
add_test(NAME test_motion COMMAND test_motion)

add_executable(test_compass_chrono
    test_compass_chrono.c
    ../motion_frame.c
    ../motion_gforce.c
    ../motion_pipeline.c
    ../motion_compass.c
    ../motion_chrono.c
    ../motion_tilt.c)
target_include_directories(test_compass_chrono PRIVATE ../include)
set_property(TARGET test_compass_chrono PROPERTY C_STANDARD 11)
if(MSVC)
    target_compile_options(test_compass_chrono PRIVATE /W4 /WX)
else()
    target_compile_options(test_compass_chrono PRIVATE -Wall -Wextra -Werror -Wshadow -Wdouble-promotion)
    target_link_libraries(test_compass_chrono PRIVATE m)
endif()
add_test(NAME test_compass_chrono COMMAND test_compass_chrono)

add_executable(test_tilt test_tilt.c ../motion_tilt.c)
target_include_directories(test_tilt PRIVATE ../include)
set_property(TARGET test_tilt PROPERTY C_STANDARD 11)
if(MSVC)
    target_compile_options(test_tilt PRIVATE /W4 /WX)
else()
    target_compile_options(test_tilt PRIVATE -Wall -Wextra -Werror -Wshadow -Wdouble-promotion)
    target_link_libraries(test_tilt PRIVATE m)
endif()
add_test(NAME test_tilt COMMAND test_tilt)
