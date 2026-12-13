# Portable OBD logic (ELM327 parser, PID formulas, view types): no ESP-IDF
# dependency, shared by the device, the simulator backend and host tests.
idf_component_register(SRCS "obd_elm.c" "obd_pid.c" "obd_sched.c" "obd_dtc.c" "obd_dtc_table.c"
    INCLUDE_DIRS "include")
