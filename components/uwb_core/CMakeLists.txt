idf_component_register(
    SRCS "uwb_core.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES web_interface kinematics
    REQUIRES freertos esp_system libdeca decadriver
)