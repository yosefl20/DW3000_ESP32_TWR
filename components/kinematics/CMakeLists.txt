idf_component_register(
    SRCS "kinematics.c"
    INCLUDE_DIRS "."
    REQUIRES freertos web_interface   # uses configTICK_RATE_HZ and g_cfg from web_interface.h
)