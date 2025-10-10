idf_component_register(
    SRCS "kinematics.c"
    INCLUDE_DIRS "."
    REQUIRES freertos web_interface libdeca   # uses configTICK_RATE_HZ, g_cfg, and twr_report_t
)
