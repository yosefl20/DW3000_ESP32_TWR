idf_component_register(
    SRCS
        "makerfab_DW3000.c"
    INCLUDE_DIRS
        "."
    # main depends on libdeca (which depends on decadriver) and the web UI
    REQUIRES
        libdeca
        web_interface
        

    PRIV_REQUIRES
        nvs_flash
        esp_wifi
        esp_netif
        esp_event
        esp_http_server
        uwb_core
        kinematics
)