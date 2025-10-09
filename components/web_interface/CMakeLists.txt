idf_component_register(
    SRCS "web_interface.c"
    INCLUDE_DIRS "."
    REQUIRES esp_http_server esp_wifi esp_netif nvs_flash esp_system esp_hw_support kinematics
)