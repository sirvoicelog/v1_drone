idf_component_register(
    SRCS "comms.cpp"
    INCLUDE_DIRS "include"
    REQUIRES protocol send_queue freertos
    PRIV_REQUIRES config esp_wifi esp_netif esp_event nvs_flash esp_timer
)
