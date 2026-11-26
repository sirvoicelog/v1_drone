idf_component_register(
    SRCS "telem.cpp"
    INCLUDE_DIRS "include"
    REQUIRES protocol send_queue
    PRIV_REQUIRES config comms sensors esp_timer freertos
)
