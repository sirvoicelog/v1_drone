idf_component_register(
    SRCS "sensors.cpp"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES config esp_driver_i2c esp_driver_uart esp_driver_gpio esp_timer freertos
)
