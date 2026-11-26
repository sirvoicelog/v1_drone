idf_component_register(
    INCLUDE_DIRS "include"
    REQUIRES freertos esp_driver_gpio esp_driver_i2c esp_driver_uart esp_driver_ledc
)