idf_component_register(
    SRCS "motors.cpp"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES config esp_driver_ledc esp_driver_gpio esp_timer
)
