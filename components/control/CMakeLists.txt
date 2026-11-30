idf_component_register(
    SRCS "command_task.cpp"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES protocol comms motors telem config freertos test esp_timer
)
