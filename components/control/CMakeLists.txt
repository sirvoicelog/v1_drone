idf_component_register(
    SRCS "command_task.cpp"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES protocol comms motors telem config freertos esp_timer
)
