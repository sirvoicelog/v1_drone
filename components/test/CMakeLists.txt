idf_component_register(SRCS "test.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES freertos
                       PRIV_REQUIRES config comms motors sensors telem protocol esp_timer)