idf_component_register(SRCS main.cpp
                       PRIV_REQUIRES
                         # ESP-IDF
                         console
                         esp_driver_mcpwm
                         esp_timer
                         log
                         # Project
                         core
                         platform_esp32)
