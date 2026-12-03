idf_component_register(SRCS main.cpp
                       PRIV_REQUIRES
                         # ESP-IDF
                         esp_driver_mcpwm
                         freertos
                         # Project
                         common
                         core
                         platform_esp32)
