idf_component_register(SRCS main.cpp
                       PRIV_REQUIRES
                         # ESP-IDF
                         esp_app_format
                         esp_driver_mcpwm
                         # Project
                         common
                         core
                         platform_esp32
                         runtime)
