# ESP32 composition root: constructs platform drivers, hands them to the core, starts execution.
idf_component_register(SRCS main.cpp
                       PRIV_REQUIRES
                         # ESP-IDF
                         esp_app_format
                         esp_driver_mcpwm
                         esp_driver_spi
                         esp_timer
                         log
                         # Project
                         core
                         platform_esp32
                         runtime)
