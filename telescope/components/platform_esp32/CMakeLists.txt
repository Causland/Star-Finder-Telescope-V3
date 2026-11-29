# ESP-IDF implementations of the core's hardware interfaces
# (MCPWM servo output and capture, GPIO, UART, I2C, SPI, esp_timer, NVS).
idf_component_register(SRCS src/mcpwm_pulse_capture.cpp
                            src/mcpwm_pwm_output.cpp
                       INCLUDE_DIRS include
                       REQUIRES core
                                esp_driver_mcpwm
                       PRIV_REQUIRES esp_timer
                                     log)
