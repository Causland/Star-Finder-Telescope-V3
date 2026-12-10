# ESP-IDF implementations of the core's hardware interfaces
# (MCPWM servo output and capture, GPIO, UART, I2C, SPI, esp_timer, NVS), the Wi-Fi access
# point, and the FreeRTOS tasks that run the runtime's loops.
idf_component_register(SRCS src/gpio_digital_input.cpp
                            src/mcpwm_pulse_capture.cpp
                            src/mcpwm_pwm_output.cpp
                            src/qmc5883p.cpp
                            src/runtime.cpp
                            src/wifi_ap.cpp
                       INCLUDE_DIRS include
                       REQUIRES core
                                runtime
                                esp_driver_gpio
                                esp_driver_i2c
                                esp_driver_mcpwm
                                esp_wifi
                                esp_netif
                       PRIV_REQUIRES nvs_flash
                                     esp_event
                                     esp_timer
                                     log
                                     freertos)
