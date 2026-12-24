# ESP-IDF implementations of the core's hardware interfaces
# (MCPWM servo output and capture, GPIO, UART, I2C, SPI, esp_timer, NVS, the OTA app slot), the
# Wi-Fi access point, and the FreeRTOS tasks that run the runtime's loops and read the IMU.
idf_component_register(SRCS src/arducam_ov2640.cpp
                            src/esp_firmware_target.cpp
                            src/esp_log_source.cpp
                            src/gpio_digital_input.cpp
                            src/i2c_bus.cpp
                            src/imu_reader.cpp
                            src/mcpwm_pulse_capture.cpp
                            src/mcpwm_pwm_output.cpp
                            src/mpu6050.cpp
                            src/nvs_settings_store.cpp
                            src/qmc5883p.cpp
                            src/runtime.cpp
                            src/uart_byte_stream.cpp
                            src/wifi_ap.cpp
                       INCLUDE_DIRS include
                       REQUIRES core
                                runtime
                                esp_driver_gpio
                                esp_driver_spi
                                esp_driver_i2c
                                esp_driver_mcpwm
                                esp_wifi
                                esp_netif
                                app_update
                                esp_partition
                       PRIV_REQUIRES nvs_flash
                                     esp_driver_uart
                                     esp_event
                                     esp_timer
                                     log
                                     freertos)
