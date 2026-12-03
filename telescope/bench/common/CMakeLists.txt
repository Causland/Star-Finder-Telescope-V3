# Code shared by the bench apps: the bench servo's wiring, configuration, and drivers, the
# serial console, and the CSV printer.
idf_component_register(SRCS src/bench.cpp
                            src/console.cpp
                            src/csv_printer.cpp
                       INCLUDE_DIRS include
                       REQUIRES console
                                core
                                freertos
                                platform_esp32
                       PRIV_REQUIRES esp_driver_mcpwm
                                     esp_timer)
