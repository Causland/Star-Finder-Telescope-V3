# Control-loop bench: a standalone ESP-IDF app that runs core::ControlLoop on the ESP32 with
# the azimuth axis on a real Feedback 360 and elevation and focus on virtual servos.
# Not part of the firmware image. See README.md.
#   idf.py -B build build flash monitor   (from this directory)
cmake_minimum_required(VERSION 3.22)

# Reuse the firmware's components and the shared bench code (../common); keep the
# generated sdkconfig out of the source tree.
set(EXTRA_COMPONENT_DIRS ../../components ../common)
set(SDKCONFIG ${CMAKE_BINARY_DIR}/sdkconfig)
# platform_esp32 needs the firmware's Wi-Fi credentials (../../sdkconfig.local, see
# ../../README.md); added only when present, so a build without it fails with the reason.
set(SDKCONFIG_DEFAULTS "sdkconfig.defaults")
if(EXISTS ${CMAKE_CURRENT_LIST_DIR}/../../sdkconfig.local)
  set(SDKCONFIG_DEFAULTS "sdkconfig.defaults;../../sdkconfig.local")
endif()
# Build only what the bench needs.
set(COMPONENTS main)

# save-defconfig copies every non-default option, including sdkconfig.local's Wi-Fi password,
# into sdkconfig.defaults. Refuse to configure if that has happened.
file(STRINGS ${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults wifi_lines REGEX "^CONFIG_TELESCOPE_WIFI_")
if(wifi_lines)
  message(FATAL_ERROR "sdkconfig.defaults contains Wi-Fi settings, probably from "
          "`idf.py save-defconfig`, which copies sdkconfig.local's credentials. Delete every "
          "CONFIG_TELESCOPE_WIFI_ line from sdkconfig.defaults so the password is never committed.")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(control_bench)
