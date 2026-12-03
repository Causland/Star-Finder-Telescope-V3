# Control-loop bench: a standalone ESP-IDF app that runs core::ControlLoop on the ESP32 with
# the azimuth axis on a real Feedback 360 and elevation and focus on virtual servos.
# Not part of the firmware image. See README.md.
#   idf.py -B build build flash monitor   (from this directory)
cmake_minimum_required(VERSION 3.22)

# Reuse the firmware's components and the shared bench code (../common); keep the
# generated sdkconfig out of the source tree.
set(EXTRA_COMPONENT_DIRS ../../components ../common)
set(SDKCONFIG ${CMAKE_BINARY_DIR}/sdkconfig)
# Build only what the bench needs.
set(COMPONENTS main)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(control_bench)
