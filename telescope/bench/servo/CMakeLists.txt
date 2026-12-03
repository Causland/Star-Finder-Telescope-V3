# Servo bench: a standalone ESP-IDF app that drives one Feedback 360 through the real
# platform_esp32 drivers and core::Axis, for checks before the telescope is assembled.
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
project(servo_bench)
