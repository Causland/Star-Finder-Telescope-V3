# Host (Linux) build: the portable core plus host-only code, with no ESP-IDF involved.
#   cmake -S host -B build/host -G Ninja && cmake --build build/host && ctest --test-dir build/host
#
# Contents:
#   test/  unit tests for components/core (GoogleTest)
#   sim/   platform_sim + telescope-sim executable (added with the simulator)
cmake_minimum_required(VERSION 3.25)
project(telescope_host LANGUAGES C CXX)

# Same language standard as the ESP-IDF build: C++26 with GNU extensions (-std=gnu++26).
set(CMAKE_CXX_STANDARD 26)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Match the ESP-IDF defaults (CONFIG_COMPILER_CXX_EXCEPTIONS and CONFIG_COMPILER_CXX_RTTI off),
# so code that passes host tests also compiles for the ESP32. Applies to GoogleTest too, which
# detects both and builds without them. C++ only: the nanopb runtime and generated code are C.
add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions> $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>)

add_subdirectory(../components/proto proto)
add_subdirectory(../components/core core)
add_subdirectory(../components/runtime runtime)

enable_testing()
add_subdirectory(test)
