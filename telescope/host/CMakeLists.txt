# Host (Linux) build: the portable core plus host-only code, with no ESP-IDF involved.
#   cmake -S host -B build/host -G Ninja && cmake --build build/host && ctest --test-dir build/host
#
# Contents:
#   test/  unit tests for components/core (GoogleTest)
#   sim/   platform_sim + telescope-sim executable (added with the simulator)
cmake_minimum_required(VERSION 3.25)
project(telescope_host LANGUAGES CXX)

# Same language standard as the ESP-IDF build: C++26 with GNU extensions (-std=gnu++26).
set(CMAKE_CXX_STANDARD 26)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

add_subdirectory(../components/core core)

enable_testing()
add_subdirectory(test)
