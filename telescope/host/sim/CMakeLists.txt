# The host simulator: the firmware core and runtime on simulated hardware.
#
#   platform_sim   simulated hardware, the settings file, and the threaded runtime
#   telescope-sim  the composition root (src/main.cpp)
#
# See docs/architecture/06-testing-and-simulation.md.
find_package(Threads REQUIRED)

add_library(platform_sim STATIC
  src/clock.cpp
  src/file_settings_store.cpp
  src/gps_stream.cpp
  src/hardware.cpp
  src/imu.cpp
  src/key_value_file.cpp
  src/mount.cpp
  src/runtime.cpp)
target_include_directories(platform_sim PUBLIC include)
target_compile_options(platform_sim PRIVATE -Wall -Wextra -Werror)
target_link_libraries(platform_sim PUBLIC core runtime Threads::Threads)

add_executable(telescope-sim src/main.cpp)
target_compile_options(telescope-sim PRIVATE -Wall -Wextra -Werror)
target_link_libraries(telescope-sim PRIVATE platform_sim)

add_subdirectory(test)
