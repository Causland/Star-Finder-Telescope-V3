# ESP-IDF project: builds the ESP32 firmware image with `idf.py build`.
# The host build (simulator and unit tests) is a separate plain-CMake project in host/.
# Build output goes to build/esp32 (set by the "default" preset in CMakePresets.json).
#
# The following lines of boilerplate have to be in this exact order for ESP-IDF.
cmake_minimum_required(VERSION 3.22)

# Wi-Fi credentials live in the gitignored sdkconfig.local (see README.md). It is added only
# when present, so a build without it reaches the password check in wifi_ap.cpp.
set(SDKCONFIG_DEFAULTS "sdkconfig.defaults")
if(EXISTS ${CMAKE_CURRENT_LIST_DIR}/sdkconfig.local)
  set(SDKCONFIG_DEFAULTS "sdkconfig.defaults;sdkconfig.local")
endif()

# save-defconfig copies every non-default option, including sdkconfig.local's Wi-Fi password,
# into sdkconfig.defaults. Refuse to configure if that has happened.
file(STRINGS ${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults wifi_lines REGEX "^CONFIG_TELESCOPE_WIFI_")
if(wifi_lines)
  message(FATAL_ERROR "sdkconfig.defaults contains Wi-Fi settings, probably from "
          "`idf.py save-defconfig`, which copies sdkconfig.local's credentials. Delete every "
          "CONFIG_TELESCOPE_WIFI_ line from sdkconfig.defaults so the password is never committed.")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Build only main and the components it requires (directly or transitively).
idf_build_set_property(MINIMAL_BUILD ON)
project(telescope)

# ESP-IDF writes compile_commands.json for the Xtensa GCC toolchain, which clang-based tools
# (clangd, clang-tidy) cannot parse. Keep a converted copy in build/esp32/clangd/ up to date.
idf_build_get_property(python PYTHON)
set(clang_compile_db ${CMAKE_BINARY_DIR}/clangd/compile_commands.json)
add_custom_command(
  OUTPUT ${clang_compile_db}
  COMMAND ${python} ${CMAKE_SOURCE_DIR}/tools/clang_compile_db.py
          ${CMAKE_BINARY_DIR}/compile_commands.json ${clang_compile_db}
  DEPENDS ${CMAKE_BINARY_DIR}/compile_commands.json ${CMAKE_SOURCE_DIR}/tools/clang_compile_db.py
  COMMENT "Converting compile_commands.json for clang tools")
add_custom_target(clang_compile_db ALL DEPENDS ${clang_compile_db})
