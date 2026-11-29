# Portable application core: all firmware logic plus the hardware interfaces it depends on.
# Must not include ESP-IDF headers (docs/architecture/02-telescope-firmware.md); the host build
# enforces this, since ESP-IDF headers are not on its include path.
#
# Built two ways:
#   - by ESP-IDF (idf.py) as a regular component;
#   - by the host project (host/CMakeLists.txt) as a plain static library.
set(core_include_dirs include)

if(ESP_PLATFORM)
  idf_component_register(INCLUDE_DIRS ${core_include_dirs} REQUIRES proto)
else()
  add_library(core INTERFACE)
  target_include_directories(core INTERFACE ${core_include_dirs})
  target_compile_features(core INTERFACE cxx_std_26)
  target_link_libraries(core INTERFACE proto)
endif()
