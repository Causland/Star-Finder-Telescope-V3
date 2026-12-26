# Portable runtime: task loops and the socket shell. Uses only POSIX/BSD socket calls, which
# lwIP also provides, so it builds on the host (Linux) and under ESP-IDF.
#
# Built two ways:
#   - by ESP-IDF (idf.py) as a regular component;
#   - by the host project (host/CMakeLists.txt) as a plain static library.
set(runtime_include_dirs include)
set(runtime_srcs
  src/camera_runner.cpp
  src/capture_server.cpp
  src/command_server.cpp
  src/log_publisher.cpp
  src/ota_server.cpp
  src/ota_service.cpp
  src/control_runner.cpp
  src/network_loop.cpp
  src/task_loops.cpp
  src/tcp_socket.cpp
  src/telemetry_publisher.cpp
  src/udp_sender.cpp)

if(ESP_PLATFORM)
  idf_component_register(SRCS ${runtime_srcs} INCLUDE_DIRS ${runtime_include_dirs} REQUIRES core lwip)
else()
  add_library(runtime STATIC ${runtime_srcs})
  target_include_directories(runtime PUBLIC ${runtime_include_dirs})
  target_compile_features(runtime PUBLIC cxx_std_26)
  target_compile_options(runtime PRIVATE -Wall -Wextra -Werror)
  target_link_libraries(runtime PUBLIC core)
endif()
