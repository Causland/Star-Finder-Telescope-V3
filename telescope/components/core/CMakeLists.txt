# Portable application core: all firmware logic plus the hardware interfaces it depends on.
# Must not include ESP-IDF headers (docs/architecture/02-telescope-firmware.md); the host build
# enforces this, since ESP-IDF headers are not on its include path.
#
# Built two ways:
#   - by ESP-IDF (idf.py) as a regular component;
#   - by the host project (host/CMakeLists.txt) as a plain static library.
set(core_include_dirs include)
set(core_srcs
  src/axis/axis.cpp
  src/camera/camera_service.cpp
  src/camera/live_view_chunker.cpp
  src/axis/output_map.cpp
  src/axis/pid_controller.cpp
  src/axis/shaft_unwrapper.cpp
  src/config/config.cpp
  src/config/config_store.cpp
  src/control/control_loop.cpp
  src/dispatch/command_dispatcher.cpp
  src/gps/gps.cpp
  src/gps/nmea.cpp
  src/imu/axis_map.cpp
  src/imu/imu.cpp
  src/link/framing.cpp
  src/link/link_monitor.cpp
  src/link/message_encoder.cpp
  src/log/event_logger.cpp
  src/log/log_capture.cpp
  src/log/log_forwarder.cpp
  src/ota/ota_session.cpp
  src/setpoint/focus_control.cpp
  src/setpoint/manual_control.cpp
  src/setpoint/shaper.cpp
  src/supervisor/safety_supervisor.cpp
  src/telemetry/telemetry.cpp
  src/trajectory/trajectory_executor.cpp)

if(ESP_PLATFORM)
  idf_component_register(SRCS ${core_srcs} INCLUDE_DIRS ${core_include_dirs} REQUIRES proto)
else()
  add_library(core STATIC ${core_srcs})
  target_include_directories(core PUBLIC ${core_include_dirs})
  target_compile_features(core PUBLIC cxx_std_26)
  target_compile_options(core PRIVATE -Wall -Wextra -Werror)
  target_link_libraries(core PUBLIC proto)
endif()
