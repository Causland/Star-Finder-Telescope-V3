# Unit tests for components/core, run on the host with GoogleTest.
include(FetchContent)
FetchContent_Declare(
  googletest
  URL https://github.com/google/googletest/releases/download/v1.18.0/googletest-1.18.0.tar.gz
  URL_HASH SHA256=6e3191c1455468b3fc35a417fb565c1c5071aee1b7e7f85e30cf48a98d37d8b5
  DOWNLOAD_EXTRACT_TIMESTAMP ON)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

add_executable(core_tests
  axis_map_test.cpp
  axis_test.cpp
  command_dispatcher_test.cpp
  camera_runner_test.cpp
  camera_service_test.cpp
  capture_server_test.cpp
  command_server_test.cpp
  fake_camera_sensor_test.cpp
  config_store_test.cpp
  config_test.cpp
  control_loop_test.cpp
  control_runner_test.cpp
  core_test.cpp
  default_config_test.cpp
  event_logger_test.cpp
  fake_digital_input_test.cpp
  fake_pulse_capture_test.cpp
  fake_pwm_output_test.cpp
  focus_control_test.cpp
  framing_test.cpp
  gps_test.cpp
  imu_test.cpp
  link_monitor_test.cpp
  live_view_chunker_test.cpp
  esp_log_line_test.cpp
  log_forwarder_test.cpp
  log_publisher_test.cpp
  ota_server_test.cpp
  ota_service_test.cpp
  ota_session_test.cpp
  manual_control_test.cpp
  network_loop_test.cpp
  nmea_test.cpp
  output_map_test.cpp
  pid_controller_test.cpp
  proto_test.cpp
  safety_supervisor_test.cpp
  shaft_unwrapper_test.cpp
  shaper_test.cpp
  telemetry_publisher_test.cpp
  telemetry_test.cpp
  trajectory_executor_test.cpp)
target_include_directories(core_tests PRIVATE .)
target_link_libraries(core_tests PRIVATE core runtime GTest::gmock_main)
target_compile_options(core_tests PRIVATE -Wall -Wextra -Werror)

include(GoogleTest)
gtest_discover_tests(core_tests)
