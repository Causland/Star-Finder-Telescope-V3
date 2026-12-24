# Unit tests for platform_sim, run with GoogleTest (fetched by host/test).
add_executable(sim_tests
  bounded_queue_test.cpp
  closed_loop_test.cpp
  file_firmware_target_test.cpp
  file_settings_store_test.cpp
  gps_stream_test.cpp
  imu_test.cpp
  key_value_file_test.cpp
  log_ring_test.cpp
  mount_test.cpp
  reboot_args_test.cpp
  scenario_runner_test.cpp
  scenario_test.cpp
  sha256_test.cpp
  sim_camera_test.cpp
  sim_command_test.cpp
  truth_publisher_test.cpp)
target_link_libraries(sim_tests PRIVATE platform_sim GTest::gmock_main)
target_compile_options(sim_tests PRIVATE -Wall -Wextra -Werror)

include(GoogleTest)
gtest_discover_tests(sim_tests)
