# The host simulator: the firmware core and runtime on simulated hardware.
#
#   platform_sim   simulated hardware, the settings file, and the threaded runtime
#   telescope-sim  the composition root (src/main.cpp)
#   sim_checks     end-to-end checks of telescope-sim (tools/sim_checks.py), when Python can run them
#
# See docs/architecture/06-testing-and-simulation.md.
find_package(Threads REQUIRED)

add_library(platform_sim STATIC
  src/clock.cpp
  src/file_firmware_target.cpp
  src/file_settings_store.cpp
  src/gps_stream.cpp
  src/hardware.cpp
  src/imu.cpp
  src/key_value_file.cpp
  src/log_ring.cpp
  src/mount.cpp
  src/reboot_args.cpp
  src/runtime.cpp
  src/scenario.cpp
  src/scenario_runner.cpp
  src/sha256.cpp
  src/sim_camera.cpp
  src/sim_command.cpp
  src/truth_publisher.cpp)
target_include_directories(platform_sim PUBLIC include)
# Vendored single-header libraries: SYSTEM, so neither warnings nor clang-tidy apply to them.
target_include_directories(platform_sim SYSTEM PRIVATE third_party)
target_compile_options(platform_sim PRIVATE -Wall -Wextra -Werror)
target_link_libraries(platform_sim PUBLIC core runtime Threads::Threads)

add_executable(telescope-sim src/main.cpp)
target_compile_options(telescope-sim PRIVATE -Wall -Wextra -Werror)
target_link_libraries(telescope-sim PRIVATE platform_sim)

add_subdirectory(test)

# End-to-end checks: tools/sim_checks.py drives telescope-sim over its sockets. They need Python 3
# with protobuf, and protoc or grpc_tools to compile proto/ (as tools/link_client.py does).
find_package(Python3 COMPONENTS Interpreter)
set(SIM_CHECKS_PROBE [=[
import importlib.util, shutil, sys
import google.protobuf
sys.exit(0 if shutil.which("protoc") or importlib.util.find_spec("grpc_tools") else 1)
]=])
if(Python3_Interpreter_FOUND)
  execute_process(COMMAND ${Python3_EXECUTABLE} -c "${SIM_CHECKS_PROBE}"
                  RESULT_VARIABLE SIM_CHECKS_PROBE_RESULT OUTPUT_QUIET ERROR_QUIET)
endif()
if(Python3_Interpreter_FOUND AND SIM_CHECKS_PROBE_RESULT EQUAL 0)
  set(SIM_CHECKS_SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/sim_checks.py)
  add_test(NAME sim_checks
           COMMAND ${Python3_EXECUTABLE} ${SIM_CHECKS_SCRIPT} --sim $<TARGET_FILE:telescope-sim>)
  # Run them with the Python path they were configured with.
  set_tests_properties(sim_checks PROPERTIES TIMEOUT 300
                       ENVIRONMENT "PYTHONPATH=$ENV{PYTHONPATH}")
else()
  message(STATUS "sim_checks skipped: needs Python 3 with google.protobuf, and protoc or "
                 "grpc_tools")
endif()
