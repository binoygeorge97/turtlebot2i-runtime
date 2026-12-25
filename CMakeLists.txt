cmake_minimum_required(VERSION 3.20)
project(turtlebot2i_runtime LANGUAGES CXX)

# ---------------------------------------------------------------------------
# Build settings
# ---------------------------------------------------------------------------
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

# ON when building on/for the robot's NUC (Celeron J3455 = Goldmont core).
option(TB_TARGET_NUC "Tune code generation for the TurtleBot's Celeron J3455" OFF)
# ON for a debug build with AddressSanitizer + UndefinedBehaviorSanitizer.
option(TB_SANITIZE "Build with ASan and UBSan" OFF)

add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion)
if(TB_TARGET_NUC)
  add_compile_options(-march=goldmont)
endif()
if(TB_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()

find_package(Threads REQUIRED)

# Every include is written relative to src/, e.g. #include "core/mailbox.hpp"
set(TB_SRC ${CMAKE_CURRENT_SOURCE_DIR}/src)

# ---------------------------------------------------------------------------
# Libraries: one per folder under src/
# ---------------------------------------------------------------------------

# core: lock-free buffers, clock, latency histogram, real-time thread setup
add_library(tb_core
  src/core/realtime.cpp)
target_include_directories(tb_core PUBLIC ${TB_SRC})
target_link_libraries(tb_core PUBLIC Threads::Threads)

# drivers/kobuki: serial port, packet parser and builder
add_library(tb_kobuki
  src/drivers/kobuki/frame_parser.cpp
  src/drivers/kobuki/packet_builder.cpp
  src/drivers/kobuki/serial_port.cpp)
target_link_libraries(tb_kobuki PUBLIC tb_core)

# control: safety supervisor, wheel speed correction, gyro heading and the
# per-tick base controller
add_library(tb_control
  src/control/safety_supervisor.cpp
  src/control/odometry.cpp
  src/control/speed_corrector.cpp
  src/control/drive_corrector.cpp
  src/control/motion_executor.cpp
  src/control/base_controller.cpp)
target_link_libraries(tb_control PUBLIC tb_kobuki)

# ---------------------------------------------------------------------------
# Programs
# ---------------------------------------------------------------------------

# The runtime itself
add_executable(turtlebot_runtime
  src/app/main.cpp
  src/app/control_loop.cpp
  src/app/keyboard_teleop.cpp)
target_link_libraries(turtlebot_runtime PRIVATE tb_control)

# A simulated Kobuki on a pseudo terminal, for running without the robot
add_executable(fake_kobuki tools/fake_kobuki.cpp)
target_link_libraries(fake_kobuki PRIVATE tb_kobuki)

# Listen-only check of the real base: opens the port read-only, sends nothing
add_executable(kobuki_monitor tools/kobuki_monitor.cpp)
target_link_libraries(kobuki_monitor PRIVATE tb_kobuki)

# First motion test: one short, slow, capped wheel run with the robot propped up
add_executable(kobuki_wheel_test tools/kobuki_wheel_test.cpp)
target_link_libraries(kobuki_wheel_test PRIVATE tb_control)

# The long-running drive program: keeps the base's connection open and
# carries out short moves on request, with heading hold and accurate turns
add_executable(kobuki_drive tools/kobuki_drive.cpp)
target_link_libraries(kobuki_drive PRIVATE tb_control)

# Sends one request to kobuki_drive and prints the answer. Links nothing
# that can talk to the robot.
add_executable(kobuki_drive_cmd tools/kobuki_drive_cmd.cpp)

# Replays recorded depth frames through the obstacle watcher's decision.
add_executable(watcher_replay tools/watcher_replay.cpp)
target_include_directories(watcher_replay PRIVATE src)

# ---------------------------------------------------------------------------
# Tests:  ctest --output-on-failure   (or run ./unit_tests directly)
# ---------------------------------------------------------------------------
enable_testing()
add_executable(unit_tests
  tests/run_tests.cpp
  tests/test_core.cpp
  tests/test_kobuki.cpp
  tests/test_control.cpp
  tests/test_drive.cpp
  tests/test_motion.cpp
  tests/test_clearance.cpp)
target_link_libraries(unit_tests PRIVATE tb_control)
add_test(NAME unit_tests COMMAND unit_tests)
