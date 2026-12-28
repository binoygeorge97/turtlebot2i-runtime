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
  src/control/manual_drive.cpp
  src/control/path_follower.cpp
  src/control/path_mpc.cpp
  src/control/path_policy.cpp
  src/control/base_controller.cpp)
target_link_libraries(tb_control PUBLIC tb_kobuki)

# telemetry: shared-memory topics other processes can read, and what the
# viewer bridge needs to serve them (JPEG encoder, web server)
add_library(tb_telemetry
  src/telemetry/jpeg_encoder.cpp
  src/telemetry/web_server.cpp)
target_link_libraries(tb_telemetry PUBLIC tb_control rt)

# mapping: depth image -> scan -> occupancy grid (the global map)
add_library(tb_mapping
  src/mapping/depth_scan.cpp
  src/mapping/occupancy_grid.cpp)
target_link_libraries(tb_mapping PUBLIC tb_core)

# recording: writes a drive to disk for training (see docs/recording.md)
add_library(tb_recording
  src/recording/recording_writer.cpp)
target_link_libraries(tb_recording PUBLIC tb_telemetry)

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
target_link_libraries(kobuki_drive PRIVATE tb_control rt)   # rt: shared memory for telemetry

# Sends one request to kobuki_drive and prints the answer. Links nothing
# that can talk to the robot.
add_executable(kobuki_drive_cmd tools/kobuki_drive_cmd.cpp)

# The robot's side of the live viewer: reads the shared-memory topics, builds
# the map and serves viewer/ to a browser. See docs/viewer.md
add_executable(viewer_bridge tools/viewer_bridge.cpp)
target_link_libraries(viewer_bridge PRIVATE tb_telemetry tb_mapping)

# Saves camera frames, depth, wheel data and speed commands from the
# shared-memory topics to disk, for training. See docs/recording.md
add_executable(drive_recorder tools/drive_recorder.cpp)
target_link_libraries(drive_recorder PRIVATE tb_recording)

# Keyboard driving: passes what a web page on the laptop asks for on to
# kobuki_drive, which decides. Cannot move the robot by itself. See docs/teleop.md
add_executable(teleop_server tools/teleop_server.cpp)
target_link_libraries(teleop_server PRIVATE tb_telemetry)

# A pretend robot and camera publishing the same topics, for trying the viewer
add_executable(telemetry_sim tools/telemetry_sim.cpp)
target_link_libraries(telemetry_sim PRIVATE tb_telemetry)

# Asks LQR or MPC what they would do, at random places and along simulated
# drives, for training a network that steers in their place. No port: it
# cannot talk to the robot. See python/train_path_policy.py
add_executable(path_policy_data tools/path_policy_data.cpp)
target_link_libraries(path_policy_data PRIVATE tb_control)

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
  tests/test_manual.cpp
  tests/test_path.cpp
  tests/test_mpc.cpp
  tests/test_policy.cpp
  tests/test_teleop.cpp
  tests/test_clearance.cpp
  tests/test_telemetry.cpp
  tests/test_mapping.cpp
  tests/test_shm_history.cpp
  tests/test_recording.cpp)
target_link_libraries(unit_tests PRIVATE tb_control tb_telemetry tb_mapping tb_recording)
# The trained networks the tests load (tests/test_policy.cpp)
target_compile_definitions(unit_tests PRIVATE TB_MODELS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/models")
add_test(NAME unit_tests COMMAND unit_tests)
