# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(hn_control_sim LANGUAGES C CXX)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(hn_device_protocol REQUIRED)
add_compile_options(-Wall -Wextra -Wpedantic -Werror)
if(HN_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer -fno-pie)
  add_link_options(-fsanitize=address,undefined -no-pie)
endif()

add_library(go STATIC "${GO_DIR}/src/go_m8010.c")
target_include_directories(go PUBLIC "${GO_DIR}/include")
set(CONTROL_SOURCES ../src/hn_control.c ../src/hn_motor.c ../src/hn_sim_guard.c ../src/hn_stop_monitor.c
                    ../src/hn_serial.c ../src/hn_runtime.c ../src/hn_board.c
                    ../src/hn_uart.c ../src/hn_fdcan.c ../src/hn_support.c ../src/hn_support_evidence.c)
add_library(control STATIC ${CONTROL_SOURCES})
target_include_directories(control PUBLIC ../include PRIVATE "${LIMIT_DIR}")
target_link_libraries(control PUBLIC go hn_device_protocol::hn_link)

# M23 uses a separate process for each isolated host/firmware session.
add_executable(loop_bridge loop_bridge.cpp)
target_link_libraries(loop_bridge PRIVATE control hn_device_protocol::hn_device_protocol)
# The native L3 plant runs the same MCU sources as the Cortex-M4 SIM. Link
# its own wire codec and board map as objects so the generic host archive
# resolves to the isolated 0x84 profile, never the PCBA/R7 implementations.
set(L3_LINK ../../hn_link)
add_executable(loop_bridge_l3 loop_bridge.cpp ${CONTROL_SOURCES}
  ${L3_LINK}/src/codec.c ${L3_LINK}/src/mapping.c ${L3_LINK}/src/receiver.c)
target_compile_definitions(loop_bridge_l3 PRIVATE HN_L3_SIM_DRIVE)
target_include_directories(loop_bridge_l3 PRIVATE ../include ${L3_LINK}/include "${LIMIT_DIR}")
target_link_libraries(loop_bridge_l3 PRIVATE go hn_device_protocol::hn_device_protocol)

option(BUILD_TESTING "Build the offline controller checks and host replay" OFF)
if(BUILD_TESTING)
  add_library(virtual_motor STATIC virtual_motor.cpp)
  target_include_directories(virtual_motor PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
  add_subdirectory(../test checks)
endif()
