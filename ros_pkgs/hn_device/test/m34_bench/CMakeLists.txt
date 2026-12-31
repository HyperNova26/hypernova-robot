# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.19)
project(hn_passive_bench LANGUAGES C CXX)
find_package(ament_cmake REQUIRED)
find_package(hn_interfaces REQUIRED)
get_filename_component(pkg "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(control "${pkg}/../../firmware/hn_control")
set(link "${pkg}/../../firmware/hn_link")
set(protocol "${pkg}/../hn_device_protocol")
add_executable(bench_rx replay.cpp
    "${pkg}/src/bench_rx.cpp" "${pkg}/src/bench.cpp"
    "${protocol}/src/host.cpp" "${protocol}/src/telemetry.cpp"
    "${control}/m34_bench/hn_bench_rx.c" "${control}/src/hn_motor.c" "${control}/src/hn_uart.c"
    "${link}/src/codec.c" "${link}/src/mapping.c" "${link}/src/receiver.c"
    "${GO_DIR}/src/go_m8010.c")
target_include_directories(bench_rx PRIVATE "${pkg}/include" "${protocol}/include"
    "${control}/include" "${control}/m34_bench" "${link}/include" "${GO_DIR}/include")
ament_target_dependencies(bench_rx hn_interfaces)
target_compile_features(bench_rx PRIVATE c_std_11 cxx_std_17)
target_compile_options(bench_rx PRIVATE -Wall -Wextra -Wpedantic -Werror -ffunction-sections -fdata-sections)
target_link_options(bench_rx PRIVATE -Wl,--gc-sections)
if(HN_SANITIZE)
    target_compile_options(bench_rx PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer -fno-pie)
    target_link_options(bench_rx PRIVATE -fsanitize=address,undefined -no-pie)
endif()
