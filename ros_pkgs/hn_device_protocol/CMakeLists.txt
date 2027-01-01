# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(hn_device_protocol LANGUAGES C CXX)
find_package(ament_cmake REQUIRED)
find_package(hn_interfaces REQUIRED)

set(link_dir "${CMAKE_CURRENT_SOURCE_DIR}/../../firmware/hn_link")
add_library(hn_link STATIC "${link_dir}/src/codec.c" "${link_dir}/src/receiver.c" "${link_dir}/src/mapping.c")
target_include_directories(hn_link PUBLIC
  "$<BUILD_INTERFACE:${link_dir}/include>" "$<INSTALL_INTERFACE:include>")
target_compile_features(hn_link PUBLIC c_std_11)
target_compile_options(hn_link PRIVATE -Wall -Wextra -Wpedantic)

add_library(hn_device_protocol STATIC src/host.cpp src/telemetry.cpp)
target_include_directories(hn_device_protocol PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>" "$<INSTALL_INTERFACE:include>")
target_compile_features(hn_device_protocol PUBLIC cxx_std_17)
target_compile_options(hn_device_protocol PRIVATE -Wall -Wextra -Wpedantic)
# Keep unused host encoders and command receivers out of bench_observer.
foreach(lib hn_link hn_device_protocol)
  target_compile_options(${lib} PRIVATE -ffunction-sections -fdata-sections)
endforeach()
target_link_libraries(hn_device_protocol hn_link)
ament_target_dependencies(hn_device_protocol hn_interfaces)
install(DIRECTORY include/ "${link_dir}/include/" DESTINATION include)
install(TARGETS hn_device_protocol hn_link EXPORT protocol_targets ARCHIVE DESTINATION lib)
ament_export_targets(protocol_targets HAS_LIBRARY_TARGET)
ament_export_dependencies(hn_interfaces)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_protocol test/test_host.cpp test/test_telemetry.cpp
    test/test_receiver.cpp test/test_wire.cpp test/test_mapping.cpp)
  target_link_libraries(test_protocol hn_device_protocol)
  target_compile_options(test_protocol PRIVATE -Wall -Wextra -Wpedantic)
  add_executable(replay test/replay.cpp)
  target_compile_options(replay PRIVATE -Wall -Wextra -Wpedantic)
  target_link_libraries(replay hn_device_protocol)
endif()
ament_package()
