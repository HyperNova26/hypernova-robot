# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(hn_motion_guard)
find_package(ament_cmake REQUIRED)

add_library(guard_model STATIC src/model.cpp)
target_include_directories(guard_model PUBLIC include)
target_compile_features(guard_model PUBLIC cxx_std_17)
target_compile_options(guard_model PRIVATE -Wall -Wextra -Wpedantic)

set(ros_deps rclcpp hn_interfaces nav_msgs geometry_msgs sensor_msgs diagnostic_msgs
    rosgraph_msgs tf2 tf2_msgs tf2_geometry_msgs)
foreach(dep IN LISTS ros_deps)
  find_package(${dep} REQUIRED)
endforeach()
add_executable(guard_monitor src/monitor.cpp)
target_link_libraries(guard_monitor guard_model)
ament_target_dependencies(guard_monitor ${ros_deps})
target_compile_options(guard_monitor PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS guard_monitor DESTINATION lib/${PROJECT_NAME})

# Keep the standalone M1 monitor read-only and buildable with hn_interfaces alone.
option(HN_BUILD_M5 "Build the localhost SIM velocity gate" OFF)
if(HN_BUILD_M5)
  find_package(hn_sim_interfaces REQUIRED)
  target_compile_definitions(guard_monitor PRIVATE HN_BUILD_M5=1)
  ament_target_dependencies(guard_monitor hn_sim_interfaces)
  # Use exactly the same tested authority machine as the M3 virtual device graph.
  add_executable(guard_nav src/guard_nav.cpp ../hn_device/src/authority.cpp)
  target_include_directories(guard_nav PRIVATE ../hn_device/include)
  target_compile_features(guard_nav PRIVATE cxx_std_17)
  target_compile_options(guard_nav PRIVATE -Wall -Wextra -Wpedantic)
  ament_target_dependencies(guard_nav rclcpp geometry_msgs hn_sim_interfaces)
  install(TARGETS guard_nav DESTINATION lib/${PROJECT_NAME})
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_model test/test_model.cpp)
  target_link_libraries(test_model guard_model)
  ament_add_pytest_test(test_sim_ros test/test_sim_ros.py TIMEOUT 60)
endif()
ament_package()
