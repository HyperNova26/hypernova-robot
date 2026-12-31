# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(hn_sim_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(hn_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Request.msg" "msg/Motion.msg" "msg/JointSample.msg" "msg/Frame.msg" "msg/Report.msg"
  "msg/BenchFrame.msg" "msg/GuardAssessment.msg"
  DEPENDENCIES hn_interfaces geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
