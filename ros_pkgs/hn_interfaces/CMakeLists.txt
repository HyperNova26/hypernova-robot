# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
cmake_minimum_required(VERSION 3.8)
project(hn_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LocalizationStatus.msg"
  "msg/LocomotionStatus.msg"
  "srv/InjectFault.srv"
  # SW팀이 먼저 정의해 hn_sw_msgs에서 옮긴 제안 (AICV 확인 전)
  "msg/JointTargets.msg"
  "msg/InspectionDetection.msg"
  "srv/RegisterMap.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
