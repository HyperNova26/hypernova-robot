# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
cmake_minimum_required(VERSION 3.8)
project(hn_sw_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hn_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  # 공통 값
  "msg/Validity.msg"
  "msg/ControlMode.msg"
  "msg/CommandStatus.msg"
  "msg/RunTarget.msg"
  "msg/Reason.msg"
  # 임무·경로 (IF-01, 03, 16). 점검 결과 InspectionDetection(IF-17)은 hn_interfaces
  "msg/Waypoint.msg"
  "msg/Route.msg"
  "msg/MissionStatus.msg"
  "msg/WaypointEvent.msg"
  "msg/TargetResult.msg"
  # 제어권 (IF-02, 04)
  "msg/TeleopCmd.msg"
  "msg/AppHeartbeat.msg"
  "msg/ControlState.msg"
  "msg/SelectedSafeCmd.msg"
  # 안전 (IF-04, 05, 06, 21). 관절 목표 JointTargets(IF-20)는 hn_interfaces
  "msg/Hazard.msg"
  "msg/HazardState.msg"
  "msg/SafetyVerdict.msg"
  "msg/JointCommand.msg"
  # 상태·장치 (IF-07, 10, 11, 22)
  "msg/RobotState.msg"
  "msg/DeviceFault.msg"
  # 지도·이벤트 (IF-13, 14, 18). 지도 등록 RegisterMap(IF-24)은 hn_interfaces
  "msg/MapInfo.msg"
  "msg/Event.msg"
  "srv/SubmitRoute.srv"
  "srv/ApproveRoute.srv"
  "srv/RequestMode.srv"
  "srv/AckEvent.srv"
  "srv/QueryRecord.srv"
  "action/ExecuteMission.action"
  DEPENDENCIES std_msgs geometry_msgs hn_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
