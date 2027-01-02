# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""SW 노드 연결 시험: 지금 있는 SW 노드와 가짜 입력을 한 번에 띄웁니다. 실기·시연용이 아닙니다.

  ros2 launch hn_sw_fake sw_test.launch.py [map_dir:=<지도 폴더>] [device:=false] [robot_state:=false] [cmd:=false] ...

device·robot_state·cmd·loco·targets를 false로 주면 그 가짜 입력을 끕니다(진짜 노드가 그 토픽을 낼 때).
팀원 노드는 시험용 브랜치에서 아래 목록에 IncludeLaunchDescription이나 Node 한 줄씩 더합니다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

FAKES = ("cmd", "loco", "device", "robot_state", "targets")


def include(pkg, name, args=None):
    path = os.path.join(get_package_share_directory(pkg), "launch", name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=(args or {}).items())


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument("map_dir", default_value="/data/nav2_v3", description="지도관리가 시작할 때 등록할 지도 폴더")]
        + [DeclareLaunchArgument(k, default_value="true", description=f"가짜 {k} 입력 켜기") for k in FAKES]
        + [
            # 지수: 안전·위협 관리, 지도 관리, 임무·경로 관리
            include("hn_safety", "safety.launch.py"),
            include("hn_map", "map.launch.py", {"map_dir": LaunchConfiguration("map_dir")}),
            include("hn_mission", "mission.launch.py"),
            # 지안·효준 노드는 여기에 추가 (예: Node(package="hn_device", executable="device_node"))
            Node(package="hn_sw_fake", executable="fake_inputs", output="screen",
                 parameters=[{k: LaunchConfiguration(k) for k in FAKES}]),
        ])
