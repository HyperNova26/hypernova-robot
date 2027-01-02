# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""임무·경로 관리 노드를 설정 파일과 함께 띄웁니다.

  ros2 launch hn_mission mission.launch.py [use_sim_time:=true] [config:=<설정 yaml>]

설정 기본값은 config/mission.yaml(배터리 판단 임시값). SIM에서는 use_sim_time:=true로 시뮬레이터 시간(/clock)을 씁니다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(get_package_share_directory("hn_mission"), "config", "mission.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false", description="시뮬레이터 시간(/clock) 사용"),
        DeclareLaunchArgument("config", default_value=default_config, description="설정 yaml 경로"),
        Node(package="hn_mission", executable="mission_node", name="mission", output="screen",
             parameters=[LaunchConfiguration("config"), {"use_sim_time": LaunchConfiguration("use_sim_time")}]),
    ])
