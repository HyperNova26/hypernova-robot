# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""지도관리 노드를 띄웁니다.

  ros2 launch hn_map map.launch.py [map_dir:=<map.yaml이 있는 지도 폴더>] [frame_id:=pair360_map] [use_sim_time:=true]

map_dir를 주면 시작할 때 그 폴더를 등록합니다. 비우면 /ai/map/register 요청을 기다립니다.
기본 지도 폴더 /data/nav2_v3은 hn_nav2_sim과 같은 위치(컨테이너의 데이터 폴더)입니다. 없으면 등록만 실패하고 노드는 계속 돕니다.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("map_dir", default_value="/data/nav2_v3", description="시작할 때 등록할 지도 폴더(비우면 등록 안 함)"),
        DeclareLaunchArgument("frame_id", default_value="pair360_map", description="지도 좌표 이름(ADR-0006 Proposed)"),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="시뮬레이터 시간(/clock) 사용"),
        Node(package="hn_map", executable="map_node", name="map_manager", output="screen",
             parameters=[{"initial_map_dir": LaunchConfiguration("map_dir"),
                          "frame_id": LaunchConfiguration("frame_id"),
                          "use_sim_time": LaunchConfiguration("use_sim_time")}]),
    ])
