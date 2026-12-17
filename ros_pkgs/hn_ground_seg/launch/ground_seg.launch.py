# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""hn_ground_seg 노드를 config/ground_seg.yaml로 띄웁니다. params_file:=<yaml>, use_sim_time:=true(bag·시뮬레이터 재생)."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default = str(Path(get_package_share_directory("hn_ground_seg")) / "config" / "ground_seg.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(package="hn_ground_seg", executable="ground_seg", name="hn_ground_seg", output="screen",
             parameters=[LaunchConfiguration("params_file"),
                         {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}]),
    ])
