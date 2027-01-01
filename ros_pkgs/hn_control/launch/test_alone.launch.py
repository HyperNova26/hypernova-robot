# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""혼자 시험: 제어권 노드와 가짜 명령 노드를 한 번에 켭니다."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="hn_control", executable="control_node", output="screen"),
        Node(package="hn_control", executable="fake_inputs", output="screen"),
    ])
