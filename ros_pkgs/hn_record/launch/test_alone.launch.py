# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""혼자 시험: 기록 노드와 가짜 노드를 한 번에 켭니다. 시험 기록은 진짜 기록과 섞이지 않게 임시 폴더에 둡니다."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="hn_record", executable="record_node", output="screen",
             parameters=[{"record_dir": "/tmp/hn_record_test", "run_target": "MOCK"}]),
        Node(package="hn_record", executable="fake_inputs", output="screen"),
    ])
