# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""ROS팀 연결 시험: 노드 셋과 가짜 둘을 한 번에 켭니다. 실제 로봇이 연결된 곳에서는 켜지 마세요.

  가짜 명령 → 제어권(지안) → 안전(지수) → 장치 연동(효준) → Mock MCU
                               ↑ 가짜 정상 값

실행: ros2 launch ros_pkgs/hn_sw_fake/launch/connect_test.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # ── 진짜 노드 ──
        Node(package="hn_control", executable="control_node", output="screen"),   # 제어권
        Node(package="hn_safety", executable="safety_node", output="screen"),     # 안전
        Node(package="hn_device", executable="device_node", output="screen"),     # 장치 연동 + Mock MCU

        # ── 가짜 ── 두 프로그램의 이름이 똑같이 fake_inputs라서 여기서 다르게 붙임
        # 자동 주행·조이스틱인 척 명령을 보내고 제어권 노드를 채점
        Node(package="hn_control", executable="fake_inputs", name="fake_commands", output="screen"),
        # 걷기 상태·로봇 상태·관절 목표를 정상 값으로 보냄.
        # 이동 명령(cmd)과 장치 상태(device)는 진짜 노드가 보내므로 끔
        Node(package="hn_sw_fake", executable="fake_inputs", name="fake_ok", output="screen",
             parameters=[{"cmd": False, "device": False}]),
    ])
