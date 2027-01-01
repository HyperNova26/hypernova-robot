# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""혼자 시험하는 가짜 노드. 실제 로봇이 연결된 곳에서는 켜지 마세요.

가짜 자동 주행(앞으로 0.3)과 가짜 조이스틱(앞으로 0.1)을 동시에 계속 보내면서,
모드를 바꿔 가며 제어권 노드가 맞는 쪽만 골랐는지 확인하고 결과를 출력합니다.
"""
from __future__ import annotations

import rclpy
from geometry_msgs.msg import Twist
from hn_interfaces.msg import SelectedSafeCmd, TeleopCmd
from hn_interfaces.srv import RequestMode
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .node import CONTROL, STREAM

NAV_VX, TELEOP_VX = 0.3, 0.1
R = RequestMode.Request
STEPS = [   # (설명, 보낼 요청, 나와야 하는 속도, 나와야 하는 stop)
    ("처음(대기)", None, 0.0, True),
    ("자동 모드", R.REQUEST_AUTO, NAV_VX, False),
    ("수동 모드", R.REQUEST_TELEOP, TELEOP_VX, False),
    ("정지", R.REQUEST_STOP, 0.0, True),
]


class FakeInputs(Node):
    def __init__(self):
        super().__init__("fake_inputs")
        self.pub_nav = self.create_publisher(Twist, "/cmd_vel_nav", 10)
        self.pub_teleop = self.create_publisher(TeleopCmd, "/sw/control/teleop", STREAM)
        self.create_subscription(SelectedSafeCmd, "/sw/control/cmd_vel_selected", self.on_selected, CONTROL)
        self.client = self.create_client(RequestMode, "/sw/control/request_mode")
        self.got = None
        self.step = 0
        self.fails = 0
        self.create_timer(0.05, self.send)               # 가짜 명령 20 Hz
        self.timer = self.create_timer(2.0, self.check)  # 2초마다 확인하고 다음 모드로

    def on_selected(self, m: SelectedSafeCmd):
        self.got = m

    def send(self):
        nav = Twist()
        nav.linear.x = NAV_VX
        self.pub_nav.publish(nav)
        self.pub_teleop.publish(TeleopCmd(client_id="fake_app", vx=TELEOP_VX, deadman=True))

    def check(self):
        if self.got is None or not self.client.service_is_ready():
            self.get_logger().info("제어권 노드를 기다리는 중...")
            return
        name, _, want_vx, want_stop = STEPS[self.step]
        ok = abs(self.got.vx - want_vx) < 1e-3 and self.got.stop == want_stop
        self.fails += not ok
        self.get_logger().info(f"[{'성공' if ok else '실패'}] {name}: 속도 {self.got.vx:.1f} (기대 {want_vx:.1f})")
        self.step += 1
        if self.step == len(STEPS):
            self.get_logger().info("모두 통과했습니다" if self.fails == 0 else f"{self.fails}개 실패했습니다")
            self.timer.cancel()
            return
        self.client.call_async(R(request_id=f"fake-{self.step}", client_id="fake_app", request=STEPS[self.step][1]))


def main():
    rclpy.init()
    node = FakeInputs()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
