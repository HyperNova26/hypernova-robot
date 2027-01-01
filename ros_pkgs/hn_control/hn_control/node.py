# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""제어권명령관리 ROS 2 노드(뼈대). 고르는 일은 core.py, 여기는 토픽 연결만 합니다.

받기: /cmd_vel_nav (Twist, 자동 주행), /sw/control/teleop (TeleopCmd, 조이스틱), /sw/safety/verdict (SafetyVerdict, 안전 판정)
요청: /sw/control/request_mode (서비스 RequestMode)
내기: /sw/control/cmd_vel_selected (SelectedSafeCmd, 50 Hz) → 안전 위협 관리
      /sw/control/state (ControlState, 변경 시 + 1 Hz) → 관제 앱, 임무경로관리
"""
from __future__ import annotations

import rclpy
from geometry_msgs.msg import Twist
from hn_interfaces.msg import CommandStatus, ControlMode, ControlState, SafetyVerdict, SelectedSafeCmd, TeleopCmd
from hn_interfaces.srv import RequestMode
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from .core import ControlCore

# ── 배달 방식(QoS). 공용 QoS 파일이 생기면 그걸로 바꿉니다 ──
# CONTROL의 deadline(100 ms 임시값)은 hn_safety와 똑같이 걸지 않음. 한쪽만 걸면 연결이 안 될 수 있음
STREAM = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
CONTROL = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1)
STATE = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL)

# 요청 번호 → 이름. 번호를 직접 쓰지 않고 hn_interfaces 상수에서 찾음
REQUESTS = {getattr(RequestMode.Request, "REQUEST_" + n): n
            for n in ("AUTO", "TELEOP", "PAUSE", "RESUME", "CANCEL", "STOP")}
SOURCES = {"AUTO": ControlState.SOURCE_AUTO, "TELEOP": ControlState.SOURCE_TELEOP}


class ControlNode(Node):
    def __init__(self):
        super().__init__("control")
        self.core = ControlCore(self.declare_parameter("input_timeout_s", 0.2).value)
        self.allowed = None                  # 안전 노드의 마지막 판정(지금은 로그로만 씀)
        self.last_request_id = ""
        self.last_status = CommandStatus.NONE

        # 받기
        self.create_subscription(Twist, "/cmd_vel_nav", self.on_nav, 10)
        self.create_subscription(TeleopCmd, "/sw/control/teleop", self.on_teleop, STREAM)
        self.create_subscription(SafetyVerdict, "/sw/safety/verdict", self.on_verdict, CONTROL)
        self.create_service(RequestMode, "/sw/control/request_mode", self.on_request)
        # 내기
        self.pub_cmd = self.create_publisher(SelectedSafeCmd, "/sw/control/cmd_vel_selected", CONTROL)
        self.pub_state = self.create_publisher(ControlState, "/sw/control/state", STATE)
        self.create_timer(0.02, self.send_cmd)     # 50 Hz
        self.create_timer(1.0, self.send_state)    # 1 Hz
        self.send_state()

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ── 받기 ──
    def on_nav(self, m: Twist):
        self.core.on_nav((m.linear.x, m.linear.y, m.angular.z), self.now())

    def on_teleop(self, m: TeleopCmd):
        self.core.on_teleop((m.vx, m.vy, m.wz), m.deadman, m.client_id, self.now())

    def on_verdict(self, m: SafetyVerdict):
        if m.allowed != self.allowed:        # 판정이 바뀔 때만 출력
            self.allowed = m.allowed
            self.get_logger().info(f"안전 판정: {'이동 허용' if m.allowed else '이동 불가'} {m.reason.code}")

    def on_request(self, req: RequestMode.Request, res: RequestMode.Response) -> RequestMode.Response:
        name = REQUESTS.get(req.request, "UNKNOWN")
        ok = self.core.request(name, req.client_id)
        self.last_request_id = req.request_id
        self.last_status = CommandStatus.ACCEPTED if ok else CommandStatus.REJECTED
        res.status.value = self.last_status
        res.mode.value = getattr(ControlMode, self.core.mode)
        if not ok:
            res.reason.code = "CONTROL_INVALID_REQUEST"
            res.reason.message = f"{self.core.mode} 모드에서는 {name} 요청을 할 수 없습니다"
        self.get_logger().info(f"요청 {name} → {'성공' if ok else '거절'}, 지금 모드 {self.core.mode}")
        self.send_state()
        return res

    # ── 내기 ──
    def send_cmd(self):
        s = self.core.select(self.now())
        m = SelectedSafeCmd()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "trunk"
        m.vx, m.vy, m.wz = s.speed
        m.mode.value = getattr(ControlMode, s.mode)
        m.stop = s.stop
        self.pub_cmd.publish(m)

    def send_state(self):
        m = ControlState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.mode.value = getattr(ControlMode, self.core.mode)
        m.owner_client_id = self.core.owner
        m.command_source = SOURCES.get(self.core.mode, ControlState.SOURCE_NONE)
        m.last_request_id = self.last_request_id
        m.last_request_status.value = self.last_status
        self.pub_state.publish(m)


def main():
    rclpy.init()
    node = ControlNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
