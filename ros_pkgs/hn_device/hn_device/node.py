# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""장치 연동 ROS 2 노드(뼈대). MCU 프레임 변환은 core.py, 여기는 토픽 연결만 합니다.

받기: /sw/safety/joint_cmd (JointCommand)
내기: (다음 단계) /sw/device/fault, joint_states, imu, battery, health
토픽·QoS는 docs/interfaces/sw-contract.md를 따릅니다.

묶음
  1. 배달 방식(QoS)  : CONTROL
  2. 번호↔이름 표    : JointCommand.MODE_*
  3. 노드            : DeviceNode
  4. 실행 시작점     : main (ros2 run hn_device device_node)
"""
from __future__ import annotations

import rclpy
from hn_interfaces.msg import JointCommand
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

# ── 1. 배달 방식(QoS) ─────────────────────────────────────────
# CONTROL: 확실히 배달(reliable), 최신 1개만, 늦게 붙은 노드엔 안 줌
CONTROL = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST,
                     depth=1, durability=DurabilityPolicy.VOLATILE)

# ── 2. 번호↔이름 표 ───────────────────────────────────────────
# 숫자를 직접 쓰지 않고 상수 이름으로 찾습니다. 번호가 바뀌어도 이 코드는 그대로
MODE_NAMES = {getattr(JointCommand, "MODE_" + n): n for n in ("DAMP", "HOLD", "CUT", "ACTIVE")}


# ── 3. 노드 ──────────────────────────────────────────────────
class DeviceNode(Node):
    def __init__(self):
        super().__init__("device")
        self.create_subscription(JointCommand, "/sw/safety/joint_cmd", self.on_joint_cmd, CONTROL)
        self.get_logger().info("장치 연동 시작. /sw/safety/joint_cmd 기다리는 중")

    def on_joint_cmd(self, msg: JointCommand):
        mode = MODE_NAMES.get(msg.mode, f"알 수 없음({msg.mode})")
        self.get_logger().info(f"명령 받음: mode={mode}, 관절 {len(msg.targets.name)}개")


# ── 4. 실행 시작점 ───────────────────────────────────────────
def main():
    rclpy.init()
    try:
        rclpy.spin(DeviceNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()