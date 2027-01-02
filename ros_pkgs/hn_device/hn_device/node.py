# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""장치 연동 ROS 2 노드. 변환·Mock은 core.py, 여기는 토픽 연결만 합니다.

받기: /sw/safety/joint_cmd (JointCommand)
내기: /sw/device/joint_states (JointState, 200 Hz), /sw/device/fault (DeviceFault, 10 Hz)
      (다음) /sw/device/imu, /sw/device/battery, /sw/device/health
토픽·QoS는 docs/interfaces/sw-contract.md를 따릅니다.

묶음
  1. 배달 방식(QoS)  : CONTROL, STREAM, STATE
  2. 번호↔이름 표    : JointCommand.MODE_*
  3. 노드            : DeviceNode
     3-1. 준비       : 파라미터, 받을/보낼 토픽, 타이머 2개
     3-2. 받기       : 명령 → 변환 → Mock MCU
     3-3. 보내기     : 관절 상태(200 Hz), 장치 고장(10 Hz)
  4. 실행 시작점     : main (ros2 run hn_device device_node)
"""
from __future__ import annotations

import rclpy
from hn_interfaces.msg import DeviceFault, JointCommand
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

from .core import MockMcu, to_frames

# ── 1. 배달 방식(QoS) ─────────────────────────────────────────
# CONTROL: 확실히 배달, 최신 1개만, 늦게 붙은 노드엔 안 줌
CONTROL = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST,
                     depth=1, durability=DurabilityPolicy.VOLATILE)
# STREAM: 빠른 게 우선이라 놓쳐도 됨. 센서·관절 상태용
STREAM = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST,
                    depth=1, durability=DurabilityPolicy.VOLATILE)
# STATE: 마지막 1개를 보관해서, 늦게 켜진 노드도 지금 상태를 바로 받음
STATE = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST,
                   depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

# ── 2. 번호↔이름 표 ───────────────────────────────────────────
MODE_NAMES = {getattr(JointCommand, "MODE_" + n): n for n in ("DAMP", "HOLD", "CUT", "ACTIVE")}


# ── 3. 노드 ──────────────────────────────────────────────────
class DeviceNode(Node):
    # ── 3-1. 준비 ──
    def __init__(self):
        super().__init__("device")
        p = {k: self.declare_parameter(k, v).value for k, v in
             (("state_hz", 200.0), ("fault_hz", 10.0))}
        self.mcu = MockMcu()
        self.last_mode = None       # 로그를 모드 바뀔 때만 찍으려고

        self.create_subscription(JointCommand, "/sw/safety/joint_cmd", self.on_joint_cmd, CONTROL)

        self.pub_joints = self.create_publisher(JointState, "/sw/device/joint_states", STREAM)
        self.pub_fault = self.create_publisher(DeviceFault, "/sw/device/fault", STATE)

        self.create_timer(1.0 / p["state_hz"], self.tick_state)
        self.create_timer(1.0 / p["fault_hz"], self.tick_fault)
        self.get_logger().info("장치 연동 시작 (Mock MCU). /sw/safety/joint_cmd 기다리는 중")

    # ── 3-2. 받기 ──
    def on_joint_cmd(self, msg: JointCommand):
        frames = to_frames(msg.mode, msg.targets.name, msg.targets.position, msg.targets.velocity)
        self.mcu.exchange(frames)
        if msg.mode != self.last_mode:          # 50 Hz로 들어오니 바뀔 때만 찍습니다
            self.last_mode = msg.mode
            self.get_logger().info(f"mode={MODE_NAMES.get(msg.mode, msg.mode)}, 관절 {len(frames)}개")

    # ── 3-3. 보내기 ──
    def tick_state(self):
        st = self.mcu.state()
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = list(st)
        m.position = [v[0] for v in st.values()]
        m.velocity = [v[1] for v in st.values()]
        self.pub_joints.publish(m)

    def tick_fault(self):
        m = DeviceFault()
        m.header.stamp = self.get_clock().now().to_msg()
        m.mcu_link = DeviceFault.LINK_CONNECTED if self.mcu.connected else DeviceFault.LINK_DISCONNECTED
        m.joint_names = list(self.mcu.state())
        m.motor_fault_codes = [0] * len(m.joint_names)   # Mock은 고장 없음
        self.pub_fault.publish(m)


# ── 4. 실행 시작점 ───────────────────────────────────────────
def main():
    rclpy.init()
    try:
        rclpy.spin(DeviceNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()