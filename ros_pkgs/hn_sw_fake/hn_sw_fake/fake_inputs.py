# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""SW 연결 시험용 가짜 입력. 아직 없는 노드의 출력을 '정상' 값으로 대신 냅니다. 실기·시연에 쓰지 않습니다.

진짜 노드가 생기면 그 입력만 끕니다. 예: 효준님 장치연동이 /sw/device/fault를 내면 -p device:=false
| 파라미터     | 대신 내는 것                          | 원래 내는 쪽        | 주기  |
| cmd          | /sw/control/cmd_vel_selected (AUTO)  | 제어권(지안님)      | 50 Hz |
| loco         | /locomotion/status (WALKING)         | AICV 시뮬레이터     | 10 Hz |
| device       | /sw/device/fault (정상)              | 장치연동(효준님)    | 10 Hz |
| robot_state  | /sw/state/robot (명령 속도로 움직임, 배터리 90 %) | 로봇상태관리(효준님) | 20 Hz |
| targets      | /ai/policy/joint_targets (관절 12개 0) | AICV 보행 정책     | 50 Hz |
"""
from __future__ import annotations

import rclpy
from hn_interfaces.msg import ControlMode, DeviceFault, JointTargets, LocomotionStatus, RobotState, SelectedSafeCmd, Validity
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

CONTROL = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1,
                     durability=DurabilityPolicy.VOLATILE)
STATE = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL)
# 정책 순서(hip×4 → thigh×4 → calf×4). JointTargets.msg 주석
JOINTS = [f"{leg}_{part}_joint" for part in ("hip", "thigh", "calf") for leg in ("FL", "FR", "RL", "RR")]


class FakeInputs(Node):
    def __init__(self):
        super().__init__("fake_inputs")
        on = {k: self.declare_parameter(k, True).value for k in ("cmd", "loco", "device", "robot_state", "targets")}
        self.vx = self.declare_parameter("vx", 0.3).value   # 가짜 이동 명령 속도 m/s
        if on["cmd"]:
            pub = self.create_publisher(SelectedSafeCmd, "/sw/control/cmd_vel_selected", CONTROL)
            m = SelectedSafeCmd(vx=self.vx, mode=ControlMode(value=ControlMode.AUTO))
            self.create_timer(0.02, lambda: pub.publish(m))
        if on["loco"]:
            pub_l = self.create_publisher(LocomotionStatus, "/locomotion/status", STATE)
            self.create_timer(0.1, lambda: pub_l.publish(LocomotionStatus(code=LocomotionStatus.CODE_WALKING, state="WALKING")))
        if on["device"]:
            pub_d = self.create_publisher(DeviceFault, "/sw/device/fault", STATE)
            self.create_timer(0.1, lambda: pub_d.publish(DeviceFault(mcu_link=DeviceFault.LINK_CONNECTED)))
        if on["robot_state"]:
            pub_s = self.create_publisher(RobotState, "/sw/state/robot", STATE)
            s = RobotState(battery_ratio=0.9, ready_to_walk=True, motors_ok=True)
            s.twist.linear.x = self.vx   # 명령대로 움직이는 척(정체로 잡히지 않게)
            for v in (s.pose_validity, s.twist_validity, s.battery_validity, s.motors_validity):
                v.value = Validity.VALID
            self.create_timer(0.05, lambda: pub_s.publish(s))
        if on["targets"]:
            pub_t = self.create_publisher(JointTargets, "/ai/policy/joint_targets", CONTROL)
            t = JointTargets(name=JOINTS, position=[0.0] * 12, velocity=[0.0] * 12, kp=[0.0] * 12, kd=[0.0] * 12,
                             effort=[0.0] * 12)
            self.create_timer(0.02, lambda: pub_t.publish(t))
        self.get_logger().info("가짜 입력: " + ", ".join(k for k, v in on.items() if v))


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
