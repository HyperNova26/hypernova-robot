# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""안전 위협 관리 ROS 2 노드(뼈대). 판단은 core.py, 여기는 토픽 연결과 번호↔이름 변환만 합니다.

받기: /sw/control/cmd_vel_selected (SelectedSafeCmd), /locomotion/status (LocomotionStatus), /ai/policy/joint_targets (JointTargets),
      /sw/device/fault (DeviceFault), /sw/state/robot (RobotState)
내기: /cmd_vel (Twist, 보행 정책 입력), /sw/safety/verdict, /sw/safety/joint_cmd (50 Hz), /sw/safety/hazard (변경 시 + 1 Hz)
토픽·QoS는 docs/interfaces/sw-contract.md를 따릅니다.

묶음
  1. 배달 방식(QoS)  : CONTROL, STATE
  2. 번호↔이름 표    : 메시지 숫자를 core가 쓰는 이름으로
  3. 노드            : SafetyNode
     3-1. 준비       : 파라미터, 받을/보낼 토픽, 50 Hz 타이머
     3-2. 받기       : 메시지 → core에 전달
     3-3. 보내기     : tick, core 판단 → 토픽 4개
  4. 실행 시작점     : main (ros2 run hn_safety safety_node)
"""
from __future__ import annotations

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from hn_interfaces.msg import (ControlMode, DeviceFault, Hazard, HazardState, JointCommand, JointTargets,
                               LocomotionStatus, RobotState, SafetyVerdict, SelectedSafeCmd, Validity)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from .core import Cmd, Device, SafetyCore

# ── 1. 배달 방식(QoS) ─────────────────────────────────────────
# CONTROL: 확실히 배달(reliable), 최신 1개만, 늦게 붙은 노드엔 안 줌. 속도·관절 명령, 판정용
# shortcut: CONTROL의 deadline(100 ms 임시값)은 걸지 않음, 끊김은 core가 받은 시각으로 판단. QoS 공통 설정이 생기면 그걸로 교체
CONTROL = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1,
                     durability=DurabilityPolicy.VOLATILE)
# STATE: CONTROL과 같지만 마지막 1개를 보관해서, 늦게 켜진 노드도 지금 상태를 바로 받음. 위험 상태용
STATE = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL)
LOCO_QOS = STATE  # AI팀 걷기 상태도 같은 방식(ADR-0004: reliable + transient_local + depth 1)

# ── 2. 번호↔이름 표 ───────────────────────────────────────────
# 번호는 숫자로 쓰지 않고 hn_interfaces 상수 이름으로 찾습니다. 번호가 바뀌어도 이 코드는 그대로
LOCO_NAMES = {getattr(LocomotionStatus, "CODE_" + n): n for n in
              ("INITIALIZING", "STANDING", "WALKING", "TILTING", "SLIPPING", "FALLEN", "STALE_INPUT")}
MODE_NAMES = {getattr(ControlMode, n): n for n in ("IDLE", "AUTO", "TELEOP", "PAUSED", "ESTOP", "ERROR")}
LINK_NAMES = {getattr(DeviceFault, "LINK_" + n): n for n in ("UNKNOWN", "CONNECTED", "DISCONNECTED")}


# ── 3. 노드 ──────────────────────────────────────────────────
class SafetyNode(Node):
    # ── 3-1. 준비 ──
    def __init__(self):
        super().__init__("safety")
        # 파라미터: 실행할 때 바꿀 수 있는 설정. 기본값은 계약 문서 임시값
        p = {k: self.declare_parameter(k, v).value for k, v in
             (("cmd_timeout_s", 0.1), ("loco_timeout_s", 0.3), ("targets_timeout_s", 0.1),
              ("device_timeout_s", 0.3), ("state_timeout_s", 0.2), ("rate_hz", 50.0))}
        self.core = SafetyCore(p["cmd_timeout_s"], p["loco_timeout_s"], p["targets_timeout_s"],
                               p["device_timeout_s"], p["state_timeout_s"])
        self.targets = JointTargets()   # 마지막으로 받은 관절 목표(ACTIVE일 때 그대로 넘김)
        self.last_hazard_key = None     # 위험 상태가 바뀌었는지 비교용
        self.t_hazard = -1e9            # 위험 상태를 마지막으로 보낸 시각

        # 받기 5개
        self.create_subscription(SelectedSafeCmd, "/sw/control/cmd_vel_selected", self.on_cmd, CONTROL)  # 제어권(지안님)
        self.create_subscription(LocomotionStatus, "/locomotion/status", self.on_loco, LOCO_QOS)         # AI팀 걷기 상태
        self.create_subscription(JointTargets, "/ai/policy/joint_targets", self.on_targets, CONTROL)     # AI팀 관절 목표(확인 전)
        self.create_subscription(DeviceFault, "/sw/device/fault", self.on_device, STATE)                 # 장치연동(효준님)
        self.create_subscription(RobotState, "/sw/state/robot", self.on_state, STATE)                    # 로봇상태관리
        # 보내기 4개
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", CONTROL)                        # → AI 보행 정책
        self.pub_verdict = self.create_publisher(SafetyVerdict, "/sw/safety/verdict", CONTROL)  # → 제어권
        self.pub_joint = self.create_publisher(JointCommand, "/sw/safety/joint_cmd", CONTROL)   # → 장치연동(효준님)
        self.pub_hazard = self.create_publisher(HazardState, "/sw/safety/hazard", STATE)        # → 관제 앱, 임무경로관리
        # 초당 50번 tick 실행
        self.create_timer(1.0 / p["rate_hz"], self.tick)

    def now(self) -> float:
        # ROS 시계(초). SIM에서는 시뮬레이터 시간(use_sim_time), 실기에서는 시스템 시간
        return self.get_clock().now().nanoseconds * 1e-9

    # ── 3-2. 받기 ──
    def on_cmd(self, m: SelectedSafeCmd):
        # 모르는 모드 번호는 ERROR로 봄(움직이는 모드가 아니므로 안전)
        self.core.on_cmd(Cmd(m.vx, m.vy, m.wz, m.stop, MODE_NAMES.get(m.mode.value, "ERROR")), self.now())

    def on_loco(self, m: LocomotionStatus):
        # 모르는 번호는 STALE_INPUT으로 보고 멈춤
        self.core.on_locomotion(LOCO_NAMES.get(m.code, "STALE_INPUT"), self.now())

    def on_targets(self, m: JointTargets):
        self.targets = m
        self.core.on_joint_targets(self.now())

    def on_device(self, m: DeviceFault):
        # 모르는 연결 번호는 UNKNOWN(연결 안 된 것으로 보고 멈춤)
        self.core.on_device(Device(estop=m.estop_pressed, link=LINK_NAMES.get(m.mcu_link, "UNKNOWN"),
                                   motor_fault=any(c != 0 for c in m.motor_fault_codes), emergency=m.emergency),
                            self.now())

    def on_state(self, m: RobotState):
        # 실제 속도: 직선은 앞뒤·옆의 합, 회전은 제자리 회전만
        lin = (m.twist.linear.x ** 2 + m.twist.linear.y ** 2) ** 0.5
        self.core.on_robot_state(lin, m.twist.angular.z, m.twist_validity.value == Validity.VALID, self.now())

    # ── 3-3. 보내기 (초당 50번) ──
    def tick(self):
        now = self.now()
        d = self.core.step(now)                 # 판단은 core에 맡김
        stamp = self.get_clock().now().to_msg()

        # (1) 속도 명령 → AI 보행 정책. 앞뒤(x), 옆(y), 회전(z)만 씀
        tw = Twist()
        tw.linear.x, tw.linear.y, tw.angular.z = float(d.vx), float(d.vy), float(d.wz)
        self.pub_cmd.publish(tw)

        # (2) 안전 판정 → 제어권. 움직여도 되나, 첫 번째 위험, 재개 가능, 이유
        v = SafetyVerdict()
        v.header.stamp = stamp
        v.allowed = d.allowed
        v.hazard_type = getattr(Hazard, "TYPE_" + d.hazards[0][0]) if d.hazards else Hazard.TYPE_NONE
        v.resumable = d.resumable
        v.reason.code = d.reason
        v.stop_confirmed = d.stop_confirmed   # 실제 속도로 정지를 확인함
        self.pub_verdict.publish(v)

        # (3) 관절 명령 → 장치연동. ACTIVE면 정책 목표를 그대로, DAMP면 목표 없이 이유만
        j = JointCommand()
        j.header.stamp = stamp
        j.mode = getattr(JointCommand, "MODE_" + d.joint_mode)
        if d.joint_mode == "ACTIVE":
            j.targets = self.targets
        else:
            j.reason.code = d.reason
        self.pub_joint.publish(j)

        # (4) 위험 상태 → 앱, 임무경로관리. 바뀌었을 때 바로, 안 바뀌어도 1초마다
        key = (tuple(d.hazards), d.resumable)
        if key != self.last_hazard_key or now - self.t_hazard >= 1.0:
            h = HazardState()
            h.header.stamp = stamp
            h.hazards = [Hazard(type=getattr(Hazard, "TYPE_" + t), severity=getattr(Hazard, "SEVERITY_" + s))
                         for t, s in d.hazards]
            h.motion_blocked = not d.allowed
            h.resumable = d.resumable
            self.pub_hazard.publish(h)
            self.last_hazard_key, self.t_hazard = key, now


# ── 4. 실행 시작점 ────────────────────────────────────────────
def main():
    rclpy.init()
    node = SafetyNode()
    try:
        rclpy.spin(node)        # Ctrl+C 전까지 메시지 받고 타이머 돌림
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C로 끌 때
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
