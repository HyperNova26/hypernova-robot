# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""임무·경로 관리 ROS 2 노드(뼈대). 판단은 core.py, 여기는 서비스·토픽 연결만 합니다.

받기: /sw/mission/submit_route, /sw/mission/approve_route (서비스, 관제 앱), /sw/map/info (지도관리), /sw/state/robot (로봇상태관리)
내기: /sw/mission/status (MissionStatus, STATE, 변경 시 + 2 Hz) → 관제 앱, 제어권
토픽·QoS는 docs/interfaces/sw-contract.md를 따릅니다.

묶음
  1. 배달 방식(QoS) : STATE
  2. 노드           : MissionNode
     2-1. 준비      : 파라미터, 서비스, 받을/보낼 토픽, 2 Hz 타이머
     2-2. 받기      : 지도 정보, 로봇 상태
     2-3. 서비스    : 경로 제출, 경로 승인
     2-4. 보내기    : 임무 상태 (승인된 임무 + 배터리 판단)
  3. 실행 시작점    : main (ros2 run hn_mission mission_node)
"""
from __future__ import annotations

import math

import rclpy
from hn_interfaces.msg import CommandStatus, MapInfo, MissionStatus, RobotState, Validity
from hn_interfaces.srv import ApproveRoute, SubmitRoute
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from .core import MissionCore, Result, Route

# ── 1. 배달 방식(QoS) ─────────────────────────────────────────
# STATE: 마지막 1개를 보관해서, 나중에 켜진 노드도 지금 상태를 바로 받음
STATE = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL)


def fill(resp, r: Result):
    """core 결과를 서비스 응답의 status·reason 칸에 옮깁니다(번호는 상수 이름으로)."""
    resp.status.value = getattr(CommandStatus, r.status)
    resp.reason.code, resp.reason.message = r.reason, r.message
    return resp


# ── 2. 노드 ──────────────────────────────────────────────────
class MissionNode(Node):
    # ── 2-1. 준비 ──
    def __init__(self):
        super().__init__("mission")
        # 배터리 판단(R-15) 임시값. 분당 소모는 0~1 비율(0.005 = 0.5 %/분), EE·HW 값이 나오면 교체
        p = {k: self.declare_parameter(k, v).value for k, v in
             (("battery_per_min", 0.005), ("battery_margin", 0.10), ("plan_speed_mps", 0.3), ("round_trip", True))}
        self.core = MissionCore(p["battery_per_min"], p["battery_margin"], p["plan_speed_mps"], p["round_trip"])
        self.robot = None   # 마지막 로봇 상태

        self.create_service(SubmitRoute, "/sw/mission/submit_route", self.on_submit)      # ← 관제 앱
        self.create_service(ApproveRoute, "/sw/mission/approve_route", self.on_approve)   # ← 관제 앱
        self.create_subscription(MapInfo, "/sw/map/info", self.on_map, STATE)             # ← 지도관리(지수)
        self.create_subscription(RobotState, "/sw/state/robot", self.on_robot, STATE)     # ← 로봇상태관리(효준님)
        self.pub_status = self.create_publisher(MissionStatus, "/sw/mission/status", STATE)  # → 관제 앱, 제어권
        self.last_key = None
        self.create_timer(0.5, self.publish_status)   # 2 Hz (계약 문서)
        # shortcut: 임무 실행(제어권에 ExecuteMission 요청, Nav2로 경유점 보내기, 경유점 도착 알림 /sw/mission/waypoint_event)은 아직 없음, 제어권·Nav2 연결 때 추가

    # ── 2-2. 받기 ──
    def on_map(self, m: MapInfo):
        self.core.set_map(m.map_id, m.map_version)

    def on_robot(self, m: RobotState):
        self.robot = m

    # ── 2-3. 서비스 ──
    def on_submit(self, req: SubmitRoute.Request, res: SubmitRoute.Response):
        rt = req.route
        route = Route(rt.route_id, rt.revision, rt.map_id, rt.map_version,
                      [(w.waypoint_id, w.pose.position.x, w.pose.position.y) for w in rt.waypoints])
        fill(res, self.core.submit(req.request_id, route))
        res.corrected_route = rt          # 보정이 없어서 원본 그대로
        res.approval_required = True      # 운영자가 승인해야 실행 (R-04)
        self.publish_status()
        return res

    def on_approve(self, req: ApproveRoute.Request, res: ApproveRoute.Response):
        r = self.core.approve(req.request_id, req.route_id, req.revision)
        fill(res, r).mission_id = r.mission_id
        self.publish_status()
        return res

    # ── 2-4. 보내기 ──
    def publish_status(self):
        m = MissionStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        mission = self.core.mission
        if mission is None:
            m.status.value = CommandStatus.NONE   # 승인된 임무 없음
        else:
            m.mission_id, m.route_id, m.revision = self.core.mission_id, mission.route_id, mission.revision
            m.status.value = CommandStatus.ACCEPTED
            m.remaining_waypoint_ids = [w[0] for w in mission.waypoints]
            m.progress = 0.0
            # 출발 전 배터리 판단(R-15). 부족하면 사유 코드로 알림 → 제어권이 Auto 시작을 거부
            s = self.robot
            ok_pose = s is not None and s.pose_validity.value == Validity.VALID
            start = (s.pose.position.x, s.pose.position.y) if ok_pose else None
            valid = s is not None and s.battery_validity.value == Validity.VALID
            ok, need, reason = self.core.battery_check(start, s.battery_ratio if s else math.nan, valid)
            if not ok:
                m.reason.code = reason
                m.reason.message = (f"배터리 {s.battery_ratio:.0%} < 필요 {need:.0%} (예상 소모 + 여유분). 충전 후 출발"
                                    if valid and start else "배터리 또는 위치를 몰라 출발 판단을 할 수 없습니다")
        self.pub_status.publish(m)


# ── 3. 실행 시작점 ────────────────────────────────────────────
def main():
    rclpy.init()
    node = MissionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C로 끌 때
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
