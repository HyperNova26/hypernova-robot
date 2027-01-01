# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""이벤트·점검 관리 ROS 2 노드(뼈대). 판단은 core.py, 여기는 토픽 연결만 합니다.

받기: /sw/mission/waypoint_event (WaypointEvent, 임무경로관리), /ai/inspection/detection (InspectionDetection, AICV)
요청: /sw/event/ack (서비스 AckEvent, 관제 앱)
내기: /sw/inspection/target_result (TargetResult) → 임무경로관리
      /sw/event/stream (Event) → 관제 앱
"""
from __future__ import annotations

from typing import Dict

import rclpy
from hn_interfaces.msg import Event, InspectionDetection, TargetResult, WaypointEvent
from hn_interfaces.srv import AckEvent
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from .core import EventCore

# ── 배달 방식(QoS). 공용 QoS 파일이 생기면 그걸로 바꿉니다 ──
# EVENT: 꼭 도착 + 최근 20개를 보관해서 늦게 켜진 쪽도 받음
EVENT = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=20,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL)

# 점검 결과 번호 → 이름. 번호를 직접 쓰지 않고 hn_interfaces 상수에서 찾음
DETECTIONS = {getattr(InspectionDetection, n): n for n in ("UNKNOWN", "NORMAL", "ANOMALY")}


class EventNode(Node):
    def __init__(self):
        super().__init__("event")
        self.core = EventCore()
        self.messages: Dict[str, Event] = {}   # 이벤트 번호 → 보낸 메시지(확인되면 고쳐서 다시 보냄)

        # 받기
        self.create_subscription(WaypointEvent, "/sw/mission/waypoint_event", self.on_waypoint, EVENT)
        self.create_subscription(InspectionDetection, "/ai/inspection/detection", self.on_detection, EVENT)
        self.create_service(AckEvent, "/sw/event/ack", self.on_ack)
        # 내기
        self.pub_result = self.create_publisher(TargetResult, "/sw/inspection/target_result", EVENT)
        self.pub_event = self.create_publisher(Event, "/sw/event/stream", EVENT)

    # ── 받기 ──
    def on_waypoint(self, m: WaypointEvent):
        for target in self.core.on_waypoint(m.mission_id, list(m.target_ids), m.arrived):
            self.send_result(m.mission_id, target)

    def on_detection(self, m: InspectionDetection):
        checked, event = self.core.on_detection(m.mission_id, m.target_id, DETECTIONS.get(m.result, "UNKNOWN"),
                                                m.anomaly_type, (m.header.stamp.sec, m.header.stamp.nanosec))
        if checked:
            self.send_result(m.mission_id, m.target_id)
        if event is not None:
            e = Event()
            e.header = m.header                 # 발생 시각과 좌표 이름은 점검 결과 그대로
            e.event_id, e.mission_id = event.event_id, m.mission_id
            e.type, e.source = m.anomaly_type, "inspection"
            e.position, e.confidence, e.image_url = m.position, m.confidence, m.image_url
            self.messages[event.event_id] = e
            self.pub_event.publish(e)
            self.get_logger().info(f"이상 발견: {m.target_id or '대상 밖'} {m.anomaly_type} (이벤트 {event.event_id})")

    def on_ack(self, req: AckEvent.Request, res: AckEvent.Response) -> AckEvent.Response:
        event = self.core.acknowledge(req.event_id)
        res.accepted = event is not None
        if event is None:
            res.reason.code, res.reason.message = "EVENT_NOT_FOUND", f"없는 이벤트입니다: {req.event_id}"
            return res
        e = self.messages[req.event_id]
        if not e.acknowledged:                  # 처음 확인할 때만 다시 보냄. 번호가 같아서 앱에는 한 건
            e.acknowledged = True
            self.pub_event.publish(e)
            self.get_logger().info(f"운영자 확인: 이벤트 {req.event_id}")
        return res

    # ── 내기 ──
    def send_result(self, mission: str, target: str):
        name = self.core.results[(mission, target)]
        m = TargetResult()
        m.header.stamp = self.get_clock().now().to_msg()
        m.mission_id, m.target_id = mission, target
        m.result = getattr(TargetResult, name)
        if name == "UNVISITED":
            m.reason.code, m.reason.message = "MISSION_WAYPOINT_SKIPPED", "경유점에 도착하지 못하고 넘어갔습니다"
        self.pub_result.publish(m)
        self.get_logger().info(f"점검 일지: {target} → {name}")


def main():
    rclpy.init()
    node = EventNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
