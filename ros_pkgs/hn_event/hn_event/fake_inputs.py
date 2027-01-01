# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""혼자 시험하는 가짜 노드. 실제 로봇이 연결된 곳에서는 켜지 마세요.

임무경로관리, AI 점검, 관제 앱인 척하며 순서대로 일을 만들고, 이벤트 노드의 반응을 채점합니다.
점검 대상은 두 개입니다: door(문, 이상 없음), box(상자, 쓰러짐).
"""
from __future__ import annotations

import rclpy
from hn_interfaces.msg import Event, InspectionDetection, TargetResult, WaypointEvent
from hn_interfaces.srv import AckEvent
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .node import EVENT

T = TargetResult


class FakeInputs(Node):
    def __init__(self):
        super().__init__("fake_inputs")
        self.pub_waypoint = self.create_publisher(WaypointEvent, "/sw/mission/waypoint_event", EVENT)
        self.pub_detection = self.create_publisher(InspectionDetection, "/ai/inspection/detection", EVENT)
        self.create_subscription(TargetResult, "/sw/inspection/target_result", self.on_result, EVENT)
        self.create_subscription(Event, "/sw/event/stream", self.on_event, EVENT)
        self.ack = self.create_client(AckEvent, "/sw/event/ack")
        self.mission = f"fake-{self.get_clock().now().nanoseconds}"   # 켤 때마다 새 임무
        self.results = {}   # 점검 대상 → 결과
        self.events = {}    # 이벤트 번호 → 확인됨 여부
        # (설명, 할 일, 맞는지 보는 법)
        self.steps = [
            ("두 대상에 도착", self.arrive,
             lambda: self.results == {"door": T.ARRIVED_UNCHECKED, "box": T.ARRIVED_UNCHECKED}),
            ("문은 이상 없음", lambda: self.detect("door", InspectionDetection.NORMAL, ""),
             lambda: self.results["door"] == T.CHECKED and not self.events),
            ("상자가 쓰러짐 → 알림 1건", lambda: self.detect("box", InspectionDetection.ANOMALY, "fallen_object"),
             lambda: self.results["box"] == T.CHECKED and list(self.events.values()) == [False]),
            ("같은 결과가 또 옴 → 그대로 1건", lambda: self.pub_detection.publish(self.last),
             lambda: list(self.events.values()) == [False]),
            ("운영자가 확인 누름", self.press_ack, lambda: list(self.events.values()) == [True]),
        ]
        self.step = -1
        self.fails = 0
        self.timer = self.create_timer(1.5, self.next)   # 1.5초마다 채점하고 다음 일로

    # ── 이벤트 노드가 보낸 것 적어 두기 ──
    def on_result(self, m: TargetResult):
        if m.mission_id == self.mission:
            self.results[m.target_id] = m.result

    def on_event(self, m: Event):
        if m.mission_id == self.mission:
            self.events[m.event_id] = m.acknowledged

    # ── 가짜 일 만들기 ──
    def arrive(self):
        self.pub_waypoint.publish(WaypointEvent(mission_id=self.mission, waypoint_id="W1",
                                                target_ids=["door", "box"], arrived=True))

    def detect(self, target, result, anomaly):
        m = InspectionDetection(mission_id=self.mission, target_id=target, result=result,
                                anomaly_type=anomaly, confidence=0.9, detector="fake")
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "pair360_map"
        self.last = m
        self.pub_detection.publish(m)

    def press_ack(self):
        self.ack.call_async(AckEvent.Request(request_id="fake-1", client_id="fake_app",
                                             event_id=next(iter(self.events), "")))

    # ── 채점하고 다음으로 ──
    def next(self):
        if self.step < 0 and not self.ack.service_is_ready():
            self.get_logger().info("이벤트 노드를 기다리는 중...")
            return
        if self.step >= 0:
            name, _, check = self.steps[self.step]
            ok = bool(check())
            self.fails += not ok
            self.get_logger().info(f"[{'성공' if ok else '실패'}] {name}")
        self.step += 1
        if self.step == len(self.steps):
            self.get_logger().info("모두 통과했습니다" if self.fails == 0 else f"{self.fails}개 실패했습니다")
            self.timer.cancel()
            return
        self.steps[self.step][1]()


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
