# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""혼자 시험하는 가짜 노드. 실제 로봇이 연결된 곳에서는 켜지 마세요.

이벤트·점검 노드와 임무경로관리인 척 순찰 한 번을 지어내서 보낸 뒤,
관제 앱인 척 "그 순찰 기록 줘"라고 물어보고 답이 맞는지 채점합니다.
"""
from __future__ import annotations

import rclpy
from hn_interfaces.msg import CommandStatus, Event, MissionStatus, RunTarget, TargetResult
from hn_interfaces.srv import QueryRecord
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .node import EVENT, STATE

T = TargetResult


class FakeInputs(Node):
    def __init__(self):
        super().__init__("fake_inputs")
        self.pub_target = self.create_publisher(TargetResult, "/sw/inspection/target_result", EVENT)
        self.pub_event = self.create_publisher(Event, "/sw/event/stream", EVENT)
        self.pub_status = self.create_publisher(MissionStatus, "/sw/mission/status", STATE)
        self.client = self.create_client(QueryRecord, "/sw/record/query")
        self.mission = f"fake-{self.get_clock().now().nanoseconds}"   # 켤 때마다 새 임무
        # (설명, 할 일, 물어볼 임무, 답이 맞는지 보는 법)
        self.steps = [
            ("없는 임무를 물으면 '없다'고 답함", lambda: None, "no-such-mission",
             lambda r: not r.found and r.end_reason.code == "RECORD_NOT_FOUND"),
            ("점검 결과 2건을 기록함", self.send_targets, self.mission,
             lambda r: r.found and {t.target_id: t.result for t in r.targets}
             == {"door": T.CHECKED, "box": T.ARRIVED_UNCHECKED} and r.run_target.value == RunTarget.MOCK),
            ("이상 알림을 두 번 받아도 1건만 기록함", self.send_event_twice, self.mission,
             lambda r: [(e.event_id, e.type) for e in r.events] == [("e1", "fallen_object")]),
            ("임무가 끝난 이유를 기록함", self.finish, self.mission,
             lambda r: r.end_reason.code == "MISSION_WAYPOINT_SKIPPED"),
        ]
        self.step = 0
        self.fails = 0
        self.timer = self.create_timer(2.0, self.run_step)   # 2초마다 일을 하나 만들고 물어봄

    # ── 가짜 순찰 ──
    def send_targets(self):
        for target, result in (("door", T.CHECKED), ("box", T.ARRIVED_UNCHECKED)):
            self.pub_target.publish(TargetResult(mission_id=self.mission, target_id=target, result=result))

    def send_event_twice(self):
        for _ in range(2):
            self.pub_event.publish(Event(event_id="e1", mission_id=self.mission, type="fallen_object",
                                         source="inspection", confidence=0.9))

    def finish(self):
        m = MissionStatus(mission_id=self.mission, status=CommandStatus(value=CommandStatus.FAILED))
        m.reason.code, m.reason.message = "MISSION_WAYPOINT_SKIPPED", "경유점에 도착하지 못하고 넘어갔습니다"
        self.pub_status.publish(m)

    # ── 일 만들기 → 0.7초 뒤 물어보기 → 채점 ──
    def run_step(self):
        if not self.client.service_is_ready():
            self.get_logger().info("기록 노드를 기다리는 중...")
            return
        if self.step == len(self.steps):
            self.get_logger().info("모두 통과했습니다" if self.fails == 0 else f"{self.fails}개 실패했습니다")
            self.timer.cancel()
            return
        self.steps[self.step][1]()
        self.ask_timer = self.create_timer(0.7, self.ask)

    def ask(self):
        self.ask_timer.cancel()
        name, _, mission, check = self.steps[self.step]
        self.step += 1
        future = self.client.call_async(QueryRecord.Request(mission_id=mission))
        future.add_done_callback(lambda f: self.grade(name, check(f.result())))

    def grade(self, name, ok):
        self.fails += not ok
        self.get_logger().info(f"[{'성공' if ok else '실패'}] {name}")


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
