# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""실행 환경·기록 관리 ROS 2 노드(뼈대). 저장은 core.py, 여기는 토픽 연결만 합니다.

받기: /sw/inspection/target_result (TargetResult), /sw/event/stream (Event), /sw/mission/status (MissionStatus)
요청: /sw/record/query (서비스 QueryRecord, 관제 앱)
"""
from __future__ import annotations

from pathlib import Path

import rclpy
from hn_interfaces.msg import CommandStatus, Event, MissionStatus, RunTarget, TargetResult
from hn_interfaces.srv import QueryRecord
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py import message_to_ordereddict, set_message_fields

from .core import RecordStore

# ── 배달 방식(QoS). 공용 QoS 파일이 생기면 그걸로 바꿉니다 ──
STATE = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL)
EVENT = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=20,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL)

# 임무 상태 번호 → 이름. 번호를 직접 쓰지 않고 hn_interfaces 상수에서 찾음
STATUS = {getattr(CommandStatus, n): n for n in
          ("NONE", "RECEIVED", "ACCEPTED", "EXECUTING", "HELD", "SUCCEEDED", "FAILED", "REJECTED", "CANCELED")}


class RecordNode(Node):
    def __init__(self):
        super().__init__("record")
        folder = Path(self.declare_parameter("record_dir", "~/hypernova-data/records").value).expanduser()
        run_target = self.declare_parameter("run_target", "MOCK").value
        if run_target not in ("MOCK", "SIM", "REAL"):
            raise ValueError(f"run_target은 MOCK, SIM, REAL 중 하나여야 합니다: {run_target}")
        self.store = RecordStore(folder, run_target)

        self.create_subscription(TargetResult, "/sw/inspection/target_result", self.on_target, EVENT)
        self.create_subscription(Event, "/sw/event/stream", self.on_event, EVENT)
        self.create_subscription(MissionStatus, "/sw/mission/status", self.on_status, STATE)
        self.create_service(QueryRecord, "/sw/record/query", self.on_query)
        self.get_logger().info(f"기록 폴더: {folder} (실행 대상 {run_target})")

    def write(self, what: str, add, *args):
        """저장하고 로그를 남깁니다. 디스크 문제로 저장에 실패해도 노드는 계속 돕니다."""
        try:
            if add(*args):
                self.get_logger().info(f"기록함: {what}")
        except OSError as e:
            self.get_logger().error(f"저장 실패: {what} ({e})")

    # ── 받아서 적기 ──
    def on_target(self, m: TargetResult):
        self.write(f"점검 결과 {m.target_id}", self.store.add_target, m.mission_id, message_to_ordereddict(m))

    def on_event(self, m: Event):
        what = f"이상 알림 {m.type}{' (확인됨)' if m.acknowledged else ''}"
        self.write(what, self.store.add_event, m.mission_id, message_to_ordereddict(m))

    def on_status(self, m: MissionStatus):
        name = STATUS.get(m.status.value, "UNKNOWN")
        self.write(f"임무 상태 {name}", self.store.set_status, m.mission_id, name, message_to_ordereddict(m.reason))

    # ── 물어보면 답하기 ──
    def on_query(self, req: QueryRecord.Request, res: QueryRecord.Response) -> QueryRecord.Response:
        record = self.store.get(req.mission_id)
        res.found = record is not None
        if record is None:
            # 이 양식에는 실패 사유 칸이 따로 없어서 end_reason에 넣음
            res.end_reason.code, res.end_reason.message = "RECORD_NOT_FOUND", f"없는 임무입니다: {req.mission_id}"
            return res
        res.run_target.value = getattr(RunTarget, record["run_target"])
        for values in record["targets"].values():
            m = TargetResult()
            set_message_fields(m, values)
            res.targets.append(m)
        for values in record["events"].values():
            m = Event()
            set_message_fields(m, values)
            res.events.append(m)
        set_message_fields(res.end_reason, record["end_reason"])
        return res


def main():
    rclpy.init()
    node = RecordNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
