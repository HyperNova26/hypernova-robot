# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""지도관리 ROS 2 노드(뼈대). 검사는 core.py, 여기는 서비스·토픽 연결만 합니다.

받기: /ai/map/register (서비스 RegisterMap, AICV가 지도 폴더를 넘김. 형식은 AICV 확인 전)
내기: /sw/map/info (MapInfo, STATE, 변경 시) → 관제 앱, 임무경로관리
2D 격자 지도(/map)는 Nav2 map server가 냅니다. 지도관리는 /map을 내지 않습니다(MapInfo.msg 주석).

묶음
  1. 배달 방식(QoS) : STATE
  2. 노드           : MapNode
     2-1. 준비      : 파라미터, 서비스, 보낼 토픽, 시작할 때 지도 등록(선택)
     2-2. 등록      : 서비스 요청 → core 검사 → 성공하면 지도 정보 보내기
  3. 실행 시작점    : main (ros2 run hn_map map_node)
"""
from __future__ import annotations

import rclpy
from rclpy.executors import ExternalShutdownException
from hn_interfaces.msg import MapInfo
from hn_interfaces.srv import RegisterMap
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from .core import register_package

# ── 1. 배달 방식(QoS) ─────────────────────────────────────────
# STATE: 마지막 1개를 보관해서, 나중에 켜진 앱도 지금 지도 정보를 바로 받음
STATE = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL)


# ── 2. 노드 ──────────────────────────────────────────────────
class MapNode(Node):
    # ── 2-1. 준비 ──
    def __init__(self):
        super().__init__("map_manager")
        # 지도 좌표 이름(ADR-0006 Proposed). 시작할 때 등록할 지도 폴더(비우면 서비스로 받을 때까지 기다림)
        self.frame_id = self.declare_parameter("frame_id", "pair360_map").value
        initial = self.declare_parameter("initial_map_dir", "").value

        self.pub_info = self.create_publisher(MapInfo, "/sw/map/info", STATE)            # → 앱, 임무경로관리
        self.create_service(RegisterMap, "/ai/map/register", self.on_register)           # ← AICV
        if initial:
            r = self.register(initial)
            self.get_logger().info(f"시작 지도 등록: {initial} → {r.success} {r.reason_message}")

    # ── 2-2. 등록 ──
    def on_register(self, req: RegisterMap.Request, res: RegisterMap.Response) -> RegisterMap.Response:
        r = self.register(req.package_path)
        res.success, res.map_id, res.map_version = r.success, r.map_id, r.map_version
        res.reason_code, res.reason_message = r.reason_code, r.reason_message
        return res

    def register(self, path: str):
        r = register_package(path)   # 검사는 core에 맡김
        if r.success:                # 실패하면 지금 쓰던 지도를 그대로 둠
            m = MapInfo()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = self.frame_id
            m.map_id, m.map_version = r.map_id, r.map_version
            # shortcut: image_url·금지 구역·점검 대상은 비워 둠, 지도 패키지 형식(IF-24)이 정해지면 채우기
            self.pub_info.publish(m)
        return r


# ── 3. 실행 시작점 ────────────────────────────────────────────
def main():
    rclpy.init()
    node = MapNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C로 끌 때
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
