# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""임무·경로 관리 판단(뼈대). 경로 제출·승인과 출발 전 배터리 판단만 합니다. ROS 없이 시험할 수 있습니다.

기준: docs/interfaces/sw-contract.md (IF-01, 배터리 판단 R-15, 사유 코드 MISSION_*). 숫자는 모두 임시값.

묶음
  1. 데이터 양식 : 경로(Route), 처리 결과(Result)
  2. 판단기      : MissionCore
     2-1. 기억장치 : 현재 지도, 받은 경로, 승인된 임무, 처리한 요청
     2-2. 경로 제출 : submit (SubmitRoute)
     2-3. 경로 승인 : approve (ApproveRoute)
     2-4. 배터리    : route_length_m, battery_check (R-15)
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


# ── 1. 데이터 양식 ────────────────────────────────────────────
@dataclass
class Route:
    """관제 앱이 그린 경로 (Route.msg를 옮긴 것). 경유점은 (id, x, y), 지도 좌표 m."""
    route_id: str
    revision: int
    map_id: str
    map_version: str
    waypoints: List[Tuple[str, float, float]] = field(default_factory=list)


@dataclass
class Result:
    """서비스 응답 하나. status는 CommandStatus 이름(ACCEPTED, REJECTED)."""
    status: str
    reason: str = ""        # 사유 코드 (예: MISSION_MAP_MISMATCH)
    message: str = ""       # 화면 표시용
    mission_id: str = ""


# ── 2. 판단기 ────────────────────────────────────────────────
class MissionCore:
    # ── 2-1. 기억장치 ──
    def __init__(self, battery_per_min: float = 0.005, margin: float = 0.10, speed_mps: float = 0.3,
                 round_trip: bool = True):
        # 배터리 판단(R-15) 임시값: 분당 소모(0~1, 0.005 = 0.5 %/분), 여유분(10 %p), 계획 속도(m/s), 왕복 여부
        self.battery_per_min, self.margin, self.speed_mps, self.round_trip = battery_per_min, margin, speed_mps, round_trip
        self.map: Optional[Tuple[str, str]] = None      # 지금 쓰는 지도 (ID, 버전). 지도관리 /sw/map/info
        self.routes: Dict[str, Route] = {}              # route_id → 최신 경로
        self.mission: Optional[Route] = None            # 승인된 임무의 경로
        self.mission_id = ""
        self.done: Dict[str, Result] = {}               # request_id → 응답. 같은 요청이 다시 오면 그대로 돌려줌 (R-16)

    def set_map(self, map_id: str, map_version: str) -> None:
        self.map = (map_id, map_version)

    # ── 2-2. 경로 제출 ──
    def submit(self, request_id: str, route: Route) -> Result:
        if request_id in self.done:
            return self.done[request_id]
        if not route.waypoints:
            r = Result("REJECTED", "MISSION_ROUTE_UNREACHABLE", "경유점이 없습니다")
        elif self.map is None or (route.map_id, route.map_version) != self.map:
            r = Result("REJECTED", "MISSION_MAP_MISMATCH", f"경로 지도 {route.map_id}/{route.map_version}, 현재 지도 {self.map}")
        else:
            # shortcut: 경로 보정(통행 불가 구간 고치기, IF-15)은 없음, 받은 경로를 그대로 승인 대기로 둠. Nav2 경로 계획과 합의 후 추가
            self.routes[route.route_id] = route
            r = Result("ACCEPTED")
        self.done[request_id] = r
        return r

    # ── 2-3. 경로 승인 ──
    def approve(self, request_id: str, route_id: str, revision: int) -> Result:
        if request_id in self.done:
            return self.done[request_id]
        route = self.routes.get(route_id)
        if route is None:
            r = Result("REJECTED", "MISSION_ROUTE_NOT_APPROVED", f"제출되지 않은 경로: {route_id}")
        elif route.revision != revision:
            r = Result("REJECTED", "MISSION_REVISION_MISMATCH", f"최신 revision은 {route.revision}입니다 (R-05)")
        else:
            self.mission, self.mission_id = route, f"{route_id}-r{revision}"
            r = Result("ACCEPTED", mission_id=self.mission_id)
        self.done[request_id] = r
        return r

    # ── 2-4. 배터리 (R-15) ──
    def route_length_m(self, start_xy: Tuple[float, float], route: Route) -> float:
        """지금 위치 → 경유점 순서대로 (→ 왕복이면 지금 위치로 돌아옴)의 직선 거리 합."""
        pts = [start_xy] + [(x, y) for _, x, y in route.waypoints] + ([start_xy] if self.round_trip else [])
        # shortcut: 직선 거리라 실제 경로(Nav2 계획)보다 짧게 나옴, Nav2 경로 길이를 받을 수 있게 되면 교체
        return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))

    def battery_check(self, start_xy: Optional[Tuple[float, float]], battery: float, valid: bool) -> Tuple[bool, float, str]:
        """출발해도 되나. (가능 여부, 필요한 배터리 0~1, 사유 코드). 승인된 임무가 없으면 판단하지 않음."""
        if self.mission is None:
            return False, math.nan, "MISSION_ROUTE_NOT_APPROVED"
        if not valid or start_xy is None or math.isnan(battery):
            return False, math.nan, "MISSION_BATTERY_INSUFFICIENT"   # 배터리·위치를 모르면 출발 못 함
        minutes = self.route_length_m(start_xy, self.mission) / self.speed_mps / 60.0
        need = self.battery_per_min * minutes + self.margin           # 예상 소모량 + 여유분
        return battery >= need, need, ("" if battery >= need else "MISSION_BATTERY_INSUFFICIENT")
