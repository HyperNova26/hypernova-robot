# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""MissionCore 시험. ROS 없이 돕니다: pytest ros_pkgs/hn_mission/test

묶음
  1. 경로 제출 : 정상, 경유점 없음, 지도 다름, 같은 요청 다시 옴
  2. 경로 승인 : 정상, 제출 안 한 경로, revision 다름
  3. 배터리    : 거리 계산, 팀장 예시(60 % 필요 → 70 % 이상 출발), 배터리 모름
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from hn_mission.core import MissionCore, Route  # noqa: E402

ROUTE = Route("A", 1, "nav2_v3", "abc", [("w1", 3.0, 4.0), ("w2", 3.0, 0.0)])


def core():
    c = MissionCore()
    c.set_map("nav2_v3", "abc")
    return c


# ── 1. 경로 제출 ──
def test_submit_ok():
    assert core().submit("r1", ROUTE).status == "ACCEPTED"


def test_submit_without_waypoints():
    r = core().submit("r1", Route("A", 1, "nav2_v3", "abc", []))
    assert r.status == "REJECTED" and r.reason == "MISSION_ROUTE_UNREACHABLE"


def test_submit_map_mismatch():
    r = core().submit("r1", Route("A", 1, "nav2_v3", "다른버전", ROUTE.waypoints))
    assert r.status == "REJECTED" and r.reason == "MISSION_MAP_MISMATCH"


def test_same_request_handled_once():
    c = core()
    first = c.submit("r1", ROUTE)
    c.set_map("다른지도", "x")                         # 상황이 바뀌어도
    assert c.submit("r1", ROUTE) is first              # 같은 request_id는 처음 응답 그대로 (R-16)


# ── 2. 경로 승인 ──
def test_approve_ok():
    c = core()
    c.submit("r1", ROUTE)
    r = c.approve("r2", "A", 1)
    assert r.status == "ACCEPTED" and r.mission_id == "A-r1" and c.mission is ROUTE


def test_approve_unknown_route():
    assert core().approve("r2", "없음", 1).reason == "MISSION_ROUTE_NOT_APPROVED"


def test_approve_old_revision():
    c = core()
    c.submit("r1", ROUTE)
    r = c.approve("r2", "A", 0)
    assert r.status == "REJECTED" and r.reason == "MISSION_REVISION_MISMATCH" and c.mission is None


# ── 3. 배터리 ──
def test_route_length_round_trip():
    c = core()
    assert c.route_length_m((0.0, 0.0), ROUTE) == 5 + 4 + 3   # (0,0)→(3,4)→(3,0)→(0,0)


def test_battery_team_lead_example():
    # 예상 소모량 50 % + 여유분 10 %p = 60 % 필요하게 만든 경우
    c = MissionCore(battery_per_min=0.5 / (12 / 0.3 / 60), margin=0.10, speed_mps=0.3)
    c.set_map("nav2_v3", "abc")
    c.submit("r1", ROUTE)
    c.approve("r2", "A", 1)
    ok, need, _ = c.battery_check((0.0, 0.0), 0.61, True)
    assert ok and math.isclose(need, 0.60)
    ok, _, reason = c.battery_check((0.0, 0.0), 0.59, True)
    assert not ok and reason == "MISSION_BATTERY_INSUFFICIENT"


def test_battery_unknown_rejects():
    c = core()
    c.submit("r1", ROUTE)
    c.approve("r2", "A", 1)
    assert c.battery_check((0.0, 0.0), 0.9, False)[0] is False   # 배터리 값이 VALID가 아님
    assert c.battery_check(None, 0.9, True)[0] is False          # 위치 모름


def test_battery_without_mission():
    assert core().battery_check((0.0, 0.0), 1.0, True)[2] == "MISSION_ROUTE_NOT_APPROVED"
