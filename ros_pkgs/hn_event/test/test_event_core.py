# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""EventCore 시험. ROS 없이 돕니다: python3 -m pytest ros_pkgs/hn_event/test"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from hn_event.core import EventCore  # noqa: E402

T0, T1 = (1, 0), (2, 0)   # 촬영 시각


def test_arrive_then_normal():
    c = EventCore()
    assert c.on_waypoint("m", ["a", "b"], True) == ["a", "b"]
    assert c.on_waypoint("m", ["a"], True) == []          # 같은 알림은 다시 안 보냄
    assert c.on_detection("m", "a", "NORMAL", "", T0) == (True, None)
    assert c.results == {("m", "a"): "CHECKED", ("m", "b"): "ARRIVED_UNCHECKED"}


def test_checked_is_not_undone():
    c = EventCore()
    c.on_detection("m", "a", "NORMAL", "", T0)
    assert c.on_waypoint("m", ["a"], True) == [] and c.on_waypoint("m", ["a"], False) == []
    assert c.results[("m", "a")] == "CHECKED"


def test_skipped_waypoint():
    c = EventCore()
    assert c.on_waypoint("m", ["a"], False) == ["a"]
    assert c.results[("m", "a")] == "UNVISITED"
    assert c.on_waypoint("m", ["a"], True) == ["a"]       # 나중에 도착하면 바뀜
    assert c.on_waypoint("m", ["a"], False) == []         # 도착한 기록은 안 지움


def test_unknown_is_not_checked():
    c = EventCore()
    c.on_waypoint("m", ["a"], True)
    assert c.on_detection("m", "a", "UNKNOWN", "", T0) == (False, None)
    assert c.results[("m", "a")] == "ARRIVED_UNCHECKED"


def test_same_detection_is_one_event():
    c = EventCore()
    _, e = c.on_detection("m", "a", "ANOMALY", "door_open", T0)
    assert e is not None
    assert c.on_detection("m", "a", "ANOMALY", "door_open", T0) == (False, None)
    _, e2 = c.on_detection("m", "a", "ANOMALY", "door_open", T1)   # 다른 때 찍힌 것은 다른 이벤트
    assert e2 is not None and len(c.events) == 2


def test_anomaly_outside_targets():
    c = EventCore()
    checked, e = c.on_detection("m", "", "ANOMALY", "fallen_object", T0)
    assert not checked and e is not None and c.results == {}


def test_acknowledge():
    c = EventCore()
    _, e = c.on_detection("m", "a", "ANOMALY", "door_open", T0)
    assert c.acknowledge("없음") is None
    assert c.acknowledge(e.event_id).acknowledged
