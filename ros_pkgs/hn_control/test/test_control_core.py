# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""ControlCore 시험. ROS 없이 돕니다: python3 -m pytest ros_pkgs/hn_control/test"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from hn_control.core import ZERO, ControlCore  # noqa: E402

NAV, JOY = (0.3, 0.0, 0.2), (0.1, 0.0, 0.0)


def feed(c, now=0.0, deadman=True, client="app"):
    c.on_nav(NAV, now)
    c.on_teleop(JOY, deadman, client, now)


def test_idle_stops():
    c = ControlCore()
    feed(c)
    s = c.select(0.0)
    assert s.speed == ZERO and s.stop and s.mode == "IDLE"


def test_picks_only_current_mode():
    c = ControlCore()
    assert c.request("AUTO", "app")
    feed(c)
    assert c.select(0.0).speed == NAV
    assert c.request("TELEOP", "app")
    feed(c)
    assert c.select(0.0).speed == JOY


def test_old_command_dropped_on_mode_change():
    c = ControlCore()
    c.request("AUTO", "app")
    feed(c)
    c.request("STOP", "app")
    c.request("AUTO", "app")
    assert c.select(0.0).speed == ZERO


def test_input_timeout():
    c = ControlCore()
    c.request("AUTO", "app")
    feed(c, now=1.0)
    assert c.select(1.1).speed == NAV
    assert c.select(1.3).speed == ZERO


def test_deadman_and_other_app():
    c = ControlCore()
    c.request("TELEOP", "app")
    feed(c)
    feed(c, client="other")
    assert c.select(0.0).speed == JOY
    feed(c, deadman=False)
    assert c.select(0.0).speed == ZERO


def test_nan_is_zero():
    c = ControlCore()
    c.request("AUTO", "app")
    c.on_nav((float("nan"), 0.0, 0.0), 0.0)
    assert c.select(0.0).speed == ZERO


def test_pause_blocks_auto_until_stop():
    c = ControlCore()
    assert not c.request("PAUSE", "app")
    c.request("AUTO", "app")
    assert c.request("PAUSE", "app") and c.select(0.0).stop
    assert not c.request("AUTO", "app") and not c.request("RESUME", "app")
    assert c.mode == "PAUSED"
    assert c.request("STOP", "app") and c.request("AUTO", "app")
