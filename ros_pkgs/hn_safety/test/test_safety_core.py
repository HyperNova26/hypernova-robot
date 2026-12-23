# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""SafetyCore 시험. ROS 없이 돕니다: pytest ros_pkgs/hn_safety/test

묶음 (시험 이름이 곧 규칙)
  1. 정상      : test_passes_command_when_safe
  2. 명령 문제 : test_stops_when_command_stale, test_stops_on_stop_flag
  3. 걷기 상태 : test_unknown_locomotion_stops, test_locomotion_stale_stops, test_tilting_stops
  4. 넘어짐    : test_fallen_stays_until_operator_resumes, test_resume_ignored_while_still_fallen
  5. 관절      : test_damp_when_joint_targets_stop
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from hn_safety.core import Cmd, SafetyCore  # noqa: E402

GO = Cmd(0.3, 0.0, 0.2, stop=False, mode="AUTO")


def ready(t=0.0):
    c = SafetyCore()
    c.on_locomotion("WALKING", t)
    c.on_cmd(GO, t)
    c.on_joint_targets(t)
    return c


def test_passes_command_when_safe():
    d = ready().step(0.05)
    assert d.allowed and (d.vx, d.vy, d.wz) == (0.3, 0.0, 0.2)
    assert d.joint_mode == "ACTIVE" and d.hazards == [] and d.reason == ""


def test_stops_when_command_stale():
    d = ready().step(0.2)  # 100 ms 넘게 명령 없음
    assert (d.vx, d.wz) == (0.0, 0.0) and d.reason == "SAFETY_CMD_TIMEOUT"


def test_stops_on_stop_flag():
    c = ready()
    c.on_cmd(Cmd(0.3, 0, 0, stop=True, mode="AUTO"), 0.0)
    assert c.step(0.01).vx == 0.0


def test_unknown_locomotion_stops():
    c = SafetyCore()
    c.on_cmd(GO, 0.0)
    d = c.step(0.01)
    assert not d.allowed and d.vx == 0.0 and d.hazards == [("STALE_INPUT", "ERROR")]
    assert d.joint_mode == "DAMP"  # 관절 목표도 안 왔음


def test_locomotion_stale_stops():
    c = ready()
    c.on_cmd(GO, 0.5)
    d = c.step(0.5)  # 걷기 상태가 300 ms 넘게 안 옴
    assert d.reason == "SAFETY_STALE_INPUT" and d.vx == 0.0


def test_tilting_stops():
    c = ready()
    c.on_locomotion("TILTING", 0.0)
    d = c.step(0.01)
    assert d.hazards == [("TILTING", "WARN")] and d.vx == 0.0 and not d.resumable
    assert d.joint_mode == "ACTIVE"  # 멈추되 힘은 빼지 않음(정책이 균형을 잡음)


def test_damp_when_joint_targets_stop():
    c = ready()
    c.on_cmd(GO, 0.2)
    c.on_locomotion("WALKING", 0.2)
    assert c.step(0.2).joint_mode == "DAMP"  # 정책 출력이 100 ms 넘게 끊김


def test_fallen_stays_until_operator_resumes():
    c = ready()
    c.on_locomotion("FALLEN", 0.0)
    assert not c.step(0.01).resumable          # 아직 넘어져 있음
    c.on_locomotion("STANDING", 0.02)           # 다시 섬(reset)
    d = c.step(0.03)
    assert not d.allowed and d.resumable        # 스스로 풀리지 않고 재개 가능만 됨 (R-12)
    c.on_cmd(Cmd(0, 0, 0, stop=True, mode="PAUSED"), 0.04)
    c.on_cmd(GO, 0.05)                          # 운영자 재개: PAUSED → AUTO
    d = c.step(0.06)
    assert d.allowed and d.vx == 0.3


def test_resume_ignored_while_still_fallen():
    c = ready()
    c.on_locomotion("FALLEN", 0.0)
    c.step(0.01)
    c.on_cmd(Cmd(0, 0, 0, stop=True, mode="PAUSED"), 0.02)
    c.on_cmd(GO, 0.03)
    assert not c.step(0.04).allowed
