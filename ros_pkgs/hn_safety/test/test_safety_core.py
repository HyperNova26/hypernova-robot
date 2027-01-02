# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""SafetyCore 시험. ROS 없이 돕니다: pytest ros_pkgs/hn_safety/test

묶음 (시험 이름이 곧 규칙)
  1. 정상      : test_passes_command_when_safe
  2. 명령 문제 : test_stops_when_command_stale, test_stops_on_stop_flag
  3. 걷기 상태 : test_unknown_locomotion_stops, test_locomotion_stale_stops, test_tilting_stops
  4. 넘어짐    : test_fallen_stays_until_operator_resumes, test_resume_ignored_while_still_fallen
  5. 관절      : test_damp_when_joint_targets_stop
  6. 장치      : test_estop_stops_and_damps, test_mcu_link_loss_stops, test_motor_fault_stops, test_device_stale_stops
  7. 로봇 상태 : test_robot_state_stale_stops, test_stop_confirmed_after_still, test_stalled_after_3s
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from hn_safety.core import Cmd, Device, SafetyCore  # noqa: E402

GO = Cmd(0.3, 0.0, 0.2, stop=False, mode="AUTO")
OK_DEVICE = Device(estop=False, link="CONNECTED", motor_fault=False, emergency=False)


def feed(c, t, loco="WALKING", cmd=GO, device=OK_DEVICE, speed=(0.3, 0.2)):
    """한 시점에 모든 입력이 정상으로 들어온 상황. 필요한 것만 바꿔서 씀."""
    c.on_locomotion(loco, t)
    c.on_cmd(cmd, t)
    c.on_joint_targets(t)
    c.on_device(device, t)
    c.on_robot_state(speed[0], speed[1], True, t)


def ready(t=0.0):
    c = SafetyCore()
    feed(c, t)
    return c


# ── 1. 정상 ──
def test_passes_command_when_safe():
    d = ready().step(0.05)
    assert d.allowed and (d.vx, d.vy, d.wz) == (0.3, 0.0, 0.2)
    assert d.joint_mode == "ACTIVE" and d.hazards == [] and d.reason == ""


# ── 2. 명령 문제 ──
def test_stops_when_command_stale():
    c = ready()
    c.on_locomotion("WALKING", 0.2)
    c.on_device(OK_DEVICE, 0.2)
    c.on_robot_state(0.3, 0.2, True, 0.2)
    d = c.step(0.2)  # 명령만 100 ms 넘게 없음
    assert (d.vx, d.wz) == (0.0, 0.0) and d.reason == "SAFETY_CMD_TIMEOUT"


def test_stops_on_stop_flag():
    c = ready()
    c.on_cmd(Cmd(0.3, 0, 0, stop=True, mode="AUTO"), 0.0)
    assert c.step(0.01).vx == 0.0


# ── 3. 걷기 상태 ──
def test_unknown_locomotion_stops():
    c = SafetyCore()
    c.on_cmd(GO, 0.0)
    d = c.step(0.01)
    assert not d.allowed and d.vx == 0.0 and d.hazards == [("STALE_INPUT", "ERROR")]
    assert d.joint_mode == "DAMP"  # 관절 목표도 안 왔음


def test_locomotion_stale_stops():
    c = ready()
    feed(c, 0.5)
    c.on_locomotion("WALKING", 0.0)  # 걷기 상태만 옛날 것
    d = c.step(0.5)
    assert d.reason == "SAFETY_STALE_INPUT" and d.vx == 0.0


def test_tilting_stops():
    c = ready()
    c.on_locomotion("TILTING", 0.0)
    d = c.step(0.01)
    assert d.hazards == [("TILTING", "WARN")] and d.vx == 0.0 and not d.resumable
    assert d.joint_mode == "ACTIVE"  # 멈추되 힘은 빼지 않음(정책이 균형을 잡음)


# ── 4. 넘어짐 ──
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


# ── 5. 관절 ──
def test_damp_when_joint_targets_stop():
    c = ready()
    feed(c, 0.2)
    c.t_targets = 0.0                           # 관절 목표만 옛날 것
    assert c.step(0.2).joint_mode == "DAMP"     # 정책 출력이 100 ms 넘게 끊김


# ── 6. 장치 ──
def test_estop_stops_and_damps():
    c = ready()
    c.on_device(Device(estop=True, link="CONNECTED", motor_fault=False, emergency=False), 0.0)
    d = c.step(0.01)
    assert ("ESTOP", "CRITICAL") in d.hazards and d.vx == 0.0 and d.joint_mode == "DAMP"
    assert d.reason == "SAFETY_ESTOP"


def test_mcu_link_loss_stops():
    c = ready()
    c.on_device(Device(estop=False, link="DISCONNECTED", motor_fault=False, emergency=False), 0.0)
    d = c.step(0.01)
    assert d.hazards == [("MCU_LINK_LOSS", "ERROR")] and d.vx == 0.0 and d.joint_mode == "DAMP"


def test_motor_fault_stops():
    c = ready()
    c.on_device(Device(estop=False, link="CONNECTED", motor_fault=True, emergency=False), 0.0)
    d = c.step(0.01)
    assert d.hazards == [("DEVICE_FAULT", "ERROR")] and d.joint_mode == "DAMP"


def test_device_stale_stops():
    c = ready()
    feed(c, 0.5)
    c.t_device = 0.0                            # 장치 상태만 300 ms 넘게 안 옴
    d = c.step(0.5)
    assert d.hazards == [("STALE_INPUT", "ERROR")] and d.vx == 0.0


# ── 7. 로봇 상태 ──
def test_robot_state_stale_stops():
    c = ready()
    feed(c, 0.3)
    c.t_state = 0.0                             # 로봇 상태만 200 ms 넘게 안 옴
    d = c.step(0.3)
    assert d.hazards == [("STALE_INPUT", "ERROR")] and d.vx == 0.0


def test_stop_confirmed_after_still():
    c = ready()
    for i in range(40):                         # 0.8초 동안 실제 속도 0
        t = i * 0.02
        feed(c, t, cmd=Cmd(0, 0, 0, stop=True, mode="PAUSED"), speed=(0.0, 0.0))
        d = c.step(t)
        assert d.stop_confirmed == (t >= 0.5)


def test_stalled_after_3s():
    c = ready()
    for i in range(160):                        # 3.2초 동안 0.3 m/s 명령인데 실제 0
        t = i * 0.02
        feed(c, t, speed=(0.0, 0.0))
        d = c.step(t)
    assert ("STALLED", "WARN") in d.hazards and d.vx == 0.0
