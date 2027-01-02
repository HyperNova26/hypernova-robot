# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""안전 위협 관리 판단(뼈대). ROS 없이 시험할 수 있게 이름(문자열)으로만 다룹니다.

메시지 번호는 node.py가 hn_interfaces 상수 이름으로 바꿉니다. 번호가 바뀌어도(예: Hazard.SEVERITY) 이 파일은 그대로입니다.
기준: docs/interfaces/sw-contract.md (시간 기준은 모두 임시값).

묶음
  1. 기준 목록      : 정상으로 치는 걷기 상태, 움직이는 모드
  2. 데이터 양식    : 받은 명령(Cmd), 장치 상태(Device), 판단 결과(Decision)
  3. 판단기         : SafetyCore
     3-1. 기억장치  : 마지막으로 받은 값과 받은 시각
     3-2. 받기      : on_cmd, on_locomotion, on_joint_targets, on_device, on_robot_state
     3-3. 판단      : step (node가 초당 50번 부름)
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

# ── 1. 기준 목록 ──────────────────────────────────────────────
LOCO_OK = ("STANDING", "WALKING")   # LocomotionStatus.CODE_* 중 이동해도 되는 상태(서 있음, 걷는 중)
MOVING_MODES = ("AUTO", "TELEOP")   # ControlMode 중 로봇이 움직이는 모드(자동, 조종)
# 장치 문제: 이 위험이 있으면 관절도 힘을 뺌(DAMP). 모터·MCU를 믿을 수 없거나 사람이 비상 정지를 눌렀기 때문
DEVICE_HAZARDS = ("ESTOP", "MCU_LINK_LOSS", "DEVICE_FAULT")


# ── 2. 데이터 양식 ────────────────────────────────────────────
@dataclass
class Cmd:
    """제어권이 고른 이동 명령 (SelectedSafeCmd를 이름으로 옮긴 것)."""
    vx: float   # 앞(+)/뒤(-) m/s
    vy: float   # 왼쪽(+)/오른쪽(-) m/s
    wz: float   # 제자리 회전 rad/s
    stop: bool  # true면 속도와 상관없이 정지 요청
    mode: str   # ControlMode 이름 (IDLE, AUTO, TELEOP, PAUSED, ...)


@dataclass
class Device:
    """장치연동이 알려 준 장치 상태 (DeviceFault를 이름으로 옮긴 것)."""
    estop: bool          # 비상 정지 버튼 눌림
    link: str            # MCU 연결: "CONNECTED", "DISCONNECTED", "UNKNOWN"
    motor_fault: bool    # 모터 고장 코드 중 0이 아닌 게 하나라도 있음
    emergency: bool      # 긴급 오류


@dataclass
class Decision:
    """한 번 판단한 결과. node가 이걸 토픽 4개로 나눠 보냅니다."""
    allowed: bool                       # 안전상 이동 허용 (→ verdict.allowed, hazard.motion_blocked)
    vx: float                           # 내보낼 속도 (→ /cmd_vel)
    vy: float
    wz: float
    hazards: List[Tuple[str, str]] = field(default_factory=list)  # (Hazard.TYPE_ 이름, Hazard.SEVERITY_ 이름)
    reason: str = ""                    # sw-contract.md 사유 코드 (예: SAFETY_FALLEN)
    resumable: bool = False             # 운영자가 재개를 요청할 수 있음 (R-12). 앱의 [재개] 버튼
    joint_mode: str = "DAMP"            # JointCommand.MODE_ 이름 (ACTIVE: 정책 따라감, DAMP: 힘 빼고 멈춤)
    stop_confirmed: bool = False        # 실제 속도로 정지를 확인함 (IF-04)


# ── 3. 판단기 ────────────────────────────────────────────────
class SafetyCore:
    # ── 3-1. 기억장치 ──
    def __init__(self, cmd_timeout: float = 0.1, loco_timeout: float = 0.3, targets_timeout: float = 0.1,
                 device_timeout: float = 0.3, state_timeout: float = 0.2):
        # 끊김 기준(초). 계약 문서 시간 기준 표의 임시값: 50 Hz 5번, 10 Hz 3번, 50 Hz 5번, (표에 없음) 10 Hz 3번, 20 Hz 4번
        self.cmd_timeout = cmd_timeout
        self.loco_timeout = loco_timeout
        self.targets_timeout = targets_timeout
        self.device_timeout = device_timeout   # 장치 고장 끊김은 계약 표에 없어 다른 항목처럼 주기(10 Hz)의 3번으로 둠
        self.state_timeout = state_timeout
        # 정지 확인·정체 기준 (계약 문서 시간 기준 표, 임시값)
        self.still_lin, self.still_ang, self.still_s = 0.02, 0.05, 0.5   # 0.02 m/s, 0.05 rad/s 미만이 0.5 s
        self.stall_cmd, self.stall_s = 0.1, 3.0                          # 0.1 m/s 이상 명령인데 0.02 m/s 미만이 3 s
        # 마지막으로 받은 값과 받은 시각. 시각은 "얼마나 오래 안 왔나"를 재는 데 씀. 처음엔 아주 옛날(-1e9)
        self.cmd: Optional[Cmd] = None
        self.t_cmd = -1e9
        self.loco: Optional[str] = None      # 걷기 상태 이름 (LocomotionStatus.CODE_ 이름)
        self.t_loco = -1e9
        self.t_targets = -1e9                # 관절 목표는 내용은 node가 들고, 여기선 받은 시각만 봄
        self.device: Optional[Device] = None
        self.t_device = -1e9
        self.speed: Optional[Tuple[float, float]] = None   # 실제 속도 (직선 m/s, 회전 rad/s). 유효하지 않으면 None
        self.t_state = -1e9
        self.t_still_since: Optional[float] = None   # 실제로 멈춰 있기 시작한 시각
        self.t_stall_since: Optional[float] = None   # 명령은 있는데 안 움직이기 시작한 시각
        self.fallen_latched = False          # 넘어짐 기억. 운영자가 재개해야만 꺼짐
        self._resumable = False              # 직전 step의 재개 가능 여부 (on_cmd에서 씀)

    # ── 3-2. 받기 (메시지가 올 때마다 node가 부름) ──
    def on_cmd(self, cmd: Cmd, now: float) -> None:
        # 넘어짐은 운영자가 재개(PAUSED → AUTO/TELEOP)해야만 풉니다. 위험이 사라졌다고 스스로 풀지 않음 (R-12)
        # 재개 가능한 상태(_resumable)일 때만 받아 줌. 아직 넘어져 있으면 무시
        if self.cmd and self.cmd.mode == "PAUSED" and cmd.mode in MOVING_MODES and self._resumable:
            self.fallen_latched = False
        self.cmd, self.t_cmd = cmd, now

    def on_locomotion(self, code_name: str, now: float) -> None:
        self.loco, self.t_loco = code_name, now
        if code_name == "FALLEN":
            self.fallen_latched = True   # AI팀 상태가 나중에 풀려도 여기선 계속 기억

    def on_joint_targets(self, now: float) -> None:
        self.t_targets = now

    def on_device(self, device: Device, now: float) -> None:
        self.device, self.t_device = device, now

    def on_robot_state(self, lin_speed: float, ang_speed: float, valid: bool, now: float) -> None:
        # 속도가 유효하지 않으면(VALID 아님, NaN) 모르는 것으로 둠 → 정보 끊김으로 멈춤
        ok = valid and not (math.isnan(lin_speed) or math.isnan(ang_speed))
        self.speed = (abs(lin_speed), abs(ang_speed)) if ok else None
        self.t_state = now

    # ── 3-3. 판단 (node가 초당 50번 부름) ──
    def step(self, now: float) -> Decision:
        cmd_fresh = self.cmd is not None and now - self.t_cmd <= self.cmd_timeout
        speed = self.speed if now - self.t_state <= self.state_timeout else None   # 로봇 상태가 오래되면 모름

        # (1) 위험 목록 만들기
        hazards: List[Tuple[str, str]] = []
        # (1-a) 장치: 비상 정지, MCU 연결, 모터 고장. 장치 상태가 안 오면 비상 정지 여부도 모르니 멈춤
        dev = self.device if now - self.t_device <= self.device_timeout else None
        if dev is not None:
            if dev.estop:
                hazards.append(("ESTOP", "CRITICAL"))
            if dev.link != "CONNECTED":
                hazards.append(("MCU_LINK_LOSS", "ERROR"))       # 끊김 또는 아직 모름(UNKNOWN)
            if dev.emergency:
                hazards.append(("DEVICE_FAULT", "CRITICAL"))
            elif dev.motor_fault:
                hazards.append(("DEVICE_FAULT", "ERROR"))
        # (1-b) 걷기 상태(AI팀)·장치 상태·로봇 상태 중 하나라도 모르면 → 모르면 멈춤
        loco_fresh = self.loco is not None and now - self.t_loco <= self.loco_timeout
        if not loco_fresh or self.loco == "STALE_INPUT" or dev is None or speed is None:
            hazards.append(("STALE_INPUT", "ERROR"))
        elif self.loco == "TILTING":
            hazards.append(("TILTING", "WARN"))        # 35° 넘게 기움(AI팀 기준). 넘어지진 않았지만 멈춤
        if self.fallen_latched:
            hazards.append(("FALLEN", "ERROR"))
        # (1-c) 정체(R-10): 0.1 m/s 이상 가라는데 실제로 0.02 m/s 미만인 채로 3초
        commanding = cmd_fresh and not self.cmd.stop and math.hypot(self.cmd.vx, self.cmd.vy) >= self.stall_cmd
        if commanding and speed is not None and speed[0] < self.still_lin:
            self.t_stall_since = now if self.t_stall_since is None else self.t_stall_since
        else:
            self.t_stall_since = None
        if self.t_stall_since is not None and now - self.t_stall_since >= self.stall_s:
            hazards.append(("STALLED", "WARN"))

        # (2) 재개 가능? 남은 위험이 "운영자 재개를 기다리는 넘어짐" 하나뿐이고 지금은 서 있거나 걷는 중
        self._resumable = hazards == [("FALLEN", "ERROR")] and self.loco in LOCO_OK

        # (3) 움직여도 되나? 위험이 하나도 없어야 함
        allowed = not hazards

        # (4) 이유: 위험이 있으면 첫 번째 위험, 없는데 명령이 끊겼으면 명령 끊김
        if hazards:
            reason = "SAFETY_" + hazards[0][0]
        elif not cmd_fresh:
            reason = "SAFETY_CMD_TIMEOUT"
        else:
            reason = ""

        # (5) 내보낼 속도: 허용 + 명령이 제때 옴 + 정지 요청 아님 → 받은 그대로, 아니면 0
        go = allowed and cmd_fresh and not self.cmd.stop
        vx, vy, wz = (self.cmd.vx, self.cmd.vy, self.cmd.wz) if go else (0.0, 0.0, 0.0)

        # (6) 정지 확인: 실제 속도가 기준 미만인 채로 0.5초 (IF-04)
        if speed is not None and speed[0] < self.still_lin and speed[1] < self.still_ang:
            self.t_still_since = now if self.t_still_since is None else self.t_still_since
        else:
            self.t_still_since = None
        stop_confirmed = self.t_still_since is not None and now - self.t_still_since >= self.still_s

        # (7) 관절 모드
        # 위험해도 관절은 정책을 계속 따릅니다. 속도 0을 받은 정책이 균형을 잡아야 하고, 힘을 빼면(DAMP) 기운 로봇이 쓰러집니다.
        # 예외: 장치 문제(비상 정지, MCU 끊김, 모터 고장)와 정책 출력 끊김(sw-contract.md 시간 기준)은 DAMP
        # shortcut: 장치 문제 때 DAMP인지 CUT(토크 차단)인지는 장치연동·펌웨어팀 확인 전, 정해지면 여기서 바꾸기
        # shortcut: 관절 범위 검사(R-09)는 아직 없음, 관절 한계값을 정하면 여기서 막기
        targets_fresh = now - self.t_targets <= self.targets_timeout
        device_problem = any(t in DEVICE_HAZARDS for t, _ in hazards)
        joint_mode = "ACTIVE" if targets_fresh and not device_problem else "DAMP"
        return Decision(allowed, vx, vy, wz, hazards, reason, self._resumable, joint_mode, stop_confirmed)
