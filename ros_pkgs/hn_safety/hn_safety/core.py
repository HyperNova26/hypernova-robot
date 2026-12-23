# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""안전 위협 관리 판단(뼈대). ROS 없이 시험할 수 있게 이름(문자열)으로만 다룹니다.

메시지 번호는 node.py가 hn_interfaces 상수 이름으로 바꿉니다. 번호가 바뀌어도(예: Hazard.SEVERITY) 이 파일은 그대로입니다.
기준: docs/interfaces/sw-contract.md (시간 기준은 모두 임시값).

묶음
  1. 기준 목록      : 정상으로 치는 걷기 상태, 움직이는 모드
  2. 데이터 양식    : 받은 명령(Cmd), 판단 결과(Decision)
  3. 판단기         : SafetyCore
     3-1. 기억장치  : 마지막으로 받은 값과 받은 시각
     3-2. 받기      : on_cmd, on_locomotion, on_joint_targets
     3-3. 판단      : step (node가 초당 50번 부름)
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, Tuple

# ── 1. 기준 목록 ──────────────────────────────────────────────
LOCO_OK = ("STANDING", "WALKING")   # LocomotionStatus.CODE_* 중 이동해도 되는 상태(서 있음, 걷는 중)
MOVING_MODES = ("AUTO", "TELEOP")   # ControlMode 중 로봇이 움직이는 모드(자동, 조종)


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


# ── 3. 판단기 ────────────────────────────────────────────────
class SafetyCore:
    # ── 3-1. 기억장치 ──
    def __init__(self, cmd_timeout: float = 0.1, loco_timeout: float = 0.3, targets_timeout: float = 0.1):
        # 끊김 기준(초). 계약 문서 시간 기준 표의 임시값: 50 Hz 5번, 10 Hz 3번, 50 Hz 5번
        self.cmd_timeout = cmd_timeout
        self.loco_timeout = loco_timeout
        self.targets_timeout = targets_timeout
        # 마지막으로 받은 값과 받은 시각. 시각은 "얼마나 오래 안 왔나"를 재는 데 씀. 처음엔 아주 옛날(-1e9)
        self.cmd: Optional[Cmd] = None
        self.t_cmd = -1e9
        self.loco: Optional[str] = None      # 걷기 상태 이름 (LocomotionStatus.CODE_ 이름)
        self.t_loco = -1e9
        self.t_targets = -1e9                # 관절 목표는 내용은 node가 들고, 여기선 받은 시각만 봄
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

    # ── 3-3. 판단 (node가 초당 50번 부름) ──
    def step(self, now: float) -> Decision:
        # (1) 위험 목록 만들기
        hazards: List[Tuple[str, str]] = []
        loco_fresh = self.loco is not None and now - self.t_loco <= self.loco_timeout
        if not loco_fresh or self.loco == "STALE_INPUT":
            hazards.append(("STALE_INPUT", "ERROR"))   # 걷기 상태를 모름 → 모르면 멈춤
        elif self.loco == "TILTING":
            hazards.append(("TILTING", "WARN"))        # 35° 넘게 기움(AI팀 기준). 넘어지진 않았지만 멈춤
        if self.fallen_latched:
            hazards.append(("FALLEN", "ERROR"))

        # (2) 재개 가능? 남은 위험이 "운영자 재개를 기다리는 넘어짐" 하나뿐이고 지금은 서 있거나 걷는 중
        self._resumable = hazards == [("FALLEN", "ERROR")] and self.loco in LOCO_OK

        # (3) 움직여도 되나? 위험이 하나도 없어야 함
        allowed = not hazards
        cmd_fresh = self.cmd is not None and now - self.t_cmd <= self.cmd_timeout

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

        # (6) 관절 모드
        # 위험해도 관절은 정책을 계속 따릅니다. 속도 0을 받은 정책이 균형을 잡아야 하고, 힘을 빼면(DAMP) 기운 로봇이 쓰러집니다.
        # DAMP는 정책 출력이 끊겼을 때만 (sw-contract.md 시간 기준)
        # shortcut: 관절 범위 검사(R-09)·E-stop·장치 고장 시 DAMP/CUT은 아직 없음, 해당 입력이 생기면 여기서 막기
        targets_fresh = now - self.t_targets <= self.targets_timeout
        joint_mode = "ACTIVE" if targets_fresh else "DAMP"
        return Decision(allowed, vx, vy, wz, hazards, reason, self._resumable, joint_mode)
