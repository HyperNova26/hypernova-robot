# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""제어권명령관리 판단(뼈대). 지금 모드에 맞는 이동 명령 하나만 고릅니다.

  AUTO   → 자동 주행(Nav2) 명령
  TELEOP → 조이스틱 명령
  그 밖  → 정지

기준: docs/interfaces/sw-contract.md (시간 기준은 임시값)
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

Speed = Tuple[float, float, float]   # (앞뒤 vx m/s, 옆 vy m/s, 회전 wz rad/s)
ZERO: Speed = (0.0, 0.0, 0.0)
MOVING_MODES = ("AUTO", "TELEOP")


@dataclass
class Selected:
    """고른 결과. node가 SelectedSafeCmd로 바꿔 보냅니다."""
    speed: Speed
    mode: str
    stop: bool   # true면 정지 요청


class ControlCore:
    def __init__(self, input_timeout: float = 0.2):
        self.input_timeout = input_timeout   # 명령이 이 시간(초) 넘게 안 오면 속도 0
        self.mode = "IDLE"                   # 켜지면 대기. 운영자가 요청해야 움직이는 모드가 됨
        self.owner = ""                      # 조종권을 가진 앱 이름
        self._clear_inputs()

    def _clear_inputs(self) -> None:
        self.nav: Optional[Speed] = None
        self.t_nav = 0.0
        self.teleop: Optional[Speed] = None
        self.t_teleop = 0.0

    # ── 명령 받기: 마지막 값과 받은 시각만 기억 ──
    def on_nav(self, speed: Speed, now: float) -> None:
        self.nav, self.t_nav = speed, now

    def on_teleop(self, speed: Speed, deadman: bool, client_id: str, now: float) -> None:
        if client_id != self.owner:          # 조종권이 없는 앱의 입력은 무시
            return
        # deadman: 조종 버튼을 누르고 있는지. 손을 떼면 바로 속도 0 (R-06)
        self.teleop, self.t_teleop = (speed if deadman else ZERO), now

    # ── 모드 바꾸기. 바꿀 수 없으면 False ──
    def request(self, name: str, client_id: str) -> bool:
        if name in ("STOP", "CANCEL"):
            new_mode = "IDLE"
        elif name == "PAUSE" and self.mode in MOVING_MODES:
            new_mode = "PAUSED"
        elif name in MOVING_MODES and self.mode != "PAUSED":   # 일시정지는 RESUME으로만 풀 수 있음
            new_mode = name
        else:                                                  # RESUME은 아직 없음
            return False
        if new_mode == "TELEOP":
            self.owner = client_id
        elif new_mode != "PAUSED":
            self.owner = ""
        self.mode = new_mode
        self._clear_inputs()                 # 이전 모드에서 받은 명령은 버림 (R-07)
        return True

    # ── 명령 고르기 (node가 초당 50번 부름) ──
    def select(self, now: float) -> Selected:
        if self.mode not in MOVING_MODES:
            return Selected(ZERO, self.mode, stop=True)
        speed, t = (self.nav, self.t_nav) if self.mode == "AUTO" else (self.teleop, self.t_teleop)
        fresh = speed is not None and now - t <= self.input_timeout
        if not fresh or not all(math.isfinite(v) for v in speed):   # 끊겼거나 이상한 값(NaN)이면 속도 0
            speed = ZERO
        return Selected(speed, self.mode, stop=False)
