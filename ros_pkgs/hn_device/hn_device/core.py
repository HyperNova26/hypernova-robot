# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""장치 연동 핵심 로직. ROS를 쓰지 않습니다(노드 없이 시험할 수 있게).

묶음
  1. 상수      : 기어비, MCU 모드
  2. 변환      : JointCommand 값 → MCU 프레임
  3. Mock MCU  : 실물 대신 명령을 받고 상태를 돌려줌(에코)
"""
from __future__ import annotations

from dataclasses import dataclass

# ── 1. 상수 ──────────────────────────────────────────────
GEAR_RATIO = 6.33        # GO-M8010-6. 관절 rad × 6.33 = 로터 rad (firmware/nucleo-g474-motor-test)
MCU_BRAKE = 0            # 펌웨어 go_m8010.h
MCU_FOC = 1

# JointCommand.mode → MCU mode. 목표를 따르는 건 HOLD·ACTIVE뿐
MODE_TO_MCU = {0: MCU_BRAKE,   # DAMP   감쇠 정지
               1: MCU_FOC,     # HOLD   현재 자세 유지
               2: MCU_BRAKE,   # CUT    토크 차단
               3: MCU_FOC}     # ACTIVE 관절 목표 추종


# ── 2. 변환 ──────────────────────────────────────────────
@dataclass
class JointFrame:
    """MCU 한 대에 보낼 값. 나중에 CAN FD 바이트로 포장합니다."""
    name: str
    mcu_mode: int
    rotor_rad: float
    rotor_vel: float


def to_frames(mode, names, positions, velocities) -> list[JointFrame]:
    """관절 목표를 MCU 프레임 목록으로. 모르는 mode는 안전한 쪽(BRAKE)으로 둡니다."""
    mcu_mode = MODE_TO_MCU.get(mode, MCU_BRAKE)
    if mcu_mode == MCU_BRAKE:                       # 정지 계열은 목표를 싣지 않음
        return [JointFrame(n, mcu_mode, 0.0, 0.0) for n in names]
    out = []
    for i, n in enumerate(names):
        p = positions[i] if i < len(positions) else 0.0
        v = velocities[i] if i < len(velocities) else 0.0
        out.append(JointFrame(n, mcu_mode, p * GEAR_RATIO, v * GEAR_RATIO))
    return out


# ── 3. Mock MCU ──────────────────────────────────────────
class MockMcu:
    """실물 MCU 대신. 받은 프레임을 그대로 '지금 상태'로 돌려줍니다(에코).

    진짜 CAN FD 전송을 붙일 때 이 클래스만 바꿉니다.
    """

    def __init__(self):
        self._joints: dict[str, tuple[float, float]] = {}   # 이름 → (관절 rad, rad/s)

    def exchange(self, frames: list[JointFrame]) -> None:
        """명령을 보내고 상태를 받습니다. Mock이라 보낸 값이 그대로 상태가 됩니다."""
        for f in frames:
            self._joints[f.name] = (f.rotor_rad / GEAR_RATIO, f.rotor_vel / GEAR_RATIO)

    def state(self) -> dict[str, tuple[float, float]]:
        return dict(self._joints)

    @property
    def connected(self) -> bool:
        return True      # Mock은 항상 연결된 것으로 봅니다