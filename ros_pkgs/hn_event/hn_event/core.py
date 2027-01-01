# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""이벤트·점검 관리 판단(뼈대). 점검 일지를 적습니다. ROS 없이 시험할 수 있습니다.

  점검 장소 도착   → "도착했지만 아직 확인 안 함"
  이상 없음        → "점검 완료"
  이상 있음        → "점검 완료" + 이벤트(앱 알림) 만들기
  운영자가 확인    → 그 이벤트를 "확인됨"으로

기준: docs/interfaces/sw-contract.md (IF-16, IF-17, IF-18)
"""
from __future__ import annotations

import hashlib
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple


@dataclass
class EventRecord:
    event_id: str
    acknowledged: bool = False   # 운영자가 확인했는지


class EventCore:
    def __init__(self):
        self.results: Dict[Tuple[str, str], str] = {}   # (임무, 점검 대상) → TargetResult 상수 이름
        self.events: Dict[str, EventRecord] = {}        # 이벤트 번호 → 이벤트

    def _set_result(self, mission: str, target: str, result: str) -> bool:
        """일지에 적습니다. 새로 바뀌었으면 True. 이미 점검 완료면 되돌리지 않습니다."""
        old = self.results.get((mission, target))
        if old == result or old == "CHECKED":
            return False
        self.results[(mission, target)] = result
        return True

    # ── 점검 장소 도착 (임무경로관리가 알려 줌). 결과가 바뀐 대상만 돌려줌 ──
    def on_waypoint(self, mission: str, targets: List[str], arrived: bool) -> List[str]:
        if arrived:
            return [t for t in targets if self._set_result(mission, t, "ARRIVED_UNCHECKED")]
        # 도착하지 못하고 넘어감. 이미 도착한 적이 있으면 그대로 둠
        return [t for t in targets
                if (mission, t) not in self.results and self._set_result(mission, t, "UNVISITED")]

    # ── 점검 결과 (AI팀이 알려 줌). (점검 완료로 바뀌었나, 새 이벤트)를 돌려줌 ──
    def on_detection(self, mission: str, target: str, result: str, anomaly_type: str,
                     stamp: Tuple[int, int]) -> Tuple[bool, Optional[EventRecord]]:
        if result not in ("NORMAL", "ANOMALY"):   # 판정하지 못함 → 점검한 것으로 치지 않음
            return False, None
        # 대상이 비어 있으면 점검 대상이 아닌 곳에서 우연히 찾은 것 → 일지에는 안 적음
        checked = bool(target) and self._set_result(mission, target, "CHECKED")
        if result == "NORMAL":
            return checked, None
        # 이벤트 번호는 내용으로 만듦. 똑같은 결과가 다시 와도 번호가 같아서 한 건 (R-18)
        key = repr((mission, target, anomaly_type, stamp))
        event_id = hashlib.sha256(key.encode()).hexdigest()[:12]
        if event_id in self.events:
            return checked, None
        self.events[event_id] = EventRecord(event_id)
        return checked, self.events[event_id]

    # ── 운영자 확인 (앱이 요청). 없는 이벤트면 None ──
    def acknowledge(self, event_id: str) -> Optional[EventRecord]:
        event = self.events.get(event_id)
        if event is not None:
            event.acknowledged = True
        return event
