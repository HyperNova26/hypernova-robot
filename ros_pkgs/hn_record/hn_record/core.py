# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""실행 환경·기록 관리의 기록 보관(뼈대). 임무 하나를 파일 하나(JSON)로 저장합니다. ROS 없이 시험할 수 있습니다.

  받은 것을 적기 → 바뀌었으면 바로 파일에 저장 → 물어보면 찾아서 돌려주기
  노드를 껐다 켜도 파일에서 다시 읽으므로 기록이 남습니다.

기준: docs/interfaces/sw-contract.md (IF-19), 요구사항 R-18, R-19
"""
from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Dict, Optional
from urllib.parse import quote

END_STATUS = ("SUCCEEDED", "FAILED", "REJECTED", "CANCELED")   # 임무가 끝난 상태


class RecordStore:
    def __init__(self, folder: Path, run_target: str):
        self.folder = folder
        self.run_target = run_target          # MOCK, SIM, REAL. 어디서 한 임무인지 같이 남김 (R-20)
        self.cache: Dict[str, dict] = {}      # 임무 번호 → 기록
        folder.mkdir(parents=True, exist_ok=True)

    def _path(self, mission: str) -> Path:
        # 임무 번호에 '/' 같은 글자가 있어도 다른 폴더에 쓰지 않도록 바꿔서 파일 이름으로 씀
        return self.folder / f"{quote(mission, safe='')}.json"

    # ── 찾기: 기억에 있으면 그것, 없으면 파일에서 읽기, 파일도 없으면 None ──
    def get(self, mission: str) -> Optional[dict]:
        if mission not in self.cache and mission:
            path = self._path(mission)
            if path.is_file():
                try:
                    self.cache[mission] = json.loads(path.read_text(encoding="utf-8"))
                except ValueError:            # 파일이 깨졌으면 덮어쓰지 않고 이름을 바꿔 남겨 둠
                    path.replace(path.with_suffix(".broken"))
        return self.cache.get(mission)

    def _open(self, mission: str) -> dict:
        record = self.get(mission)
        if record is None:
            record = {"mission_id": mission, "run_target": self.run_target, "targets": {}, "events": {},
                      "status": "", "end_reason": {"code": "", "message": ""}}
            self.cache[mission] = record
        return record

    def _save(self, mission: str) -> None:
        # 옆에 다 쓴 다음 이름을 바꿈. 쓰는 도중에 꺼져도 원래 파일은 멀쩡함
        path = self._path(mission)
        tmp = path.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.cache[mission], ensure_ascii=False, indent=2), encoding="utf-8")
        os.replace(tmp, path)

    # ── 적기: 바뀐 것이 있어서 저장했으면 True ──
    def add_target(self, mission: str, target: dict) -> bool:
        """점검 결과. 예전 알림이 늦게 다시 와도 결과를 낮추지 않음(점검 완료 → 도착 미확인 금지)."""
        if not mission:
            return False
        targets = self._open(mission)["targets"]
        old = targets.get(target["target_id"])
        if old is not None and old["result"] >= target["result"]:
            return False
        targets[target["target_id"]] = target
        self._save(mission)
        return True

    def add_event(self, mission: str, event: dict) -> bool:
        """이상 알림. 번호가 같으면 한 건이고, 한 번 확인된 것은 확인 안 됨으로 되돌리지 않음."""
        if not mission:
            return False
        events = self._open(mission)["events"]
        old = events.get(event["event_id"])
        if old is not None and (old["acknowledged"] or not event["acknowledged"]):
            return False
        events[event["event_id"]] = event
        self._save(mission)
        return True

    def set_status(self, mission: str, status: str, reason: dict) -> bool:
        """임무 상태. 2 Hz로 계속 오므로 바뀔 때만 저장. 끝난 상태면 종료 사유도 적음."""
        if not mission:
            return False
        record = self._open(mission)
        end_reason = reason if status in END_STATUS else {"code": "", "message": ""}
        if (record["status"], record["end_reason"]) == (status, end_reason):
            return False
        record["status"], record["end_reason"] = status, end_reason
        self._save(mission)
        return True
