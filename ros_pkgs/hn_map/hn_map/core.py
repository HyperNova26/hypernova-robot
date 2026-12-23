# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""지도관리 판단(뼈대). 지도 폴더가 쓸 만한지 확인하고 지도 ID·버전을 정합니다. ROS 없이 시험할 수 있습니다.

지도 폴더: AICV가 Nav2용으로 만드는 폴더(map.yaml, keepout_mask.yaml 등. ros_pkgs/hn_nav2_sim 참고).
기준: docs/interfaces/sw-contract.md (IF-13, IF-14, IF-24, 사유 코드 MAP_*).

묶음
  1. 결과 양식 : Registration
  2. 등록 검사 : register_package
"""
from __future__ import annotations

import hashlib
from dataclasses import dataclass
from pathlib import Path

REQUIRED = "map.yaml"   # Nav2 map server가 읽는 지도 설명 파일. 이게 없으면 Nav2가 지도를 못 띄움


# ── 1. 결과 양식 ──────────────────────────────────────────────
@dataclass
class Registration:
    success: bool
    map_id: str = ""         # 지도 이름 (폴더 이름)
    map_version: str = ""    # 지도 버전 (map.yaml 내용의 지문 앞 12자리)
    reason_code: str = ""    # 실패 이유 코드 (예: MAP_PACKAGE_INVALID)
    reason_message: str = "" # 화면에 보여 줄 문장


# ── 2. 등록 검사 ──────────────────────────────────────────────
def register_package(package_path: str) -> Registration:
    """지도 폴더 하나를 검사합니다. 통과하면 ID와 버전을 돌려줍니다."""
    folder = Path(package_path)
    # (1) 폴더가 있나
    if not folder.is_dir():
        return Registration(False, reason_code="MAP_PACKAGE_INVALID",
                            reason_message=f"지도 폴더가 없습니다: {package_path}")
    # (2) 필수 파일이 있나
    yaml_file = folder / REQUIRED
    if not yaml_file.is_file():
        return Registration(False, reason_code="MAP_PACKAGE_INVALID",
                            reason_message=f"{REQUIRED}가 없습니다: {package_path}")
    # (3) ID와 버전 정하기. 내용이 한 글자라도 바뀌면 버전이 바뀜 → 임무경로관리가 옛 지도로 만든 경로를 알아챔
    # shortcut: 지도 패키지 형식(manifest, IF-24)은 AICV 미정이라 map.yaml만 봄, 형식이 정해지면 ID·버전·금지 구역·점검 대상을 manifest에서 읽기
    version = hashlib.sha256(yaml_file.read_bytes()).hexdigest()[:12]
    return Registration(True, map_id=folder.name, map_version=version)
