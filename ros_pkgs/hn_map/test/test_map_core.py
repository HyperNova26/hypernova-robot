# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""register_package 시험. ROS 없이 돕니다: pytest ros_pkgs/hn_map/test

묶음
  1. 실패 : 폴더 없음, map.yaml 없음
  2. 성공 : ID는 폴더 이름, 버전은 내용이 바뀌면 바뀜
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from hn_map.core import register_package  # noqa: E402


def test_missing_folder(tmp_path):
    r = register_package(str(tmp_path / "없음"))
    assert not r.success and r.reason_code == "MAP_PACKAGE_INVALID"


def test_missing_map_yaml(tmp_path):
    r = register_package(str(tmp_path))
    assert not r.success and r.reason_code == "MAP_PACKAGE_INVALID"


def test_registers_and_versions(tmp_path):
    d = tmp_path / "nav2_v3"
    d.mkdir()
    (d / "map.yaml").write_text("image: map.pgm\nresolution: 0.05\n")
    r1 = register_package(str(d))
    assert r1.success and r1.map_id == "nav2_v3" and len(r1.map_version) == 12
    assert register_package(str(d)).map_version == r1.map_version   # 같은 내용 → 같은 버전
    (d / "map.yaml").write_text("image: map.pgm\nresolution: 0.10\n")
    assert register_package(str(d)).map_version != r1.map_version   # 내용 바뀜 → 버전 바뀜
