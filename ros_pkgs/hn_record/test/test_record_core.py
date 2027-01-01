# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""RecordStore 시험. ROS 없이 돕니다: python3 -m pytest ros_pkgs/hn_record/test"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from hn_record.core import RecordStore  # noqa: E402

REASON = {"code": "X", "message": "이유"}


def target(result, name="door"):
    return {"target_id": name, "result": result}


def event(ack=False, name="e1"):
    return {"event_id": name, "acknowledged": ack}


def test_survives_restart(tmp_path):
    s = RecordStore(tmp_path, "SIM")
    assert s.add_target("m", target(2)) and s.add_event("m", event()) and s.set_status("m", "FAILED", REASON)
    again = RecordStore(tmp_path, "MOCK").get("m")      # 껐다 켠 것과 같음
    assert again == s.get("m")
    assert again["run_target"] == "SIM" and again["end_reason"] == REASON


def test_result_is_not_lowered(tmp_path):
    s = RecordStore(tmp_path, "MOCK")
    assert s.add_target("m", target(1)) and s.add_target("m", target(2))
    assert not s.add_target("m", target(1))
    assert s.get("m")["targets"]["door"]["result"] == 2


def test_same_event_is_one(tmp_path):
    s = RecordStore(tmp_path, "MOCK")
    assert s.add_event("m", event()) and not s.add_event("m", event())
    assert s.add_event("m", event(ack=True)) and not s.add_event("m", event())
    assert s.get("m")["events"] == {"e1": event(ack=True)}


def test_status_saved_only_on_change(tmp_path):
    s = RecordStore(tmp_path, "MOCK")
    assert s.set_status("m", "HELD", REASON) and not s.set_status("m", "HELD", REASON)
    assert s.get("m")["end_reason"]["code"] == ""       # 보류는 끝난 것이 아님
    assert s.set_status("m", "CANCELED", REASON) and s.get("m")["end_reason"] == REASON


def test_unknown_and_empty(tmp_path):
    s = RecordStore(tmp_path, "MOCK")
    assert s.get("none") is None and s.get("") is None
    assert not s.add_target("", target(1))
    assert list(tmp_path.iterdir()) == []


def test_mission_name_stays_in_folder(tmp_path):
    folder = tmp_path / "records"
    s = RecordStore(folder, "MOCK")
    s.add_target("../../evil", target(1))
    assert [p.parent for p in tmp_path.rglob("*.json")] == [folder]
    assert RecordStore(folder, "MOCK").get("../../evil")["mission_id"] == "../../evil"


def test_broken_file_is_kept(tmp_path):
    (tmp_path / "m.json").write_text("{깨짐", encoding="utf-8")
    s = RecordStore(tmp_path, "MOCK")
    assert s.get("m") is None and s.add_target("m", target(1))
    assert (tmp_path / "m.broken").read_text(encoding="utf-8") == "{깨짐"
