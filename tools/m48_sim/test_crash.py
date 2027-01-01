# SPDX-License-Identifier: Apache-2.0
"""Exercise the production restart path with disposable crashed SQLite writers."""
import json
import subprocess
import sys

import pytest

from m48_sim import crash


def test_crash_report(tmp_path, monkeypatch):
    monkeypatch.delenv("PYTHONPATH", raising=False)
    output = tmp_path / "crash.json"
    command = [sys.executable, "-B", crash.__file__, "--out", str(output)]
    subprocess.run(command, cwd=tmp_path, timeout=140, check=True)
    report = json.loads(output.read_text())
    assert report["simulation_only"] and report["checks_passed"]
    assert not any(report[k] for k in ("hardware_approved", "restart_allowed", "drive_enabled",
                                       "stale_goals_accepted", "restored_goals"))
    assert report["crashes"] == 4 and report["restarts"] == 8
    cases = report["cases"]
    assert {k: v["phase"] for k, v in cases.items()} == {
        "driving": "NAV", "stopping": "STOPPING", "position": "HELD", "handoff": "HELD"}
    for name, case in cases.items():
        assert case["exit_code"] == crash.ABRUPT_EXIT
        assert case["rolled_back"] and case["wal_bytes"] > case["uncommitted_bytes"] > 0
        first, second = case["restarts"]
        assert first["phase"] == ("STOPPING" if name == "stopping" else "HELD")
        assert second["phase"] == "HELD"
        for restart in (first, second):
            assert restart["integrity"] == "ok" and restart["queue"] == "HELD"
            assert restart["old_goal_rejected"] and not restart["receipt_reapplied"]


def test_replayed_goal_fails_audit(monkeypatch):
    # The spawned writer imports its own unmodified Patrol. Fault only the reader.
    monkeypatch.setattr(crash.Patrol, "arrive", lambda *args: True)
    with pytest.raises(RuntimeError, match="stale arrival"):
        crash.run_case("driving")


def test_existing_report_is_not_overwritten(tmp_path, monkeypatch):
    output = tmp_path / "prior.json"
    output.write_text("prior")
    monkeypatch.setattr(sys, "argv", ["crash.py", "--out", str(output)])
    with pytest.raises(SystemExit, match="2"):
        crash.main()
    assert output.read_text() == "prior"
