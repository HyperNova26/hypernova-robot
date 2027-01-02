# SPDX-License-Identifier: Apache-2.0
"""Failure paths use empty directories and subprocess stubs, never a ROS graph."""
import json
import os
import shutil

import pytest

import sim_inputs
import verify_sim as sim


@pytest.mark.parametrize("kind", ["empty", "link", "duplicate", "file"])
def test_only_one_local_build_is_accepted(tmp_path, kind):
    first = tmp_path / "hn-m36.12345678"
    if kind == "link":
        first.symlink_to(tmp_path, target_is_directory=True)
    elif kind == "duplicate":
        first.mkdir()
        (tmp_path / "hn-m36.abcdefgh").mkdir()
    elif kind == "file":
        first.touch()
    with pytest.raises(ValueError):
        sim.single_build(tmp_path, "m36")


def test_failure_preserves_safety_boundary_and_log(tmp_path, monkeypatch):
    monkeypatch.setattr(sim.manifest, "sources", lambda _: {"head": "fixture", "files": {}})
    def fail(cmd, **opts):
        opts["stdout"].write("deliberate failure")
        return sim.subprocess.CompletedProcess(cmd, 7)
    monkeypatch.setattr(sim.subprocess, "run", fail)
    with pytest.raises(ValueError, match="quick exited 7"):
        sim.run(tmp_path, {}, True)
    summary = json.loads((tmp_path / "summary.json").read_bytes())
    assert not summary["checks_passed"] and not summary["hardware_approved"]
    assert summary["current"] == "quick" and not summary["stages"]
    assert (tmp_path / "quick.log").read_text() == "deliberate failure"
    assert not (tmp_path / "web.log").exists()


def test_full_requires_reference_and_keepout(tmp_path, monkeypatch):
    monkeypatch.setattr(sim, "reference_available", lambda: False)
    env = dict(os.environ, ROS_DOMAIN_ID="93", HN_DATA_DIR=str(tmp_path), HN_ACTOR_PYTHON="/absent")
    with pytest.raises(ValueError) as error:
        sim.preflight(True, env)
    for text in ("ROS_DOMAIN_ID", sim.SOURCE, "keepout_mask.yaml", "sim_nogo.yaml", "scene.xml", "PyTorch"):
        assert text in str(error.value)


def test_existing_directory_never_reused(monkeypatch, tmp_path):
    monkeypatch.setattr(sim.sys, "argv", ["verify_sim.py", "--out", str(tmp_path)])
    (tmp_path / "summary.json").write_text("previous")
    with pytest.raises(SystemExit) as error:
        sim.main()
    assert error.value.code == 1
    assert (tmp_path / "summary.json").read_text() == "previous"


@pytest.fixture
def held():
    mode = dict(simulation_only=True, hardware_approved=False)
    audit = dict(**mode, case="mismatch", run_id="held", policy_approved=False, robots=1, board="R7",
                 observer=dict(state="SUPPORTED", samples=4001, fault_latched=False, automatic=False,
                               early=False, old=False, repeat=False, rebound=False, ok=True,
                               confirmed=10, accepted=10, sent=4095, answered=4095),
                 metrics=dict(supported_stop=True), lost_step=1, stopped_step=3,
                 wire=dict(crc_errors=0, go_replies=120, go_active=120, completed=10), steps=10,
                 nonzero_while_held=0, outcome="HELD", rejected_scans=3, installed_step=None,
                 position_confirmed_step=None, m1_released_step=None, resumed_step=None)
    restart = dict(**mode, case="mismatch", run_ids=["held"], restarts=[
        dict(active_goals=0, drive_enabled=False, stale_denied=True, reason="RESTART") for _ in range(2)])
    return audit, restart


def test_matching_hold_is_not_reported_as_a_completed_mission(held):
    from sim_evidence import verify_runs
    assert verify_runs("mismatch", *held)["outcome"] == "HELD"


@pytest.mark.parametrize("change", [
    lambda a, r: a.update(nonzero_while_held=1),
    lambda a, r: a.update(position_confirmed_step=3),
    lambda a, r: a.update(outcome="SUCCEEDED"),
    lambda a, r: a["wire"].update(go_replies=119),
    lambda a, r: a["wire"].update(completed=0),
    lambda a, r: a["wire"].pop("go_active"),
    lambda a, r: a["observer"].update(automatic=True),
    lambda a, r: a["observer"].pop("fault_latched"),
    lambda a, r: a["observer"].update(samples=4000),
    lambda a, r: a["observer"].update(answered=4094),
    lambda a, r: a["observer"].update(confirmed=9),
    lambda a, r: a["observer"].update(old=True),
    lambda a, r: a["observer"].update(rebound=True),
    lambda a, r: a["metrics"].update(supported_stop=False),
    lambda a, r: a["wire"].update(crc_errors=False),
    lambda a, r: a.update(robots=True),
    lambda a, r: a.update(stopped_step=11),
    lambda a, r: a.update(restart_allowed=True),
    lambda a, r: r.update(hardware_approved=True),
    lambda a, r: r["restarts"][0].update(reason="RESUMED"),
    lambda a, r: a.update(policy_approved=True),
    lambda a, r: r.update(run_ids=["another"]),
    lambda a, r: r["restarts"].pop(),
    lambda a, r: r["restarts"][1].update(drive_enabled=True),
])
def test_inconsistent_or_unsafe_record_is_rejected(held, change):
    from sim_evidence import verify_runs
    change(*held)
    with pytest.raises(ValueError):
        verify_runs("mismatch", *held)


def test_path_approval_cannot_precede_position_confirmation(held):
    from sim_evidence import verify_runs
    audit, restart = held
    audit.update(case="recover", outcome="SUCCEEDED", lost_step=1, stopped_step=3, installed_step=5,
                 position_confirmed_step=7, m1_released_step=7, resumed_step=8)
    restart.update(case="recover")
    assert verify_runs("recover", audit, restart)["restarts"] == 2
    audit["resumed_step"] = 6
    with pytest.raises(ValueError):
        verify_runs("recover", audit, restart)


def test_l3_requires_full(monkeypatch):
    monkeypatch.setattr(sim.sys, "argv", ["verify_sim.py", "--l3", "--check"])
    with pytest.raises(SystemExit) as exc:
        sim.main()
    assert exc.value.code == 2


def test_zip_uses_matching_inputs_only(tmp_path, monkeypatch):
    name = "ros_pkgs/hn_interfaces"
    source = tmp_path / "source"
    dest = tmp_path / "build"
    shutil.copytree(sim_inputs.ROOT / name, source / name)
    monkeypatch.setattr(sim_inputs, "ROOT", source)
    monkeypatch.setattr(sim_inputs.shutil, "which", lambda _: None)
    assert sim_inputs.REFERENCE == sim.SOURCE
    sim_inputs.prepare(dest, [name])
    assert sim_inputs.fingerprint(dest, name)[0] == sim_inputs.INPUTS[name]
    file = source / name / "package.xml"
    file.write_bytes(file.read_bytes() + b"changed")
    with pytest.raises(ValueError, match="changed SIM inputs"):
        sim_inputs.prepare(tmp_path / "changed", [name])
    file.unlink()
    with pytest.raises(ValueError, match="changed SIM inputs"):
        sim_inputs.prepare(tmp_path / "missing", [name])
    with pytest.raises(ValueError, match="Unknown SIM input"):
        sim_inputs.prepare(dest, ["../unlisted"])


def test_source_manifest_records_removed_files(tmp_path, monkeypatch):
    path = tmp_path / "tools/verify_sim.py"
    path.parent.mkdir()
    path.write_text("example")

    def listing(cmd, **kwargs):
        if cmd[1] == "rev-parse":
            return "test"
        if "--deleted" in cmd:
            return "tools/old.py\0"
        return "tools/old.py\0tools/verify_sim.py\0"

    monkeypatch.setattr(sim.manifest.subprocess, "check_output", listing)
    snapshot = sim.manifest.sources(tmp_path)
    assert snapshot["removed"] == ["tools/old.py"]
    assert set(snapshot["files"]) == {"tools/verify_sim.py"}
    path.unlink()
    with pytest.raises(ValueError):
        sim.manifest.sources(tmp_path)
