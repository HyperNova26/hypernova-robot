# SPDX-License-Identifier: Apache-2.0
"""Small fixtures for the replay boundary. The full suite exercises real SIM processes."""
import gzip
import json
import sqlite3
import sys
from contextlib import closing
from types import SimpleNamespace
from zipfile import ZipFile

import pytest

from hn_sim.replay import replay


@pytest.fixture
def tree(tmp_path, monkeypatch):
    """Stub the expensive physics and SQLite work, keeping the recorded results independent."""
    monkeypatch.setattr(sys, "path", list(sys.path))
    monkeypatch.setattr(replay, "verify_joints", lambda folder, board, ids: dict(frames_by_run=dict.fromkeys(ids, 1)))
    binary = tmp_path/"hn-m22.abcdefgh/sanitized/loop_bridge"
    binary.parent.mkdir(parents=True)
    binary.write_bytes(b"local SIM")
    bundle = {"bridges": {"sanitized": replay.sha(binary)}}
    (tmp_path/"m32-build.json").write_text(json.dumps(bundle))
    inputs = dict(profile="M36", board="R7", policy="CampusTrot")
    (tmp_path/"m32-inputs.json").write_text(json.dumps(inputs))
    audits, restarts = {}, {}
    for guard, case in enumerate(replay.CASES, 1):
        folder = tmp_path/case
        (folder/"campus_v3").mkdir(parents=True)
        for name in replay.MAP:
            (folder/"campus_v3"/name).write_text(name)
        (folder/"patrol.db").write_text(case)
        (folder/"patrol.db.joints.sqlite3").write_text("axes-" + case)
        (folder/"bundle.json").write_text(json.dumps(bundle))
        (folder/"source.json").write_text(json.dumps({"guard_run_id": guard}))
        (folder/("m36.json" if case == "patrol" else "m42.json")).write_text(json.dumps({"case": case}))
        (folder/"ticks.jsonl").write_text('{"step":1}\n')
        (folder/"bus.jsonl.gz").write_bytes(gzip.compress(b'{"op":"sample"}\n'))
        with ZipFile(folder/"physics.npz", "w") as z:
            z.writestr("q.npy", case)
        audits[case] = dict(policy={"guard_run_id": guard}, automatic=False)
        restarts[case] = dict(run_ids=[case, "second"] if case == "patrol" else [case],
                              database_sha256=replay.sha(folder/"patrol.db"))
        (folder/"audit.json").write_text(json.dumps(audits[case]))
        (folder/"restart.json").write_text(json.dumps(restarts[case]))

    def audit(folder, root, data, bridge, *cases):
        assert bridge == binary and cases == (() if folder.name == "patrol" else (folder.name,))
        return audits[folder.name]

    def restart(folder, **flags):
        assert flags == ({"m36": True} if folder.name == "patrol" else {"m42": True})
        return restarts[folder.name]

    stubs = dict(sim_bundle=dict(bundle=lambda *a, **k: bundle, inputs=lambda *a, **k: inputs),
                 gait_assets=dict(validate_assets=lambda *a: None), restart_audit=dict(recover=restart),
                 recovery_audit=dict(verify=audit), patrol_audit=dict(verify=audit))
    for name, functions in stubs.items():
        if name in ("restart_audit", "recovery_audit", "patrol_audit"):
            name = "audits." + name
        monkeypatch.setitem(sys.modules, name, SimpleNamespace(**functions))
    return tmp_path


def test_replay_complete(tree):
    result = replay._verify(tree, tree)
    assert tuple(result) == replay.CASES
    for case, item in result.items():
        assert item["evidence"]["patrol.db"] == item["restart"]["database_sha256"]
        assert item["evidence"]["patrol.db.joints.sqlite3"] == replay.sha(tree/case/"patrol.db.joints.sqlite3")
        assert item["evidence"]["bus.jsonl.gz"] == replay.sha(tree/case/"bus.jsonl.gz")


@pytest.mark.parametrize("name,raw", [
    ("recover/audit.json", '{"policy":{"guard_run_id":1},"automatic":0}'),
    ("mismatch/source.json", '{"guard_run_id":1}'),
    ("patrol/restart.json", "{}"),
    ("recover/ticks.jsonl", '{"step":0,"step":1}'),
    ("patrol/m36.json", '{"case":"mismatch"}'),
    ("recover/patrol.db", "stale"),
    ("patrol/bundle.json", "{}"),
    ("mismatch/bus.jsonl.gz", gzip.compress(b'{"x":1e999}')),
    ("hn-m22.abcdefgh/sanitized/loop_bridge", "replaced"),
])
def test_mixed_or_tampered_record(tree, name, raw):
    (tree/name).write_bytes(raw.encode() if isinstance(raw, str) else raw)
    with pytest.raises(ValueError):
        replay._verify(tree, tree)


def test_missing_evidence_and_linked_build(tree):
    (tree/"recover/campus_v3/keepout_mask.png").unlink()
    with pytest.raises(ValueError, match="keepout_mask"):
        replay._verify(tree, tree)
    (tree/"hn-m22.87654321").symlink_to(replay.build_dir(tree))
    with pytest.raises(ValueError, match="single local"):
        replay.build_dir(tree)


@pytest.mark.parametrize("change, message", [
    ("UPDATE missions SET sealed=0", "incomplete patrol joint history"),
    ("UPDATE missions SET dropped=1", "incomplete patrol joint history"),
    ("UPDATE frames SET step=3 WHERE step=2", "patrol joint cycle mismatch"),
    ("UPDATE frames SET signals=(SELECT signals FROM frames WHERE step=1)", "patrol joint value mismatch"),
])
def test_joint_replay_checks_both_jobs_and_rejects_modified_logs(tmp_path, monkeypatch, change, message):
    """Use real SQLite logs and independent cycle values, without the SIM process tree."""
    for path in ("ros_pkgs/hn_patrol", "ros_pkgs/hn_patrol/sim", "policies"):
        monkeypatch.syspath_prepend(str(replay.ROOT/path))
    from hn_patrol.blackbox import path_for
    from hn_policy.limits import SLOTS
    from sim_records.joint_recorder import JointRecorder

    path = tmp_path/"patrol.db"
    path.touch()
    runs = ("first", "second")
    targets = tuple(range(12))
    peer = SimpleNamespace(target=SimpleNamespace(tolist=lambda: targets))
    drive = SimpleNamespace(world=SimpleNamespace(drives=peer), halt=False, now=40000, fault="")
    with JointRecorder(path, "R7", SLOTS, decode=lambda report, *_: SimpleNamespace(**report)) as log:
        for step, run in enumerate(runs, 1):
            drive.seq = step
            drive.report = dict(q=[step]*12, dq=[.5]*12, tau=[.25]*12)
            log.capture(step, step*.02, dict(run=run, attempt=1, phase="NAV"), drive)

    def cycles(folder, board):
        for step, run in enumerate(runs, 1):
            tick = dict(step=step, intent=dict(run=run, attempt=1, phase="NAV"))
            state = SimpleNamespace(applied=step, q=[step]*12, dq=[.5]*12, tau=[.25]*12)
            yield tick, targets, state

    monkeypatch.setattr(replay, "_patrol_cycles", cycles)
    expected = dict(frames_by_run={"first": 1, "second": 1}, matched_axes=24)
    assert replay.verify_joints(tmp_path, "R7", runs) == expected
    with closing(sqlite3.connect(path_for(path))) as edit, edit:
        edit.execute(change)
    with pytest.raises(ValueError, match=message):
        replay.verify_joints(tmp_path, "R7", runs)
