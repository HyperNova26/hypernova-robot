# SPDX-License-Identifier: Apache-2.0
"""Small fixtures for the replay boundary. The full suite exercises real SIM processes."""
import gzip
import json
import sys
from types import SimpleNamespace
from zipfile import ZipFile

import pytest

from . import replay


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

    stubs = dict(m32_bundle=dict(bundle=lambda *a, **k: bundle, inputs=lambda *a, **k: inputs),
                 gait_assets=dict(validate_assets=lambda *a: None), m34_restart=dict(recover=restart),
                 m42_audit=dict(verify=audit), m36_audit=dict(verify=audit))
    for name, functions in stubs.items():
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
