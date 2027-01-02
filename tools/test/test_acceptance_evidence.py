# SPDX-License-Identifier: Apache-2.0
"""Validate the coverage matrix and its evidence without running archived code."""
from collections import Counter
import json

import pytest

from hn_sim.replay import manifest
from hn_sim.replay.features import features
from hn_sim.replay.records import equal, loads


@pytest.fixture
def inputs():
    sim = dict(simulation_only=True, hardware_approved=False, policy_approved=False)
    audits = {
        case: dict(sim, case=case, outcome="HELD" if case == "mismatch" else "SUCCEEDED",
                   nonzero_while_held=0, wire=dict(go_replies=steps*12))
        for case, steps in (("patrol", 400), ("recover", 230), ("mismatch", 130))
    }
    audits["patrol"].update(
        run_ids=["first", "second"], moving_steps=197, web=dict(polls=48, max_sample_age_ms=19),
        detected_step=15, motions=[dict(key="W", moving_steps=7, stopped_step=36)], manual_steps=7,
        resumed_step=45, stop_step=150, min_view_remaining_ms=108., charged_steps=3, final_soc=.17,
        observer=dict(state="SUPPORTED"), min_gap_m=.36, endpoint_m=.04)
    audits["recover"].update(run_id="recovered", position_confirmed_step=109, resumed_step=112)
    audits["mismatch"].update(run_id="held", rejected_scans=9, resumed_step=None)
    safety = dict(sim, f15="FAIL", stop_trials=15, stop_unsafe=9, fault_unsafe=4, restart_allowed=False)
    return audits, safety, dict(bindings=8, tx_frames=0, replayed_axes=230*12)


def test_current_scope_and_run_references(inputs):
    matrix = features(*inputs)
    assert sorted(matrix) == [f"F{i:02d}" for i in range(1, 21)]
    assert Counter(v["verdict"] for v in matrix.values()) == {"PARTIAL": 17, "FAIL": 1, "NOT_TESTED": 2}
    for key, row in matrix.items():
        assert row["name"] and row["limitations"]
        if key in ("F01", "F19"):
            assert row["verdict"] == "NOT_TESTED" and not row["evidence"]
        else:
            assert row["evidence"]["source"]
    assert matrix["F15"]["verdict"] == "FAIL" and matrix["F15"]["evidence"]["stop_unsafe"] == 9
    assert matrix["F16"]["verdict"] == "PARTIAL" and matrix["F16"]["evidence"]["rejected_scans"] == 9
    assert matrix["F07"]["evidence"]["run_ids"] == ["first", "second"]
    assert matrix["F18"]["evidence"]["run_ids"] == ["first", "second", "recovered", "held"]
    # Replayed observations are already part of the recovery run.
    assert matrix["F18"]["evidence"]["go_replies"] == (400+230+130)*12
    assert matrix["F20"]["evidence"]["replayed_axes"] == 230*12
    assert json.loads(json.dumps(matrix, allow_nan=False)) == matrix


@pytest.mark.parametrize("target,field,value", [
    ("safety", "f15", "PASS"), ("safety", "restart_allowed", True),
    ("receiver", "replayed_axes", 24), ("receiver", "tx_frames", 1),
    ("patrol", "hardware_approved", True), ("patrol", "policy_approved", True),
    ("patrol", "manual_steps", 0), ("patrol", "charged_steps", 0),
    ("patrol", "min_gap_m", float("nan")), ("recover", "run_id", "first"),
    ("recover", "nonzero_while_held", 1), ("mismatch", "outcome", "SUCCEEDED"),
    ("mismatch", "resumed_step", 4),
])
def test_no_coverage_from_inconsistent_evidence(inputs, target, field, value):
    audits, safety, receiver = inputs
    dict(audits, safety=safety, receiver=receiver)[target][field] = value
    with pytest.raises(ValueError):
        features(*inputs)


def test_no_fallback_to_old_trial(inputs):
    inputs[0].pop("recover")
    with pytest.raises(ValueError):
        features(*inputs)


@pytest.fixture
def report(tmp_path):
    (tmp_path/"case").mkdir()
    (tmp_path/"case/data").write_bytes(b"observations")
    files = manifest.index(tmp_path, ("case/*",))
    (tmp_path/"evidence.json").write_text(json.dumps(files))
    summary = dict(checks_passed=True, simulation_only=True, hardware_approved=False, acceptance="HELD",
                   evidence_sha256=manifest.sha(tmp_path/"evidence.json"))
    (tmp_path/"summary.json").write_text(json.dumps(summary))
    return tmp_path, manifest.sha(tmp_path/"summary.json")


@pytest.mark.parametrize("file", ["case/data", "evidence.json", "summary.json"])
def test_edited_reports_rejected(report, file):
    path, digest = report
    assert manifest.verify(path, digest) == 1
    (path/file).write_bytes(b"changed")
    with pytest.raises(ValueError):
        manifest.verify(path, digest)


def test_missing_or_indirect_evidence(report):
    path, digest = report
    (path/"case").rename(path/"other")
    with pytest.raises(ValueError):
        manifest.verify(path, digest)
    (path/"case").symlink_to(path/"other", target_is_directory=True)
    with pytest.raises(ValueError):
        manifest.verify(path, digest)


@pytest.mark.parametrize("text", ['{"valid":true,"valid":false}', '[NaN]', '[-Infinity]', '[1e999]'])
def test_ambiguous_records_rejected(text):
    with pytest.raises(ValueError):
        loads(text)
    assert not equal({"count": False}, {"count": 0})
