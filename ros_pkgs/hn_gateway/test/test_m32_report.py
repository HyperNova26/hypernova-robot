# SPDX-License-Identifier: Apache-2.0
"""A negative safety verdict must survive aggregation and incomplete evidence must fail."""
import json

import pytest

from m32_report import EXPECTED, summarize


@pytest.fixture
def trials(tmp_path):
    for case, reason in EXPECTED.items():
        p = tmp_path/case
        p.mkdir()
        runs = [dict(id=case, status="HELD" if reason else "SUCCEEDED", reason=reason,
                     provenance=dict(code_sha256="code", map_version="map"))]
        if case in ("complete", "stall"):
            runs.insert(0, dict(runs[0], id=case+"1", status="SUCCEEDED", reason=""))
        supported = case != "crc"
        audit = dict(case=case, run_ids=[r["id"] for r in runs], robots=1, simulation_only=True, hardware_approved=False,
                     policy_approved=False, observer=dict(state="SUPPORTED" if supported else "UNSAFE",
                                                         fault_latched=not supported, eligible=supported),
                     wire=dict(go_brake=12, crc_errors=1), metrics=dict(trunk_contact=not supported,
                                                                       supported_stop=supported),
                     fault=reason, outcome=runs[-1]["status"], steps=100, matched_poses=3, endpoint_m=.1)
        trial = dict(case=case, passed=True, reports=[dict(run=r) for r in runs],
                     denied="SIM_RESTART_REQUIRED", denied_after_observation="SIM_RESTART_REQUIRED")
        for key, value in (("bundle", {"build": 1}), ("source", {"source": 1}), ("audit", audit), ("m32", trial)):
            (p/(key+".json")).write_text(json.dumps(value))
    return tmp_path


def test_all_expected_outcomes_do_not_approve_hardware(trials):
    summary = summarize(trials)
    assert summary["runs"] == 9 and summary["supported"] == 6 and summary["F15"] == "FAIL"
    assert summary["hardware_approved"] is summary["policy_approved"] is False


@pytest.mark.parametrize("name,edit", [("bundle", {"build": 2}), ("source", {"source": 2}),
                                      ("audit", {"observer": {"state": "SUPPORTED"}}),
                                      ("audit", {"run_ids": ["other"]}), ("audit", {"hardware_approved": True}),
                                      ("m32", {"denied_after_observation": "accepted"})])
def test_refuse_mixed_or_relabelled_evidence(trials, name, edit):
    p = trials/"crc"/(name+".json")
    p.write_text(json.dumps(dict(json.loads(p.read_text()), **edit)))
    with pytest.raises(ValueError):
        summarize(trials)
