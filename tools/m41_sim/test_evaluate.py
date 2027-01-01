# SPDX-License-Identifier: Apache-2.0
"""A successful rejection must never become a successful mission or a REAL approval."""
import json

import pytest

from evaluate import CASES, check_case, cumulative, manual_timing, shared_inputs, unique_runs


@pytest.fixture
def blocked():
    sim = dict(simulation_only=True, hardware_approved=False, policy_approved=False, case="blocked",
               run_ids=["route-1"])
    audit = dict(sim, board="R7", robots=1, outcome="HELD", fault="INTERVENTION", steps=42, final_soc=.11,
                 policy=dict(guard_run_id=74), wire=dict(go_active=504, go_replies=504, completed=42, crc_errors=0),
                 observer=dict(state="SUPPORTED", automatic=False, fault_latched=False, samples=4001))
    boot = dict(drive_enabled=False, stale_denied=True, active_goals=0, reason="INTERVENTION")
    restart = dict(sim, database_sha256="d"*64, restarts=[boot, boot.copy()])
    return audit, restart


def test_blocked_is_held(blocked):
    result = check_case("blocked", *blocked, "d"*64)
    assert result["outcome"] == "HELD" and result["restarts"] == 2


@pytest.mark.parametrize("change", [
    lambda a, r: a.update(hardware_approved=True),
    lambda a, r: a.update(robots=2),
    lambda a, r: a.update(outcome="SUCCEEDED"),
    lambda a, r: a.update(fault="CHARGE_STALLED"),
    lambda a, r: a["observer"].update(state="UNSAFE"),
    lambda a, r: a["wire"].update(go_replies=503),
    lambda a, r: r.update(run_ids=["other"]),
    lambda a, r: r.update(database_sha256="0"*64),
    lambda a, r: r["restarts"].pop(),
    lambda a, r: r["restarts"][1].update(drive_enabled=True),
    lambda a, r: r["restarts"][0].update(stale_denied=False),
])
def test_changed_evidence_is_rejected(blocked, change):
    change(*blocked)
    with pytest.raises(ValueError):
        check_case("blocked", *blocked, "d"*64)


@pytest.mark.parametrize("damage", ["guard", "job", "missing"])
def test_trial_identities(damage):
    trials = {name: dict(guard=i, runs=[name, name+"-2"] if name.startswith("patrol") or name == "stall"
                         else [name]) for i, name in enumerate(CASES, 1)}
    unique_runs(trials)
    if damage == "guard":
        trials["stall"]["guard"] = trials["return"]["guard"]
    elif damage == "job":
        trials["stall"]["runs"][1] = trials["missing"]["runs"][0]
    else:
        del trials["patrol-1"]
    with pytest.raises(ValueError):
        unique_runs(trials)


def test_no_assumed_historical_passes(tmp_path):
    assert cumulative(None, {}, {}) is None
    fake = tmp_path/"acceptance.json"
    fake.write_text('{"verdict": "PASSED"}')
    with pytest.raises(ValueError, match="baseline"):
        cumulative(fake, {}, {})


def test_manual_timing_keeps_the_automatic_limit_separate(tmp_path):
    rows = [dict(manual=mode, applied=[.3, 0, 0], ttl_ms=ttl, manual_until_ms=expiry)
            for mode, ttl, expiry in [(0, 23, 0), (3, 40, 450), (3, 39, 450), (3, 40, 514)]]
    trace = tmp_path/"ticks.jsonl"
    trace.write_text("".join(json.dumps(row)+"\n" for row in rows))
    assert manual_timing(tmp_path, 3) == dict(min_manual_ttl_ms=39, max_manual_ticket_gap_ms=64)
    rows[-1]["ttl_ms"] = 22
    trace.write_text("".join(json.dumps(row)+"\n" for row in rows))
    with pytest.raises(ValueError, match="manual control"):
        manual_timing(tmp_path, 3)


def test_cross_build_evidence(tmp_path):
    fw, sim = tmp_path/"fw", tmp_path/"sim"
    for folder, name in [(fw, "stops/summary.json"), (sim, "patrol-1/source.json")]:
        file = folder/name
        file.parent.mkdir(parents=True)
        file.write_text(json.dumps(dict(assets={"scene_sha256": "a"*64}, mujoco="3.12.0", numpy="1.26.4")))
        for i in range(12):
            (folder/f"{i}.o").write_bytes(bytes([i]))
        (folder/"hn_sim_limits.h").write_bytes(b"limits")
        for mode in ("native", "sanitized"):
            (folder/mode).mkdir()
            for trace in ("vectors.bin", "runtime.jsonl", "board.jsonl", "support.jsonl", "partial.jsonl"):
                (folder/mode/trace).write_bytes(b"log")
    assert len(shared_inputs(fw, sim, fw, sim)) == 23
    (fw/"hn_sim_limits.h").write_bytes(b"stale")
    with pytest.raises(ValueError, match="mixed MCU"):
        shared_inputs(fw, sim, fw, sim)
    (sim/"patrol-1/source.json").write_text('{"assets": {}}')
    with pytest.raises(ValueError, match="mixed physical"):
        shared_inputs(fw, sim, fw, sim)
