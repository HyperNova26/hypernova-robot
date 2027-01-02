# SPDX-License-Identifier: Apache-2.0
"""Patrol and fault reports must distinguish a safe refusal from a completed mission."""
import hashlib
import json

import pytest

from hn_sim.acceptance.evaluate import CASES, check_case, cumulative, manual_timing, shared_inputs, unique_runs
from hn_sim.acceptance.safety import HANDOVERS, PASSIVE, POWER, STOPS, summarize


SIM = dict(simulation_only=True, hardware_approved=False, policy_approved=False)
ASSETS = dict(scene_sha256="a"*64, urdf_sha256="b"*64)


def event(name, supported=False):
    return dict(event_us=10, diagnosis=dict(
        simulation_only=True, board="R7", run_id=name, observed_us=5_000_010, accepted=1, confirmed=1,
        support="SUPPORTED" if supported else "UNSAFE", support_source="SIM_OBSERVER",
        passive_model=name in PASSIVE, hardware_support="UNKNOWN", restart_allowed=False,
        joint_motion="QUIET", fault="INTERLOCK", brake_axes=0))


@pytest.fixture
def work(tmp_path):
    stops = {}
    for name in STOPS:
        good = name in HANDOVERS or name == "late_catch"
        row = event(name, good)
        row.update(case=name, wire=dict(completed=1), metrics=dict(supported_stop=good),
                   final_veto_stop_confirmed=name in HANDOVERS,
                   final=dict(support_confirmed=False, restart_allowed=False, accepted=1, confirmed=1,
                              completed=250, fresh_axes=4095, local_active=True, brake_sent=0, stop=14,
                              inhibited=False, fault_axes=0, catch_requested=False, motion_state=2),
                   observer=dict(ok=True, fault_latched=True, state=row["diagnosis"]["support"], samples=4001,
                                 early=False, old=False, automatic=False, eligible=False, repeat=False, rebound=False))
        folder = tmp_path/"stops"/name
        folder.mkdir(parents=True)
        (folder/"session.json").write_text(json.dumps(row))
        (folder/"physics.npz").write_bytes(b"trace")
        (folder/"bus.jsonl.gz").write_bytes(b"bus")
        stops[name] = dict(row, sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in folder.iterdir()})
    (tmp_path/"stops/summary.json").write_text(json.dumps(dict(SIM, trials=stops, assets=ASSETS, board="R7", robots=1)))
    motion = dict(displacement_m=.2, joint_samples=100, go_sha256="a"*64, trajectory_sha256="b"*64,
                  audit=dict(completed=5, go_active=60, go_replies=60, crc_errors=0))
    swap = dict(motion, board="R7", actors=["SteeringTrot", "OmniTrot"], generations=[11, 14],
                boot_count=1, stopped=True)
    faults = {n: dict(event(n), motion="UNSAFE", stop=2, traffic_sha256="b"*64) for n in POWER | {"persistent_crc"}}
    faults["persistent_crc"]["stop"] = 14
    faults["persistent_crc"]["diagnosis"].update(brake_axes=11, brake_failed_axes=["RR_calf"],
                                                  local_fault_axes=["RR_calf"])
    hold = dict(fault="UNSUPPORTED_MOTION", observed_us=5_000_000, quiet_samples=401, max_joint_rate_rad_s=.02,
                shutdown_settled=True, healthy_stop=False, restart_allowed=False, traffic_sha256="c"*64)
    for build in ("native", "sanitized"):
        for name, data in (
                ("m38_contracts", dict(ASSETS, replacement=swap, wiring=dict(PCBA=motion, R7=motion))),
                ("m38_faults", dict(trials=faults)),
                ("m40_reversal", dict(trials=dict(forward_reverse=dict(hold, generation=6),
                                                  reverse_forward=dict(hold, generation=7))))):
            (tmp_path/f"{name}-{build}.json").write_text(json.dumps(dict(SIM, **data)))
    return tmp_path


def test_expected_failures_are_not_approvals(work):
    result = summarize(work)
    assert result["f15"] == "FAIL" and not result["restart_allowed"]
    assert (result["handover_supported"], result["passive_supported"], result["stop_unsafe"]) == (5, 1, 9)
    assert result["fault_unsafe"] == 4 and result["reversal_holds"] == 2


@pytest.mark.parametrize("name", ["late_catch", "source", "prior_interlock"])
def test_even_matching_summaries_cannot_change_veto_classification(work, name):
    summary = work/"stops/summary.json"
    session = work/"stops"/name/"session.json"
    data, row = json.loads(summary.read_text()), json.loads(session.read_text())
    row["final_veto_stop_confirmed"] = not row["final_veto_stop_confirmed"]
    session.write_text(json.dumps(row))
    data["trials"][name].update(row)
    data["trials"][name]["sha256"]["session.json"] = hashlib.sha256(session.read_bytes()).hexdigest()
    summary.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="false support or restart"):
        summarize(work)


@pytest.mark.parametrize("name,path,key,value", [
    ("m38_contracts", "wiring.PCBA", "trajectory_sha256", "f"*64),
    ("m38_contracts", "replacement", "stopped", False),
    ("m38_faults", "trials.persistent_crc.diagnosis", "brake_axes", 12),
    ("m38_faults", "trials.interlock.diagnosis", "restart_allowed", True),
    ("m38_faults", "trials", "rail_down", None),
    ("m40_reversal", "", "hardware_approved", True),
    ("m40_reversal", "trials.forward_reverse", "healthy_stop", True),
    ("m40_reversal", "trials.reverse_forward", "quiet_samples", 400),
])
def test_matching_builds_can_both_be_wrong(work, name, path, key, value):
    for file in work.glob(name+"-*.json"):
        row = data = json.loads(file.read_text())
        for field in path.split(".") if path else []:
            row = row[field]
        if value is None:
            del row[key]
        else:
            row[key] = value
        file.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        summarize(work)


@pytest.mark.parametrize("file", ["stops/partial_catch/physics.npz", "m38_faults-sanitized.json"])
def test_changed_evidence(work, file):
    (work/file).write_bytes(b"changed")
    with pytest.raises(ValueError):
        summarize(work)


@pytest.fixture
def blocked():
    sim = dict(SIM, case="blocked", run_ids=["route-1"])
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
