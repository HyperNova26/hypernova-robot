#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M41 HYPER SIM acceptance. Verification and product acceptance have separate verdicts."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import struct

if __package__:
    from . import safety
else:
    import safety

ROOT = Path(__file__).resolve().parents[3]
INTERFACE = "44c6847207db06d232d8eee19bccab473123f815"
MAP = "c5cefdfcfa8df4245399c3574048bf19390d26da19bd939b8aa7b5324f125799"
OPERATOR_CHECKS = {
    "reject_invalid_rosters", "plaintext_denied", "client_certificate_required",
    "unlisted_ca_signed_certificate_denied", "tls13_verified_service", "origin_downgrade_denied",
    "read_and_revoke_roles_cannot_drive", "authenticated_identity",
    "exclusive_lease_and_certificate_binding", "revoke_requires_current_grant_and_supervisor",
    "revoke_stops_patrol", "revoked_operator_cannot_reclaim", "replacement_stays_held",
    "old_grant_and_ticket_denied", "fresh_approval_required", "no_heartbeat_no_motion",
    "expired_view_is_read_only", "old_token_retired", "delayed_retry_cannot_resume", "restart_locked",
    "updated_roster_excludes_old_client", "restart_old_input_denied", "released_session_denied",
    "history_preserved",
}

require = safety.require


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def read(path):
    return json.loads(path.read_text())


def sim_only(record):
    require(record["simulation_only"] is True and record["hardware_approved"] is False, "not SIM evidence")
    for key in ("policy_approved", "physical_stop_approved", "restart_allowed", "drive_enabled"):
        require(record.get(key, False) is False, "unexpected authorization")


def bench_gate(bench, bus_hash, completed):
    sim_only(bench)
    recorded = bench["recorded"]
    require(bench["passed"] and bench["output_symbols_absent"] and bench["replay_matched"]
            and bench["arm_compile"] and bench["interface"] == INTERFACE
            and bench["tx_frames"] == recorded["tx_frames"] == 0 and recorded["replay_matched"]
            and recorded["source_sha256"] == bus_hash and recorded["board"] == "R7"
            and recorded["reports"] == completed > 0 and recorded["if12_frames"] == 5*completed
            and recorded["go_replies"] == recorded["matched_axes"] == completed*12, "unverified receive-only path")
    require(bench["rejected_configs"] == 34 and bench["captures"] == 94 and len(bench["cases"]) == 8
            and {(c["board"], c["leg"]) for c in bench["cases"]} ==
            {(b, l) for b in ("PCBA", "R7") for l in ("FL", "FR", "RL", "RR")}
            and all(all(c[k] is True for k in ("expiry", "mcu_reboot", "restart", "bus_off", "dma"))
                    for c in bench["cases"]), "incomplete board bindings")


def check_sources(result):
    sim_only(result)
    paths = result["sources"]
    require(paths and all((ROOT/path).resolve().is_relative_to(ROOT) and sha(ROOT/path) == value
                          for path, value in paths.items()), "source version changed")


def ops_gate(ops):
    sim_only(ops)
    checks, tls = ops["checks"], ops["tls"]
    require(ops["passed"] and ops["mode"] == "MOCK" and ops["robot_count"] == 1
            and ops["external_access"] is False and tls["mutual"] is True and tls["version"] == "TLSv1.3"
            and tls["listener"] == "127.0.0.1" and checks.keys() == OPERATOR_CHECKS and all(v is True for v in checks.values()),
            "operator boundary failed")


HOLDS = {"blocked": "INTERVENTION", "stall": "CHARGE_STALLED",
         "missing": "INSPECTION_UNKNOWN", "return": "INTERVENTION"}
CASES = ("patrol-1", "patrol-2", "patrol-3", *HOLDS)
BASELINE = "7cb95ea5cce7fe78f0d1c4b6241f9eef49895fa61fa9858ff00922c7e5cf18ef"


def check_case(case, audit, restart, db_sha):
    sim_only(audit)
    sim_only(restart)
    require(case == "patrol" or case in HOLDS, "unknown scenario")
    ids = audit["run_ids"]
    require(audit["case"] == restart["case"] == case and audit["board"] == "R7" and audit["robots"] == 1
            and audit["policy_approved"] is False and audit["outcome"] == ("SUCCEEDED" if case == "patrol" else "HELD")
            and audit["fault"] == HOLDS.get(case, "") and restart["run_ids"] == ids
            and len(ids) == (2 if case in ("patrol", "stall") else 1), case+" wrong outcome")
    safety.check_physical_evidence(case, audit)
    steps, wire, observer = audit["steps"], audit["wire"], audit["observer"]
    reason = {"missing": "REJOIN_REVIEW", "blocked": "INTERVENTION", "return": "INTERVENTION"}.get(case, "RESTART")
    require(restart["database_sha256"] == db_sha and len(restart["restarts"]) == 2
            and all(r["drive_enabled"] is False and r["stale_denied"] is True and r["active_goals"] == 0
                    and r["reason"] == reason for r in restart["restarts"]), case+" restart")
    return dict(guard=audit["policy"]["guard_run_id"], runs=ids, steps=steps, replies=wire["go_replies"],
                outcome=audit["outcome"], reason=audit["fault"], support=observer["state"],
                final_soc=audit["final_soc"], restarts=len(restart["restarts"]), database_sha256=db_sha)


def unique_runs(cases):
    runs = [i for trial in cases.values() for i in trial["runs"]]
    guards = {trial["guard"] for trial in cases.values()}
    require(set(cases) == set(CASES) and len(guards) == len(CASES) and all(guards)
            and len(runs) == len(set(runs)) == 11 and all(runs), "missing or reused trial")


def manual_timing(folder, expected):
    with (folder/"ticks.jsonl").open() as trace:
        rows = [r for r in map(json.loads, trace) if r["manual"] and any(r["applied"])]
    expiries = [r["manual_until_ms"] for r in rows]
    require(len(rows) == expected > 1 and all(r["ttl_ms"] >= 23 for r in rows)
            and expiries == sorted(expiries), "manual control window")
    # The deadman lifetime is fixed. Differences between expiries therefore
    # measure intervals between ticket stamps, not HTTP round-trip times.
    return dict(min_manual_ttl_ms=min(r["ttl_ms"] for r in rows),
                max_manual_ticket_gap_ms=max(b-a for a, b in zip(expiries, expiries[1:])))


def patrols(root, build, data):
    import sim_bundle
    from audits import restart_audit
    from audits import patrol_audit
    from audits import patrol_stability

    bundle = sim_bundle.bundle(root, build, m36=True)
    require(bundle == read(root/"m32-build.json") and bundle["reference"] == INTERFACE, "unexpected build")
    cases = {}
    for name in CASES:
        case = name.split("-")[0]
        folder = root/name
        require(read(folder/"bundle.json") == bundle, case+" mixed build")
        # Recompute the audit from raw HTTP, DDS, SQLite, MCU and MuJoCo traces.
        audit = patrol_audit.verify(folder, root, data, build/"sanitized/loop_bridge")
        restart = restart_audit.recover(folder, m36=True)
        require(json.loads(json.dumps(audit, allow_nan=False)) == read(folder/"audit.json")
                and restart == read(folder/"restart.json"), name+" replay mismatch")
        trial = cases[name] = check_case(case, audit, restart, sha(folder/"patrol.db"))
        if case == "patrol":
            trial.update(manual_timing(folder, audit["manual_steps"]))
        trial["evidence"] = {f: sha(folder/f) for f in ("bundle.json", "m36.json", "ticks.jsonl", "physics.npz",
                                                       "bus.jsonl.gz", "audit.json", "restart.json")}
        print("Verified", name, trial["outcome"], trial["reason"], trial["steps"], flush=True)
    unique_runs(cases)
    stability = patrol_stability.verify(root)
    require(stability == read(root/"m40.json"), "inconsistent patrol summary")
    return cases, stability["trials"], bundle


def check_arm(build):
    arm = build/"m28_arm"
    report = read(arm/"report.json")
    sim_only(report)
    binary = (arm/"result.bin").read_bytes()
    require(report["cpu"] == "Cortex-M4" and report["native_match"] is True
            and binary == (build/"native/vectors.bin").read_bytes() == (build/"sanitized/vectors.bin").read_bytes()
            and list(struct.unpack("<16I", binary)) == report["result_words"], "Cortex-M4 result mismatch")
    return sha(arm/"result.bin")


def shared_inputs(firmware, patrol, fw_build, sim_build, *, scene_case="patrol-1"):
    stops = read(firmware/"stops/summary.json")
    scene = read(patrol/scene_case/"source.json")
    require(all(stops[k] == scene[k] for k in ("assets", "mujoco", "numpy")), "mixed physical models")
    # Host bridges contain build paths. Compare the freestanding MCU objects
    # and deterministic device results produced in each independent build.
    def components(folder):
        objects = sorted(folder.glob("*.o"))
        require(len(objects) == 12, "missing MCU objects")
        files = objects + [folder/"hn_sim_limits.h"]
        for mode in ("native", "sanitized"):
            files.extend(folder/mode/f for f in ("vectors.bin", "runtime.jsonl", "board.jsonl",
                                                 "support.jsonl", "partial.jsonl"))
        return {str(f.relative_to(folder)): sha(f) for f in files}

    hashes = components(fw_build)
    require(hashes == components(sim_build), "mixed MCU builds")
    return hashes


def localization(loc):
    expected = dict(near_station="UNIQUE_ON_GRID", north="UNIQUE_ON_GRID", south="UNIQUE_ON_GRID",
                    repeated_geometry="AMBIGUOUS", open_demo_goal="INSUFFICIENT_RETURNS",
                    actual_station_off_grid="MAP_MISMATCH", encoder_shift="MAP_MISMATCH", missing_beam="INVALID_SCAN",
                    unknown_heading="INDEPENDENT_HEADING_REQUIRED", sampling_boundary="GRID_BOUNDARY_TIE")
    sim_only(loc)
    cases = loc["cases"]
    require(loc["checks_passed"] is True and loc["map_version"] == MAP and loc["range_m"] == 3.
            and loc["acceptance_granted"] is False and loc["motion_authorized"] is False
            and len(cases) == len(expected) and {r["case"]: r["reason"] for r in cases} == expected
            and all(r["decision"] == "HOLD" and r["motion_authorized"] is False for r in cases), "global recovery")
    return dict(f16="PARTIAL", holds=len(cases), reasons=expected)


def policy(review, bundle):
    from control_trials.policy_trial import FAULTS
    path = review/"policy-native.json"
    require(sha(path) == sha(review/"policy-sanitized.json"), "policy replay mismatch")
    report = read(path)
    sim_only(report)
    actor, trials = report["actor"], report["trials"]
    require(report["board"] == "R7" and actor["source_commit"] == INTERFACE and actor["iteration"] == 4999
            and actor["actor_sha256"] == bundle["actor_sha256"] and actor["policy_approved"] is False
            and actor["hardware_approved"] is False and set(trials) == {"switch", *FAULTS}, "policy identity")
    switch = trials["switch"]
    require(switch["actors"] == ["SteeringTrot", "OmniTrot"] and switch["generations"] == [11, 14]
            and switch["stopped"] is True and switch["boot_count"] == 1, "unstopped replacement")
    for case, reason in FAULTS.items():
        trial = trials[case]
        require(trial["reason"] == reason and trial["brake_answers"] == 12 and trial["begins_after_rejection"] == 0,
                case+" missing veto")
    raw = trials["raw4999"]
    require(raw["reason"] == "TARGET_LIMIT" and raw["accepted_before_rejection"] > 0, "learned policy untested")
    return dict(actors=switch["actors"], refusals=len(FAULTS), raw4999=raw["reason"],
                accepted_before_rejection=raw["accepted_before_rejection"], sha256=sha(path))


def boundaries(root, review, cases):
    guard = read(root/"m38-guard.json")
    sim_only(guard)
    expected = dict.fromkeys(("version", "estop", "held", "one_mode", "clock", "old", "future"), "HEALTH_UNSAFE")
    require(guard["outcomes"] == dict(expected, frozen="HEALTH_STALE") and guard["if07_preserved"] is True
            and guard["nonzero"] == guard["diagnostic_grants"] == 0 and guard["velocity_samples"] > 0, "guard")
    bench = read(review/"bench/bench.json")
    first = cases["patrol-1"]
    bench_gate(bench, first["evidence"]["bus.jsonl.gz"], first["steps"])
    ops = read(review/"ops.json")
    check_sources(ops)
    ops_gate(ops)
    loc = read(review/"localization.json")
    check_sources(loc)
    return dict(guard=guard, operator_checks=len(ops["checks"]), receive_only=bench["recorded"],
                localization=localization(loc))


def cumulative(baseline, stops, loc):
    # Preserve the scope and identity of the earlier F01-F20 assessment.
    if baseline is None:
        return None
    require(sha(baseline) == BASELINE, "M34 baseline mismatch")
    prior = read(baseline)
    sim_only(prior)
    features = {k: v["SIM"]["status"] for k, v in prior["features"].items()}
    require(set(features) == {f"F{i:02}" for i in range(1, 21)}
            and all(v["REAL"] == "NOT_RUN" for v in prior["features"].values()), "incomplete F01-F20")
    features.update(F15=stops["f15"], F16=loc["f16"])
    return dict(baseline_sha256=BASELINE, sim=features, counts=dict(Counter(features.values())),
                real={"NOT_RUN": len(features)})


def evaluate(root, firmware, review, data, baseline):
    def build(work):
        entries = [s.split(": ", 1)[1] for s in (work/"m22.log").read_text().splitlines()
                   if s.startswith("M22 build and reports: ")]
        require(len(entries) == 1 and Path(entries[0]).resolve().parent == work.resolve(), "foreign M22 build")
        return Path(entries[0])

    fw_build, sim_build = build(firmware), build(root)
    hashes = shared_inputs(firmware, root, fw_build, sim_build)
    arm = check_arm(fw_build)
    stops = safety.summarize(firmware)
    cases, trials, bundle = patrols(root, sim_build, data)
    checks = boundaries(root, review, cases)
    policies = policy(review, bundle)
    matrix = cumulative(baseline, stops, checks["localization"])
    status = {"F15": stops["f15"], "F16": checks["localization"]["f16"]}
    verdict = "FAILED" if "FAIL" in status.values() else "PENDING_REVIEW"
    files = [review/"ops.json", review/"localization.json", review/"bench/bench.json",
             root/"m38-guard.json", root/"m40.json", root/"m32-build.json", firmware/"stops/summary.json"]
    files.extend(firmware/f"{name}-native.json" for name in ("m38_contracts", "m38_faults", "m40_reversal"))
    return dict(simulation_only=True, hardware_approved=False, policy_approved=False, restart_allowed=False,
                physical_stop_approved=False, real_trials=0, robots_per_trial=1, reference=INTERFACE,
                evidence_verified=True, verdict=verdict, unresolved=status, safety=stops, arm_sha256=arm, policy=policies,
                patrols=trials, scenarios=cases, boundaries=checks, cumulative=matrix, shared_sha256=hashes,
                evidence_sha256={p.name: sha(p) for p in files})


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "firmware", "review", "data"):
        cli.add_argument("--"+name, type=Path, required=True)
    cli.add_argument("--baseline", type=Path)
    args = cli.parse_args()
    if not __debug__:
        cli.error("simulation requires assertions")
    result = evaluate(**vars(args))
    with (args.review/"acceptance.json").open("x") as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write("\n")
    print("M41 evidence verified. Acceptance", result["verdict"], result["unresolved"], "REAL not run.")


if __name__ == "__main__":
    main()
