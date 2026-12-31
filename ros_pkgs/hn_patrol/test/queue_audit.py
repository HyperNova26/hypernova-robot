#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M20. Check two patrols, an intervening charge and one uninterrupted SIM clock."""
import argparse
import json
from pathlib import Path

import numpy as np

import fastdds_audit
import repeat_audit
import settle_audit
from freshness_trial import verify_window
from long_audit import audit_route
from queue_report import verify_reports
from refine_audit import verify_service
from robustness_trial import require, verify_trial
from timing_trial import timing_metrics


def _legs(r, a, reports, boundary):
    result = []
    for report, left, right in zip(reports, (0, boundary), (boundary, r["step_count"])):
        phases = [dict(p, step=p["step"]-left) for p in r["phases"] if left <= p["step"] < right]
        part = dict(r, step_count=right-left, phases=phases, mission=report["run"])
        signals = {key: value[left:right] for key, value in a.items()}
        route = audit_route(part, signals, report)
        arrival = settle_audit.verify_settle(part, signals, report, 5)
        success = report["run"]["status"] == "SUCCEEDED"
        require(route["geometry_ok"] == arrival["arrivals_ok"] == success
                and (success or not arrival["verify_ticks"]), "incorrect queue arrival")
        result.append(dict(completed=success, trajectory_m=route["trajectory_m"],
                           deviation_m=route["max_deviation_m"], verify_ticks=arrival["verify_ticks"]))
    return result


def verify_energy(r, a, charge, boundary):
    """Reconstruct the pack from trunk motion, inspections and charger feedback."""
    n, phases = r["step_count"], r["phases"]
    stall = r["queue"]["case"] == "stall"
    pack, soc, measured = (a[key] for key in ("pack_soc", "soc", "decision_soc"))
    clock, dock, current = a["observed_at"], a["docked"], a["charging"]
    require(all(x.shape == (n,) and x.dtype.kind == "f" and np.isfinite(x).all()
                for x in (clock, pack, soc, measured)) and (np.diff(clock) > 0).all()
            and dock.shape == current.shape == (n,) and dock.dtype.kind == current.dtype.kind == "b",
            "invalid battery telemetry")
    require(r["forecast_per_planned_m"] == r["consumption_per_measured_m"] == .002
            and .1 <= pack.min() <= pack.max() <= 1 and .1449 <= pack[0] <= .145
            and np.array_equal(measured[1:], soc[:-1]), "pack reset or mismatched observation")
    inspection = np.zeros(n)
    for before, after in zip(phases, phases[1:]):
        if before["phase"] == "INSPECT":
            require(after["phase"] == "PREPARE", "missing inspection exit")
            inspection[after["step"]] = .002
    require(np.count_nonzero(inspection) == (2 if stall else 4), "missing inspection cost")
    metres = np.linalg.norm(np.diff(a["xyz"][:, :2], axis=0), axis=1)
    debit = .002*metres + inspection[1:]
    credit = current[1:] * (0. if stall else .01)
    require(abs(metres.sum()-r["trajectory_m"]) < 1e-8
            and np.allclose(np.diff(pack), credit-debit, rtol=0., atol=1e-12),
            "pack gain or consumption disagrees with motion")
    # M1 receives float32 readings before the gateway debits a completed
    # inspection. Match recent published samples after the initial warmup.
    recent = np.lib.stride_tricks.sliding_window_view((pack+inspection).astype(np.float32), 7)
    require((recent == soc[6:, None]).any(axis=1).all(), "unmatched BMS observation")
    ticks = np.arange(n)
    charging = np.flatnonzero(current)
    require(len(charging) and charging[0] == boundary+3, "wrong current onset")
    last = int(charging[-1])
    released = last+10
    require(released+1 < n and np.array_equal(current, (ticks >= boundary+3) & (ticks <= last))
            and np.array_equal(dock, (ticks >= boundary+2) & (ticks < released))
            and not a["window_request"][boundary:released+1].any()
            and not a["policy_input"][boundary:released+1].any()
            and (np.linalg.norm(a["xyz"][boundary:released+1, :2]-r["station"], axis=1) <= .2).all(),
            "unsafe current, contact or separation")
    require(charge["initial_soc"] == measured[boundary] and charge["final_soc"] == measured[released]
            and all(clock[k] <= charge[key] < clock[k+1] for key, k in (
                ("created_at", boundary), ("docked_at", boundary+2), ("started_at", boundary+3),
                ("ended_at", last+1), ("separated_at", released))), "charger clock or SOC mismatch")
    if stall:
        require(last == r["held_step"] and (measured[boundary:] < charge["required_soc"]).all(),
                "unproven charge interruption")
    else:
        require((measured[boundary:last] < charge["required_soc"]).all()
                and measured[last] >= charge["required_soc"] and not a["charge_item"][released]
                and a["charge_item"][released-1] == charge["item_id"], "incorrect release threshold")


def verify_ownership(r, a, reports, boundary):
    """Match each actual movement window to its own approved Nav2 generation."""
    n = r["step_count"]
    owner = np.zeros(n, int)
    log = [e["detail"] for m in reports for e in m["events"]
           if e["kind"] == "NAV2" and e["detail"]["event"] == "acquire"]
    phases = r["phases"]
    intervals = [(p, phases[i+1]) for i, p in enumerate(phases) if p["phase"] == "NAV"]
    require(len(log) == len(intervals), "missing Nav2 interval")
    moving = a["policy_input"].any(axis=1)
    for entry, (start, finish) in zip(log, intervals):
        first, last = start["step"]+1, finish["step"]
        require(finish["phase"] == "VERIFY" and start["goal"] == finish["goal"] == entry["name"]
                and moving[first:last+1].any(), "wrong navigation phase")
        owner[first:last+1] = entry["generation"]
    require((owner[moving] > 0).all() and np.array_equal(owner[moving], a["lease_generation"][moving]),
            "movement outside the assigned Nav2 goal")
    first, second = (m["run"] for m in reports)
    held = second["status"] == "HELD"
    require(first["initial_soc"] == a["decision_soc"][0]
            and first["final_soc"] == a["decision_soc"][boundary-1]
            and second["initial_soc"] == a["decision_soc"][boundary]
            and (a["item"][boundary:n if held else n-1] == second["item_id"]).all()
            and (held or second["final_soc"] == a["decision_soc"][-1]), "wrong item or battery handoff")
    recent = np.lib.stride_tricks.sliding_window_view(a["xyz"][:, :2], 7, axis=0)
    errors = np.linalg.norm(recent-a["nav_observed_xy"][6:, :, None], axis=1)
    require((errors.min(axis=1) < 1e-6).all(), "M1 pose outside recent physics samples")


def verify(r, a, mission, directory):
    """Use the same raw observations for the live verdict and independent audit."""
    q, n = r["queue"], r["step_count"]
    reports, state = mission["reports"], mission["state"]
    db = verify_reports(reports, mission["queue"], q["case"])
    require(q["run_ids"] == db["run_ids"] and q["start_soc"] == .145 and r["reserve"] == .1
            and r["robustness"]["name"] == "combined13" and r["freshness"]["mode"] == "latest"
            and r["fastdds"]["mode"] == "sync", "different M20 configuration")
    fastdds_audit.runtime(r["fastdds"])
    assets = json.loads((directory / "assets.json").read_text())
    for m in reports:
        repeat_audit.conditions(directory, r, m, assets)
    measures = repeat_audit.measurements(dict(r, passed=True), a)
    feedback = r["audit"]["feedback"]
    require(r["shutdown_stop_confirmed"] and r["measured_stop"] and r["body_and_joints_stop"]
            and r["controller_stop"] and not r["nav_canceling"] and repeat_audit.stopped(a, n-1)
            and r["campus"]["ready"] and r["campus"]["received"] > 1 and r["lidar_scans"]
            and r["lidar_points"] and r["contact_steps"] and not r["self_contacts"] and not r["fault"]
            and not feedback["upstream_model"]["outside_steps"] and not feedback["velocity"]["outside_steps"]
            and 0 <= r["peak_tilt_deg"] < 35 and r["min_soc"] >= .1, "unsafe or incomplete M20 trial")
    require(all(len(x) == n and x.dtype.kind in "biuf" and np.isfinite(x).all() for x in a.values()),
            "invalid M20 sample")
    check = verify_trial(r, a)
    verify_service(r, a)
    timing_metrics(r, a)
    window = verify_window(dict(r, passed=True), a)
    moving = a["policy_input"].any(axis=1)
    # authority_active is sampled after servicing callbacks. The last NAV
    # input can still have been valid just before VERIFY withdrew ownership.
    require(not window["veto_steps"] and not a["lease_latched"].any()
            and not a["lease_retired"][moving].any() and not a["lease_zero_grant"][moving].any()
            and a["lease_watched"][moving].all() and not moving[0]
            and a["authority_active"][:-1][moving[1:]].all()
            and (a["lease_generation"][moving] == a["lease_nav_generation"][moving]).all()
            and np.unique(a["lease_generation"][moving]).tolist() == db["generations"],
            "missing active M20 lease")
    second = np.flatnonzero(a["item"] == db["item_ids"][1])
    require(len(second) > 0 and second[0] > 25, "missing second patrol")
    boundary = int(second[0])
    require(repeat_audit.stopped(a, boundary-1) and not a["item"][boundary-1]
            and (a["item"][:boundary-1] == db["item_ids"][0]).all(), "unsafe queue handoff")
    verify_energy(r, a, reports[1]["charges"][0], boundary)
    legs = _legs(r, a, reports, boundary)
    verify_ownership(r, a, reports, boundary)
    stall = q["case"] == "stall"
    charge = np.flatnonzero(a["charge_item"])
    require(len(charge) and charge[0] == boundary and np.all(np.diff(charge) == 1)
            and (a["charge_item"][charge] == db["charge_id"]).all()
            and not moving[charge].any() and a["stopped"][charge].all() and a["joint_dwell"][charge].all()
            and not (a["charging"] & ~a["docked"]).any() and a["charging"].any()
            and not a["docked"][-1] and not a["charging"][-1], "unsafe charging interval")
    # The teardown tick explicitly disconnects the owner after capturing
    # the final physics sample. An idle ARMED queue must then enter HELD.
    require(state["queue_version"] == a["queue_version"][-1] + int(not stall)
            and (np.diff(a["queue_version"]) >= 0).all()
            and not r["canceled"] and r["nav_actions"] == len(db["generations"])
            and r["events"] == ["acquire", "FollowPath", "succeeded"]*r["nav_actions"], "wrong navigation order")
    if stall:
        h = r["held_step"]
        require(type(h) is int and boundary < h <= n-51 and not moving[boundary:].any()
                and r["last_reason"] == state["reason"] == "CHARGE_STALLED"
                and state["phase"] == state["queue_state"] == "HELD"
                and state["run_id"] == q["run_ids"][1] and charge[-1] == n-1, "stall escaped hold")
    else:
        require(r["phases"][-1]["phase"] == "IDLE" and not a["item"][-1]
                and state["phase"] == state["queue_state"] == "HELD" and state["reason"] == "DISCONNECTED"
                and not state["run_id"] and r["held_step"] is None and not r["last_reason"]
                and moving[charge[-1]+1:].any(), "missing second departure")
    return dict(**db, **measures, legs=legs, handoff_step=boundary, charging_ticks=int(a["charging"].sum()),
                physics_steps=feedback["samples"], delivered=check["delivery"]["delivered"])


def summarize(directories):
    """Retain rejected attempts. Two independent trials per case establish repetition."""
    rows, runs, domains, traces, profiles = [], set(), set(), set(), set()
    for directory in directories:
        path = Path(directory)
        row = dict(directory=str(directory), passed=False)
        rows.append(row)
        try:
            r = json.loads((path/"result.json").read_text())
            row.update(case=r["queue"]["case"], recorded_passed=r["passed"], reason=r["last_reason"])
            mission = json.loads((path/"mission.json").read_text())
            with np.load(path/"trace.npz", allow_pickle=False) as saved:
                a = dict(saved)
            summary = verify(r, a, mission, path)
            row.update(summary)
            require(r["passed"] is True and summary == r["queue_check"], "original trial failed or summary changed")
            info = fastdds_audit.runtime(r["fastdds"])
            latency = fastdds_audit.timing(r, a)
            fastdds_audit.resources(dict(latency=latency), json.loads((path/"resources.json").read_text()))
            profile = repeat_audit.conditions(path, r, mission["reports"][0], json.loads((path/"assets.json").read_text()))
            signature = repeat_audit.digest(dict(profile=profile, libraries=info["libraries"]))
            fingerprint = repeat_audit.digest(a["xyz"].tolist())
            require(not runs.intersection(summary["run_ids"]) and info["domain"] not in domains
                    and fingerprint not in traces, "duplicate M20 execution, domain or trajectory")
            profiles.add(signature)
            traces.add(fingerprint)
            runs.update(summary["run_ids"])
            domains.add(info["domain"])
            row.update(passed=True, domain=info["domain"], profile=signature, trace_sha256=fingerprint,
                       trajectory_m=r["trajectory_m"], self_contact_steps=r["self_contacts"])
        except settle_audit.INVALID as exc:
            row.update(error=str(exc))
    counts = {case: sum(r["passed"] and r["case"] == case for r in rows) for case in ("complete", "stall")}
    passed = bool(rows) and all(r["passed"] for r in rows) and len(profiles) == 1
    return dict(passed=passed, repeat_passed=passed and min(counts.values()) >= 2, counts=counts, runs=rows,
                errors=["different M20 profiles"] if len(profiles) > 1 else [],
                hardware_approved=False, policy_approved=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directories", type=Path, nargs="+")
    outcome = summarize(parser.parse_args().directories)
    print(json.dumps(outcome, indent=2, allow_nan=False, ensure_ascii=False))
    raise SystemExit(0 if outcome["passed"] else 1)
