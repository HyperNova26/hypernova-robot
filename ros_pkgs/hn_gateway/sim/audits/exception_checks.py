# SPDX-License-Identifier: Apache-2.0
"""Check exception-specific claims before the common M32 independent 12-axis replay."""
import math

from hn_patrol.engine import length
from hn_patrol.handoff import unfinished
from hn_patrol.inspection import verify_inspection
from audits.mission_audit import check_estimates
from sim_scenarios.mission_routes import route
from sim_records.sensor_replay import check


def evidence(t, campus, folder):
    case = t["case"]
    report, = t["reports"]
    job, = t["queue"]
    run, events, visits = report["run"], report["events"], report["visits"]
    rid, proof = run["id"], run["provenance"]
    early = case == "early"
    reason = run["reason"]
    expected = {"early": ("EARLY_RETURN",), "frame": ("INSPECTION_UNKNOWN",), "scan": ("SCAN_STALE",),
                "disconnect": ("MOTION_LEASE_EXPIRED", "DISCONNECTED")}
    check(case in expected and case == folder.name and reason in expected[case] and t["passed"] is True
          and t["mode"] == proof["mode"] == "SIM" and proof["firmware"] == "hn_control-R7-SIM"
          and proof["control"] == "M32-MuJoCo-Campus-v3" and proof["joint_feedback"] == "IF12_GO_SIM_12"
          and proof["robot"] == "HYPER-v1" and proof["map_version"] == campus.version and proof["campus"]["ready"]
          and proof["pack"] == "sim-6s" and proof["inspection"] == "SIM_PANEL" and not report["charges"]
          and run["status"] == ("CANCELED" if early else "HELD") and run["attempt"] == 1+early
          and run["item_id"] == job["id"] and run["route_id"] == job["route_id"]
          and job["status"] == "PENDING" and run["started_at"] >= job["scheduled_at"]
          and report["segments"] == campus.route(route(campus)), "unbound mission")
    check(events[0]["kind"] == "SELECTED" and all(e["run_id"] == rid for e in (*events, *visits, *report["samples"]))
          and math.isclose(length(report["trajectory"]), report["distance_m"], abs_tol=1e-8)
          and all(.1 <= s["soc"] <= 1. for s in report["samples"]) and report["unfinished"] == unfinished(report),
          "invalid operator history")
    nav = [e["detail"] for e in events if e["kind"] == "NAV2"]
    goals = [e["detail"]["goal"] for e in events if e["kind"] == "GOAL"]
    follow = [e for e in nav if e["event"] == "FollowPath"]
    owners = {e["generation"]: (e["identity"], e["name"]) for e in follow}
    check([g["name"] for g in goals] == (["W1", "EARLY_RETURN"] if early else ["W1"])
          and len(owners) == len(goals) and [(e["identity"], e["name"]) for e in follow] ==
          [([g["id"], rid, i+1], g["name"]) for i, g in enumerate(goals)]
          and all(e["identity"][1] == rid for e in nav)
          and [e["name"] for e in nav if e["event"] == "succeeded"] ==
          (["EARLY_RETURN"] if early else ["W1"] if case == "frame" else [])
          and [e["name"] for e in nav if e["event"] == "canceled"] == ([] if case == "frame" else ["W1"]),
          "incorrect goal, cancellation or visit")
    check([e["detail"]["reason"] for e in events if e["kind"] == "HELD"] ==
          (["PAUSED"] if early else [reason]) and
          [e["detail"]["early"] for e in events if e["kind"] == "REACTIVATED"] == ([True] if early else []),
          "unapproved restart")
    if case == "frame":
        event, = [e for e in events if e["kind"] == "UNKNOWN"]
        visit, = visits
        check(verify_inspection(event, visit)["reason"] == "MISSING" and visit["result"] == "UNKNOWN"
              and report["unfinished"][0]["event_id"] == event["id"], "missing frame accepted")
    else:
        check(not visits, "visit without inspection")
    if early:
        check(not t["pending"] and events[-1]["kind"] == "FINISHED" and events[-1]["detail"]["measured_stop"]
              and [v["status"] for v in report["unfinished"]] == ["UNVISITED", "RETURN_SUBSTITUTED"],
              "incorrect early return")
    else:
        item, = t["pending"]
        check(item["id"] == job["id"] and item["status"] == "HELD" and item["reason"] == reason,
              "lost held mission")
        if case in ("scan", "disconnect"):
            check(t["denied"] == "SIM_RESTART_REQUIRED" and t["final"]["physics"]["terminal"]
                  and (case != "disconnect" or t["old_rejected"] is True), "terminal grant restored")
    return [rid], owners, check_estimates(folder, report)


def scan_pose(row, recent, frozen):
    """M1 publishes current headers with a held position while pose validity is lost."""
    sample = row["m1_pose"]
    valid = sample["validity"] == 1  # hn_interfaces/Validity.VALID
    fresh = any(sample["xy"] == r["estimated"][:2] for r in recent)
    if valid:
        check(fresh, "unmatched valid M1 pose")
        return None
    check(sample["validity"] in (0, 2, 3) and not any(row["applied"])
          and row["sensors"]["reason"] == "SCAN_STALE" and row["sensors"]["latched"]
          and (fresh if frozen is None else sample["xy"] == frozen),
          "unverified frozen M1 pose")
    return sample["xy"]
