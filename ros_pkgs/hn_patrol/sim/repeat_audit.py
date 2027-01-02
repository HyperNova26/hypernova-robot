#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Compare independent recorded campus patrols. No ROS, MuJoCo or device access.

python3 -B repeat_audit.py [--case patrol|library] dir1 dir2 ... > summary.json
Only one group of two or more distinct, successful SIM trips passes.
"""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import sys
import zipfile
import zlib

import numpy as np
import yaml

from gait_assets import PINNED, ROBOT, SCENE, SCENE_FILES, SOURCE, TERRAIN, URDF
from gait_audit import GaitAudit
from long_audit import audit_route

# Allow a standalone audit of a checkout or an unpacked evidence directory.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    from hn_patrol.campus_guard import MAX_AGE_MS
finally:
    sys.path.pop(0)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def digest(obj):
    return hashlib.sha256(json.dumps(obj, sort_keys=True, allow_nan=False, separators=(",", ":")).encode()).hexdigest()


def nav2_hash(path):
    cfg = yaml.safe_load(path.read_text())
    require(cfg["controller_server"]["ros__parameters"]["FollowPath"]["plugin"]
            and cfg["global_costmap"] and cfg["local_costmap"], "incomplete Nav2 configuration")
    # Only the snapshot directory varies. Preserve the basename and every other setting.
    parents = set()
    for server, filename in (("map_server", "map.yaml"), ("filter_mask_server", "keepout_mask.yaml"),
                             ("sim_nogo_server", "sim_nogo.yaml")):
        params = cfg[server]["ros__parameters"]
        src = Path(params["yaml_filename"])
        require(src.name == filename, "wrong Nav2 map source")
        parents.add(src.parent)
        params["yaml_filename"] = filename
    require(len(parents) == 1, "mixed Nav2 map directories")
    return digest(cfg)


def conditions(directory, result, mission, assets):
    hashes = assets["sha256"]
    require(assets["source_commit"] == SOURCE and all(hashes[k] == v for k, v in PINNED.items())
            and assets["actor_sha256"] == hashes["actor.npz"] and assets["urdf_sha256"] == hashes[URDF]
            and assets["scene_sha256"] == hashes[str(SCENE)]
            and all(str(TERRAIN / name) in hashes for name in SCENE_FILES)
            and sum(k.startswith(f"{ROBOT}/meshes/") for k in hashes) == assets["mesh_count"] == 41
            and all(isinstance(v, str) and len(v) == 64 for v in hashes.values()), "incomplete or wrong SIM assets")
    p = mission["run"]["provenance"]
    campus = p["campus"]
    require(p["mode"] == "SIM" and p["control"] == "M10-MuJoCo-Campus-v3" and p["code_sha256"]
            and result["hardware_approved"] is False and result["policy_approved"] is False
            and result["policy"] == 4999 and result["comparison"] is True, "expected unapproved campus SIM")
    require(p["map_version"] == campus["map_version"] == result["campus"]["map_version"]
            and all(campus[k] == result["campus"][k] for k in ("source_commit", "terrain_sha256")),
            "map provenance mismatch")
    if result["case"] == "patrol":
        legs = mission["segments"]
        require(result["station"] == [-48.46, 119.61]
                and [[s["x"], s["y"]] for s in legs[:2]] == [[-43.56, 120.61], [-43.56, 118.61]]
                and [s["inspect"] for s in legs] == [True, True, False]
                and all(s["radius"] == .2 for s in legs), "wrong short patrol itinerary")
    # Older M10/M11 recordings used the same coefficient for planning and metering.
    per_m = p["parameters"]["per_m"]
    control = dict(p, campus={k: campus[k] for k in ("source_commit", "terrain_sha256")},
                   forecast=result.get("forecast_per_planned_m", per_m),
                   meter=result.get("consumption_per_measured_m", per_m), reserve=result.get("reserve", .1),
                   profile=result["audit"]["sha256"], joint_order=result["joint_order"])
    require(control["forecast"] == per_m and control["reserve"] == .1, "inconsistent energy model")
    token = next(e["detail"]["token"] for e in mission["events"] if e["kind"] == "SELECTED")
    tracking = result.get("tracking", "reference")
    require(tracking in ("reference", "margin"), "wrong tracking variant")
    group = dict(case=result["case"], tracking=tracking, approval=token, control=digest(control),
                 waypoints={s["name"]: [s["x"], s["y"]] for s in mission["segments"]},
                 assets=digest(assets), nav2=nav2_hash(directory / "nav2_m10.yaml"))
    if "robustness" in result:
        group["disturbance"] = result["robustness"]["conditions"]
        group["dispatch_ms"] = result["robustness"].get("dispatch_ms")
    if "timing" in result:
        group["timing"] = "M14"
    if "settle" in result:
        group["settle"] = result["settle"]
    if "turn" in result:
        group["turn"] = result["turn"]
    if "refine" in result:
        group["refine"] = result["refine"]
    return group


def measurements(r, trace):
    n, checked = r["step_count"], r["applied_v01_checked"]
    require(type(checked) is int and 0 <= checked - n <= 5000 and 0 < n <= 60000, "invalid recording length")
    require(np.allclose(trace["t"], (checked-n+1+np.arange(n))/50, atol=1e-7, rtol=0), "wrong trace clock")
    for key in ("velocity", "omega", "policy_input", "command", "quat", "q", "dq", "target", "raw", "soc"):
        width = 12 if key in ("q", "dq", "target", "raw") else 4 if key == "quat" else 3
        a = trace[key]
        require(a.shape == ((n,) if key == "soc" else (n, width)) and a.dtype.kind in "fiu"
                and np.isfinite(a).all(), f"invalid {key} trace")
    # Recheck the actual guard input on every moving tick, even when the
    # mission JSON reports success. These two trials have no sensor scaling.
    cmd, lease = trace["command"], trace["lease_ms"]
    require(lease.shape == (n, 3) and np.isfinite(lease).all(), "invalid guard timestamps")
    moving = trace["policy_input"].any(axis=1)
    now, issued, expiry = lease[moving].T
    require(((issued <= now) & (now < expiry) & (expiry <= issued + 80)).all(), "unleased motion")
    require((np.linalg.norm(cmd[:, :2], axis=1) <= 1.).all() and (np.abs(cmd[:, 2]) <= 1.).all(),
            "command above SIM limit")
    if r["passed"]:
        require(len(now) and np.array_equal(trace["policy_input"], cmd), "missing or different commands")
        ready, age = trace["walk_ready"], trace["grid_age_ms"]
        require(ready.shape == age.shape == (n,) and ready.dtype.kind == "b" and ready[moving].all()
                and ((age[moving] >= 0) & (age[moving] < MAX_AGE_MS)).all(), "motion without a current safety check")
    audit, saved = GaitAudit(r["joint_order"]), r["audit"]
    require(saved["complete"] is True and saved["sha256"] == audit.digest and
            saved["profile"] == r["profile"] == audit.profile["profile_id"] and
            saved["samples"] == checked and saved["feedback"]["samples"] == checked*16,
            "incomplete or inconsistent gait audit")
    # Before the trace starts, the stationary warmup has only nominal targets.
    for raw, applied in zip(trace["raw"], trace["target"]):
        audit.target(raw)
        audit.applied(applied)
    actors = r["actor_steps"]
    require(type(actors) is int and audit.rejected <= actors <= n, "invalid actor step count")
    require(audit.raw.steps == saved["raw_outside_steps"] and audit.rounded.steps == saved["outside_after_mrad_rounding"]
            and audit.rejected == saved["outside_either_steps"] == r["projected_steps"], "raw target count mismatch")
    soc = trace["soc"]
    require(0 <= soc.min() <= soc.max() <= 1 and math.isclose(float(soc.min()), r["min_soc"]), "invalid SOC")
    return dict(final_soc=float(soc[-1]), min_soc=float(soc.min()), raw_outside_steps=audit.raw.steps,
                raw_samples=n, actor_steps=actors, projected_steps=audit.rejected)


def stopped(trace, k):
    # Cross-check the reported M1 and 800 Hz dwell flags against 0.5 s of 50 Hz samples.
    w = slice(k-25, k+1)
    return bool(k >= 25 and trace["stopped"][k] and trace["joint_dwell"][k]
                and (np.linalg.norm(trace["velocity"][w, :2], axis=1) < .02).all()
                and (abs(trace["omega"][w, 2]) < .05).all() and (abs(trace["dq"][w]) <= .02).all()
                and not trace["command"][w].any() and not trace["policy_input"][w].any())


def recording(directory):
    r, m, assets = (json.loads((directory / name).read_text()) for name in
                    ("result.json", "mission.json", "assets.json"))
    require(r["case"] in ("patrol", "library"), "unexpected trial case")
    run = m["run"]
    require(isinstance(run["id"], str) and run["id"].strip(), "missing run ID")
    require(isinstance(r["last_reason"], str) and isinstance(run["status"], str)
            and isinstance(m["missed"], list) and all(isinstance(s, str) for s in m["missed"]),
            "invalid mission status or missed stops")
    with np.load(directory / "trace.npz", allow_pickle=False) as saved:
        trace = dict(saved)
    route = audit_route(r, trace, m)
    require(math.isfinite(route["trajectory_m"]), "invalid distance")
    group = conditions(directory, r, m, assets)
    metrics = measurements(r, trace)
    # IDs catch copied directories. A digest of physical poses also catches a
    # repacked copy with a new ID or different file metadata.
    fingerprint = hashlib.sha256(np.ascontiguousarray(trace["xyz"], dtype="<f8")).hexdigest()
    stops, legs = {}, {}
    for leg in route["legs"]:
        name = leg["name"]
        stops[name] = stopped(trace, leg["arrival_step"]) if "arrival_step" in leg else None
        legs[name] = dict(arrival_error_m=leg["arrival_error_m"], max_deviation_m=leg["max_deviation_m"],
                          max_ordered_deviation_m=leg.get("max_ordered_deviation_m"))
    errors = [leg["arrival_error_m"] for leg in legs.values() if leg["arrival_error_m"] is not None]
    terminal = (r["shutdown_stop_confirmed"] is True and r["measured_stop"] is True
                and r["controller_stop"] is True and r["body_and_joints_stop"] is True
                and not r["nav_canceling"] and stopped(trace, r["step_count"] - 1))
    success = (run["status"] == "SUCCEEDED" and r["passed"] is True and route["geometry_ok"]
               and all(stops.values()) and terminal and metrics["min_soc"] >= .1 and r["campus"]["ready"] is True
               and not r["fault"] and r["held_step"] is None and not r["last_reason"] and metrics["projected_steps"] > 0
               and r["events"] == ["acquire", "FollowPath", "succeeded"] * 3)
    status = "succeeded" if success else "held" if run["status"] == "HELD" else "failed"
    return dict(run_id=run["id"], status=status, recorded_status=run["status"], reason=r["last_reason"],
                missed=m["missed"], terminal_stop=terminal, stops=stops, geometry_ok=route["geometry_ok"],
                legs=legs, max_arrival_error_m=max(errors, default=None),
                max_deviation_m=route["max_deviation_m"], trajectory_m=route["trajectory_m"],
                trace_sha256=fingerprint, **metrics), group


def summarize(directories, case=None):
    runs, groups, errors = [], {}, []
    ids, traces = set(), set()
    for src in directories:
        row = dict(directory=str(src))
        runs.append(row)
        try:
            record, group = recording(Path(src))
            row.update(record)
            if record["run_id"] in ids or record["trace_sha256"] in traces:
                row.update(status="duplicate", error="reused run ID or trajectory")
                continue
            ids.add(record["run_id"])
            traces.add(record["trace_sha256"])
            require(case is None or case == group["case"], "unexpected case")
            key = digest(group)
            row["group"] = key
            groups.setdefault(key, group)
        except FileNotFoundError as exc:
            row.update(status="missing", error=str(exc))
        except (OSError, TypeError, ValueError, KeyError, IndexError, AttributeError, ArithmeticError, RecursionError,
                EOFError, zipfile.BadZipFile, zlib.error, yaml.YAMLError) as exc:
            row.update(status="invalid", error=str(exc))
    if len(runs) < 2:
        errors.append("at least two directories required")
    if len(groups) > 1:
        errors.append("mixed conditions")
    for key, group in groups.items():
        rows = [row for row in runs if row.get("group") == key]
        offsets = [r["max_deviation_m"] for r in rows if r["max_deviation_m"] is not None]
        arrivals = [r["max_arrival_error_m"] for r in rows if r["max_arrival_error_m"] is not None]
        group.update(counts=dict(Counter(r["status"] for r in rows)), max_deviation_m=max(offsets, default=None),
                     max_arrival_error_m=max(arrivals, default=None), actor_steps=sum(r["actor_steps"] for r in rows),
                     corridor_margin_m=.5 - max(offsets) if offsets else None,
                     visit_margin_m=.2 - max(arrivals) if arrivals else None,
                     min_final_soc=min(r["final_soc"] for r in rows), min_soc=min(r["min_soc"] for r in rows),
                     raw_outside_steps=sum(r["raw_outside_steps"] for r in rows),
                     raw_samples=sum(r["raw_samples"] for r in rows))
    counts = Counter(r["status"] for r in runs)
    return dict(passed=not errors and counts["succeeded"] == len(runs), hardware_approved=False,
                policy_approved=False, counts=dict(counts), groups=groups, runs=runs, errors=errors)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=("patrol", "library"))
    parser.add_argument("directories", type=Path, nargs="*")
    args = parser.parse_args()
    report = summarize(args.directories, args.case)
    print(json.dumps(report, allow_nan=False, ensure_ascii=False, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
