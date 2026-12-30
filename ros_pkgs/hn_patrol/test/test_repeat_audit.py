# SPDX-License-Identifier: Apache-2.0
"""Tiny, independent traces with the M10/M11 files and actual audit code."""
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest
import yaml

from gait_assets import PINNED, ROBOT, SCENE, SCENE_FILES, SOURCE, TERRAIN, URDF
from gait_audit import GaitAudit, PROFILE
from repeat_audit import digest, summarize


@pytest.mark.parametrize("args", [
    ["patrol", "1"], ["library", "10"], ["patrol", "-2"], ["compound", "2"],
    ["crossing"], ["library", "2", "extra"],
])
def test_batch_rejects_bad_args_before_build(args):
    script = Path(__file__).with_name("verify_sim.sh")
    proc = subprocess.run(["bash", str(script), "--gait-repeat", *args],
                          capture_output=True, text=True, timeout=5)
    assert proc.returncode == 2 and "Usage:" in proc.stderr and not proc.stdout


def make(directory, run_id, *, offset=.01, detour=False):
    directory.mkdir()
    station = [-48.46, 119.61]
    campus = dict(map_version="v3", source_commit="source", terrain_sha256="terrain", ready=True)
    provenance = dict(mode="SIM", control="M10-MuJoCo-Campus-v3", map_version="v3", campus=campus,
                      parameters=dict(per_m=.002), code_sha256="version")
    run = dict(id=run_id, route_id=1, status="SUCCEEDED", attempt=1, provenance=provenance)
    mission = dict(run=run, revision=1, segments=[], visits=[], missed=[],
                   events=[dict(kind="SELECTED", run_id=run_id, detail={})])
    phases, coords = [], [station]
    def phase(name, goal=None):
        phases.append(dict(step=len(coords)-1, phase=name, goal=goal, xy=coords[-1], body_and_joints_still=True))

    phase("PREPARE")
    for i, (name, end) in enumerate(zip(("W1", "W2", "HOME"), ([-43.56, 120.61], [-43.56, 118.61], station))):
        start = coords[-1]
        path = [start, end]
        if detour and i == 0:
            path.insert(1, np.mean(path, axis=0).tolist())
        mission["segments"].append(dict(name=name, path=path, x=end[0], y=end[1], yaw=None, required=True,
                                        inspect=i < 2, radius=.2, corridor=.5, map_version="v3"))
        goal = dict(name=name, run_id=run_id, attempt=1, id=name+"-id", kind="PATROL", x=end[0], y=end[1])
        mission["events"].append(dict(kind="GOAL", detail={"goal": goal}))
        mission["visits"].append(dict(idx=i, name=name, goal_id=goal["id"], run_id=run_id, attempt=1,
                                      result="NORMAL" if i < 2 else "ARRIVED"))
        coords.append(start)
        phase("NAV", name)
        coords.extend(np.linspace(start, end, 15).tolist())
        phase("VERIFY", name)
        coords.extend([end] * 27)
        if i < 2:
            phase("INSPECT", name)
            coords.extend([end] * 25)
        phase("PREPARE" if i < 2 else "IDLE")
    coords[9][1] += offset
    mission["events"][0]["detail"]["token"] = digest([1, 1, "v3", mission["segments"], [station]*2])
    n = len(coords)
    joints = json.loads(PROFILE.read_text())["joints"]
    audit = GaitAudit(joints)
    target = np.tile([j["nominal_rad"] for j in joints.values()], (n, 1))
    raw = target.copy()
    raw[5, list(joints).index("FL_hip_joint")] = .8
    zero = np.zeros((n, 3))
    cmd = zero.copy()
    cmd[5, 0] = .3
    trace = dict(t=(np.arange(n)+1)/50, xyz=np.column_stack((coords, np.ones(n))), nav_observed_xy=coords,
                 stopped=np.ones(n, bool), joint_dwell=np.ones(n, bool), soc=np.full(n, .5),
                 velocity=zero, omega=zero, q=target, dq=np.zeros_like(target), raw=raw, target=target,
                 quat=np.tile([1., 0., 0., 0.], (n, 1)), policy_input=cmd, command=cmd,
                 walk_ready=np.ones(n, bool), grid_age_ms=np.zeros(n),
                 lease_ms=np.tile([101., 100., 180.], (n, 1)))
    profile = audit.profile["profile_id"]
    result = dict(mission=run, phases=phases, step_count=n, station=station, case="patrol", passed=True,
                  hardware_approved=False, policy_approved=False, policy=4999, comparison=True, campus=campus,
                  applied_v01_checked=n, actor_steps=50, joint_order=list(joints), profile=profile,
                  audit=dict(samples=n, complete=True, sha256=audit.digest, profile=profile, raw_outside_steps=1,
                             outside_after_mrad_rounding=1, outside_either_steps=1, feedback=dict(samples=n*16)),
                  projected_steps=1, min_soc=.5, shutdown_stop_confirmed=True, measured_stop=True,
                  controller_stop=True, body_and_joints_stop=True, nav_canceling=False, held_step=None, fault="",
                  last_reason="", events=["acquire", "FollowPath", "succeeded"] * 3)
    hashes = dict(PINNED)
    hashes.update({f"{ROBOT}/meshes/{i}.stl": "1"*64 for i in range(41)})
    hashes.update({str(TERRAIN / name): "2"*64 for name in SCENE_FILES})
    assets = dict(sha256=hashes, source_commit=SOURCE, actor_sha256=hashes["actor.npz"], urdf_sha256=hashes[URDF],
                  scene_sha256=hashes[str(SCENE)], mesh_count=41)
    config = dict(controller_server=dict(ros__parameters=dict(FollowPath=dict(plugin="RPP"))),
                  global_costmap=dict(enabled=True), local_costmap=dict(enabled=True))
    for server, filename in (("map_server", "map.yaml"), ("filter_mask_server", "keepout_mask.yaml"),
                             ("sim_nogo_server", "sim_nogo.yaml")):
        config[server] = dict(ros__parameters=dict(yaml_filename=str(directory / "campus_v3" / filename)))
    (directory / "nav2_m10.yaml").write_text(yaml.safe_dump(config))
    for stem, record in (("assets", assets), ("result", result), ("mission", mission)):
        (directory / f"{stem}.json").write_text(json.dumps(record))
    np.savez_compressed(directory / "trace.npz", **trace)
    return directory


def test_matching_repetitions_in_distinct_snapshot_directories(tmp_path):
    a, b = make(tmp_path/"first", "a"), make(tmp_path/"second", "b", offset=.02)
    r = summarize([a, b], case="patrol")
    assert r["passed"] and r["counts"] == {"succeeded": 2}
    assert not r["hardware_approved"] and not r["policy_approved"]
    group, = r["groups"].values()
    assert group["raw_samples"] > group["actor_steps"] == 100 and group["raw_outside_steps"] == 2
    assert 0 < group["max_deviation_m"] < .03 and group["min_final_soc"] == .5
    assert group["corridor_margin_m"] == .5 - group["max_deviation_m"]
    assert group["visit_margin_m"] == .2
    assert r["runs"][0]["legs"]["HOME"]["arrival_error_m"] == 0.
    assert r["runs"][1]["stops"] == {"W1": True, "W2": True, "HOME": True}
    assert not summarize([a])["passed"] and not summarize([a, b], case="library")["passed"]


@pytest.mark.parametrize("issue", ["run_id", "trace", "route", "assets", "controller", "tracking"])
def test_cannot_pool_copies_or_mixed_conditions(tmp_path, issue):
    a = make(tmp_path/"a", "a")
    b = make(tmp_path/"b", "a" if issue == "run_id" else "b", offset=.01 if issue == "trace" else .02,
             detour=issue == "route")
    if issue == "controller":
        cfg = b / "nav2_m10.yaml"
        cfg.write_text(cfg.read_text().replace("RPP", "other"))
    if issue in ("assets", "tracking"):
        path = b / ("assets.json" if issue == "assets" else "result.json")
        obj = json.loads(path.read_text())
        if issue == "assets":
            obj["sha256"][f"{ROBOT}/meshes/0.stl"] = "a" * 64
        else:
            obj["tracking"] = "margin"
        path.write_text(json.dumps(obj))
    r = summarize([a, b])
    assert not r["passed"]
    if issue in ("run_id", "trace"):
        assert r["counts"] == {"succeeded": 1, "duplicate": 1}
    else:
        assert len(r["groups"]) == 2 and "mixed conditions" in r["errors"]


@pytest.mark.parametrize("issue", ["moving", "lateral", "raw", "missing_file", "corrupt", "gap",
                                  "expired", "oversized_lease", "sim_limit", "swapped_command", "stale", "unready"])
def test_saved_success_cannot_hide_a_bad_record(tmp_path, issue):
    a, b = make(tmp_path/"a", "a"), make(tmp_path/"b", "b", offset=.02)
    path = b / "trace.npz"
    with np.load(path, allow_pickle=False) as saved:
        t = dict(saved)
    if issue == "missing_file":
        path.unlink()
    elif issue == "corrupt":
        path.write_bytes(b"bad")
    else:
        if issue == "moving":
            t["dq"][-10, 0] = .03
        elif issue == "lateral":
            t["xyz"][9, 1] += .7
        elif issue == "raw":
            t["raw"][:] = t["target"]
        elif issue == "gap":
            t["t"][5] += .02
        elif issue == "expired":
            t["lease_ms"][5, 0] = 180.
        elif issue == "stale":
            t["grid_age_ms"][5] = 2500.
        elif issue == "unready":
            t["walk_ready"][5] = False
        elif issue == "oversized_lease":
            t["lease_ms"][5, 2] = 181.
        elif issue == "sim_limit":
            t["command"][5, 2] = t["policy_input"][5, 2] = 1.001
        elif issue == "swapped_command":
            t["command"][5, 0] = .4
        np.savez_compressed(path, **t)
    r = summarize([a, b])
    assert not r["passed"] and r["counts"]["succeeded"] == 1
    expected = "failed" if issue in ("moving", "lateral") else "missing" if issue == "missing_file" else "invalid"
    assert r["runs"][1]["status"] == expected


def test_cli_reports_missing_inputs_as_json(tmp_path):
    proc = subprocess.run([sys.executable, "-B", str(Path(__file__).with_name("repeat_audit.py")),
                           str(tmp_path/"missing"), str(tmp_path/"other")], capture_output=True, text=True)
    assert proc.returncode != 0 and json.loads(proc.stdout)["counts"] == {"missing": 2}


def test_stopped_hold_does_not_count_as_a_completed_patrol(tmp_path):
    a, b = make(tmp_path/"a", "a"), make(tmp_path/"b", "b", offset=.02)
    m, r = (json.loads((b / name).read_text()) for name in ("mission.json", "result.json"))
    m["run"]["status"] = "HELD"
    m["visits"].pop()
    m["missed"] = ["HOME"]
    r.update(mission=m["run"], last_reason="NAV_FAILED", passed=False, held_step=r["step_count"]-1)
    r["phases"][-1].update(phase="HELD")
    (b / "mission.json").write_text(json.dumps(m))
    (b / "result.json").write_text(json.dumps(r))
    summary = summarize([a, b])
    assert not summary["passed"] and summary["counts"] == {"succeeded": 1, "held": 1}
    held = summary["runs"][1]
    assert held["terminal_stop"] and held["missed"] == ["HOME"] and held["stops"]["HOME"] is None
