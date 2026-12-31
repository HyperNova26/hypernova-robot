#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Recompute a campus gait from recorded velocity inputs. No ROS or devices."""
import argparse
import json
from pathlib import Path

import numpy as np

from gait_assets import SCENE, validate_assets
from long_audit import audit_route


def check_trace(result, trace):
    """The only unlogged interval is the zero-input startup before the first tick."""
    n = result["step_count"]
    warmup = result["applied_v01_checked"] - n
    short = result["case"] == "patrol" and "robustness" in result
    if ((not short and result["case"] != "library") or result["comparison"] is not True or result["policy"] != 4999
            or not 0 < n <= 60000 or not 0 <= warmup <= 5000):
        raise ValueError("unexpected campus gait recording")
    for key, width in (("xyz", 3), ("policy_input", 3), ("q", 12), ("dq", 12),
                       ("raw", 12), ("target", 12), ("quat", 4)):
        if trace[key].shape != (n, width) or not np.isfinite(trace[key]).all():
            raise ValueError(f"invalid {key} recording")
    if trace["t"].shape != (n,) or not np.allclose(trace["t"], (warmup + 1 + np.arange(n)) / 50,
                                                   atol=1e-7, rtol=0):
        raise ValueError("unexpected simulation clock")
    return warmup


def _refined(result, trace):
    """Replay the recorded collision model. The service log is evidence, not a new executor."""
    if "refine" not in result:
        if any(key.startswith("service_") for key in trace):
            raise ValueError("missing M17 SIM profile")
        return False
    from refine_audit import verify_service

    # verify_trial also reconstructs M16's five-tick setup and the attenuation
    # of each original DDS grant. Neither layer may be skipped on M17 records.
    if "turn" not in result or "robustness" not in result:
        raise ValueError("wrong M17 SIM profile")
    # This includes the exact GEOMETRY and state_service.PROFILE comparison.
    try:
        verify_service(result, trace)
    except KeyError as exc:
        raise ValueError(f"missing M17 service evidence: {exc}") from exc
    return True


def replay(root, data, case, *, on_contact=None, before_tick=None):
    assets = validate_assets(root, data)
    if assets != json.loads((case / "assets.json").read_text()):
        raise ValueError("recording and replay use different assets")
    result = json.loads((case / "result.json").read_text())
    mission = json.loads((case / "mission.json").read_text())
    with np.load(case / "trace.npz", allow_pickle=False) as saved:
        trace = dict(saved)
    warmup = check_trace(result, trace)
    refine = _refined(result, trace)
    if "fastdds" in result or (case / "resources.json").exists():
        import fastdds_audit
        if not refine or "fastdds" not in result:
            raise ValueError("missing M18 SIM profile")
        fastdds_audit.runtime(result["fastdds"])
        timings = fastdds_audit.timing(result, trace)
        samples = json.loads((case / "resources.json").read_text())
        fastdds_audit.resources(dict(latency=timings), samples)
    window = None
    if "freshness" in result or any(key in trace for key in (
            "decision_received_ns", "decision_seq", "window_ns", "window_request")):
        from freshness_trial import verify_gap, verify_window
        if "freshness" not in result or "fastdds" not in result:
            raise ValueError("missing M19 SIM profile")
        window = verify_window(result, trace)
        # A failed interruption trial can still reproduce its physical
        # trajectory. Only a claimed pass must prove a complete cancellation.
        if result["freshness"]["mode"] == "gap" and result["passed"] is True:
            window["gap"] = verify_gap(result, trace, mission)
    geometry = audit_route(result, trace, mission)
    trial = None
    if "robustness" in result:
        from robustness_trial import Robustness, verify_trial
        verify_trial(result, trace)
        trial = Robustness(result["robustness"]["name"])
    arrival = None
    if "settle" in result:
        from stand_replay import ArrivalReplay
        arrival = ArrivalReplay(result, trace)
    elif any(key in trace for key in ("settle_verify", "stand_blend")):
        raise ValueError("missing SIM arrival profile")
    from mujoco_gait import Gait
    gait = Gait(root, data / SCENE, result["station"], comparison=True, trial=trial,
                on_contact=on_contact, settle_wait=arrival.wait if arrival else None, refine=refine)
    if gait.refine is not refine:
        raise ValueError("different replay collision geometry")
    if trial and trial.plant != result["robustness"]["plant"]:
        raise ValueError("different friction, mass or inertia")
    if list(gait.io.joints) != result["joint_order"] or gait.audit.digest != result["audit"]["sha256"]:
        raise ValueError("different joint order or limits")
    if "turn" in result:
        from turn_trial import support
        if list(gait.io.foot_links) != result["turn"]["feet"]:
            raise ValueError("different support foot order")
    for _ in range(warmup):
        gait.step((0., 0., 0.))
    for i, velocity in enumerate(trace["policy_input"]):
        if before_tick is not None:
            before_tick(i, gait)
        verifying = arrival is not None and arrival.enter(i, gait)
        measured = gait.step(velocity, verifying=verifying)
        if arrival:
            arrival.observe(i, gait, measured)
        signals = dict(xyz=gait.pos, quat=gait.data.qpos[3:7], q=measured["joint_pos"],
                       dq=measured["joint_vel"], raw=gait.raw, target=gait.target,
                       velocity=measured["base_lin_vel_b"], joint_dwell=gait.still)
        if "turn" in result:
            signals["foot_mask"] = support(gait)
        if refine:
            signals["command"] = measured["command"]
        if trial:
            signals.update(gyro_noise=trial.gyro.last, gyro_input=trial.gyro_input,
                           foot_contacts=trial.contacts, omega=measured["base_ang_vel_b"])
        for key, actual in signals.items():
            if not np.array_equal(actual, trace[key][i]):
                raise ValueError(f"replay diverged at mission step {i}, signal {key}")
    if gait.audit.summary() != result["audit"] or gait.still != result["body_and_joints_stop"]:
        raise ValueError("different 800 Hz joint audit or terminal stop")
    if (gait.self_contacts != result["self_contacts"] or
            ("contact_examples" in result and result["contact_examples"] != gait.contact_examples)):
        raise ValueError("different self-contact evidence")
    extra = dict(settle=result["settle"], verify_windows=arrival.windows) if arrival else {}
    if refine:
        extra["refine"] = result["refine"]
    if "fastdds" in result:
        extra["fastdds"] = result["fastdds"]
    if window is not None:
        extra["freshness"] = window
    return dict(replay_match=True, warmup_steps=warmup, mission_steps=result["step_count"],
                physics_steps=gait.audit.substeps, recorded_passed=result["passed"],
                self_contact_steps=gait.self_contacts, contact_examples=gait.contact_examples,
                recorded_reason=result["last_reason"], route_audit=geometry,
                hardware_approved=False, policy_approved=False, **extra)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "data", "recording"):
        parser.add_argument("--" + name, type=Path, required=True)
    args = parser.parse_args()
    summary = replay(args.root.resolve(), args.data.expanduser().resolve(), args.recording.resolve())
    print(json.dumps(summary, indent=2, allow_nan=False))
