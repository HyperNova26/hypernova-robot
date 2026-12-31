#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Read-only M15/M16 SIM diagnosis. Compare 50 Hz joint samples on the W2 return.

Raw is the actor proposal (nominal during full stand), target is the final
blended/projected input, q is the end-of-tick pose. Excess is the distance
outside the team's v0.1 bounds. These samples cannot establish 800 Hz
peaks, physical clearance, slip, force or the cause of a navigation hold.
"""
import argparse
import json
from pathlib import Path
import sys
import zipfile
import zlib

import numpy as np

from gait_audit import GaitAudit, POLICY_HZ


FIVE = 5 * POLICY_HZ
FIELDS = ("t", "policy_input", "raw", "target", "q", "stand_blend", "foot_contacts")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def _windows(phases, cmd):
    # Records at k describe the state AFTER integration. Use [start, end).
    previous = -1
    for p in phases:
        k = p["step"]
        require(type(k) is int and previous < k < len(cmd), "invalid phase index")
        previous = k
    indices = [i for i, p in enumerate(phases) if p["phase"] == "VERIFY" and p["goal"] == "W2"]
    require(len(indices) == 1 and 0 < indices[0] < len(phases)-4, "missing W2 handoff")
    i = indices[0]
    nav, verify, inspect, prepare, home, exit_phase = phases[i-1:i+5]
    require(nav["phase"] == "NAV" and nav["goal"] == "W2" and inspect["phase"] == "INSPECT"
            and inspect["goal"] == "W2" and prepare["phase"] == "PREPARE"
            and home["phase"] == "NAV" and home["goal"] == exit_phase["goal"] == "HOME"
            and exit_phase["phase"] in ("VERIFY", "HELD"), "unexpected W2/HOME sequence")
    stop, inspected = verify["step"]+1, inspect["step"]+1
    require(stop-FIVE > nav["step"] and not cmd[stop:inspected].any(), "invalid W2 approach or stop")
    start, limit = home["step"]+1, exit_phase["step"]+1
    motion = np.flatnonzero(cmd[start:limit].any(axis=1))
    require(len(motion), "no return motion")
    start += int(motion[0])
    # First continuous same-direction pure yaw command. Later corrections
    # interspersed with translation must not enter this interval.
    segment = cmd[start:limit]
    spin = ~segment[:, :2].any(axis=1) & (np.sign(segment[:, 2]) == np.sign(segment[0, 2]))
    breaks = np.flatnonzero(~spin)
    end = start + (int(breaks[0]) if len(breaks) else len(segment))
    require(end-start >= FIVE, "expected at least 5 s of initial in-place rotation")
    return dict(mission=(0, len(cmd)), approach_5s=(stop-FIVE, stop), verify_w2=(stop, inspected),
                return_turn=(start, end), turn_first_5s=(start, start+FIVE), turn_last_5s=(end-FIVE, end))


def _limits(audit, values, kind, start):
    """Same signed outward hip and tolerance as check_hyper_joint_limits.violations."""
    names, profile = audit.names, audit.profile
    bounds = [profile["joints"][name][kind+"_rad"] for name in names]
    coupling = profile["coupled_front_thigh"]
    extra = []
    for leg in coupling["legs"]:
        hip = values[:, names.index(leg+"_hip_joint")] * (1 if leg[1] == "L" else -1)
        thigh = values[:, names.index(leg+"_thigh_joint")]
        extra.append(thigh + coupling["slope"] * np.maximum(hip, 0))
        bounds.append((-np.inf, coupling[kind+"_intercept_rad"]))
    labels = names + tuple(leg+"_coupled" for leg in coupling["legs"])
    x = np.column_stack([values, *extra])
    lo, hi = np.asarray(bounds).T
    below, above = x < lo-1e-10, x > hi+1e-10
    outside = below | above
    rows = {}
    for j, label in enumerate(labels):
        hit = np.flatnonzero(outside[:, j])
        row = rows[label] = dict(outside_ticks=len(hit))
        if len(hit):
            excess = np.maximum(lo[j]-x[:, j], x[:, j]-hi[j])
            peak = int(excess.argmax())
            row.update(below_ticks=int(below[:, j].sum()), above_ticks=int(above[:, j].sum()),
                       first_tick=start+int(hit[0]), peak_tick=start+peak,
                       peak_excess_rad=float(excess[peak]), peak_value_rad=float(x[peak, j]))
    return dict(outside_ticks=int(outside.any(axis=1).sum()),
                single_ticks=int(outside[:, :12].any(axis=1).sum()),
                coupled_ticks=int(outside[:, 12:].any(axis=1).sum()), by_constraint=rows)


def _summarize(audit, a, start, end):
    # Contact counts are cumulative and include warmup. The first mission
    # sample has no saved predecessor, so its increment is unknowable.
    contacts = np.diff(a["foot_contacts"][max(start-1, 0):end])
    counts, frequencies = np.unique(contacts, return_counts=True)
    raw, target, q = (a[key][start:end] for key in ("raw", "target", "q"))
    joints = {name: dict(mean_raw_rad=float(raw[:, j].mean()),
                         mean_target_rad=float(target[:, j].mean()), mean_q_rad=float(q[:, j].mean()),
                         peak_abs_q_minus_target_rad=float(np.abs(q[:, j]-target[:, j]).max()))
              for j, name in enumerate(audit.names)}
    rows = {key: {kind: _limits(audit, values, kind, start) for kind in ("command", "soft")}
            for key, values in (("raw", raw), ("target", target), ("q", q))}
    return dict(start_tick=start, end_tick_exclusive=end, ticks=end-start,
                actor_ticks=int((a["stand_blend"][start:end] < 1).sum()),
                mean_command_wz_rad_s=float(a["policy_input"][start:end, 2].mean()),
                foot_world_constraints=dict(ticks=len(contacts), mean=float(contacts.mean()),
                                            histogram={str(k): int(v) for k, v in zip(counts, frequencies)}),
                joints=joints, **rows)


def diagnose(result, trace):
    """Analyze one recorded SIM trip. Preserve the original outcome, including holds."""
    try:
        n, saved = result["step_count"], result["audit"]
        require(type(n) is int and 0 < n <= 60000, "invalid recording length")
        run_id = result["mission"]["id"]
        require(isinstance(run_id, str) and run_id and isinstance(result["last_reason"], str),
                "invalid run identity or reason")
        audit = GaitAudit(result["joint_order"])
        require(result["case"] == result["robustness"]["name"] == "library"
                and result["comparison"] is True and result["hardware_approved"] is False
                and result["policy_approved"] is False and result["policy"] == 4999
                and not result["fault"] and type(result["passed"]) is bool, "expected projected library SIM")
        require(saved["sha256"] == audit.digest and saved["complete"] is True
                and saved["hz"] == POLICY_HZ and saved["samples"] == result["applied_v01_checked"],
                "incompatible joint profile or sample count")
        warmup = saved["samples"] - n
        a = {k: np.asarray(trace[k]) for k in FIELDS}
        for key, x in a.items():
            shape = (n, 12) if key in ("raw", "target", "q") else (n, 3) if key == "policy_input" else (n,)
            require(x.shape == shape and x.dtype.kind in "fiu" and np.isfinite(x).all(), "invalid "+key)
            if key != "foot_contacts":
                a[key] = x.astype(float, copy=False)
        require(type(warmup) is int and 0 <= warmup <= 5000
                and np.allclose(a["t"], (warmup+1+np.arange(n))/POLICY_HZ, rtol=0, atol=1e-7),
                "invalid 50 Hz clock")
        fc = a["foot_contacts"]
        require(fc.dtype.kind == "i" and fc[0] >= 0 and np.all(fc[1:] >= fc[:-1])
                and fc[-1] == result["robustness"]["contacts"], "invalid cumulative foot contacts")
        blend = a["stand_blend"]
        require(np.all((blend >= 0) & (blend <= 1)) and (blend < 1).sum() == result["actor_steps"],
                "invalid actor count or blend")
        ranges = _windows(result["phases"], a["policy_input"])
        first, end = ranges["return_turn"]
        # A .92 rad/s request initially reaches the actor interface at .0368.
        # The existing .05 idle threshold keeps that first tick in full stand.
        if "turn" in result:
            from turn_trial import verify_turn
            verify_turn(result, trace)
            while first < end and abs(a["policy_input"][first, 2]) < .05:
                require(blend[first] == 1., "missing initial stand")
                first += 1
        require(not blend[first:end].any(), "unexpected stand during turn")
        with np.errstate(over="raise", invalid="raise"):
            windows = {key: _summarize(audit, a, *bounds) for key, bounds in ranges.items()}
        require(windows["mission"]["raw"]["command"]["outside_ticks"] == saved["raw_outside_steps"],
                "raw command audit differs from recording")
        return dict(run_id=run_id, recorded_passed=result["passed"],
                    recorded_reason=result["last_reason"], hz=POLICY_HZ, profile_sha256=audit.digest,
                    turn_window_overlap_ticks=max(0, 2*FIVE-windows["return_turn"]["ticks"]),
                    windows=windows, hardware_approved=False, policy_approved=False)
    except (KeyError, TypeError, IndexError, ArithmeticError) as exc:
        raise ValueError(f"invalid turn evidence: {exc}") from exc


def analyze(recording):
    directory = Path(recording)
    result = json.loads((directory/"result.json").read_text())
    with np.load(directory/"trace.npz", allow_pickle=False) as data:
        return diagnose(result, data)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recordings", nargs="+", type=Path)
    args = parser.parse_args(argv)
    try:
        runs = [analyze(directory) for directory in args.recordings]
        print(json.dumps(dict(runs=runs, hardware_approved=False, policy_approved=False),
                         indent=2, allow_nan=False))
    except (OSError, ValueError, TypeError, EOFError, zipfile.BadZipFile, zlib.error) as exc:
        print(json.dumps(dict(error=str(exc))), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
