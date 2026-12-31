#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M21. Compare the SIM policy adapter with 44c6847 on the M2 flat terrain.

Only the reference player drives simulated motors. The candidate receives the
same observations, without the ground-truth height grid used by diagnostics.
The Session test uses synthetic grants in memory only. No ROS or hardware I/O.
"""
import argparse
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / path) for path in ("policies", "tools", "ros_pkgs/hn_patrol/test")]
import gait_assets  # noqa: E402
import physics_replay  # noqa: E402
import simulate_joint_limits as sim  # noqa: E402
from check_hyper_joint_limits import require  # noqa: E402
from hn_policy.catalog import ContractError, load_actor  # noqa: E402
from hn_policy.session import Permit, Refused, Session  # noqa: E402
from m18_joint_ranges import SLOTS  # noqa: E402
import numpy as np  # noqa: E402


SENSORS = ("base_lin_vel_b", "base_ang_vel_b", "projected_gravity_b", "joint_pos", "joint_vel",
           "base_pos_z", "height_scan")


def check_reference(root):
    """Use the same pinned player, collision meshes and flat inputs as M5/M10."""
    require(sim.mujoco.__version__ == "3.12.0", "expected MuJoCo 3.12.0")
    assets = dict(physics_replay.PINNED)
    assets["actor-4999.npz"] = assets.pop("actor.npz")
    assets.update({k: v for k, v in gait_assets.PINNED.items()
                   if k.startswith("policies/route_walk/") or k == gait_assets.MESHES})
    for name, expected in assets.items():
        require(sim.digest(root / name) == expected, f"unexpected reference asset: {name}")
    meshes = json.loads((root / gait_assets.MESHES).read_text())["assets"]
    for name, expected in meshes.items():
        require(sim.digest(root / gait_assets.ROBOT / "meshes" / name) == expected,
                f"unexpected robot mesh: {name}")
    return assets


class Comparison(sim.Trial):
    def __init__(self, actor):
        super().__init__(None)
        self.actor = actor
        self.observations, self.proposals = [], []

    def action(self, runner, state, original):
        # The adapter owns a separate runner and recurrent state. Do not pass
        # the reference runner's prior action or ground truth to the adapter.
        step = len(self.raw)
        require(self.actor.joints == runner.io.joints, "different joint order")
        observation = {k: state[k].copy() for k in (*SENSORS, "command")}
        self.observations.append(observation)
        expected = super().action(runner, state, original)
        proposal = self.actor.act(observation)
        require(np.array_equal(proposal, expected) and
                np.array_equal(self.actor.last_action, runner.last_action),
                f"policy mismatch at step {step}")
        self.proposals.append(proposal.copy())
        self.memory = runner.height_memory
        return expected


def episode(work, actor):
    actor.reset()
    require(not actor.last_action.any(), "prior action survived reset")
    trial = Comparison(actor)
    with patch.object(sim, "Trial", lambda _: trial):
        _, stats = sim.simulate(work, 200, .5, None)
    require(not stats["fell"] and stats["steps"] == 200 and stats["physics_steps"] == 3200
            and stats["mean_body_vx_after_1s_mps"] > .05, "incomplete M2 flat walk")
    memory = trial.memory
    require(memory.scan_count == 80 and memory.mem_valid.any(), "missing LiDAR history")
    # The LiDAR accumulator belongs to the sensor producer. Clear it when
    # releasing this session and instantiate a fresh one for the next episode.
    memory.reset()
    require(not memory.mem_valid.any() and (memory.mem_stamp == -1).all() and
            np.isinf(memory.foot_z).all(), "LiDAR history remained available")
    limits = physics_replay.audit_targets(trial)
    require(limits["raw_outside_steps"] == 195 and limits["first_outside"]["step"] == 5,
            "expected the pinned raw 4999 limit failure")
    arrays = {key: np.stack([s[key] for s in trial.observations]) for key in trial.observations[0]}
    arrays.update(reference=np.asarray(trial.raw), adapter=np.asarray(trial.proposals),
                  xyz=np.asarray(trial.xyz), q=np.asarray(trial.q), dq=np.asarray(trial.dq))
    return arrays, limits, stats


def rejected_inputs(actor, samples):
    first = {k: samples[k][0] for k in (*SENSORS, "command")}
    missing = dict(first)
    height = missing.pop("height_scan")
    bad = height.copy()
    bad[0] = np.nan
    rejected = []
    for reason, invalid in (("missing_scan", missing), ("nonfinite_scan", dict(first, height_scan=bad)),
                            ("ground_truth_substitution", dict(missing, height_hits_z=height))):
        actor.reset()
        for observation in (invalid, first):
            try:
                actor.act(observation)
            except ContractError:
                continue
            raise ValueError(f"invalid observation or unreset retry accepted: {reason}")
        actor.reset()
        require(np.array_equal(actor.act(first), samples["reference"][0]), "reset changed first output")
        rejected.append(reason)
    return rejected


def replay_session(actor, samples, first_bad):
    """A fresh 50 Hz grant cannot revive a generation after its first unsafe output."""
    now = 1000
    session = Session(1, clock=lambda: now)
    session.install(actor, 1, stopped=True, assessed_ms=now)
    order = [actor.joints.index(key) for key in SLOTS]
    blocked = 0
    for i, command in enumerate(samples["command"]):
        now += 20
        permit = Permit(1, 1, i + 1, now, now + 80, 1, tuple(command.tolist()))
        state = {key: samples[key][i] for key in SENSORS}
        try:
            proposal = session.infer(permit, observed_ms=now, state=state)
        except Refused as exc:
            reason = "TARGET_LIMIT" if i == first_bad else "UNBOUND"
            require(i >= first_bad and str(exc) == reason and not session.bound,
                    f"unexpected refusal on step {i}: {exc}")
            blocked += 1
        else:
            require(i < first_bad and proposal.permit == permit and
                    np.array_equal(proposal.position, samples["reference"][i, order]),
                    f"wrong or unauthorized proposal on step {i}")
    return dict(synthetic_permits=True, proposals=first_bad, first_blocked_step=first_bad,
                reason="TARGET_LIMIT", unbound_retries=blocked - 1)


def probe(root, output):
    assets = check_reference(root)
    actor = load_actor(root, root / "actor-4999.npz", iteration=4999, hardware_revision="v1")
    # The M2 harness expects the filename actor.npz. Keep the source archive read-only.
    with TemporaryDirectory() as tmp:
        work = Path(tmp)
        for name in ("policies", "description", "flat"):
            (work / name).symlink_to(root / name, target_is_directory=True)
        (work / "actor.npz").symlink_to(root / "actor-4999.npz")
        first, limits, stats = episode(work, actor)
        second, _, _ = episode(work, actor)
    require(first.keys() == second.keys() and all(np.array_equal(v, second[k]) for k, v in first.items()),
            "physics or policy divergence after reset")
    rejected = rejected_inputs(actor, first)
    session = replay_session(actor, first, limits["first_outside"]["step"])
    trace = output.with_suffix(".npz")
    with trace.open("xb") as stream:
        np.savez_compressed(stream, **first)
    return dict(passed=True, simulation_only=True, policy_approved=False, hardware_approved=False,
                provenance=actor.provenance, assets=assets, mujoco=sim.mujoco.__version__, numpy=np.__version__,
                episodes=2, steps_per_episode=stats["steps"], physics_steps_per_episode=stats["physics_steps"],
                lidar_scans_per_episode=80, raw_targets_equal=True, reset_replay_equal=True,
                rejected_until_reset=rejected, mean_body_vx_after_1s_mps=stats["mean_body_vx_after_1s_mps"],
                limits=limits, session=session, trace=trace.name, trace_sha256=sim.digest(trace))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.suffix != ".json" or args.output.exists():
        parser.error("--output must be a new JSON file")
    report = probe(args.root.resolve(), args.output)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
    print("M21 adapter matched two 200-step 4999 episodes. Raw policy remains unapproved.")
