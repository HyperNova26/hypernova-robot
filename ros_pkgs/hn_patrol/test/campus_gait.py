#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M10: one dedicated Jazzy domain, one headless HYPER and one campus mission.

The test client uses the gateway's normal ticket and command API in process.
No HTTP listener, device adapter, CAN endpoint or physical power command.
"""
import argparse
from contextlib import ExitStack
import json
import math
from pathlib import Path
import time
from uuid import uuid4

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions

from campus_runtime import CampusInputs
from gait_assets import SCENE, validate_assets
from hn_gateway.sim_gateway import SimGateway
from hn_patrol.energy import RESERVE
from hn_patrol.engine import length


def write(path, value):
    path.write_text(json.dumps(value, allow_nan=False, ensure_ascii=False, indent=2) + "\n")


class Client:
    """A simulated operator. Only an echoed, fresh owner ticket renews the lease."""

    def __init__(self, gateway):
        self.gateway = gateway
        self.token = gateway.handle("claim", body={"operator": "M10 SIM"})["token"]
        self.seq = 0

    def state(self):
        return self.gateway.handle("state", self.token)

    def beat(self):
        self.seq += 1
        self.gateway.handle("heartbeat", self.token, dict(seq=self.seq, ticket=self.state()["session"]["ticket"]))

    def command(self, action, **params):
        s = self.state()
        if action in ("enqueue", "arm", "resume"):
            params["expected_queue_version"] = s["queue_version"]
        if action in ("arm", "resume"):
            params["run_id"] = s["run_id"]
        return self.gateway.handle("command", self.token, dict(
            request_id=uuid4().hex, action=action, params=params, ticket=s["session"]["ticket"]))


def exercise(case, world, output):
    driver, gait, monitor = world.driver, world.gait, world.campus_monitor
    patrol = driver.patrol
    client = Client(SimGateway(patrol, world))
    saved = client.command("save", name="M10 campus", points=patrol.map.demo_points()[0])
    client.command("approve", **saved)
    client.command("enqueue", route_id=saved["route_id"])
    client.command("arm")
    trace, phases = [], []
    run = injected = blocked = previous = None
    start = time.monotonic()
    for k in range(5500):
        if k % 15 == 0:
            client.beat()
        client.gateway.tick(.02)
        s = patrol.state
        run = run or s["run_id"]
        obs = driver.observation()
        assert obs and client.gateway.token == client.token
        command = world.commands[-1][1:]
        now, issued, expiry = world.last_lease
        if any(world.policy_input):
            assert issued <= now < expiry <= issued + 80
        xy = (world.x, world.y)
        goal = s["goal"] or s["last_goal"] or {}
        key = s["phase"], s["reason"], goal.get("name")
        if previous != key:
            phases.append(dict(step=k, phase=key[0], reason=key[1], goal=key[2], xy=xy,
                               soc=obs.soc, body_and_joints_still=gait.still))
            print("M10", case, k, *key, np.round(xy, 3), flush=True)
            previous = key
        sample = gait.readback
        stamp = driver.robot.header.stamp
        trace.append(dict(t=gait.data.time, xyz=gait.pos, quat=gait.data.qpos[3:7].copy(),
                          policy_input=world.policy_input, command=command,
                          velocity=sample["base_lin_vel_b"], omega=sample["base_ang_vel_b"],
                          q=sample["joint_pos"], dq=sample["joint_vel"], target=gait.target, raw=gait.raw,
                          nav_clock=stamp.sec + stamp.nanosec / 1e9,
                          nav_observed_xy=obs.xy, soc=obs.soc, generation=driver.motion.generation,
                          lease_ms=(now, issued, expiry), stopped=obs.still, joint_dwell=gait.still,
                          grid_age_ms=monitor.guard.age_ms, feedback=driver.feedback_count))
        if case == "stale" and injected is None and math.dist(xy, patrol.map.station) > .65 and obs.speed > .2:
            monitor.inputs.freeze.touch(exist_ok=False)
            injected = k
        if s["phase"] == "HELD" and blocked is None:
            blocked = k
        if blocked is not None:
            if k > blocked:
                assert not any(world.policy_input) and not any(command), "velocity after hold"
            if k - blocked > 350:
                break
        terminal = blocked is not None or (run and not s["run_id"])
        if terminal and obs.still and gait.still and not driver.goal and not driver.motion.active:
            break
    if not run:
        raise RuntimeError("no SIM mission started")
    report = patrol.report(run)
    write(output / "mission.json", report)
    arrays = {key: np.array([sample[key] for sample in trace]) for key in trace[0]}
    np.savez_compressed(output / "trace.npz", **arrays)
    xyz, v, cmd = arrays["xyz"], arrays["velocity"], arrays["command"]
    residual = np.linalg.norm(v[:, :2] - cmd[:, :2], axis=1)
    position_delta = np.linalg.norm(xyz[:, :2] - arrays["nav_observed_xy"], axis=1)
    grid = monitor.status()
    audit = gait.audit.summary()
    result = dict(case=case, passed=False, hardware_approved=False, policy_approved=False,
                  policy=4999, comparison=gait.comparison, profile=audit["profile"],
                  joint_order=list(gait.io.joints), audit=audit, mission=report["run"], phases=phases,
                  elapsed_s=time.monotonic()-start, physics_s=gait.data.time,
                  mission_sim_s=len(trace)*.02, feedback=driver.feedback_count,
                  events=[e["event"] for e in driver.events], station=patrol.map.station,
                  controller_stop=obs.still, body_and_joints_stop=gait.still,
                  station_error_m=math.dist(xy, patrol.map.station), trajectory_m=length(xyz[:, :2]),
                  peak_observed_position_delta_m=float(position_delta.max()), min_soc=float(arrays["soc"].min()),
                  applied_v01_checked=gait.steps, nav_clock_lag_s=float((arrays["t"] - arrays["nav_clock"]).max()),
                  peak_tracking_error_mps=float(residual.max()), peak_tilt_deg=gait.peak_tilt,
                  contact_steps=gait.contact_steps, self_contacts=gait.self_contacts,
                  peak_torque_nm=gait.peak_torque, lidar_scans=gait.scans, lidar_points=gait.points,
                  obstacle_points=gait.obstacles, campus=grid, actor_steps=gait.actor_steps,
                  projected_steps=gait.corrected, fault=gait.fault, nav_actions=driver.actions,
                  step_count=len(trace), last_reason=s["reason"], nav_canceling=driver.canceling,
                  injection_step=injected, held_step=blocked)
    if blocked is not None:
        result["settle_s"] = (k-blocked)*.02
        result["drift_after_hold_m"] = float(np.linalg.norm(xyz[blocked:, :2]-xyz[blocked, :2], axis=1).max())
    write(output / "result.json", result)
    assert audit["complete"] and audit["feedback"]["samples"] == gait.steps*16
    assert gait.scans > 0 and gait.points and gait.contact_steps and gait.self_contacts == 0
    assert audit["feedback"]["upstream_model"]["outside_steps"] == 0
    assert not audit["feedback"]["velocity"]["outside_steps"] and gait.peak_tilt < 35
    assert all(np.isfinite(a).all() for a in arrays.values())
    assert np.allclose(np.diff(arrays["t"]), .02, atol=1e-8, rtol=0)
    # M1 publishes the last assessed pose asynchronously. Its clock can be a
    # tick ahead of that pose. Check the recent physics samples, not a prediction.
    for i, measured in enumerate(arrays["nav_observed_xy"][6:], 6):
        assert np.min(np.linalg.norm(xyz[i-6:i+1, :2] - measured, axis=1)) < 1e-6, "M1 pose mismatch"
    assert monitor.received > 1 and report["run"]["provenance"]["control"] == "M10-MuJoCo-Campus-v3"
    assert obs.still and gait.still and not driver.motion.active and not driver.goal and not driver.canceling
    # Route input validation accepts native Python coordinates only.
    assert all(patrol.map.free(*p) for p in xyz[:, :2].tolist()), "outside campus corridor"
    assert min(arrays["soc"]) >= RESERVE, "below SIM energy reserve"
    charge, = report["charges"]
    assert charge["kind"] == "PRE" and charge["separated_at"] and charge["final_soc"] >= charge["required_soc"]
    assert audit["outside_either_steps"] > 0, "4999 regression no longer reproduces"
    if case == "strict":
        assert blocked is not None and gait.fault == s["reason"] == "JOINT_TARGET_REJECTED"
        assert not gait.corrected and grid["ready"]
        assert np.allclose(arrays["target"][blocked:], gait.io.default_pos)
    else:
        assert not gait.fault and gait.corrected and driver.feedback_count > 5
        assert np.count_nonzero(cmd[:, 0]) > 20 and np.max(v[:, 0]) > .15 and residual.max() > .05
        assert result["trajectory_m"] > .65 and np.ptp(arrays["nav_observed_xy"][:, 0]) > .5
    if case == "patrol":
        assert grid["ready"] and report["run"]["status"] == "SUCCEEDED" and not report["missed"]
        assert [v["result"] for v in report["visits"]] == ["NORMAL", "NORMAL", "ARRIVED"]
        assert [v["name"] for v in report["visits"]] == ["W1", "W2", "HOME"]
        assert driver.actions == 3 and result["events"] == ["acquire", "FollowPath", "succeeded"] * 3
        assert result["station_error_m"] <= .2 and np.ptp(xyz[:, 2]) > .04
        assert all(p["body_and_joints_still"] for p in phases if p["phase"] == "INSPECT")
    else:
        assert report["run"]["status"] == "HELD" and not report["visits"] and driver.canceled == 1
        assert result["events"] == ["acquire", "FollowPath", "revoke", "canceled"]
        assert not cmd[blocked:].any()
        if case == "stale":
            assert injected is not None and blocked > injected and grid["latched"]
            assert grid["reason"] == s["reason"] == "NAV2_COSTMAP_STALE"
        client.beat()
        try:
            client.command("resume")
        except ValueError as exc:
            assert str(exc) == s["reason"], exc
            result["resume_rejected"] = str(exc)
        else:
            raise AssertionError("faulted SIM resumed")
    return result


def run(args):
    root, data, output = args.root.resolve(), args.data.expanduser().resolve(), args.work.resolve()
    write(output / "assets.json", validate_assets(root, data))
    from mujoco_gait import Gait
    from sim_console import check_empty_domain
    from planar_world import World
    from sim_support import require_local_domain

    require_local_domain()
    inputs = CampusInputs.prepare(data / "nav2_v3", data / "pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml",
                                  output, fault_trial=args.case == "stale")
    gait = Gait(root, data / SCENE, inputs.campus.station, comparison=args.case != "strict")
    with ExitStack() as stack:
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(rclpy.try_shutdown)
        check_empty_domain()
        world = World(stack, None, root / "ros_pkgs/hn_nav2_sim/config/nav2_params.yaml",
                      output, live=True, campus_inputs=inputs, gait=gait)
        try:
            world.ready()
            result = exercise(args.case, world, output)
        finally:
            # Always withdraw ownership, even if a check in the test client fails.
            world.driver.revoke()
            for _ in range(350):
                world.step(connected=False, app_deadline_ms=0)
                obs = world.driver.observation()
                if obs and obs.still and gait.still and not world.driver.motion.active and not world.driver.canceling:
                    break
            else:
                raise RuntimeError("M10 shutdown stop unconfirmed")
    result.update(passed=True, shutdown_stop_confirmed=True)
    write(output / "result.json", result)
    print("PASS M10", args.case, result["mission"]["status"], result["last_reason"],
          round(result["trajectory_m"], 3), "m, raw violations", result["audit"]["raw_outside_steps"],
          "of", gait.actor_steps, "actor steps", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "data", "work"):
        parser.add_argument("--" + name, type=Path, required=True)
    parser.add_argument("--case", choices=("strict", "patrol", "stale"), required=True)
    if not __debug__:
        parser.error("enable assertions")
    run(parser.parse_args())
