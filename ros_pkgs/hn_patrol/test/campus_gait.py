#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M10–M20: one dedicated Jazzy domain, one headless HYPER and one campus queue.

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
from hn_interfaces.msg import Validity
from rclpy.signals import SignalHandlerOptions

from campus_challenges import Bias, Crossing, physical_stop, reject_resume, verify_crossing
from campus_runtime import CampusInputs
from gait_assets import SCENE, validate_assets
from hn_gateway.sim_gateway import SimGateway
from hn_patrol.energy import Energy, RESERVE
from hn_patrol.engine import length
from robustness_trial import CASES, LIBRARY, Robustness, verify_trial
from stand_transition import WAITS
from turn_trial import PROFILE as TURN_PROFILE, TurnRamp, support


M10 = ("strict", "patrol", "stale")
M11 = ("library", "crossing", "localization")


def milestone(case, tracking):
    if tracking == "margin" or case == "compound":
        return "M12"
    return "M11" if case in M11 else "M10"


def write(path, value):
    path.write_text(json.dumps(value, allow_nan=False, ensure_ascii=False, indent=2) + "\n")


class Client:
    """A simulated operator. Only an echoed, fresh owner ticket renews the lease."""

    def __init__(self, gateway):
        self.gateway = gateway
        self.token = gateway.handle("claim", body={"operator": "Campus SIM"})["token"]
        self.seq = 0

    def state(self):
        return self.gateway.handle("state", self.token)

    def beat(self, *, lightweight=False):
        self.seq += 1
        ticket = self.gateway._heartbeat_ticket(self.token) if lightweight else self.state()["session"]["ticket"]
        self.gateway.handle("heartbeat", self.token, dict(seq=self.seq, ticket=ticket))

    def command(self, action, **params):
        s = self.state()
        if action in ("enqueue", "arm", "resume"):
            params["expected_queue_version"] = s["queue_version"]
        if action in ("arm", "resume"):
            params["run_id"] = s["run_id"]
        return self.gateway.handle("command", self.token, dict(
            request_id=uuid4().hex, action=action, params=params, ticket=s["session"]["ticket"]))


def exercise(case, world, stack, queue=None):
    driver, gait, monitor = world.driver, world.gait, world.campus_monitor
    patrol = driver.patrol
    client = Client(SimGateway(patrol, world))
    long_route = case == "library"
    label = "M14" if world.lease_trial else "M13" if gait.trial else milestone(case, world.tracking)
    if gait.settle:
        label = "M17" if gait.refine else "M16" if world.turn else "M15"
    if world.fastdds:
        label = "M19" if world.freshness else "M18"
    bias = Bias(world, stack) if case == "localization" else None
    crossing = Crossing() if case == "crossing" else None
    if case == "compound":
        from compound_trial import Compound
        crossing = Compound()
    if queue:
        label = "M20"
        queue.enqueue(client, world)
    else:
        saved = client.command("save", name=f"{label} {case}",
                               points=patrol.map.demo_points()[1 if long_route else 0])
        client.command("approve", **saved)
        client.command("enqueue", route_id=saved["route_id"])
    client.command("arm")
    trace, phases = [], []
    timing = None
    if world.lease_trial:
        from timing_trial import Timing
        timing = Timing()
    run = injected = blocked = previous = None
    start = time.monotonic()
    for k in range(60000 if long_route else 11000 if queue else 5500):
        if timing:
            started = time.monotonic_ns()
        if k % 15 == 0:
            client.beat(lightweight=bool(timing))
        if timing:
            entered = time.monotonic_ns()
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
            print(label, case, k, *key, np.round(xy, 3), flush=True)
            previous = key
        if long_route and k % 500 == 0:
            print(label, case, k, key[2], np.round(xy, 3), "SOC", round(obs.soc, 4),
                  "remaining", round(s["remaining_m"], 2) if s["remaining_m"] else "-", flush=True)
        sample = gait.readback
        stamp = driver.robot.header.stamp
        trace.append(dict(t=gait.data.time, xyz=gait.pos, quat=gait.data.qpos[3:7].copy(),
                          policy_input=world.policy_input, command=command,
                          velocity=sample["base_lin_vel_b"], omega=sample["base_ang_vel_b"],
                          q=sample["joint_pos"], dq=sample["joint_vel"], target=gait.target, raw=gait.raw,
                          nav_clock=stamp.sec + stamp.nanosec / 1e9,
                          nav_observed_xy=obs.xy, pose_validity=driver.robot.pose_validity.value,
                          walk_ready=obs.safe, soc=obs.soc, generation=driver.motion.generation,
                          lease_ms=(now, issued, expiry), stopped=obs.still, joint_dwell=gait.still,
                          grid_age_ms=monitor.guard.age_ms, feedback=driver.feedback_count))
        if gait.trial:
            gait.trial.step(k, world, obs, trace[-1])
        if timing:
            timing.record(trace[-1], world, started, entered)
        if gait.settle:
            trace[-1].update(settle_verify=gait.settle_verify, stand_blend=gait.stand_blend)
        if world.turn:
            trace[-1].update(turn_request=world.turn.request, turn_tick=world.turn.tick, foot_mask=support(gait))
        if gait.refine:
            trace[-1].update({f"service_{key}": value for key, value in world.service.items()})
        if world.freshness:
            world.freshness.record(k, trace[-1], gait.trial.injection)
        if queue:
            queue.record(trace[-1], world)
        if bias:
            bias.step(k, world, obs, trace[-1])
        if crossing:
            crossing.step(k, world, obs, trace[-1])
        if case == "stale":
            trace[-1]["grid_expired_during_step"] = world.grid_expired_during_step
        if case == "stale" and injected is None and math.dist(xy, patrol.map.station) > .65 and obs.speed > .2:
            monitor.inputs.freeze.touch(exist_ok=False)
            injected = k
        stopped = physical_stop(world) and (obs.still or bias is not None)
        if case == "compound" and s["phase"] == "HELD":
            if crossing.wait(k, world, client, stopped):
                break
            continue
        if crossing and s["phase"] == "HELD" and s["reason"] == "MOVING_OBSTACLE":
            if crossing.held is not None:
                assert not any(world.policy_input) and not any(command), "motion before explicit resume"
            crossing.wait(k, world, client, stopped)
            continue
        if s["phase"] == "HELD" and blocked is None:
            blocked = k
        if blocked is not None:
            if k > blocked:
                assert not any(world.policy_input) and not any(command), "velocity after hold"
            if k - blocked > 350:
                break
        terminal = blocked is not None or (run and not s["run_id"])
        if queue:
            terminal = queue.done(s, k, blocked)
        if terminal and stopped:
            if timing and blocked is not None and not timing.wait(k, client, world):
                continue
            break
    if not run:
        raise RuntimeError("no SIM mission started")
    # Snapshot the live decisions before releasing the session. Large trace
    # conversion and disk I/O run only after every ROS process has stopped.
    extra = {}
    if gait.trial:
        extra["robustness"] = gait.trial.evidence(world)
        extra["contact_examples"] = gait.contact_examples
    if timing:
        extra["timing"] = timing.evidence
    if gait.settle:
        extra["settle"] = gait.settle
    if bias:
        extra = bias.finish(client, world)
    if crossing:
        extra = crossing.finish(world)
    if case in ("strict", "stale") and blocked is not None:
        extra["resume_rejected"] = reject_resume(client, s["reason"])
    result = dict(case=case, passed=False, hardware_approved=False, policy_approved=False,
                  policy=4999, comparison=gait.comparison, profile=gait.audit.profile["profile_id"],
                  joint_order=list(gait.io.joints), audit=gait.audit.summary(), phases=phases,
                  elapsed_s=time.monotonic()-start, physics_s=gait.data.time, mission_sim_s=len(trace)*.02,
                  feedback=driver.feedback_count, events=[e["event"] for e in driver.events],
                  station=patrol.map.station, controller_stop=obs.still, body_and_joints_stop=gait.still,
                  measured_stop=stopped, m1_reason=driver.diag.get("reason"), canceled=driver.canceled,
                  station_error_m=math.dist(xy, patrol.map.station), applied_v01_checked=gait.steps,
                  peak_tilt_deg=gait.peak_tilt, contact_steps=gait.contact_steps, self_contacts=gait.self_contacts,
                  peak_torque_nm=gait.peak_torque, lidar_scans=gait.scans, lidar_points=gait.points,
                  obstacle_points=gait.obstacles, campus=monitor.status(), actor_steps=gait.actor_steps,
                  projected_steps=gait.corrected, fault=gait.fault, nav_actions=driver.actions,
                  step_count=len(trace), last_reason=s["reason"], nav_canceling=driver.canceling,
                  injection_step=injected, held_step=blocked)
    if world.turn:
        extra["turn"] = TURN_PROFILE
    if gait.refine:
        from refine_geometry import GEOMETRY
        from state_service import PROFILE
        extra["refine"] = dict(geometry=GEOMETRY, service=PROFILE)
    if world.freshness:
        extra["freshness"] = world.freshness.evidence(world)
    if queue:
        extra["queue"] = queue.evidence()
    result.update(extra)
    result.update(tracking=world.tracking, forecast_per_planned_m=patrol.energy.per_m,
                  consumption_per_measured_m=world.meter.per_m,
                  reserve=RESERVE)
    return run, result, trace


def verify(result, trace, report, gait, campus, output):
    case, blocked = result["case"], result["held_step"]
    audit, grid = result["audit"], result["campus"]
    if "queue" not in result:
        result["mission"] = report["run"]
    write(output / "mission.json", report)
    arrays = {key: np.array([sample[key] for sample in trace]) for key in trace[0]}
    np.savez_compressed(output / "trace.npz", **arrays)
    xyz, v, cmd = arrays["xyz"], arrays["velocity"], arrays["command"]
    residual = np.linalg.norm(v[:, :2] - cmd[:, :2], axis=1)
    position_delta = np.linalg.norm(xyz[:, :2] - arrays["nav_observed_xy"], axis=1)
    result.update(trajectory_m=length(xyz[:, :2]), peak_tracking_error_mps=float(residual.max()),
                  peak_observed_position_delta_m=float(position_delta.max()), min_soc=float(arrays["soc"].min()),
                  nav_clock_lag_s=float((arrays["t"] - arrays["nav_clock"]).max()))
    if blocked is not None:
        result["hold_observation_s"] = (len(trace)-1-blocked)*.02
        stop = result["crossing"]["stopped_step"] if case == "compound" else len(trace)-1
        if result.get("timing", {}).get("probe_step") is not None:
            stop = result["timing"]["probe_step"]
        result["settle_s"] = (stop-blocked)*.02
        result["drift_after_hold_m"] = float(np.linalg.norm(xyz[blocked:, :2]-xyz[blocked, :2], axis=1).max())
    write(output / "result.json", result)
    if "queue" in result:
        from queue_audit import verify as verify_queue
        assert all(campus.free(*p) for p in xyz[:, :2].tolist()), "outside campus corridor"
        result["queue_check"] = verify_queue(result, arrays, report, output)
        return
    if case == "library" or (case == "patrol" and result["tracking"] == "margin"):
        from long_audit import audit_route
        result["route_audit"] = audit_route(result, arrays, report)
        write(output / "result.json", result)
    # Preserve timing and delivery evidence even if a later geometry gate
    # rejects a completed trip. 'passed' stays false until all checks finish.
    expect_expiry = False
    expect_gap = result.get("freshness", {}).get("mode") == "gap"
    if "robustness" in result:
        result["disturbance_check"] = verify_trial(result, arrays)
        expect_expiry = result["robustness"]["name"] == "delay120"
        if "settle" in result:
            from settle_audit import verify_settle
            result["settle_check"] = verify_settle(result, arrays, report, gait.settle["wait_ticks"])
            write(output / "result.json", result)
        if "timing" in result:
            from timing_trial import verify_timing
            result["timing_check"] = verify_timing(result, arrays, report)
        write(output / "result.json", result)
        if "freshness" in result:
            from freshness_trial import verify_window
            # Apply the same checks as the batch audit before reporting a
            # successful individual trial. Keep the saved verdict false on error.
            verify_window(dict(result, passed=True), arrays)
    assert audit["complete"] and audit["feedback"]["samples"] == result["applied_v01_checked"]*16
    assert result["lidar_scans"] and result["lidar_points"] and result["contact_steps"]
    assert not result["self_contacts"], "self-contact in the 800 Hz simulation"
    assert audit["feedback"]["upstream_model"]["outside_steps"] == 0
    assert not audit["feedback"]["velocity"]["outside_steps"] and result["peak_tilt_deg"] < 35
    assert all(np.isfinite(a).all() for a in arrays.values())
    assert np.allclose(np.diff(arrays["t"]), .02, atol=1e-8, rtol=0)
    # M1 publishes the last assessed pose asynchronously. Its clock can be a
    # tick ahead of that pose. Check the recent physics samples, not a prediction.
    for i, measured in enumerate(arrays["nav_observed_xy"][6:], 6):
        # During a rejected pose pair, M1 deliberately retains the last valid pose.
        if case == "localization" and arrays["pose_validity"][i] == Validity.INVALID:
            continue
        assert np.min(np.linalg.norm(xyz[i-6:i+1, :2] - measured, axis=1)) < 1e-6, "M1 pose mismatch"
    assert grid["received"] > 1 and report["run"]["provenance"]["control"] == "M10-MuJoCo-Campus-v3"
    assert result["measured_stop"] and result["body_and_joints_stop"] and not result["nav_canceling"]
    # Route input validation accepts native Python coordinates only.
    assert all(campus.free(*p) for p in xyz[:, :2].tolist()), "outside campus corridor"
    assert min(arrays["soc"]) >= RESERVE, "below SIM energy reserve"
    charge, = report["charges"]
    assert charge["kind"] == "PRE" and charge["separated_at"] and charge["final_soc"] >= charge["required_soc"]
    assert audit["outside_either_steps"] > 0, "4999 regression no longer reproduces"
    reason = result["last_reason"]
    if "route_audit" in result:
        # A failed trip can still prove stop and cancellation. Never convert
        # that observation into a successful arrival or a completed route.
        if blocked is not None:
            assert not arrays["policy_input"][blocked+1:].any() and not cmd[blocked+1:].any()
            assert report["run"]["status"] == "HELD" and result["controller_stop"]
            result["hold_stop_verified"] = True
            write(output / "result.json", result)
        if expect_expiry or expect_gap:
            expected = result["timing_check"]["patrol_reason"] if expect_gap else (
                "MOTION_LEASE_EXPIRED" if "timing" in result else "NO_PROGRESS")
            assert blocked is not None and reason == expected and grid["ready"]
            assert result["route_audit"]["within_corridor"] and result["route_audit"]["order_ok"]
        else:
            assert result["route_audit"]["geometry_ok"], "incomplete or out-of-corridor patrol"
    if case == "strict":
        assert blocked is not None and result["fault"] == reason == "JOINT_TARGET_REJECTED"
        assert not result["projected_steps"] and grid["ready"]
        assert np.allclose(arrays["target"][blocked:], gait.io.default_pos)
    else:
        assert not result["fault"] and result["projected_steps"] and result["feedback"] > 5
        assert np.count_nonzero(cmd[:, 0]) > 20 and np.max(v[:, 0]) > .15 and residual.max() > .05
        assert result["trajectory_m"] > .65 and np.ptp(arrays["nav_observed_xy"][:, 0]) > .5
    if case in ("patrol", "library", "crossing") and not (expect_expiry or expect_gap):
        if "settle" in result:
            assert result["settle_check"]["arrivals_ok"], "unstable arrival at end of VERIFY"
        assert grid["ready"] and report["run"]["status"] == "SUCCEEDED" and not report["missed"]
        assert [v["result"] for v in report["visits"]] == ["NORMAL", "NORMAL", "ARRIVED"]
        assert [v["name"] for v in report["visits"]] == ["W1", "W2", "HOME"]
        prefix = []
        if case == "crossing":
            verify_crossing(result, arrays, report)
            prefix = ["acquire", "FollowPath", "revoke", "canceled"]
        assert result["nav_actions"] == 3 + bool(prefix)
        assert result["events"] == prefix + ["acquire", "FollowPath", "succeeded"] * 3
        assert result["station_error_m"] <= .2 and np.ptp(xyz[:, 2]) > .04
        assert all(p["body_and_joints_still"] for p in result["phases"] if p["phase"] == "INSPECT")
    else:
        assert report["run"]["status"] == "HELD" and not report["visits"] and result["canceled"] == 1
        assert result["events"] == ["acquire", "FollowPath", "revoke", "canceled"]
        assert blocked is not None
        # The measured pose and post-step map check refer to the end of a tick.
        # A command integrated before that expiry remains in the trace.
        first_zero = blocked + int(case == "compound")
        if case == "compound":
            from compound_trial import verify_compound
            verify_compound(result, arrays, report)
        if case == "stale" and arrays["grid_expired_during_step"][blocked]:
            assert arrays["grid_expired_during_step"].sum() == 1
            first_zero += 1
        assert not cmd[first_zero:].any()
        if case == "stale":
            assert blocked > result["injection_step"] and grid["latched"]
            assert grid["reason"] == reason == "NAV2_COSTMAP_STALE"
        if case == "localization":
            loc = result["localization"]
            assert loc["large_step"] <= blocked < loc["restored_step"]
            assert not arrays["walk_ready"][blocked:].any()
            assert (arrays["pose_validity"][blocked:loc["restored_step"]] == Validity.INVALID).any()
            assert (arrays["pose_validity"][-25:] == Validity.VALID).all()
            assert reason == "LOCALIZATION_MISMATCH" and result["m1_reason"] == "HELD"
            assert grid["ready"] and not result["controller_stop"]


def run(args):
    trial = Robustness(args.disturbance) if args.disturbance else None
    queue = None
    if args.queue_case:
        from queue_trial import QueueTrial
        if (args.disturbance, args.fastdds, args.freshness) != ("combined13", "sync", "latest"):
            raise ValueError("M20 requires the synchronous M19 combined profile")
        queue = QueueTrial(args.queue_case)
    freshness = None
    if args.freshness:
        from freshness_trial import Freshness
        required = {"gap": "combined13", "edge": "delay120"}
        if not args.fastdds or args.disturbance != required.get(args.freshness, args.disturbance):
            raise ValueError("M19 requires Fast DDS and a matching campus condition")
        freshness = Freshness(args.freshness)
    if args.fastdds:
        import os
        from fastdds_trial import check_environment, capture
        from fastdds_resources import Monitor
        if not args.refine:
            raise ValueError("M18 requires M17 and the original M16 turn checks")
        check_environment(args.fastdds, os.environ)
    if args.refine and not args.turn:
        raise ValueError("M17 requires the M16 SIM turn trial")
    if args.turn and args.settle_wait != 5:
        raise ValueError("M16 requires the five-tick SIM arrival trial")
    if args.settle_wait is not None and not args.timing:
        raise ValueError("M15 requires the guarded M14 timing trial")
    if args.timing and (not trial or trial.name not in ("delay20", "delay120", "combined13", LIBRARY)):
        raise ValueError("M14 requires a delayed campus SIM trial")
    if trial and (args.case != (LIBRARY if trial.name == LIBRARY else "patrol") or args.tracking != "margin"):
        raise ValueError("M13 requires the matching M12 SIM patrol")
    root, data, output = args.root.resolve(), args.data.expanduser().resolve(), args.work.resolve()
    write(output / "assets.json", validate_assets(root, data))
    from mujoco_gait import Gait
    from sim_console import check_empty_domain
    from planar_world import World
    from sim_support import require_local_domain

    require_local_domain()
    inputs = CampusInputs.prepare(data / "nav2_v3", data / "pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml",
                                  output, fault_trial=args.case in ("stale", "compound"))
    gait = Gait(root, data / SCENE, inputs.campus.station, comparison=args.case != "strict", trial=trial,
                settle_wait=args.settle_wait, refine=args.refine)
    with ExitStack() as stack:
        if trial:
            trial.prepare_recording(stack)
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(rclpy.try_shutdown)
        check_empty_domain()
        crossing = None
        if args.case in ("crossing", "compound"):
            from moving_obstacle import MovingObstacle
            crossing = MovingObstacle(inputs.campus.station)
        forecast = None
        if args.case == "library":
            # The sloped library approach consumes more metres than the centreline.
            # Allow 10% extra travel in the estimate, independently of the SOC reserve.
            forecast = Energy(per_m=Energy().per_m * 1.10, version="sim-gait-distance-110-v1")
        world = World(stack, None, root / "ros_pkgs/hn_nav2_sim/config/nav2_params.yaml",
                      output, live=True, campus_inputs=inputs, gait=gait, crossing=crossing, forecast=forecast,
                      tracking=args.tracking, freshness=freshness)
        world.fastdds = args.fastdds
        if args.timing:
            from lease_trial import LeaseTrial
            world.lease_trial = LeaseTrial()
        if args.turn:
            if list(gait.io.foot_links) != TURN_PROFILE["feet"]:
                raise ValueError("unexpected foot order")
            world.turn = TurnRamp()
        if args.refine:
            from state_service import top_up
            world.top_up = top_up
        if queue:
            queue.configure(world)
        try:
            world.ready()
            if args.fastdds:
                runtime = capture(args.fastdds, world)
                monitor = Monitor(world.procs)
                monitor.start()
            try:
                run_id, result, trace = exercise(args.case, world, stack, queue)
            finally:
                if args.fastdds:
                    resources = monitor.stop()
            if args.fastdds:
                result["fastdds"] = runtime
        finally:
            # Always withdraw ownership, even if a check in the test client fails.
            world.driver.revoke()
            for _ in range(350):
                world.step(connected=False, app_deadline_ms=0)
                if physical_stop(world):
                    break
            else:
                raise RuntimeError("campus shutdown stop unconfirmed")
        report = queue.report(world.driver.patrol) if queue else world.driver.patrol.report(run_id)
    if args.fastdds:
        write(output / "resources.json", resources)
    result["shutdown_stop_confirmed"] = True
    verify(result, trace, report, gait, inputs.campus, output)
    result["passed"] = True
    write(output / "result.json", result)
    if queue:
        print("PASS M20", queue.case, result["queue_check"]["status"], round(result["trajectory_m"], 3), "m")
        return
    label = "M14" if args.timing else "M13" if trial else milestone(args.case, args.tracking)
    if gait.settle:
        label = "M17" if args.refine else "M16" if args.turn else "M15"
    print("PASS", "M19" if freshness else "M18" if args.fastdds else label,
          args.disturbance or args.case,
          result["mission"]["status"], result["last_reason"],
          round(result["trajectory_m"], 3), "m, raw violations", result["audit"]["raw_outside_steps"],
          "of", gait.actor_steps, "actor steps", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "data", "work"):
        parser.add_argument("--" + name, type=Path, required=True)
    parser.add_argument("--case", choices=M10 + M11 + ("compound",), required=True)
    parser.add_argument("--tracking", choices=("reference", "margin"), default="reference")
    parser.add_argument("--disturbance", choices=(*CASES, LIBRARY))
    parser.add_argument("--timing", action="store_true")
    parser.add_argument("--settle-wait", type=int, choices=WAITS)
    parser.add_argument("--turn", action="store_true")
    parser.add_argument("--refine", action="store_true")
    parser.add_argument("--fastdds", choices=("sync", "async"))
    parser.add_argument("--freshness", choices=("latest", "gap", "edge"))
    parser.add_argument("--queue-case", choices=("complete", "stall"))
    if not __debug__:
        parser.error("enable assertions")
    run(parser.parse_args())
