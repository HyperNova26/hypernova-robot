#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Drive the two campus demo routes on one M36 Nav2/R7/12-axis MuJoCo boot."""
import argparse
from collections import deque
from contextlib import ExitStack
import hashlib
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.signals import SignalHandlerOptions

from campus_runtime import CampusInputs
from hn_gateway.patrol_gateway import PatrolGateway
from hn_patrol.sim_mission import drawn_patrol
from m32_bundle import NAV, admit
from m36_plant import PatrolRig
from planar_world import World
from sim_console import check_empty_domain
from sim_http_trial import Trial, stopped
from sim_recorder import Recorder
from sim_support import require_local_domain
from final_veto import FinalVetoProbe, verified_veto
from route12_audit import acceptance
from route12_timing import ObserverGap, Timing, reproduced


class Operator(Trial):
    """In-process operator using the normal command, ticket and lease contracts."""
    def __init__(self, app):
        self.app = app
        self.result = {}
        self.seq, self.beat = 0, 0.
        self.token = app.handle("claim", body={"operator": "M48 route SIM"})["token"]

    def api(self, path, body=None):
        return self.app.handle(path, self.token, body)

    def step(self):
        if time.monotonic() - self.beat >= .25:
            self.heartbeat(dict(session=dict(ticket=self.app._heartbeat_ticket(self.token))))
        self.app.tick(.02)

    def launch(self, routes):
        end = time.monotonic() + 20
        while time.monotonic() < end:
            self.step()
            s = self.state()
            if s["nav2"]["ready"] and s["nav2"]["motion_stopped"] and s["robot"]["camera_fresh"] and stopped(s):
                break
        else:
            raise RuntimeError("M36 not ready")
        ids = []
        for spec in routes:
            receipt = self.command("save", **spec)
            self.command("approve", **receipt)
            ids.append(receipt["route_id"])
        now = self.state()["now"]
        for i, rid in enumerate(ids):
            self.command("enqueue", route_id=rid, scheduled_at=now+5*i)
        jobs = self.state()["queue"]
        self.command("arm")
        return jobs


def record(op, world):
    row = op.app.patrol_sample()
    # Only the retrospective scorer receives the simulated body's true pose.
    row["truth"] = list(map(float, world.sensors._plant.pose))
    return row


def observe(op, world, recorder, result, probe):
    history = deque(maxlen=50)
    result.update(min_soc=1., boots=[world.driver.run], walking=[], charging_motion=False, arrivals=[])
    previous, since = None, None
    end = time.monotonic() + 2200
    while time.monotonic() < end:
        op.step()
        world.timing.mark("operator_done")
        if probe:
            probe.arm(world)
            if world.steps > 1500 and since is None:
                raise TimeoutError("probe did not produce a hold")
        state = world.driver.patrol.state
        drive = world.drive
        result["min_soc"] = min(result["min_soc"], world.devices.power.percentage)
        if world.driver.run != result["boots"][-1]:
            result["boots"].append(world.driver.run)
        if any(drive.command):
            if world.charging or world.docked:
                result["charging_motion"] = True
            if state["run_id"] not in result["walking"]:
                result["walking"].append(state["run_id"])
        history.append(dict(step=world.steps, candidate=world.candidate, generation=world.lease_generation,
                            authorized=world.authorized, applied=drive.command, twist=world.sensors.twist,
                            authority=world.sensors.decision.get("authority"), motion=world.driver.motion.reason,
                            direction=drive.owner.direction, phase=state["phase"], reason=state["reason"],
                            refusal=drive.evidence.get("refusal"), now=drive.now,
                            policy=world.sensors.decision.get("policy"), limit=world.sensors.decision["limit_ms"],
                            window_ns=world.sensors.decision["window_ns"]))
        sig = tuple(state[k] for k in ("phase", "reason", "run_id", "idx", "charge_id"))
        if sig != previous or world.steps % 25 == 0:
            world.timing.mark("record")
            row = record(op, world)
            recorder.submit(row, progress=sig if sig != previous or world.steps % 250 == 0 else None)
            world.timing.mark("record_done")
            # Purely retrospective. Navigation and inspection never see the truth pose.
            if sig != previous and (row["phase"] == "INSPECT" or
                                    (row["phase"] == "IDLE" and previous and previous[2])):
                home = row["phase"] == "IDLE"
                point = result["routes"][len(result["walking"])-1]["points"][row["idx"]]
                target = world.sensors.campus.station if home else (point["x"], point["y"])
                result["arrivals"].append(dict(name="HOME" if home else point["name"], step=world.steps,
                                               measured_m=math.dist(row["xy"], target),
                                               physical_m=math.dist(row["truth"][:2], target),
                                               stopped=row["stopped"], axes=row["physics"]["feedback_axes"]))
            result["last"] = row
            previous = sig
        if state["phase"] == "HELD" or state["queue_state"] == "HELD":
            if since is None:
                since = world.steps
                result["before_hold"] = list(history)
                result["held_generation"] = world.driver.gen
                result["held_run"] = state["run_id"]
                result["post_hold_motion"] = 0
                if drive.fault or drive.event is not None:
                    try:
                        op.command("resume")
                    except ValueError as exc:
                        result["resume_denied"] = str(exc)
                    else:
                        raise RuntimeError("terminal hold allowed restart")
            elif (state["run_id"] != result["held_run"] or world.driver.gen != result["held_generation"]
                  or any(drive.command) or "grant_seq" in drive.evidence):
                result["post_hold_motion"] += 1
                raise RuntimeError("motion or new owner after hold")
            veto = world.final_veto_shutdown()
            if veto is not None:
                result["held_veto"] = veto
                if veto["confirmed"]:
                    break
            elif world.steps - since >= 75 and (world.sensor_stop_confirmed()
                                                or world.fault_shutdown_confirmed()
                                                or (drive.halt and drive.now - drive.event >= 5_000_000)):
                break
            if world.steps - since >= 500:
                break
        elif since is not None:
            raise RuntimeError("automatic restart after hold")
        elif state["phase"] == "IDLE" and not state["run_id"] and world.sensor_stop_confirmed():
            s = op.state()
            if len(s["runs"]) == 2:
                break
    else:
        raise TimeoutError("representative patrol timed out")
    s = op.state()
    result.update(last=record(op, world), runs=s["runs"], queue=s["queue"], held_steps=world.steps-since if since else 0)
    result["reports"] = [op.api("report", run["id"]) for run in reversed(s["runs"])]
    return len(s["runs"]) == 2 and all(run["status"] == "SUCCEEDED" for run in s["runs"])


def run(args, stack, result):
    require_local_domain()
    root, out, data = args.root, args.out, args.data
    binary, = root.glob("hn-m22.????????/native/loop_bridge")
    admit(root, root/NAV, binary, out, m36=True)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    stack.callback(rclpy.try_shutdown)
    check_empty_domain()
    inputs = CampusInputs.prepare(data/"nav2_v3", data/"pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml", out)
    campus = inputs.campus
    recorder = stack.enter_context(Recorder(out/"route12.jsonl"))
    timing = Timing()
    gap = ObserverGap() if args.timing_probe else None
    veto = FinalVetoProbe(args.final_veto_probe) if args.final_veto_probe else None
    sensors = PatrolRig(stack, campus, "route12", out, root, data, binary, record=False, timing=timing)
    sensors.routes = [dict(name=name, points=points) for name, points in
                      zip(("전정대 한 바퀴", "도서관 왕복"), campus.demo_points(), strict=True)]
    sensors.panels = {(p["x"], p["y"]): level for spec in sensors.routes
                      for p, level in zip(spec["points"], (220, 40), strict=True)}
    result.update(routes=sensors.routes, map_version=campus.version)
    world = World(stack, None, root/NAV, out, live=True, campus_inputs=inputs, sensors=sensors,
                  patrol_factory=drawn_patrol, persist=True, turn_first=True, freshness=gap)
    sensors.source["guard_run_id"] = world.driver.run
    world.devices.power.percentage = .55
    world.ready()
    patrol = world.driver.patrol
    app = PatrolGateway(patrol, world)
    patrol.control_version = "M36-MuJoCo-Campus-v3"
    try:
        op = Operator(app)
        result["jobs"] = op.launch(sensors.routes)
        with timing:
            world.timing = timing
            return observe(op, world, recorder, result, gap or veto)
    finally:
        world.timing = None
        app._disconnect()
        end = time.monotonic() + 10.
        while time.monotonic() < end:
            world.step(connected=False, app_deadline_ms=0)
            drive = world.drive
            if drive.event and drive.now-drive.event < 5_000_000:
                continue
            shutdown = world.final_veto_shutdown()
            if shutdown is not None:
                if shutdown["confirmed"]:
                    break
                continue
            if drive.halt and not world.driver.canceling and not world.driver.motion.active:
                break
            if world.sensor_stop_confirmed() or world.fault_shutdown_confirmed():
                break
        result.update(stop_confirmed=world.sensor_stop_confirmed(), fault_hold=world.fault_shutdown_confirmed(),
                      veto_shutdown=world.final_veto_shutdown(),
                      halt=world.drive.halt, fault=world.drive.fault)
        if "before_hold" in result:
            (out/"hold.json").write_text(json.dumps(result["before_hold"], allow_nan=False))
        result["recording"] = dict(submitted=recorder.submitted, rejected=recorder.rejected,
                                   capacity=recorder.capacity, complete=False)
        report = timing.report()
        if gap:
            report.update(armed_step=gap.armed_step, skipped=gap.skipped)
        if veto:
            report.update(final_veto_probe=veto.trace)
        (out/"timing.json").write_text(json.dumps(report, allow_nan=False, indent=2)+"\n")
        result["timing"] = {k: v for k, v in report.items() if k not in ("history", "slowest_motion", "worst_interval")}
        if gap:
            result["probe_reproduced"] = reproduced(report, result)
        if veto:
            result["probe_reproduced"] = verified_veto(report, result)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root", required=True, type=Path)
    cli.add_argument("--out", required=True, type=Path)
    cli.add_argument("--data", required=True, type=Path)
    probes = cli.add_mutually_exclusive_group()
    probes.add_argument("--timing-probe", action="store_true")
    probes.add_argument("--final-veto-probe", choices=("deadline", "revoked"))
    args = cli.parse_args()
    probe = args.timing_probe or bool(args.final_veto_probe)
    args.out.mkdir()
    result = dict(passed=False, sources={name: hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()
                                         for name in ("route12.py", "route12_audit.py", "route12_timing.py", "final_veto.py")})
    try:
        with ExitStack() as stack:
            passed = run(args, stack, result)
        result["recording"]["complete"] = True
        if probe:
            result["probe_passed"] = result["probe_reproduced"]
        result["passed"] = not probe and passed and acceptance(result)
        success = result["probe_passed"] if probe else result["passed"]
        label = "Final veto SIM" if args.final_veto_probe else "Observer gap SIM" if probe else "Campus 12-axis SIM"
        print(label, "PASS" if success else "FAILED",
              result.get("last", {}).get("reason"), args.out/"route12.json", flush=True)
    except Exception as exc:
        result["error"] = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        (args.out/"route12.json").write_text(json.dumps(result, allow_nan=False, ensure_ascii=False, indent=2)+"\n")
    raise SystemExit(0 if success else 1)
