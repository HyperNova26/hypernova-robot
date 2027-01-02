#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Drive the two campus demo routes on one M36 Nav2/12-axis MuJoCo boot."""
import argparse
from collections import deque
from contextlib import ExitStack
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.signals import SignalHandlerOptions

from campus_runtime import CampusInputs
from hn_gateway.recovery_gateway import RecoveryGateway
from hn_gateway.server import Server
from hn_patrol.sim_mission import drawn_patrol
from sim_bundle import NAV, admit
from sim_models.patrol_plant import PatrolRig
from sim_scenarios.patrol_routes import CAMPUS_SOC
from planar_world import World
from sim_console import check_empty_domain
from trials.sim_http_trial import Trial, stopped
from sim_records.sim_recorder import Recorder, isolate_startup_heap
from sim_support import require_local_domain, terminate
from final_veto import FinalVetoProbe, verified_veto
from route12_audit import acceptance, clips_complete, remote_evidence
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


def record(app, world):
    row = app.patrol_sample()
    # Only the retrospective scorer receives the simulated body's true pose.
    row["truth"] = list(map(float, world.sensors._plant.pose))
    return row


def observe(app, world, recorder, result, *, op=None, probe=None):
    """Consume one post-control tick at a time, independent of the operator transport."""
    history = deque(maxlen=50)
    result.update(min_soc=1., boots=[world.driver.run], walking=[], charging_motion=False, arrivals=[])
    previous, since = None, None
    end = time.monotonic() + 2200
    while time.monotonic() < end:
        yield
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
            row = record(app, world)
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
                if op is not None and (drive.fault or drive.event is not None):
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
            result["held_steps"] = world.steps-since
            if op is None:
                # Keep checking every tick, even during report and clip download.
                continue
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
        elif op is not None and state["phase"] == "IDLE" and not state["run_id"] and world.sensor_stop_confirmed():
            s = op.state()
            if len(s["runs"]) == 2:
                break
    else:
        raise TimeoutError("representative patrol timed out")


class ObservedGateway(RecoveryGateway):
    """Keep HTTP dispatch, deadlines and the plant on the standard server loop."""
    monitor = None

    def __init__(self, patrol, world):
        super().__init__(patrol, world)
        self.served = []

    def report_served(self, raw):
        # Retain the exact read snapshot. Decode after the control loop exits.
        self.served.append(raw)

    def tick(self, dt):
        super().tick(dt)
        if self.monitor is not None:
            next(self.monitor)


def remote_trial(stack, app, inputs, out, result, monitor):
    server = Server(app, inputs.campus, 0, synthetic=False)
    stack.callback(server.server_close)
    stopped_event = threading.Event()
    executable = os.getenv("HN_CLOUD_PYTHON") or os.getenv("HN_ACTOR_PYTHON") or sys.executable
    trial = subprocess.Popen([executable, "-B", Path(__file__).with_name("route12_operator.py"),
                              "--url", f"http://127.0.0.1:{server.server_port}",
                              "--map", inputs.directory, "--out", out])
    stack.callback(terminate, trial)

    def watch():
        try:
            trial.wait(timeout=2300)
        finally:
            stopped_event.set()

    threading.Thread(target=watch, daemon=True).start()
    next(monitor)
    app.monitor = monitor
    try:
        server.run(stopped_event)
    finally:
        app.monitor = None
        monitor.close()
        result["last"] = record(app, app.sim)
    if trial.poll() != 0:
        raise RuntimeError("loopback WSS operator failed")
    remote = json.loads((out/"remote.json").read_text())
    # No issue of a local operator token. Compare the received reports with
    # the records served by the gateway before crediting either outcome.
    state = app.patrol.snapshot()
    result.update(runs=state["runs"], queue=state["queue"], jobs=remote["jobs"],
                  reports=remote["reports"], link=remote["link"], clips=remote["clips"])
    reports = [json.loads(raw) for raw in app.served]
    store = hashlib.sha256(("SIM/" + app.event_stream).encode()).hexdigest()[:32]
    result["reports_match"] = remote["reports"] == reports
    result["clips_complete"] = clips_complete(remote, reports, store)
    result["remote_verified"] = remote_evidence(result, remote, reports, store)
    return result["remote_verified"] and len(reports) == 2 and all(
        report["run"]["status"] == "SUCCEEDED" for report in reports)


def run(args, stack, result):
    require_local_domain()
    root, out, data = args.root, args.out, args.data
    from patrol_profile import Profile
    profile = Profile.read(root)
    binary, = root.glob(f"hn-m22.????????/native/{profile.bridge}")
    result.update(board=profile.board, policy_name=profile.policy)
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
    result.update(routes=sensors.routes, map_version=campus.version, held_steps=0,
                  operator="WSS" if args.remote else "in-process", turn_first=True, initial_soc=CAMPUS_SOC)
    world = World(stack, None, root/NAV, out, live=True, campus_inputs=inputs, sensors=sensors,
                  patrol_factory=drawn_patrol, persist=True, turn_first=True, freshness=gap)
    sensors.source["guard_run_id"] = world.driver.run
    world.devices.power.percentage = CAMPUS_SOC
    isolate_startup_heap(stack)
    world.ready()
    patrol = world.driver.patrol
    app = ObservedGateway(patrol, world)
    patrol.control_version = "M36-MuJoCo-Campus-v3"
    try:
        if args.remote:
            with timing:
                world.timing = timing
                return remote_trial(stack, app, inputs, out, result, observe(app, world, recorder, result))
        op = Operator(app)
        result["jobs"] = op.launch(sensors.routes)
        with timing:
            world.timing = timing
            for _ in observe(app, world, recorder, result, op=op, probe=gap or veto):
                op.step()
        s = op.state()
        result.update(last=record(app, world), runs=s["runs"], queue=s["queue"])
        result["reports"] = [op.api("report", run["id"]) for run in reversed(s["runs"])]
        return len(s["runs"]) == 2 and all(run["status"] == "SUCCEEDED" for run in s["runs"])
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
        result["timing"] = {k: v for k, v in report.items()
                            if k not in ("history", "input_history", "slowest_motion", "worst_interval")}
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
    probes.add_argument("--remote", action="store_true", help="use the local WSS relay and robot adapter")
    probes.add_argument("--timing-probe", action="store_true")
    probes.add_argument("--final-veto-probe", choices=("deadline", "revoked"))
    args = cli.parse_args()
    probe = args.timing_probe or bool(args.final_veto_probe)
    args.out.mkdir()
    result = dict(passed=False, sources={name: hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()
                                         for name in ("route12.py", "route12_operator.py", "route12_audit.py",
                                                      "route12_timing.py", "final_veto.py")})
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
