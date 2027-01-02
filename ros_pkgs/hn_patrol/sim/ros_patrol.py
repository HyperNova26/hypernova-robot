#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Actual Nav2 + M1 + M5 on a synthetic map, with SimNav and planar kinematics.

Provide pinned route_walk and hn_robot_state on PYTHONPATH, plus the local
hn_patrol package. --nav2 takes the pinned hn_nav2_sim/config/nav2_params.yaml.
No hardware, vehicle bridge, gait policy or actuator model runs in this test.
"""
import argparse
from contextlib import ExitStack
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import time

import rclpy
from hn_sim_interfaces.msg import Motion, Request
from hn_patrol.ros_nav import ms
from planar_world import World, require_local_domain


def run(world, patrol, fault_only):
    d = world.driver
    route = patrol.command("save", "save", name="SIM W1 W2",
                           points=[dict(name=f"W{i}", x=.75*i, y=0., inspect=True) for i in (1, 2)])
    patrol.command("approve", "approve", **route)
    patrol.command("enqueue", "enqueue", route_id=route["route_id"])
    patrol.command("arm", "arm")
    if fault_only == "guard_exit":
        return receiver_expiry(world)
    if fault_only:
        return {"failure": interrupt(world, patrol, fault_only), "events": d.events}
    inspected, interrupted = [], False
    for _ in range(1800):
        world.step()
        snapshot = patrol.snapshot()
        if snapshot["phase"] == "INSPECT":
            assert d.observation().stopped
            inspected.append(snapshot["goal"]["name"])
            goal = snapshot["goal"]
            assert patrol.inspect("NORMAL", evidence=f"SIM-{world.steps}", captured_at=patrol.clock(), goal_id=goal["id"],
                                  run_id=goal["run_id"], attempt=goal["attempt"])
            world.devices.power.percentage -= patrol.energy.per_inspection
        elif d.goal and d.goal["name"] == "W2" and not interrupted and world.x > .95:
            interrupted = True
            d.revoke()
            patrol.command("pause", "pause")
            world.wait(lambda: not d.canceling and d.observation().stopped and d.motion.mode == Motion.NONE)
            assert any(x["event"] == "canceled" for x in d.events)
            manual = []
            for key, direction in (("S", -1), ("W", 1)):
                d.acquire(Motion.TELEOP)
                generation = d.gen
                assert not d.teleop_keys(key, deadman=True, generation=generation-1, issued_ms=ms())
                first = len(world.commands)
                for pressed, count in ((True, 7), (False, 3), (True, 12)):
                    for _ in range(count):
                        d.request(Request.APP)
                        assert d.teleop_keys(key if pressed else (), deadman=pressed, generation=generation,
                                             issued_ms=ms(), speed=.20)
                        world.step()
                    if count == 7:
                        assert not d.motion.active and d.motion.reason == "WAIT_RELEASE"
                        assert not any(any(row[1:]) for row in world.commands[first:])
                assert d.motion.active and d.motion.mode == Motion.TELEOP and world.nav.command()[0]*direction > 0
                applied = [row[1] for row in world.commands[first:] if any(row[1:])]
                assert applied and all(math.isclose(v, .20*direction, abs_tol=1e-6) for v in applied)
                d.teleop_keys((), deadman=False, generation=generation, issued_ms=ms())
                world.wait(lambda: d.motion.reason == "DEADMAN_RELEASED" and d.observation().stopped)
                world.step()  # Persist the same qualified stop before requesting another owner.
                assert patrol.snapshot()["queue_state"] == "HELD" and not any(world.commands[-1][1:])
                manual.append(dict(key=key, generation=generation, vx=applied[0], samples=len(applied),
                                   stopped=True, release=d.motion.reason))
            patrol.command("resume", "resume")
            print("PASS FollowPath cancellation, manual release/press, stop and resume", flush=True)
        elif inspected == ["W1", "W2"] and snapshot["phase"] == "IDLE" and d.observation().stopped:
            break
    else:
        raise AssertionError((snapshot, d.events, world.measured[-1:]))
    assert interrupted and math.hypot(world.x, world.y) < .2 and inspected == ["W1", "W2"]
    success = [e["name"] for e in d.events if e["event"] == "succeeded"]
    assert success == ["W1", "W2", "HOME"], d.events
    completed = patrol.report(snapshot["runs"][0]["id"])
    charges = completed["charges"]
    assert len(charges) == 1 and charges[0]["kind"] == "PRE" and charges[0]["separated_at"]
    assert completed["run"]["status"] == "SUCCEEDED" and not completed["missed"]
    assert .10 <= completed["run"]["final_soc"] < charges[0]["final_soc"]
    print("PASS simulated BMS, pre-charge, separation and reserve", flush=True)
    report = dict(patrol=completed, manual=manual, commands=world.commands.copy(), measured=world.measured.copy(), inspected=inspected,
                  goals=success, recovery_messages=len(world.spin_commands), sole_writer="hn_motion_guard",
                  events=d.events.copy(), plant="SimNav planar kinematics", map="synthetic")
    print("PASS W1, W2 and return with Nav2", flush=True)

    patrol.command("enqueue-second", "enqueue", route_id=route["route_id"])
    if patrol.snapshot()["queue_state"] != "ARMED":
        patrol.command("arm-second", "arm")
    report["failure"] = interrupt(world, patrol, "stale")
    return report


def receiver_expiry(world):
    """Remove only this world's guard. Sample the real consumer without /clock ticks."""
    nav = world.nav
    samples = []

    def moving():
        command, now, issued, expires = nav.command_sample()
        if not world.driver.motion.active or command[0] <= .15:
            return False
        samples.append((now, issued, expires, float(command[0])))
        return True

    world.wait(moving, 12)
    guard = world.procs["guard_nav"]
    guard.kill()  # No shutdown callback or final zero can mask a receiver failure.
    end = time.monotonic() + .55
    while time.monotonic() < end:
        command, now, issued, expires = nav.command_sample()
        samples.append((now, issued, expires, float(command[0])))
        assert 0 < expires - issued <= 80
        if now >= expires:
            assert not any(command), "expired velocity reached SimNav"
        time.sleep(.002)
    guard.wait(timeout=2)
    assert samples[-1][0] > samples[-1][2]
    assert not any(nav.command())
    last = max(t - start for t, start, _, vx in samples if vx)
    print(f"PASS guard exit, last nonzero at {last:.2f} ms from issue, none after expiry", flush=True)
    return dict(fault="guard_exit", last_nonzero_age_ms=last, expired_nonzero=0,
                columns=["read_ms", "issued_ms", "expires_ms", "vx"], samples=samples)


def interrupt(world, patrol, fault):
    d = world.driver
    start, first_event = world.steps, len(d.events)
    world.wait(lambda: d.motion.active and abs(world.nav.command()[0]) > .10, 12)
    world.fault = fault
    injected = world.steps
    reason = "LOCOMOTION_STALE" if fault == "stale" else "LOCOMOTION_UNSAFE"
    world.wait(lambda: not d.motion.active and d.diag.get("reason") == reason and not any(world.nav.command()))
    zero = world.steps
    code = int(d.diag["locomotion_code"])
    if fault != "stale":
        assert code == {"tilt": 3, "collapse": 5}[fault], code
    world.wait(lambda: not d.goal and any(e["event"] == "canceled" for e in d.events[first_event:]))
    canceled = world.steps
    world.fault = None
    world.wait(lambda: d.diag.get("reason") == "HELD" and d.diag["stop_confirmed"] == "true")
    stopped = world.steps
    for _ in range(15):
        world.step()
    assert not any(any(row[1:]) for row in world.commands[zero:])
    assert patrol.snapshot()["queue_state"] == "HELD"
    print(f"PASS {fault}, {reason}, stop and no restart", flush=True)
    interrupted = patrol.report(patrol.state["run_id"])
    assert interrupted["missed"] == ["W1", "W2", "HOME"]
    return dict(patrol=interrupted, fault=fault, reason=reason, code=code, measured=world.measured[start:],
                commands=world.commands[start:], queue_state="HELD", events=d.events[first_event:],
                injected_s=injected / 50, zero_s=zero / 50, canceled_s=canceled / 50,
                recovered_and_stopped_s=stopped / 50)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nav2", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--fault-only", choices=("stale", "tilt", "collapse", "guard_exit"),
                        help="Run a single failure in a fresh graph. Default runs a patrol then stale feedback.")
    args = parser.parse_args()
    if not __debug__ or args.output.exists():
        parser.error("enable Python assertions and provide a new output path")
    require_local_domain()
    from hn_patrol.engine import Patrol
    from hn_patrol.route import CampusMap
    with ExitStack() as stack:
        scratch = Path(stack.enter_context(TemporaryDirectory()))
        rclpy.init(args=[])
        stack.callback(rclpy.try_shutdown)
        patrol = Patrol(scratch / "patrol.db", CampusMap.synthetic(), mode="SIM")
        stack.callback(patrol.close)
        world = World(stack, patrol, args.nav2, scratch)
        world.ready()
        output = run(world, patrol, args.fault_only)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(output, stream, indent=2, allow_nan=False)
        stream.write("\n")


if __name__ == "__main__":
    main()
