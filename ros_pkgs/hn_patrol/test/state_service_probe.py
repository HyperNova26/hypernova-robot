#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Compare M16/M17 callback service under a deliberately unavailable 20 ms spin window.

Run in the M17 test environment on an empty localhost domain. Redirect stdout
to a JSON file. --verify FILE rechecks the evidence without importing ROS.
"""
import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace

from state_service import PROFILE, top_up


MS, TICKS = 1_000_000, 20
TOPICS = dict(diagnostics="/sim/guard/assessment", robot="/sim/guard/robot_state", motion="/sim/m5/decision")
clock = time.monotonic_ns


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def verify(report):
    """Match each actual callback to its publication and reconstruct PatrolNav's three ages."""
    require(report["domain"] > 0 and report["discovery"] == "LOCALHOST" and report["profile"] == PROFILE
            and report["topics"] == TOPICS and report["hardware_approved"] is False, "wrong SIM setup")
    summary = {}
    previous = seq = 0
    for mode in ("m16", "m17"):
        run = report[mode]
        ticks = run["ticks"]
        require(len(ticks) == TICKS, "incomplete trial")
        sent, last, stale = {}, {}, []
        counts = dict.fromkeys(TOPICS, 0)
        max_age, max_delivery = counts.copy(), counts.copy()
        rows = [run["warmup"], *ticks, run["drained"]]
        if mode == "m17":
            rows.append(run["silent"])
        for k, row in enumerate(rows):
            at = row["at_ns"]
            require(at > previous and row["inactive_zero"] is True, "unordered or moving observation")
            if k <= TICKS:
                seq += 1
                tx = sent[seq] = row["tx"]
                generated = tx["generated_ns"]
                times = [generated, *(tx[s] for s in TOPICS)]
                require(tx["seq"] == seq and previous < generated and times == sorted(times)
                        and times[-1] <= at, "wrong publication sequence")
            start, end = previous, at
            if 1 <= k <= TICKS:
                service = row["service"]
                start, end, polls = (service[key] for key in ("start_ns", "end_ns", "polls"))
                require(times[-1] <= start and generated + 20*MS <= start <= end <= at
                        and service["prior"] == 0 and len(row["callbacks"]) <= polls, "wrong spin window")
                if mode == "m16":
                    require(polls == 1, "wrong M16 poll count")
                else:
                    hit = end-start >= PROFILE["budget_ns"]
                    require(service["budget_hit"] is hit and 1 <= polls <= PROFILE["min_spins"]
                            and (hit or polls == PROFILE["min_spins"]), "wrong M17 poll budget")
            for cb in row["callbacks"]:
                s, packet, rx = cb["source"], cb["seq"], cb["received_ns"]
                require(s in TOPICS and packet in sent and (s not in last or last[s]["seq"] < packet)
                        and max(start, sent[packet][s]) <= rx <= cb["end_ns"] <= end, "unmatched callback")
                start = cb["end_ns"]
                if s == "robot":
                    require(rx//MS <= cb["stamp_ms"] <= start//MS, "wrong robot receipt stamp")
                else:
                    require(cb["stamp_ms"] == sent[packet]["generated_ns"]//MS, "wrong sender stamp")
                last[s] = cb
                if 1 <= k <= TICKS:
                    counts[s] += 1
                    max_delivery[s] = max(max_delivery[s], (rx-sent[packet][s])/MS)
            require(last.keys() == TOPICS.keys(), "missing initial state")
            ages = {s: at//MS-last[s]["stamp_ms"] for s in TOPICS}
            fresh = all(0 <= age < 120 for age in ages.values())
            require(row["ages_ms"] == ages and row["safe"] is fresh and row["stopped"] is fresh
                    and row["fault"] == ("" if fresh else "STATE_STALE"), "observation disagrees with clocks")
            if 1 <= k <= TICKS:
                for s in TOPICS:
                    max_age[s] = max(max_age[s], ages[s])
                if not fresh:
                    stale.append(k)
            elif k <= TICKS+1:
                require(fresh and all(cb["seq"] == seq for cb in last.values()), "queue not drained")
            else:
                require(not row["callbacks"] and at-previous >= 120*MS and not fresh, "silence did not expire")
            previous = at
        if mode == "m17":
            require(not stale and all(counts.values()), "M17 failed to refresh stopped state")
        summary[mode] = dict(stale_ticks=stale, callbacks=counts, max_age_ms=max_age,
                             max_publish_to_callback_ms=max_delivery)
    return summary


def run(stack):
    # Keep ROS and the Nav2 message dependencies out of the offline verifier.
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "hn_gateway/test"))
    from sim_console import check_empty_domain
    from sim_support import require_local_domain
    import rclpy
    from hn_patrol.assessment import Assessment
    from hn_interfaces.msg import RobotState, RunTarget, Validity
    from hn_sim_interfaces.msg import GuardAssessment, Motion
    from hn_patrol.ros_nav import PatrolNav

    require_local_domain()
    require(not any(os.getenv(k) for k in ("ROS_DISCOVERY_SERVER", "FASTDDS_DEFAULT_PROFILES_FILE",
                                            "FASTRTPS_DEFAULT_PROFILES_FILE")), "unexpected DDS overrides")
    rclpy.init(args=[])
    stack.callback(rclpy.try_shutdown)
    check_empty_domain()

    def node(name):
        n = rclpy.create_node(name, enable_rosout=False, start_parameter_services=False)
        stack.callback(n.destroy_node)
        return n

    source, reader = node("m17_state_source"), node("m17_state_reader")
    # Use only the production callbacks and observation. Constructing a full
    # driver would also advertise a Request publisher and create a Nav2 client.
    state = SimpleNamespace(run=1, robot=None, observed=0, motion=Motion(), assessment=Assessment(),
                            station_available=True, joint_stop=None)
    callbacks, latest, pubs = [], {}, {}

    def stamps():
        return dict(robot=state.observed, diagnostics=state.assessment.assessed_steady_ms,
                    motion=state.motion.issued_ms)

    def receiver(key, handle):
        def receive(msg):
            rx = clock()
            handle(state, msg)
            end = clock()
            seq = (msg.seq if key == "motion" else msg.sim_time_ns // (20*MS) if key == "diagnostics"
                   else msg.header.stamp.nanosec // (20*MS))
            latest[key] = seq
            callbacks.append(dict(source=key, seq=seq, received_ns=rx, end_ns=end, stamp_ms=stamps()[key]))
        return receive

    for key, kind, handler, depth in (("diagnostics", GuardAssessment, PatrolNav._assessment, 1),
                                       ("robot", RobotState, PatrolNav._robot, 1),
                                       ("motion", Motion, PatrolNav._decision, 10)):
        pubs[key] = source.create_publisher(kind, TOPICS[key], depth)
        reader.create_subscription(kind, TOPICS[key], receiver(key, handler), depth)

    def isolated():
        return (sorted(reader.get_node_names()) == sorted([reader.get_name(), source.get_name()])
                and all(reader.count_publishers(t) == 1 and pubs[k].get_subscription_count() == 1
                        for k, t in TOPICS.items())
                and not any(reader.count_publishers(t) for t in ("/sim/m5/request", "/cmd_vel")))

    deadline = clock() + 4_000*MS
    while not isolated():
        require(clock() < deadline, "expected only two isolated nodes and three state streams")
        rclpy.spin_once(reader, timeout_sec=.01)

    def publish(seq):
        generated = clock()
        stamp = generated // MS
        diag = GuardAssessment(version=1, assessed_steady_ms=stamp, auto_eligible=True,
                               teleop_eligible=True, stop_confirmed=True, reason="READY")
        robot = RobotState(ready_to_walk=True, battery_ratio=.8)
        robot.run_target.value = RunTarget.SIM
        robot.pose_validity.value = robot.twist_validity.value = robot.battery_validity.value = Validity.VALID
        robot.header.frame_id = "pair360_map"
        robot.pose.orientation.w = 1.
        # Synthetic simulation time identifies the packet. All age tests use monotonic time.
        diag.sim_time_ns = robot.header.stamp.nanosec = seq * 20*MS
        motion = Motion(run_id=state.run, seq=seq, issued_ms=stamp, expires_ms=stamp, mode=Motion.NONE,
                        active=False, reason="IDLE")
        tx = dict(seq=seq, generated_ns=generated)
        for key, msg in (("diagnostics", diag), ("robot", robot), ("motion", motion)):
            tx[key] = clock()
            pubs[key].publish(msg)
        return tx

    def observe(**fields):
        # Take an unambiguous sample even if the first read straddled a millisecond.
        for _ in range(5):
            at = clock()
            obs = PatrolNav.observation(state)
            if at//MS == clock()//MS:
                break
        else:
            raise RuntimeError("could not bracket observation timestamp")
        row = dict(at_ns=at, callbacks=callbacks.copy(), ages_ms={s: at//MS-v for s, v in stamps().items()},
                   safe=obs.safe, stopped=obs.stopped, fault=obs.fault,
                   inactive_zero=not state.motion.active and obs.control == "NONE" and not any(obs.command)
                   and not obs.speed and not obs.angular_speed, **fields)
        callbacks.clear()
        return row

    def drain(seq):
        deadline = clock() + 2_000*MS
        while not all(latest.get(s) == seq for s in TOPICS):
            require(clock() < deadline, "final sample not received")
            rclpy.spin_once(reader, timeout_sec=.002)

    def poll():
        rclpy.spin_once(reader, timeout_sec=0.)

    report = dict(domain=int(os.environ["ROS_DOMAIN_ID"]), discovery=os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"],
                  topics=TOPICS, profile=PROFILE, hardware_approved=False)
    seq = 0
    for mode in ("m16", "m17"):
        seq += 1
        tx = publish(seq)
        drain(seq)
        trial = report[mode] = dict(warmup=observe(tx=tx), ticks=[])
        for _ in range(TICKS):
            seq += 1
            tx = publish(seq)
            # Simulate a busy controller by withholding all spins for the full
            # window. No CPU stress or artificial packet delay is required.
            time.sleep(max(0, tx["generated_ns"] + 20*MS - clock()) / 1e9)
            if mode == "m16":
                start = clock()
                poll()
                service = dict(prior=0, polls=1, start_ns=start, end_ns=clock())
            else:
                service = top_up(poll, 0)
            trial["ticks"].append(observe(tx=tx, service=service))
        drain(seq)
        trial["drained"] = observe()
        require(isolated(), "foreign node or publisher appeared")
    time.sleep(.13)
    poll()
    report["m17"]["silent"] = observe()
    require(isolated(), "unexpected graph during silence")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verify", type=Path)
    args = parser.parse_args()
    if args.verify:
        report = json.loads(args.verify.read_text())
        summary = verify(report)
        require(report["passed"] is True and report["summary"] == summary, "recorded verdict differs")
        print(json.dumps(summary, indent=2, allow_nan=False))
        return 0
    with ExitStack() as stack:
        report = run(stack)
    try:
        report["summary"] = verify(report)
        report["passed"] = True
    except ValueError as exc:
        report.update(passed=False, error=str(exc))
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(not report["passed"])


if __name__ == "__main__":
    raise SystemExit(main())
