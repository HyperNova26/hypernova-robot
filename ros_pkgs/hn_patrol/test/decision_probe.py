#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M19 Fast DDS. One stopped Motion stream, two isolated observation readers.

The robot and diagnostics are fresh stopped fixtures at each observation. Only
Motion is delivered over ROS. No command receiver or navigation client is made.
Run in a dedicated SIM domain. --verify FILE does not import ROS.
"""
import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import time
from types import SimpleNamespace

from fastdds_trial import MODES, RMW, check_environment


MS = 1_000_000
TOPIC = "/sim/m5/decision"
DEPTHS = {"history": 10, "latest": 1}
# Seven 50 Hz messages span the 120 ms freshness interval. Both subscribers
# receive the same burst, without executing any callbacks during publication.
BURST = tuple((1, seq) for seq in range(2, 9))
PLAN = dict(warmup=[(1, 1)], burst=BURST, drain=[], foreign=[(2, 9)], duplicate=[(1, 8)],
            older=[(1, 7)], silent=[], recovery=[(1, 9)])
clock = time.monotonic_ns


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def verify(report):
    domain = report["domain"]
    require(type(domain) is int and 1 <= domain <= 99 and report["mode"] in MODES and report["rmw"] == RMW
            and report["topic"] == TOPIC and report["depths"] == DEPTHS and report["isolated"] is True
            and report["hardware_approved"] is False and report["phases"].keys() == PLAN.keys(), "wrong SIM setup")
    env = check_environment(report["mode"], dict(report["environment"], ROS_DOMAIN_ID=str(domain)))
    require(report["environment"] == env, "unexpected DDS configuration")
    accepted, result = {}, {name: {} for name in DEPTHS}
    previous = 0
    for phase, expected in PLAN.items():
        stage = report["phases"][phase]
        tx, rows = stage["sent"], stage["readers"]
        require(len(tx) == len(expected) and rows.keys() == DEPTHS.keys(), "incomplete phase")
        for packet, (run, seq) in zip(tx, expected):
            sent = packet["sent_ns"]
            require(packet["inactive_zero"] is True and (packet["run"], packet["seq"]) == (run, seq)
                    and previous < sent and packet["issued_ms"] == sent//MS, "invalid publication")
            if phase == "burst" and seq > 2:
                require(sent-previous >= 20*MS, "compressed burst")
            previous = sent
        if phase == "burst":
            burst = tx
        if phase == "silent":
            require(rows["history"]["start_ns"]-previous >= 120*MS, "missing actual silence")
        for name in DEPTHS:
            row = rows[name]
            start, at, polls = row["start_ns"], row["at_ns"], row["polls"]
            callbacks = row["callbacks"]
            require(previous <= start <= at and type(polls) is int and polls >= max(len(callbacks), 1)
                    and (phase != "burst" or polls == 1), "wrong poll window")
            packets = tx
            if phase == "burst":
                packets = tx[:1] if name == "history" else tx[-1:]
            elif phase == "drain" and name == "history":
                packets = burst[1:]
            require(len(callbacks) == len(packets), "unexpected callback count")
            before = start
            for cb, packet in zip(callbacks, packets):
                require(cb["packet"] == packet and before <= cb["begin_ns"] <= cb["end_ns"] <= at,
                        "unmatched callback")
                before = cb["end_ns"]
                if packet["run"] == 1 and packet["seq"] > accepted.get(name, {}).get("seq", 0):
                    stamp = cb["received_ns"]
                    require(cb["begin_ns"] <= stamp <= before, "receipt outside callback")
                    accepted[name] = dict(seq=packet["seq"], issued_ms=packet["issued_ms"], received_ns=stamp)
                require(cb["received_ns"] == accepted[name]["received_ns"], "rejected message renewed receipt")
            current = accepted[name]
            require(row["accepted"] == current and row["inactive_zero"] is True, "reader changed stored decision")
            age = at//MS-current["issued_ms"]
            fresh = 0 <= age < 120
            require(all(start//MS <= row[key] <= at//MS and at//MS-row[key] < 120
                        for key in ("robot_ms", "diagnostics_ms")), "other state expired")
            require(row["safe"] is fresh and row["stopped"] is fresh
                    and row["fault"] == ("" if fresh else "STATE_STALE"), "wrong observation")
            if phase == "burst":
                require(fresh == (name == "latest"), "burst did not distinguish readers")
                result[name].update(first_seq=current["seq"], first_age_ms=age)
            elif phase == "silent":
                require(not fresh, "silent decision did not expire")
                result[name].update(silent_age_ms=age)
            elif phase in ("warmup", "drain", "recovery"):
                require(fresh, "reader did not catch up")
            if phase == "recovery":
                result[name].update(recovered_seq=current["seq"])
            previous = at
    return result


def run(stack):
    mode = next((k for k, v in MODES.items() if os.getenv("RMW_FASTRTPS_PUBLICATION_MODE") == v), None)
    require(mode is not None, "source tools/fastdds_sim.sh first")
    env = check_environment(mode, os.environ)
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.utilities import get_rmw_implementation_identifier
    from hn_interfaces.msg import RobotState, RunTarget, Validity
    from hn_sim_interfaces.msg import Motion
    from hn_patrol.assessment import Assessment
    from hn_patrol.ros_nav import DECISION_DEPTH, LATEST_DEPTH, PatrolNav

    rclpy.init(args=[])
    stack.callback(rclpy.try_shutdown)
    rmw = get_rmw_implementation_identifier()
    require(rmw == RMW, "expected Fast DDS")
    require((DECISION_DEPTH, LATEST_DEPTH) == (10, 1), "unexpected observation depths")

    def node(name):
        n = rclpy.create_node("m19_decision_"+name, enable_rosout=False, start_parameter_services=False)
        stack.callback(n.destroy_node)
        return n

    source = node("source")
    end = clock()+1000*MS
    while clock() < end:
        rclpy.spin_once(source, timeout_sec=.05)
        require(source.get_node_names() == [source.get_name()] and not source.count_publishers(TOPIC)
                and not source.count_subscribers(TOPIC), "expected an empty localhost domain")

    def inactive(msg):
        v = msg.twist
        return (not msg.active and msg.mode == Motion.NONE and msg.expires_ms == msg.issued_ms and
                not any((v.linear.x, v.linear.y, v.linear.z, v.angular.x, v.angular.y, v.angular.z)))

    def receive(reader):
        def callback(msg):
            begin = clock()
            PatrolNav._decision(reader, msg)
            packet = dict(run=msg.run_id, seq=msg.seq, issued_ms=msg.issued_ms, sent_ns=sent[(msg.run_id, msg.seq)],
                          inactive_zero=inactive(msg))
            reader.callbacks.append(dict(begin_ns=begin, end_ns=clock(), packet=packet,
                                         received_ns=reader.decision_received_ns))
        return callback

    readers, sent, depths = {}, {}, {}
    for name, depth in (("history", DECISION_DEPTH), ("latest", LATEST_DEPTH)):
        reader = readers[name] = SimpleNamespace(node=node(name), run=1, motion=Motion(), decision_received_ns=0,
                                                station_available=True, joint_stop=None, callbacks=[], executor=SingleThreadedExecutor())
        sub = reader.node.create_subscription(Motion, TOPIC, receive(reader), depth)
        depths[name] = sub.qos_profile.depth
        reader.executor.add_node(reader.node)
        stack.callback(reader.executor.shutdown)
    pub = source.create_publisher(Motion, TOPIC, DECISION_DEPTH)

    expected_nodes = sorted([source.get_name(), *(r.node.get_name() for r in readers.values())])

    def isolated():
        return (sorted(source.get_node_names()) == expected_nodes
                and source.count_publishers(TOPIC) == 1 and pub.get_subscription_count() == 2
                and all(r.node.count_publishers(TOPIC) == 1 for r in readers.values())
                and all(not source.count_publishers(t) for t in ("/cmd_vel", "/sim/m5/request")))

    deadline = clock()+4000*MS
    while not isolated():
        require(clock() < deadline, "unexpected graph or unmatched reader")
        time.sleep(.01)

    robot = RobotState(ready_to_walk=True, battery_ratio=.8)
    robot.run_target.value = RunTarget.SIM
    robot.pose_validity.value = robot.twist_validity.value = robot.battery_validity.value = Validity.VALID
    robot.header.frame_id = "pair360_map"
    robot.pose.orientation.w = 1.

    def observe(reader, phase, name):
        start, polls = clock(), 0
        count = len(BURST)-1 if phase == "drain" and name == "history" else 1
        single = phase in ("burst", "silent") or (phase == "drain" and name == "latest")
        while True:
            reader.executor.spin_once(timeout_sec=.01)
            polls += 1
            if single or len(reader.callbacks) >= count:
                break
            require(clock()-start < 1000*MS, "missing callback")
        # Keep both unrelated sources fresh even during complete Motion silence.
        PatrolNav._robot(reader, robot)
        stamp = clock()//MS
        reader.assessment = Assessment(1, stamp, True, True, False, "READY")
        for _ in range(5):
            at = clock()
            obs = PatrolNav.observation(reader)
            if at//MS == clock()//MS:
                break
        else:
            raise RuntimeError("ambiguous observation time")
        m = reader.motion
        result = dict(start_ns=start, at_ns=at, polls=polls, robot_ms=reader.observed, diagnostics_ms=stamp,
                      callbacks=reader.callbacks.copy(), inactive_zero=inactive(m) and not any(obs.command),
                      accepted=dict(seq=m.seq, issued_ms=m.issued_ms, received_ns=reader.decision_received_ns),
                      safe=obs.safe, stopped=obs.stopped, fault=obs.fault)
        reader.callbacks.clear()
        return result

    phases = {}
    for phase, packets in PLAN.items():
        require(isolated(), "unexpected node or publisher")
        tx = []
        for run, seq in packets:
            at = sent[(run, seq)] = clock()
            msg = Motion(run_id=run, seq=seq, issued_ms=at//MS, expires_ms=at//MS, mode=Motion.NONE,
                         active=False, reason="IDLE")
            tx.append(dict(run=run, seq=seq, issued_ms=msg.issued_ms, sent_ns=at, inactive_zero=inactive(msg)))
            pub.publish(msg)
            if phase == "burst":
                time.sleep(.02)
        if phase == "silent":
            time.sleep(.13)
        phases[phase] = dict(sent=tx, readers={k: observe(r, phase, k) for k, r in readers.items()})
    return dict(domain=int(os.environ["ROS_DOMAIN_ID"]), mode=mode, environment=env, topic=TOPIC, rmw=rmw,
                depths=depths, phases=phases, isolated=isolated(), hardware_approved=False)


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
        report.update(summary=verify(report), passed=True)
    except ValueError as exc:
        report.update(passed=False, error=str(exc))
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(not report["passed"])


if __name__ == "__main__":
    raise SystemExit(main())
