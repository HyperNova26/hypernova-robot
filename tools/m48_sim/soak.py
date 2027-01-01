#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Continuous host → R7 → 12 simulated GO peers with synthetic, stationary sensor input.

Pacing measures the local harness against a 20 ms budget. Device timestamps, deadlines and
joint measurements stay simulated. No physical gait or target-board timing is certified.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import time

import numpy as np

if __package__:
    from . import device as rig
else:
    import device as rig

from hn_runtime.feedback import ROUND_US

require = rig.require


class Counter:
    """Count actual binary payloads. Exclude harness JSON, padding, CRC added by CAN hardware, etc."""
    def __init__(self, peer):
        self.peer = peer
        self.sizes = dict(if12_commands=0, if12_feedback=0, go_commands=0, go_replies=0)

    def call(self, operation, *args):
        reply = self.peer.call(operation, *args)
        if operation in ("begin", "report"):
            frames = reply["if12"]
            command = operation == "begin"
            require(len(frames) == (4 if command else 5) and all(len(x) == 128 for x in frames),
                    "IF-12 frame count or length")
            self.sizes["if12_commands" if command else "if12_feedback"] += sum(len(x) // 2 for x in frames)
        elif operation == "send":
            self.sizes["go_commands"] += sum(len(x) // 2 for x in reply["tx"].values())
        elif operation == "reply":
            self.sizes["go_replies"] += len(args[-1]) // 2
        return reply


def read_process(pid):
    root = Path(f"/proc/{pid}")
    status = (root/"stat").read_text().rsplit(")", 1)[1].split()
    # The descriptor used to enumerate our own fd directory is closed by listdir.
    fds = sum((root / "fd" / name).is_symlink() for name in os.listdir(root / "fd"))
    return dict(cpu_s=(int(status[11])+int(status[12]))/os.sysconf("SC_CLK_TCK"),
                rss_bytes=int(status[21])*os.sysconf("SC_PAGE_SIZE"), fds=fds)


def snapshot(child):
    return dict(host=read_process(os.getpid()), mcu=read_process(child.pid))


def distribution(values):
    if not values:
        return None
    return dict(zip(("min", "p50", "p95", "p99", "max"),
                    (np.percentile(values, [0, 50, 95, 99, 100])/1e6).tolist()))


def metrics(previous, current, elapsed):
    return {name: dict(cpu_cores=(row["cpu_s"]-previous[name]["cpu_s"])/elapsed,
                       rss_bytes=row["rss_bytes"], fds=row["fds"]) for name, row in current.items()}


def verify(bridge, seconds, paced, emit):
    require(type(seconds) is int and 1 <= seconds <= 86400 and type(paced) is bool, "duration")
    digest = hashlib.sha256(bridge.read_bytes()).hexdigest()
    rounds = seconds * (1000000//ROUND_US)
    period = ROUND_US*1000
    ids = (100, 200, 1)
    session = rig.session(ids)
    source = rig.ObservationSource(rig.Sensors(), start_us=rig.START)
    host = rig.Supervisor(source, lambda _: rig.Actor(), session=session)
    motors = rig.Motors()
    with rig.process(bridge, "R7", "--restart", *ids) as peer:
        boot = peer.call("boot", rig.START-1000)
        require(boot["ok"] and not boot["armed"], "auto arm")
        require(peer.call("arm", rig.START-500, *ids)["ok"], "local SIM approval")
        report = peer.call("report", rig.START-500)
        wire = Counter(peer)
        previous = initial = snapshot(peer.child)
        previous_ns = None
        elapsed_ns = []
        intervals_ns = []
        misses = total_missed = 0
        initial_ns = window_ns = next_ns = time.monotonic_ns()
        windows = []
        for seq in range(1, rounds+1):
            if paced:
                wait = next_ns - time.monotonic_ns()
                if wait > 0:
                    time.sleep(wait/1e9)
            start_ns = time.monotonic_ns()
            if previous_ns is not None:
                intervals_ns.append(start_ns-previous_ns)
            previous_ns = start_ns
            moving = seq > 3 and seq <= rounds-10
            now = rig.START + ROUND_US*(seq-1)
            request = dict(seq=seq, ids=ids, move=moving, permit=None if moving else ids,
                           hold=seq == rounds-9, if12=report["if12"])
            proposal = rig.drive_cycle(host, session, request)
            require(not proposal["reason"] and proposal["walking"] == moving and len(proposal["effects"]) == 1,
                    f"unexpected host proposal in round {seq}: {proposal}")
            effect, = proposal["effects"]
            ttl, target = effect["ttl"], effect["q"]
            sent = wire.call("begin", now, seq, now, now+ttl*1000, *target)
            require(sent["ok"] and sent["accepted"] == seq, f"IF-12 rejection at {seq}")
            report = rig.exchange(wire, motors, now)
            require(report["confirmed"] == seq and report["armed"] and report["stop"] == 0
                    and np.allclose(motors.target, target, atol=.0006), f"motor confirmation at {seq}")
            end_ns = time.monotonic_ns()
            elapsed_ns.append(end_ns-start_ns)
            late = end_ns >= (next_ns if paced else start_ns) + period
            misses += int(late)
            # A delayed wall sample cannot issue a burst to catch up.
            next_ns = (end_ns+period if late else next_ns+period)
            if seq % 1500 == 0 or seq == rounds:
                current = snapshot(peer.child)
                dt = (end_ns-window_ns)/1e9
                window = dict(end_round=seq, count=len(elapsed_ns), wall_s=dt, missed_budgets=misses,
                              work_ms=distribution(elapsed_ns), interval_ms=distribution(intervals_ns),
                              processes=metrics(previous, current, dt))
                emit(window)
                windows.append(window)
                total_missed += misses
                misses = 0
                elapsed_ns.clear()
                intervals_ns.clear()
                previous, window_ns = current, end_ns
        require(np.allclose(target, rig.NOMINAL), "hold did not return to nominal")
        require(wire.sizes == {k: v*rounds for k, v in dict(if12_commands=4*64, if12_feedback=5*64,
                go_commands=12*17, go_replies=12*16).items()}, "wire byte counts")
        # Drop the next command, then replay the final accepted command beyond its original validity.
        deadline = sent["deadline_ms"]*1000
        require(peer.call("tick", deadline-1)["armed"], "early expiry")
        timeout = peer.call("tick", deadline)
        require(timeout["stop"] and not timeout["armed"], "live grant after timeout")
        replay = peer.call("inject", deadline, *sent["if12"])
        require(not replay["ok"] and not replay["armed"] and replay["accepted"] == rounds, "expired replay")
        require(not peer.call("send", deadline+ROUND_US)["tx"], "unexpected UART motion")
        evidence = peer.call("evidence", deadline+ROUND_US)
        require(evidence["ok"] and not evidence["restart_allowed"] and not evidence["armed"], "unapproved restart")
        require(hashlib.sha256(bridge.read_bytes()).hexdigest() == digest, "bridge changed during measurement")
        wall_s = (end_ns-initial_ns)/1e9
        return dict(simulation_only=True, hardware_approved=False, restart_allowed=False, checks_passed=True,
                    policy_approved=False, simulation_s=seconds, wall_s=wall_s, period_us=ROUND_US, paced=paced,
                    rounds=rounds, walking_rounds=rounds-13, confirmed_axes=12*rounds, payload_bytes=wire.sizes,
                    stale_accepted=0, unapproved_tx=0, expired=True, missed_budgets=total_missed,
                    within_wall_budget=not total_missed, max_work_ms=max(w["work_ms"]["max"] for w in windows),
                    initial=initial, final=current, process_average=metrics(initial, current, wall_s),
                    bridge_sha256=digest, windows=windows)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--bridge", type=Path, required=True)
    cli.add_argument("--seconds", type=int, default=3600, help="duration on the IF-12 SIM clock")
    cli.add_argument("--paced", action="store_true", help="pace continuous rounds against the local 20 ms period")
    cli.add_argument("--out", type=Path, required=True)
    args = cli.parse_args()
    if args.out.exists() or not args.out.parent.is_dir():
        cli.error("provide a new output file in an existing directory")
    report = verify(args.bridge.resolve(), args.seconds, args.paced,
                    lambda w: print(json.dumps(w, allow_nan=False), flush=True))
    with args.out.open("x") as output:
        json.dump(report, output, indent=2, allow_nan=False)
        output.write("\n")


if __name__ == "__main__":
    main()
