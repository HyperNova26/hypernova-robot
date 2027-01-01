#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Independent cold restarts of the host Supervisor and R7 SIM. No ROS, HAL or network."""
import argparse
from contextlib import ExitStack, contextmanager
import json
from pathlib import Path
import select
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / p) for p in ("runtime", "policies", "ros_pkgs/hn_patrol", "firmware/hn_control/test")]

import numpy as np

from hn_policy.session import KD, KP, NOMINAL, SLOTS
from hn_runtime.feedback import FeedbackSession, ROUND_US, decode_feedback
from hn_runtime.observation import ObservationSource, SCAN_US, SensorSample
from hn_runtime.supervisor import ControlWindow, Posture, PosturePermit, Supervisor
from m23_motor import Motors


START = 1_000_000
MOVE = (.5, 0., 0.)
ZERO = (0., 0., 0.)


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def session(ids):
    return FeedbackSession(0x82, 0x52370001, *ids)


class Sensors:
    """Synthetic stationary IMU and terrain. Joint observations come from IF-12."""
    def reset(self):
        self.first = None

    def read(self, now):
        if self.first is None:
            self.first = now
        elapsed = now - self.first
        due = elapsed // SCAN_US != (elapsed - ROUND_US) // SCAN_US
        return SensorSample(now, np.eye(3), np.zeros(3), np.zeros(3), .3, np.zeros(187), int(due))


class Actor:
    """Distinct from the bootstrap stance. This is a routing test, not gait evaluation."""
    joints, hardware_revision, kp, kd = SLOTS, "v1", KP, KD

    def reset(self):
        pass

    def act(self, state):
        require(tuple(state["command"]) == MOVE, "wrong policy input")
        q = np.array(NOMINAL)
        q[1::3] += .02
        return q


def drive_cycle(host, local, request):
    """Exercise one Supervisor window, in process or across a restartable pipe."""
    seq = request["seq"]
    now_us = START + ROUND_US * (seq - 1)
    now = now_us // 1000
    moving = request["move"]
    command = MOVE if moving else ZERO
    sample = dict(run_id=7, generation=1, seq=seq, mode=1, retired=False,
                  issued_ms=now-4, expires_ms=now+70, received_ms=now-2,
                  twist=list(command), velocity=list(command))
    window = ControlWindow(start_ns=now_us*1000, run_id=7, generation=1, intent_generation=1,
                           connected=True, canceling=False, deadline_ms=now+250, manual=0,
                           manual_until_ms=0, limit_ms=now+70, source_ms=(now-5,)*3,
                           lease=(now, now-4, now+70), authorized=command, session=session(request["ids"]))
    posture = None
    if request.get("permit"):
        kind = Posture.SIM_BOOTSTRAP if seq == 1 else Posture.HOLD
        posture = PosturePermit(seq, kind, session(request["permit"]))
    effects = []
    reason = None
    try:
        feedback = None
        if seq > 1:
            frames = [bytes.fromhex(f) for f in request["if12"]]
            feedback = decode_feedback(frames, seq, now_us, session=local)
        if request.get("hold"):
            host.request_hold()
        host.cycle(window, feedback, seq=seq, receiver=sample if seq > 1 else None,
                   command=command, scale=1., stopped=not moving, quiet=401, inhibited=False,
                   posture=posture, finished=lambda: (now+1)*1_000_000,
                   commit=lambda grant, send: send((now+3)*1_000_000, seq, grant["expires_ms"], command),
                   dispatch=lambda ttl, q: effects.append(dict(ttl=ttl, q=q)))
    except ValueError as error:
        reason = str(error)
    return dict(reason=reason, effects=effects, walking=host.walked)


def worker(ids):
    local = session(ids)
    host = Supervisor(ObservationSource(Sensors(), start_us=START), lambda _: Actor(), session=local)
    for line in sys.stdin:
        request = json.loads(line)
        print(json.dumps(drive_cycle(host, local, request)), flush=True)


class Peer:
    def __init__(self, child):
        self.child = child

    def call(self, *args):
        print(*args, file=self.child.stdin, flush=True)
        require(select.select([self.child.stdout], [], [], 10)[0], "SIM process timeout")
        line = self.child.stdout.readline()
        require(line, f"{self.child.args[0]} stopped unexpectedly")
        reply = json.loads(line)
        require("error" not in reply, f"invalid SIM request {args[0]}")
        return reply

    def crash(self):
        require(self.child.poll() is None, "SIM process not running")
        self.child.kill()
        require(self.child.wait(timeout=5) < 0, "expected abrupt termination")


@contextmanager
def process(*args):
    with subprocess.Popen(list(map(str, args)), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          text=True, bufsize=1) as child:
        try:
            yield Peer(child)
        finally:
            if child.poll() is None:
                child.stdin.close()
                try:
                    require(child.wait(timeout=5) == 0, "SIM process failed")
                except subprocess.TimeoutExpired:
                    child.kill()
                    raise


def exchange(mcu, motors, now):
    """Complete all four virtual buses using the M23 GO codec and nominal measurements."""
    for axis in range(3):
        tx = mcu.call("send", now)["tx"]
        require(set(map(int, tx)) == set(range(axis, 12, 3)), "incomplete four-leg command")
        for slot, payload in tx.items():
            motors.accept(int(slot), bytes.fromhex(payload), now)
        for slot in map(int, tx):
            reply = motors.feedback(slot, NOMINAL[slot], 0., 0., now+100)
            require(mcu.call("reply", now+100, slot, reply.hex())["ok"], "GO reply rejected")
        now += 110
    report = mcu.call("report", now)
    require(report["valid"] and report["answered"] == 0xfff, f"missing IF-12 feedback {report}")
    return report


def scenario(bridge, failed, hold, index):
    ids = (100+index, 200+index, 1)
    fresh = (ids[0]+10, ids[1], 2) if failed == "host" else (ids[0], ids[1]+10, 2)
    with ExitStack() as stack:
        def start_host(identity):
            return stack.enter_context(process(sys.executable, "-B", __file__, "--worker", *identity))

        def start_board(identity, now):
            board = stack.enter_context(process(bridge, "R7", "--restart", *identity))
            boot = board.call("boot", now)
            require(boot["ok"] and not boot["armed"], "MCU armed at boot")
            return board

        host, mcu = start_host(ids), start_board(ids, START-1000)
        require(mcu.call("arm", START-500, *ids)["ok"], "initial local approval rejected")
        report = mcu.call("report", START-500)
        motors = Motors()
        require(report["ok"] and not report["valid"], "unexpected boot feedback")
        # Bootstrap, install at simulated rest, walk, optionally finish ten hold ticks.
        rounds = 14 if hold else 4
        for seq in range(1, rounds+1):
            now = START + ROUND_US*(seq-1)
            moving = seq == 4
            request = dict(seq=seq, ids=ids, move=moving, permit=None if moving else ids,
                           hold=seq == 5, if12=report["if12"])
            response = host.call(json.dumps(request))
            require(not response["reason"] and len(response["effects"]) == 1 and response["walking"] == moving,
                    f"host round {seq}: {response}")
            target = response["effects"][0]
            if moving:
                require(not np.allclose(target["q"], NOMINAL), "actor did not change the stance")
            if hold and seq == rounds:
                require(np.allclose(target["q"], NOMINAL), "hold had not returned to nominal")
            issued = mcu.call("begin", now, seq, now, now+target["ttl"]*1000, *target["q"])
            require(issued["ok"] and issued["accepted"] == seq, f"IF-12 round {seq}: {issued}")
            report = exchange(mcu, motors, now)
            require(np.allclose(motors.target, target["q"], atol=.0006), "unexpected GO setpoint")
            require(report["confirmed"] == seq, "round not confirmed")
        deadline = issued["deadline_ms"] * 1000
        now += 1000
        require(now+1000 < deadline, "replay would be expired")
        stale = unapproved = 0
        refusals = []

        def reject(request, reason):
            nonlocal unapproved, stale
            result = host.call(json.dumps(request))
            unapproved += len(result["effects"])
            stale += int(result["reason"] is None)
            require(result["reason"] == reason, f"wrong host rejection: {result}")
            refusals.append(reason)

        def no_tx(at):
            nonlocal unapproved
            result = mcu.call("send", at)
            unapproved += len(result["tx"])
            require(not result["ok"] and not result["tx"], "unexpected UART motion")

        if failed == "host":
            host.crash()
            host = start_host(fresh)
            # A delayed bootstrap permit is still wrong at an identical time and sequence.
            reject(dict(seq=1, ids=fresh, move=False, permit=ids), "POSTURE_DENIED")
            reject(request, "IF-12 session, mode or sequence")
            no_tx(now)
            # No synthetic host CUT. The surviving board must expire the last grant itself.
            require(mcu.call("tick", deadline-1)["armed"], "premature loss of the live grant")
            timeout = mcu.call("tick", deadline)
            require(timeout["stop"] and not timeout["armed"], "host loss did not retire the MCU")
            no_tx(deadline)
            replay = mcu.call("inject", deadline, *issued["if12"])
            stale += int(replay["ok"])
            require(replay["accepted"] == rounds and not replay["armed"], "retired MCU accepted replay")
            firmware_refusals = ["expired"]
            no_tx(deadline+ROUND_US)
        else:
            mcu.crash()
            mcu = start_board(fresh, now)
            # The surviving worker still has a valid last report. A new device window
            # must retire it, including any subsequent delayed old-session request.
            next_request = dict(seq=rounds+1, ids=fresh, move=not hold, if12=report["if12"],
                                permit=fresh if hold else None)
            reject(next_request, "DEVICE_SESSION")
            reject(request, "INHIBITED")
            now += 1000
            for old in (ids, (*ids[:2], fresh[2]), (*fresh[:2], ids[2])):
                wrong_arm = mcu.call("arm", now, *old)
                require(not wrong_arm["ok"] and not wrong_arm["armed"], "old local clear restored")
            blocked = mcu.call("inject", now, *issued["if12"])
            stale += int(blocked["ok"])
            require(not blocked["armed"] and not blocked["accepted"], "accepted before approval")
            no_tx(now)
            # Probe past the disarmed gate too. Replay the exact original bytes while
            # their TTL is live. This independent SIM-only clear must not rebind them.
            require(mcu.call("arm", now, *fresh)["ok"], "fresh SIM clear rejected")
            replay = mcu.call("inject", now, *issued["if12"])
            stale += int(replay["ok"])
            require(replay["session_rejected"] and not replay["armed"] and not replay["accepted"]
                    and not replay["confirmed"] and not replay["sent"], f"stale IF-12: {replay}")
            firmware_refusals = ["disarmed", "session"]
            no_tx(now)
            no_tx(deadline+ROUND_US)
        state = mcu.call("evidence", deadline+ROUND_US)
        require(state["ok"] and not state["restart_allowed"] and not state["armed"]
                and stale == unapproved == 0, "restart left motion authority")
        return dict(restarted=failed, phase="hold" if hold else "walk", confirmed_rounds=rounds,
                    approved_motor_commands=12*rounds, host_refusals=refusals,
                    firmware_refusals=firmware_refusals, final_stop=state["stop"],
                    stale_accepted=stale, unapproved_tx=unapproved, restart_allowed=state["restart_allowed"])


def verify(bridge: Path) -> dict:
    rows = [scenario(Path(bridge).resolve(), failed, hold, i)
            for i, (failed, hold) in enumerate((("host", False), ("host", True), ("mcu", False), ("mcu", True)))]
    return dict(simulation_only=True, hardware_approved=False, checks_passed=True,
                restart_allowed=any(r["restart_allowed"] for r in rows),
                stale_accepted=sum(r["stale_accepted"] for r in rows),
                unapproved_tx=sum(r["unapproved_tx"] for r in rows), restart_count=len(rows), scenarios=rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bridge", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--worker", nargs=3, type=int, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.worker:
        worker(args.worker)
    elif args.bridge:
        encoded = json.dumps(verify(args.bridge), indent=2) + "\n"
        if args.output:
            with args.output.open("x") as stream:
                stream.write(encoded)
        else:
            print(encoded, end="")
    else:
        parser.error("--bridge is required")
