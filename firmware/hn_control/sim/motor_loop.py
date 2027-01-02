#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Deterministic SIM, one policy, one host and four virtual half-duplex buses."""
from contextlib import contextmanager
import json
import math
import subprocess

import numpy as np

from hn_policy.catalog import load_actor
from hn_policy.session import KD, KP, NOMINAL, SLOTS, Permit, Refused, Session
from robot_world import BOARD_LOAD, PERIOD, START, World, require

CASES = ("nominal", "payload", "delay", "late", "loss", "disconnect", "crc", "stall", "cut", "raw4999")
FAULT_TICK = 175
STOP_TICK = 230
END_TICK = STOP_TICK + 250
ALL = 0xfff


class TestPolicy:
    """SIM-only diagonal step fixture or unmodified 4999 after the initial stance."""
    hardware_revision, kp, kd, joints = "v1", KP, KD, SLOTS

    def __init__(self, actor):
        self.actor = actor

    def reset(self):
        self.filtered = np.zeros(12)
        self.started = self.ending = None
        self.count = 0
        if self.actor:
            self.actor.reset()

    def act(self, state):
        tick = self.count
        self.count += 1
        if tick == 0:
            # No measured telemetry yet. Only a fixed initial stance may be requested.
            require(not np.any(state["command"]) and set(state) == {"command"}, "unsafe bootstrap")
            return np.array(NOMINAL)
        if self.actor:
            raw = self.actor.act(state)
            self.last_raw = raw[[self.actor.joints.index(n) for n in SLOTS]]
            return self.last_raw
        if state["command"][0] > 0:
            if self.started is None:
                self.started = tick
        elif self.started is not None and self.ending is None:
            self.ending = tick
        target = np.array(NOMINAL)
        if self.started is not None:
            phase = (tick - self.started) / 50.
            ramp = min(1., phase / .4)
            if self.ending is not None:
                ramp = min(ramp, max(0., 1. - (tick - self.ending) / 20.))
            amp = .5 * (1 - math.cos(math.pi * ramp))
            wave = amp * np.array([1., -1., -1., 1.]) * math.cos(6 * math.pi * phase)
            target[1::3] += .07 * amp + .12 * wave
            target[2::3] += .30 * wave
        self.filtered = .5 * self.filtered + .5 * np.asarray(state["dq"])
        rate = np.where(np.abs(self.filtered) > .055, self.filtered, 0.)
        return target - .02 * np.clip(rate, -1., 1.)


@contextmanager
def bridge(binary, board, rows):
    """One local SIM controller, no ROS or device endpoint."""
    with subprocess.Popen([str(binary), board], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          text=True, bufsize=1) as child:
        def call(op, us, *args):
            print(op, us, *args, file=child.stdin, flush=True)
            result = json.loads(child.stdout.readline())
            require("error" not in result, f"bad bridge request: {op}")
            rows.append(dict(op=op, us=us, args=list(args), **result))
            return result

        # Bind the expected identity at process creation, never from a reply.
        call.board = board
        try:
            yield call
        finally:
            child.stdin.close()
            require(child.wait(timeout=5) == 0, "firmware bridge exited abnormally")


def exchange(world, call, us, *, fault="", brake=False, latency=100, local=False):
    """Dispatch independently on four legs. All tx are complete at +43 us."""
    require(not (brake and local), "conflicting transmission owners")
    for axis in range(3):
        sent = call("support" if local else "brake" if brake else "send", us)
        if local and not sent["local_active"]:
            require(not sent["tx"], "local transmission after inhibit")
            return us, sent
        tx = sent["tx"]
        require(sent["ok"] and set(map(int, tx)) == set(range(axis, 12, 3)), "bus dispatch")
        world.advance(us + 43)
        replies = {}
        for key, frame in tx.items():
            slot = int(key)
            if slot == 11 and fault == "disconnect":
                continue  # Packet never reaches the motor, including the separate brake sweep.
            reply = world.exchange(slot, frame)
            if slot != 11 or fault != "loss":
                replies[slot] = reply
        for slot, reply in replies.items():
            stamp = us + latency
            if slot == 11 and fault == "late":
                stamp = us + 250
            if slot == 11 and fault == "crc":
                damaged = bytearray.fromhex(reply)
                damaged[8] ^= 1
                reply = damaged.hex()
            result = call("reply", stamp, slot, reply)
            if not result["ok"]:
                if local:
                    return stamp, result
                if (not brake and result["stop"] == 12 and result["detail"] == 7
                        and result["failed_slot"] == slot):
                    return stamp, result  # CRC-correct but implausible motor feedback.
                require(slot == 11 and fault in ("crc", "late"), "unexpected GO rejection")
                return stamp, result
        if len(replies) != 4:
            return us + 250, call("tick", us + 250)
        us += latency + 10
    return us - 10, result


def brake_sweep(world, call, us):
    """Service all eligible buses after local support aborts, even with bad replies."""
    due = {i: us for i in range(0, 12, 3)}
    while due:
        us = min(due.values())
        expected = {i for i, when in due.items() if when == us}
        sent = call("brake", us)
        tx = sent["tx"]
        if not tx:
            require(call("evidence", us)["inhibited"], "missing brake dispatch")
            return us
        require(sent["ok"] and set(map(int, tx)) == expected, "brake dispatch")
        world.advance(us + 43)
        replies = {int(k): world.exchange(int(k), frame) for k, frame in tx.items()}
        for i, reply in replies.items():
            result = call("reply", us + 100, i, reply)
            bit = 1 << i
            if result.get("brake_cancelled", 0) & bit:
                require(call("evidence", us + 100)["inhibited"], "brake cancelled without inhibit")
                return us + 100
            valid = bool(result["brake_answered"] & bit)
            failed = bool(result["brake_failed"] & bit)
            require(valid != failed and result["ok"] is valid, "unaccounted brake reply")
            del due[i]
            if i % 3 != 2:
                # A rejected frame drains only its own half-duplex port.
                due[i + 1] = us + 100 + (250 if failed else 10)
    return us + 100


def emergency(world, call, us, reason, result, disconnected):
    require(result["stop"] and not call("send", us)["tx"], "FOC after stop")
    _, braking = exchange(world, call, us + 250, brake=True, fault="disconnect" if disconnected else "")
    stopped = call("report", us + 2000)
    require(not stopped["valid"] and stopped["stop"] == result["stop"] and
            braking["brake_sent"] == ALL and braking["brake_answered"] == (ALL ^ (2048 if disconnected else 0))
            and braking["brake_failed"] == (2048 if disconnected else 0), "brake evidence")
    return dict(reason=reason, us=us, stop=stopped["stop"], detail=stopped["detail"],
                confirmed=stopped["confirmed"], accepted=stopped["accepted"], failed_slot=stopped["failed_slot"],
                sent=stopped["sent"], answered=stopped["answered"], brake_answered=stopped["brake_answered"])


def episode(binary, root, board, case, *, stop_test=None):
    raw = case == "raw4999"
    actor = load_actor(root, root / "actor-4999.npz") if raw else None
    world = (stop_test.world(root) if stop_test else
             World(root, BOARD_LOAD if case == "payload" else 0., lidar=raw))
    policy = TestPolicy(actor)
    rows, grants = [], []
    now = START - 2000
    session = Session(1, clock=lambda: now // 1000)
    # Test supervisor authorizes the initial, stationary fixture in memory only.
    session.install(policy, 1, stopped=True, assessed_ms=now // 1000)
    halt = None
    with bridge(binary, board, rows) as call:
        require(call("boot", now)["ok"], "controller boot")
        report = call("report", now)
        require(report["ok"] and not report["valid"], "invalid boot state")
        for k in range(END_TICK):
            now = START + k * PERIOD
            world.advance(now)
            injected = stop_test.action(k, session) if stop_test else (case if k == FAULT_TICK else "")
            if injected in ("rail", "estop"):
                halt = stop_test.power_off(world, call, now)
                break
            if injected in ("cut", "stall"):
                if injected == "stall":
                    now = deadline_ms * 1000
                    result = call("tick", now)
                else:
                    result = call("cut", now)
                halt = emergency(world, call, now, injected, result, False)
                break
            # Positive vx enables the fixed test gait. It is not a speed servo.
            command = (.5 if k else 0.) if raw else (.15 if 100 <= k < STOP_TICK else 0.)
            if stop_test:
                command = stop_test.command(k, command)
            grant = Permit(1, 1, k + 1, now // 1000, now // 1000 + 40,
                           stop_test.mode if stop_test else 1, (command, 0., 0.))
            if k:
                require(report["valid"] and report["confirmed"] == k, "incomplete decision input")
                state = (world.sensors(actor, report) if raw else
                         {"dq": np.asarray(report["dq"], dtype=np.float64)})
                observed_ms = report["sample_ms"]
                if injected == "stale":
                    observed_ms = grants[-1]["observed_ms"]
            else:
                state, observed_ms = {}, now // 1000
            try:
                proposal = session.infer(grant, observed_ms=observed_ms, state=state)
            except Refused as exc:
                if injected == "stale" and str(exc) == "HOLD_OBSERVATION":
                    require(not session.bound, "stale hold did not revoke policy")
                    halt = emergency(world, call, now, injected, call("cut", now), False)
                    halt.update(refusal=str(exc), stale_ms=observed_ms)
                    break
                require(raw and str(exc) == "TARGET_LIMIT", f"unexpected policy rejection: {exc}")
                halt = emergency(world, call, now, str(exc), call("cut", now), False)
                halt["rejected_raw_rad"] = policy.last_raw.tolist()
                break
            tx_us = now + (12000 if injected == "delay" else 0)
            grants.append(dict(seq=grant.seq, command=command, issued_ms=grant.issued_ms,
                               observed_ms=observed_ms, sampled_ms=proposal.sampled_ms,
                               expires_ms=grant.expires_ms, position=proposal.position))
            accepted = call("begin", tx_us, grant.seq, grant.issued_ms * 1000,
                            grant.expires_ms * 1000, *proposal.position)
            require(accepted["ok"] and accepted["accepted"] == k + 1 and
                    accepted["deadline_ms"] == grant.expires_ms - 2, f"bad admission {accepted}")
            deadline_ms = accepted["deadline_ms"]
            end, reply = exchange(world, call, tx_us, fault=injected, latency=200 if case == "delay" else 100)
            if reply["stop"]:
                require(injected in ("late", "loss", "disconnect", "crc"), "unexpected firmware fault")
                halt = emergency(world, call, end, injected, reply, injected == "disconnect")
                break
            report = call("report", end)
            require(report["ok"] and report["valid"] and report["applied"] == k + 1, "host feedback")
        event = (stop_test.event if stop_test else
                 START + (STOP_TICK if not halt else k) * PERIOD)
        end = event + 5_000_000
        if halt:
            session.revoke()
            world.advance(end)
            call("tick", end)
            final = call("report", end)
            require(not final["valid"] and final["confirmed"] == halt["confirmed"] and
                    final["stop"] == halt["stop"] and not call("send", end)["tx"], "restarted after fault")
        else:
            world.advance(end)
            require(not call("tick", end)["stop"], "unexpected active hold expiry")
        if stop_test:
            stop_test.assess(call, rows, world, end, halt)
    metadata = dict(case=case, board=board, load=world.config, halt=halt, grants=grants,
                    stop_request_us=event,
                    end_us=end, scans=world.memory.scan_count if raw else 0,
                    actor=actor.provenance if raw else None,
                    hardware_approved=False, policy_approved=False, simulation_only=True)
    return metadata, rows, world.trace()
