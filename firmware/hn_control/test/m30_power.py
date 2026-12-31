# SPDX-License-Identifier: Apache-2.0
"""Power-loss controls for M30 SIM. Contact opening and local inhibit have independent clocks."""
from dataclasses import asdict

import numpy as np

from hn_policy.session import NOMINAL
from m6_sim import power
from m23_audit import metrics
from m23_loop import bridge
from m23_motor import FOC, UNKNOWN
from m23_wire_audit import audit
from m23_world import PERIOD, START, require
from m231_stop import Scenario, observer_input
from m271_support import Catch, audit_catch
from m28_watchdog import walking


def check_power(trace, trip, off):
    """A sample records the motor torque during the interval ending at its stamp."""
    times, mode, tau = trace["us"], trace["mode"], trace["tau"]
    require(times.ndim == 1 and times.dtype.kind in "iu" and (times[1:] > times[:-1]).all()
            and trip in times and off in times and off >= trip, "missing power boundary")
    require(mode.shape == tau.shape == (len(times), 12) and np.isfinite(tau).all(), "incomplete drive state")
    deliveries = trace["deliveries"]
    require(len(deliveries) and (deliveries["us"] < trip).all(), "motor traffic after trip")
    if off > trip:
        pending = (times > trip) & (times <= off)
        require((mode[pending] == FOC).all() and np.any(tau[pending]),
                "contactor opening delay lost")
    disabled = times > off
    require(disabled.any() and not tau[disabled].any() and (mode[disabled] == UNKNOWN).all(),
            "drive output after rail loss")


def trial(root, binary, board, kg, phase, fault):
    require(fault in ("rail", "rail_catch", "estop", "estop_catch"), "unknown power event")
    catch = Catch() if fault.endswith("_catch") else None
    rows, log = [], None
    with bridge(binary, board, rows) as call:
        drive, ready = walking(root, call, kg, phase, catch)
        world, event = drive.world, drive.now
        # Match the M29 interruption. The previous full group is still the
        # last confirmed sequence when these four new targets reach the hips.
        drive.begin_round(40, 1.)
        tx = call("send", event)["tx"]
        require(set(map(int, tx)) == {0, 3, 6, 9}, "incomplete hip transfer")
        world.advance(event+43)
        for key, frame in tx.items():
            world.exchange(int(key), frame)
        trip, end = event+60, event+5000000
        world.advance(trip)
        stopped = call("interlock", trip)
        require(stopped["ok"] and stopped["stop"] == 2 and stopped["sent"] == 0x249
                and not stopped["answered"] and stopped["accepted"] == drive.seq
                and stopped["confirmed"] == drive.seq-1, "incomplete interlock")
        drive.session.revoke()
        off = trip
        if fault.startswith("estop"):
            # NC2 has already inhibited the MCU. The independent NC1 model
            # supplies a contact opening time, without an MCU command.
            log = power.audit(power.trace(power.TestLoad()))
            require(log["verdict"] == "SIM_CUTOFF_CONFIRMED" and log["independent"],
                    "independent power cutoff missing")
            off += 1000*log["observed"]["open_ms"]
        require(not call("send", trip)["tx"], "motion after interlock")
        world.disconnect_power(off)
        if catch:
            world.trip(off)
        require(not call("brake", trip+250)["tx"], "brake after interlock")
        if log:
            release = trip + 1000*log["observed"]["release_ms"]
            world.advance(release)
            require(call("release", release)["ok"] and not call("send", release)["tx"]
                    and not call("brake", release)["tx"], "unexpected recovery on NC2 release")
        world.advance(end)
        report = call("report", end)
        require(report["ok"] and report["faults"] and not report["valid"] and report["stop"] == 2
                and not report["brake_sent"] and not drive.session.bound, "recovered authority or feedback")
        wire = audit(rows, board, fault)
        require(wire["completed"] == (event-START)//PERIOD and wire["go_active"] == 12*wire["completed"]+4
                and not wire["go_brake"], "incorrect power fault dispatch count")
        retry = call("begin", end, drive.seq+1, end, end+40000, *NOMINAL)
        require(not retry["ok"] and not retry["if12"] and retry["stop"] == 2, "restart after power fault")
        rejected = rows.pop()
        trace = world.trace()
        check_power(trace, trip, off)
        passive = audit_catch(trace, off, catch) if catch else None
        stats = metrics(trace, event, world.targets)
        observer = call("assess", end, observer_input(trace, event, dict(us=trip), Scenario()))
        rows.pop()
        require(observer["ok"] and observer["fault_latched"] and
                not any(observer[k] for k in ("early", "old", "eligible", "automatic", "repeat", "rebound"))
                and observer["state"] == ("SUPPORTED" if catch else "UNSAFE")
                and stats["supported_stop"] == bool(catch) and stats["trunk_contact"] != bool(catch)
                and (not catch or observer["samples"] == 4001), "power fault physical outcome")
    return dict(fault=fault, ready_us=ready, event_us=event, tripped_us=trip, stopped=stopped,
                power_off_us=off, power=log, catch=passive, hypothetical_catch=asdict(catch) if catch else None,
                wire=wire, metrics=stats, observer=observer, retry=rejected, payload_kg=kg, phase_ms=phase*20), rows, trace
