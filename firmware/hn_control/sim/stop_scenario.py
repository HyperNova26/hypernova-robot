# SPDX-License-Identifier: Apache-2.0
"""M23.1 SIM-only stop inputs, external power model and physical evidence."""
from dataclasses import dataclass

import numpy as np

from hn_sim.fixtures import power
from motor_audit import metrics, observations, outside_limits
from motor_loop import FAULT_TICK, STOP_TICK
from motor_peer import Motors, UNKNOWN
from robot_world import PERIOD, START, STEP, World, require


@dataclass(frozen=True)
class Scenario:
    action: str = ""
    tick: int = STOP_TICK
    load: float = 0.
    ramp: bool = False
    brake: float = 1.5
    spring: float = 0.
    delay_us: int = 10000
    missing: bool = False
    moving: bool = False
    teleop: bool = False


SCENARIOS = {
    "normal": Scenario(),
    "loaded": Scenario(load=1.),
    "input_loss": Scenario(teleop=True),
    "blind": Scenario(missing=True),
    "motion_alarm": Scenario(moving=True),
    "ramp_cut": Scenario("cut", STOP_TICK + 6, ramp=True),
    "ramp_stall": Scenario("stall", STOP_TICK + 6, ramp=True),
    "ramp_stale": Scenario("stale", STOP_TICK + 6, ramp=True),
    "ramp_disconnect": Scenario("disconnect", STOP_TICK + 6, ramp=True),
    "ramp_estop": Scenario("estop", STOP_TICK + 6, ramp=True),
    "cut": Scenario("cut", FAULT_TICK),
    "cut_weak": Scenario("cut", FAULT_TICK, brake=.75),
    "cut_strong": Scenario("cut", FAULT_TICK, brake=3.),
    "stall": Scenario("stall", FAULT_TICK),
    "rail": Scenario("rail", FAULT_TICK),
    "estop": Scenario("estop", FAULT_TICK),
    "late_catch": Scenario("rail", FAULT_TICK, spring=60., delay_us=70000),
}
# A hypothetical unpowered spring/damper, across four gait phases with two loads.
for kg in (0, 1):
    for offset in (0, 4, 8, 12):
        SCENARIOS[f"catch_{kg}kg_{offset * 20}ms"] = Scenario(
            "rail", FAULT_TICK + offset, load=float(kg), spring=60.)


class StopWorld(World):
    def __init__(self, root, spec, *, scene=None, station=(0., 0.)):
        super().__init__(root, spec.load, scene=scene, station=station)
        self.drives = Motors(brake_kd=spec.brake)
        self.targets = []
        self.off_us = None

    def exchange(self, slot, hex_tx, *, error=0):
        require(self.off_us is None, "communication with unpowered drive")
        reply = super().exchange(slot, hex_tx, error=error)
        self.targets.append((self.now, self.drives.target))
        return reply

    def disconnect_power(self, instant):
        self.advance(instant)
        self.off_us = instant
        # Erase all motor-side state, including damping mode and watchdogs.
        self.drives = Motors()
        self.expires.clear()

    def engage_spring(self, spec, end):
        # Purely mechanical sensitivity test. No GO reply, artificial support
        # under the base, drive torque, external controller or solver retuning.
        self.advance(self.off_us + spec.delay_us)
        m = self.model
        anchor = self.data.qpos[self.q]
        m.qpos_spring[self.q] = anchor
        m.jnt_stiffness[m.dof_jntid[self.v]] = spec.spring
        m.dof_damping[self.v] += 1.5
        peak = 0.
        while self.now < end:
            q, dq = self.data.qpos[self.q], self.data.qvel[self.v]
            expected = spec.spring * (anchor - q) - 1.5 * dq
            self.advance(self.now + STEP)
            measured = self.data.qfrc_passive[self.v]
            require(np.allclose(measured, expected, rtol=0, atol=1e-10), "unexpected passive load")
            peak = max(peak, float(np.abs(measured).max()))
        return dict(peak_passive_nm=peak, anchor_rad=anchor.tolist())


def observer_input(trace, event, halt, spec):
    """Aggregate hazards over every substep, without hiding a pre-stop collision."""
    mask, us, begin, _, v, dq, speed = observations(trace, event)
    indices = np.flatnonzero(mask)[begin:]
    starts = np.r_[0, indices[:-1] + 1]
    hazards = [np.logical_or.reduceat(items, starts) for items in
               (outside_limits(trace), trace["trunk_contact"], trace["internal"])]
    require(len(indices) == 4001 and indices[-1] == len(mask) - 1, "incomplete window")
    data = [str(int(not halt))]
    for j, i in enumerate(indices):
        k = begin + j
        # A missing independent sample must be visible even if the final stance is perfect.
        axes = 0x7ff if spec.missing and j == 3600 else 0xfff
        # A separate observer reports movement after apparent settling.
        observed_speed = .03 if spec.moving and j == 3800 else speed[k]
        fields = (us[k], axes, trace["feet"][i], 1, int(not hazards[0][j]),
                  int(hazards[1][j]), int(hazards[2][j]), int(bool(halt) and us[k] >= halt["us"]),
                  observed_speed, *v[k, 2:], *dq[k])
        data.append(" ".join(map(str, fields)))
    return " ".join(data)


class StopTest:
    def __init__(self, spec):
        self.spec = spec
        self.event = START + (STOP_TICK if spec.ramp else spec.tick) * PERIOD
        self.evidence = {}
        self.mode = 2 if spec.teleop else 1
        self.input_lost = False

    def world(self, root):
        return StopWorld(root, self.spec)

    def action(self, tick, session):
        if self.spec.teleop:
            self.input_lost |= STOP_TICK <= tick < STOP_TICK + 3
        if tick == STOP_TICK and (self.spec.ramp or not self.spec.action):
            session.request_hold()
        return self.spec.action if tick == self.spec.tick else ""

    def command(self, tick, command):
        if not self.spec.teleop:
            return command
        # Supervisor remains live. The operator's forward input disappears for
        # three intervals and then returns, without the required fresh handoff.
        source = None if STOP_TICK <= tick < STOP_TICK + 3 else (.15 if tick >= 100 else 0.)
        if self.input_lost and source:
            self.evidence.setdefault("returning_input_rejected_us", START + tick * PERIOD)
        return 0. if self.input_lost else source

    def power_off(self, world, call, now):
        result = call("interlock", now)
        require(result["ok"] and not call("send", now)["tx"], "interlock failure")
        off = now
        if self.spec.action == "estop":
            # Independent NC1/coil model. NC2 signals the still-powered MCU.
            log = power.audit(power.trace(power.TestLoad()))
            require(log["verdict"] == "SIM_CUTOFF_CONFIRMED", "cutoff evidence")
            self.evidence["power"] = log
            off += 1000 * log["observed"]["open_ms"]
        world.disconnect_power(off)
        self.evidence["off_us"] = off
        if self.spec.action == "estop":
            release = now + 1000 * log["observed"]["release_ms"]
            world.advance(release)
            require(call("release", release)["ok"] and not call("send", release)["tx"],
                    "NC2 release unexpectedly restored motion")
        if self.spec.spring:
            self.evidence.update(world.engage_spring(self.spec, self.event + 5_000_000))
        return dict(reason=self.spec.action, us=now, confirmed=result["confirmed"], stop=result["stop"])

    def assess(self, call, rows, world, end, halt):
        trace = world.trace()
        data = metrics(trace, self.event, world.targets)
        if world.off_us is not None:
            off = trace["us"] > world.off_us
            require(not trace["tau"][off].any() and (trace["mode"][off] == UNKNOWN).all()
                    and not (trace["deliveries"]["us"] >= world.off_us).any(),
                    "simulated torque or reply survived rail loss")
        stream = observer_input(trace, self.event, halt, self.spec)
        outcome = call("assess", end, stream)
        # The evidence stream can be reconstructed from the independent trace.
        rows.pop()
        require(outcome["ok"] and not any(outcome[k] for k in
                ("early", "old", "automatic", "repeat", "rebound")), "restart interlock failed")
        expected = ("INVALID" if self.spec.missing else "TIMEOUT" if self.spec.moving else "UNSAFE"
                    if data["outside_command_steps"] or data["trunk_contact"] or data["self_contact"]
                    else "SUPPORTED" if data["supported_stop"] else "TIMEOUT")
        require(outcome["state"] == expected and outcome["eligible"] ==
                (not halt and expected == "SUPPORTED"), "C observer disagrees with physics")
        require(not halt or outcome["fault_latched"], "fault forgotten")
        require(halt or data["supported_stop"], "deceleration failed")
        self.evidence.update(metrics=data, observer=outcome)
