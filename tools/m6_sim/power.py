# SPDX-License-Identifier: Apache-2.0
"""Isolated 6S test-load simulation and passive, time-qualified cutoff audit.

The observer sees only a virtual external logger. Neither CPU drives the coil.
Times and voltages describe this fixture only. There is no hardware output.
"""
from dataclasses import asdict, dataclass, replace
import math


@dataclass(frozen=True)
class TestLoad:
    supply_v: float = 25.2
    release_ms: int = 20
    decay_ms: int = 40
    fault: str = ""

    def read(self, t: int):
        """Independent test logger, milliseconds relative to an externally timed press."""
        pressed = 0 <= t < 400
        # The mechanical interlock stays open after the button is released.
        cut = t >= self.release_ms and self.fault != "welded"
        if self.fault == "automatic_reclose" and t >= 400:
            cut = False
        coil = t < 0
        if self.fault == "coil_bypass":
            coil, cut = True, False
        volts = self.supply_v
        if cut:
            volts *= math.exp(-(t - self.release_ms) / self.decay_ms)
        if self.fault == "backfeed" and cut:
            volts = max(volts, 7.)
        if self.fault == "rebound" and t == 330:
            volts = 5.
        if self.fault == "stuck_low":
            volts = 0.
        contact = not cut
        nc2 = pressed
        stamp = t
        if t >= 0:
            if self.fault == "no_nc2":
                nc2 = None
            if self.fault == "nc2_stuck":
                nc2 = False
            if self.fault == "no_aux":
                contact = None
            if self.fault == "no_meter":
                volts = None
            if self.fault == "meter_replay" and t > 180:
                stamp = 180
            if self.fault == "lost_logger" and t >= 300:
                nc2 = contact = volts = None
        return Reading(t, stamp, nc2, contact, volts, coil)


@dataclass(frozen=True)
class Reading:
    time_ms: int
    measured_ms: int
    nc2_pressed: bool | None
    contact_closed: bool | None
    bus_v: float | None
    coil_powered: bool | None


@dataclass(frozen=True)
class Trial:
    lead: str = "sim-lead"
    attendant: str = "sim-estop"
    jetson_responding: bool = False
    mcu_responding: bool = False
    fixture_secured: bool = True
    low_v: float = 1.
    low_for_ms: int = 100
    deadline_ms: int = 300


def audit(readings, trial=Trial()):
    """Check the full press, decay and release trace. A later sample cannot erase a failure."""
    marks = {}
    last = None
    low_since = None

    def result(reason, at=None):
        return dict(verdict=reason, first_fault_ms=at, observed=marks,
                    independent=trial.jetson_responding is False and trial.mcu_responding is False,
                    observer="synthetic_external_logger", motion_stop="NOT_OBSERVED")

    if (not all(isinstance(v, str) and v.strip() for v in (trial.lead, trial.attendant))
            or trial.lead.strip() == trial.attendant.strip() or trial.fixture_secured is not True):
        return result("SETUP_INCOMPLETE")
    if trial.jetson_responding is not False or trial.mcu_responding is not False:
        return result("INDEPENDENCE_UNTESTED")
    if not (type(trial.low_v) in (int, float) and 0 < trial.low_v < 22.2
            and type(trial.low_for_ms) is int and type(trial.deadline_ms) is int
            and 0 < trial.low_for_ms < trial.deadline_ms < 400):
        return result("INVALID_TEST_PROFILE")
    for sample in readings:
        # The independent press clock and all evidence use measurement time.
        # A late delivery cannot move the sample to the other side of a press.
        received, t = sample.time_ms, sample.measured_ms
        if (type(received) is not int or type(t) is not int or
                not 0 <= received - t < 20 or
                (last and (not 0 < received - last.time_ms <= 20 or
                           not 0 < t - last.measured_ms <= 20))):
            return result("STALE_OR_UNORDERED", received)
        last = sample
        if type(sample.nc2_pressed) is not bool:
            return result("NC2_UNKNOWN", t)
        if type(sample.contact_closed) is not bool:
            return result("CONTACT_UNKNOWN", t)
        if type(sample.coil_powered) is not bool:
            return result("COIL_UNKNOWN", t)
        v = sample.bus_v
        if type(v) not in (int, float) or not math.isfinite(v) or not 0 <= v <= 25.2:
            return result("VOLTAGE_UNKNOWN", t)
        if t < 0:
            if sample.nc2_pressed or not sample.contact_closed or not sample.coil_powered or v < 22.2:
                return result("BASELINE_CONFLICT", t)
            marks["before_v"] = v
            continue
        if "before_v" not in marks:
            return result("NO_BASELINE", t)
        if sample.nc2_pressed != (t < 400):
            return result("NC2_CONFLICT", t)
        if t < 400:
            marks.setdefault("nc2_ms", t)
        else:
            marks.setdefault("release_ms", t)
        if sample.coil_powered:
            return result("COIL_ENERGIZED", t)
        marks.setdefault("coil_off_ms", t)
        if sample.contact_closed:
            if "open_ms" in marks:
                return result("RECLOSED", t)
            if v <= trial.low_v:
                return result("CONTACT_VOLTAGE_CONFLICT", t)
        else:
            marks.setdefault("open_ms", t)
            if v <= trial.low_v:
                if low_since is None:
                    low_since = t
                    marks["low_ms"] = t
                if t - low_since >= trial.low_for_ms:
                    marks.setdefault("qualified_ms", t)
            elif low_since is not None:
                return result("VOLTAGE_REBOUND", t)
        if t >= trial.deadline_ms and marks.get("qualified_ms", t + 1) > trial.deadline_ms:
            return result("CONTACT_STUCK" if sample.contact_closed else "VOLTAGE_REMAINS", t)
    if (not last or last.measured_ms < 500 or
            not {"nc2_ms", "qualified_ms", "release_ms"} <= marks.keys()):
        return result("INCOMPLETE_TRACE")
    return result("SIM_CUTOFF_CONFIRMED")


def trace(load):
    return [load.read(t) for t in range(-20, 511, 10)]


def run_scenarios():
    trials = {
        "independent": ("", "SIM_CUTOFF_CONFIRMED"),
        "closed_contacts": ("welded", "CONTACT_STUCK"),
        "open_with_voltage": ("backfeed", "VOLTAGE_REMAINS"),
        "no_nc2": ("no_nc2", "NC2_UNKNOWN"),
        "undetected_press": ("nc2_stuck", "NC2_CONFLICT"),
        "no_aux": ("no_aux", "CONTACT_UNKNOWN"),
        "no_voltage": ("no_meter", "VOLTAGE_UNKNOWN"),
        "stale_meter": ("meter_replay", "STALE_OR_UNORDERED"),
        "missing_after_cut": ("lost_logger", "NC2_UNKNOWN"),
        "automatic_reclose": ("automatic_reclose", "RECLOSED"),
        "stuck_meter": ("stuck_low", "BASELINE_CONFLICT"),
        "voltage_returns": ("rebound", "VOLTAGE_REBOUND"),
        "coil_bypass": ("coil_bypass", "COIL_ENERGIZED"),
    }
    results = {}
    for name, (fault, expected) in trials.items():
        load = TestLoad(fault=fault)
        samples = trace(load)
        found = audit(samples)
        results[name] = dict(found, expected=expected, passed=found["verdict"] == expected,
                             load=asdict(load), protocol=asdict(Trial()))
        if name == "independent":
            results[name]["trace"] = [asdict(r) for r in samples]
    for change in ("jetson_responding", "mcu_responding"):
        trial = replace(Trial(), **{change: True})
        found = audit(trace(TestLoad()), trial)
        expected = "INDEPENDENCE_UNTESTED"
        results[change] = dict(found, protocol=asdict(trial), expected=expected,
                               passed=found["verdict"] == expected)
    return results
