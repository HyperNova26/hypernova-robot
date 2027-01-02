# SPDX-License-Identifier: Apache-2.0
"""CRC-correct IF-12 variants at the HYPER v1 observation boundary."""
from dataclasses import FrozenInstanceError
from pathlib import Path
import struct

import numpy as np
import pytest

from robot_world import PERIOD, START
from policy_observation import Observations, _feedback
from if12_feedback import decode_feedback
from test_policy_observation import at, feedback, frame, world  # noqa: F401

NOW = START + PERIOD


def powered(*, status_ms=1019, accepted=1, applied=1, valid=63, flags=2,
            mv=24000, battery=810, faults=0, rejection=0, reserved=b""):
    report = feedback(2)
    payload = struct.pack("<III4HIB11s", status_ms, accepted, applied, valid,
                          flags, mv, battery, faults, rejection, reserved)
    report["if12"][0] = frame(2, payload)
    return report


def test_snapshot_owns_the_wire_measurements():
    report = powered()
    state = decode_feedback(report, 2, NOW)
    assert state.sample_ms == _feedback(report, 2, NOW) == 1000
    assert state.status_ms == 1019 and state.applied == 1
    assert state.bus_volts == 24. and state.battery_fraction == .81
    for key in ("q", "dq", "tau"):
        original = tuple(report[key])
        report[key][0] = 10.
        assert getattr(state, key) == original
    with pytest.raises(FrozenInstanceError):
        state.applied = 2


@pytest.mark.parametrize("valid, mv, battery, volts, fraction", [
    (0, 0, 0, None, None), (16, 24000, 800, 24., None),
    (32, 0, 0, None, 0.), (48, 24500, 1000, 24.5, 1.),
])
def test_validity_controls_measurement_availability(valid, mv, battery, volts, fraction):
    state = decode_feedback(powered(valid=valid, flags=0, mv=mv, battery=battery), 2, NOW)
    assert (state.bus_volts, state.battery_fraction) == (volts, fraction)


@pytest.mark.parametrize("change", [
    dict(status_ms=999), dict(status_ms=1020), dict(accepted=2), dict(applied=0),
    dict(valid=64, flags=0), dict(flags=0), dict(flags=3), dict(flags=6), dict(flags=10),
    dict(flags=18), dict(valid=0, flags=1), dict(valid=0, flags=2),
    dict(mv=0), dict(battery=1001), dict(faults=1), dict(rejection=1), dict(reserved=b"x"),
])
def test_unsafe_or_ambiguous_status_never_reaches_policy(world, change):
    at(world, 2)
    source = Observations(Path(), world)
    with pytest.raises(ValueError, match="invalid IF-12 STATUS"):
        source.sample(powered(**change), 2)
    assert not source.stamps and world.lidar.count == 0


def test_optional_power_telemetry_preserves_all_policy_inputs(world):
    baseline = Observations(Path(), world).sample(at(world, 2), 2)
    enriched = Observations(Path(), world).sample(powered(), 2)
    assert baseline.keys() == enriched.keys()
    for key in baseline:
        np.testing.assert_array_equal(baseline[key], enriched[key])
