# SPDX-License-Identifier: Apache-2.0
"""Boundary checks for M31 stop evidence."""
import numpy as np
import pytest

from m23_motor import BRAKE, FOC, UNKNOWN
from m23_world import START
from m30_audit import targets
from m31_partial import cases, verify_modes


def test_all_axes_and_legs_have_paired_controls():
    spec = list(cases())
    partial = [x for x in spec if x[3] != "support"]
    assert len(set(spec)) == 56 and len(partial) == 40
    assert {x[:-1] for x in partial if x[-1]} == {x[:-1] for x in partial if not x[-1]}
    assert {x[4] for x in partial if x[3] == "motor"} == set(range(12))
    for fault in ("leg", "slot"):
        assert {x[4]//3 for x in partial if x[3] == fault} == set(range(4))


@pytest.mark.parametrize("position,delta", [(1109, 0), (1110, 0), (1111, 2), (1170, 120), (1200, 120)])
def test_reconstructed_relief_does_not_move_the_anchor_or_rear_legs(position, delta):
    neutral = [100, 800, -1500, -100, 800, -1500, 100, 1000, -1500, -100, 1000, -1500]
    measured = neutral.copy()
    measured[1::3] = [position]*4
    for n in (0, 1):
        result = targets(neutral, [0]*12, [0]*12, n, measured)
        assert [x-y for x, y in zip(neutral, result)] == [0, delta*n, 0]*2 + [0]*6


@pytest.mark.parametrize("damage", ["stale", "early", "late", "power", "fake_brake", "gap", "nan"])
def test_last_known_drive_watchdog_is_not_a_brake(damage):
    event = START + 20000
    trace = dict(us=np.array([event, event+1000, event+20000, event+21000]),
                 mode=np.full((4, 12), FOC), tau=np.zeros((4, 12)),
                 deliveries=np.array([(START if i == 0 else event+1000, i) for i in range(12)],
                                     dtype=[("us", "<i8"), ("slot", "u1")]))
    trace["mode"][2:, 1:] = BRAKE
    trace["mode"][3, 0] = UNKNOWN
    assert verify_modes(trace, event, 1, 0) == [20000]
    if damage == "early":
        trace["mode"][2, 0] = UNKNOWN
    elif damage == "late":
        trace["mode"][3, 0] = FOC
    elif damage == "power":
        trace["tau"][3, 0] = .001
    elif damage == "stale":
        trace["deliveries"][0]["us"] = event
    elif damage == "fake_brake":
        trace["mode"][3, 0] = BRAKE
    elif damage == "gap":
        trace["us"][2] -= 1
    else:
        trace["tau"][3, 0] = np.nan
    with pytest.raises(ValueError):
        verify_modes(trace, event, 1, 0)
