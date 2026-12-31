# SPDX-License-Identifier: Apache-2.0
"""Bind the offline stand comparison to the original Nav2 handoff."""
import numpy as np
import pytest

from settling_probe import intervals


@pytest.mark.parametrize("verify", [2, 3])
def test_zero_interval_ends_at_next_departure(verify):
    result = dict(phases=[dict(phase="NAV", step=1, goal="W2"), dict(phase="VERIFY", step=verify, goal="W2")])
    mission = dict(segments=[dict(name="W2", x=21.9, y=184.4)])
    commands = np.zeros((20, 3))
    commands[2, 2] = .92
    commands[15, 0] = .3
    assert intervals(result, mission, commands) == {3: ("W2", [21.9, 184.4], 15)}


@pytest.mark.parametrize("verify", [0, 1, 4, 5])
def test_missing_stop_must_not_select_an_unrelated_pose(verify):
    result = dict(phases=[dict(phase="VERIFY", step=verify, goal="W1")])
    commands = np.zeros((6, 3))
    commands[2, 0] = commands[5, 0] = .3
    with pytest.raises(ValueError):
        intervals(result, dict(segments=[]), commands)
