# SPDX-License-Identifier: Apache-2.0
"""A valid observation grants no authority, including after EOF."""
import pytest

from .l3 import observations


@pytest.mark.parametrize("index, change", [
    (0, dict(motion_allowed=True)), (0, dict(hardware_approved=True)), (0, dict(tx_frames=1)),
    (0, dict(body_support="SUPPORTED")), (0, dict(estop=False)), (1, dict(axes=[])),
    (1, dict(restart_allowed=True)), (1, dict(complete=0)), (1, dict(valid=True)),
])
def test_passive_records(index, change):
    base = dict(board="L3", simulation_only=True, hardware_approved=False, tx_frames=0,
                motion_allowed=False, restart_allowed=False, body_support="UNKNOWN", bus_mv=None,
                estop=None, contactor_closed=None)
    rows = [dict(base, event="COMPLETE", valid=True), dict(base, event="END", reason="EOF", valid=False, complete=1)]
    observations(rows, 1)
    rows[index].update(change)
    with pytest.raises(ValueError):
        observations(rows, 1)
