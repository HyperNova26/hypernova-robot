# SPDX-License-Identifier: Apache-2.0
"""M30 synthetic controls for NC2 observation and independent rail cutoff."""
import numpy as np
import pytest

from m23_motor import FOC, UNKNOWN
from m30_power import check_power


def fixture():
    # Motors still apply their last target through the interval ending at
    # contact opening. Subsequent intervals must contain no drive torque.
    return dict(us=np.array([1000, 2000, 3000, 4000]),
                mode=np.repeat([[FOC], [FOC], [UNKNOWN], [UNKNOWN]], 12, axis=1),
                tau=np.repeat([[1.], [1.], [0.], [0.]], 12, axis=1),
                deliveries=np.array([(900,), (901,)], dtype=[("us", "<i8")]))


def test_contact_ends_last_powered_interval():
    trace = fixture()
    check_power(trace, 1000, 2000)
    # Missing supply cuts motor torque at the first affected substep.
    trace["mode"][1] = UNKNOWN
    trace["tau"][1] = 0.
    check_power(trace, 1000, 1000)


@pytest.mark.parametrize("damage", [
    "missing_trip", "missing_open", "clock", "traffic", "no_delay", "early",
    "brake_after_cut", "torque_after_cut", "partial", "nan", "no_followup",
])
def test_cutoff_evidence_must_be_complete(damage):
    trace = fixture()
    if damage == "missing_trip":
        trace["us"][0] += 1
    elif damage == "missing_open":
        trace["us"][1] += 1
    elif damage == "clock":
        trace["us"][-1] = 2000
    elif damage == "traffic":
        trace["deliveries"]["us"][0] = 1000
    elif damage == "no_delay":
        trace["tau"][1] = 0.
    elif damage == "early":
        trace["mode"][1, 0] = UNKNOWN
    elif damage == "brake_after_cut":
        trace["mode"][2, 11] = 0
    elif damage == "torque_after_cut":
        trace["tau"][3, 5] = .001
    elif damage == "partial":
        trace["tau"] = trace["tau"][:, :1]
    elif damage == "nan":
        trace["tau"][1, 0] = np.nan
    elif damage == "no_followup":
        for key in ("us", "mode", "tau"):
            trace[key] = trace[key][:2]
    with pytest.raises(ValueError):
        check_power(trace, 1000, 2000)
