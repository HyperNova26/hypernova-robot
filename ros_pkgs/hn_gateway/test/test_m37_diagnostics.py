# SPDX-License-Identifier: Apache-2.0
"""Host surrender, subsequent failure and physical evidence are different facts."""
import pytest

from hn_gateway.diagnostics import FaultHistory

GOOD = dict(valid=True, applied=23, accepted=23, confirmed=23, sample_ms=7100)
HOLD = dict(reason="POLICY_REFUSED", stop=14, failed_slot=255, detail=0, accepted=23, confirmed=23,
            sent=4095, answered=4095, brake_sent=0, brake_answered=0, brake_failed=0,
            motion_state=2, completed=250, local_active=True, inhibited=False, fresh_axes=4095,
            fault_axes=0, support_confirmed=False, restart_allowed=False, catch_requested=False)
OBSERVER = dict(source="SIM_OBSERVER", restart_allowed=False, state="SUPPORTED", confirmed=23,
                accepted=23, brake_axes=0, passive_model=False)
LOST = dict(HOLD, motion_state=3, local_active=False, inhibited=True, fresh_axes=0, catch_requested=True)


@pytest.mark.parametrize("bad", [dict(confirmed=24), dict(accepted=24), dict(motion_state=0), dict(stop=13),
                                 dict(restart_allowed=True), dict(support_confirmed=True), dict(fresh_axes=4094),
                                 dict(brake_answered=4095), dict(catch_requested=True), dict(inhibited=True),
                                 dict(fault_axes=1), dict(stop=2), dict(failed_slot=1)])
def test_inconsistent_host_stop_has_no_verdict(bad):
    h = FaultHistory("one", "R7", GOOD)
    with pytest.raises(ValueError):
        h.observe("one", "R7", 12_120_000, dict(HOLD, **bad), OBSERVER)
    assert h.current is None


def test_late_secondary_stop_does_not_restore_motion_or_erase_the_primary_cause():
    h = FaultHistory("one", "R7", GOOD)
    held = h.observe("one", "R7", 12_120_000, HOLD, OBSERVER)
    assert held["joint_motion"] == "QUIET" and held["hardware_support"] == "UNKNOWN"
    lost = h.observe("one", "R7", 12_140_000, LOST, dict(OBSERVER, state="UNSAFE"))
    assert lost["fault"] == held["fault"] == "POLICY_REFUSED"
    assert lost["catch_requested"] and not lost["restart_allowed"] and lost["joint_motion"] == "INHIBITED"
    with pytest.raises(ValueError):
        h.observe("one", "R7", 12_160_000, HOLD, OBSERVER)
    assert h.current == lost


def test_successful_brakes_survive_a_later_interlock():
    h = FaultHistory("one", "R7", GOOD)
    result = h.observe("one", "R7", 12_140_000, dict(LOST, brake_sent=4095, brake_answered=4095,
                       fault_axes=2048), dict(OBSERVER, state="UNSAFE", brake_axes=12))
    assert result["brake_axes"] == 12 and result["local_fault_axes"] == ["RR_calf"]
    assert result["hardware_support"] == "UNKNOWN" and not result["restart_allowed"]


def test_slow_loss_of_stance_is_recorded_even_after_the_hold_window():
    h = FaultHistory("one", "R7", GOOD)
    h.observe("one", "R7", 12_120_000, HOLD, OBSERVER)
    h.observe("one", "R7", 12_140_000, LOST, OBSERVER)
    with pytest.raises(ValueError):
        h.observe("one", "R7", 12_160_000, HOLD, dict(OBSERVER, state="TIMEOUT"))
    h.observe("one", "R7", 12_160_000, LOST, dict(OBSERVER, state="TIMEOUT"))
    h.observe("one", "R7", 12_180_000, LOST, dict(OBSERVER, state="UNSAFE"))
    assert h.current["support"] == "UNSAFE"
    assert h.current["catch_requested"] and not h.current["restart_allowed"]
