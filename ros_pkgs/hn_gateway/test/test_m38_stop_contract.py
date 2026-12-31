# SPDX-License-Identifier: Apache-2.0
"""SIM board evidence must not turn a missing reply into an acknowledgement."""
import pytest

from hn_gateway.diagnostics import FaultHistory


def history():
    return FaultHistory("run", "R7", dict(valid=True, accepted=7, applied=7, confirmed=7, sample_ms=100))


def record(h, row, at=120_000):
    observer = dict(source="SIM_OBSERVER", restart_allowed=False, state="PENDING", passive_model=False,
                    accepted=7, confirmed=7, brake_axes=row["brake_answered"].bit_count())
    return h.observe("run", "R7", at, row, observer)


STOP = dict(stop=14, reason="POLICY_REFUSED", accepted=7, confirmed=7, detail=0, failed_slot=255,
            sent=4095, answered=4095, restart_allowed=False, support_confirmed=False, completed=30,
            local_active=False, motion_state=3, inhibited=False, catch_requested=True, fault_axes=2048,
            brake_sent=4095, brake_answered=2047, brake_failed=2048)


def test_ordinary_interlock_preserves_no_catch_request():
    row = dict(STOP, stop=2, reason="INTERLOCK", completed=0, inhibited=True, catch_requested=False,
               fault_axes=0, brake_sent=0, brake_answered=0, brake_failed=0)
    event = record(history(), row)
    assert event["fault"] == "INTERLOCK" and not event["catch_requested"]
    assert event["brake_axes"] == 0 and not event["restart_allowed"]
    with pytest.raises(ValueError):
        record(history(), dict(row, brake_sent=4095, brake_answered=4095))


def test_link_expiry_can_leave_joint_motion_unknown_after_all_brakes():
    row = dict(STOP, stop=3, reason="LINK_FAULT", completed=0, motion_state=0, catch_requested=False,
               fault_axes=0, brake_answered=4095, brake_failed=0)
    event = record(history(), row)
    assert event["fault"] == "LINK_FAULT" and event["joint_motion"] == "UNKNOWN"
    assert event["brake_axes"] == 12 and not event["restart_allowed"]


def test_bad_brake_after_hold_is_not_still_active():
    h = history()
    record(h, dict(STOP, local_active=True, motion_state=2, fresh_axes=4095, catch_requested=False,
                   fault_axes=0, brake_sent=0, brake_answered=0, brake_failed=0))
    event = record(h, STOP, 140_000)
    assert event["fault"] == "POLICY_REFUSED" and event["brake_axes"] == 11
    assert event["joint_motion"] == "INHIBITED" and event["brake_failed_axes"] == ["RR_calf"]
    assert event["support"] == "PENDING" and event["hardware_support"] == "UNKNOWN"
    assert event["catch_requested"] and not event["restart_allowed"]
    with pytest.raises(ValueError):
        record(h, dict(STOP, brake_failed=0, brake_answered=4095), 160_000)
    assert h.current == event


def test_lost_rail_cancels_in_flight_brakes_without_claiming_another_crc_error():
    event = record(history(), dict(STOP, inhibited=True, brake_sent=585, brake_answered=1,
                                   brake_cancelled=584, brake_failed=0))
    assert event["brake_axes"] == 1 and "brake_failed_axes" not in event
    assert event["brake_cancelled_axes"] == ["FR_hip", "RL_hip", "RR_hip"]
    assert event["local_fault_axes"] == ["RR_calf"]


@pytest.mark.parametrize("invalid", [
    dict(brake_failed=0), dict(brake_answered=4095), dict(brake_sent=2047),
    dict(brake_failed=True), dict(brake_failed=4096), dict(fault_axes=0),
    dict(brake_cancelled=2048, inhibited=True), dict(brake_cancelled=1, inhibited=True),
    dict(brake_failed=0, brake_cancelled=2048), dict(catch_requested=False),
    dict(inhibited=False, brake_sent=2047, brake_failed=0), dict(reason="INTERLOCK"),
])
def test_contradictory_stop_evidence_is_rejected(invalid):
    h = history()
    with pytest.raises(ValueError):
        record(h, dict(STOP, **invalid))
    assert h.current is None
