# SPDX-License-Identifier: Apache-2.0
"""Check board faults, support observations and brake evidence without authorizing restart."""
from contextlib import closing
from types import SimpleNamespace

import pytest

from hn_gateway.diagnostics import EVENT, FaultHistory, publish_fault
from hn_patrol.engine import Observation, Patrol
from hn_patrol.route import CampusMap


GOOD = dict(valid=True, applied=23, accepted=23, confirmed=23, sample_ms=7100)
CRC = dict(failed_slot=11, confirmed=23, accepted=24, detail=4, stop=12, brake_answered=4095)
OBSERVER = dict(source="SIM_OBSERVER", restart_allowed=False, state="UNSAFE", confirmed=23, accepted=24,
                brake_axes=12, passive_model=False)
CAN = dict(CRC, stop=13, detail=0, failed_slot=255, local_active=True, completed=250,
           brake_answered=0, brake_failed=0, brake_sent=0)
LEG = dict(CRC, stop=7, detail=0, failed_slot=3, affected=56, motor_errors=0, brake_timeout=56,
           silent_legs=2, complete=True, brake_sent=4095, brake_failed=56,
           brake_answered=4095 ^ 56, brake_valid=4095 ^ 56)


def test_can_loss_keeps_only_last_known_time_and_recovery_does_not_rearm():
    history = FaultHistory("one", "R7", GOOD)
    lost = history.lost("one", "R7", 7_120_000)
    assert lost["last_valid_ms"] == 7100 and lost["support"] == "UNKNOWN"
    assert all(lost[k] is None for k in ("axes", "silent_legs", "brake_axes", "accepted", "confirmed"))
    observer = dict(OBSERVER, state="SUPPORTED", brake_axes=0)
    recovered = history.observe("one", "R7", 12_120_000, CAN, observer)
    assert recovered["source"] == "RECONCILED_LOG" and recovered["local_support_rounds"] == 250
    assert recovered["support"] == "SUPPORTED" and recovered["hardware_support"] == "UNKNOWN"
    assert not recovered["restart_allowed"] and not lost["restart_allowed"]
    assert lost["support"] == "UNKNOWN" and lost["brake_axes"] is None


@pytest.mark.parametrize("mid_round", [False, True])
def test_refused_takeover_records_brake_evidence_and_request_only_after_reconnection(mid_round):
    history = FaultHistory("one", "R7", GOOD)
    history.lost("one", "R7", 7_120_000)
    row = dict(CAN, local_active=False, completed=0, motion_state=3, fault_axes=0,
               sent=585 if mid_round else 4095, answered=1 if mid_round else 4095,
               accepted=24 if mid_round else 23, support_confirmed=False, restart_allowed=False,
               catch_requested=True, inhibited=False, brake_sent=4095, brake_answered=4095)
    observer = dict(OBSERVER, accepted=row["accepted"])
    for bad in (dict(catch_requested=False), dict(brake_answered=4094), dict(support_confirmed=True)):
        with pytest.raises(ValueError):
            history.observe("one", "R7", 7_140_000, dict(row, **bad), observer)
    result = history.observe("one", "R7", 7_140_000, row, observer)
    assert result["fault"] == "CAN_BUS_OFF" and result["source"] == "RECONCILED_LOG"
    assert result["catch_requested"] and result["joint_motion"] == "INHIBITED"
    assert result["brake_axes"] == 12 and result["hardware_support"] == "UNKNOWN"


def test_bad_measurement_and_later_power_loss_keep_independent_evidence():
    history = FaultHistory("one", "R7", GOOD)
    row = dict(CRC, detail=7, sent=4095, answered=2047, motion_state=3, fault_axes=2048,
               completed=0, local_active=False, support_confirmed=False, restart_allowed=False,
               catch_requested=True, inhibited=True, brake_sent=585, brake_answered=1,
               brake_failed=0, brake_cancelled=584)
    observer = dict(OBSERVER, brake_axes=1)
    for bad in (dict(catch_requested=False), dict(answered=4095), dict(fault_axes=0), dict(inhibited=False)):
        with pytest.raises(ValueError):
            history.observe("one", "R7", 7_140_000, dict(row, **bad), observer)
    result = history.observe("one", "R7", 7_140_000, row, observer)
    assert result["fault"] == "MOTOR_RANGE" and result["axes"] == ["RR_calf"]
    assert result["brake_axes"] == 1 and result["brake_failed_axes"] == []
    assert result["brake_cancelled_axes"] == ["FR_hip", "RL_hip", "RR_hip"]
    assert result["catch_requested"] and not result["restart_allowed"]


@pytest.mark.parametrize("bad", [dict(valid=False), dict(applied=22), dict(sample_ms=-1),
                                dict(accepted=24), dict(confirmed=True)])
def test_last_valid_frame_must_be_a_confirmed_feedback_group(bad):
    with pytest.raises(ValueError):
        FaultHistory("one", "PCBA", dict(GOOD, **bad))


@pytest.mark.parametrize("run,board,us,bad", [
    ("other", "R7", 12_120_000, {}), ("one", "PCBA", 12_120_000, {}),
    ("one", "R7", 7_110_000, {}), ("one", "R7", 7_120_000, {}),
    ("one", "R7", 12_120_000, dict(confirmed=24)), ("one", "R7", 12_120_000, dict(accepted=25)),
    ("one", "R7", 12_120_000, dict(local_active=False)),
])
def test_foreign_late_or_mismatched_can_recovery_cannot_replace_outage(run, board, us, bad):
    history = FaultHistory("one", "R7", GOOD)
    lost = history.lost("one", "R7", 7_120_000)
    with pytest.raises(ValueError):
        history.observe(run, board, us, dict(CAN, **bad), dict(OBSERVER, state="SUPPORTED", brake_axes=0))
    assert history.current == lost


@pytest.mark.parametrize("bad", [
    dict(brake_answered=4095), dict(brake_valid=0), dict(brake_sent=0), dict(brake_timeout=0),
    dict(brake_failed=0), dict(silent_legs=1), dict(complete=False), dict(affected=0),
    dict(affected=4096), dict(affected=True), dict(motor_errors=56), dict(failed_slot=9),
])
def test_partial_must_prove_each_silent_axis(bad):
    h = FaultHistory("one", "PCBA", GOOD)
    with pytest.raises(ValueError):
        h.observe("one", "PCBA", 7_130_000, dict(LEG, **bad), dict(OBSERVER, brake_axes=9))
    assert h.current is None


def test_whole_leg_and_single_timeout_remain_distinct():
    for mask in (8, 56):
        packet = dict(LEG, brake_failed=mask, affected=mask, brake_timeout=mask,
                      silent_legs=2 if mask == 56 else 0, brake_answered=4095 ^ mask, brake_valid=4095 ^ mask)
        d = FaultHistory("one", "PCBA", GOOD).observe("one", "PCBA", 7_130_000, packet,
                    dict(OBSERVER, brake_axes=12-mask.bit_count()))
        assert d["axes"] == ["FR_hip", "FR_thigh", "FR_calf"][:mask.bit_count()]
        assert d["silent_legs"] == (["FR"] if mask == 56 else [])


@pytest.mark.parametrize("bad", [dict(restart_allowed=True), dict(brake_axes=11),
                                dict(source="REAL"), dict(confirmed=24), dict(state="STOPPED")])
def test_invalid_support_observer_is_rejected(bad):
    with pytest.raises(ValueError):
        FaultHistory("one", "R7", GOOD).observe("one", "R7", 7_130_000, CRC, dict(OBSERVER, **bad))


def test_diagnostic_transitions_persist_once_without_polling_or_resuming(tmp_path):
    store = tmp_path/"patrol.db"
    campus = CampusMap.synthetic()
    observer = dict(OBSERVER, state="PENDING")
    d = SimpleNamespace(halt=CRC, status=lambda: dict(board="R7"), report=GOOD,
                        stop_observation=lambda: observer, now=7_130_000)
    with closing(Patrol(store, campus, mode="SIM")) as p:
        route = p.command("save", "save", name="run", points=campus.demo_points()[0])
        p.command("approve", "approve", **route)
        p.command("enqueue", "enqueue", route_id=route["route_id"])
        p.command("arm", "arm")
        run = p.tick(Observation(*campus.station))["run_id"]
        p.tick(Observation(*campus.station, nav_fault="MOTOR_CRC"))
        h = publish_fault(p, d, None)
        d.now += 20_000
        publish_fault(p, d, h)
        observer["state"] = "UNSAFE"
        d.now += 20_000
        publish_fault(p, d, h)
        d.now += 20_000
        publish_fault(p, d, h)
        stored = [e["detail"] for e in p.report(run)["events"] if e["kind"] == EVENT]
        assert [r["support"] for r in stored] == ["PENDING", "UNSAFE"]
        assert stored[-1] == h.current and stored[-1]["axes"] == ["RR_calf"]
        assert p.state["phase"] == "HELD" and not p.state["goal"]
    with closing(Patrol(store, campus, mode="SIM")) as p:
        assert [e["detail"] for e in p.report(run)["events"] if e["kind"] == EVENT] == stored
        assert not p.tick(Observation(*campus.station)) and p.state["phase"] == "HELD"


HOLD = dict(reason="POLICY_REFUSED", stop=14, failed_slot=255, detail=0, accepted=23, confirmed=23,
            sent=4095, answered=4095, brake_sent=0, brake_answered=0, brake_failed=0,
            motion_state=2, completed=250, local_active=True, inhibited=False, fresh_axes=4095,
            fault_axes=0, support_confirmed=False, restart_allowed=False, catch_requested=False)
HOLD_OBSERVER = dict(source="SIM_OBSERVER", restart_allowed=False, state="SUPPORTED", confirmed=23,
                accepted=23, brake_axes=0, passive_model=False)
LOST = dict(HOLD, motion_state=3, local_active=False, inhibited=True, fresh_axes=0, catch_requested=True)


@pytest.mark.parametrize("bad", [dict(confirmed=24), dict(accepted=24), dict(motion_state=0), dict(stop=13),
                                 dict(restart_allowed=True), dict(support_confirmed=True), dict(fresh_axes=4094),
                                 dict(brake_answered=4095), dict(catch_requested=True), dict(inhibited=True),
                                 dict(fault_axes=1), dict(stop=2), dict(failed_slot=1)])
def test_inconsistent_host_stop_has_no_verdict(bad):
    h = FaultHistory("one", "R7", GOOD)
    with pytest.raises(ValueError):
        h.observe("one", "R7", 12_120_000, dict(HOLD, **bad), HOLD_OBSERVER)
    assert h.current is None


def test_late_secondary_stop_does_not_restore_motion_or_erase_the_primary_cause():
    h = FaultHistory("one", "R7", GOOD)
    held = h.observe("one", "R7", 12_120_000, HOLD, HOLD_OBSERVER)
    assert held["joint_motion"] == "QUIET" and held["hardware_support"] == "UNKNOWN"
    lost = h.observe("one", "R7", 12_140_000, LOST, dict(HOLD_OBSERVER, state="UNSAFE"))
    assert lost["fault"] == held["fault"] == "POLICY_REFUSED"
    assert lost["catch_requested"] and not lost["restart_allowed"] and lost["joint_motion"] == "INHIBITED"
    with pytest.raises(ValueError):
        h.observe("one", "R7", 12_160_000, HOLD, HOLD_OBSERVER)
    assert h.current == lost


def test_successful_brakes_survive_a_later_interlock():
    h = FaultHistory("one", "R7", GOOD)
    result = h.observe("one", "R7", 12_140_000, dict(LOST, brake_sent=4095, brake_answered=4095,
                       fault_axes=2048), dict(HOLD_OBSERVER, state="UNSAFE", brake_axes=12))
    assert result["brake_axes"] == 12 and result["local_fault_axes"] == ["RR_calf"]
    assert result["hardware_support"] == "UNKNOWN" and not result["restart_allowed"]


def test_slow_loss_of_stance_is_recorded_even_after_the_hold_window():
    h = FaultHistory("one", "R7", GOOD)
    h.observe("one", "R7", 12_120_000, HOLD, HOLD_OBSERVER)
    h.observe("one", "R7", 12_140_000, LOST, HOLD_OBSERVER)
    with pytest.raises(ValueError):
        h.observe("one", "R7", 12_160_000, HOLD, dict(HOLD_OBSERVER, state="TIMEOUT"))
    h.observe("one", "R7", 12_160_000, LOST, dict(HOLD_OBSERVER, state="TIMEOUT"))
    h.observe("one", "R7", 12_180_000, LOST, dict(HOLD_OBSERVER, state="UNSAFE"))
    assert h.current["support"] == "UNSAFE"
    assert h.current["catch_requested"] and not h.current["restart_allowed"]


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
