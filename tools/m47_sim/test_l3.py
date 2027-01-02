# SPDX-License-Identifier: Apache-2.0
"""A valid observation grants no authority, including after EOF or silence."""
import json

import pytest

from .l3 import DRIVE_CASES, drive_evidence, observations, stream_evidence


def test_virtual_drive_needs_all_cases_and_the_same_patrol_as_the_observer():
    visits = dict(hn_board_rx=24, go_m8010_encode=24, go_m8010_decode=24, hn_control_begin=2, hn_control_brake=1)
    data = dict(simulation_only=True, hardware_approved=False, flashable=False, actuator_support_verified=False,
                physical_tx_frames=0, board_id=0x84, config=0x4c335301, timer_wrap=True,
                jetson_arm64_native_match=True, cases=sorted(DRIVE_CASES), visits=visits,
                recorded_rounds=2, recorded_motor_commands=24, source_sha256="a"*64)
    assert drive_evidence(data, "a"*64, 2)["matched_commands"] == 24
    for change in (dict(recorded_rounds=1), dict(source_sha256="b"*64), dict(recorded_motor_commands=23),
                   dict(cases=data["cases"][:-1]), dict(visits=dict(visits, hn_board_rx=23)),
                   dict(timer_wrap=False), dict(jetson_arm64_native_match=False), dict(board_id=0x83),
                   dict(hardware_approved=True), dict(physical_tx_frames=1), dict(actuator_support_verified=True)):
        with pytest.raises(ValueError):
            drive_evidence(dict(data, **change), "a"*64, 2)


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


def live_report(folder, groups):
    checks = dict(checks=25, watchdog_ms=120, hardware_approved=False, simulation_only=True, tx_frames=0)
    for target in ("native", "sanitized", "l3-observer"):
        (folder/(target+".stream.json")).write_text(json.dumps(checks))
    terminal = dict(board="L3", simulation_only=True, hardware_approved=False, tx_frames=0,
                    motion_allowed=False, restart_allowed=False, body_support="UNKNOWN", bus_mv=None,
                    estop=None, contactor_closed=None, event="REJECT", reason="TIMEOUT", valid=False,
                    complete=groups)
    return dict(stream_checks=checks, stream=dict(groups=groups, matched_axes=12*groups, terminal=terminal,
                stale_session_rejected=True, silent_us_from_last_write=120_050, silent_us_after_last_frame=119_990))


@pytest.mark.parametrize("steps, groups", [(1, 1), (2, 2), (25, 25), (1562, 25)])
def test_stream_recording_length(tmp_path, steps, groups):
    stream_evidence(tmp_path, live_report(tmp_path, groups), steps)
    with pytest.raises(ValueError):
        stream_evidence(tmp_path, live_report(tmp_path, 3), steps)


@pytest.mark.parametrize("change", [
    dict(groups=True), dict(matched_axes=24), dict(stale_session_rejected=1), dict(stale_session_rejected=False),
    dict(silent_us_from_last_write=119_999), dict(silent_us_from_last_write=3_000_001),
    dict(silent_us_after_last_frame=-1), dict(silent_us_after_last_frame=120_051),
    dict(silent_us_after_last_frame=False), dict(silent_us_from_last_write=120_050.0),
])
def test_stream_tampering(tmp_path, change):
    report = live_report(tmp_path, 1)
    report["stream"].update(change)
    with pytest.raises(ValueError):
        stream_evidence(tmp_path, report, 1)


@pytest.mark.parametrize("change", [
    dict(event="END"), dict(reason="EOF"), dict(valid=True), dict(complete=0), dict(axes=[]),
    dict(restart_allowed=True), dict(motion_allowed=True), dict(tx_frames=False), dict(hardware_approved=True),
    dict(estop=False), dict(body_support="SUPPORTED"),
])
def test_stream_terminal_tampering(tmp_path, change):
    report = live_report(tmp_path, 1)
    report["stream"]["terminal"].update(change)
    with pytest.raises(ValueError):
        stream_evidence(tmp_path, report, 1)


@pytest.mark.parametrize("change", [
    dict(checks=24), dict(checks=25.0), dict(watchdog_ms=121), dict(simulation_only=1),
    dict(hardware_approved=True), dict(tx_frames=False),
])
def test_consistently_unsafe_builds(tmp_path, change):
    report = live_report(tmp_path, 1)
    report["stream_checks"].update(change)
    for path in tmp_path.glob("*.stream.json"):
        path.write_text(json.dumps(report["stream_checks"]))
    with pytest.raises(ValueError):
        stream_evidence(tmp_path, report, 1)


@pytest.mark.parametrize("target", ["native", "sanitized", "l3-observer"])
def test_mixed_stream_builds(tmp_path, target):
    report = live_report(tmp_path, 1)
    (tmp_path/(target+".stream.json")).write_text(json.dumps(dict(report["stream_checks"], checks=26)))
    with pytest.raises(ValueError):
        stream_evidence(tmp_path, report, 1)
