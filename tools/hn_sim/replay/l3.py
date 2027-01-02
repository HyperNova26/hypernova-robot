# SPDX-License-Identifier: Apache-2.0
"""Bind both isolated L3 images to the same recorded 12-axis patrol."""
import gzip
from pathlib import Path
import sys

from hn_sim.acceptance.safety import require
from hn_sim.l3.capture import compare, extract
from hn_sim.replay.records import equal, loads, read

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/"runtime/jetson"))
from l3_run import MODE, check, digest


DRIVE_CASES = {"nominal", "handover", "bus_off", "range", "jump", "silence", "crc", "estop", "rail",
               "watchdog", "safety_stale", "host_silent", "bad_target", "expired_grant", "wrong_session",
               "bad_ack", "bad_feedback", "jump_feedback", "partial_command", "observer_command"}


def drive_evidence(report, source, steps):
    """A command replay may only establish byte equivalence of the virtual path."""
    cases, visits = report["cases"], report["visits"]
    require(type(steps) is int and steps > 0 and isinstance(cases, list)
            and len(cases) == len(DRIVE_CASES) and set(cases) == DRIVE_CASES
            and isinstance(visits, dict) and all(type(n) is int and n > 0 for n in visits.values())
            and all(visits.get(k, 0) >= 12*steps for k in ("hn_board_rx", "go_m8010_encode", "go_m8010_decode"))
            and visits.get("hn_control_begin", 0) >= steps and visits.get("hn_control_brake", 0) > 0
            and equal(report, dict(simulation_only=True, hardware_approved=False, flashable=False,
                actuator_support_verified=False, physical_tx_frames=0, board_id=0x84, config=0x4c335301,
                timer_wrap=True, jetson_arm64_native_match=True, cases=cases, visits=visits,
                recorded_rounds=steps, recorded_motor_commands=12*steps, source_sha256=source)),
            "L3 virtual drive incomplete or different from the observer trace")
    return dict(source="l3/drive/report.json", cases=len(cases), matched_commands=12*steps, physical_tx_frames=0)


def stream_evidence(jetson, report, steps):
    """Cross-check the three reader builds and the silent, still-open SIM pipe."""
    checks, probe = report.get("stream_checks"), report.get("stream")
    require(type(steps) is int and steps > 0 and isinstance(checks, dict) and isinstance(probe, dict),
            "missing L3 stream evidence")
    cases = checks.get("checks")
    require(type(cases) is int and cases >= 25 and equal(checks, dict(checks=cases, watchdog_ms=120,
            simulation_only=True, hardware_approved=False, tx_frames=0))
            and all(equal(read(jetson/(target+".stream.json")), checks)
                    for target in ("native", "sanitized", "l3-observer")), "L3 stream checks differ")
    groups = min(25, steps)
    terminal = dict(board="L3", simulation_only=True, hardware_approved=False, tx_frames=0,
                    motion_allowed=False, restart_allowed=False, body_support="UNKNOWN", bus_mv=None,
                    estop=None, contactor_closed=None, event="REJECT", reason="TIMEOUT", valid=False,
                    complete=groups)
    # The watchdog starts at STATUS, before the last leg frame completes.
    written, received = probe.get("silent_us_from_last_write"), probe.get("silent_us_after_last_frame")
    require(type(written) is type(received) is int and 120_000 <= written <= 3_000_000
            and 0 <= received <= written and equal(probe, dict(groups=groups, matched_axes=12*groups,
                silent_us_from_last_write=written, silent_us_after_last_frame=received,
                terminal=terminal, stale_session_rejected=True)), "invalid L3 stream timeout")


def verify(folder, bus, steps):
    report = read(folder/"summary.json")
    chain = read(folder/"chain.json")
    require(equal(report, dict(chain, checks_passed=True, topic="/sim/l3/diagnostics",
                               rmw="rmw_fastrtps_cpp", diagnostic_rows=4, diagnostics_cpu="host",
                               final_event="END", final_valid=False, body_support="UNKNOWN"))
            and equal({k: report[k] for k in MODE}, MODE)
            and report["native_match"] is True and report["reset_verified"] is True
            and report["observer_checks"] >= 84 and report["mcu_rejections"] >= 26
            and report["disturbed_streams"] >= 14 and report["damaged_files_rejected"] == 6, "L3 checks")
    stream_evidence(folder/"jetson", report, steps)
    manifest = check(folder/"L3", report["manifest_sha256"])
    require(report["session"] == manifest["session"] == [123, 456, 1]
            and manifest["files"]["stm32-sim.elf"] == digest(folder/"arm/l3-observer.elf")
            and manifest["files"]["board.json"] == digest(folder/"pins/l3.json"), "mixed L3 builds")
    go, frames = folder/"recorded.go", folder/"recorded.canfd"
    require(steps > 0 and equal(report["recorded"], dict(groups=steps, matched_axes=12*steps,
            if12_frames=5*steps, source_sha256=digest(bus), raw_go_sha256=digest(go),
            capture_sha256=digest(frames))), "different L3 recording")
    with gzip.open(bus, "rb") as stream:
        raw = extract(map(loads, stream))
    require(raw == go.read_bytes(), "L3 raw feedback differs")
    with (folder/"recorded.jsonl").open("rb") as stream:
        rows = list(map(loads, stream))
    observations(rows, steps)
    compare(raw, frames.read_bytes(), rows[:-1])
    drive = drive_evidence(read(folder/"drive/report.json"), digest(bus), steps)
    return dict(source="l3/summary.json", manifest_sha256=report["manifest_sha256"], virtual_drive=drive,
                matched_axes=steps*12, if12_frames=steps*5, tx_frames=0, final_valid=False)


def observations(rows, steps):
    require(steps > 0 and len(rows) == steps+1 and rows[-1]["event"] == "END" and rows[-1]["reason"] == "EOF"
            and rows[-1]["valid"] is False and "axes" not in rows[-1] and rows[-1]["complete"] == steps
            and all(r["simulation_only"] is True and r["hardware_approved"] is False and r["board"] == "L3"
                    and type(r["tx_frames"]) is int and r["tx_frames"] == 0
                    and r["motion_allowed"] is False and r["restart_allowed"] is False
                    and r["body_support"] == "UNKNOWN" and r["bus_mv"] is r["estop"] is r["contactor_closed"] is None
                    for r in rows), "L3 unsafe or stale observation")
