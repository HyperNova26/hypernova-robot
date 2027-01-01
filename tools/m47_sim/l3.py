# SPDX-License-Identifier: Apache-2.0
"""Require the optional L3 observer to consume this run's actual GO feedback."""
import gzip
from pathlib import Path
import sys

from m41_sim.safety import require
from m46_sim.m46_capture import compare, extract
from m47_sim.records import equal, loads, read

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/"runtime/jetson"))
from l3_run import MODE, check, digest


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
    return dict(source="l3/summary.json", manifest_sha256=report["manifest_sha256"],
                matched_axes=steps*12, if12_frames=steps*5, tx_frames=0, final_valid=False)


def observations(rows, steps):
    require(steps > 0 and len(rows) == steps+1 and rows[-1]["event"] == "END" and rows[-1]["reason"] == "EOF"
            and rows[-1]["valid"] is False and "axes" not in rows[-1] and rows[-1]["complete"] == steps
            and all(r["simulation_only"] is True and r["hardware_approved"] is False and r["board"] == "L3"
                    and type(r["tx_frames"]) is int and r["tx_frames"] == 0
                    and r["motion_allowed"] is False and r["restart_allowed"] is False
                    and r["body_support"] == "UNKNOWN" and r["bus_mv"] is r["estop"] is r["contactor_closed"] is None
                    for r in rows), "L3 unsafe or stale observation")
