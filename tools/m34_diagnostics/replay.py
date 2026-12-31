#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Replay audited, local M31 and M32 SIM captures through the operator diagnostic model.

This is a read-only check of the diagnostic boundary, not a replacement for
m31_verify.py or m32_audit.py. No ROS, device, network or control endpoint.
"""
import argparse
from collections import Counter
from contextlib import closing
from copy import deepcopy
import gzip
import hashlib
import json
from pathlib import Path
import sqlite3
import struct
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/"ros_pkgs/hn_gateway"), str(ROOT/"firmware/hn_control/test")]
from hn_gateway.diagnostics import EVENT, FaultHistory
from m23_wire_audit import _if12, audit


def check(value, reason):
    if not value:
        raise ValueError(reason)


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def read_bus(folder):
    with gzip.open(folder/"bus.jsonl.gz", "rt") as stream:
        return [json.loads(row) for row in stream]


def journal(rows, run_id, board):
    reports = [r for r in rows if r["op"] == "report"]
    good, withdrawn = reports[-2:]
    check(good["valid"] is True and good["stop"] == 0 and not withdrawn["valid"]
          and withdrawn["stop"] and good["us"] < withdrawn["us"], "invalid host feedback withdrawal")
    status, *feedback = good["if12"]
    number = len(reports)-1
    stamp, accepted, confirmed = struct.unpack_from("<III", _if12(status, board, 0x20, 0, number))
    check(len(feedback) == 4 and (stamp, accepted, confirmed) ==
          (good["us"]//1000, good["accepted"], good["confirmed"]), "wrong last valid IF-12 STATUS")
    for leg, frame in enumerate(feedback):
        axes = _if12(frame, board, 0x21, leg, number)
        check(axes[34:] == b"\x07\x00" and struct.unpack_from("<I", axes)[0] == good["sample_ms"],
              "missing leg or wrong IF-12 feedback time")
    return FaultHistory(run_id, board, good)


def check_observer(session):
    metrics, obs = session["metrics"], session["observer"]
    check(obs["ok"] and obs["fault_latched"] and not any(obs[k] for k in
          ("early", "old", "automatic", "eligible", "repeat", "rebound")), "restart after latched fault")
    check(obs["state"] in ("UNSAFE", "SUPPORTED")
          and metrics["supported_stop"] == (obs["state"] == "SUPPORTED")
          and not (metrics["supported_stop"] and
                   (metrics["trunk_contact"] or metrics["self_contact"] or metrics["outside_command_steps"])),
          "inconsistent SIM-only support")
    return dict(source="SIM_OBSERVER", state=obs["state"], passive_model=bool(session.get("passive")),
                restart_allowed=False, accepted=obs["accepted"], confirmed=obs["confirmed"],
                brake_axes=obs["brake_answered"].bit_count())


def m31_history(session, rows, board, run_id):
    history = journal(rows, run_id, board)
    observer = check_observer(session)
    final = session["final"]
    stamp = session["event_us"]+5_000_000
    check(rows[-1]["op"] == "begin" and not rows[-1]["ok"] and not rows[-1]["if12"]
          and rows[-1]["us"] == stamp and rows[-2]["op"] == "send" and not rows[-2]["tx"],
          "missing rejection at attempted restart")
    first = next(row for row in rows if row["stop"])
    check(first["us"] == session["tripped_us"] and first["stop"] == final["stop"]
          and all(final[k] == session["observer"][k] for k in
                  ("accepted", "confirmed", "stop", "detail", "failed_slot", "brake_sent",
                   "brake_answered", "brake_failed")), "board and stop observation disagree")
    if session["fault"] == "support":
        check(first["op"] == "bus_off" and first["can_fault"] == 1
              and rows[-4] == dict(final, op="support", us=stamp, args=[])
              and final["completed"] == 250 and final["local_answered"] == 4095
              and all(not r.get("if12") for r in rows if r["us"] >= first["us"]),
              "CAN outage exposed local history or lost local response")
        # Recovery here means a later comparison with the recorder, never
        # the delivery of a live IF-12 frame over the disconnected CAN link.
        lost = history.lost(run_id, board, first["us"])
        check(all(lost[k] is None for k in ("confirmed", "accepted", "axes", "brake_axes", "silent_legs"))
              and lost["support"] == "UNKNOWN" and not lost["restart_allowed"], "false outage certainty")
        return [lost, history.observe(run_id, board, stamp, final, observer)]
    initial, done, last = (r for r in rows if r["op"] == "partial")
    slot = session["slot"]
    fault = session["fault"]
    mask = (7 if fault == "leg" else 1) << slot
    check(fault in ("slot", "leg", "motor") and slot == final["failed_slot"]
          and not initial["complete"] and not initial["silent_legs"] and initial["affected"] == 1 << slot
          and done == dict(final, op="partial", us=session["brake_done_us"], args=[])
          and last == dict(final, op="partial", us=stamp, args=[])
          and final["affected"] == mask and final["motor_errors"] == (mask if fault == "motor" else 0)
          and final["brake_timeout"] == (0 if fault == "motor" else mask)
          and final["silent_legs"] == (1 << (slot//3) if fault == "leg" else 0),
          "board diagnosis or affected limb mismatch")
    pending = history.observe(run_id, board, done["us"], final, dict(observer, state="PENDING"))
    return [pending, history.observe(run_id, board, stamp, last, observer)]


def m31_cases(root):
    summary = load(root/"summary.json")
    check(summary["simulation_only"] and summary["robots"] == 1 and not summary["physical_stop_approved"]
          and not summary["hardware_approved"] and not summary["policy_approved"], "not an M31 SIM audit")
    boards = summary["boards"]
    check(set(boards) == {"PCBA", "R7"} and set(boards["PCBA"]) == set(boards["R7"])
          and len(boards["R7"]) == 56, "incomplete board matrix")
    totals = Counter()
    for board, cases in boards.items():
        for name, reference in sorted(cases.items()):
            check(name.isascii() and name.replace("_", "").isalnum(), "invalid case name")
            folder = root/board/name
            digests = {p: sha(folder/p) for p in ("session.json", "physics.npz", "bus.jsonl.gz")}
            session = load(folder/"session.json")
            check(dict(session, sha256=digests) == reference, "M31 recording changed")
            # M31 has board trial IDs and no patrol run. Namespace them so
            # they can never be merged into the live M32 inspection history.
            run_id = f"m31/{board}/{name}"
            events = m31_history(session, read_bus(folder), board, run_id)
            end = events[-1]
            totals[session["fault"]] += 1
            totals[end["support"]] += 1
            yield dict(run_id=run_id, scope="M31_BOARD_REPLAY", events=events, hashes=digests)
    check(totals == dict(motor=48, leg=16, slot=16, support=32, UNSAFE=40, SUPPORTED=72),
          "M31 matrix outcomes changed")


def check_live(folder, trial, events, ticks, epoch):
    """Match the public console samples and report to the closed SQLite event store."""
    database = folder/"patrol.db"
    wal = folder/"patrol.db-wal"
    check(database.is_file() and not (wal.exists() and wal.stat().st_size), "uncheckpointed mission store")
    with closing(sqlite3.connect(database.resolve().as_uri()+"?mode=ro&immutable=1", uri=True)) as db:
        db.row_factory = sqlite3.Row
        persisted = [dict(row) for row in db.execute("SELECT * FROM events WHERE kind=? ORDER BY id", (EVENT,))]
    for item in persisted:
        item["detail"] = json.loads(item["detail"])
    reported = [e for e in trial["reports"][0]["events"] if e["kind"] == EVENT]
    check(persisted == reported and [e["detail"] for e in reported] == events,
          "persisted board diagnostics differ from report")
    seen = 0
    for sample in trial["samples"]:
        step = round(sample["nav"]["clock_s"]*50)
        check(0 < step <= len(ticks) and "diagnostics" in sample, "missing web sample")
        current = next((event for event in reversed(events) if event["observed_us"] <= epoch+step*20_000), None)
        check(sample["diagnostics"] == current and sample["stop_observation"] == ticks[step-1].get("stop_observation"),
              "operator diagnostic disagrees with sampled state")
        if current:
            check(sample["run_id"] == current["run_id"] and not sample["motion_stopped"],
                  "diagnostic attached to another run or marked stopped")
            seen += 1
    check(seen and trial["samples"][-1]["diagnostics"] == events[-1], "missing operator terminal verdict")
    return dict(database_sha256=sha(database), samples=seen, event_ids=[e["id"] for e in persisted])


def negative_controls(folder, trial, events, ticks, epoch):
    """Corrupt copies only. The held run, its observer and its DB must agree."""
    rejected = []
    for key in ("brake_axes", "support", "restart_allowed", "last_valid_ms", "run_id", "motion", "event"):
        copy = deepcopy(trial)
        sample = copy["samples"][-1]
        changes = dict(brake_axes=11, support="SUPPORTED", restart_allowed=True,
                       last_valid_ms=sample["diagnostics"]["last_valid_ms"]+1, run_id="unrelated")
        if key == "event":
            saved = [e for e in copy["reports"][0]["events"] if e["kind"] == EVENT]
            saved[-1]["detail"]["axes"] = ["FL_hip"]
        elif key == "motion":
            sample["motion_stopped"] = True
        else:
            sample["diagnostics"][key] = changes[key]
        try:
            check_live(folder, copy, events, ticks, epoch)
        except ValueError:
            rejected.append(key)
        else:
            raise ValueError("accepted altered diagnostic "+key)
    return rejected


def crc_case(folder, require_live):
    audit_result = load(folder/"audit.json")
    trial = load(folder/"m32.json")
    report, = trial["reports"]
    run = report["run"]
    run_id, board = run["id"], audit_result["board"]
    check(audit_result["case"] == trial["case"] == "crc" and audit_result["run_ids"] == [run_id]
          and audit_result["simulation_only"] and not audit_result["hardware_approved"]
          and not audit_result["policy_approved"] and board == "R7" and trial["passed"]
          and run["status"] == "HELD" and run["reason"] == "MOTOR_CRC"
          and run["provenance"]["mode"] == trial["mode"] == "SIM"
          and run["provenance"]["firmware"] == "hn_control-R7-SIM"
          and trial["denied"] == trial["denied_after_observation"] == "SIM_RESTART_REQUIRED"
          and all(e["run_id"] == run_id for e in report["events"]), "wrong CRC trial or restart granted")
    bus = read_bus(folder)
    check(audit(bus, board, "crc") == audit_result["wire"], "IF-12 or GO replay mismatch")
    observer = check_observer(audit_result)
    history = journal(bus, run_id, board)
    status = bus[-1]
    check(status["brake_answered"] == 4095 and status["failed_slot"] == 11
          and observer["state"] == "UNSAFE" and audit_result["metrics"]["trunk_contact"],
          "brake response incorrectly treated as support")
    with (folder/"ticks.jsonl").open() as f:
        ticks = list(map(json.loads, f))
    events = []
    first = audit_result["stop_step"]
    check(len(ticks) == audit_result["steps"] and first == status["accepted"] and first > 1,
          "invalid fault interval")
    for step, tick in enumerate(ticks, start=1):
        obs = tick.get("stop_observation")
        check(tick["step"] == step and bool(obs) == (step >= first), "lost or premature stop observation")
        if not obs:
            continue
        # The corrupt reply arrives *during* the last accepted movement.
        # No later interval may receive a nonzero command.
        check(tick["intent"]["run"] == run_id and tick["physics"]["fault"] == "MOTOR_CRC"
              and any(tick["applied"]) == (step == first) and tick["physics"]["feedback_axes"] == 0
              and not tick["physics"]["stopped"] and obs == dict(observer, state=obs["state"]),
              "telemetry or command after CRC error")
        if not events or obs["state"] != events[-1]["support"]:
            events.append(history.observe(run_id, board, bus[0]["us"]+2000+step*20_000, status, obs))
    check([e["support"] for e in events] == ["PENDING", "UNSAFE"], "missing stop transition")
    recorded = [e["detail"] for e in report["events"] if e["kind"] == EVENT]
    if require_live or recorded:
        check(recorded == events, "stored board diagnostics do not match SIM history")
    live = None
    if require_live:
        epoch = bus[0]["us"]+2000
        live = check_live(folder, trial, events, ticks, epoch)
        live["rejected_mutations"] = negative_controls(folder, trial, events, ticks, epoch)
    return dict(run_id=run_id, scope="M32_PATROL", events=events, live_history_verified=bool(live), live=live,
                hashes={n: sha(folder/n) for n in ("m32.json", "audit.json", "ticks.jsonl", "physics.npz",
                                                   "bus.jsonl.gz", "bundle.json")})


def main(args):
    cases = list(m31_cases(args.m31))
    crc = crc_case(args.crc, args.require_live)
    result = dict(simulation_only=True, hardware_approved=False, policy_approved=False,
                  physical_stop_approved=False, restart_allowed=False, diagnostic_check_passed=True,
                  real_trials=0, m31_cases=len(cases), can_outages=32, unsafe_cases=40, crc=crc,
                  m31_summary_sha256=sha(args.m31/"summary.json"), runs=cases)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output/"diagnostics.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    print("PASS M34 SIM diagnostics, 112 M31 records, 32 CAN outages, 40 unsupported partial stops,",
          "CRC", crc["run_id"], "12/12 brakes, UNSAFE, restart denied, live history", crc["live_history_verified"])


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for name in ("m31", "crc", "output"):
        cli.add_argument("--"+name, type=Path, required=True)
    cli.add_argument("--require-live", action="store_true", help="Require BOARD_DIAGNOSTIC events in M32 capture")
    main(cli.parse_args())
