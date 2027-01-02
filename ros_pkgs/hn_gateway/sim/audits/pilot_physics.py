# SPDX-License-Identifier: Apache-2.0
"""Replay the web SIM with a fresh C process and an independently stepped free body."""
import gzip
import json
import math

import numpy as np

from hn_patrol.control import keyboard, state_window
from hn_patrol.perception import Perception
from audits.mission_audit import Pack, handoff
from sim_models.pilot_camera import LIFETIME_MS, PERIOD
from sim_models.sensor_plant import dock_prior
from sim_records.sensor_replay import _vector, check


def _owners(trial):
    report, case = trial["report"], trial["case"]
    runs = [e["detail"] for e in report["events"] if e["kind"] == "NAV2" and e["detail"]["event"] == "FollowPath"]
    expected = [("W1", 1)] if case == "disconnect" else [("W1", 1), ("W1", 2), ("HOME", 2)]
    check([(g["name"], g["identity"][2]) for g in runs] == expected, "incorrect Nav2 owners")
    auto = {g["generation"]: (g["identity"], g["name"]) for g in runs}
    manual = {k["generation"]: k for k in trial["keys"]}
    keys = "WSADZX" if case == "pilot" else "W"
    check(len(runs) == len(auto) and len(manual) == len(trial["keys"]) and not set(auto).intersection(manual)
          and [k["key"] for k in manual.values()] == ["Key"+key for key in keys], "wrong control owners")
    previous = 0
    for k in manual.values():
        check(previous < k["start"] < k["end"] and k["stale"] == "TELEOP_GENERATION", "key release history")
        previous = k["end"]
    return auto, manual


def check_view(row, exposures, receipts):
    """Validate the actual operator ticket against an earlier exposure and its expiry."""
    now = row["lease"][0]
    frame, deadline = row["viewed"]
    # Only loopback tests use this cross-process monotonic clock comparison.
    # Rendering an image in the simulator is insufficient to prove receipt.
    received = receipts.get((row["manual"], frame))
    check(frame in exposures and received is not None and exposures[frame] <= received/1e6 <= now
          and deadline == exposures[frame]+LIFETIME_MS
          and now+23 < deadline and row["limit_ms"] <= row["manual_until_ms"] <= deadline,
          "unobserved or expired optical frame")
    return deadline - row["window_ns"]/1e6


def _manual(row, before, key, exposures, receipts):
    margin = check_view(row, exposures, receipts)
    cmd, intent = _vector(row["applied"]), row["intent"]
    now, issued, expires = _vector(row["lease"])
    check(before["ready"] and not before["latched"] and not before["reason"] and before["speed_scale"] == 1.
          and intent["connected"] and not intent["canceling"] and intent["phase"] == intent["queue"] == "HELD"
          and not intent["selected"] and not intent["goal"] and intent["attempt"] == 1
          and 0 < row["generation"] == row["manual"] == intent["generation"]
          and 0 < issued <= now < expires and 0 < expires-issued <= 80, "invalid teleoperation lease")
    pressed, body = keyboard(key["key"], deadman=True)
    check(pressed and list(body) == row["manual_candidate"] and cmd == row["authorized"]
          and all(math.isclose(a, b, abs_tol=1e-6) for a, b in zip(body, cmd)),
          "operator key differs from guard decision")
    return margin


def _movements(rows, keys, case):
    from control_trials.direction_check import check_direction

    out = []
    for gen, k in keys.items():
        start, end = [round(k[field]*50) for field in ("start", "end")]
        check(0 < start < end <= len(rows), "key outside recorded interval")
        first, last = rows[start-1], rows[end-1]
        check(first["stopped"] and last["stopped"] and not first["manual"] and not last["manual"],
              "unconfirmed stop before or after manual input")
        moved = [r for r in rows[start:end] if any(r["applied"])]
        check(moved and all(r["manual"] == gen for r in moved), "unowned movement during handoff")
        x, y, heading = first["truth"]
        a, b, yaw = last["truth"]
        c, s = math.cos(heading), math.sin(heading)
        delta = [c*(a-x)+s*(b-y), c*(b-y)-s*(a-x), math.remainder(yaw-heading, math.tau)]
        letter = k["key"][-1]
        if case == "pilot":
            check_direction(letter, delta)
        else:
            # Video loss intentionally terminates this press during the first stride.
            check(letter == "W" and delta[0] > .025 and abs(delta[1]) < .08 and abs(delta[2]) < .25,
                  "no physical forward response before loss")
        out.append(dict(key=letter, generation=gen, moving_steps=len(moved), first_step=moved[0]["step"],
                        last_step=moved[-1]["step"], stopped_step=end, stopped_delta=delta))
    return out


def verify_physics(folder, root, data, binary, trial, campus):
    from gait_assets import SCENE
    from sim_models.integrated_plant import PhysicalSensors, source
    from motor_audit import metrics
    from motor_loop import bridge
    from wire_audit import audit
    from stop_scenario import Scenario, observer_input
    from drive_loop import BOARD, Drive
    from omni_gait import OmniTrot

    case, report = trial["case"], trial["report"]
    run = report["run"]
    check(case in ("pilot", "freeze", "disconnect") and trial["passed"] and
          json.loads((folder/"source.json").read_text()) == source(root, data), "invalid physical SIM")
    auto, manual = _owners(trial)
    receipts = {}
    for poll in trial["polls"]:
        if poll["generation"] in manual and poll["run"] == run["id"]:
            receipts.setdefault((poll["generation"], poll["camera"]), poll["end"])
    with gzip.open(folder/"bus.jsonl.gz", "rt") as f:
        wire = [json.loads(line) for line in f]
    counts = audit(wire, BOARD, "nominal")
    with (folder/"ticks.jsonl").open() as f:
        rows = [json.loads(line) for line in f]
    motions = _movements(rows, manual, case)
    first_key = motions[0]["first_step"]
    sensor = PhysicalSensors(campus, case)
    estimator = Perception(campus, dock_prior(campus), bidirectional=True)
    pack = Pack(case, [run["id"]], None)
    instrumented, errors, margins, seen, exposures = [], [], [], {}, {}
    previous, prior = campus.station, None
    stop = resumed = lost = reconnected = None
    clock = gen = scans = moved = pressed = reverse = frame = viewed = 0
    with bridge(binary, BOARD, instrumented) as call:
        drive = Drive(root, data/SCENE, campus.station, call, policy=OmniTrot())
        for step, row in enumerate(rows, 1):
            intent, cmd, t = row["intent"], _vector(row["applied"]), step/50
            before = estimator.status(t)
            check(row["step"] == step and before == row["before"]
                  and (not prior or row["window_ns"] > prior["window_ns"]), "missing or stale control interval")
            check(not row["charge_id"] and not row["charging"] and not row["docked"] and row["station_available"]
                  and row["closed_cell"] is None, "unexpected charger or station fault")
            if intent:
                now = row["lease"][0]
                check(now > clock and intent["generation"] >= gen, "SIM clock or session rollback")
                clock, gen = now, intent["generation"]
                if pressed and not intent["connected"] and not lost:
                    lost = step
                elif lost and intent["connected"] and not reconnected:
                    reconnected = step
                if intent["run"]:
                    check(intent["run"] == run["id"] and row["item"] == run["item_id"], "foreign mission")
                if intent["attempt"] == 2 and not resumed:
                    check(case != "disconnect" and pressed and prior["stopped"] and not prior["manual"]
                          and prior["intent"]["phase"] == "HELD" and intent["queue"] == "ARMED"
                          and step > motions[-1]["stopped_step"], "unsafe return to auto")
                    resumed = step
            else:
                check(not clock, "driver disappeared")
            owner = row["manual"]
            if owner:
                check(owner in manual and not resumed and manual[owner]["start"] < t <= manual[owner]["end"]
                      and intent["phase"] == "HELD" and intent["run"] == run["id"], "undeclared control owner")
                if owner != prior["manual"]:
                    check(not prior["manual"] and prior["stopped"], "manual entry before support")
            veto = False
            if any(cmd):
                use, limit = row["window_ns"], row["limit_ms"]
                check(not stop and not row["terminal"] and intent and intent["run"] == run["id"]
                      and row["authority"] == "ACTIVE" and row["guard"] == "READY"
                      and clock <= use/1e6 and state_window(row["source_ms"], use)
                      and limit <= min(row["lease"][2], intent["deadline_ms"])
                      and 23 <= row["ttl_ms"] == min(40, limit-math.ceil(use/1e6)), "expired or unguarded motion")
                if owner:
                    margins.append(_manual(row, before, manual[owner], exposures, receipts))
                    check(row["viewed"][0] >= viewed, "optical input rollback")
                    viewed = row["viewed"][0]
                    pressed += 1
                else:
                    handoff(row, before, auto, seen, 2 if resumed else 1, None)
                    reverse += int(cmd[0] < 0)
                moved += 1
            else:
                check(row["ttl_ms"] == 40, "invalid standing lease")
                if row["limit_ms"]:
                    # The original press can outlive the last complete
                    # control interval but cannot be renewed by the receiver.
                    check(case == "disconnect" and owner and any(row["authorized"])
                          and row["limit_ms"] <= min(row["lease"][2], intent["deadline_ms"], row["manual_until_ms"])
                          and row["limit_ms"]-math.ceil(row["window_ns"]/1e6) < 23, "unexplained motion veto")
                    veto = True
            check(row["terminal"] == bool(drive.first and (veto or not intent["connected"])), "terminal lock mismatch")
            drive.step(tuple(cmd), row["generation"], row["terminal"], row["ttl_ms"], before["speed_scale"],
                       manual=bool(owner))
            check(not drive.fault and drive.status() == row["physics"] and list(drive.command) == cmd
                  and row.get("stop_observation") == drive.stop_observation(), "drive or feedback mismatch")
            check(not row["stopped"] or (drive.still and row["guard_stopped"]), "false stop confirmation")
            if drive.event and not stop:
                stop = step
                check(pressed and (intent["phase"] == "HELD" if case == "disconnect" else not intent["run"]),
                      "premature shutdown")
            twist, scan = sensor.read(drive)
            check(row["twist"] == list(twist) and row["scan"] == (None if scan is None else scan.tolist())
                  and row["truth"] == sensor.pose.tolist() and row["pedestrian"] is None, "sensor replay mismatch")
            scans += int(scan is not None)
            pose = estimator.measure(t, twist, scan)
            check(row["estimated"] == pose and row["sensors"] == estimator.status(t)
                  and not row["sensors"]["latched"], "localization mismatch")
            xy = row["truth"][:2]
            check(campus.free(*xy) and campus._clear(previous, xy) and campus.free(*pose[:2]), "outside roadway")
            errors.append(math.dist(pose[:2], xy))
            pack.tick(row, prior, math.dist(campus.station, xy))
            # The exposure is generated after integration and cannot authorize this tick.
            freeze = case == "freeze" and 28 <= step-first_key < 88
            if step % PERIOD == 0 and not freeze:
                check(row["camera_ms"] >= row["window_ns"]//1_000_000
                      and row["camera_ms"] > exposures.get(frame, 0), "invalid capture clock")
                exposures[step] = row["camera_ms"]
                frame = step
            check(row["camera_step"] == (frame or None) and row["camera_ms"] == exposures.get(frame, 0),
                  "missing or fabricated exposure")
            prior, previous = row, xy

        check(scans and stop and drive.still and rows[-1]["stopped"] and drive.now-drive.event >= 5_000_000,
              "incomplete final stop observation")
        check(instrumented == wire and counts["completed"] == drive.seq == len(rows)
              and counts["reports"] == drive.seq+1 and counts["go_replies"] == 12*drive.seq
              and list(seen) == list(auto) and pressed == sum(k["moving_steps"] for k in motions),
              "incomplete or altered IF-12/GO trace")
        pack.check_reports([report])
        trace = drive.world.trace()
        with np.load(folder/"physics.npz", allow_pickle=False) as recorded:
            check(set(recorded.files) == set(trace) and all(np.array_equal(recorded[k], v)
                  for k, v in trace.items()), "physical state replay mismatch")
        # Use the exact first 5 s for the C monitor. Evaluate all later samples
        # independently, including the attempted reconnect after link loss.
        end = int(np.searchsorted(trace["us"], drive.event+5_000_000, side="right"))
        window = {k: v[:end] for k, v in trace.items() if k not in ("initial", "deliveries")}
        check(call("tick", drive.now)["ok"], "final tick")
        outcome = call("assess", drive.now, observer_input(window, drive.event, drive.halt, Scenario()))
    stats = metrics(trace, drive.event, drive.world.targets)
    check(outcome["ok"] and outcome["samples"] == 4001 and outcome["state"] == "SUPPORTED"
          and stats["supported_stop"] and not outcome["fault_latched"], "failed terminal support")
    endpoint = math.dist(previous, campus.station)
    check((case == "disconnect" and not resumed and lost and reconnected and stop <= lost < reconnected
           and trial["denied"] == "SIM_RESTART_REQUIRED")
          or (case != "disconnect" and not reconnected and resumed and reverse and endpoint <= .2),
          "invalid return or restart")
    rms = math.sqrt(sum(x*x for x in errors)/len(errors))
    check(rms <= .1 and max(errors) <= .15, "position error")
    return dict(steps=len(rows), moving_steps=moved, manual_steps=pressed, motions=motions, scans=scans,
                resumed_step=resumed, stop_step=stop, endpoint_m=endpoint, rms_position_m=rms,
                max_position_m=max(errors), wire=counts, metrics=stats, observer=outcome,
                exposures=len(exposures), min_view_remaining_ms=min(margins), final_soc=pack.soc,
                disconnected_step=lost, reconnected_step=reconnected)
