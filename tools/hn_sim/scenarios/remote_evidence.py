# SPDX-License-Identifier: Apache-2.0
"""Bind WSS observations to the recorded boot, database, video and 12-axis stop."""
import math
import sqlite3
import subprocess
from contextlib import closing

from hn_sim.acceptance.safety import require
from hn_sim.replay.manifest import sha
from hn_sim.replay.records import equal, loads, read
from hn_sim.scenarios.soak_monitor import trial


def positive(n):
    return type(n) is int and n > 0


def link(data, case, runs, fault=None):
    calls = data["calls"]
    require(data["mode"] == "SIM" and data["transport"] == "WSS" and data["passed"] is True
            and data["case"] == case and data["runs"] == runs and data.get("fault") == fault
            and type(data["store_id"]) is str and len(data["store_id"]) == 32
            and all(positive(data[k]) for k in ("rx_bytes", "tx_bytes"))
            and all(type(data[k]) in (int, float) and 0 < data[k] < math.inf for k in ("max_rpc_ms", "elapsed_s"))
            and all(positive(calls.get(k)) for k in ("state", "heartbeat", "command", "report", "claim", "release"))
            and calls["claim"] == (2 if fault else 1) and calls["report"] >= len(runs),
            "invalid WSS session")
    return {k: data[k] for k in ("calls", "tx_bytes", "rx_bytes", "max_rpc_ms", "elapsed_s", "runs")}


def check_clip(folder, meta, store, run):
    events = read(folder/"m36.json")["reports"][0]["events"]
    incidents = [e for e in events if e["kind"] == "INCIDENT"]
    require(len(incidents) == 1, "missing or duplicate patrol incident")
    event = incidents[0]
    video = folder/"incident.webm"
    require(meta["source"] == "SIM" and meta["kind"] == "INCIDENT" and meta["store_id"] == store
            and meta["run_id"] == run == event["run_id"] and meta["at"] == event["at"]
            and positive(meta["event_id"]) and meta["event_id"] == event["id"]
            and meta["sha256"] == sha(video) and meta["size"] == video.stat().st_size
            and meta.get("complete") is True and positive(meta["frames"]) and positive(meta["fps"])
            and meta["before_ms"] == meta["after_ms"] == meta["window_ms"] == 5000
            and (meta["frames"]-1)*1000 == 10000*meta["fps"], "unmatched event video")
    probe = subprocess.check_output(["ffprobe", "-v", "error", "-count_frames", "-select_streams", "v:0",
                                    "-show_entries", "stream=nb_read_frames", "-of", "csv=p=0", video], timeout=10)
    require(int(probe) == meta["frames"], "video frame mismatch")
    return meta


def check_ticks(rows, data, run, *, board="R7"):
    require(board in ("R7", "L3_SIM"), "unexpected simulation board")
    trigger, stopped, final = (data[k] for k in ("trigger_step", "stopped_step", "final_step"))
    require(all(positive(x) for x in (trigger, stopped, final)) and trigger < stopped < final,
            "invalid hold interval")
    fault = data["fault"]
    lost = reconnected = last = 0
    for step, row in enumerate(rows, 1):
        require(positive(row["step"]) and row["step"] == step, "missing control step")
        if step < trigger:
            continue
        last = step
        intent, physics = row["intent"], row["physics"]
        require(intent["run"] == run and physics["board"] == board and physics["feedback_axes"] == 12
                and physics["simulation_only"] is True and not physics["fault"], f"missing {board} feedback")
        if step == trigger:
            if fault == "position":
                require(row["lost"] is True and row["stopped"] is True and not row["position_confirmed"]
                        and not any(row["applied"]), "missing position hold")
            else:
                require(any(row["applied"]) and bool(row["manual"]) == (fault == "manual")
                        and intent["phase"] == ("HELD" if fault == "manual" else "NAV"), "missing motion")
        if intent["connected"] is False and not lost:
            lost = step
        if lost:
            require(not any(row["applied"]) and not any(row["authorized"]) and not row["manual"]
                    and intent["phase"] == intent["queue"] == "HELD" and physics["terminal"] is True
                    and not row.get("position_confirmed"), "motion after link loss")
            if intent["connected"] is True and not reconnected:
                reconnected = step
        if step >= stopped:
            require(physics["stopped"] is row["stopped"] is row["guard_stopped"] is True
                    and physics["state"] == "SUPPORTED" and not intent["goal"] and not intent["canceling"],
                    "unconfirmed supported stop")
    require(trigger < lost <= stopped < reconnected <= final <= last, "missing disconnect or reconnect")
    return dict(disconnected=lost, stopped=stopped, reconnected=reconnected, last=last, post_loss_motion=0)


def interruption(folder, fault, build):
    data = read(folder/"remote.json")
    case = "recover" if fault == "position" else "patrol"
    result = read(folder/("m42.json" if fault == "position" else "m36.json"))
    run = result["run_id"]
    summary = link(data, case, [run], fault)
    require(equal(build, read(folder/"bundle.json")) and data["stale_denied"] is True
            and result["passed"] is True and data["outcome"] == "HELD"
            and result["reports"][0]["run"]["id"] == run and result["reports"][0]["run"]["status"] == "HELD",
            "interrupted report or boot changed")
    if fault == "manual":
        require(data["delay_s"] >= .2 and data["calls"]["revoke"] == 1 and data["calls"]["teleop"] >= 4
                and data["delayed_press"] in ("CAMERA_EXPIRED", "TELEOP_PENDING", "TELEOP_EXPIRED",
                                              "TELEOP_GENERATION"), "missing stale press or supervisor")
        summary.update(delay_s=data["delay_s"], delayed_press=data["delayed_press"])
    if fault == "position":
        require(data["old_position_denied"] is True, "reused position approval")
    db = folder/"patrol.db"
    require(db.is_file() and not db.is_symlink() and not (folder/"patrol.db-wal").exists(), "open patrol DB")
    with closing(sqlite3.connect(db.as_uri()+"?mode=ro&immutable=1", uri=True)) as con:
        require(con.execute("SELECT id,status FROM runs").fetchall() == [(run, "HELD")], "hold not persisted")
    with (folder/"ticks.jsonl").open() as stream:
        summary.update(check_ticks(map(loads, stream), data, run, board=build["board"]))
    return summary


def verify_links(patrol, cases):
    """Verify a --m48 trial even when run outside the resource monitor."""
    build = read(patrol/"m32-build.json")
    nominal, interruptions, stores = {}, {}, []
    for case, evidence in cases.items():
        folder = patrol/case
        data = read(folder/"remote.json")
        stores.append(data["store_id"])
        runs = evidence["run_ids"]
        record = nominal[case] = link(data, case, runs)
        if case == "patrol":
            require(positive(data["calls"].get("teleop")), "missing remote handover")
            record["clip"] = check_clip(folder, data["clip"], data["store_id"], runs[0])
            record["timing"] = trial(folder)
    for fault in ("auto", "position", "manual"):
        folder = patrol/("link-"+fault)
        stores.append(read(folder/"remote.json")["store_id"])
        interruptions[fault] = interruption(folder, fault, build)
    runs = [run for item in [*nominal.values(), *interruptions.values()] for run in item["runs"]]
    require(len(set(stores)) == len(stores) == 6 and len(set(runs)) == len(runs) == 7, "reused remote boot")
    return dict(nominal=nominal, interruptions=interruptions)


def verify(patrol, cases):
    links = verify_links(patrol, cases)
    monitor = read(patrol.parent/"monitor.json")
    require(equal(monitor["exit_code"], 0) and monitor["samples"] and monitor["wall_s"] > 0
            and monitor["cpu_s"] > 0 and all(positive(monitor[k]) and monitor[k] == max(s[v] for s in monitor["samples"])
                for k, v in (("peak_sampled_rss_bytes", "rss_bytes"), ("peak_sampled_fds", "fds"))),
            "missing process monitor")
    return dict(**links, build_and_trials={k: v for k, v in monitor.items() if k != "samples"})
