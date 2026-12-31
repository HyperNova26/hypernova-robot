# SPDX-License-Identifier: Apache-2.0
"""Join closed SIM stores to the native wire log and an independent replay."""
from contextlib import closing
import gzip
import hashlib
import json
import sqlite3


CASES = {"complete": ("SUCCEEDED", ""), "early": ("CANCELED", "EARLY_RETURN"),
         "frame": ("HELD", "INSPECTION_UNKNOWN"), "scan": ("HELD", "SCAN_STALE"),
         "disconnect": ("HELD", "DISCONNECTED", "MOTION_LEASE_EXPIRED"), "crc": ("HELD", "MOTOR_CRC")}
FILES = ("m32.json", "audit.json", "ticks.jsonl", "bus.jsonl.gz", "physics.npz",
         "bundle.json", "source.json", "patrol.db", "restart.json")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def read(path):
    return json.loads(path.read_text())


def commands(path, run):
    requests = {}
    with closing(sqlite3.connect(path.resolve().as_uri()+"?mode=ro&immutable=1", uri=True)) as db:
        for uid, body, result in db.execute("SELECT id, body, result FROM requests ORDER BY rowid"):
            action, args = json.loads(body)
            receipt = json.loads(result)
            if action == "enqueue":
                if receipt.get("item_id") != run["item_id"]:
                    continue
                require(args["route_id"] == run["route_id"], "wrong enqueue route")
            elif action == "approve":
                if args["route_id"] != run["route_id"]:
                    continue
                require(receipt["ok"] is True, "route not approved")
            elif action not in ("arm", "pause", "return"):
                continue
            else:
                require(receipt["ok"] and args.get("run_id") in (None, run["id"]), "wrong control receipt")
            require(action not in requests, "ambiguous request")
            requests[action] = uid
    expected = ["approve", "enqueue", "arm"]
    if run["reason"] == "EARLY_RETURN":
        expected.extend(("pause", "return"))
    require(list(requests) == expected, "incomplete operator commands")
    return requests


def wire_samples(folder, audit, goals):
    """Keep the accepted but unconfirmed CRC command out of the feedback count."""
    wanted = {}
    with (folder/"ticks.jsonl").open() as stream:
        for step, line in enumerate(stream, 1):
            tick = json.loads(line)
            if not any(tick["applied"]):
                continue
            intent = tick["intent"]
            rid, goal = intent["run"], intent["goal"]
            require(tick["step"] == tick["physics"]["seq"] == step
                    and goal == intent["selected"] and goal in goals[rid], "unbound movement")
            wanted[step] = dict(run=rid, goal=goal, generation=tick["generation"], seq=step,
                                command=tick["applied"], axes=tick["physics"]["feedback_axes"])
    require(step == audit["steps"] and len(wanted) == audit["moving_steps"], "incomplete movement")
    with gzip.open(folder/"bus.jsonl.gz", "rt") as stream:
        for line in stream:
            record = json.loads(line)
            if record["op"] == "begin" and record["accepted"] in wanted:
                sample = wanted[record["accepted"]]
                seq, us, deadline, *targets = record["args"]
                require("targets" not in sample and sample["seq"] == seq and record["ok"]
                        and len(targets) == 12 and us < deadline, "unmatched motor command")
                sample.update(us=us, targets=targets)
            if record["op"] == "report" and record["valid"] and record["confirmed"] in wanted:
                sample = wanted[record["confirmed"]]
                require("feedback" not in sample and sample["axes"] == 12 and record["applied"] == sample["seq"]
                        and record["answered"] == 0xfff and sample["us"] <= record["us"]
                        and all(len(record[k]) == 12 for k in ("q", "dq", "tau")), "invalid joint feedback")
                sample["feedback"] = {k: record[k] for k in ("us", "q", "dq", "tau")}
    missing = [s for s in wanted.values() if "feedback" not in s]
    require(all("targets" in s for s in wanted.values()) and
            ([s["seq"] for s in missing] == ([audit["stop_step"]] if folder.name == "crc" else []))
            and all(s["axes"] == 0 for s in missing), "missing or invented feedback")
    results = {}
    for rid in goals:
        good = [s for s in wanted.values() if s["run"] == rid and "feedback" in s]
        require(good, "run without confirmed movement")
        results[rid] = dict(confirmed_steps=len(good), first=good[0], last=good[-1],
                            unconfirmed=[s for s in missing if s["run"] == rid])
    return results


def check_case(case, audit, restart, reports):
    expected, *reasons = CASES[case]
    runs = [r["run"] for r in reports]
    ids = [r["id"] for r in runs]
    require(len(set(ids)) == len(ids) == (2 if case == "complete" else 1)
            and audit["run_ids"] == restart["run_ids"] == ids and audit["case"] == restart["case"] == case
            and audit["board"] == "R7" and audit["robots"] == 1 and audit["policy_approved"] is False
            and all(r["simulation_only"] is True and r["hardware_approved"] is False for r in (audit, restart))
            and all(r["status"] == audit["outcome"] == expected and r["reason"] == audit["fault"] in reasons
                    for r in runs), "mixed runs or wrong verdict")
    require(len(restart["restarts"]) == 2 and all(
        s["reason"] == "RESTART" and s["stale_denied"] is True and s["active_goals"] == 0
        and s["drive_enabled"] is False for s in restart["restarts"]), "grant restored")
    unsafe = case == "crc"
    require(audit["metrics"]["trunk_contact"] is unsafe and audit["metrics"]["supported_stop"] is (not unsafe)
            and audit["observer"]["state"] == ("UNSAFE" if unsafe else "SUPPORTED")
            and (not unsafe or audit["wire"]["go_brake"] == 12), "false support")
    if case == "complete":
        require(not reports[0]["charges"] and [c["kind"] for c in reports[1]["charges"]] == ["PRE"]
                and runs[0]["ended_at"] <= runs[1]["started_at"], "incorrect charge order")


def verify_case(work, data, binary, case):
    from m32_audit import verify
    from m32_bundle import replay_bundle
    from m34_restart import recover

    folder = work/case
    before = {n: sha(folder/n) for n in FILES}
    replay_bundle(work, binary, folder)
    audit, restart = read(folder/"audit.json"), read(folder/"restart.json")
    require(audit == verify(folder, work, data, binary) and restart == recover(folder), "replay mismatch")
    reports = read(folder/"m32.json")["reports"]
    check_case(case, audit, restart, reports)
    require(before["bundle.json"] == sha(work/"m32-build.json")
            and before["patrol.db"] == restart["database_sha256"], "other build or database")
    goals = {r["run"]["id"]: {e["detail"]["goal"]["id"]: e["detail"]["goal"]["name"]
             for e in r["events"] if e["kind"] == "GOAL"} for r in reports}
    motion = wire_samples(folder, audit, goals)
    handoffs = []
    for report in reports:
        run = report["run"]
        rid = run["id"]
        receipts = commands(folder/"patrol.db", run)
        require(all(set(receipts[k] for k in receipts if k in ("enqueue", "arm", "return")) <= set(s["replayed"])
                    for s in restart["restarts"]), "receipt not checked after restart")
        handoffs.append(dict(case=case, run=run, requests=receipts, goals=goals[rid], motion=motion[rid],
                             distance_m=report["distance_m"], visits=report["visits"], charges=report["charges"],
                             events=[(e["id"], e["kind"]) for e in report["events"]],
                             unfinished=report["unfinished"], source_sha256=before))
    require(before == {n: sha(folder/n) for n in FILES}, "evidence changed during replay")
    return audit, handoffs
