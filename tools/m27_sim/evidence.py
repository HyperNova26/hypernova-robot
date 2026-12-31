# SPDX-License-Identifier: Apache-2.0
"""M27 evidence joins. These functions neither launch ROS nor open any device."""
import csv
import gzip
from hashlib import sha256
import json
from pathlib import Path
import re
import subprocess
import unicodedata
from xml.etree import ElementTree


ROOT = Path(__file__).resolve().parents[2]
CASES = dict(m24=("complete", "handoff", "stall"),
             m25=("patrol", "crossing", "localization", "scan", "frame"),
             m26=("patrol", "crossing", "scan", "crc"))


def check(ok, why):
    if not ok:
        raise ValueError(why)


def read(path):
    return json.loads(path.read_text())


def patrol_hash():
    files = sorted((ROOT/"ros_pkgs/hn_patrol/hn_patrol").glob("*.py"))
    return sha256(b"".join(p.read_bytes() for p in files)).hexdigest()


def junit(path):
    """Use the individual pytest cases, never the summary count on its own."""
    suite, = ElementTree.parse(path).getroot().findall("testsuite")
    tests = suite.findall("testcase")
    names = [c.attrib["classname"].split(".")[-1] + "::" + c.attrib["name"] for c in tests]
    check(len(names) == len(set(names)) == int(suite.attrib["tests"]) > 0, "empty, missing or duplicate tests")
    check(all(int(suite.attrib[k]) == 0 for k in ("failures", "errors", "skipped"))
          and all(not any(c.find(k) is not None for k in ("failure", "error", "skipped")) for c in tests),
          f"incomplete suite: {path.name}")
    return names


def bench(folder):
    files = {f"{mode}_{board}_{leg}" for mode in ("faults", "physics")
             for board in ("R7", "PCBA") for leg in ("FL", "FR", "RL", "RR")}
    check({p.stem for p in folder.glob("*.json")} == files, "incomplete BENCH batch")
    seen = set()
    count = 0
    for stem in sorted(files):
        case, board, leg = stem.split("_")
        r = read(folder/(stem+".json"))
        src = "MUJOCO" if case == "physics" else "SIM_MCU"
        check(r["run_id"] not in seen and r["board"] == board and r["leg"] == leg and r["source"] == src
              and r["tx_frames"] == 0 and r["graph_checks"] > 0, f"BENCH isolation: {stem}")
        seen.add(r["run_id"])
        with (folder/(stem+".csv")).open(newline="") as f:
            rows = list(csv.DictReader(f))
        check(rows[0]["event"] == "START" and all(all(row[k] == r[k] for k in
              ("run_id", "leg", "source", "board")) for row in rows), f"mixed BENCH trace: {stem}")
        frames = sum(row["event"] not in ("TICK", "START") for row in rows)
        check(frames == r["received_frames"] and frames > 0, "missing receiver records")
        if case == "physics":
            check(frames == 400 and r["samples"] == 200 and r["rejected"] == 0, "incomplete axis trace")
        else:
            check(r["rejected"] > 0 and r["events"], "faults not exercised")
        count += frames
    return dict(cases=len(seen), received=count, transmitted=0)


def device_checks(folder):
    from audit import audit_faults, audit_groups
    from m6_sim.__main__ import summarize

    bus = folder/"m22"
    wire = audit_groups(bus/"groups.jsonl", False)
    wire["fault_cases"] = audit_faults(bus/"events.jsonl")
    check(dict(wire, simulation_only=True, hardware_approved=False, policy_approved=False) ==
          read(bus/"audit.json"), "inconsistent M22 bus data")
    full = read(folder/"m6.json")
    safety = summarize(full["scenarios"], ros=True, physics_requested=True)
    check(full["summary"] == safety and not safety["unexpected"] and safety["real_test"] == "NOT_RUN"
          and full["provenance"]["command_header"] == "rosidl"
          and all(sha256((ROOT/path).read_bytes()).hexdigest() == digest for path, digest in
                  full["provenance"]["source_sha256"].items()), "wrong M6 selection or result")
    return dict(bench=bench(folder/"bench"), m6=safety, m22=wire)


def crc_timeline(folder, proof):
    """One simulated MCU clock. Do not subtract host or browser timestamps."""
    step = proof["stop_step"]
    t0 = 1_000_000 + 20_000*(step-1)
    with gzip.open(folder/"bus.jsonl.gz", "rt") as f:
        exchanges = [r for r in map(json.loads, f) if r["us"] >= t0]
    failed, = [r for r in exchanges if r["op"] == "reply" and not r["ok"]]
    last = max(r["us"] for r in exchanges if r["op"] == "send" and r["tx"])
    brakes = [r for r in exchanges if r["op"] == "brake" and r["tx"]]
    final = next(r for r in exchanges if r["op"] == "reply" and r["brake_answered"] == 4095)
    check(last < failed["us"] < brakes[0]["us"] <= brakes[-1]["us"] < final["us"]
          and failed["accepted"] == step and failed["confirmed"] == step-1
          and failed["stop"] == 12 and failed["answered"] == 4095 ^ (1 << failed["failed_slot"])
          and all(r["confirmed"] == step-1 for r in exchanges if "confirmed" in r),
          "wrong stop order or incomplete batch confirmed")
    with (folder/"ticks.jsonl").open() as f:
        fault, *after = [r for r in map(json.loads, f) if r["step"] >= step]
    check(fault["physics"]["fault"] == "MOTOR_CRC" and fault["intent"]["run"] == proof["run_id"]
          and any(fault["applied"]) and after[0]["intent"]["queue"] == "HELD"
          and all(not any(r["applied"]) and not r["stopped"] and r["physics"]["seq"] == step
                  and r["physics"]["feedback_axes"] == 0 for r in after), "motion or false stop after CRC")
    metrics = proof["metrics"]
    check(not metrics["supported_stop"] and metrics["trunk_contact"] and not proof["observer"]["eligible"]
          and proof["observer"]["state"] == "UNSAFE", "unsupported CRC stop misclassified")
    return dict(run=proof["run_id"], step=step, accepted=failed["accepted"], confirmed=failed["confirmed"],
                failed_slot=failed["failed_slot"], last_drive_us=last-t0, detected_us=failed["us"]-t0,
                first_brake_us=brakes[0]["us"]-t0, all_brake_replies_us=final["us"]-t0,
                held_step=after[0]["step"], body_contact_us=round(metrics["first_ground_s"]*1e6),
                observed_after_fault=len(after), supported=False)


def inspect_run(report, mode, code, seen, map_version=None, *, compact_mock=False):
    run = report["run"]
    key, meta = run["id"], run["provenance"]
    check(re.fullmatch("[0-9a-f]{32}", key) and key not in seen, "reused run ID")
    check(meta["mode"] == mode and meta["robot"] == "HYPER-v1" and meta["code_sha256"] == code
          and (not map_version or meta["map_version"] == map_version), "environment, code or map mismatch")
    check(all(x["run_id"] == key for field in ("events", "visits", "charges") for x in report[field]),
          "mixed run data")
    selected, = [e["detail"] for e in report["events"] if e["kind"] == "SELECTED"]
    check(selected.get("snapshot") is True and selected["route_id"] == run["route_id"]
          and selected["item_id"] == run["item_id"], "missing selected revision")
    if compact_mock:
        # m24_mock exports sample counts and the original selection receipt.
        check(mode == "MOCK" and type(report["samples"]) is int and report["samples"] > 0
              and re.fullmatch("[0-9a-f]{64}", selected["token"]), "invalid compact MOCK record")
    else:
        from hn_patrol.queue import route_token
        check(isinstance(report.get("samples"), list) and report["samples"]
              and all(s["run_id"] == key for s in report["samples"])
              and "segments" in report, "missing or foreign samples or route")
        # All M27 live routes end at the station, with no extra travel to charge.
        station = [-48.46, 119.61]
        check(report["route_evidence"] == "SNAPSHOT" and report["missed"] is not None and
              route_token(run["route_id"], report["revision"], meta["map_version"], report["segments"],
                          [station, station]) == selected["token"], "route differs from selection")
    seen.add(key)
    return dict(id=key, status=run["status"], reason=run["reason"], control=meta["control"],
                firmware=meta["firmware"], joint_feedback=meta["joint_feedback"])


def check_print_rows(rows, pdf_text):
    """Firefox may ligate adjacent letters and omit decorative punctuation."""
    def compact(value):
        return "".join(c for c in unicodedata.normalize("NFKC", value) if c.isalnum())

    text = compact(pdf_text)
    pos = 0
    for row in rows:
        expected = compact(row)
        offset = text.find(expected, pos)
        check(expected and offset >= 0, "missing or reordered PDF row")
        pos = offset + len(expected)


def browser_checks(folder, code, seen, mode, version):
    if not folder.exists():
        return None
    from hn_patrol.inspection import verify_inspection

    data = read(folder/"browser.json")
    report = read(folder/"report.json")
    run = inspect_run(report, mode, code, seen, version)
    events = data["events"]
    check(data["passed"] is True and data["mode"] == mode and data["run_id"] == run["id"]
          and run["reason"] == "EARLY_RETURN" and run["status"] == "CANCELED"
          and events[1]["missed"] == report["missed"] == ["W2", "HOME"]
          and events[1]["reason"] == run["reason"] and events[4]["rows"] > 0
          and events[-1]["name"] == "released without motion" and not any(report["samples"][-1]["command"]),
          "incomplete handover")
    visit, = report["visits"]
    event, = [e for e in report["events"] if e["id"] == events[2]["event_id"]]
    index = next(i for i, s in enumerate(report["samples"]) if s["at"] >= event["at"])
    check(events[2]["index"] == index and visit["name"] == "W1" and visit["result"] == event["kind"]
          and visit["evidence"] == event["detail"]["evidence"], "wrong replay cursor or inspection")
    if mode == "SIM":
        record = verify_inspection(event, visit)
        check(record["result"] == "NORMAL" and events[0]["run"] == run["id"]
              and events[0]["phase"] == "NAV" and events[0]["stopped"] is False
              and events[3]["live_alert_verified"] is False, "wrong SIM handover")
        labels = ("W1정상", record["sha256"])
    else:
        check(visit["result"] == "INCIDENT" and "기울어짐" in events[3]["warning"]
              and events[0]["station"] == [-48.46, 119.61], "wrong MOCK handover")
        labels = ("W1", "이상사건")
    pdf = data["pdf"]
    rows = read(folder/"rows.json")
    check(len(rows) == events[4]["rows"] and "\n".join(rows)+"\n" == (folder/"print.txt").read_text(),
          "missing print rows")
    if pdf["generated"]:
        check(sha256((folder/"handover.pdf").read_bytes()).hexdigest() == pdf["sha256"], "wrong PDF")
    if pdf["text_verified"]:
        raw = subprocess.check_output(["pdftotext", str(folder/"handover.pdf"), "-"]).decode()
        check_print_rows(rows, raw)
        text = "".join(unicodedata.normalize("NFKC", raw).split())
        check(pdf["generated"] and raw == (folder/"pdf.txt").read_text()
              and all(k in text for k in (mode, run["id"], "미점검지점W2HOME", "조기귀환", *labels)),
              "wrong printout")
    return data


def gather(folder, work, data, bridge):
    import m24_audit
    import m25_audit
    import m26_audit
    from campus_runtime import SOURCE

    code = patrol_hash()
    evidence = device_checks(folder)
    tests = junit(folder/"acceptance.xml") + junit(folder/"guard.xml")
    mock = read(folder/"mock.json")
    version = mock["map"]["version"]
    check(mock["robots_per_run"] == 1 and mock["simulation_only"] and mock["mode"] == "MOCK"
          and mock["hardware_approved"] is False and mock["map"]["sim_nogo"], "invalid MOCK origin")
    runs, seen, trials = {}, set(), {}
    for case, final in (("complete", "SUCCEEDED"), ("stall", "HELD")):
        result = mock[case]
        records = result["reports"]
        check(result["passed"] and result["armed_once"] and len(records) == 2
              and [r["run"]["status"] for r in records] == ["SUCCEEDED", final]
              and len(records[1]["charges"]) == 1 and records[1]["charges"][0]["kind"] == "PRE"
              and records[1]["run"]["reason"] == ("CHARGE_STALLED" if case == "stall" else ""),
              "wrong mock outcome")
        runs["mock/"+case] = [inspect_run(r, "MOCK", code, seen, version, compact_mock=True) for r in records]
    for profile, cases in CASES.items():
        for case in cases:
            label = profile+"/"+case
            path = folder/label
            report = read(path/(profile+".json"))
            check(report["case"] == case and report["passed"] is True and
                  (path/"campus_v3/SOURCE_COMMIT").read_text().strip() == SOURCE, f"wrong inputs: {label}")
            if profile == "m24":
                proof = m24_audit.verify(path)
            elif profile == "m25":
                proof = m25_audit.verify(path)
            else:
                proof = m26_audit.verify(path, work, data, bridge)
            # M24 uses integer manual-generation keys in memory.
            proof = json.loads(json.dumps(proof, allow_nan=False))
            check(proof == read(path/"audit.json") and proof["robots"] == 1 and proof["simulation_only"]
                  and proof["hardware_approved"] is False, f"saved audit mismatch: {label}")
            reports = report["reports"] if profile == "m24" else [report["report"]]
            runs[label] = [inspect_run(r, "SIM", code, seen, version) for r in reports]
            if profile != "m24":
                check(proof["run_id"] == runs[label][0]["id"], "replay belongs to a different run")
            trials[label] = proof
            print("REPLAY", label, proof["steps"], flush=True)
    timeline = crc_timeline(folder/"m26/crc", trials["m26/crc"])
    # The standalone MOCK web demo uses the base map without the SIM terrain filter.
    browser = None
    if (folder/"browser").exists():
        from hn_patrol.route import CampusMap
        base_map = CampusMap.load(data/"nav2_v3")
        browser = browser_checks(folder/"browser", code, seen, "MOCK", base_map.version)
    browser_sim = browser_checks(folder/"browser_sim", code, seen, "SIM", version)
    return dict(evidence, tests=tests, code_sha256=code, map_version=version, map_source=SOURCE,
                trials=trials, runs=runs, crc=timeline, browser=browser, browser_sim=browser_sim)
