# SPDX-License-Identifier: Apache-2.0
"""Reconcile the two MCU builds and the passive M43 captures without starting a device."""
import csv
import gzip
from pathlib import Path
import struct

from hn_sim.acceptance.evaluate import INTERFACE, bench_gate, check_arm, require, shared_inputs, sim_only
from hn_sim.observer.audit import LEGS, audit
from hn_sim.replay.manifest import BRIDGE_PROGRAMS, sha
from hn_sim.replay.records import equal, loads, read
from hn_sim.replay.replay import build_dir

ROOT = Path(__file__).resolve().parents[3]
AXES = ("hip", "thigh", "calf")
BOARDS = ("PCBA", "R7")


def _mcu(firmware, patrol):
    fw, sim = build_dir(firmware), build_dir(patrol)
    arm = fw / "m28_arm"
    report = read(arm / "report.json")
    result = check_arm(fw)
    elf = sha(arm / "vectors.elf")
    require(report["result_sha256"] == result and report["elf_sha256"] == elf
            and report["code_bytes"] == (arm / "code.bin").stat().st_size > 0
            and all(type(n) is int for n in report["result_words"]), "ARM execution evidence")
    files = ("vectors.elf", "code.bin", "data.bin", "result.bin", "report.json")
    require((arm / "SHA256SUMS").read_text().splitlines() == [f"{sha(arm/name)}  {name}" for name in files],
            "inconsistent ARM files")
    hashes = shared_inputs(firmware, patrol, fw, sim, scene_case="recover")
    for name in hashes:
        require(not (fw / name).is_symlink() and not (sim / name).is_symlink(), "linked MCU component")
        if name.startswith("native/"):
            require(hashes[name] == hashes["sanitized/"+Path(name).name], "MCU sanitizer mismatch")
    # The firmware log stores build-time absolute paths. Never open them on a relocated archive.
    expected = {Path(mode) / name: sha(fw / mode / name) for mode in ("native", "sanitized")
                for name in (*BRIDGE_PROGRAMS, "vectors.bin", "runtime.jsonl", "board.jsonl",
                             "support.jsonl", "partial.jsonl")}
    lines = (firmware / "builds.sha256").read_text().splitlines()
    for line in lines:
        digest, name = line.split("  ", 1)
        path = Path(name)
        require(path.parent.parent.name == fw.name and expected.pop(Path(*path.parts[-2:]), None) == digest,
                "changed firmware build")
    require(not expected, "incomplete firmware build")
    return dict(arm_result_sha256=result, arm_elf_sha256=elf, shared_components=hashes)


def _phases(report, rows):
    # Phase snapshots are a chronological subset of the writer's full CSV.
    events = report["events"]
    require(len({e["phase"] for e in events}) == len(events) == 17 and rows[0]["event"] == "START",
            "missing diagnostic phase")
    stream = iter(rows)
    for event in events:
        sample = {k: v for k, v in event.items() if k != "phase"}
        require(sample in stream, "diagnostic phase differs from CSV")
    return {e["phase"]: e for e in events}


def _axes(capture, leg, phases):
    for fault, label in enumerate(("ARM observations", "ARM faults")):
        row = phases[label]
        for j, axis in enumerate(AXES):
            slot = LEGS.index(leg) * 3 + j
            code, *values = struct.unpack_from("<Iiii", capture, 32 + 16 * (fault*12 + slot))
            require(code & 255 == slot and code >> 8 == int(row[axis+".fault"])
                    and bool(code >> 8) == bool(fault), "wrong ARM slot or fault")
            if fault:
                require(row[axis+".state"] == "INVALID" and row[axis+".position"] == "", "fault exposed position")
            else:
                require(row[axis+".state"] == "VALID" and all(
                    abs(float(row[axis+"."+field]) - value/1000) < 1e-6
                    for field, value in zip(("position", "velocity", "effort"), values)), "wrong ARM axis value")


def _graphs(observer):
    arm = read(observer / "arm/report.json")
    sim_only(arm)
    require(arm["transmit_enabled"] is arm["flashable"] is False and arm["cpu"] == "Cortex-M4"
            and arm["go_source"] == INTERFACE and set(arm["boards"]) == {"pcba", "r7"}, "wrong passive build")
    run_ids = []
    expected = {f"{board}_{leg}" for board in BOARDS for leg in LEGS}
    reports = observer / "reports"
    for suffix in ("json", "csv"):
        require({p.stem for p in reports.glob("*."+suffix)} == expected, "unexpected graph captures")
    for board in BOARDS:
        folder = observer / "arm" / board.lower()
        cpu = arm["boards"][board.lower()]
        capture = (folder / "observations.bin").read_bytes()
        require(len(capture) == 416 and cpu["sha256"] == sha(folder / "passive.o")
                and cpu["native_match"] is True and cpu["valid_axes"] == cpu["motor_faults"] == 12
                and cpu["exports"] == ["hn_m43_dma", "hn_m43_open"], "passive object mismatch")
        for leg in LEGS:
            path = reports / f"{board}_{leg}.json"
            report = read(path)
            with path.with_suffix(".csv").open(newline="") as file:
                rows = list(csv.DictReader(file))
            require(type(report["tx_frames"]) is int and report["tx_frames"] == 0
                    and isinstance(report["run_id"], str) and report["run_id"].isdigit()
                    and int(report["run_id"]) > 0 and report["run_id"] not in run_ids,
                    "reused or active observer")
            run_ids.append(report["run_id"])
            _axes(capture, leg, _phases(report, rows))
    return run_ids


def _captures(replay, bus, completed):
    bench = read(replay / "bench.json")
    bench_gate(bench, sha(bus), completed)
    require(bench["drive_enabled"] is False and bench["recorded"]["observed_prior_commands"] is True
            and type(bench["tx_frames"]) is type(bench["recorded"]["tx_frames"]) is int
            and bench["profile_sha256"] == sha(ROOT / "ros_pkgs/hn_device/test/bench/profiles.json")
            and bench["arm_object_sha256"] == sha(replay / "arm/passive.o")
            and bench["captures_sha256"] == sha(replay / "captures.sha256"), "different bench build")
    captures = replay / "captures"
    files = sorted(captures.iterdir())
    require(len(files) == 2*bench["captures"] and (replay / "captures.sha256").read_text().splitlines()
            == [f"{sha(p)}  captures/{p.name}" for p in files], "bench capture mismatch")
    for p in files:
        if p.suffix == ".diag":
            require(all(line.startswith((b"DMA ", b"FD ", b"SNAP ", b"Rejected passive SIM input: "))
                        for line in p.read_bytes().splitlines()), "non-diagnostic bench output")
    ports = [c["port"] for leg in LEGS for c in bench["cases"] if c["board"] == "R7" and c["leg"] == leg]
    _recorded_inputs(captures, bus, ports, completed)
    return bench["captures_sha256"]


def _recorded_inputs(captures, bus, ports, completed):
    """Reconstruct the four independent receive streams from the actual recovery log."""
    streams = []
    for i, leg in enumerate(LEGS):
        stream = iter((captures / f"recorded-R7-{leg}.rx").read_text().splitlines())
        require(next(stream, None) == f"SIM LISTEN_ONLY ISOLATED 0 82 52370001 123 456 1 {i} "
                + " ".join(ports) + " 4000000 1000000 1 0", "wrong replay binding")
        streams.append(stream)
    reports, axes = 0, set()
    with gzip.open(bus, "rt") as source:
        for row in map(loads, source):
            t = row["us"]
            if row["op"] == "reply":
                slot, raw = row["args"]
                require(type(slot) is int and 0 <= slot < 12 and slot not in axes and row["ok"] is True,
                        "invalid or duplicate GO axis")
                axes.add(slot)
                leg = slot // 3
                require(next(streams[leg], None) == f"DMA {t} 1 {t} {ports[leg]} 0 {raw}", "different GO replay")
            elif row["op"] == "report" and row["valid"]:
                require(len(axes) == 12 and row["ok"] is True and len(row["if12"]) == 5, "missing GO axis")
                axes.clear()
                reports += 1
                for i, stream in enumerate(streams):
                    for key, data in ((0x110, row["if12"][0]), (0x130+i, row["if12"][1+i])):
                        require(next(stream, None) == f"FD {t} 1 {t} {key} 15 1 {data}", "different IF-12 replay")
                    require(next(stream, None) == f"SNAP {t}", "missing observer snapshot")
    require(reports == completed > 0 and not axes and all(next(s, None) is None for s in streams),
            "incomplete or extra replay data")


def verify(firmware: Path, patrol: Path, observer: Path) -> dict:
    mcu = _mcu(firmware, patrol)
    bus = patrol / "recover/bus.jsonl.gz"
    result = audit(observer, bus)
    require(set(result["bundles"]) == set(BOARDS) and equal(read(observer / "summary.json"), result),
            "M43 summaries disagree with raw evidence")
    runs = _graphs(observer)
    captures = _captures(observer / "replay", bus, read(patrol / "recover/audit.json")["steps"])
    return dict(mcu=mcu, receiver=dict(bindings=len(runs), tx_frames=result["tx_frames"],
                                      replayed_axes=result["recorded"]["matched_axes"]),
                observer_evidence=dict(summary_sha256=sha(observer / "summary.json"),
                                       arm_report_sha256=sha(observer / "arm/report.json"),
                                       captures_sha256=captures, frames=result["frames"],
                                       rejected=result["rejected"], run_ids=runs))
