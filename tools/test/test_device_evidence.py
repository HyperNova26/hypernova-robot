# SPDX-License-Identifier: Apache-2.0
"""Validate virtual board, controller and receive-only evidence using local byte fixtures."""
import gzip
import json
import struct

import pytest

from hn_sim.replay import hardware as hw
from hn_sim.replay.l3 import DRIVE_CASES, drive_evidence, observations, stream_evidence


@pytest.fixture
def builds(tmp_path):
    firmware, patrol = tmp_path / "fw", tmp_path / "patrol"
    scene = dict(assets={"robot": "HYPER"}, mujoco="3", numpy="1")
    words = list(range(16))
    for root, target in ((firmware, "stops/summary.json"), (patrol, "recover/source.json")):
        (root / target).parent.mkdir(parents=True)
        (root / target).write_text(json.dumps(scene))
        build = root / "hn-m22.12345678"
        build.mkdir()
        for i in range(12):
            (build / f"mcu{i}.o").write_bytes(bytes([i]))
        (build / "hn_sim_limits.h").write_text("SIM")
        files = []
        for mode in ("native", "sanitized"):
            (build / mode).mkdir()
            for name in ("loop_bridge", "loop_bridge_l3", "vectors.bin", "runtime.jsonl",
                         "board.jsonl", "support.jsonl", "partial.jsonl"):
                path = build / mode / name
                path.write_bytes(struct.pack("<16I", *words) if name == "vectors.bin" else name.encode())
                files.append(f"{hw.sha(path)}  {path}\n")
        (root / "builds.sha256").write_text("".join(files))
    arm = hw.build_dir(firmware) / "m28_arm"
    arm.mkdir()
    (arm / "vectors.elf").write_bytes(b"image")
    (arm / "code.bin").write_bytes(b"code")
    (arm / "data.bin").write_bytes(b"")
    (arm / "result.bin").write_bytes(struct.pack("<16I", *words))
    report = dict(cpu="Cortex-M4", native_match=True, simulation_only=True, hardware_approved=False,
                  code_bytes=4, result_words=words, result_sha256=hw.sha(arm / "result.bin"),
                  elf_sha256=hw.sha(arm / "vectors.elf"))
    (arm / "report.json").write_text(json.dumps(report))
    files = ("vectors.elf", "code.bin", "data.bin", "result.bin", "report.json")
    (arm / "SHA256SUMS").write_text("".join(f"{hw.sha(arm / name)}  {name}\n" for name in files))
    return firmware, patrol


@pytest.mark.parametrize("target", ["m28_arm/vectors.elf", "m28_arm/result.bin", "native/vectors.bin",
                                    "sanitized/loop_bridge", "mcu2.o", "hn_sim_limits.h",
                                    "native/loop_bridge_l3", "sanitized/loop_bridge_l3"])
def test_build_bytes_are_verified(builds, target):
    assert len(hw._mcu(*builds)["shared_components"]) == 23
    (hw.build_dir(builds[0]) / target).write_bytes(b"changed")
    with pytest.raises(ValueError):
        hw._mcu(*builds)


def test_missing_l3_checksum_cannot_pass_with_an_intact_binary(builds):
    path = builds[0] / "builds.sha256"
    entries = path.read_text().splitlines(keepends=True)
    path.write_text("".join(line for line in entries if "/native/loop_bridge_l3" not in line))
    with pytest.raises(ValueError, match="incomplete firmware build"):
        hw._mcu(*builds)


def test_mixed_physics_version(builds):
    path = builds[1] / "recover/source.json"
    path.write_text(json.dumps(dict(hw.read(path), mujoco="other")))
    with pytest.raises(ValueError, match="mixed physical"):
        hw._mcu(*builds)


def test_diagnostic_phases_must_be_in_csv_order():
    rows = [dict(event="START" if i == 0 else "TICK", ms=str(i)) for i in range(17)]
    report = dict(events=[dict(row, phase=str(i)) for i, row in enumerate(rows)])
    assert len(hw._phases(report, rows)) == 17
    rows[4], rows[5] = rows[5], rows[4]
    with pytest.raises(ValueError, match="CSV"):
        hw._phases(report, rows)


def test_capture_disagrees_with_diagnostics():
    capture = bytearray(416)
    phases = {"ARM faults": {}, "ARM observations": {}}
    for fault, label in enumerate(("ARM observations", "ARM faults")):
        row = phases[label]
        for j, axis in enumerate(hw.AXES):
            slot = 9 + j
            struct.pack_into("<Iiii", capture, 32+16*(fault*12+slot), 256*fault+slot, slot, 0, -100)
            row[axis+".state"] = "INVALID" if fault else "VALID"
            row[axis+".fault"] = str(fault)
            row[axis+".position"] = "" if fault else str(slot/1000)
            row[axis+".velocity"], row[axis+".effort"] = "0", "-0.1"
    hw._axes(capture, "RR", phases)
    phases["ARM observations"]["calf.position"] = "0"
    with pytest.raises(ValueError, match="axis value"):
        hw._axes(capture, "RR", phases)


@pytest.mark.parametrize("damage", ["DMA", "FD", "trailing", "steps"])
def test_bench_matches_actual_bus(tmp_path, damage):
    ports = ["UART4", "USART1", "USART3", "UART5"]
    bus = tmp_path / "bus.jsonl.gz"
    with gzip.open(bus, "wt") as stream:
        for i in range(12):
            print(json.dumps(dict(us=100, op="reply", ok=True, args=[i, f"raw{i}"])), file=stream)
        print(json.dumps(dict(us=100, op="report", valid=True, ok=True, if12=list("abcde"))), file=stream)
    for i, leg in enumerate(hw.LEGS):
        path = tmp_path / f"recorded-R7-{leg}.rx"
        path.write_text(f"SIM LISTEN_ONLY ISOLATED 0 82 52370001 123 456 1 {i} UART4 USART1 USART3 UART5 4000000 1000000 1 0\n"
                        + "".join(f"DMA 100 1 100 {ports[i]} 0 raw{j}\n" for j in range(3*i, 3*i+3))
                        + f"FD 100 1 100 272 15 1 a\nFD 100 1 100 {304+i} 15 1 {'bcde'[i]}\nSNAP 100\n")
    hw._recorded_inputs(tmp_path, bus, ports, 1)
    if damage == "trailing":
        path.write_text(path.read_text() + "SNAP 100\n")
    elif damage in ("DMA", "FD"):
        path.write_text(path.read_text().replace(damage, "wrong"))
    with pytest.raises(ValueError):
        hw._recorded_inputs(tmp_path, bus, ports, 2 if damage == "steps" else 1)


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
