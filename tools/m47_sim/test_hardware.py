# SPDX-License-Identifier: Apache-2.0
"""Offline negative tests use local byte fixtures, never an observer or controller."""
import gzip
import json
import struct

import pytest

from m47_sim import hardware as hw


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
            for name in ("loop_bridge", "vectors.bin", "runtime.jsonl", "board.jsonl", "support.jsonl", "partial.jsonl"):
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
                                    "sanitized/loop_bridge", "mcu2.o", "hn_sim_limits.h"])
def test_build_bytes_are_verified(builds, target):
    assert len(hw._mcu(*builds)["shared_components"]) == 23
    (hw.build_dir(builds[0]) / target).write_bytes(b"changed")
    with pytest.raises(ValueError):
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
