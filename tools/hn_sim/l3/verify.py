#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Replay original GO bytes through the Cortex-M4 and both Linux CPU builds."""
import argparse
import binascii
import gzip
import json
import os
from pathlib import Path
import select
import shutil
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
import time

ROOT = Path(__file__).resolve().parents[3]
CONTROL = ROOT / "firmware/hn_control"
JETSON = ROOT / "runtime/jetson"
sys.path[:0] = [str(JETSON), str(CONTROL / "sim")]
from l3_run import FILES, MODE, check, digest, replay, require
from wire_audit import audit
from capture import extract, compare

SESSION = (123, 456, 1)
TARGETS = ("native", "sanitized", "l3-observer")


def save(path, data):
    with path.open("x") as f:
        json.dump(data, f, indent=2, sort_keys=True, allow_nan=False)
        f.write("\n")


def reader(work, target, blob, *, session=SESSION, fault=None):
    binary = work/"jetson"/target
    cmd = (["qemu-aarch64"] if target == "l3-observer" else []) + [binary, *map(str, session)]
    result = subprocess.run(cmd, input=blob, capture_output=True, timeout=60,
                            env=dict(os.environ, ASAN_OPTIONS="detect_leaks=0:halt_on_error=1",
                                     UBSAN_OPTIONS="halt_on_error=1"))
    require(result.returncode == int(fault is not None) and not result.stderr,
            (target, result.returncode, result.stderr[:256]))
    rows = [json.loads(line) for line in result.stdout.splitlines()]
    require(rows and rows[-1]["valid"] is False and rows[-1]["reason"] == (fault or "EOF")
            and rows[-1]["event"] == ("REJECT" if fault else "END")
            and rows[-1]["complete"] == len(rows)-1, "missing terminal invalidation")
    for row in rows:
        require(row["simulation_only"] is True and row["hardware_approved"] is False
                and row["motion_allowed"] is False and row["restart_allowed"] is False
                and row["body_support"] == "UNKNOWN" and row["contactor_closed"] is None
                and row["bus_mv"] is None and row["estop"] is None and row["tx_frames"] == 0,
                "unexpected permission or safety assertion")
    return rows


def exercise(work, blob, raw, name):
    rows = reader(work, "l3-observer", blob)
    for target in TARGETS[:2]:
        require(reader(work, target, blob) == rows, "cross-architecture mismatch")
    compare(raw, blob, rows[:-1])
    with (work/f"{name}.jsonl").open("x") as f:
        for row in rows:
            print(json.dumps(row, separators=(",", ":")), file=f)
    return rows


def matched_capture(path, expected):
    require(path.is_file() and not path.is_symlink(), "missing register RX capture")
    blob = path.read_bytes()
    require(blob == expected, "register RX differs from Cortex-M4 reference")
    return blob


def register_sample(work, expected):
    """The vendor-backed image is optional. A partial run is never a successful fallback."""
    rx = work/"rx"
    if not rx.exists() and not rx.is_symlink():
        return None, expected
    require(rx.is_dir() and not rx.is_symlink() and
            all(p.is_file() and not p.is_symlink() for p in (rx/"report.json", rx/"rx.bin")),
            "missing register RX build or report")
    require(not (rx/"recorded.canfd").exists() and not (rx/"recorded.canfd").is_symlink(),
            "stale register RX recording")
    blob = matched_capture(rx/"if12.bin", expected)
    report = json.loads((rx/"report.json").read_bytes())
    fields = dict(simulated_mmio=True, physical_authorization=False, tx_frames=0,
                  common_feedback=True, reference_match=True, reset_verified=True,
                  duplicate_rejected=True, crc_rejected=True, silence_timeout=True,
                  missing_axis_rejected=True, silent_lane_rejected=True, timer_wrap=True,
                  motion_allowed=False, restart_allowed=False, axes=12, go_frames=36, if12_frames=15,
                  go_sha256=digest(work/"arm/go.bin"), if12_sha256=digest(rx/"if12.bin"),
                  image_sha256=digest(rx/"rx.bin"))
    require(isinstance(report, dict) and all(type(report.get(k)) is type(v) and report[k] == v
                                            for k, v in fields.items()), "unverified register RX report")
    return report, blob


def register_recording(work, go, expected):
    rx = work/"rx"
    capture = rx/"recorded.canfd"
    subprocess.run([sys.executable, "-B", CONTROL/"boards/l3/rx/emulate.py", "--replay", rx, go, capture],
                   check=True)
    return matched_capture(capture, expected)


def leg_diagnostic(work, expected):
    rx = work/"rx"
    for name in ("leg.bin", "leg.json", "leg-samples.bin"):
        require((rx/name).is_file() and not (rx/name).is_symlink(), "missing leg diagnostic")
    # Each M46 group has a status and four FB records. Compare only the three
    # measured axes per leg, in the order of the four separate MCU sessions.
    offsets = [400*i + 80*(leg+1) + 16 + 30 for leg in range(4) for i in range(3)]
    samples = b"".join(expected[pos:pos+30] for pos in offsets)
    require(len(samples) == 360 and samples == (rx/"leg-samples.bin").read_bytes(),
            "leg diagnostic differs from reference")
    report = json.loads((rx/"leg.json").read_bytes())
    fields = dict(simulated_mmio=True, physical_authorization=False, tx_frames=0, if12_frames=0,
                  motion_allowed=False, restart_allowed=False, axes=3, go_frames=36,
                  legs=["FL", "FR", "RL", "RR"], masks=[7, 56, 448, 3584], mask_trace=[448, 192, 0],
                  reference_match=True, reset_verified=True, duplicate_rejected=True, timer_wrap=True,
                  silence_timeout=True, missing_axis_rejected=True, crc_rejected=True,
                  session_rejected=True, wrong_lane_rejected=True, normal_requires_all_axes=True,
                  image_sha256=digest(rx/"leg.bin"), samples_sha256=digest(rx/"leg-samples.bin"),
                  go_sha256=digest(work/"arm/go.bin"))
    require(fields["image_sha256"] != digest(rx/"rx.bin") and isinstance(report, dict)
            and all(type(report.get(k)) is type(v) and report[k] == v for k, v in fields.items()),
            "unverified leg diagnostic")
    return report


def disturbances(work, blob):
    # A session key is supplied by the test owner. Never learn it from the wire.
    first, second = blob[:400], blob[400:800]
    attempts = []
    for offset in range(5):
        start = 400 + 80*offset
        attempts.append((blob[:start]+blob[start+80:], "ORDER" if offset != 4 else "SEQUENCE"))
    attempts += [(first+second[:80]+second, "RX_CLOCK"), (first+second[:170], "TRUNCATED"),
                 (first+struct.pack("<Q72x", int.from_bytes(first[:8], "little")+120000), "TIMEOUT")]
    for offset in (8, 12, 16):
        frame = bytearray(second[:80])
        struct.pack_into("<I", frame, 16+offset, 9876)
        crc = binascii.crc_hqx(frame[8:10]+frame[16:78], 0xffff)
        struct.pack_into("<H", frame, 78, crc)
        attempts.append((first+frame+second[80:], "SESSION"))
    for data, reason in attempts:
        rows = reader(work, "l3-observer", data, fault=reason)
        require(len(rows) == 2, "previous sample reused")
    for new_session in ((124, 456, 1), (123, 457, 1), (123, 456, 2)):
        require(len(reader(work, "l3-observer", first, session=new_session, fault="SESSION")) == 1,
                "old session accepted on reconnect")
    return len(attempts)+3


def bundle(work, arm, baseline):
    out = work/"L3"
    out.mkdir()
    payload = {"l3-observer": work/"jetson/l3-observer", "board.json": work/"pins/l3.json",
               "stm32-sim.elf": work/"arm/l3-observer.elf", "sample.bin": work/"arm/if12.bin",
               "l3_run.py": JETSON/"l3_run.py"}
    require(set(payload) == FILES and arm["if12_sha256"] == digest(payload["sample.bin"])
            and arm["elf_sha256"] == digest(payload["stm32-sim.elf"])
            and digest(payload["board.json"]) == digest(work/"arm/l3.json"), "mixed MCU outputs")
    for name, source in payload.items():
        shutil.copy(source, out/name)
    manifest = dict(MODE, session=SESSION, groups=arm["groups"], files={k: digest(out/k) for k in FILES})
    save(out/"manifest.json", manifest)
    expected = digest(out/"manifest.json")
    require(replay(out, expected, True) == baseline, "staged replay differs")
    with TemporaryDirectory(dir=work) as scratch:
        damaged = Path(scratch)/"invalid"
        shutil.copytree(out, damaged)
        for name in sorted(FILES | {"manifest.json"}):
            p = damaged/name
            original = p.read_bytes()
            p.write_bytes(original[:-1])
            try:
                check(damaged, expected)
            except ValueError:
                pass
            else:
                raise ValueError("accepted truncated "+name)
            p.write_bytes(original)
    return expected


def live_check(work, expected, capture, observations):
    """Feed MCU output through the verified launcher. Leave the pipe open on silence."""
    cmd = [sys.executable, "-IB", JETSON/"l3_run.py", work/"L3", "--sha256", expected, "--emulate", "--stream"]
    count = min(25, len(observations)-1)
    frames = [capture[i+8:i+80] for i in range(0, count*400, 80)]
    require(count > 0, "missing MCU output for live check")
    with subprocess.Popen([*cmd, *map(str, SESSION)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          bufsize=0) as child:
        def receive():
            require(select.select([child.stdout], [], [], 3)[0], "missing live diagnostic")
            return json.loads(child.stdout.readline())

        try:
            for i in range(count):
                if i:
                    time.sleep(max(0, (first_rx + 20000*i - time.monotonic_ns()//1000)/1e6))
                data = b"".join(frames[5*i:5*i+5])
                write_us = time.monotonic_ns()//1000
                require(child.stdin.write(data) == len(data), "short SIM pipe write")
                row = receive()
                require(row == dict(observations[i], rx_us=row["rx_us"]), "stream/replay mismatch")
                if not i:
                    first_rx = row["rx_us"]
            terminal = receive()
            observed_us = time.monotonic_ns()//1000
            require(120000 <= observed_us - write_us <= 3000000, "unexpected SIM watchdog latency")
            require(child.wait(timeout=3) == 1 and terminal == dict(observations[-1], event="REJECT",
                    reason="TIMEOUT", complete=count), "silent stream retained previous observation")
        finally:
            if child.poll() is None:
                child.kill()
    stale = subprocess.run([*cmd, "123", "456", "2"], input=frames[0], capture_output=True, timeout=5)
    require(stale.returncode == 1 and json.loads(stale.stdout) == dict(observations[-1], event="REJECT",
            reason="SESSION", complete=0), "old stream session reused")
    return dict(groups=count, matched_axes=count*12, silent_us_after_last_frame=observed_us-row["rx_us"],
                silent_us_from_last_write=observed_us-write_us,
                terminal=terminal, stale_session_rejected=True)


def run(work, bus, board="R7"):
    jets, arm = work/"jetson", work/"arm"
    subprocess.run(["sha256sum", "--check", "--quiet", "verified.sha256"], cwd=jets, check=True)
    checks = [json.loads((jets/(t+".json")).read_bytes()) for t in TARGETS]
    live = [json.loads((jets/(t+".stream.json")).read_bytes()) for t in TARGETS]
    datagrams = [json.loads((jets/f"rx-{target}.json").read_bytes())
                 for target in ("native", "sanitized", "arm64")]
    require(datagrams[0] == datagrams[1] == datagrams[2] and datagrams[0]["checks"] >= 17
            and datagrams[0]["transport"] == "AF_UNIX" and datagrams[0]["simulation_only"] is True
            and datagrams[0]["hardware_approved"] is False and datagrams[0]["tx_frames"] == 0,
            "unverified datagram receiver")
    require(live[0] == live[1] == live[2] and live[0]["checks"] >= 25 and live[0]["watchdog_ms"] == 120
            and live[0]["simulation_only"] is True and live[0]["hardware_approved"] is False
            and live[0]["tx_frames"] == 0, "unverified stream reader")
    require(checks[0] == checks[1] == checks[2] and checks[0]["checks"] >= 84 and
            checks[0]["simulation_only"] is True and checks[0]["hardware_approved"] is False
            and checks[0]["tx_frames"] == 0, "unverified observer")
    cpu = json.loads((arm/"report.json").read_bytes())
    require(all(cpu[k] == v and type(cpu[k]) is type(v) for k, v in MODE.items()
                if k not in ("arch", "schema", "if12_version")) and cpu["native_match"] is True
            and cpu["reset_verified"] is True and cpu["groups"] == 3 and cpu["go_frames"] == 36
            and cpu["if12_frames"] == 15 and len(cpu["rejected"]) >= 26
            and tuple(cpu[k] for k in ("host_boot", "mcu_boot", "generation")) == SESSION, "MCU report")
    register, blob = register_sample(work, (arm/"if12.bin").read_bytes())
    baseline = exercise(work, blob, (arm/"go.bin").read_bytes(), "sample")
    for target in TARGETS:
        wrap = reader(work, target, (arm/"wrap.bin").read_bytes())
        require([r["mcu_ms"] for r in wrap[:-1]] == [4294967, 4294987], "1 MHz timer wrap")
    rejected = disturbances(work, blob)
    recorded = None
    stream_blob, stream_rows = blob, baseline
    if bus:
        with gzip.open(bus, "rt") as stream:
            rows = [json.loads(line) for line in stream]
        wire = audit([r for r in rows if r["op"] != "supply"], board, "nominal")
        raw = extract(rows)
        require(len(raw) == wire["completed"]*192 > 0 and wire["crc_errors"] == 0, "bad source recording")
        go, capture = work/"recorded.go", work/"recorded.canfd"
        go.write_bytes(raw)
        subprocess.run([sys.executable, "-B", CONTROL/"boards/l3/arm/emulate.py", arm, go, capture], check=True)
        stream_blob = capture.read_bytes()
        if register is not None:
            stream_blob = register_recording(work, go, stream_blob)
        # Exact byte equality lets one pass through all three readers verify both images.
        stream_rows = exercise(work, stream_blob, raw, "recorded")
        recorded = dict(source_sha256=digest(bus), raw_go_sha256=digest(go), capture_sha256=digest(capture),
                        groups=len(stream_rows)-1, matched_axes=len(raw)//16, if12_frames=len(stream_blob)//80)
    expected = bundle(work, cpu, baseline)
    probe = live_check(work, expected, stream_blob, stream_rows)
    chain = dict(MODE, manifest_sha256=expected, sample_axes=(len(baseline)-1)*12,
                 stream=probe, stream_checks=live[0], datagram_checks=datagrams[0],
                 socketcan_cross_built=True, socketcan_tested=False, source_board=board if bus else None,
                 recorded=recorded, session=SESSION, observer_checks=checks[0]["checks"],
                 disturbed_streams=rejected, reset_verified=True, native_match=True,
                 mcu_rejections=len(cpu["rejected"]), damaged_files_rejected=len(FILES)+1)
    if register is not None:
        chain["leg_diagnostic"] = leg_diagnostic(work, blob)
        chain["register_rx"] = dict(
            register, jetson_readers=TARGETS,
            sample=dict(groups=len(baseline)-1, matched_axes=chain["sample_axes"], reference_match=True),
            recorded=dict(recorded, reference_match=True) if recorded else None)
    save(work/"chain.json", chain)
    print("PASS L3 Cortex-M4 → ARM64. Recording:", recorded)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("work", type=Path)
    cli.add_argument("--bus", type=Path)
    cli.add_argument("--board", choices=("R7", "L3_SIM"), default="R7")
    args = cli.parse_args()
    run(args.work.resolve(), args.bus, args.board)
