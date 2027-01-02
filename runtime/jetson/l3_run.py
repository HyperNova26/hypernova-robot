#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Verify a local L3 SIM bundle and run a passive recording or stream reader."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import struct
import subprocess
import sys
import time

FILES = {"l3-observer", "stm32-sim.elf", "board.json", "sample.bin", "l3_run.py"}
MODE = dict(schema=1, board="L3", board_id=0x83, config=0x4c330001, revision=0x940e998b,
            simulation_only=True, hardware_approved=False, flashable=False, drive_enabled=False,
            restart_allowed=False, tx_frames=0, arch="aarch64", cpu="Cortex-M4", if12_version=1)


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(65536), b""):
            h.update(block)
    return h.hexdigest()


def check(bundle, expected):
    require(not bundle.is_symlink() and bundle.is_dir(), "invalid bundle")
    entries = list(bundle.iterdir())
    require({p.name for p in entries} == FILES | {"manifest.json"} and
            all(not p.is_symlink() and p.is_file() for p in entries), "unexpected payload")
    path = bundle / "manifest.json"
    require(digest(path) == expected, "manifest fingerprint")
    m = json.loads(path.read_bytes())
    require(all(type(m[k]) is type(v) and m[k] == v for k, v in MODE.items()), "wrong observer mode")
    require(m["files"] == {name: digest(bundle / name) for name in FILES}, "payload fingerprint")
    pins = json.loads((bundle / "board.json").read_bytes())
    require(pins["board"] == MODE["board_id"] and pins["config"] == MODE["config"]
            and pins["revision"] == MODE["revision"] and pins["rx_only"] is True
            and pins["simulation_only"] is True and pins["hardware_approved"] is False
            and pins["drive_enabled"] is False and pins["assignment_verified"] is False
            and all(pins[k] == 255 for k in ("run", "estop", "contactor_open", "motor_voltage", "power_good")),
            "unexpected wiring or safety claims")
    for name, bits, machine in (("l3-observer", 2, 183), ("stm32-sim.elf", 1, 40)):
        with (bundle / name).open("rb") as f:
            header = f.read(20)
        require(len(header) == 20 and header[:6] == b"\x7fELF" + bytes((bits, 1)) and
                struct.unpack_from("<HH", header, 16) == (2, machine), "wrong target architecture")
    require(os.access(bundle / "l3-observer", os.X_OK), "missing executable")
    require(type(m["groups"]) is int and m["groups"] == 3
            and (bundle / "sample.bin").stat().st_size == 400 * m["groups"], "invalid sample")
    require(len(m["session"]) == 3 and all(type(n) is int and 0 < n < 2**32 for n in m["session"]),
            "invalid expected session")
    return m


def command(bundle, emulate):
    require(emulate or platform.machine() == "aarch64", "use --emulate on a non-ARM64 machine")
    return (["qemu-aarch64"] if emulate else []) + [str((bundle / "l3-observer").resolve())]


def stream(bundle, expected, emulate, session):
    check(bundle, expected)
    require(len(session) == 3 and all(type(n) is int and 0 < n < 2**32 for n in session),
            "invalid stream session")
    # Preserve stdin and publish each snapshot immediately, including terminal
    # invalidation on a silent, still-open connection. No automatic reconnect.
    cmd = [*command(bundle, emulate), "--stream", *map(str, session)]
    os.execvp(cmd[0], cmd)


def replay(bundle, expected, emulate):
    manifest = check(bundle, expected)
    cmd = [*command(bundle, emulate), *map(str, manifest["session"])]
    with (bundle / "sample.bin").open("rb") as src:
        result = subprocess.run(cmd, stdin=src, stdout=subprocess.PIPE, check=True, timeout=10)
    records = [json.loads(line) for line in result.stdout.splitlines()]
    require(len(records) == manifest["groups"] + 1 and records[-1]["event"] == "END"
            and records[-1]["valid"] is False and records[-1]["complete"] == manifest["groups"],
            "incomplete recording")
    for i, record in enumerate(records, 1):
        require(record["board"] == "L3" and record["simulation_only"] is True
                and record["hardware_approved"] is False and record["motion_allowed"] is False
                and record["restart_allowed"] is False and record["tx_frames"] == 0
                and record["body_support"] == "UNKNOWN" and record["bus_mv"] is None
                and record["estop"] is None and record["contactor_closed"] is None, "unsafe diagnosis")
        if i <= manifest["groups"]:
            require(record["event"] == "COMPLETE" and record["seq"] == i and record["valid"] is True
                    and len(record["axes"]) == 12 and [record[k] for k in ("host_boot", "mcu_boot", "generation")]
                    == manifest["session"], "wrong observation or session")
    return records


def diagnostics(records):
    """Local replay adapter only. Never publish to robot, guard or joint control topics."""
    require(os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
            and os.getenv("RMW_IMPLEMENTATION") == "rmw_fastrtps_cpp"
            and os.getenv("SKIP_DEFAULT_XML") == "1" and 1 <= int(os.getenv("ROS_DOMAIN_ID", "0")) <= 99
            and not any(os.getenv(k) for k in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER",
                                                "FASTDDS_DEFAULT_PROFILES_FILE", "FASTRTPS_DEFAULT_PROFILES_FILE")),
            "source tools/fastdds_sim.sh and select a dedicated local domain first")
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from rclpy.duration import Duration

    rclpy.init(args=[])
    node = rclpy.create_node("l3_capture_reader", enable_rosout=False)
    try:
        pub = node.create_publisher(DiagnosticArray, "/sim/l3/diagnostics", 10)
        deadline = time.monotonic() + 6
        while pub.get_subscription_count() == 0:
            require(time.monotonic() < deadline, "no local diagnostic subscriber")
            rclpy.spin_once(node, timeout_sec=.02)
        for record in records:
            status = DiagnosticStatus(name="L3 SIM replay", hardware_id="L3-SIM",
                                      level=DiagnosticStatus.WARN if record["valid"] else DiagnosticStatus.STALE,
                                      message=record["event"])
            status.values = [KeyValue(key=k, value=json.dumps(v, separators=(",", ":")))
                             for k, v in record.items()]
            report = DiagnosticArray(status=[status])
            report.header.stamp = node.get_clock().now().to_msg()
            pub.publish(report)
        require(pub.wait_for_all_acked(Duration(seconds=3)), "no diagnostic acknowledgement")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("bundle", type=Path)
    cli.add_argument("--sha256", required=True, help="expected manifest hash from the build report")
    cli.add_argument("--emulate", action="store_true", help="run the Linux ARM64 binary in qemu-aarch64")
    mode = cli.add_mutually_exclusive_group()
    mode.add_argument("--diagnostics", action="store_true", help="also replay on local ROS 2 Fast DDS")
    mode.add_argument("--stream", nargs=3, type=int, metavar=("HOST_BOOT", "MCU_BOOT", "GENERATION"),
                      help="read 72-byte SIM envelopes from a local pipe or Unix stream on stdin")
    args = cli.parse_args()
    try:
        if args.stream:
            stream(args.bundle, args.sha256, args.emulate, args.stream)
        records = replay(args.bundle, args.sha256, args.emulate)
        if args.diagnostics:
            diagnostics(records)
        for item in records:
            print(json.dumps(item, separators=(",", ":")))
    except (OSError, KeyError, TypeError, ValueError, subprocess.SubprocessError) as exc:
        sys.exit(f"L3 observer refused: {exc}")
