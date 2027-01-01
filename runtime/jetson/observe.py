#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Check one M43 SIM bundle and run its single receive-only observer."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import platform
import stat
import struct

ROS = Path("/opt/ros/jazzy")
ARCH = {"x86_64": 62, "aarch64": 183}
LEGS = ("FL", "FR", "RL", "RR")
BINARY = "jetson/bench_observer"
LIBS = tuple(f"jetson/lib/libhn_{package}__rosidl_{kind}.so"
             for package in ("interfaces", "sim_interfaces")
             for kind in ("generator_c", "typesupport_cpp", "typesupport_fastrtps_cpp", "typesupport_introspection_cpp"))
FILES = {BINARY, *LIBS, "stm32/passive.o", "stm32/hn_m43_passive.h",
         "stm32/pins.h", "stm32/hn_mapping.h", "stm32/hn_link.h", "board.json"}
MODE = dict(schema=1, simulation_only=True, hardware_approved=False, flashable=False,
            transmit_enabled=False, ros="jazzy", rmw="rmw_fastrtps_cpp", source="SIM_MCU",
            if12_version=1, cpu="Cortex-M4")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def elf(path, bits, machine, kinds):
    with path.open("rb") as stream:
        header = stream.read(20)
    require(len(header) == 20 and header[:6] == b"\x7fELF" + bytes((bits, 1)), f"ELF class: {path}")
    kind, cpu = struct.unpack_from("<HH", header, 16)
    require(cpu == machine and kind in kinds, f"ELF architecture/type: {path}")


def check(bundle, board, expected):
    require(bundle.is_dir() and not bundle.is_symlink(), "bundle must be a directory")
    found = set()
    for path in bundle.rglob("*"):
        name = path.relative_to(bundle).as_posix()
        require(not path.is_symlink(), f"symlink: {name}")
        if path.is_dir() and name in {"jetson", "jetson/lib", "stm32"}:
            continue
        require(path.is_file(), f"unexpected entry: {name}")
        found.add(name)
    require(found == FILES | {"manifest.json"}, "unexpected or missing payload")
    index = bundle / "manifest.json"
    require(digest(index) == expected, "manifest digest mismatch")
    m = json.loads(index.read_bytes())
    require(all(m[k] == v and type(m[k]) is type(v) for k, v in MODE.items()), "invalid SIM mode")
    require(m["board"] == board, "wrong board")
    machine = platform.machine()
    require(machine in ARCH and machine == m["arch"], "wrong host architecture")
    require(m["files"] == {k: digest(bundle / k) for k in FILES}, "payload digest mismatch")
    spec = json.loads((bundle / "board.json").read_bytes())
    fingerprint = hashlib.sha256(json.dumps(spec, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
    require(m["pin_sha256"] == fingerprint and m["revision"] == int(fingerprint[:8], 16), "wrong pin revision")
    require(spec["board"] == board and [u["leg"] for u in spec["uart"]] == list(LEGS), "wrong wiring")
    require([u["port"] for u in spec["uart"]] == m["ports"], "wrong UART routing")
    elf(bundle / "stm32/passive.o", 1, 40, {1})  # ELF32 EM_ARM ET_REL
    elf(bundle / BINARY, 2, ARCH[machine], {2, 3})
    for lib in LIBS:
        elf(bundle / lib, 2, ARCH[machine], {3})
    require(os.access(bundle / BINARY, os.X_OK), "observer is not executable")
    require((ROS / "lib/librmw_fastrtps_cpp.so").is_file(), "missing Jazzy Fast DDS")
    return m


def environment(bundle, domain, logs):
    # A fresh environment excludes overlays, peer lists, XML and discovery servers.
    prefix = bundle / "jetson"
    return dict(PATH="/usr/bin:/bin", LANG="C.UTF-8", HOME=str(logs), ROS_HOME=str(logs),
                ROS_LOG_DIR=str(logs), ROS_DISTRO=MODE["ros"], AMENT_PREFIX_PATH=f"{prefix}:{ROS}",
                LD_LIBRARY_PATH=f"{prefix}/lib:{ROS}/lib/{platform.machine()}-linux-gnu:{ROS}/lib",
                ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
                RMW_IMPLEMENTATION=MODE["rmw"], RMW_FASTRTPS_PUBLICATION_MODE="SYNCHRONOUS",
                RMW_FASTRTPS_USE_QOS_FROM_XML="0", SKIP_DEFAULT_XML="1")


def claim():
    # Retain the lock across exec. Never truncate, follow or remove the lock file.
    uid = os.getuid()
    fd = os.open(f"/tmp/hn-m43-{uid}.lock", os.O_RDONLY | os.O_CREAT | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600)
    try:
        info = os.fstat(fd)
        require(info.st_uid == uid and stat.S_ISREG(info.st_mode), "invalid observer lock")
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        os.set_inheritable(fd, True)
        return fd
    except (OSError, ValueError):
        os.close(fd)
        raise


def main():
    p = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    p.add_argument("--bundle", type=Path, required=True)
    p.add_argument("--sha256", required=True, help="expected digest from the trusted build index")
    p.add_argument("--board", choices=("PCBA", "R7"), required=True)
    p.add_argument("--check", action="store_true")
    p.add_argument("--leg", choices=LEGS)
    p.add_argument("--run-id", type=int)
    p.add_argument("--domain", type=int)
    p.add_argument("--record", type=Path)
    args = p.parse_args()
    try:
        bundle = args.bundle.absolute()
        require(":" not in str(bundle), "invalid library path")
        m = check(bundle, args.board, args.sha256)
        if args.check:
            print(json.dumps(dict(board=m["board"], arch=m["arch"], ports=m["ports"], **MODE)))
            return
        require(args.leg and args.run_id and 0 < args.run_id < 2**32, "missing leg or invalid run ID")
        require(args.domain and 1 <= args.domain <= 99, "use a dedicated ROS domain 1..99")
        record = args.record
        require(record and record.is_absolute() and record.suffix == ".csv" and record.parent.is_dir()
                and not record.is_symlink() and not record.exists() and not record.resolve().is_relative_to(
                    bundle.resolve()), "new absolute CSV path required outside bundle")
        command = [str(bundle / BINARY), "--ros-args"]
        for key, value in dict(run_id=args.run_id, board=args.board, leg=args.leg,
                               source=MODE["source"], record_path=json.dumps(str(record))).items():
            command.extend(["-p", f"{key}:={value}"])
        claim()
        os.execve(command[0], command, environment(bundle, args.domain, record.parent))
    except (OSError, KeyError, TypeError, ValueError) as exc:
        p.error(str(exc))


if __name__ == "__main__":
    main()
