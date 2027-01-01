#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Refusal tests on scratch copies, without starting ROS."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

HOST = Path(__file__).resolve().parents[2] / "runtime/jetson"
sys.path.insert(0, str(HOST))
from observe import BINARY, LIBS, claim, digest, environment, require
from stage import stage


def run(work):
    bundles = work / "bundles"
    index = json.loads((bundles / "index.json").read_bytes())
    checks = []

    def probe(label, path, board="R7", expected=index["R7"], *, valid=False):
        cmd = [sys.executable, "-IB", HOST / "observe.py", "--check", "--bundle", path,
               "--board", board, "--sha256", expected]
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=5)
        require(result.returncode == (0 if valid else 2), label + ": " + result.stderr)
        checks.append(label)

    for board, sha in index.items():
        probe("verified " + board, bundles / board, board, sha, valid=True)
        include = bundles / board / "stm32"
        m = json.loads((include.parent / "manifest.json").read_bytes())
        unit = f"""
#include "hn_m43_passive.h"
#include "pins.h"
_Static_assert(HN_PIN_BOARD == {m['board_id']} && HN_PIN_CONFIG == {m['config']}u, "identity");
_Static_assert(HN_PIN_REVISION == {m['revision']}u && HN_VERSION == {m['if12_version']}, "version");
_Static_assert(HN_PIN_RX_ONLY && !HN_PIN_REAL_ALLOWED, "receiver");
static const hn_m43_binding sim = {{.uart = HN_PIN_UARTS, .rx_pin = HN_PIN_RX}};
"""
        subprocess.run(["arm-none-eabi-gcc", "-mcpu=cortex-m4", "-mthumb", "-mfloat-abi=soft",
                        "-std=c11", "-fsyntax-only", "-Werror", "-I", include, "-x", "c", "-"],
                       text=True, input=unit, check=True)
        checks.append("standalone headers " + board)
    probe("board mismatch", bundles / "R7", "PCBA")
    probe("untrusted manifest", bundles / "R7", expected="0" * 64)
    with TemporaryDirectory(dir=work) as tmp:
        root = Path(tmp)
        copy = root / "test"
        shutil.copytree(bundles / "R7", copy)
        extra = copy / "jetson/autorun"
        extra.touch()
        probe("extra file", copy)
        extra.unlink()
        for name in ("board.json", "stm32/passive.o", "stm32/pins.h", LIBS[-1], BINARY):
            file = copy / name
            file.rename(root / "original")
            file.write_bytes(b"invalid")
            probe("changed " + name, copy)
            file.unlink()
            (root / "original").rename(file)
        lib = copy / LIBS[0]
        lib.rename(root / "lib")
        probe("missing library", copy)
        lib.symlink_to(root / "lib")
        probe("linked library", copy)
        lib.unlink()
        (root / "lib").rename(lib)
        manifest = copy / "manifest.json"
        m = json.loads(manifest.read_bytes())
        for key, value in (("arch", "other"), ("revision", 0), ("hardware_approved", True), ("transmit_enabled", True),
                           ("flashable", True), ("rmw", "other"), ("ports", list(reversed(m["ports"])))):
            manifest.write_text(json.dumps({**m, key: value}))
            probe("invalid " + key, copy, expected=digest(manifest))
        obj = copy / "stm32/passive.o"
        shutil.copy(copy / BINARY, obj)
        m["files"]["stm32/passive.o"] = digest(obj)
        manifest.write_text(json.dumps(m))
        probe("wrong ELF type even with matching digest", copy, expected=digest(manifest))

        arm = root / "arm"
        shutil.copytree(work / "arm", arm)
        shutil.copy(arm / "pcba/passive.o", arm / "r7/passive.o")
        try:
            stage(work / "host", work / "pins", arm, root / "rejected")
        except ValueError as exc:
            require("unverified ARM object" in str(exc) and not (root / "rejected").exists(), str(exc))
            checks.append("swapped board object at staging")
        else:
            raise ValueError("accepted swapped object")

    env = environment(bundles / "R7", 61, work)
    require(env["RMW_IMPLEMENTATION"] == "rmw_fastrtps_cpp" and env["SKIP_DEFAULT_XML"] == "1"
            and env["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST" and "ROS_STATIC_PEERS" not in env
            and "ROS_DISCOVERY_SERVER" not in env and "LD_PRELOAD" not in env, "inherited ROS settings")
    checks.append("local Fast DDS")
    fd = claim()
    try:
        require(os.get_inheritable(fd), "observer lock lost on exec")
        try:
            second = claim()
        except BlockingIOError:
            checks.append("exclusive receiver")
        else:
            os.close(second)
            raise ValueError("duplicate observer")
    finally:
        os.close(fd)
    (work / "preflight.json").write_text(json.dumps(checks, indent=2) + "\n")
    print(f"PASS {len(checks)} M43 deployment checks")


if __name__ == "__main__":
    run(Path(sys.argv[1]))
