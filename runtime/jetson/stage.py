#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Assemble board-specific simulation artifacts from verified local builds."""
import argparse
import json
from pathlib import Path
import platform
import shutil
import sys
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PINS = ROOT / "firmware/hn_control/boards/pcba_r7/pins"
sys.path[:0] = [str(HERE), str(PINS)]
from generate import BOARDS, descriptor, header, unique
from observe import BINARY, LIBS, MODE, check, digest, require


def read(path):
    return json.loads(path.read_bytes(), object_pairs_hook=unique)


def write(path, obj):
    path.write_text(json.dumps(obj, indent=2, sort_keys=True) + "\n", encoding="ascii")


def stage(host, pins, arm, output):
    require(not output.exists() and not output.is_symlink(), "output must be new")
    routes = read(ROOT / "ros_pkgs/hn_device/test/bench/profiles.json")
    profile = read(pins / "pins.json")
    report = read(arm / "report.json")
    for data in (profile, report):
        require(data["schema"] == 1 and data["simulation_only"] is True and
                data["hardware_approved"] is False and set(data["boards"]) == set(BOARDS),
                "invalid board report")
    link = ROOT / "firmware/hn_link/include"
    api = arm / "hn_m43_passive.h"
    require(report["flashable"] is False and report["transmit_enabled"] is False
            and report["cpu"] == MODE["cpu"] and report["api_sha256"] == digest(api)
            and digest(api) == digest(PINS.parent / "arm/hn_m43_passive.h"), "invalid ARM report")
    libs = host / "install/lib"
    jetson = {BINARY: libs / "hn_device/bench_observer", **{k: libs / Path(k).name for k in LIBS}}
    checked = (host / "verified.sha256").read_text().splitlines()
    require(sorted(checked) == sorted(f"{digest(f)}  {f.relative_to(libs)}" for f in jetson.values()),
            "host files changed since tests")
    index = {}
    with TemporaryDirectory(dir=output.parent) as tmp:
        stage_dir = Path(tmp) / "bundles"
        for name, result in report["boards"].items():
            board = name.upper()
            spec = PINS / f"{name}.json"
            desc = descriptor(name, read(spec))
            route = routes[board]
            hdr = pins / f"{name}.h"
            obj = arm / name / "passive.o"
            require(desc == profile["boards"][name] and hdr.read_bytes() == header(name, desc).encode()
                    and desc["board"] == int(route["board"], 16) and desc["config"] == int(route["config"], 16)
                    and all(result[k] == desc[k] for k in ("board", "config", "revision", "rx", "uart_ids")),
                    f"{board} pin binding mismatch")
            require(result["object"] == f"{name}/passive.o" and result["sha256"] == digest(obj)
                    and result["observations_sha256"] == digest(arm / name / "observations.bin")
                    and result["header_sha256"] == digest(hdr) and result["native_match"] is True
                    and result["motor_faults"] == result["valid_axes"] == 12 and result["rejected"] >= 63
                    and result["tx_symbols"] == [] and result["exports"] == ["hn_m43_dma", "hn_m43_open"],
                    f"{board} unverified ARM object")
            files = {**jetson, "stm32/pins.h": hdr, "stm32/passive.o": obj,
                     "stm32/hn_mapping.h": link / "hn_mapping.h", "stm32/hn_link.h": link / "hn_link.h",
                     "stm32/hn_m43_passive.h": api, "board.json": spec}
            bundle = stage_dir / board
            for path, source in files.items():
                (bundle / path).parent.mkdir(exist_ok=True, parents=True)
                shutil.copy(source, bundle / path)
            manifest = bundle / "manifest.json"
            write(manifest, dict(**MODE, arch=platform.machine(), board=board, board_id=desc["board"],
                                 config=desc["config"], revision=desc["revision"], ports=route["ports"],
                                 pin_sha256=desc["sha256"], observations_sha256=result["observations_sha256"],
                                 files={k: digest(v) for k, v in files.items()}))
            index[board] = digest(manifest)
            check(bundle, board, index[board])
        write(stage_dir / "index.json", index)
        stage_dir.rename(output)
    print(json.dumps(index))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ("host", "pins", "arm", "output"):
        parser.add_argument("--" + arg, type=Path, required=True)
    try:
        stage(**vars(parser.parse_args()))
    except (OSError, KeyError, TypeError, ValueError) as exc:
        parser.error(str(exc))
