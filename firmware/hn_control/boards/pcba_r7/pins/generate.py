#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Build a read-only SIM pin description. No HAL, hardware I/O or flashing."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
CONTROL = HERE.parents[2]
LINK = CONTROL.parent/"hn_link"
# A wiring change requires independent review of the board drawing and UART routing.
# These fingerprints cover the design source, unused reservations and unknown inputs too.
BOARDS = {
    "pcba": (0x81, 0x50434201, "1e679c45803b827becb626ff7ad531de2cc22a2225d9d5b098f30b529104bd31"),
    "r7": (0x82, 0x52370001, "78714f4e9b1ccb77f7fd8b318793257ecd8aedb6179de6c6ae04678d6eecde77"),
}
UARTS = ("USART1", "USART2", "USART3", "UART4", "UART5")
UNKNOWN = 255


def unique(pairs):
    data = dict(pairs)
    if len(data) != len(pairs):
        raise ValueError("duplicate JSON key")
    return data


def descriptor(name, spec):
    board, config, expected = BOARDS[name]
    fingerprint = hashlib.sha256(json.dumps(spec, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
    assigned = set()

    def pin(value):
        if not isinstance(value, str) or not re.fullmatch(r"P[A-D](?:[0-9]|1[0-5])", value):
            raise ValueError(f"invalid GPIO {value}")
        if value in assigned:
            raise ValueError(f"GPIO conflict {value}")
        assigned.add(value)
        return (ord(value[1])-ord("A"))*16 + int(value[2:])

    if spec["board"] != name.upper() or spec["can"]["port"] != "FDCAN2":
        raise ValueError("board or CAN mismatch")
    lanes = spec["uart"]
    if [u["leg"] for u in lanes] != ["FL", "FR", "RL", "RR"]:
        raise ValueError("leg order")
    ports = [UARTS.index(u["port"])+1 for u in lanes]
    if len(set(ports)) != 4:
        raise ValueError("UART conflict")
    result = dict(board=board, config=config, revision=int(fingerprint[:8], 16), sha256=fingerprint,
                  source=spec["source"], source_blob=spec["source_blob"], uart_ids=ports, txen=pin(spec["txen"]))
    for signal in ("tx", "rx", "de"):
        result[signal] = [pin(u[signal]) for u in lanes]
    for signal in ("tx", "rx", "stb"):
        result["can_"+signal] = pin(spec["can"][signal])
    for signal, value in spec["observations"].items():
        result[signal] = UNKNOWN if value is None else pin(value)
    for value in spec["reserved"].values():
        pin(value)
    if fingerprint != expected:
        raise ValueError(f"unreviewed {name} pin assignment")
    return result


def header(name, desc):
    lines = ["// SPDX-License-Identifier: Apache-2.0", "// Generated SIM pin identifiers only. No output enable.",
             '#include "hn_mapping.h"', "#ifdef HN_PIN_BOARD", '#error "select exactly one board"', "#endif",
             "#define HN_PIN_SCHEMA 1u", "#define HN_PIN_REAL_ALLOWED 0u", "#define HN_PIN_RX_ONLY 1u",
             f"#define HN_PIN_UNKNOWN {UNKNOWN}u", f"#define HN_PIN_BOARD HN_{name.upper()}",
             f"#define HN_PIN_CONFIG HN_CONFIG_{name.upper()}", f"#define HN_PIN_REVISION 0x{desc['revision']:08x}u"]
    for key, value in desc.items():
        if key == "uart_ids":
            lines.append("#define HN_PIN_UARTS {" + ", ".join("HN_"+UARTS[i-1] for i in value) + "}")
        elif isinstance(value, list):
            lines.append(f"#define HN_PIN_{key.upper()} {{" + ", ".join(f"{i}u" for i in value) + "}")
        elif key not in ("board", "config", "revision") and isinstance(value, int):
            lines.append(f"#define HN_PIN_{key.upper()} {value}u")
    return "\n".join(lines)+"\n"


def generate(output, directory=HERE):
    """Validate both boards before publishing either, using the host C model."""
    boards = {}
    for name in BOARDS:
        spec = json.loads((directory/f"{name}.json").read_text(encoding="utf8"), object_pairs_hook=unique)
        boards[name] = descriptor(name, spec)
    output.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output) as scratch:
        stage = Path(scratch)
        for name, desc in boards.items():
            hdr = stage/f"{name}.h"
            hdr.write_text(header(name, desc), encoding="ascii")
            subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                            "-I", LINK/"include", "-I", CONTROL/"include", "-include", hdr,
                            HERE/"verify.c", LINK/"src/mapping.c", LINK/"src/receiver.c",
                            LINK/"src/codec.c", CONTROL/"src/hn_uart.c", "-o", stage/"check"], check=True)
            actual = subprocess.check_output([stage/"check"], text=True)
            if list(map(int, actual.split())) != [desc["board"], desc["config"], *desc["uart_ids"]]:
                raise ValueError("firmware board/config/UART mismatch")
        report = dict(schema=1, simulation_only=True, hardware_approved=False, boards=boards)
        (stage/"pins.json").write_text(json.dumps(report, indent=2, sort_keys=True)+"\n", encoding="ascii")
        for file in ("pcba.h", "r7.h", "pins.json"):
            (stage/file).replace(output/file)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    try:
        generate(parser.parse_args().output)
    except (OSError, KeyError, TypeError, ValueError, AttributeError, subprocess.CalledProcessError) as exc:
        parser.error(str(exc))
