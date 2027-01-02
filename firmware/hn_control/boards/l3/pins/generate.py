#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Derive the receive-only L3 pin contract from the reviewed Carrier Lite netlist."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
from tempfile import TemporaryDirectory


ROOT = Path(__file__).resolve().parents[5]
LINK = ROOT/"firmware/hn_link"
COMMIT = "f6414cda12a7cf0a99eb5d0e7d40caabd96f9292"
SOURCE = "hardware/ee/nucleo-carrier-lite/kicad/netlist.json"
BLOB = "c55a958bb1add92755566fc6dcf29a839b1e09eb"
SHA256 = "940e998b225f559e1dde30596296ecaf1ea4df8fe57b1ecf4a68482a5274f8d2"
UNKNOWN = 255
# Same identifiers as hn_mapping.h. A matching RX pin alone is insufficient.
PORTS = {("PC10", "PC11"): ("UART4", 4), ("PC4", "PC5"): ("USART1", 1),
         ("PB10", "PB11"): ("USART3", 3), ("PC12", "PD2"): ("UART5", 5)}


def source():
    return subprocess.check_output(["git", "--no-replace-objects", "show", f"{COMMIT}:{SOURCE}"], cwd=ROOT)


def unique(pairs):
    data = dict(pairs)
    if len(data) != len(pairs):
        raise ValueError("duplicate JSON key")
    return data


def wiring(design):
    if (design["schema"], design["project"], design["revision"], design["rs485_mode"]) != (
            1, "nucleo-carrier-lite", "L3", "onboard"):
        raise ValueError("expected Carrier Lite L3 with onboard transceivers")
    parts = unique([(c["ref"], c) for c in design["components"]])

    def check(ref, pins):
        for pad, net in pins.items():
            if parts[ref]["pins"].get(str(pad)) != net:
                raise ValueError(f"{ref}.{pad} expected {net}")

    # The external RUN loop gates both buffer banks together with PB2 and buffered reset.
    # Neither TP7 nor the contactor is an MCU observation.
    check("J2", {1: "RUN_SEND", 2: "unconnected-(J2-NC-Pad2)", 3: "EXT_INTLK_RET"})
    check("J11", {14: "NRST"})
    check("R74", {1: "NRST", 2: "NRST_GATE"})
    check("Q2", {1: "NRST_GATE", 2: "GND", 3: "NRST_INV_n"})
    check("Q3", {1: "NRST_INV_n", 2: "GND", 3: "NRST_BUF"})
    check("U1", {1: "MCU_TX_EN", 2: "EXT_INTLK_RET", 13: "NRST_BUF", 12: "OE_DE_n"})
    check("U2", {1: "OE_DE_n", 19: "OE_DE_n"})
    check("R3", {1: "MCU_TX_EN", 2: "GND"})
    check("R4", {1: "COMM_3V3", 2: "OE_DE_n"})
    for i in range(4):
        n = i + 1
        check("U2", {2+2*i: f"MCU_DE{n}", 18-2*i: f"DE{n}", 11+2*i: f"MCU_TX{n}", 9-2*i: f"DI{n}"})
        oe, inp, out = ((1, 2, 3), (4, 5, 6), (10, 9, 8), (13, 12, 11))[i]
        check("U3", {oe: "GND", inp: f"RO{n}", out: f"MCU_RX{n}"})
        check(f"U{4+i}", {1: f"RO{n}", 2: f"DE{n}", 3: f"DE{n}", 4: f"DI{n}",
                          6: f"RS485_A{n}", 7: f"RS485_B{n}"})
        check(f"R{64+i}", {1: f"DE{n}", 2: "GND"})
        check(f"J{7+i}", {1: f"RS485_A{n}", 2: f"RS485_B{n}", 3: "GND"})
    check("J13", {1: "CAN_TX", 4: "CAN_RX"})
    check("J14", {2: "CANL", 3: "CANH", 4: "CAN_STB"})
    check("J15", {1: "CANH", 2: "CANL"})
    check("R53", {1: "MCU_3V3", 2: "CAN_STB"})
    check("J16", {3: "IMU_MISO_J16", 4: "IMU_MOSI_J16", 5: "IMU_SCK_J16",
                  6: "IMU_CS_ACC", 7: "IMU_CS_GYR", 8: "IMU_INT1_ACC", 9: "IMU_INT3_GYR"})
    check("R69", {1: "IMU_SCK", 2: "IMU_SCK_J16"})
    check("R70", {1: "IMU_MOSI", 2: "IMU_MOSI_J16"})
    check("R71", {1: "IMU_MISO_J16", 2: "IMU_MISO"})
    for i in range(4):
        check(f"J{17+i}", {3: "TOF_SCL", 4: "TOF_SDA", 5: f"TOF_XSHUT{1+i}"})
    check("J22", {1: "SYNC_IN"})
    check("R42", {1: "SYNC_IN", 2: "LIDAR_SYNC_MCU"})
    check("J24", {3: "DOCK_PRESENT_EXT", 4: "CHG_ACTIVE_EXT", 5: "CHG_HEALTHY_EXT"})
    check("J25", {2: "ESTOP_EXT"})
    for i, net in enumerate(("DOCK_PRESENT", "CHG_ACTIVE", "CHG_HEALTHY", "ESTOP_SENSE")):
        check(f"R{56+2*i}", {1: "ESTOP_EXT" if i == 3 else net+"_EXT", 2: net})
    gpio = {}
    for ref in ("J11", "J12"):
        for pad, net in parts[ref]["pins"].items():
            name = parts[ref]["pin_names"][pad]
            if net.startswith("unconnected-") or not name.startswith("P"):
                continue
            if (not re.fullmatch(r"P[A-D](?:[0-9]|1[0-5])", name) or name in gpio.values()
                    or net in gpio or name in ("PA13", "PA14") or net in ("EXT_INTLK_RET", "OE_DE_n")):
                raise ValueError(f"invalid or conflicting pin {ref}.{pad}")
            gpio[net] = name
    return gpio


def descriptor(raw):
    gpio = wiring(json.loads(raw, object_pairs_hook=unique))
    digest = hashlib.sha256(raw).hexdigest()
    if digest != SHA256:
        raise ValueError("unreviewed L3 netlist")

    def pin(net):
        name = gpio[net]
        return (ord(name[1])-ord("A"))*16 + int(name[2:])

    ports = [PORTS[gpio[f"MCU_TX{n}"], gpio[f"MCU_RX{n}"]] for n in range(1, 5)]
    return dict(schema=1, board=0x83, config=0x4c330001, revision=int(digest[:8], 16),
                source_commit=COMMIT, source=SOURCE, source_blob=BLOB, sha256=digest, gpio=gpio,
                simulation_only=True, hardware_approved=False, rx_only=True, drive_enabled=False,
                legs=["FL", "FR", "RL", "RR"], assignment_verified=False,
                ports=[p for p, _ in ports], uart_ids=[v for _, v in ports],
                tx=[pin(f"MCU_TX{n}") for n in range(1, 5)], rx=[pin(f"MCU_RX{n}") for n in range(1, 5)],
                de=[pin(f"MCU_DE{n}") for n in range(1, 5)], txen=pin("MCU_TX_EN"),
                can="FDCAN2", can_rx=pin("CAN_RX"), can_tx=pin("CAN_TX"), can_stb=pin("CAN_STB"),
                estop_aux=pin("ESTOP_SENSE"), dock_present=pin("DOCK_PRESENT"),
                charge_active=pin("CHG_ACTIVE"), charge_healthy=pin("CHG_HEALTHY"),
                run=UNKNOWN, estop=UNKNOWN, contactor_open=UNKNOWN, motor_voltage=UNKNOWN, power_good=UNKNOWN,
                prerequisites={"PB2": "SWD_ONLY", "PA1": "PWR_CLOCK_AND_UCPD1_DBDIS", "PA5": "SB6_OPEN"})


def header(d):
    lines = ["// SPDX-License-Identifier: Apache-2.0", "// Generated SIM pin IDs. No hardware authorization.",
             '#include "hn_mapping.h"', "#if !defined(HN_L3_OBSERVER) || defined(HN_PIN_BOARD)",
             '#error "select only the isolated L3 observer"', "#endif",
             "#define HN_PIN_SCHEMA 1u", "#define HN_PIN_REAL_ALLOWED 0u", "#define HN_PIN_RX_ONLY 1u",
             f"#define HN_PIN_UNKNOWN {UNKNOWN}u", f"#define HN_PIN_BOARD 0x{d['board']:02x}u",
             f"#define HN_PIN_CONFIG 0x{d['config']:08x}u", f"#define HN_PIN_REVISION 0x{d['revision']:08x}u",
             "#define HN_PIN_UARTS {" + ", ".join("HN_"+p for p in d["ports"]) + "}"]
    for key in ("rx", "tx", "de"):
        lines.append(f"#define HN_PIN_{key.upper()} {{" + ", ".join(f"{x}u" for x in d[key]) + "}")
    for key in ("txen", "can_rx", "can_tx", "can_stb", "estop_aux", "dock_present", "charge_active",
                "charge_healthy", "run", "estop", "contactor_open", "motor_voltage", "power_good"):
        macro = {"txen": "TX_EN", "dock_present": "DOCK"}.get(key, key.upper())
        lines.append(f"#define HN_PIN_{macro} {d[key]}u")
    return "\n".join(lines)+"\n"


def check_mapping(stage):
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-DHN_L3_OBSERVER",
                    "-I", stage, "-I", LINK/"include", Path(__file__).with_name("verify.c"),
                    LINK/"src/mapping.c", "-o", stage/"check"], check=True)
    subprocess.run([stage/"check"], check=True)


def generate(output):
    data = descriptor(source())
    output.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output) as scratch:
        stage = Path(scratch)
        (stage/"l3_pins.h").write_text(header(data), encoding="ascii")
        (stage/"l3.json").write_text(json.dumps(data, indent=2, sort_keys=True)+"\n", encoding="ascii")
        check_mapping(stage)
        for name in ("l3_pins.h", "l3.json"):
            (stage/name).replace(output/name)
    return data


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    try:
        generate(parser.parse_args().output)
    except (OSError, KeyError, TypeError, ValueError, AttributeError, subprocess.CalledProcessError) as exc:
        parser.error(str(exc))
