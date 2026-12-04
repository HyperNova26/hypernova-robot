#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Generate the Carrier Next single-sheet schematic, pin manifest and assembly BOMs.

Run with Python 3.9+ and KiCad 10. KICAD10_FOOTPRINT_DIR and KICAD_CLI can
override the installed library and CLI locations. The XML netlist round-trip
checks every physical reference, pin, explicit NC, footprint and symbol UUID.
"""
import argparse
import csv
from collections import Counter, defaultdict
from dataclasses import dataclass
from functools import lru_cache
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import uuid
import xml.etree.ElementTree as ET

# Do not leave bytecode alongside repo-owned tooling.
sys.dont_write_bytecode = True
from check_a02_clearance import children, field, parse_sexpr

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "kicad"
PROJECT = "nucleo-carrier-next"
SCH = OUT / (PROJECT + ".kicad_sch")
NS = uuid.UUID("e735b958-8a84-4abb-9e32-a51eb8b43862")
NC = "-"
GND, MCU, COMM = "GND", "MCU_3V3", "COMM_3V3"
KICAD = Path(os.environ.get("ProgramFiles", "C:/Program Files")) / "KiCad/10.0"
CLI = os.environ.get("KICAD_CLI") or shutil.which("kicad-cli") or str(KICAD / "bin/kicad-cli.exe")
FPLIB = Path(os.environ.get("KICAD10_FOOTPRINT_DIR", KICAD / "share/kicad/footprints"))
if not FPLIB.is_dir() and Path("/usr/share/kicad/footprints").is_dir():
    FPLIB = Path("/usr/share/kicad/footprints")


def read_json(file):
    return json.loads(file.read_text(encoding="utf-8-sig"))


manifest = read_json(OUT / "footprint-manifest.json")
FP = {**manifest["builtin"], **manifest["custom"]}
FP.update(fuse="Fuse:Fuse_Littelfuse-NANO2-451_453", smb="Diode_SMD:D_SMB",
          sma="Diode_SMD:D_SMA", zener="Diode_SMD:D_SOD-123")
pin_library = read_json(ROOT / "analysis/power-and-protection-spec.json")["library"]
power = read_json(ROOT / "analysis/power-margins-report.json")["spec"]


def uid(key):
    return str(uuid.uuid5(NS, key))


def quoted(value):
    return json.dumps(str(value), ensure_ascii=False)


def write(file, data):
    with file.open("w", encoding="utf-8", newline="\n") as stream:
        stream.write(data + "\n")


@dataclass
class Part:
    ref: str
    symbol: str
    value: str
    mpn: str
    footprint: str
    package: str
    names: tuple
    numbers: tuple
    nets: tuple
    types: tuple
    section: str
    lane: int
    channel: int = 0
    pieces: int = 1
    status: str = "BUY"
    note: str = ""
    style: str = "block"


class Circuit:
    def __init__(self):
        self.parts = {}
        self.section = ""
        self.lane = 0
        self.counts = Counter()

    def at(self, section, lane):
        self.section, self.lane = section, lane

    def next_ref(self, prefix):
        self.counts[prefix] += 1
        return f"{prefix}{self.counts[prefix]}"

    def add(self, ref, symbol, value, mpn, fp, package, names, nets, *,
            types=None, numbers=None, **options):
        names = tuple(names.split() if isinstance(names, str) else names)
        nets = tuple(nets.split() if isinstance(nets, str) else nets)
        numbers = tuple(numbers or (str(i + 1) for i in range(len(names))))
        types = tuple(types or ["passive"] * len(names))
        if ref in self.parts or len({len(x) for x in (names, nets, numbers, types)}) != 1:
            raise ValueError(f"duplicate ref or inconsistent pin table: {ref}")
        part = Part(ref, symbol, value, mpn, FP[fp], package, names, numbers, nets,
                    types, self.section, self.lane, **options)
        self.parts[ref] = part
        return part

    def ic(self, ref, mpn, fp, package, nets, types):
        kinds = {"i": "input", "o": "output", "c": "open_collector", "t": "tri_state",
                 "p": "power_in", "s": "power_out", "a": "passive", "x": "no_connect"}
        names = ["SHDN_n" if name == "SHDN" else name for name in pin_library[mpn]["pin_names"]]
        return self.add(ref, mpn.replace("#", "_").split(",")[0], mpn.split(",")[0],
                        mpn, fp, package, names, nets,
                        types=[kinds[k] for k in types.split()])

    def resistor(self, ohms, n1, n2, precise=False, **options):
        # Susumu RG1005P is 0402 (1005), 0.1%, 25 ppm/K. General RC0402FR is 1%.
        if ohms < 1000:
            label = f"{ohms:g} R"
        elif ohms >= 1e6:
            label = f"{ohms / 1e6:g} M"
        else:
            label = f"{ohms / 1000:g} k"
        v = int(ohms)
        digits = str(v).rstrip("0")
        # E96 grade uses a four-character resistance code (three significant digits).
        digits = digits.ljust(3, "0")
        exponent = len(str(v)) - len(digits)
        if precise:
            mpn = f"RG1005P-{digits}{exponent}-B-T5"
        else:
            numeric, unit = label.split()
            integer, _, fraction = numeric.partition(".")
            suffix = integer + unit.upper() + fraction
            mpn = "RC0402FR-07" + suffix + "L"
        return self.add(self.next_ref("R"), "R", label, mpn, "general_resistor_0402_1005",
                        "0402 / 1005 metric; " + ("0.1% 25ppm/K" if precise else "1%"),
                        "1 2", (n1, n2), style="R", **options)

    def divider(self, key, supply, tap):
        div = power["dividers"][key]
        self.resistor(div["rt_ohm"], supply, tap, True)
        self.resistor(div["rb_ohm"], GND, tap, True)

    def cap(self, kind, plus, minus=GND, **options):
        specs = {
            "100n": ("100 nF / 50 V", "GRM21BR71H104KA01L", "0805"),
            "10n": ("10 nF / 50 V", "GRM21BR71H103KA01L", "0805"),
            "1u": ("1 uF / 25 V", "GRM21BR71E105KA99L", "0805"),
            "10u": ("10 uF / 16 V", "GRM21BR71C106KE51L", "0805"),
            "input": ("10 uF / 25 V", "GRM31CR71E106KA12L", "1206"),
            "22u": ("22 uF / 16 V", "GRM31CR71C226KE15L", "1206"),
            "bulk": ("330 uF / 6.3 V", "6SVPC330M", "SMD polymer 6.3 mm"),
        }
        value, mpn, package = specs[kind]
        polarized = kind == "bulk"
        fp = "polymer_6SVPC330M_positive_pad_1" if polarized else "ceramic_" + package
        glyph = "CP" if polarized else "C"
        return self.add(self.next_ref("C"), glyph, value, mpn, fp, package,
                        "+ -" if polarized else "1 2", (plus, minus), style=glyph, **options)

    def jst(self, index, series, names, nets, label, **options):
        n = len(names.split())
        mpn = {"ph": f"B{n}B-PH-K-S(LF)(SN)", "xh": f"B{n}B-XH-A(LF)(SN)"}[series]
        return self.add(f"J{index}", f"J{index}_{series.upper()}", label, mpn,
                        f"jst_{series}_{n}", f"JST {series.upper()} 1x{n}", names, nets, **options)

    def network(self, index, ohms, common, lines):
        code = {4700: "472LF", 10000: "103LF", 390: "391LF", 330: "331LF"}[ohms]
        label = {4700: "4 x 4.7 k", 10000: "4 x 10 k", 390: "4 x 390 R", 330: "4 x 330 R"}[ohms]
        self.add(f"RN{index}", "SIP5_Bussed", label, "4605X-101-" + code,
                 "bussed_resistor_array_common_pin_1", "SIP5 bussed / 2.54 mm",
                 "COM R1 R2 R3 R4", [common, *lines], note="D-06 bussed network; pin 1 common (<=2% tol).")

    def termination(self, a, b, **options):
        self.add(self.next_ref("R"), "R", "120 R / 0.25 W", "Unmarked owned stock (MPN unknown)",
                 "termination_120ohm_1pct_quarter_watt", "Axial DIN0207 1% 0.25 W",
                 "1 2", (a, b), style="R", status="OWNED",
                 note="A03: 3.465 V squared / (120 ohm x 0.99) = 101.1 mW > 63 mW (0402).",
                 **options)

    def diode(self, ref, mpn, fp, package, cathode, anode, style="D"):
        return self.add(ref, style, mpn, mpn, fp, package, "K A", (cathode, anode), style=style)


def input_stage(c):
    c.at("input", 0)
    c.jst(1, "xh", "12V GND", "VIN12_RAW GND", "12 V input", types=["passive", "power_out"])
    c.add("F1", "Fuse", "2 A / fast", "0451002.MRL", "fuse", "Nano2 451",
          "1 2", "VIN12_RAW VIN12_FUSED", style="F")
    # Bidirectional TVS so reverse 12 V input is blocked by LTC4365+Q1/Q2 instead of shorting source.
    c.diode("D1", "SMBJ15CA", "smb", "SMB", "VIN12_FUSED", GND, "TVS")
    c.cap("100n", "VIN12_FUSED")
    c.at("input", 1)
    c.ic("U1", "LTC4365ITS8#TRMPBF", "tsot23_8", "TSOT-23-8",
         "VIN12_FUSED VIN12_UV VIN12_OV GND VIN12_SHDN - VIN12_PROT VIN12_GATE",
         "p i i p i c i o")
    c.resistor(100000, "VIN12_FUSED", "VIN12_SHDN")
    c.resistor(5100, "VIN12_GATE", "GATE_RC")
    c.cap("100n", "GATE_RC")
    c.at("input", 2)
    for i, drain in enumerate(("VIN12_FUSED", "VIN12_PROT"), 1):
        c.add(f"Q{i}", "IRLML0030", "IRLML0030", "IRLML0030TRPbF", "sot23_3",
              "SOT-23", "G S D", ("VIN12_GATE", "VIN12_MID", drain), types=["input", "passive", "passive"])
    c.divider("VIN12_UV", "VIN12_FUSED", "VIN12_UV")
    c.divider("VIN12_OV", "VIN12_FUSED", "VIN12_OV")


def buck(c, e5v):
    name, stem, raw = ("e5v", "E", "E5V_RAW") if e5v else ("comm", "C", "COMM_RAW")
    sw, en, fb, cb = [stem + "_" + s for s in ("SW", "EN", "FB", "CB")]
    c.at(name, 0)
    c.ic("U2" if e5v else "U4", "LMR51420XFDDCR", "sot23_6", "SOT-23-6",
         (GND, sw, "VIN12_PROT", fb, en, cb), "p o p i i a")
    c.cap("input", "VIN12_PROT")
    c.cap("100n", "VIN12_PROT")
    c.resistor(100000, "VIN12_PROT", en)
    c.cap("100n", cb, sw)
    c.at(name, 1)
    c.add("L1" if e5v else "L2", "Inductor", "10 uH", "MSS1260-103MLD",
          "shielded_10uH_MSS1260", "MSS1260", "1 2", (sw, raw), style="L")
    c.cap("22u", raw)
    c.cap("22u", raw)
    c.divider("E5V_FB" if e5v else "COMM_FB", raw, fb)
    if e5v:
        c.diode("D2", "SMAJ6.0A", "sma", "SMA", raw, GND, "TVS")
        c.cap("bulk", raw)
    c.at(name, 2)
    if e5v:
        c.ic("U3", "TPS2553DBVR-1", "sot23_6", "SOT-23-6",
             (raw, GND, raw, NC, "E_ILIM", "E5V"), "p p i c i s")
        c.resistor(power["dividers"]["E5V_ILIM"]["r_ohm"], "E_ILIM", GND, True)
        c.cap("100n", raw)
        c.cap("10u", "E5V")
        c.cap("100n", "E5V")
    else:
        c.add("F2", "Fuse", "1.5 A / fast", "045101.5MRL", "fuse", "Nano2 451",
              "1 2", (raw, COMM), style="F")
        c.cap("bulk", COMM)
        c.cap("bulk", COMM)
        c.cap("100n", COMM)
        c.diode("D3", "SMAJ5.0A", "sma", "SMA", COMM, GND, "TVS")


def supervisor(c):
    c.at("window", 0)
    # Power U5/U6/U7 from E5V_RAW (upstream of U3 TPS2553-1) so protected E5V loss
    # keeps window comparators active and actively pulls FAST_OK low (<2 us).
    # If E5V_RAW itself collapses, J2 interlock divider pulls EXT_INTLK_RET low at U9.5.
    c.ic("U5", "REF3425IDBVR", "sot23_6", "SOT-23-6",
         "GND GND E5V_RAW E5V_RAW VREF_2V5 VREF_2V5", "p i i p i s")
    c.cap("1u", "E5V_RAW")
    c.cap("10u", "VREF_2V5")
    c.ic("U6", "TLV9024DR", "soic_14", "SOIC-14",
         "FAST_OK FAST_OK E5V_RAW VREF_2V5 E_WUV E_WOV VREF_2V5 VREF_2V5 M_WUV M_WOV VREF_2V5 GND FAST_OK FAST_OK",
         "c c p i i i i i i i i p c c")
    c.cap("100n", "E5V_RAW")
    c.ic("U7", "TLV9022DR", "soic_8", "SOIC-8",
         "FAST_OK VREF_2V5 C_WUV GND VREF_2V5 C_WOV FAST_OK E5V_RAW", "c i i p i i c p")
    c.cap("100n", "E5V_RAW")
    for i, (rail, stem) in enumerate((("E5V", "E"), (MCU, "M"), (COMM, "C"))):
        c.at("window", 1 + i % 2)
        for edge in ("UV", "OV"):
            c.divider(f"WIN_{stem}_{edge}", rail, f"{stem}_W{edge}")
        c.resistor(4700000, "FAST_OK", stem + "_WUV",
                   note="4.7M hysteresis: E_WUV +5.85/-1.91 mV, C_WUV +1.42/-0.46 mV (within margin budget).")
    c.at("window", 2)
    c.resistor(4700, COMM, "FAST_OK")

    c.at("interlock", 0)
    c.ic("U8", "TPS3808G01DBVR", "sot23_6", "SOT-23-6",
         "DELAY_OK GND FAST_OK DELAY_CT COMM_3V3 COMM_3V3", "c p i a i p")
    c.cap("10n", "DELAY_CT")
    c.cap("100n", COMM)
    c.resistor(10000, COMM, "DELAY_OK")
    c.at("interlock", 1)
    c.jst(2, "ph", "SEND RETURN", "RUN_SEND EXT_INTLK_RET", "RUN contact")
    c.resistor(1500, "E5V_RAW", "RUN_SEND")
    c.resistor(2200, "EXT_INTLK_RET", GND)
    c.diode("D7", "BZT52C4V7-7-F", "zener", "SOD-123", "EXT_INTLK_RET", GND, "Zener")
    c.at("interlock", 2)
    c.ic("U9", "74LVC30AD,118", "soic_14", "SOIC-14",
         "FAST_OK DELAY_OK NRST MCU_TX_EN EXT_INTLK_RET COMM_3V3 GND OE_DE_n - - COMM_3V3 COMM_3V3 - COMM_3V3",
         "i i i i i i p o x x i i x p")
    c.cap("100n", COMM)
    c.resistor(10000, COMM, "OE_DE_n")
    c.resistor(470000, "NRST", GND)


def rs485(c, mode):
    c.at("buffers", 0)
    c.ic("U10", "SN74LVC244ADWR", "soic_20_ti_dw", "SOIC-20W",
         "OE_DE_n MCU_DE1 DI4 MCU_DE2 DI3 MCU_DE3 DI2 MCU_DE4 DI1 GND MCU_TX1 DE4 MCU_TX2 DE3 MCU_TX3 DE2 MCU_TX4 DE1 OE_DE_n COMM_3V3",
         "i i t i t i t i t p i t i t i t i t i p")
    c.cap("100n", COMM)
    c.at("buffers", 1)
    c.ic("U11", "SN74LVC125ADR", "soic_14", "SOIC-14",
         "GND RO1 MCU_RX1 GND RO2 MCU_RX2 GND MCU_RX3 RO3 GND MCU_RX4 RO4 GND MCU_3V3",
         "i i t i i t p t i i t i i p")
    c.cap("100n", MCU)
    # R6 (AUD-07): Reverse-blocking Schottky diode isolates COMM_3V3 from externally driven
    # RS-485 A lines (blocks 8.46 mA/ch backfeed when COMM_3V3=0 V). RN5/RN6 lowered to 330 R
    # (4605X-101-331LF, <=2%) so worst-case idle V(A-B) = 221.8 mV > 200 mV even at Vf=0.35 V.
    c.at("bias", 1)
    c.diode("D13", "MBR0520LT1G", "zener", "SOD-123", "RN5_BIAS", COMM, "Schottky")
    arrays = [(4700, GND, "MCU_DE"), (10000, MCU, "MCU_TX"), (10000, COMM, "DI"),
              (10000, COMM, "RO"), (330, "RN5_BIAS", "RS485_A"), (330, GND, "RS485_B")]
    for i, (value, common, signal) in enumerate(arrays, 1):
        c.at("bias", (i - 1) % 3)
        c.network(i, value, common, [f"{signal}{j}" for j in range(1, 5)])
    for i in range(1, 5):
        c.at("legs", i - 1)
        a, b = f"RS485_A{i}", f"RS485_B{i}"
        ro, di, de = [f"{name}{i}" for name in ("RO", "DI", "DE")]
        prep = "External BOB: fit 10k RTS to GND; remove R4 (220 ohm)."
        if mode == "socket":
            c.add(f"J{i + 2}", "BOB10124", f"BOB socket {i}", "SSW-105-01-G-S + SSW-103-01-G-S",
                  "rs485", "2.54 mm 1x05 + 1x03", "VCC DI RO RTS GND GND A B",
                  (COMM, di, ro, de, GND, GND, a, b), pieces=2, channel=i, note=prep)
        else:
            c.jst(i + 2, "xh", "VCC GND RO DI DE A B", (COMM, GND, ro, di, de, a, b),
                  f"BOB harness {i}", channel=i, note=prep)
        c.jst(i + 6, "xh", "A B GND", (a, b, GND), f"Leg {i} bus", channel=i)
        c.termination(a, b, channel=i)
        c.cap("100n", COMM, channel=i)


def morpho(c):
    # ST UM2505 rev 7, table 16. Every row is one pair of physical pads, odd/even.
    pin_rows = (
        ("PC10 PC11 PC12 PD2 VDD E5V BOOT0 GND NC NC NC IOREF PA13 NRST PA14 3V3 "
         "PA15 5V GND GND PB7 GND PC13 VIN PC14 NC PC15 PA0 PF0 PA1 PF1 PA4 VBAT PB0 PC2 PC1 PC3 PC0"),
        ("PC9 PC8 PB8 PC6 PB9 PC5 VREFP USB5V GND NC PA5 PA12 PA6 PA11 PA7 PB12 "
         "PB6 PB11 PC7 GND PA9 PB2 PA8 PB1 PB10 PB15 PB4 PB14 PB5 PB13 PB3 AGND PA10 PC4 PA2_PC4 NC PA3_PC5 NC"))
    net_rows = (
        ("MCU_TX1 MCU_RX1 MCU_TX4 MCU_RX4 - E5V - GND - - - - - NRST - MCU_3V3 "
         "MCU_DE1 - GND GND TOF_XSHUT3 GND - - - - - LIDAR_SYNC_MCU - DOCK_PRESENT - IMU_CS_ACC - IMU_CS_GYR IMU_INT1_ACC LED_RUN IMU_INT3_GYR LED_CAN"),
        ("INA_SDA INA_SCL - TOF_XSHUT1 TOF_XSHUT4 MCU_RX2 - - GND - IMU_SCK MCU_DE2 IMU_MISO ESTOP_SENSE IMU_MOSI CAN_RX "
         "CHG_HEALTHY MCU_RX3 TOF_XSHUT2 GND TOF_SCL MCU_TX_EN TOF_SDA BUZZER_PWM MCU_TX3 CAN_STB MCU_DE4 MCU_DE3 CHG_ACTIVE CAN_TX - GND LED_FAULT MCU_TX2 - - - -"))
    for i, (names, nets) in enumerate(zip(pin_rows, net_rows)):
        c.at("morpho", i)
        types = ["passive"] * 38
        if i == 0:
            types[15] = "power_out"
        name = ("CN7", "CN10")[i]
        c.add(f"J{11 + i}", name, f"Nucleo {name}", "SSW-119-03-G-D", "morpho_socket",
              "2.54 mm 2x19", names, nets, types=types, style="odd_even")


def interfaces(c):
    for i, (pins, nets) in enumerate([("TXD GND VCC RXD", "CAN_TX GND COMM_3V3 CAN_RX"),
                                     ("VIO CANL CANH STB", "MCU_3V3 CANL CANH CAN_STB")]):
        c.at("can", i)
        c.add(f"J{13+i}", f"FA249_row{i+1}", f"FA249 / {1+i*4}-{4+i*4}",
              "SSW-104-01-G-S", "fa249_independent_socket_row", "2.54 mm 1x04", pins, nets,
              note="Rotate second row 180 deg: J14.1 at DIP pin 5. [실물측정필요]")
        c.cap("100n", (COMM, MCU)[i])
    c.at("can", 2)
    c.jst(15, "xh", "CANH CANL GND", "CANH CANL GND", "CAN-FD bus")
    c.termination("CANH", "CANL")

    c.at("sensors", 0)
    c.add("J16", "BST00767", "BMI088 shuttle", "LPPB071NFFN-RC + LPPB091NFFN-RC",
          "bmi088", "1.27 mm 1x07 + 1x09",
          "VDD VDDIO GND GPIO0 GPIO1 INT1 INT2 CS SCK SDO SDI CS_GYR PS GPIO6 GPIO7 PROM_RW",
          "MCU_3V3 MCU_3V3 GND - - IMU_INT1_ACC IMU_INT3_GYR IMU_CS_ACC IMU_SCK IMU_MISO IMU_MOSI IMU_CS_GYR GND - - -",
          pieces=2, note="P1.1-7 = pads 1-7; P2.1-9 = pads 8-16. PS low selects gyro SPI.")
    c.cap("100n", MCU)
    for i in range(1, 5):
        c.at("sensors", 1 + (i - 1) // 2)
        c.jst(i + 16, "ph", "3V3 GND SCL SDA XSHUT",
              (MCU, GND, "TOF_SCL", "TOF_SDA", f"TOF_XSHUT{i}"), f"ToF {i}")
    c.at("sensors", 0)
    c.jst(21, "ph", "3V3 GND SCL SDA", "MCU_3V3 GND INA_SCL INA_SDA", "INA228 logic")
    for i, net in enumerate(("TOF_SCL", "TOF_SDA")):
        c.at("sensors", i + 1)
        c.resistor(4700, MCU, net, status="DNI", note="DNP; #3415 modules provide pullups.")

    c.at("signals", 0)
    c.add("J22", "GH_SYNC", "LiDAR SYNC", "SM04B-GHS-TB(LF)(SN)", "jst_gh_4_side_entry",
          "JST GH 1x04 side entry", "SYNC GND NC NC SHELL SHELL", "SYNC_IN GND - - GND GND",
          numbers=("1", "2", "3", "4", "MP", "MP"))
    c.resistor(1500, "SYNC_IN", "LIDAR_SYNC_MCU")
    c.resistor(1500, MCU, "SYNC_IN",
               note="ML-X120 open-collector optocoupler pull-up (2.07 mA @ 3.3 V; OEM 1-10 mA spec, TIM2_CH1 falling edge).")
    clamp(c, "D8", "LIDAR_SYNC_MCU")
    c.at("signals", 1)
    for i, (line, color, mpn) in enumerate([("CAN", "Green", "WP710A10GD"),
                                            ("RUN", "Green", "WP710A10GD"),
                                            ("FAULT", "Red", "WP710A10ID")], 4):
        node = "LED_" + line + "_A"
        c.resistor(1000, "LED_" + line, node)
        c.add(f"D{i}", "LED", color, mpn, "led_3mm", "3 mm radial", "K A",
              (GND, node), style="LED")
    c.at("signals", 2)
    c.jst(23, "ph", "3V3 SW", "MCU_3V3 BUZZ_SW", "Piezo")
    c.add("Q3", "BSS138", "BSS138", "BSS138-7-F", "sot23_3", "SOT-23",
          "G S D", "BUZZ_GATE GND BUZZ_SW", types=["input", "passive", "passive"])
    c.resistor(100, "BUZZER_PWM", "BUZZ_GATE")
    c.resistor(1000, MCU, "BUZZ_SW")
    c.network(8, 10000, GND, ["MCU_TX_EN", "LED_FAULT", "BUZZER_PWM", "BUZZ_GATE"])
    c.at("bias", 1)
    c.network(7, 10000, MCU, ["IMU_CS_ACC", "IMU_CS_GYR", "CAN_STB", "CAN_TX"])

    c.at("dock", 0)
    c.jst(24, "xh", "PROT GND DOCK ACTIVE HEALTHY",
          "MCU_3V3_PROT GND DOCK_PRESENT_EXT CHG_ACTIVE_EXT CHG_HEALTHY_EXT", "Dock reserve")
    c.resistor(470, MCU, "MCU_3V3_PROT",
               note="470R common feed: 2.56 V w/ 4 closed inputs (25.5 mW dead-short <= 63 mW 0402); clear PWR_CR3.UCPD_DBDIS.")
    c.jst(25, "ph", "PROT SENSE", "MCU_3V3_PROT ESTOP_EXT", "E-stop aux")
    signals = ["DOCK_PRESENT", "CHG_ACTIVE", "CHG_HEALTHY", "ESTOP_SENSE"]
    for i, net in enumerate(signals):
        c.at("dock", 1 + i // 2)
        c.resistor(1000, "ESTOP_EXT" if i == 3 else net + "_EXT", net)
        clamp(c, f"D{9+i}", net)
    c.at("dock", 0)
    c.network(9, 10000, GND, signals)


def clamp(c, ref, net):
    c.add(ref, "BAT54S", "BAT54S", "BAT54S,215", "sot23_3", "SOT-23",
          "A1 K2 K1/A2", (GND, MCU, net))


def bringup(c):
    for i, net in enumerate((GND, "VIN12_PROT", "E5V", COMM, MCU, "FAST_OK", "OE_DE_n", "DE1")):
        c.at("probe", i % 4)
        c.add(f"TP{i+1}", "Probe", net, "", "test_pad", "1.5 mm copper", "TP", [net],
              style="TP", pieces=0)
    for i in range(1, 5):
        c.at("probe", i - 1)
        c.add(f"H{i}", "Mount", "M3 NPTH", "", "m3_isolated_npth", "3.2 mm NPTH", (), (),
              style="H", pieces=0)


# Page is read down each column. The lane assignments keep related parts together.
PANELS = [
    [("input", "12 V input and protection", 3,
      ["J1 accepts either 12 V source. Q1/Q2 share the source node.",
       "Input window 10.05-14.20 V nominal."]),
     ("e5v", "Nucleo supply", 3,
      ["5.003 V nominal. Sense E5V after the TPS2553 latch-off switch.",
       "330 uF reservoir before U3. Calculated ILIM 390.9-487.3 mA."]),
     ("comm", "Communications supply", 3,
      ["3.318 V nominal. Sense COMM_3V3 after F2."]),
     ("interlock", "RUN contact and delayed transmit enable", 3,
      ["Open contact or low permission input disables both U10 banks.",
       "External motor power cutoff is independent of J2 and J25."]),
     ("probe", "Bring-up pads and M3 mounting holes", 4, [])],
    [("window", "Three-rail window supervisor", 3,
      ["U6 and U7 share open-drain FAST_OK (powered by E5V_RAW; sense protected E5V at CN7 and COMM_3V3 at bus).",
       "4.7 M hysteresis (R18/R23/R28): E_WUV +5.85/-1.91 mV, C_WUV +1.42/-0.46 mV. Verify E5V collapse & re-arm on bench."]),
     ("buffers", "Transmit and receive buffers", 2,
      ["U10 disables DE and DI together. U11 receives on the MCU supply."]),
     ("bias", "Reset states and bus bias", 3,
      ["SIP5 pin 1 is common. RO idles high on COMM_3V3 at the U11 inputs."]),
     ("legs", "Independent RS-485 leg buses", 4,
      ["Each BOB requires its own 10 k RTS pulldown and removal of R4 (220 R).",
       "Carrier termination 120 R per leg. Fit J3/J7 first for the one-leg fixture."])],
    [("morpho", "NUCLEO-G474RE / MB1367", 2,
      ["ST UM2505 table 16: CN10.32 is AGND. Alternate PC4/PC5 on CN10.35/37 are left open.",
       "Verify JP5 5-6, JP6, SB3/33 and GPIO bridge settings on the installed board."]),
     ("can", "CAN-FD adapter and bus", 3,
      ["J14.1 is DIP pin 5. Rotate J14 opposite J13. Measure FA249 row spacing before layout release."]),
     ("sensors", "Inertial, distance and current sensors", 3,
      ["J16 P2.6 selects gyro SPI. Firmware holds XSHUT low before addressing the four ToF sensors."]),
     ("signals", "LiDAR sync, status LEDs and piezo", 3,
      ["J22 shield tabs return to GND. LEDs are active high. RN8 holds PWM and the piezo gate low."]),
     ("dock", "Dock status and auxiliary E-stop sense", 3,
      ["J24 accepts active-high status through dry contacts. PB6 low means health unconfirmed."])],
]


def fmt(value):
    return f"{value:.4f}".rstrip("0").rstrip(".") or "0"


def xy(x, y):
    return f"{fmt(x)} {fmt(y)}"


def snap(value):
    return round(value / 1.27) * 1.27


def fx(size, justify="", bold=False):
    align = f" (justify {justify})" if justify else ""
    return f"(effects (font (size {xy(size, size)})" + (" (bold yes)" if bold else "") + f"){align})"


def prop(name, value, x=0, y=0, size=1.2, hide=False):
    hidden = " (hide yes)" if hide else ""
    return f"(property {quoted(name)} {quoted(value)} (at {xy(x,y)} 0){hidden} {fx(size)})"


STROKE = "(stroke (width 0.24) (type default))"
FILL = "(fill (type none))"


def line(points, fill="none"):
    pts = " ".join(f"(xy {xy(x,y)})" for x, y in points)
    return f"(polyline (pts {pts}) {STROKE} (fill (type {fill})))"


def rect(x1, y1, x2, y2, fill="none"):
    return (f"(rectangle (start {xy(x1,y1)}) (end {xy(x2,y2)}) "
            f"{STROKE} (fill (type {fill})))")


def circle(x, y, radius):
    return f"(circle (center {xy(x,y)}) (radius {fmt(radius)}) {STROKE} {FILL})"


def drawing(part):
    """Return graphics, pin connection coordinates, and body extents (Y up)."""
    style = part.style
    two = style in {"R", "F", "L", "C", "CP", "LED", "TVS", "Zener", "Schottky"}
    if two:
        geom = []
        if style in {"F", "R"}:
            geom.append(rect(-2.54, 0.95, 2.54, -0.95))
            if style == "F":
                geom.append(line([(-2.54, 0), (2.54, 0)]))
        elif style in {"C", "CP"}:
            for sign in (-1, 1):
                x = sign * 0.46
                geom.extend([line([(x, -1.35), (x, 1.35)]), line([(x, 0), (2.54 * sign, 0)])])
            if style == "CP":
                geom.extend([line([(-1.95, 1.35), (-1.05, 1.35)]), line([(-1.5, 0.9), (-1.5, 1.8)])])
        elif style == "L":
            for i in range(4):
                x = -2.54 + i * 1.27
                geom.append(f"(arc (start {xy(x,0)}) (mid {xy(x+0.635,0.635)}) "
                            f"(end {xy(x+1.27,0)}) {STROKE} {FILL})")
        else:
            # Pad 1 is the cathode on both SMT diodes and the radial LEDs.
            geom.extend([line([(-1.1, -1.2), (-1.1, 1.2)]),
                         line([(1.1, 1.2), (-1.1, 0), (1.1, -1.2), (1.1, 1.2)], "outline"),
                         line([(-2.54, 0), (-1.1, 0)]), line([(1.1, 0), (2.54, 0)])])
            if style in {"TVS", "Zener", "Schottky"}:
                geom.extend([line([(-1.55, 1.4), (-1.1, 1.2)]), line([(-1.1, -1.2), (-0.65, -1.4)])])
            if style == "LED":
                for x in (0.1, 1.1):
                    geom.append(line([(x, -1.65), (x - 0.7, -2.4), (x - 0.25, -2.28)]))
        return geom, [(-3.81, 0, 0, 1.27), (3.81, 0, 180, 1.27)], 2.54, 2.54
    if style in ("H", "TP", "flag"):
        if style == "H":
            return [circle(0, 0, 1.8), circle(0, 0, 0.95)], [], 2.54, 2.54
        geom = [circle(0, 0, 0.8)] if style == "TP" else [line([(-1, 0), (0, 1), (1, 0), (0, -1), (-1, 0)])]
        return geom, [(-2.54, 0, 0, 1.75)], 1.27, 1.27

    if part.symbol in {"IRLML0030", "BSS138"}:
        # Common-source pair and its intrinsic diodes must be readable on paper.
        geom = [line([(-3.81, 0), (-2, 0)]), line([(-2, -1.85), (-2, 1.85)])]
        for base in (-2.54, -0.55, 1.44):
            geom.append(line([(-1, base), (-1, base + 1.1)]))
        for y in (-2.54, 2.54):
            geom.append(line([(-1, y), (5.08, y)]))
        geom.extend([line([(1.6, -2.54), (1.6, 0), (-0.8, 0)]),
                     line([(-0.8, 0), (0.35, 0.55), (0.35, -0.55), (-0.8, 0)], "outline"),
                     line([(3.2, -2.54), (3.2, -0.72)]),
                     line([(2.55, -0.72), (3.2, 0.72), (3.85, -0.72), (2.55, -0.72)], "outline"),
                     line([(2.5, 0.72), (3.9, 0.72)]), line([(3.2, 0.72), (3.2, 2.54)])])
        return geom, [(-6.35, 0, 0, 2.54), (7.62, -2.54, 180, 2.54), (7.62, 2.54, 180, 2.54)], 3.81, 3.81
    if part.symbol == "BAT54S":
        geom = [line([(-5.08, 0), (-3.25, 0)]), line([(-1.75, 0), (1.75, 0)]),
                line([(3.25, 0), (5.08, 0)]), line([(0, 0), (0, 3.81), (5.08, 3.81)])]
        for x in (-2.5, 2.5):
            geom.extend([line([(x - 0.75, 0.85), (x + 0.75, 0), (x - 0.75, -0.85), (x - 0.75, 0.85)], "outline"),
                         line([(x + 1.15, 0.65), (x + 1.15, 0.85), (x + 0.75, 0.85), (x + 0.75, -0.85), (x + 0.35, -0.85), (x + 0.35, -0.65)])])
        return geom, [(-7.62, 0, 0, 2.54), (7.62, 0, 180, 2.54), (7.62, 3.81, 180, 2.54)], 5.08, 1.27
    count = len(part.names)
    if style == "odd_even":
        sides = [list(range(0, count, 2)), list(range(1, count, 2))]
    elif part.symbol == "SIP5_Bussed":
        sides = [[0], list(range(1, 5))]
    elif part.symbol == "BST00767":
        sides = [list(range(7)), list(range(7, 16))]
    elif part.symbol == "BOB10124":
        sides = [list(range(5)), list(range(5, 8))]
    else:
        mid = (count + 1) // 2
        sides = [list(range(mid)), list(range(mid, count))]
    rows = max(map(len, sides))
    half = 8.89
    height = rows * 3.81
    geom = [rect(-half, 1.905, half, 1.905 - height, "background")]
    if part.symbol == "SIP5_Bussed":
        geom.extend([line([(-half, 0), (-4.5, 0)]), line([(-4.5, 0), (-4.5, -3 * 3.81)])])
        for i in range(4):
            y = -i * 3.81
            geom.extend([line([(-4.5, y), (-1.4, y)]), rect(-1.4, y + 0.66, 2.4, y - 0.66),
                         line([(2.4, y), (half, y)])])
    ports = [None] * count
    for side, indices in enumerate(sides):
        for row, idx in enumerate(indices):
            ports[idx] = ((1 if side else -1) * (half + 2.54), -row * 3.81, 180 if side else 0, 2.54)
    return geom, ports, 1.905, height - 1.905


def symbol(part, qualified=False):
    key = part.symbol
    prefix = re.sub(r"\d+$", "", part.ref)
    virtual = part.style == "flag"
    graphic, ports, top, _ = drawing(part)
    hidden = "" if part.style in ("block", "odd_even") else " (hide yes)"
    names_hidden = " (hide yes)" if key in {"IRLML0030", "BSS138", "BAT54S", "SIP5_Bussed"} else hidden
    display = ("CarrierNext:" if qualified else "") + key
    flags = "(power global)" if virtual else ""
    bom = "yes" if part.pieces else "no"
    lines = [f"(symbol {quoted(display)} {flags} (pin_numbers{hidden}) (pin_names (offset 0.7){names_hidden})",
             f"(exclude_from_sim no) (in_bom {bom}) (on_board {'no' if virtual else 'yes'})",
             prop("Reference", prefix, 0, top + 4.5, hide=virtual),
             prop("Value", key, 0, top + 2), prop("Footprint", "", hide=True),
             prop("Datasheet", "", hide=True), prop("Description", "", hide=True),
             f'(symbol "{key}_0_1"', *graphic, ")", f'(symbol "{key}_1_1"']
    for name, num, kind, (x, y, a, length) in zip(part.names, part.numbers, part.types, ports):
        lines.append(f"(pin {kind} line (at {xy(x,y)} {a}) (length {fmt(length)}) "
                     f"(name {quoted(name)} {fx(1.05)}) (number {quoted(num)} {fx(0.95)}))")
    return "\n".join(lines + [")", ")"])


def instance(p, x, y):
    top = drawing(p)[2]
    virtual = p.style == "flag"
    lines = [f'(symbol (lib_id "CarrierNext:{p.symbol}") (at {xy(x,y)} 0) (unit 1)',
             f"(exclude_from_sim no) (in_bom {'yes' if p.pieces else 'no'}) "
             f"(on_board {'no' if virtual else 'yes'}) (dnp {'yes' if p.status=='DNI' else 'no'})",
             f'(uuid "{uid(p.ref)}")', prop("Reference", p.ref, x, y - top - 4.25, 1.4, virtual),
             prop("Value", p.value, x, y - top - 1.9, 1.15, virtual or p.style == "TP"),
             prop("Footprint", p.footprint, x, y, hide=True), prop("Datasheet", "", x, y, hide=True),
             prop("Description", p.note, x, y, hide=True), prop("MPN", p.mpn, x, y, hide=True),
             prop("Package", p.package, x, y, hide=True)]
    for i, num in enumerate(p.numbers):
        lines.append(f'(pin {quoted(num)} (uuid "{uid(f"{p.ref}/pin/{i}")}"))')
    lines.append(f'(instances (project "{PROJECT}" (path "/{uid(PROJECT)}" '
                 f'(reference "{p.ref}") (unit 1))))\n)')
    return "\n".join(lines)


def text_item(value, x, y, size, bold=False):
    return f'(text {quoted(value)} (at {xy(x,y)} 0) {fx(size,"left",bold)} (uuid "{uid(f"text/{value}/{x}/{y}")}"))'


def wire(x1, y1, x2, y2):
    a, b = xy(x1, y1), xy(x2, y2)
    return f'(wire (pts (xy {a}) (xy {b})) (stroke (width 0) (type default)) (uuid "{uid(a+"/"+b)}"))'


def lane_draw(parts, x, top):
    result, terminals = [], defaultdict(list)
    for p in parts:
        _, ports, above, below = drawing(p)
        y = snap(top + above + 6.35)
        result.append(instance(p, x, y))
        for i, ((px, py, angle, _), net) in enumerate(zip(ports, p.nets)):
            pin_x, pin_y = x + px, y - py
            key = uid(f"{p.ref}/net/{i}")
            if net == NC:
                result.append(f'(no_connect (at {xy(pin_x,pin_y)}) (uuid "{key}"))')
                continue
            side = 1 if angle == 180 else -1
            # Keep vertical common rails outside all capacitor/resistor value fields.
            stub = 7.62 if p.style in {"C", "CP", "R", "F", "L", "Zener", "TVS", "LED", "Schottky"} else 2.54
            end_x = pin_x + side * stub
            result.append(wire(pin_x, pin_y, end_x, pin_y))
            terminals[side].append((net, end_x, pin_y, key))
        top = y + below + 2.54
    # Join consecutive terminals of the same net on the same side of a lane.
    for side, pins in terminals.items():
        groups = []
        for pin in pins:
            if groups and groups[-1][-1][:2] == pin[:2] and pin[2] - groups[-1][-1][2] < 18:
                groups[-1].append(pin)
            else:
                groups.append([pin])
        for group in groups:
            net, ex, ey, key = group[0]
            a = 0 if side > 0 else 180
            result.append(f'(global_label {quoted(net)} (shape passive) (at {xy(ex,ey)} {a}) '
                          f'{fx(1.05,"left" if side>0 else "right")} (uuid "{key}"))')
            for previous, current in zip(group, group[1:]):
                result.append(wire(ex, previous[2], ex, current[2]))
            if len(group) > 1:
                for _, jx, jy, jid in group[:-1]:
                    result.append(f'(junction (at {xy(jx,jy)}) (diameter 0) (color 0 0 0 0) (uuid "{uid(jid+"/junction")}"))')
    return result, top


def flags(c):
    for i, net in enumerate(("VIN12_FUSED", "VIN12_PROT", "E5V_RAW", COMM)):
        ref = f"#FLG0{i+1}"
        c.parts[ref] = Part(ref, "PWR_FLAG", "PWR_FLAG", "", "", "", ("pwr",), ("1",), (net,),
                            ("power_out",), "probe", i, pieces=0, style="flag")


def schematic(c, mode, dest):
    defs = {}
    for p in c.parts.values():
        if p.symbol in defs:
            other = defs[p.symbol]
            if (p.names, p.types, p.numbers, p.style) != (other.names, other.types, other.numbers, other.style):
                raise ValueError(f"incompatible uses of symbol {p.symbol}")
        else:
            defs[p.symbol] = p
    ordered = [defs[k] for k in sorted(defs)]
    library = '(kicad_symbol_lib (version 20251024) (generator "carrier_next")\n'
    write(dest / "CarrierNext.kicad_sym", library + "\n".join(symbol(p) for p in ordered) + "\n)")
    write(dest / "sym-lib-table", '(sym_lib_table (version 7)\n'
          '  (lib (name "CarrierNext") (type "KiCad") (uri "\u0024{KIPRJMOD}/CarrierNext.kicad_sym") '
          '(options "") (descr "HyperNova Carrier Next; CERN-OHL-S-2.0"))\n)')
    out = [f'(kicad_sch (version 20260306) (generator "carrier_next") (generator_version "3B")',
           f'(uuid "{uid(PROJECT)}") (paper "A1")',
           '(title_block (title "HyperNova | Nucleo carrier") (date "2026-12-04") '
           f'(rev "R3B / {mode}") (company "HyperNova") (comment 1 "CERN-OHL-S-2.0"))',
           "(lib_symbols", *(symbol(p, True) for p in ordered), ")",
           text_item("HyperNova   /   Nucleo carrier", 16, 17.5, 3.4, True),
           text_item(f"R3B     /     {mode.upper()}     /     4-CHANNEL HARDWARE", 565, 17.5, 1.65)]
    for col, panels in enumerate(PANELS):
        x0 = (14, 286, 558)[col]
        width = 268
        y = 25
        sections = []
        for name, title, n, notes in panels:
            lanes = [[p for p in c.parts.values() if (p.section, p.lane) == (name, i)] for i in range(n)]
            heights = [lane_draw(parts, 0, 0)[1] for parts in lanes]
            sections.append((name, title, n, notes, lanes, max(heights) + 18 + 3.5 * len(notes)))
        limit = (577, 577, 538)[col]
        spare = limit - y - sum(s[-1] for s in sections) - 4 * (len(sections) - 1)
        if spare < 0:
            raise ValueError(f"A1 column {col+1} overflows by {-spare:.1f} mm")
        for name, title, n, notes, lanes, h in sections:
            height = h + spare / len(sections)
            out.append(f'(rectangle (start {xy(x0,y)}) (end {xy(x0+width,y+height)}) '
                       f'(stroke (width 0.25) (type default)) {FILL} (uuid "{uid(name)}"))')
            out.append(text_item(title, x0 + 3, y + 4.25, 2.15, True))
            for j, note in enumerate(notes):
                out.append(text_item(note, x0 + 3, y + 8.5 + j * 3.5, 1.2))
            content_top = y + 11.5 + 3.5 * len(notes)
            for i, parts in enumerate(lanes):
                center = snap(x0 + width * (i + 0.5) / n)
                elems, bottom = lane_draw(parts, center, content_top)
                if bottom > y + height:
                    raise ValueError(f"{name} drawing extends outside frame")
                out.extend(elems)
            y += height + 4
    out.extend(['(sheet_instances (path "/" (page "1")))', '(embedded_fonts no)', ')'])
    write(dest / SCH.name, "\n".join(out))


@lru_cache(None)
def pad_table(footprint):
    lib, name = footprint.split(":")
    folder = OUT if lib == "CarrierNext" else FPLIB
    source = folder / (lib + ".pretty") / (name + ".kicad_mod")
    tree = parse_sexpr(source.read_text(encoding="utf-8-sig"))
    return [(pad[1], pad[2]) for pad in children(tree, "pad")
            if pad[2] in ("smd", "thru_hole") and any(x.endswith(".Cu") for x in field(pad, "layers"))]


def check_footprints(parts):
    for p in parts:
        numbers = Counter(n for n, _ in pad_table(p.footprint))
        if numbers != Counter(p.numbers):
            raise ValueError(f"{p.ref} {p.footprint}: physical pads {numbers} vs symbol {p.numbers}")


def pcb_manifest(parts, mode, xml):
    root = ET.parse(xml)
    components = {e.get("ref"): e for e in root.findall("./components/comp")}
    refs = {p.ref for p in parts}
    if set(components) != refs:
        raise ValueError(f"KiCad ref mismatch: {refs.symmetric_difference(components)}")
    actual = defaultdict(dict)
    functions = defaultdict(dict)
    types = defaultdict(dict)
    for net in root.findall("./nets/net"):
        for node in net.findall("node"):
            ref, number = node.get("ref"), node.get("pin")
            actual[ref][number] = net.get("name")
            functions[ref][number] = node.get("pinfunction", "")
            types[ref][number] = node.get("pintype", "")
    rows = []
    for p in parts:
        e = components[p.ref]
        stamp = e.findtext("tstamps", "").strip()
        if (e.findtext("footprint"), stamp) != (p.footprint, uid(p.ref)):
            raise ValueError(f"{p.ref}: KiCad footprint/UUID mismatch: {stamp}")
        pins = actual[p.ref]
        if set(pins) != set(p.numbers):
            raise ValueError(f"{p.ref}: KiCad pin inventory mismatch: {pins}")
        for num, net in zip(p.numbers, p.nets):
            match = pins[num].startswith("unconnected-(") if net == NC else pins[num] == net
            if not match:
                raise ValueError(f"{p.ref}.{num}: expected {net}, KiCad exported {pins[num]}")
        rows.append(dict(ref=p.ref, value=p.value, symbol="CarrierNext:" + p.symbol, footprint=p.footprint,
                         uuid=stamp, path="/" + stamp, pins=pins, pin_names=dict(zip(p.numbers, p.names)),
                         pin_functions=functions[p.ref], pin_types=types[p.ref],
                         fields={f.get("name"): f.text or "" for f in e.findall("./fields/field")},
                         no_connect =[n for n, v in zip(p.numbers, p.nets) if v == NC],
                         physical_copper_pads=len(p.numbers), exclude_from_bom=not p.pieces,
                         dnp=p.status == "DNI", channel=p.channel))
    return dict(schema=1, project=PROJECT, sheet_uuid=uid(PROJECT), bob_mode=mode,
                license="CERN-OHL-S-2.0",
                pin_convention="KiCad XML exported net names including explicit unconnected nets. MP occurs twice on J22. H1-H4 are isolated NPTH.",
                pcb_transfer="Copy path, footprint, value, fields, population flags and numbered pad nets exactly. J14.1 corresponds to FA249 pin 5.",
                engineering_review=["Measure FA249 socket spacing before board release.",
                                    "4.7 M hysteresis (R18/R23/R28): E_WUV +5.85/-1.91 mV, C_WUV +1.42/-0.46 mV. Verify E5V dynamic collapse on bench."],
                components=rows)


def make_bom(parts, channels, mode, dest):
    headers = ["Scope", "Reference", "Value", "MPN", "Package", "Footprint", "Quantity", "Status", "Notes"]
    refs = pieces = joints = 0
    with (dest / f"bom-{channels}ch.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        w = csv.writer(stream, lineterminator="\n")
        w.writerow(headers)
        for p in parts:
            if not p.pieces:
                continue
            status = "DNI" if p.channel > channels else p.status
            fit = status != "DNI"
            refs += int(fit)
            pieces += p.pieces * fit
            joints += len(pad_table(p.footprint)) * fit
            for mpn in p.mpn.split(" + "):
                w.writerow(["Carrier", p.ref, p.value, mpn, p.package, p.footprint, int(fit), status, p.note])
        for i in range(1, 5):
            fit = i <= channels
            status = ("OWNED" if i <= 2 else "BUY") if fit else "DNI"
            w.writerow(["External", f"J{i+2}", "RS-485 module", "BOB-10124", "SparkFun breakout", "",
                        int(fit), status, "Remove R4 (220 ohm). Solder 10k RTS-GND at the module."])
            w.writerow(["External", f"J{i+2}", "RTS pulldown", "RC0402FR-0710KL", "0402 / 1005 metric", "",
                        int(fit), "BUY" if fit else "DNI", "Module rework; insulate leads or use an external adapter."])
        for label, mpn, package in [("CAN adapter", "FA249", "SOIC-8 to DIP carrier"),
                                     ("CAN-FD transceiver", "TCAN3413DR", "SOIC-8")]:
            w.writerow(["External", "J13/J14", label, mpn, package, "", 1, "OWNED", "Measure adapter before placing J14."])
    print(f"{channels}ch {mode}: {refs} carrier refs, {pieces} physical parts, {joints} solder joints; "
          f"delta vs P2.5 4ch (142/549): {pieces-142:+d}/{joints-549:+d}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bob-mode", choices=("socket", "flying"), default="socket")
    args = parser.parse_args()
    c = Circuit()
    input_stage(c)
    buck(c, True)
    buck(c, False)
    supervisor(c)
    rs485(c, args.bob_mode)
    morpho(c)
    interfaces(c)
    bringup(c)
    flags(c)
    parts = [p for p in c.parts.values() if p.footprint]
    check_footprints(parts)
    with tempfile.TemporaryDirectory() as temp:
        # KiCad writes project-local viewer settings during ERC. Run in a mirror
        # so changing population never disturbs an engineer's active project.
        dest = Path(temp)
        for name in ("fp-lib-table", PROJECT + ".kicad_pro"):
            shutil.copy2(OUT / name, dest / name)
        shutil.copytree(OUT / "CarrierNext.pretty", dest / "CarrierNext.pretty")
        schematic(c, args.bob_mode, dest)
        sch = str(dest / SCH.name)
        xml = dest / "connectivity.xml"
        subprocess.run([CLI, "sch", "export", "netlist", "--format", "kicadxml", "-o", str(xml), sch], check=True)
        data = pcb_manifest(parts, args.bob_mode, xml)
        write(dest / "netlist.json", json.dumps(data, indent=2, ensure_ascii=False))
        print(f"{len(parts)} refs; {sum(len(p.numbers) for p in parts)} copper pads; "
              f"{len({p.footprint for p in parts})} footprints; all nets match KiCad XML")
        for channels in (1, 2, 4):
            make_bom(parts, channels, args.bob_mode, dest)
        subprocess.run([CLI, "sch", "erc", "--severity-all", "--exit-code-violations", "--format", "json",
                        "--output", str(dest / "erc.json"), sch], check=True)
        pdf = PROJECT + "-schematic.pdf"
        subprocess.run([CLI, "sch", "export", "pdf", "--output", str(dest / pdf), sch], check=True)
        for name in (SCH.name, "CarrierNext.kicad_sym", "sym-lib-table", "netlist.json",
                     "bom-1ch.csv", "bom-2ch.csv", "bom-4ch.csv", "erc.json", pdf):
            shutil.copyfile(dest / name, OUT / name)


if __name__ == "__main__":
    main()




