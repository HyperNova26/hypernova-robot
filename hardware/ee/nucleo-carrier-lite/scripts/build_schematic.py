#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Build the L1 schematic and verify the pin manifest by KiCad XML round-trip."""
import csv
from collections import Counter, defaultdict
from dataclasses import dataclass
from functools import lru_cache
import json
from pathlib import Path
import re
import subprocess
import shutil
import tempfile
import uuid
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "kicad"
PROJECT = "nucleo-carrier-lite"
SCH = OUT / (PROJECT + ".kicad_sch")
NS = uuid.UUID("588aa260-60d9-4328-8763-43d9145128ff")
NC = "-"
GND, MCU, COMM = "GND", "MCU_3V3", "COMM_3V3"
INSTALL = Path("C:/Program Files/KiCad/10.0")
CLI = str(INSTALL / "bin/kicad-cli.exe")
FPLIB = INSTALL / "share/kicad/footprints"
FP = {
    "termination_120ohm_1pct_quarter_watt": "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P7.62mm_Horizontal",
    "ceramic_0805": "Capacitor_SMD:C_0805_2012Metric_Pad1.18x1.45mm_HandSolder",
    "ceramic_1206": "Capacitor_SMD:C_1206_3216Metric_Pad1.33x1.80mm_HandSolder",
    "sot23_3": "Package_TO_SOT_SMD:SOT-23",
    "soic_14": "Package_SO:SOIC-14_3.9x8.7mm_P1.27mm",
    "soic_20_ti_dw": "Package_SO:SOIC-20W_7.5x12.8mm_P1.27mm",
    "fa249_independent_socket_row": "Connector_PinSocket_2.54mm:PinSocket_1x04_P2.54mm_Vertical",
    "jst_xh_2": "Connector_JST:JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical",
    "jst_xh_3": "Connector_JST:JST_XH_B3B-XH-A_1x03_P2.50mm_Vertical",
    "jst_xh_5": "Connector_JST:JST_XH_B5B-XH-A_1x05_P2.50mm_Vertical",
    "jst_ph_2": "Connector_JST:JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical",
    "jst_ph_5": "Connector_JST:JST_PH_B5B-PH-K_1x05_P2.00mm_Vertical",
    "jst_gh_4_side_entry": "Connector_JST:JST_GH_SM04B-GHS-TB_1x04-1MP_P1.25mm_Horizontal",
    "led_3mm": "LED_THT:LED_D3.0mm",
    "test_pad": "TestPoint:TestPoint_Pad_D1.5mm",
    "m3_isolated_npth": "MountingHole:MountingHole_3.2mm_M3",
    "bmi088": "CarrierNext:Bosch_BST00767_Socket_1p27mm",
    "rs485": "CarrierNext:SparkFun_BOB10124_DualSocket",
    "morpho_socket": "CarrierNext:Morpho_Socket_2x19_P2.54mm_Top_Mating",
    "r": "Resistor_SMD:R_0805_2012Metric",
    "fuse18": "Fuse:Fuse_1812_4532Metric",
    "fuse12": "Fuse:Fuse_1206_3216Metric",
    "smb": "Diode_SMD:D_SMB",
    "sma": "Diode_SMD:D_SMA",
    "zener": "Diode_SMD:D_SOD-123",
    "ps": "CarrierLite:MillMax_801-43-003-10-012000"
}

TOKEN = re.compile(r'\s+|;[^\n]*|[()]|"(?:\\.|[^"\\])*"|[^()\s";]+', re.S)
ESCAPES = {"n": "\n", "r": "\r", "t": "\t", '"': '"', "\\": "\\"}


def parse_sexpr(text):
    """Read one balanced expression; distinguish quoted parentheses from syntax."""
    roots = []
    stack = [roots]
    pos = 0
    while pos < len(text):
        match = TOKEN.match(text, pos)
        if not match:
            raise ValueError(f"invalid string/token at character {pos}")
        token = match[0]
        pos = match.end()
        if token.isspace() or token.startswith(";"):
            continue
        if token == "(":
            child = []
            stack[-1].append(child)
            stack.append(child)
        elif token == ")":
            if len(stack) == 1:
                raise ValueError(f"unexpected ')' at character {pos - 1}")
            stack.pop()
        else:
            if token.startswith('"'):
                token = re.sub(r"\\(.)", lambda m: ESCAPES.get(m[1], m[0]), token[1:-1])
            stack[-1].append(token)
    if len(stack) != 1 or len(roots) != 1 or not isinstance(roots[0], list):
        raise ValueError("expected one complete S-expression")
    return roots[0]


def children(node, key):
    return (v for v in node if isinstance(v, list) and v and v[0] == key)


def field(node, key, default=None):
    found = next(children(node, key), None)
    if found is None:
        if default is None:
            raise ValueError(f"missing ({key} ...) in ({node[0]} ...)")
        return default
    return found[1:]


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

    def resistor(self, ohms, n1, n2, ref=None, **options):
        codes = {100: "100R", 330: "330R", 470: "470R", 1000: "1K",
                 1500: "1K5", 2200: "2K2", 10000: "10K", 470000: "470K"}
        return self.add(ref or self.next_ref("R"), "R", codes[ohms], "RC0805FR-07" + codes[ohms] + "L",
                        "r", "0805 1%", "1 2", (n1, n2), style="R", **options)

    def cap(self, kind, plus, ref=None, **options):
        specs = {"100n": ("100 nF / 50 V", "GRM21BR71H104KA01L", "0805"),
                 "10u": ("10 uF / 16 V", "GRM21BR71C106KE51L", "0805"),
                 "input": ("10 uF / 25 V", "GRM31CR71E106KA12L", "1206")}
        value, mpn, package = specs[kind]
        return self.add(ref or self.next_ref("C"), "C", value, mpn, "ceramic_" + package, package,
                        "1 2", (plus, GND), style="C", **options)

    def jst(self, index, series, names, nets, label, **options):
        n = len(names.split())
        mpn = {"ph": f"B{n}B-PH-K-S(LF)(SN)", "xh": f"B{n}B-XH-A(LF)(SN)"}[series]
        return self.add(f"J{index}", f"J{index}_{series.upper()}", label, mpn,
                        f"jst_{series}_{n}", f"JST {series.upper()} 1x{n}", names, nets, **options)

    def termination(self, ref, a, b, **options):
        return self.add(ref, "R", "120 R / 0.25 W", "Unmarked owned stock (MPN unknown)",
                        "termination_120ohm_1pct_quarter_watt", "Axial DIN0207 1% 0.25 W",
                        "1 2", (a, b), style="R", status="OWNED", **options)

    def diode(self, ref, mpn, fp, package, cathode, anode, style):
        return self.add(ref, style, mpn, mpn, fp, package, "K A", (cathode, anode), style=style)


def power_input(c):
    c.at("input", 0)
    c.jst(1, "xh", "12V GND", "VIN12_RAW GND", "12 V input", types=["passive", "power_out"])
    c.add("F1", "PTC", "2 A hold / 30 V", "SMD1812B200TF/30", "fuse18", "1812",
          "1 2", "VIN12_RAW VIN12_FUSED", style="F")
    c.diode("D1", "SMBJ15CA", "smb", "SMB", "VIN12_FUSED", GND, "TVS")
    c.at("input", 1)
    c.diode("D_REV1", "B340A-13-F", "sma", "SMA", "VIN12_PROT", "VIN12_FUSED", "Schottky")
    c.cap("input", "VIN12_PROT", "C_IN1")
    c.cap("100n", "VIN12_PROT", "C_IN2")
    for index, rail, raw, fuse, hold, cap_prefix in [
            (1, "E5V", "E5V_RAW", "1206L075/16WR", "0.75 A", "C_E5V"),
            (2, COMM, "COMM_RAW", "1206L110/12SLYR", "1.1 A", "C_COM")]:
        c.at("bucks", index-1)
        c.add(f"PS{index}", "BuckSocket", f"{rail} module", "801-43-003-10-012000", "ps", "SIP3 socket",
              "VIN GND VOUT", ("VIN12_PROT", GND, raw), types=("power_in", "power_in", "power_out"))
        c.add(f"F{index+1}", "PTC", hold + " hold", fuse, "fuse12", "1206", "1 2", (raw, rail), style="F")
        c.diode(f"D{index+1}", ("SMAJ6.0A", "SMAJ5.0A")[index-1], "sma", "SMA", rail, GND, "TVS")
        c.cap("10u", rail, cap_prefix + "1")
        c.cap("100n", rail, cap_prefix + "2")


def interlock(c):
    c.at("interlock", 0)
    c.jst(2, "ph", "SEND RETURN", "RUN_SEND EXT_INTLK_RET", "RUN contact")
    c.resistor(1500, "E5V", "RUN_SEND", ref="R1")
    c.resistor(2200, "EXT_INTLK_RET", GND, ref="R2")
    c.diode("D7", "BZT52C4V7-7-F", "zener", "SOD-123", "EXT_INTLK_RET", GND, "Zener")
    c.at("interlock", 1)
    c.add("U1", "SN74LVC10A", "SN74LVC10A", "SN74LVC10ADR", "soic_14", "SOIC-14",
          "1A 1B 2A 2B 2C 2Y GND 3Y 3A 3B 3C 1Y 1C VCC",
          "MCU_TX_EN EXT_INTLK_RET GND GND GND - GND - GND GND GND OE_DE_n NRST COMM_3V3",
          types="input input input input input output power_in output input input input output input power_in".split())
    c.cap("100n", COMM)
    c.at("interlock", 2)
    c.resistor(10000, "MCU_TX_EN", GND, ref="R3")
    c.resistor(10000, COMM, "OE_DE_n", ref="R4")
    c.resistor(470000, "NRST", GND, ref="R34", note="R7 NRST fail-low bias; Nucleo provides its reset pull-up.")


def rs485(c):
    c.at("buffers", 0)
    c.add("U2", "SN74LVC244A", "SN74LVC244A", "SN74LVC244ADWR", "soic_20_ti_dw", "SOIC-20W",
          "1OE_n 1A1 2Y4 1A2 2Y3 1A3 2Y2 1A4 2Y1 GND 2A1 1Y4 2A2 1Y3 2A3 1Y2 2A4 1Y1 2OE_n VCC",
          "OE_DE_n MCU_DE1 DI4 MCU_DE2 DI3 MCU_DE3 DI2 MCU_DE4 DI1 GND MCU_TX1 DE4 MCU_TX2 DE3 MCU_TX3 DE2 MCU_TX4 DE1 OE_DE_n COMM_3V3",
          types="input input tri_state input tri_state input tri_state input tri_state power_in input tri_state input tri_state input tri_state input tri_state input power_in".split())
    c.cap("100n", COMM)
    c.at("buffers", 1)
    c.add("U3", "SN74LVC125A", "SN74LVC125A", "SN74LVC125ADR", "soic_14", "SOIC-14",
          "1OE_n 1A 1Y 2OE_n 2A 2Y GND 3Y 3A 3OE_n 4Y 4A 4OE_n VCC",
          "GND RO1 MCU_RX1 GND RO2 MCU_RX2 GND MCU_RX3 RO3 GND MCU_RX4 RO4 GND MCU_3V3",
          types="input input tri_state input input tri_state power_in tri_state input input tri_state input input power_in".split())
    c.cap("100n", MCU)
    c.at("buffers", 1)
    c.diode("D13", "MBR0520LT1G", "zener", "SOD-123", "BIAS_A", COMM, "Schottky")
    for i in range(1, 5):
        a, b = f"RS485_A{i}", f"RS485_B{i}"
        c.at("bias", i-1)
        c.resistor(330, "BIAS_A", a, ref=f"R{i+4}", channel=i)
        c.resistor(330, b, GND, ref=f"R{i+8}", channel=i)
        c.resistor(10000, f"MCU_DE{i}", GND, ref=f"R{i+12}")
        c.resistor(10000, MCU, f"MCU_TX{i}", ref=f"R{i+16}")
        c.resistor(10000, COMM, f"RO{i}", ref=f"R{i+20}")
        c.resistor(10000, COMM, f"DI{i}", ref=f"R{i+24}", channel=i)
        c.at("legs", i-1)
        c.add(f"J{i+2}", "BOB10124", f"BOB socket {i}", "SSW-105-01-G-S + SSW-103-01-G-S",
              "rs485", "2.54 mm 1x05 + 1x03", "VCC DI RO RTS GND GND A B",
              (COMM, f"DI{i}", f"RO{i}", f"DE{i}", GND, GND, a, b), pieces=2, channel=i,
              note="External BOB: remove R4 and install 10 k from RTS to ground.")
        c.jst(i+6, "xh", "A B GND", (a, b, GND), f"Leg {i} bus", channel=i)
        c.termination(f"R{34+i}", a, b, channel=i)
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
        ("- - - TOF_XSHUT1 TOF_XSHUT4 MCU_RX2 - - GND - IMU_SCK MCU_DE2 IMU_MISO ESTOP_SENSE IMU_MOSI CAN_RX "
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
              note="Rotate second row 180 deg: J14.1 at DIP pin 5. Row pitch 20.32 mm.")
        c.cap("100n", (COMM, MCU)[i])
    c.at("can", 2)
    c.jst(15, "xh", "CANH CANL GND", "CANH CANL GND", "CAN-FD bus")
    c.termination("R39", "CANH", "CANL")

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
    c.counts["R"] = 41  # R35-R39 are axial terminators; R40/R41 intentionally absent.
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
    c.add("Q1", "BSS138", "BSS138", "BSS138-7-F", "sot23_3", "SOT-23",
          "G S D", "BUZZ_GATE GND BUZZ_SW", types=["input", "passive", "passive"])
    c.resistor(100, "BUZZER_PWM", "BUZZ_GATE")
    c.resistor(1000, MCU, "BUZZ_SW")
    c.resistor(10000, "BUZZ_GATE", GND)
    c.resistor(10000, "BUZZER_PWM", GND)
    c.at("bias", 1)
    for i, net in enumerate(("IMU_CS_ACC", "IMU_CS_GYR", "CAN_STB", "CAN_TX")):
        c.at("bias", i)
        c.resistor(10000, MCU, net)

    c.at("dock", 0)
    c.jst(24, "xh", "PROT GND DOCK ACTIVE HEALTHY",
          "MCU_3V3_PROT GND DOCK_PRESENT_EXT CHG_ACTIVE_EXT CHG_HEALTHY_EXT", "Dock reserve")
    c.resistor(470, MCU, "MCU_3V3_PROT",
               note="470 ohm common feed. Configure the STM32 UCPD dead-battery pull-downs per the board bring-up procedure.")
    c.jst(25, "ph", "PROT SENSE", "MCU_3V3_PROT ESTOP_EXT", "E-stop aux")
    signals = ["DOCK_PRESENT", "CHG_ACTIVE", "CHG_HEALTHY", "ESTOP_SENSE"]
    for i, net in enumerate(signals):
        c.at("dock", 1 + i // 2)
        c.resistor(1000, "ESTOP_EXT" if i == 3 else net + "_EXT", net)
        clamp(c, f"D{9+i}", net)
        c.resistor(10000, net, GND)


def clamp(c, ref, net):
    c.add(ref, "BAT54S", "BAT54S", "BAT54S,215", "sot23_3", "SOT-23",
          "A1 K2 K1/A2", (GND, MCU, net))


def bringup(c):
    for i, net in enumerate((GND, "VIN12_PROT", "E5V", COMM, MCU, "OE_DE_n")):
        c.at("probe", i % 4)
        c.add(f"TP{i+1}", "Probe", net, "", "test_pad", "1.5 mm copper", "TP", [net],
              style="TP", pieces=0)
    for i in range(1, 5):
        c.at("probe", i - 1)
        c.add(f"H{i}", "Mount", "M3 NPTH", "", "m3_isolated_npth", "3.2 mm NPTH", (), (),
              style="H", pieces=0)


PANELS = [
    [("input", "Protected 12 V input", 2, []),
     ("bucks", "Removable DC-DC modules", 2, ["Pin 1 VIN, pin 2 GND, pin 3 VOUT. Verify module voltage before insertion."]),
     ("interlock", "Hardware transmit permission", 3, ["Draft: the 3.3 V RUN divider gives 1.96 V nominal. U1 requires 2.0 V minimum for HIGH."]),
     ("probe", "Test points and mounting", 4, [])],
    [("buffers", "Separate rail domains and RS-485 enables", 2, []),
     ("bias", "Bus bias and defined reset states", 4, []),
     ("legs", "Four RS-485 buses", 4, ["Remove R4 from each BOB. Install 10 k from RTS to GND on every fitted module."])],
    [("morpho", "NUCLEO-G474RE / MB1367", 2, ["CN10.1 and CN10.2 are unused after removal of the I2C3 spare connector."]),
     ("can", "CAN-FD adapter", 3, ["J14.1 is DIP pin 5. Rows are 20.32 mm apart."]),
     ("sensors", "BMI088 and four ToF sensors", 3, []),
     ("signals", "LiDAR sync, LEDs and piezo", 3, []),
     ("dock", "Dock and E-stop auxiliary inputs", 3, [])],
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
    two = style in {"R", "F", "C", "LED", "TVS", "Zener", "Schottky"}
    if two:
        geom = []
        if style in {"F", "R"}:
            geom.append(rect(-2.54, 0.95, 2.54, -0.95))
            if style == "F":
                geom.append(line([(-2.54, 0), (2.54, 0)]))
        elif style == "C":
            for sign in (-1, 1):
                x = sign * 0.46
                geom.extend([line([(x, -1.35), (x, 1.35)]), line([(x, 0), (2.54 * sign, 0)])])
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

    if part.symbol == "BSS138":
        # Draw the low-side switch and its intrinsic diode.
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
    names_hidden = " (hide yes)" if key in {"BSS138", "BAT54S"} else hidden
    display = ("CarrierLite:" if qualified else "") + key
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
    lines = [f'(symbol (lib_id "CarrierLite:{p.symbol}") (at {xy(x,y)} 0) (unit 1)',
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
            stub = 7.62 if p.style in {"C", "R", "F", "Zener", "TVS", "LED", "Schottky"} else 2.54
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
    # Passive series protection devices interrupt KiCad's power-driver inference.
    for i, net in enumerate(("VIN12_PROT", COMM)):
        ref = f"#FLG0{i+1}"
        c.parts[ref] = Part(ref, "PWR_FLAG", "PWR_FLAG", "", "", "", ("pwr",), ("1",), (net,),
                            ("power_out",), "probe", i, pieces=0, style="flag")


def schematic(c, dest):
    defs = {}
    for p in c.parts.values():
        if p.symbol in defs:
            other = defs[p.symbol]
            if (p.names, p.types, p.numbers, p.style) != (other.names, other.types, other.numbers, other.style):
                raise ValueError(f"incompatible uses of symbol {p.symbol}")
        else:
            defs[p.symbol] = p
    ordered = [defs[k] for k in sorted(defs)]
    library = '(kicad_symbol_lib (version 20251024) (generator "carrier_lite")\n'
    write(dest / "CarrierLite.kicad_sym", library + "\n".join(symbol(p) for p in ordered) + "\n)")
    write(dest / "sym-lib-table", '(sym_lib_table (version 7)\n'
          '  (lib (name "CarrierLite") (type "KiCad") (uri "\u0024{KIPRJMOD}/CarrierLite.kicad_sym") '
          '(options "") (descr "HyperNova Carrier Lite; CERN-OHL-S-2.0"))\n)')
    out = [f'(kicad_sch (version 20260306) (generator "carrier_lite") (generator_version "L1")',
           f'(uuid "{uid(PROJECT)}") (paper "A1")',
           '(title_block (title "HyperNova Nucleo Carrier Lite") (date "2026-12-11") '
           f'(rev "L1") (company "HyperNova") (comment 1 "CERN-OHL-S-2.0"))',
           "(lib_symbols", *(symbol(p, True) for p in ordered), ")",
           text_item("HyperNova Nucleo Carrier Lite", 16, 17.5, 3.4, True),
           text_item(f"REV L1     /     4-CHANNEL HARDWARE", 565, 17.5, 1.65)]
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
    folder = OUT if lib in ("CarrierNext", "CarrierLite") else FPLIB
    source = folder / (lib + ".pretty") / (name + ".kicad_mod")
    tree = parse_sexpr(source.read_text(encoding="utf-8-sig"))
    return [(pad[1], pad[2]) for pad in children(tree, "pad")
            if pad[2] in ("smd", "thru_hole") and any(x.endswith(".Cu") for x in field(pad, "layers"))]


def check_footprints(parts):
    for p in parts:
        numbers = Counter(n for n, _ in pad_table(p.footprint))
        if numbers != Counter(p.numbers):
            raise ValueError(f"{p.ref} {p.footprint}: physical pads {numbers} vs symbol {p.numbers}")


def pcb_manifest(parts, xml):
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
        rows.append(dict(ref=p.ref, value=p.value, symbol="CarrierLite:" + p.symbol, footprint=p.footprint,
                         uuid=stamp, path="/" + stamp, pins=pins, pin_names=dict(zip(p.numbers, p.names)),
                         pin_functions=functions[p.ref], pin_types=types[p.ref],
                         fields={f.get("name"): f.text or "" for f in e.findall("./fields/field")},
                         no_connect =[n for n, v in zip(p.numbers, p.nets) if v == NC],
                         physical_copper_pads=len(p.numbers), exclude_from_bom=not p.pieces,
                         dnp=p.status == "DNI", channel=p.channel))
    return dict(schema=1, project=PROJECT, sheet_uuid=uid(PROJECT), bob_mode="socket",
                license="CERN-OHL-S-2.0",
                pin_convention="KiCad XML exported net names including explicit unconnected nets. MP occurs twice on J22. H1-H4 are isolated NPTH.",
                pcb_transfer="Copy path, footprint, value, fields, population flags and numbered pad nets exactly. J14.1 corresponds to FA249 pin 5.",
                engineering_review=["Open: RUN divider below NAND guaranteed VIH; see STATUS.md."],
                components=rows)


# Catalog references identify orderable configurations. Stock and pricing vary.
CATALOG = {
    "1206L075/16WR": ("DigiKey", "F7138CT-ND",
        "https://www.digikey.com/en/products/detail/littelfuse-inc/1206L075-16WR/3997165"),
    "1206L110/12SLYR": ("DigiKey", "F5764CT-ND",
        "https://www.digikey.com/en/products/detail/littelfuse-inc/1206L110-12SLYR/3593825"),
    "801-43-003-10-012000": ("DigiKey", "ED6536-03-ND",
        "https://www.digikey.com/en/products/detail/digikey/801-43-003-10-012000/1212352"),
    "B2B-PH-K-S(LF)(SN)": ("DigiKey", "455-1704-ND",
        "https://www.digikey.com/en/products/detail/jst-sales-america-inc/B2B-PH-K-S/926611"),
    "B2B-XH-A(LF)(SN)": ("DigiKey", "455-B2B-XH-A-ND",
        "https://www.digikey.com/en/products/detail/jst-sales-america-inc/B2B-XH-A/1651045"),
    "B340A-13-F": ("DigiKey", "B340A-FDICT-ND",
        "https://www.digikey.com/en/products/detail/B340A-13-F/B340A-FDICT-ND/725054"),
    "B3B-XH-A(LF)(SN)": ("DigiKey", "455-2248-ND",
        "https://www.digikey.com/en/products/detail/jst-sales-america-inc/B3B-XH-A-LF-SN/1651046"),
    "B5B-PH-K-S(LF)(SN)": ("DigiKey", "455-1707-ND",
        "https://www.digikey.com/en/products/detail/jst-sales-america-inc/B5B-PH-K-S/926614"),
    "B5B-XH-A(LF)(SN)": ("DigiKey", "455-B5B-XH-A-ND",
        "https://www.digikey.com/en/products/detail/jst-sales-america-inc/B5B-XH-A-LF-SN/1530483"),
    "BAT54S,215": ("DigiKey", "1727-2904-1-ND",
        "https://www.digikey.com/en/products/detail/nexperia-usa-inc/BAT54S-215/763218"),
    "BOB-10124": ("DigiKey", "1568-10124-ND",
        "https://www.digikey.com/en/products/detail/sparkfun-electronics/10124/6006043"),
    "BSS138-7-F": ("DigiKey", "BSS138-FDICT-ND",
        "https://www.digikey.com/en/products/detail/diodes-incorporated/BSS138-7-F/717723"),
    "BZT52C4V7-7-F": ("DigiKey", "BZT52C4V7-FDICT-ND",
        "https://www.digikey.com/en/products/detail/diodes-incorporated/BZT52C4V7-7-F/774198"),
    "GRM21BR71C106KE51L": ("LCSC", "C408142",
        "https://www.lcsc.com/product-detail/C408142.html"),
    "GRM21BR71H104KA01L": ("DigiKey", "490-1666-1-ND",
        "https://www.digikey.com/en/products/detail/murata-electronics/GRM21BR71H104KA01L/586718"),
    "GRM31CR71E106KA12L": ("DigiKey", "490-6518-1-ND",
        "https://www.digikey.com/en/products/detail/murata-electronics/GRM31CR71E106KA12L/3845715"),
    "LPPB071NFFN-RC": ("DigiKey", "S9008E-07-ND",
        "https://www.digikey.com/en/products/detail/sullins-connector-solutions/LPPB071NFFN-RC/1786365"),
    "LPPB091NFFN-RC": ("DigiKey", "S9008E-09-ND",
        "https://www.digikey.com/en/products/detail/sullins-connector-solutions/LPPB091NFFN-RC/1786367"),
    "MBR0520LT1G": ("DigiKey", "MBR0520LT1GOSCT-ND",
        "https://www.digikey.com/en/products/detail/onsemi/MBR0520LT1G/918574"),
    "OKI-78SR-3.3/1.5-W36-C": ("DigiKey", "811-2195-5-ND",
        "https://www.digikey.com/en/products/detail/murata-power-solutions-inc/OKI-78SR-3-3-1-5-W36-C/2259780"),
    "OKI-78SR-5/1.5-W36-C": ("DigiKey", "811-2196-5-ND",
        "https://www.digikey.com/en/products/detail/murata-power-solutions-inc/OKI-78SR-5-1-5-W36-C/2259781"),
    "RC0805FR-07100RL": ("DigiKey", "311-100CRCT-ND",
        "https://www.digikey.com/en/products/detail/yageo/RC0805FR-07100RL/730490"),
    "RC0805FR-0710KL": ("DigiKey", "311-10.0KCRCT-ND",
        "https://www.digikey.com/en/products/detail/yageo/RC0805FR-0710KL/727535"),
    "RC0805FR-071K5L": ("DigiKey", "311-1.50KCRCT-ND",
        "https://www.digikey.com/en/products/detail/yageo/RC0805FR-071K5L/727496"),
    "RC0805FR-071KL": ("DigiKey", "311-1.00KCRCT-ND",
        "https://www.digikey.com/en/products/detail/yageo/RC0805FR-071KL/730391"),
    "RC0805FR-072K2L": ("DigiKey", "311-2.20KCRCT-ND",
        "https://www.digikey.com/en/products/detail/yageo/RC0805FR-072K2L/727676"),
    "RC0805FR-07330RL": ("DigiKey", "311-330CRCT-ND",
        "https://www.digikey.com/en/products/detail/yageo/RC0805FR-07330RL/730813"),
    "RC0805FR-07470KL": ("DigiKey", "311-470KCRCT-ND",
        "https://www.digikey.com/en/products/detail/yageo/RC0805FR-07470KL/727977"),
    "RC0805FR-07470RL": ("DigiKey", "311-470CRCT-ND",
        "https://www.digikey.com/en/products/detail/yageo/RC0805FR-07470RL/727976"),
    "SM04B-GHS-TB(LF)(SN)": ("DigiKey", "455-1566-1-ND",
        "https://www.digikey.com/en/products/detail/jst-sales-america-inc/SM04B-GHS-TB/807788"),
    "SMAJ5.0A": ("DigiKey", "SMAJ5.0ALFCT-ND",
        "https://www.digikey.com/en/products/detail/littelfuse-inc/SMAJ5.0A/762250"),
    "SMAJ6.0A": ("DigiKey", "1801-SMAJ6.0ACT-ND",
        "https://www.digikey.com/en/products/detail/taiwan-semiconductor-corporation/SMAJ6-0A/7369007"),
    "SMBJ15CA": ("DigiKey", "283-SMBJ15CACT-ND",
        "https://www.digikey.com/en/products/detail/eaton-electronics-division/SMBJ15CA/13621447"),
    "SMD1812B200TF/30": ("DigiKey", "13-SMD1812B200TF/30CT-ND",
        "https://www.digikey.com/en/products/detail/yageo/SMD1812B200TF-30/26283773"),
    "SN74LVC10ADR": ("DigiKey", "296-38252-1-ND",
        "https://www.digikey.com/en/products/detail/texas-instruments/SN74LVC10ADR/1591757"),
    "SN74LVC125ADR": ("DigiKey", "296-8453-1-ND",
        "https://www.digikey.com/en/products/detail/texas-instruments/SN74LVC125ADR/377412"),
    "SN74LVC244ADWR": ("DigiKey", "296-1229-1-ND",
        "https://www.digikey.com/en/products/detail/texas-instruments/SN74LVC244ADWR/276872"),
    "SSW-103-01-G-S": ("DigiKey", "612-SSW-103-01-G-S-ND",
        "https://www.digikey.com/en/products/detail/samtec-inc/SSW-103-01-G-S/1112104"),
    "SSW-104-01-G-S": ("DigiKey", "612-SSW-104-01-G-S-ND",
        "https://www.digikey.com/en/products/detail/samtec-inc/SSW-104-01-G-S/1112103"),
    "SSW-105-01-G-S": ("DigiKey", "612-SSW-105-01-G-S-ND",
        "https://www.digikey.com/en/products/detail/samtec-inc/SSW-105-01-G-S/1112102"),
    "SSW-119-03-G-D": ("Samtec", "SSW-119-03-G-D",
        "https://www.samtec.com/products/ssw-119-03-g-d"),
    "WP710A10GD": ("DigiKey", "754-1603-ND",
        "https://www.digikey.com/en/products/detail/kingbright/WP710A10GD/2769808"),
    "WP710A10ID": ("DigiKey", "754-1606-ND",
        "https://www.digikey.com/en/products/detail/kingbright/WP710A10ID/2769809"),
}

def make_bom(parts, channels, dest):
    headers = ["Scope", "Reference", "Value", "MPN", "Package", "Footprint", "Quantity", "Status", "Notes", "Supplier", "Supplier SKU", "Catalog URL"]
    refs = pieces = joints = 0
    with (dest / f"bom-{channels}ch.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        w = csv.writer(stream, lineterminator="\n")
        w.writerow(headers)

        def bom_row(row):
            supplier = CATALOG.get(row[3], ("", "", ""))
            if row[7] == "BUY" and not supplier[1]:
                raise ValueError(f"Missing purchasing source for {row[3]}")
            w.writerow([*row, *supplier])
        for p in parts:
            if not p.pieces:
                continue
            status = "DNI" if p.channel > channels else p.status
            fit = status != "DNI"
            refs += int(fit)
            pieces += p.pieces * fit
            joints += len(pad_table(p.footprint)) * fit
            for mpn in p.mpn.split(" + "):
                bom_row(["Carrier", p.ref, p.value, mpn, p.package, p.footprint, int(fit), status, p.note])
        for i in range(1, 5):
            fit = i <= channels
            status = ("OWNED" if i <= 2 else "BUY") if fit else "DNI"
            bom_row(["External", f"J{i+2}", "RS-485 module", "BOB-10124", "SparkFun breakout", "",
                        int(fit), status, "Remove R4. Install 10 k RTS-GND at the module."])
            bom_row(["External", f"J{i+2}", "RTS pulldown", "RC0805FR-0710KL", "0805", "",
                        int(fit), "BUY" if fit else "DNI", "Use insulated connections at module pins."])
        for ref, label, mpn, status, note in [
            ("J13/J14", "CAN adapter", "FA249", "OWNED", "Row pitch 20.32 mm."),
            ("J13/J14", "CAN-FD transceiver", "TCAN3413DR", "OWNED", "Mount on adapter."),
            ("PS1", "5 V buck", "OKI-78SR-5/1.5-W36-C", "BUY", "Alternate: R-78E5.0-1.0."),
            ("PS2", "3.3 V buck", "OKI-78SR-3.3/1.5-W36-C", "BUY", "Alternate: R-78E3.3-1.0.")]:
            bom_row(["External", ref, label, mpn, "Plug-in assembly", "", 1, status, note])
    print(f"{channels}ch: {refs} populated carrier refs, {pieces} physical parts, {joints} carrier solder joints")


def main():
    c = Circuit()
    power_input(c)
    interlock(c)
    rs485(c)
    morpho(c)
    interfaces(c)
    bringup(c)
    flags(c)
    parts = [p for p in c.parts.values() if p.footprint]
    check_footprints(parts)
    # KiCad writes a project-local .prl file. Isolate that side effect and
    # only replace the public netlist/BOM outputs after a clean round-trip.
    with tempfile.TemporaryDirectory(dir=OUT, prefix=".schematic-") as temp:
        dest = Path(temp)
        for filename in ("fp-lib-table", PROJECT + ".kicad_pro"):
            shutil.copyfile(OUT / filename, dest / filename)
        for lib in ("CarrierLite.pretty", "CarrierNext.pretty"):
            shutil.copytree(OUT / lib, dest / lib)
        schematic(c, dest)
        sch = dest / SCH.name
        xml = dest / "connectivity.xml"
        subprocess.run([CLI, "sch", "export", "netlist", "--format", "kicadxml", "-o", str(xml), str(sch)], check=True)
        data = pcb_manifest(parts, xml)
        write(dest / "netlist.json", json.dumps(data, indent=2, ensure_ascii=False))
        for channels in (1, 4):
            make_bom(parts, channels, dest)
        subprocess.run([CLI, "sch", "erc", "--severity-all", "--exit-code-violations", "--format", "json",
                        "--output", str(dest / "erc.json"), str(sch)], check=True)
        for filename in (SCH.name, "sym-lib-table", "CarrierLite.kicad_sym", "netlist.json",
                         "erc.json", "bom-1ch.csv", "bom-4ch.csv"):
            (dest / filename).replace(OUT / filename)


if __name__ == "__main__":
    main()
