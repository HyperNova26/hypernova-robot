# SPDX-License-Identifier: Apache-2.0
"""Compare exported electrical interfaces, then tally carrier-only populations."""
import argparse
import csv
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
INTERFACES = [f"J{n}" for n in range(1, 21)] + ["J22", "J23", "J24", "J25"]


def components(path):
    entries = json.loads((path / "netlist.json").read_text(encoding="utf-8-sig"))["components"]
    rows = {entry["ref"]: entry for entry in entries}
    if len(rows) != len(entries):
        raise ValueError("Duplicate netlist reference")
    return rows


def compare_interfaces(lite, r7):
    changes = []
    morpho_contacts = 0
    xh = "Connector_JST:JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical"
    ph = "Connector_JST:JST_PH_B3B-PH-K_1x03_P2.00mm_Vertical"
    imu = "Connector_PinSocket_2.54mm:PinSocket_1x09_P2.54mm_Vertical"
    for ref in INTERFACES:
        new, old = lite[ref], r7[ref]
        expected_fp = {"J2": xh, "J16": imu, "J23": ph}.get(ref, old["footprint"])
        if new["footprint"] != expected_fp:
            changes.append(dict(ref=ref, expected=expected_fp, footprint=new["footprint"]))
        names = dict(old["pin_names"])
        nets = dict(old["pins"])
        if ref == "J16":
            # Compare the retained signals in BMI088V1.0 order. The module
            # combines the two supplies and selects SPI with its own switch.
            names = dict(zip("123456789", "VCC GND MISO MOSI SCLK CSB1 CSB2 INT1 INT3".split(), strict=True))
            nets = {str(i): nets[str(pin)] for i,pin in enumerate((1,3,10,11,9,8,12,6,7), 1)}
        if ref == "J23":
            # The 3V3 contact stays at 1, the switched terminal moves from 2 to 3.
            names = {"1": names["1"], "2": "NC", "3": names["2"]}
            nets = {"1": nets["1"], "2": "unconnected-(J23-NC-Pad2)", "3": nets["2"]}
        if ref in ("J11","J12"):
            contacts = {str(i) for i in range(1,39)}
            if any(set(table) != contacts for table in (nets, names, new["pins"], new["pin_names"])):
                raise ValueError(f"{ref}: invalid Morpho pin inventory")
            morpho_contacts += sum((nets[k], names[k]) == (new["pins"][k], new["pin_names"][k])
                                   for k in contacts)
        for pad in sorted(set(nets) | set(names) | set(new["pins"]) | set(new["pin_names"])):
            a = (nets.get(pad), names.get(pad))
            b = (new["pins"].get(pad), new["pin_names"].get(pad))
            if a != b:
                changes.append(dict(ref=ref, pad=pad, expected=a, lite=b))
    return dict(morpho_contacts=morpho_contacts, changes=changes,
                keyed_connectors={"J2":"XH-2P", "J23":"PH-3P, pin 2 NC"})


def population(directory, parts, name):
    with (directory / f"bom-{name}.csv").open(encoding="utf-8-sig", newline="") as stream:
        bom = list(csv.DictReader(stream))
    stuffed = [row for row in bom if int(row["Quantity"]) > 0 and row["Status"] != "DNI"]
    carrier = [row for row in stuffed if row["Scope"] == "Carrier"]
    refs = {row["Reference"] for row in carrier}
    unknown = refs - parts.keys()
    if unknown:
        raise ValueError(f"BOM references missing from schematic: {unknown}")
    bought = [row for row in stuffed if row["Status"] == "BUY"]
    suppliers = {}
    for row in bought:
        if "Supplier SKU" in row:
            if not row["Supplier"] or not row["Supplier SKU"] or not row["Catalog URL"]:
                raise ValueError(f"Incomplete ordering data for {row['MPN']}")
            suppliers.setdefault(row["Supplier"], set()).add(row["Supplier SKU"])
    carrier_mpns = {row["MPN"] for row in bought if row["Scope"] == "Carrier"}
    all_mpns = {row["MPN"] for row in bought}
    return dict(physical_carrier_parts=sum(int(row["Quantity"]) for row in carrier),
                carrier_references=len(refs),
                schematic_numbered_solder_lands=sum(parts[ref]["physical_copper_pads"] for ref in refs),
                supplier_SKUs_including_external={s: len(v) for s, v in sorted(suppliers.items())},
                purchased_carrier_mpns=len(carrier_mpns),
                purchased_mpns_including_external=len(all_mpns),
                additional_external_mpns=sorted(all_mpns-carrier_mpns))


def check_electrical(parts):
    """Check terminal order against datasheets and compute nominal closed-contact margin."""
    failures = []
    def pads(ref, expected):
        actual = parts[ref]["pins"]
        if set(actual) != {str(i+1) for i in range(len(expected.split()))}:
            failures.append(f"{ref} pin count")
        for n, net in enumerate(expected.split(), 1):
            found = actual[str(n)]
            ok = found.startswith("unconnected-") if net == "-" else found == net
            if not ok:
                failures.append(f"{ref}.{n} expected {net}, got {found}")
    pads("U1", "MCU_TX_EN EXT_INTLK_RET GND GND GND - GND - GND GND GND OE_DE_n NRST COMM_3V3")
    pads("U2", "OE_DE_n MCU_DE1 DI4 MCU_DE2 DI3 MCU_DE3 DI2 MCU_DE4 DI1 GND MCU_TX1 DE4 MCU_TX2 DE3 MCU_TX3 DE2 MCU_TX4 DE1 OE_DE_n COMM_3V3")
    pads("U3", "GND RO1 MCU_RX1 GND RO2 MCU_RX2 GND MCU_RX3 RO3 GND MCU_RX4 RO4 GND MCU_3V3")
    pads("J1","VIN12_RAW GND")
    pads("J2","RUN_SEND EXT_INTLK_RET")
    pads("J16","MCU_3V3 GND IMU_MISO IMU_MOSI IMU_SCK IMU_CS_ACC IMU_CS_GYR IMU_INT1_ACC IMU_INT3_GYR")
    pads("J23","MCU_3V3 - BUZZ_SW")
    pads("J25","MCU_3V3_PROT ESTOP_EXT")
    pads("Q1","BUZZ_GATE GND BUZZ_SW")
    pads("F1", "VIN12_RAW VIN12_FUSED")
    pads("D1", "VIN12_FUSED GND")
    pads("PS1", "VIN12_PROT GND E5V_RAW")
    pads("PS2", "VIN12_PROT GND COMM_RAW")
    pads("F2", "E5V_RAW E5V")
    pads("F3", "COMM_RAW COMM_3V3")
    pads("D2", "E5V GND")
    pads("D3", "COMM_3V3 GND")
    for i, net in enumerate(("GND", "VIN12_PROT", "E5V", "COMM_3V3", "MCU_3V3", "OE_DE_n",
                               "EXT_INTLK_RET", "MCU_TX_EN", "NRST", "GND", "GND"), 1):
        pads(f"TP{i}", net)
    for ref,rail in (("C_IN1","VIN12_PROT"),("C_IN3","VIN12_PROT"),("C_E5V1","E5V"),
                     ("C_COM1","COMM_3V3"),("C_RAW5","E5V_RAW"),("C_RAW3","COMM_RAW")):
        pads(ref, rail+" GND")
        if parts[ref]["value"] != "22 uF / 25 V":
            failures.append(f"{ref} bulk value")
    for ch in range(1,5):
        pads(f"D{12+ch}", f"BIAS_A{ch} COMM_3V3")
        pads(f"R{4+ch}", f"BIAS_A{ch} RS485_A{ch}")
        pads(f"R{63+ch}", f"DE{ch} GND")
        if parts[f"J{ch+2}"]["pins"]["4"] != f"DE{ch}":
            failures.append(f"RTS {ch}")
        bias = {r for r,p in parts.items() if f"BIAS_A{ch}" in p["pins"].values()}
        if bias != {f"D{12+ch}", f"R{4+ch}"}:
            failures.append(f"bias isolation {ch}")
    pads("D_REV1", "VIN12_PROT VIN12_FUSED")
    for ref, net in zip(("D8", "D9", "D10", "D11", "D12"),
                        ("LIDAR_SYNC_MCU", "DOCK_PRESENT", "CHG_ACTIVE", "CHG_HEALTHY", "ESTOP_SENSE")):
        pads(ref, f"GND MCU_3V3 {net}")
    resistors = [p for p in parts.values() if p["footprint"].startswith("Resistor_SMD:R_")]
    def resistor(a, b, ref=None):
        matches = [p for p in resistors if (ref is None or p["ref"] == ref) and set(p["pins"].values()) == {a, b}]
        if len(matches) != 1:
            raise ValueError(f"Expected one resistor between {a} and {b}, got {len(matches)}")
        value = matches[0]["value"].upper().replace(" ", "")
        for prefix, multiplier in (("K", 1000), ("R", 1)):
            if prefix in value:
                return float(value.replace(prefix, ".")) * multiplier
        return float(value)
    for ch in range(1, 5):
        for a,b in [(f"BIAS_A{ch}", f"RS485_A{ch}"), (f"RS485_B{ch}", "GND")]:
            if resistor(a, b) != 330:
                failures.append(f"{a} to {b} bias resistor must be 330 ohms")
        if resistor(f"DE{ch}", "GND") != 2200:
            failures.append(f"DE{ch} pulldown")
    for ref,a,b,val in [("R13","MCU_DE1","GND",2200), ("R16","MCU_DE4","GND",2200),
                        ("R47","BUZZER_PWM","BUZZ_GATE",330),("R48","MCU_3V3","BUZZ_SW",1000)]:
        if resistor(a,b,ref) != val:
            failures.append(f"{ref} value")
    for ref,code in {"F2":"C692149", "F3":"C692149", "D_REV1":"C8678", "Q1":"C20917",
                     **{f"D{i}":"C8598" for i in range(13,17)}}.items():
        if parts[ref]["fields"].get("LCSC") != code:
            failures.append(f"{ref} expected {code}")
    for ref,part in parts.items():
        if ref.startswith("C"):
            metric = "1206_3216" if ref in ("C_IN1","C_IN3") else "0805_2012"
            if part["footprint"] != f"Capacitor_SMD:C_{metric}Metric":
                failures.append(f"{ref} reflow footprint")
    rail,vcc = "E5V",5.0
    top = resistor(rail,"RUN_SEND","R1")
    lowers = [resistor("EXT_INTLK_RET","GND",ref) for ref in ("R2","R68")]
    if (top,*lowers) != (470,2200,1000):
        failures.append("RUN divider")
    bottom = 1 / sum(1/r for r in lowers)
    nominal = vcc * bottom / (top + bottom)
    low = vcc * 0.95 * bottom * 0.99 / (top * 1.01 + bottom * 0.99)
    # Same conditional loading assumptions as the R7 report. Both bounds
    # are separate from production testing of the regulator, D13 and harness.
    load = 1 / (2 / (120 * 0.99) + 4 / 12000)
    idle = (3.135 - 0.350) * load / (2 * 330 * 1.01 + load)
    return dict(wiring_failures=failures, run_supply=rail, run_lower_ohms=bottom, run_closed_nominal_V=nominal,
                run_closed_V_rail_minus5_resistors_1pct=low, run_required_high_V=2.0,
                run_high_pass=low >= 2.0, bias_idle_mV_R7_load_assumptions=idle * 1000)



def board_audit(directory, stem, manifest=None):
    """Audit the PCB, then measure track centre lines and count layer transitions."""
    from collections import defaultdict
    from heapq import heappop, heappush
    from math import cos, radians, sin
    from check_a02_clearance import children, field, parse_sexpr

    board = parse_sexpr((directory / (stem + ".kicad_pcb")).read_text(encoding="utf-8-sig"))
    pads, refs, smd = defaultdict(list), {}, set()
    def point(node, tag):
        return complex(*map(float, field(node, tag)[:2]))
    def coord(p):
        return (round(p.real, 5), round(p.imag, 5))
    copper = ("F.Cu", "B.Cu")
    for fp in children(board, "footprint"):
        props = {p[1]: p[2] for p in children(fp, "property")}
        ref = props["Reference"]
        if manifest is not None and fp[1] != manifest[ref]["footprint"]:
            raise ValueError(f"{ref}: PCB footprint differs from transfer")
        pos = field(fp, "at")
        angle = -radians(float(pos[2]) if len(pos) > 2 else 0)
        rot = complex(cos(angle), sin(angle))
        origin = point(fp, "at")
        count = 0
        for pad in children(fp, "pad"):
            if pad[2] not in ("thru_hole", "smd") or not any(layer.endswith(".Cu") for layer in field(pad, "layers")):
                continue
            count += 1
            if pad[2] == "smd" and not ref.startswith("TP"):
                smd.add(ref)
            net = field(pad, "net", [""])[-1]
            if manifest is not None and net != manifest[ref]["pins"][pad[1]]:
                raise ValueError(f"{ref}.{pad[1]}: PCB net differs from transfer")
            if net:
                xy = coord(origin + rot * point(pad, "at"))
                layers = copper if pad[2] == "thru_hole" else (field(fp, "layer")[0],)
                pads[net].append((ref+"."+pad[1], xy, layers))
        if manifest is not None and count != manifest[ref]["physical_copper_pads"]:
            raise ValueError(f"{ref}: PCB pad count differs from transfer")
        refs[ref] = count
    if manifest is not None and set(refs) != set(manifest):
        raise ValueError("PCB references differ from transfer")

    counts = {}
    for variant in ("1ch", "4ch"):
        with (directory / f"bom-{variant}.csv").open(encoding="utf-8-sig", newline="") as stream:
            fitted = {r["Reference"] for r in csv.DictReader(stream)
                      if r["Scope"] == "Carrier" and int(r["Quantity"]) > 0 and r["Status"] != "DNI"}
        counts[variant] = sum(refs[r] for r in fitted)

    def route(net, endpoints):
        nodes = {layer: set() for layer in copper}
        graph = defaultdict(list)
        def edge(a, b, weight, via=0):
            graph[a].append((b, weight, via))
            graph[b].append((a, weight, via))
        for ref, xy, layers in pads[net]:
            for layer in layers:
                nodes[layer].add(xy)
                edge((ref,), (layer, *xy), 0)
        for via in children(board, "via"):
            if field(via, "net", [""])[-1] == net:
                xy = coord(point(via, "at"))
                for layer in copper:
                    nodes[layer].add(xy)
                edge((copper[0], *xy), (copper[1], *xy), 0, 1)
        segments = []
        for seg in children(board, "segment"):
            if field(seg, "net", [""])[-1] != net:
                continue
            layer = field(seg, "layer")[0]
            a, b = point(seg, "start"), point(seg, "end")
            nodes[layer].update([coord(a), coord(b)])
            segments.append((layer, a, b))
        for layer, a, b in segments:
            along = [xy for xy in nodes[layer]
                     if abs(complex(*xy)-a) + abs(complex(*xy)-b) < abs(b-a) + 1e-6]
            along.sort(key=lambda xy: abs(complex(*xy)-a))
            for p, q in zip(along, along[1:]):
                edge((layer, *p), (layer, *q), abs(complex(*p)-complex(*q)))
        start, finish = (endpoints[0],), (endpoints[1],)
        best = {start: (0., 0)}
        queue = [(0., 0, start)]
        while queue:
            d, vias, p = heappop(queue)
            if p == finish:
                return dict(mm=round(d,4), vias=vias)
            if (d,vias) > best[p]:
                continue
            for q, length, transition in graph[p]:
                updated = (d + length, vias + transition)
                if q not in best or updated < best[q]:
                    best[q] = updated
                    heappush(queue, (*updated, q))
        raise ValueError(f"No copper path {net} {endpoints}")

    paths = {}
    for ch in range(1,5):
        for letter,src,dst in (("A",7,1),("B",8,2)):
            net = f"RS485_{letter}{ch}"
            paths[net] = route(net,(f"J{ch+2}.{src}",f"J{ch+6}.{dst}"))["mm"]
    for letter,src,dst in (("H",3,1),("L",2,2)):
        paths["CAN"+letter] = route("CAN"+letter,(f"J14.{src}",f"J15.{dst}"))["mm"]
    details = {a+"-"+b:route(net,(a,b)) for net,a,b in [
        ("VIN12_RAW","J1.1","F1.1"),("VIN12_FUSED","F1.2","D_REV1.2"),
        ("VIN12_PROT","D_REV1.1","PS1.1"),("VIN12_PROT","D_REV1.1","PS2.1"),
        ("MCU_3V3","C10.1","J16.1"),("ESTOP_EXT","J25.2","R62.1")]}
    common = details["J1.1-F1.1"]["vias"] + details["F1.2-D_REV1.2"]["vias"]
    return dict(carrier_joints_on_PCB=counts, bus_module_to_header_mm_excluding_barrels=paths,
                smd_components=len(smd), footprints=len(refs), copper_paths=details,
                input_vias={r:common + details["D_REV1.1-"+r+".1"]["vias"] for r in ("PS1","PS2")})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("r7_kicad", type=Path, help="Read-only R7 kicad directory")
    args = parser.parse_args()
    directory = ROOT / "kicad"
    lite, r7 = components(directory), components(args.r7_kicad)
    check = compare_interfaces(lite, r7)
    electrical = check_electrical(lite)
    output = dict(interfaces=check, electrical=electrical, population={})
    for board, path, parts in [("L2", directory, lite), ("R7", args.r7_kicad, r7)]:
        output["population"][board] = {ch: population(path, parts, ch) for ch in ("1ch", "4ch")}
    output["pcb"] = board_audit(directory, "nucleo-carrier-lite", lite)
    pcb = output["pcb"]
    counts_ok = all(output["population"]["L2"][ch]["schematic_numbered_solder_lands"] == total
                    for ch, total in pcb["carrier_joints_on_PCB"].items())
    buses_ok = all(path is not None for path in pcb["bus_module_to_header_mm_excluding_barrels"].values())
    imu_feed = pcb["copper_paths"]["C10.1-J16.1"]
    print(json.dumps(output, indent=2))
    return int(bool(check["changes"] or electrical["wiring_failures"])
               or check["morpho_contacts"] != 76 or not electrical["run_high_pass"]
               or not counts_ok or not buses_ok or max(pcb["input_vias"].values()) > 4
               or imu_feed["mm"] >= 5 or imu_feed["vias"] != 0
               or pcb["copper_paths"]["J25.2-R62.1"]["mm"] >= 8)


if __name__ == "__main__":
    raise SystemExit(main())

