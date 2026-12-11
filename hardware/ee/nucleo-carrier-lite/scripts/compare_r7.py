# SPDX-License-Identifier: Apache-2.0
"""Compare exported electrical interfaces, then tally carrier-only populations."""
import argparse
import csv
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
INTERFACES = [f"J{n}" for n in range(3, 21)] + ["J22", "J23", "J24", "J25"]


def components(path):
    entries = json.loads((path / "netlist.json").read_text(encoding="utf-8-sig"))["components"]
    rows = {entry["ref"]: entry for entry in entries}
    if len(rows) != len(entries):
        raise ValueError("Duplicate netlist reference")
    return rows


def compare_interfaces(lite, r7):
    changes, removed = [], []
    morpho_contacts = 0
    for ref in INTERFACES:
        new, old = lite[ref], r7[ref]
        for pad in sorted(set(new["pins"]) | set(old["pins"])):
            def signature(component):
                name = component["pins"].get(pad)
                return ("NC" if name and name.startswith("unconnected-") else name,
                        component["pin_names"].get(pad))
            a, b = signature(old), signature(new)
            if ref in {"J11", "J12"}:
                morpho_contacts += 1
            if a == b:
                continue
            record = dict(ref=ref, pad=pad, r7=a, lite=b)
            if ref == "J12" and pad in {"1", "2"} and b[0] == "NC" and a[1] == b[1]:
                removed.append(record)
            else:
                changes.append(record)
    return dict(morpho_contacts=morpho_contacts, changes=changes, deleted_J21_paths=removed)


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
        for n, net in enumerate(expected.split(), 1):
            found = actual[str(n)]
            ok = found.startswith("unconnected-") if net == "-" else found == net
            if not ok:
                failures.append(f"{ref}.{n} expected {net}, got {found}")
    pads("U1", "MCU_TX_EN EXT_INTLK_RET GND GND GND - GND - GND GND GND OE_DE_n NRST COMM_3V3")
    pads("U2", "OE_DE_n MCU_DE1 DI4 MCU_DE2 DI3 MCU_DE3 DI2 MCU_DE4 DI1 GND MCU_TX1 DE4 MCU_TX2 DE3 MCU_TX3 DE2 MCU_TX4 DE1 OE_DE_n COMM_3V3")
    pads("U3", "GND RO1 MCU_RX1 GND RO2 MCU_RX2 GND MCU_RX3 RO3 GND MCU_RX4 RO4 GND MCU_3V3")
    pads("F1", "VIN12_RAW VIN12_FUSED")
    pads("D1", "VIN12_FUSED GND")
    pads("PS1", "VIN12_PROT GND E5V_RAW")
    pads("PS2", "VIN12_PROT GND COMM_RAW")
    pads("F2", "E5V_RAW E5V")
    pads("F3", "COMM_RAW COMM_3V3")
    pads("D2", "E5V GND")
    pads("D3", "COMM_3V3 GND")
    for i, net in enumerate(("GND", "VIN12_PROT", "E5V", "COMM_3V3", "MCU_3V3", "OE_DE_n"), 1):
        pads(f"TP{i}", net)
    pads("D13", "BIAS_A COMM_3V3")
    pads("D_REV1", "VIN12_PROT VIN12_FUSED")
    for ref, net in zip(("D8", "D9", "D10", "D11", "D12"),
                        ("LIDAR_SYNC_MCU", "DOCK_PRESENT", "CHG_ACTIVE", "CHG_HEALTHY", "ESTOP_SENSE")):
        pads(ref, f"GND MCU_3V3 {net}")
    resistors = [p for p in parts.values() if p["footprint"].startswith("Resistor_SMD:R_")]
    def resistor(a, b):
        matches = [p for p in resistors if set(p["pins"].values()) == {a, b}]
        if len(matches) != 1:
            raise ValueError(f"Expected one resistor between {a} and {b}, got {len(matches)}")
        value = matches[0]["value"].upper().replace(" ", "")
        for prefix, multiplier in (("K", 1000), ("R", 1)):
            if prefix in value:
                return float(value.replace(prefix, ".")) * multiplier
        return float(value)
    for ch in range(1, 5):
        for a,b in [("BIAS_A", f"RS485_A{ch}"), (f"RS485_B{ch}", "GND")]:
            if resistor(a, b) != 330:
                failures.append(f"{a} to {b} bias resistor must be 330 ohms")
    rail, = set(parts["R1"]["pins"].values()) - {"RUN_SEND"}
    vcc = {"COMM_3V3": 3.3, "E5V": 5.0}[rail]
    top, bottom = resistor(rail, "RUN_SEND"), resistor("EXT_INTLK_RET", "GND")
    nominal = vcc * bottom / (top + bottom)
    low = vcc * 0.95 * bottom * 0.99 / (top * 1.01 + bottom * 0.99)
    # Same conditional loading assumptions as the R7 report. Both bounds
    # are separate from production testing of the regulator, D13 and harness.
    load = 1 / (2 / (120 * 0.99) + 4 / 12000)
    idle = (3.135 - 0.350) * load / (2 * 330 * 1.01 + load)
    return dict(wiring_failures=failures, run_supply=rail, run_closed_nominal_V=nominal,
                run_closed_V_rail_minus5_resistors_1pct=low, run_required_high_V=2.0,
                run_high_pass=low >= 2.0, bias_idle_mV_R7_load_assumptions=idle * 1000)



def board_audit(directory, stem):
    """Count physical pads from the PCB and measure routed lengths between bus sockets."""
    from collections import defaultdict
    from heapq import heappop, heappush
    from math import cos, radians, sin
    from check_a02_clearance import children, field, parse_sexpr

    board = parse_sexpr((directory / (stem + ".kicad_pcb")).read_text(encoding="utf-8-sig"))
    pads, refs = defaultdict(list), {}
    def point(node, tag):
        return complex(*map(float, field(node, tag)[:2]))
    def coord(p):
        return (round(p.real, 5), round(p.imag, 5))
    copper = ("F.Cu", "B.Cu")
    for fp in children(board, "footprint"):
        props = {p[1]: p[2] for p in children(fp, "property")}
        ref = props["Reference"]
        pos = field(fp, "at")
        angle = -radians(float(pos[2]) if len(pos) > 2 else 0)
        rot = complex(cos(angle), sin(angle))
        origin = point(fp, "at")
        count = 0
        for pad in children(fp, "pad"):
            if pad[2] not in ("thru_hole", "smd") or not any(layer.endswith(".Cu") for layer in field(pad, "layers")):
                continue
            count += 1
            net = field(pad, "net", [""])[-1]
            if net:
                xy = coord(origin + rot * point(pad, "at"))
                layers = copper if pad[2] == "thru_hole" else (field(fp, "layer")[0],)
                pads[net].append((ref, xy, layers))
        refs[ref] = count

    counts = {}
    for variant in ("1ch", "4ch"):
        with (directory / f"bom-{variant}.csv").open(encoding="utf-8-sig", newline="") as stream:
            fitted = {r["Reference"] for r in csv.DictReader(stream)
                      if r["Scope"] == "Carrier" and int(r["Quantity"]) > 0 and r["Status"] != "DNI"}
        counts[variant] = sum(refs[r] for r in fitted)

    paths = {}
    for ch in range(1, 6):
        endpoints = (f"J{ch+2}", f"J{ch+6}") if ch < 5 else ("J14", "J15")
        nets = (f"RS485_A{ch}", f"RS485_B{ch}") if ch < 5 else ("CANH", "CANL")
        for net in nets:
            nodes = {layer: set() for layer in copper}
            graph = defaultdict(list)
            def edge(a, b, weight):
                graph[a].append((b, weight))
                graph[b].append((a, weight))
            for ref, xy, layers in pads[net]:
                for layer in layers:
                    nodes[layer].add(xy)
                    edge((ref,), (layer, *xy), 0)
            for via in children(board, "via"):
                if field(via, "net", [""])[-1] == net:
                    xy = coord(point(via, "at"))
                    for layer in copper:
                        nodes[layer].add(xy)
                    edge((copper[0], *xy), (copper[1], *xy), 0)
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
            best = {start: 0.0}
            queue = [(0.0, start)]
            while queue:
                d, p = heappop(queue)
                if p == finish:
                    break
                if d > best[p]:
                    continue
                for q, length in graph[p]:
                    updated = d + length
                    if updated < best.get(q, float("inf")):
                        best[q] = updated
                        heappush(queue, (updated, q))
            paths[net] = round(best[finish], 3) if finish in best else None
    return dict(carrier_joints_on_PCB=counts, bus_module_to_header_mm_excluding_barrels=paths)



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("r7_kicad", type=Path, help="Read-only R7 kicad directory")
    args = parser.parse_args()
    directory = ROOT / "kicad"
    lite, r7 = components(directory), components(args.r7_kicad)
    check = compare_interfaces(lite, r7)
    electrical = check_electrical(lite)
    output = dict(interfaces=check, electrical=electrical, population={})
    for board, path, parts in [("L1", directory, lite), ("R7", args.r7_kicad, r7)]:
        output["population"][board] = {ch: population(path, parts, ch) for ch in ("1ch", "4ch")}
    output["pcb"] = board_audit(directory, "nucleo-carrier-lite")
    pcb = output["pcb"]
    counts_ok = all(output["population"]["L1"][ch]["schematic_numbered_solder_lands"] == total
                    for ch, total in pcb["carrier_joints_on_PCB"].items())
    buses_ok = all(path is not None for path in pcb["bus_module_to_header_mm_excluding_barrels"].values())
    print(json.dumps(output, indent=2))
    return int(bool(check["changes"] or electrical["wiring_failures"])
               or check["morpho_contacts"] != 76 or not electrical["run_high_pass"]
               or not counts_ok or not buses_ok)


if __name__ == "__main__":
    raise SystemExit(main())

