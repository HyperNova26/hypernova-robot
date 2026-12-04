#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""A07 carrier hand-solder workload from KiCad 7–10 board footprints.

--multi-part-map takes {"J11": 2, "BOB": 2}. Exact references override
reference prefixes. Counts are loose pieces installed on the carrier.
--variant-file takes {"1ch": ["J2", "J3"], "2ch": ["J3"], "4ch": []}.
Each list adds exact DNI references to the PCB's own DNP flags.
Without variants the as-drawn population is compared with P2.5 4ch.
External harness soldering, module modifications and crimps need a separate tally.
"""
import argparse
from collections import Counter
from dataclasses import dataclass
import json
from pathlib import Path
import re

from check_a02_clearance import children, field, parse_sexpr


BASELINES = {"1ch": (127, 501), "2ch": (132, 517), "4ch": (142, 549)}
MECHANICAL = re.compile(r"(?:^|[:_-])(mountinghole|testpoint|fiducial)(?:$|[_:-])", re.I)
IMPERIAL = re.compile(r"(?:^|[:_-])0402_1005Metric(?:$|[_:-])", re.I)


@dataclass
class Part:
    ref: str
    prefix: str
    excluded: str
    dnp: bool
    imperial: bool
    tht: int
    smt: int


def read_board(source):
    board = parse_sexpr(source)
    if board[:1] != ["kicad_pcb"]:
        raise ValueError("expected kicad_pcb root")
    parts = []
    refs = set()
    for fp in children(board, "footprint"):
        props = {p[1]: p[2] for p in children(fp, "property")}
        ref = props.get("Reference") or next(
            (t[2] for t in children(fp, "fp_text") if t[1] == "reference"), "")
        attrs = set(field(fp, "attr", []))
        reasons = attrs & {"board_only", "exclude_from_bom"}
        mechanical = MECHANICAL.search(fp[1])
        if mechanical:
            reasons.add(mechanical[1])
        if not reasons:
            if not ref or ref in refs:
                raise ValueError(f"missing or duplicate assembly reference: {ref!r}")
            refs.add(ref)
        prefix = re.split(r"\d", ref, maxsplit=1)[0]
        joints = set()
        for pad in children(fp, "pad"):
            name, kind = pad[1:3]
            if kind not in {"thru_hole", "smd"} or (not name and kind == "thru_hole"):
                continue
            # Paste-only apertures have no joint. Count opposite-side SMT
            # lands separately, and repeated MP numbers at distinct sites.
            copper = tuple(sorted(x for x in field(pad, "layers") if x.endswith(".Cu")))
            if not copper:
                continue
            xy = tuple(map(float, field(pad, "at")[:2]))
            joints.add((kind, name, xy, copper if kind == "smd" else ()))
        counts = Counter(j[0] for j in joints)
        dnp = "dnp" in attrs or field(fp, "dnp", ["no"]) == ["yes"]
        parts.append(Part(ref or fp[1], prefix, ", ".join(sorted(reasons)), dnp,
                          prefix == "R" and bool(IMPERIAL.search(fp[1])),
                          counts["thru_hole"], counts["smd"]))
    return parts


def report(parts, pieces, dni):
    population = [p for p in parts if not p.excluded]
    refs = {p.ref for p in population}
    if not isinstance(dni, list) or not all(isinstance(ref, str) for ref in dni):
        raise ValueError("variant must be a list of exact DNI references")
    unknown = set(dni) - refs
    if unknown:
        raise ValueError(f"unknown DNI references: {sorted(unknown)}")
    for key, value in pieces.items():
        if key not in refs and not any(p.prefix == key for p in population):
            raise ValueError(f"unknown multi-part reference or prefix: {key}")
        if type(value) is not int or value < 1:
            raise ValueError(f"expected positive integer piece count for {key}")
    omitted = set(dni) | {p.ref for p in population if p.dnp}
    mounted = [p for p in population if p.ref not in omitted]
    tht = sum(p.tht for p in mounted)
    smt = sum(p.smt for p in mounted)
    return dict(scope="Carrier only; external module work, harness joints and crimps are uncounted.",
                mounted_refs=len(mounted),
                physical_parts=sum(pieces.get(p.ref, pieces.get(p.prefix, 1)) for p in mounted),
                tht=tht, smt=smt, joints=tht + smt, dnp_count=len(omitted), dnp=sorted(omitted),
                excluded=[{"ref": p.ref, "reason": p.excluded} for p in parts if p.excluded],
                mounted_by_prefix=dict(sorted(Counter(p.prefix for p in mounted).items())),
                imperial_0402_resistors=sum(p.imperial for p in mounted))


def read_object(path):
    obj = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(obj, dict):
        raise ValueError(f"{path}: expected a JSON object")
    return obj


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("board", type=Path)
    parser.add_argument("--multi-part", action="append", default=[], metavar="REF=N")
    parser.add_argument("--multi-part-map", type=Path)
    parser.add_argument("--variant-file", type=Path)
    parser.add_argument("--compare-p25", action="store_true")
    parser.add_argument("--json", type=Path, metavar="PATH")
    args = parser.parse_args()
    try:
        parts = read_board(args.board.read_text(encoding="utf-8-sig"))
        pieces = read_object(args.multi_part_map) if args.multi_part_map else {}
        for spec in args.multi_part:
            ref, value = spec.split("=", 1)
            pieces[ref] = int(value)
        variants = read_object(args.variant_file) if args.variant_file else {"as_drawn": []}
        if not variants:
            raise ValueError("empty variant file")
        results = {}
        for name, dni in variants.items():
            row = report(parts, pieces, dni)
            if args.compare_p25:
                baseline = name if args.variant_file else "4ch"
                if baseline not in BASELINES:
                    raise ValueError("--compare-p25 requires 1ch, 2ch or 4ch variant names")
                physical, joints = BASELINES[baseline]
                row["p25"] = dict(variant=baseline, physical_parts=physical, joints=joints,
                                  physical_delta=row["physical_parts"] - physical,
                                  joints_delta=row["joints"] - joints)
                if baseline == "4ch":
                    row["p25"].update(tht=543, smt=6)
            results[name] = row
        output = json.dumps(results, indent=2, ensure_ascii=False)
        if args.json:
            inputs = [args.board, args.multi_part_map, args.variant_file]
            if any(p and p.resolve() == args.json.resolve() for p in inputs):
                raise ValueError("JSON output must differ from all inputs")
            args.json.write_text(output + "\n", encoding="utf-8")
        print(output)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
