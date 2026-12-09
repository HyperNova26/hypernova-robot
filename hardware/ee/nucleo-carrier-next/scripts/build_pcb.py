#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Generate the carrier from the KiCad 10 libraries and the schematic transfer.

Coordinates are millimetres, looking at the component side, Y south.
"""
import collections
import heapq
import json
import math
import os
from pathlib import Path
import re
import sys
import uuid
from dataclasses import dataclass

sys.dont_write_bytecode = True
from check_a02_clearance import (DEFAULT_LAYERS, TOKEN, box, children, field, parse_sexpr,
                                 read_component, union_distance)


KICAD = Path(__file__).resolve().parents[1] / "kicad"
BOARD = KICAD / "nucleo-carrier-next.kicad_pcb"
LIBRARY = Path(os.environ.get("KICAD10_FOOTPRINT_DIR",
               r"C:\Program Files\KiCad\10.0\share\kicad\footprints"))
WIDTH, HEIGHT = 180, 150
STEP = .25
NX, NY = int(WIDTH / STEP) + 1, int(HEIGHT / STEP) + 1
PLANE = NX * NY
POWER = set("VIN12_RAW VIN12_FUSED VIN12_MID VIN12_PROT E_SW E5V_RAW E5V "
            "C_SW COMM_RAW COMM_3V3 MCU_3V3".split())
# All splits are on In1. In2 remains a continuous return plane.
ISLANDS = [("E5V", .4, 41.0), ("GND", 41.5, 65.0),
           ("MCU_3V3", 65.5, 110.0), ("COMM_3V3", 110.5, WIDTH - .4)]
BOB_X, BOB_Y, BOB_PITCH = 142, 13, 30.5
NAMESPACE = uuid.UUID("c24d7c31-8c9f-482f-bf86-f834de42e148")


def uid(name):
    return str(uuid.uuid5(NAMESPACE, name))


def quote(value):
    return json.dumps(str(value), ensure_ascii=False)


def num(value):
    return format(round(value, 6), ".6f").rstrip("0").rstrip(".") or "0"


def coords(p):
    return f"{num(p.real)} {num(p.imag)}"


def placement():
    pos = {}

    def put(ref, x, y, angle=0):
        if ref in pos:
            raise ValueError(f"duplicate position: {ref}")
        pos[ref] = (complex(x, y), angle)

    def row(refs, x, y, pitch):
        for i, ref in enumerate(refs.split()):
            put(ref, x + i * pitch, y)

    for i, (x, y) in enumerate(((5, 5), (WIDTH-5, 5), (WIDTH-5, HEIGHT-5), (5, HEIGHT-5)), 1):
        put(f"H{i}", x, y)
    # Pad 1 is the footprint origin. USB west puts CN7 south of CN10.
    put("J11", 33, 79, 90)
    put("J12", 33, 79-60.96, 90)
    put("J16", 89, 17)
    put("C35", 112, 22)
    row("J17 J18 J19 J20 J21", 17, 5, 18)
    row("R40 R41", 105, 6, 5)
    for i in range(4):
        y = BOB_Y + BOB_PITCH * i
        put(f"J{i+3}", BOB_X, y)
        put(f"J{i+7}", 174, y + 5.08, 90)
        put(f"R{i+35}", 167, y + 7.62, 90)
        put(f"C{i+29}", 137, y - 4)
    # FA249 0.800 inch row separation remains provisional pending caliper measurement.
    put("J13", 134, 129)
    put("J14", 154.32, 136.62, 180)
    put("R39", 165, 129, -90)
    put("J15", 174, 131.54, -90)
    put("C33", 129, 134)
    put("C34", 159, 139)
    put("J22", 5, 132, -90)
    put("J23", 123, 142)
    put("J1", 16, 143)
    put("J2", 27, 143)
    put("J24", 37, 143)
    put("J25", 54, 143)
    row("TP1 TP2 TP3 TP4 TP5 TP6 TP7 TP8", 63, 142, 6)
    put("PC1", 126, 25)
    row("F1 D1 C1", 18, 131, 9)
    put("U1", 48, 117)
    put("Q1", 39, 119)
    put("Q2", 39, 113)
    put("C2", 48, 111)
    row("R1 R2 R3", 37, 98, 5)
    row("R4 R5 R6", 37, 103, 5)
    for x, y, buck, coil, caps, resistors in [
            (22, 100, "U2", "L1", (3, 4, 5, 6, 7), (7, 8, 9)),
            (131, 76, "U4", "L2", (12, 13, 14, 15, 16), (11, 12, 13))]:
        put(buck, x, y)
        put(coil, x-10, y, 180)
        # Route VIN from bulk to HF capacitor to the IC pin.
        for idx, (dx, dy, angle) in zip(caps, [(0, 8.0, 0), (-0.5, 4.3, 0),
                                               (-1, -3.25, 180), (-19, 0, 90), (-19, 6, 90)]):
            put(f"C{idx}", x+dx, y+dy, angle)
        feedback = [(10, 7), (8, -5), (8, -11)] if buck == "U2" else [(0,12), (4,-10.5), (-7,-14)]
        for idx, (dx, dy) in zip(resistors, feedback):
            put(f"R{idx}", x+dx, y+dy)
    put("U3", 20, 113)
    put("C8", 12, 114)
    put("D2", 14, 125, 90)
    put("C9", 24, 113, 90)
    put("C10", 20, 118)
    put("C11", 27, 109)
    put("R10", 32, 112)
    put("F2", 116, 66)
    put("C17", 117, 56)
    put("C18", 128, 56)
    put("C19", 136, 60, 90)
    put("D3", 129, 64, 90)
    put("U6", 84.75, 131.25, -90)
    put("U7", 92.5, 131.5, 90)
    put("U8", 89.75, 125.25)
    put("U9", 99.5, 129.75)
    put("U10", 109.75, 126.75, 180)
    put("U5", 75.5, 119)
    for i, (x,y) in enumerate([(75,114), (70,119), (80,125), (93.75,126.25),
                                (84.5,123), (84.5,118), (100.5,122), (119,127)], 20):
        put(f"C{i}", x,y)
    row("R14 R15 R16 R17", 69, 105, 5)
    put("R18", 96.5, 114.5)
    row("R19 R20 R21 R22", 91, 106, 5)
    put("R23", 90.25, 120, 180)
    row("R24 R25 R26 R27", 106, 111, 5)
    put("R28", 89.5, 114, 90)
    put("R29", 95, 120)
    put("R30", 112, 103)
    row("R31 R32 R34", 38, 126, 6)
    put("D7", 45, 132)
    put("R33", 113.5, 136.25)
    put("U11", 100, 68)
    put("C28", 94, 69, 90)
    put("D13", 119.5, 45, 180)
    for i,(x,y) in enumerate([(53,89),(72,90),(116,94),(94,95),
                              (125,45),(125,49.5),(90,37),(92,83),(90,59)], 1):
        put(f"RN{i}", x, y)
    row("R42 R43", 54, 122, 6)
    put("D8", 59, 128)
    row("D4 D5 D6", 57, 98, 9)
    row("R44 R45 R46", 88, 52, 6)
    put("Q3", 125, 119)
    row("R47 R48", 124, 105, 6)
    row("R49 R50 R51 R52 R53", 56, 110, 5)
    row("D9 D10 D11 D12", 91, 76, 5)
    return pos


class Quoted(str):
    """Keep library S-expression strings distinguishable from KiCad atoms."""


def library_tree(text):
    stack = [[]]
    for token in TOKEN.findall(text):
        if token == "(":
            stack.append([])
        elif token == ")":
            item = stack.pop()
            stack[-1].append(item)
        elif token.startswith('"'):
            stack[-1].append(Quoted(parse_sexpr("(" + token + ")")[0]))
        elif not token.isspace() and not token.startswith(";"):
            stack[-1].append(token)
    if len(stack) != 1 or len(stack[0]) != 1:
        raise ValueError("invalid library footprint")
    return stack[0][0]


def sexpr(item):
    if isinstance(item, list):
        return "(" + " ".join(map(sexpr, item)) + ")"
    return quote(item) if isinstance(item, Quoted) else str(item)


def library(ident):
    lib, name = ident.split(":")
    folder = KICAD / "CarrierNext.pretty" if lib == "CarrierNext" else LIBRARY / (lib + ".pretty")
    return library_tree((folder / (name + ".kicad_mod")).read_text(encoding="utf-8"))


def point(item, key):
    x, y = field(item, key)[:2]
    return complex(float(x), float(y))


def turn(angle):
    return (1, -1j, -1, 1j)[int(angle / 90) % 4]


@dataclass
class Pad:
    ref: str
    number: str
    net: str
    center: complex
    size: complex
    through: bool
    outward: complex
    terminal: int = -1


def transfer(part, fp, position):
    ref, ident = part["ref"], part["footprint"]
    origin, angle = position
    if field(fp, "layer") != ["F.Cu"] or angle % 90:
        raise ValueError(f"{ref}: expected front placement at a multiple of 90 degrees")
    axis = turn(angle)
    fp[1] = Quoted(ident)
    fp[:] = [v for v in fp if not isinstance(v, list) or v[0] not in
             ("version", "generator", "generator_version", "embedded_fonts")]
    fp.insert(2, ["at", *coords(origin).split(), angle])
    fp.insert(3, ["uuid", Quoted(part["uuid"])])
    if part.get("path"):
        fp.extend([["path", Quoted(part["path"])], ["sheetname", Quoted("")],
                   ["sheetfile", Quoted(BOARD.with_suffix(".kicad_sch").name)]])
    props = {**part.get("fields", {}), "Reference": ref, "Value": part["value"]}
    for prop in children(fp, "property"):
        if prop[1] in props:
            prop[2] = Quoted(props.pop(prop[1]))
        if prop[1] == "Reference" and ref in ("C9","U9","C25","C13","C26","U7","TP8","C22",
                                             "U6","TP6","U10","U2","U4","C5","C14"):
            prop.append(["hide","yes"])
        if prop[1] == "Reference" and ref == "J5":
            next(children(prop,"at"))[1:3] = [8.89,21]
        if prop[1] == "Reference" and ref == "R23":
            next(children(prop, "at"))[1:3] = [0, 1.7]
    for name, val in props.items():
        fp.append(["property", Quoted(name), Quoted(val), ["at", 0, 0],
                   ["layer", Quoted("F.Fab")], ["hide", "yes"],
                   ["effects", ["font", ["size", 1, 1], ["thickness", .15]]]])
    attr = next(children(fp, "attr"), None)
    if attr is None:
        attr = ["attr"]
        fp.append(attr)
    for flag in ("dnp", "exclude_from_bom", "board_only"):
        if (part.get(flag) or (flag == "board_only" and ref.startswith("H"))) and flag not in attr:
            attr.append(flag)
    pads = []
    for i, item in enumerate(fp):
        if not isinstance(item, list):
            continue
        kind = item[0]
        if kind.startswith("fp_") or kind in ("pad", "property", "zone"):
            item[:] = [v for v in item if not isinstance(v, list) or v[0] != "uuid"]
            item.append(["uuid", Quoted(uid(f"{ref}/{i}"))])
        if kind not in ("pad", "property", "fp_text"):
            continue
        at = next(children(item, "at"))
        rotation = (float(at[3]) if len(at) > 3 else 0) + angle
        at[3:] = [num(rotation)]
        if kind != "pad":
            continue
        number = item[1]
        net = part.get("pins", {}).get(number, "")
        if net:
            item.extend([["net", Quoted(net)], ["pinfunction", Quoted(part["pin_functions"][number])],
                         ["pintype", Quoted(part["pin_types"][number])]])
        local = point(item, "at")
        size = point(item, "size")
        if int(rotation / 90) % 2:
            size = complex(size.imag, size.real)
        direction = axis * (1 if local.real >= 0 else -1)
        if ref == "J22":
            direction = axis * (1j if local.imag > 0 else -1j)
        pads.append(Pad(ref, number, net, origin + axis*local, size,
                        item[2] in ("thru_hole", "np_thru_hole"), direction))
    if part.get("pins") and {p.number for p in pads if p.net} != set(part["pins"]):
        raise ValueError(f"{ref}: transferred pad set differs from netlist")
    return pads


def nucleo_bounds(pin1):
    # USB west. The KiCad STM32_Nucleo-64_Morpho template registers CN7.1
    # 3.25 mm from its CN7-side edge and 50.76 mm from the non-USB end.
    # Extending that datum to the 82.50 x 70.00 mm MB1367 PCB gives 31.74 mm
    # from CN7.1 to the USB-end PCB edge (connector shell excluded). The local
    # MB1367C assembly photo scaled against the mounting holes gives ~31.7 mm.
    # P2.5's R10 equipment envelope is for chassis packaging, not this pin datum.
    return pin1.real-31.74, pin1.imag-66.75, pin1.real+50.76, pin1.imag+3.25


def verify_morpho(pads, footprints):
    # UM2505 top view (+Y south), referred to CN7.1 with USB north.
    # In carrier coordinates R(x,y)=(y,-x), R^T R=I and det(R)=+1.
    origin = next(p.center for p in pads if p.ref == "J11" and p.number == "1")
    for ref, offset in (("J11", 0), ("J12", 60.96)):
        socket = {int(p.number): p for p in pads if p.ref == ref}
        if set(socket) != set(range(1, 39)) or not all(p.through for p in socket.values()):
            raise ValueError(f"{ref}: expected 38 through pads")
        for n, pad in socket.items():
            row, col = divmod(n - 1, 2)
            expected = origin - 1j * complex(offset + col * 2.54, row * 2.54)
            if abs(pad.center - expected) > 1e-6:
                raise ValueError(f"{ref}.{n}: expected {expected}, found {pad.center}")
        center = sum(p.center for p in socket.values()) / len(socket)
        if abs(center - (origin - 1j * complex(offset + 1.27, 22.86))) > 1e-6:
            raise ValueError(f"{ref}: incorrect socket center {center}")

    x0, y0, x1, y1 = nucleo_bounds(origin)
    envelope = box(complex((x0+x1)/2, (y0+y1)/2), 1, x1-x0, y1-y0)
    gaps = []
    for fp in footprints:
        component = read_component(fp, DEFAULT_LAYERS.split(","), True, False, False)
        if component.ref not in ("J11", "J12"):
            gap = union_distance([envelope], component.shapes["F.Cu"])[0]
            gaps.append((gap, component.ref))
        if component.ref == "J16":
            # BST00767 F.Fab body is 22 x 14 mm, offset from pad 1.
            axis = turn(float(field(fp, "at")[2]))
            body = point(fp, "at") + axis * complex(8.89, 5.5)
            keepout = box(body, axis, 22+2*3, 14+2*3)
            lands = [box(p.center, 1, p.size.real, p.size.imag) for p in pads
                     if p.through and p.ref != "J16"]
            if union_distance([keepout], lands)[0] <= 0:
                raise ValueError("Foreign through pad intersects J16 body + 3 mm")
    gap, ref = min(gaps)
    if gap < 2:
        raise ValueError(f"Nucleo assembly envelope: {ref} at {gap:.3f} mm")
    print(f"Nucleo assembly envelope: closest {ref} at {gap:.3f} mm")


def trace_width(net):
    if net in POWER:
        return .6
    return .25 if net.startswith("RS485_") or net in ("CANH", "CANL") else .20


def index(p):
    return round(p.imag/STEP)*NX + round(p.real/STEP)


def location(i):
    y, x = divmod(i % PLANE, NX)
    return complex(x*STEP, y*STEP)


@dataclass
class Obstacle:
    net: str
    layers: tuple
    left: float
    top: float
    right: float
    bottom: float
    hole: bool = False

    @classmethod
    def copper(cls, net, layers, a, b, radius, hole=False):
        return cls(net, layers, min(a.real,b.real)-radius, min(a.imag,b.imag)-radius,
                   max(a.real,b.real)+radius, max(a.imag,b.imag)+radius, hole)

    def gap(self, other):
        return math.hypot(max(self.left-other.right, other.left-self.right, 0),
                          max(self.top-other.bottom, other.top-self.bottom, 0))

    def paint(self, mask, margin, layers=None):
        # Rectangular, conservative dilation of copper bounds. Grid-aligned
        # track centre lines and pad-end escapes are reserved before routing.
        x0 = max(0, math.ceil((self.left-margin)/STEP))
        x1 = min(NX-1, math.floor((self.right+margin)/STEP))
        y0 = max(0, math.ceil((self.top-margin)/STEP))
        y1 = min(NY-1, math.floor((self.bottom+margin)/STEP))
        if x1 < x0:
            return
        fill = b"\1" * (x1-x0+1)
        for layer in self.layers if layers is None else layers:
            start = layer*PLANE + y0*NX + x0
            for row in range(y0, y1+1):
                mask[start:start+len(fill)] = fill
                start += NX


class Router:
    def __init__(self, pads):
        self.pads = pads
        self.objects = []
        self.tracks = []
        self.vias = []
        self.errors = []
        self.groups = collections.defaultdict(list)
        for p in pads:
            self.objects.append(Obstacle.copper(p.net, (0,1) if p.through else (0,),
                                                p.center-p.size/2, p.center+p.size/2, 0, p.through))
            if p.net:
                self.groups[p.net].append(p)
            if re.fullmatch(r"H[1-4]",p.ref):
                self.objects.append(Obstacle.copper("",(0,1),p.center,p.center,3.5,True))
        self.terminal_planes = collections.defaultdict(set)
        self.bus_roots = collections.defaultdict(set)

    def track(self, net, a, b, layer, width=None):
        if abs(b-a) < 1e-6:
            return
        width = trace_width(net) if width is None else width
        self.tracks.append((net, a, b, layer, width))
        # A large rectangular bounding box around a 45-degree segment would
        # hide otherwise usable copper. Rasterise its swept width in steps.
        steps = max(1,math.ceil(min(abs((b-a).real),abs((b-a).imag))/STEP))
        for i in range(steps):
            self.objects.append(Obstacle.copper(net,(layer,),a+(b-a)*i/steps,
                                                a+(b-a)*(i+1)/steps,width/2))

    def via(self, net, p):
        size = .6 if net in POWER or net == "GND" else .55
        self.vias.append((net, p, size))
        self.objects.append(Obstacle.copper(net, (0,1), p, p, size/2, True))

    def bus_pairs(self):
        # The socket, cable and termination share one short differential pair.
        # The 0.50 mm centre spacing leaves 0.25 mm edge-to-edge. Only the
        # breakout at the different connector pitches opens the pair.
        by_ref = {(p.ref,p.net):p for p in self.pads}
        buses = [(f"J{i+3}",f"J{i+7}",f"R{i+35}",f"RS485_A{i+1}",f"RS485_B{i+1}")
                 for i in range(4)]
        buses.append(("J14","J15","R39","CANH","CANL"))
        for module, header, resistor, positive, negative in buses:
            a,b = [by_ref[module,n].center for n in (positive,negative)]
            for n in (positive,negative):
                mod,leg,term = [by_ref[ref,n] for ref in (module,header,resistor)]
                mid = (a.imag+b.imag)/2
                y = mid + math.copysign(.25,mod.center.imag-mid)
                left = complex(mod.center.real+abs(mod.center.imag-y),y)
                right = complex(leg.center.real-abs(leg.center.imag-y),y)
                tap = complex(term.center.real-abs(term.center.imag-y),y)
                for start,end in [(mod.center,left),(left,tap),(tap,right),
                                  (right,leg.center),(tap,term.center)]:
                    self.track(n,start,end,0)
                self.bus_roots[n].update(id(p) for p in (mod,leg,term))

    def switch_nodes(self):
        # The bootstrap capacitor terminal and the inductor terminate on the
        # same wide switch node. Place the three branches before signal escape.
        for net in ("E_SW","C_SW"):
            parts = {p.ref[0]:p for p in self.groups[net]}
            ic, coil, cap = [parts[k].center for k in ("U","L","C")]
            tap = complex(cap.real-.5,ic.imag)
            elbow = complex(tap.real,cap.imag+.5)
            for a,b in ((ic,tap),(tap,coil),(tap,elbow),(elbow,cap)):
                self.track(net,a,b,0)

    def escape(self, p, needs_via, reserve_space=True):
        # Prefer a direct orthogonal launch for tight-pitch gull-wing pins.
        # Endpoints sit on the search grid. Through pads offer both layers.
        a = p.center
        near = [o for o in self.objects if o.left < a.real+8 and o.right > a.real-8
                and o.top < a.imag+8 and o.bottom > a.imag-8]
        regular = [o for o in near if o.net != p.net and 0 in o.layers]
        own_pads = [o for o in near if o.net == p.net and len(o.layers) == 1]
        if p.through:
            direction = 0
        else:
            direction = p.outward
        extent = (p.size.real if direction.real else p.size.imag) / 2
        # Escape TSOT pins at their own pitch before snapping to the coarser
        # routing grid. Immediately outside the land the neck can widen.
        if p.ref == "U1":
            # TSOT-23-8 has 0.65 pitch and 0.50-wide native lands. Fan
            # outward along the pin axis, then spread to a 1 mm track pitch.
            origin = sum(q.center for q in self.pads if q.ref == "U1") / 8
            dy = a.imag-origin.imag
            q = origin + 4*direction + (1.5 if abs(dy)>.65 else .5)*math.copysign(1,dy)*1j
            elbow = a + direction*1.15
            self.track(p.net,a,elbow,0,.20)
            self.track(p.net,elbow,q,0,.20)
            p.terminal = index(q)
            if needs_via:
                self.via(p.net,q)
            else:
                self.objects.append(Obstacle.copper(p.net,(0,1),q,q,.30))
            return
        reserve = needs_via or (not p.through and reserve_space)
        intent = a + direction * (extent + (1.0 if reserve else .35))
        if p.ref.startswith("L") or p.net in ("FAST_OK","OE_DE_n"):
            intent = a
            reserve = False
        center = location(index(intent))
        choices = sorted((center+complex(dx,dy)*STEP for dx in range(-6,7) for dy in range(-6,7)),
                         key=lambda q: (abs(q-intent), abs(q-a), q.real, q.imag))
        for q in choices:
            if min(q.real, q.imag, WIDTH-q.real, HEIGHT-q.imag) < 1:
                continue
            lead = Obstacle.copper(p.net, (0,), a, q, trace_width(p.net)/2)
            if any(lead.gap(o) < .202 for o in regular):
                continue
            if reserve:
                disc = Obstacle.copper(p.net, (0,1), q, q, .30)
                if (any(disc.gap(o) < .202 for o in near if o.net != p.net or o.hole)
                        or any(disc.gap(o) < .10 for o in own_pads)):
                    continue
            if p.through and any(lead.gap(o) < .202 for o in near if o.net != p.net and 1 in o.layers):
                continue
            p.terminal = index(q)
            if p.through:
                # The route may launch on either face. Put each stub only on
                # its used face in emit_path, avoiding dangling duplicate tips.
                self.objects.append(lead)
                self.objects.append(Obstacle.copper(p.net, (1,), a,q,trace_width(p.net)/2))
            else:
                self.track(p.net, a, q, 0)
            if needs_via:
                self.via(p.net,q)
            elif reserve:
                self.objects.append(Obstacle.copper(p.net,(0,1),q,q,.30))
            return
        if reserve and not needs_via:
            self.escape(p,False,False)
        else:
            self.errors.append(f"{p.ref}.{p.number}: no escape for {p.net}")

    def raw_power_straps(self):
        # Reserve the wide 1 oz F.Cu feeds before escaping the signal pads.
        self.strapped_pads = set()
        by_rp = {(p.ref, p.number): p for p in self.pads}
        # A broad rail approaches the 0.95 mm pitch corner pin from the north.
        # Land the rounded trace cap on the exposed toe, clear of the GND pin.
        l1_2, c8_1, u3_1 = by_rp["L1", "2"], by_rp["C8", "1"], by_rp["U3", "1"]
        toe = u3_1.center - .55j
        bend = complex(l1_2.center.real, toe.imag)
        self.track("E5V_RAW", l1_2.center, bend, 0, 2.0)
        self.track("E5V_RAW", bend, toe, 0, 1.8)
        self.track("E5V_RAW", bend, c8_1.center, 0, 1.8)
        self.strapped_pads.update((id(c8_1), id(u3_1)))
        self.groups["E5V_RAW"] = [p for p in self.groups["E5V_RAW"] if id(p) not in (id(c8_1), id(u3_1))]
        # Run the COMM strap around the inductor directly to the fuse.
        l2_2, f2_1 = by_rp["L2", "2"], by_rp["F2", "1"]
        c_turn1 = l2_2.center - 6.5j
        c_turn2 = complex(f2_1.center.real, c_turn1.imag)
        self.track("COMM_RAW", l2_2.center, c_turn1, 0, 1.8)
        self.track("COMM_RAW", c_turn1, c_turn2, 0, 1.8)
        self.track("COMM_RAW", c_turn2, f2_1.center, 0, 1.8)
        self.strapped_pads.add(id(f2_1))
        self.groups["COMM_RAW"] = [p for p in self.groups["COMM_RAW"] if id(p) != id(f2_1)]
        # Direct short VIN12_PROT HF decoupling straps: source -> bulk(C3/C12) -> HF(C4/C13) -> IC(U2/U4.3).
        # Keep BOTH C3.1 and C12.1 in self.groups["VIN12_PROT"] so the router connects both bucks!
        vin_leaf = set()
        for uref, hf, bulk in (("U2", "C4", "C3"), ("U4", "C13", "C12")):
            up, hp, bp = by_rp[uref, "3"], by_rp[hf, "1"], by_rp[bulk, "1"]
            self.track("VIN12_PROT", up.center, hp.center, 0, 0.6)
            self.track("VIN12_PROT", hp.center, bp.center, 0, 0.8)
            vin_leaf.update((id(up), id(hp)))
        self.strapped_pads.update(vin_leaf)
        self.groups["VIN12_PROT"] = [p for p in self.groups["VIN12_PROT"] if id(p) not in vin_leaf]

    def prepare(self):
        self.bus_pairs()
        self.switch_nodes()
        self.raw_power_straps()
        for p in self.pads:
            if not p.net or p.net in ("E_SW","C_SW") or id(p) in self.strapped_pads or len(self.groups[p.net]) < 2:
                continue
            on_plane = p.net == "GND" or any(n == p.net and x0+1 < p.center.real < x1-1
                                              for n,x0,x1 in ISLANDS)
            if p.through and on_plane:
                self.terminal_planes[p.net].add(id(p))
            elif not p.through and on_plane:
                self.escape(p, True)
                if p.terminal >= 0:
                    self.terminal_planes[p.net].add(id(p))
            else:
                self.escape(p, False)
        # All through pads, including those on their designated plane, can
        # anchor branches serving loads outside the split polygon.
        for p in self.pads:
            if p.through and p.net != "GND" and id(p) in self.terminal_planes[p.net]:
                self.escape(p, False)

    def masks(self, net):
        size = trace_width(net)
        track = bytearray(2*PLANE)
        via = bytearray(PLANE)
        frame = [Obstacle("",(0,1),0,0,WIDTH,0), Obstacle("",(0,1),0,HEIGHT,WIDTH,HEIGHT),
                 Obstacle("",(0,1),0,0,0,HEIGHT), Obstacle("",(0,1),WIDTH,0,WIDTH,HEIGHT)]
        for o in self.objects + frame:
            if o.net != net:
                margin = .55 if not o.net and o in frame else .201
                o.paint(track, size/2+margin)
                o.paint(via, .30+margin, (0,))
            elif o.hole:
                o.paint(via, .35, (0,))
        sensitive = re.match(r"IMU_|MCU_(?:TX|RX|DE)|(?:DI|DE|RO)\d|CAN|RS485",net)
        if sensitive:
            for _, _, edge in ISLANDS[:-1]:
                Obstacle("",(0,),edge-.5,0,edge+1,HEIGHT).paint(track,0)
        return track, via

    @staticmethod
    def search(starts, tree, target, mask, via_mask, max_cost=None, diagonal=False):
        tx, ty = target % NX, (target % PLANE)//NX
        # A fanout can be enclosed by routes on both faces. Recognise small
        # disconnected pockets from either end before searching the whole PCB.
        def enclosed(seeds, goals):
            if len(seeds) > 100:
                return False
            seen = {i for i in seeds if not mask[i]}
            pending = list(seen)
            while pending and len(seen) < 100:
                i = pending.pop()
                if i in goals:
                    return False
                neighbours = [i+1,i-1,i+NX,i-NX]
                if not via_mask[i % PLANE]:
                    neighbours.append((i+PLANE) % (PLANE*2))
                for j in neighbours:
                    if not mask[j] and j not in seen:
                        seen.add(j)
                        pending.append(j)
            return not pending
        if enclosed(starts,tree) or enclosed(tree,set(starts)):
            return []
        queue = []
        cost, prev = {}, {}
        closed = set()
        for start in starts:
            if mask[start]:
                continue
            cost[start] = 0
            prev[start] = None
            heapq.heappush(queue,(0,0,start))
        # Congested branches get another route order during rip-up. Bound
        # speculative expansions so one enclosed goal does not monopolise a pass.
        while queue and len(cost) <= 100000:
            _, neg_cost, i = heapq.heappop(queue)
            g = -neg_cost
            if g != cost[i] or i in closed:
                continue
            closed.add(i)
            if i in tree:
                path = []
                while i is not None:
                    path.append(i)
                    i = prev[i]
                return path
            top = i < PLANE
            horiz, vert = (10,13) if top else (13,10)
            moves = [(i+1,horiz),(i-1,horiz),(i+NX,vert),(i-NX,vert)]
            if diagonal:
                for dx,dy in ((1,NX),(1,-NX),(-1,NX),(-1,-NX)):
                    if not mask[i+dx] and not mask[i+dy]:
                        moves.append((i+dx+dy,14))
            if not via_mask[i % PLANE]:
                moves.append((i+PLANE if top else i-PLANE, 88))
            for j, weight in moves:
                ng = g + weight
                if (mask[j] or j in closed or ng >= cost.get(j, 1<<30)
                        or (max_cost is not None and ng > max_cost)):
                    continue
                cost[j], prev[j] = ng, i
                dx,dy = abs(j % NX-tx),abs((j % PLANE)//NX-ty)
                h = 10*max(dx,dy)+4*min(dx,dy) if diagonal else 16*(dx+dy)
                heapq.heappush(queue,(ng+h,-ng,j))
        return []

    def emit_path(self, net, path):
        begin = path[0]
        old = begin
        direction = None
        for i in path[1:]:
            step = i-old
            if step != direction:
                self.track(net,location(begin),location(old),old//PLANE)
                begin = old
            if abs(step) == PLANE:
                self.via(net,location(i))
                begin = i
            direction, old = step,i
        self.track(net,location(begin),location(old),old//PLANE)

    def route(self, net):
        pads = [p for p in self.groups[net] if p.terminal >= 0]
        if len(pads) < 2:
            return
        on_plane = self.terminal_planes[net]
        roots = [p for p in pads if id(p) in on_plane or id(p) in self.bus_roots[net]] or [pads[0]]
        pending = [p for p in pads if p not in roots]
        if not pending:
            return
        mask, via_mask = self.masks(net)
        tree = set()
        # A single through pad is already connected between both sides.
        used = set()
        origins = {}

        def add(p):
            for layer in range(2 if p.through or id(p) in on_plane else 1):
                i = p.terminal + layer*PLANE
                tree.add(i)
                if p.through:
                    origins[i] = p

        def launch(i):
            if i in origins and i not in used:
                p = origins[i]
                self.track(net,p.center,location(i),i//PLANE)
                used.add(i)

        for p in roots:
            add(p)
        while pending:
            # Select a short Prim branch. Sorted grid indices break ties.
            def nearest(p):
                x,y = p.terminal % NX, p.terminal//NX
                return min((abs(i%NX-x)+abs((i%PLANE)//NX-y),i) for i in tree)
            _, target, ix = min((*nearest(p),i) for i,p in enumerate(pending))
            p = pending.pop(ix)
            starts = [p.terminal] + ([p.terminal+PLANE] if p.through else [])
            if net in ("FAST_OK","OE_DE_n"):
                front_tree = {i for i in tree if i < PLANE}
                path = self.search(starts,front_tree,target,mask,bytearray([1])*PLANE,
                                   max_cost=round(30/STEP)*13,diagonal=True)
            else:
                path = self.search(starts,tree,target,mask,via_mask)
                if not path:
                    path = self.search(sorted(tree),set(starts),starts[0],mask,via_mask)[::-1]
            if not path:
                self.errors.append(f"{p.ref}.{p.number}: no route for {net}")
                continue
            launch(path[0])
            self.emit_path(net,path)
            add(p)
            launch(path[-1])
            tree.update(path)

    def run(self):
        self.prepare()
        nets = sorted(self.groups, key=lambda n: (
            0 if n in ("FAST_OK","OE_DE_n") else 1 if n.endswith("_SW") else
            2 if n in POWER else 3 if n.startswith(("CAN","RS485")) else 4,
            len(self.groups[n]), n))
        priority = ["VIN12_OV","VIN12_UV","DELAY_OK","VREF_2V5","RO4","DI4","MCU_TX3","EXT_INTLK_RET"]
        for net in ("OE_DE_n","FAST_OK"):
            self.route(net)
        nets = priority + [n for n in nets if n not in priority and n not in ("FAST_OK","OE_DE_n")]
        base = len(self.tracks), len(self.vias), len(self.objects), len(self.errors)
        best = None
        pressure = collections.Counter()
        for attempt in range(12):
            failed = []
            for net in nets:
                if net != "GND":
                    count = len(self.errors)
                    self.route(net)
                    if count != len(self.errors):
                        failed.append(net)
            if not failed:
                return
            print(f"Routing pass {attempt+1}: retry {', '.join(failed)}",flush=True)
            if best is None or len(self.errors) < len(best[2]):
                best = self.tracks[:], self.vias[:], self.errors[:], self.objects[:]
            # Rip up only the generated grid routes. Preserve fixed pairs,
            # plane taps and fanouts, then let trapped nets go first.
            del self.tracks[base[0]:], self.vias[base[1]:], self.objects[base[2]:], self.errors[base[3]:]
            pressure.update(failed)
            nets = sorted(failed + [n for n in nets if n not in failed],key=lambda n:-pressure[n])
        self.tracks, self.vias, self.errors, self.objects = best

    def stitch_returns(self):
        # Tie both outer GND fills to the internal reference beside transitions.
        # Use a fresh physical-copper mask, including same-net lands/holes.
        mask = bytearray(PLANE)
        for o in self.objects:
            o.paint(mask,.30+.205,(0,))
        grounds = [p for n,p,_ in self.vias if n == "GND"]
        transitions = [p for n,p,_ in self.vias if n != "GND"]
        offsets = sorted((complex(x,y)*STEP for x in range(-16,17) for y in range(-16,17)
                          if .95 <= abs(complex(x,y)*STEP) <= 4.0),
                         key=lambda d:(abs(d),d.real,d.imag))
        for p in transitions:
            if any(abs(p-g) <= 2.5 for g in grounds):
                continue
            for delta in offsets:
                q = location(index(p+delta))
                if min(q.real,q.imag,WIDTH-q.real,HEIGHT-q.imag) < 2.0 or mask[index(q)]:
                    continue
                self.via("GND",q)
                self.objects[-1].paint(mask,.505,(0,))
                grounds.append(q)
                break


def stackup():
    copper = {"F.Cu":.035, "In1.Cu":.0175, "In2.Cu":.0175, "B.Cu":.035}
    rows = []
    for name, kind, thickness in [
            ("F.SilkS","Top Silk Screen",0), ("F.Paste","Top Solder Paste",0),
            ("F.Mask","Top Solder Mask",.01), ("F.Cu","copper",copper["F.Cu"]),
            ("dielectric 1","prepreg",.18), ("In1.Cu","copper",copper["In1.Cu"]),
            ("dielectric 2","core",1.115), ("In2.Cu","copper",copper["In2.Cu"]),
            ("dielectric 3","prepreg",.18), ("B.Cu","copper",copper["B.Cu"]),
            ("B.Mask","Bottom Solder Mask",.01), ("B.Paste","Bottom Solder Paste",0),
            ("B.SilkS","Bottom Silk Screen",0)]:
        material = ' (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02)' if name.startswith("dielectric") else ""
        thick = f" (thickness {num(thickness)})" if thickness else ""
        rows.append(f'(layer "{name}" (type "{kind}"){thick}{material})')
    return "(setup (stackup " + "\n".join(rows) + ") (pad_to_mask_clearance 0))"


def outline():
    r = 3
    w, h = WIDTH, HEIGHT
    stroke = '(stroke (width 0.05) (type solid)) (layer "Edge.Cuts")'
    for i, (a, b, c) in enumerate([
            (r, w-r, None), (w-r, w+r*1j, w-r+r*1j),
            (w+r*1j, w+(h-r)*1j, None), (w+(h-r)*1j,w-r+h*1j,w-r+(h-r)*1j),
            (w-r+h*1j, r+h*1j, None), (r+h*1j,(h-r)*1j,r+(h-r)*1j),
            ((h-r)*1j, r*1j, None), (r*1j,r,r+r*1j)]):
        mid = "" if c is None else f"(mid {coords(c+(a+b-2*c)/math.sqrt(2))})"
        kind = "gr_line" if c is None else "gr_arc"
        yield f'({kind} (start {coords(a)}) {mid} (end {coords(b)}) {stroke} (uuid "{uid(f"edge/{i}")}"))'


def legend(text, x, y, size=1, bold=False, layer="F.SilkS", key=None):
    weight = " (bold yes)" if bold else ""
    mirror = " (justify mirror)" if layer == "B.SilkS" else ""
    tag = key or (layer + "/" + text)
    return (f'(gr_text {quote(text)} (at {x} {y}) (layer "{layer}") (uuid "{uid("silk/"+tag)}") '
            f'(effects (font (size {size} {size}) (thickness {num(size*.16)}){weight}){mirror}))')


def zone(net,layer,x0,x1,y0=.4):
    y1 = HEIGHT-.4
    # Follow the inset circular corners so the actual ground pullback is
    # 0.40 mm at the corners as well as along the straight sides.
    pts = []
    for left, north, first in [(True,True,180),(False,True,270),
                               (False,False,0),(True,False,90)]:
        x,y = x0 if left else x1,y0 if north else y1
        if ((left and x0 == .4) or (not left and x1 == WIDTH-.4)) and (not north or y0 == .4):
            cx,cy = 3 if left else WIDTH-3, 3 if north else HEIGHT-3
            for i in range(10):
                a = math.radians(first+i*10)
                pts.append(complex(cx+2.6*math.cos(a),cy+2.6*math.sin(a)))
        else:
            pts.append(complex(x,y))
    polygon = " ".join(f"(xy {coords(p)})" for p in pts)
    return (f'(zone (net {quote(net)}) (layer "{layer}") (uuid "{uid("zone/"+layer+"/"+net)}") '
            f'(hatch edge 0.5) (connect_pads yes (clearance 0.25)) (min_thickness 0.20) '
            f'(fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3)) (polygon (pts {polygon})))')


def washer_keepout(ref,center):
    radius = 3.5
    pts = [center + radius*complex(math.cos(math.tau*i/48),math.sin(math.tau*i/48))
           for i in range(48)]
    polygon = " ".join(f"(xy {coords(p)})" for p in pts)
    return (f'(zone (net "") (layers "F.Cu" "In1.Cu" "In2.Cu" "B.Cu") '
            f'(uuid "{uid("washer/"+ref)}") (name "{ref} washer") (hatch edge 0.5) '
            '(connect_pads (clearance 0)) (min_thickness 0.2) '
            '(keepout (tracks not_allowed) (vias not_allowed) (pads allowed) '
            f'(copperpour not_allowed) (footprints allowed)) (polygon (pts {polygon})))')


def main():
    data = json.loads((KICAD/"netlist.json").read_text(encoding="utf-8"))
    pos = placement()
    parts = list(data["components"])
    parts.append(dict(ref="PC1",value="0402 practice",footprint="CarrierNext:PracticeCoupon_0402_HandSolder",
                      uuid=uid("PC1"), board_only=True))
    if {p["ref"] for p in parts} != set(pos):
        raise ValueError(f"placement/transfer mismatch: {set(pos) ^ {p['ref'] for p in parts}}")
    layers = [(0,"F.Cu","signal"), (4,"In1.Cu","power"), (6,"In2.Cu","power"), (2,"B.Cu","signal"),
              (9,"F.Adhes","user"),(11,"B.Adhes","user"),(13,"F.Paste","user"),(15,"B.Paste","user"),
              (5,"F.SilkS","user"),(7,"B.SilkS","user"),(1,"F.Mask","user"),(3,"B.Mask","user"),
              (25,"Edge.Cuts","user"),(27,"Margin","user"),(31,"F.CrtYd","user"),(29,"B.CrtYd","user"),
              (35,"F.Fab","user"),(33,"B.Fab","user")]
    out = ['(kicad_pcb (version 20260206) (generator "build_pcb") (generator_version "1.0")',
           '(general (thickness 1.6)) (paper "A3")',
           '(title_block (title "HyperNova Nucleo Carrier Next") (rev "R7") '
           '(comment 1 "SPDX-License-Identifier: CERN-OHL-S-2.0"))',
           "(layers " + " ".join(f'({i} "{s}" {k})' for i,s,k in layers) + ")", stackup()]
    pads, footprints = [], []
    for part in parts:
        fp = library(part["footprint"])
        pads.extend(transfer(part,fp,pos[part["ref"]]))
        footprints.append(fp)
        out.append(sexpr(fp))
    verify_morpho(pads, footprints)
    out.extend(outline())
    for txt,x,y in [("12V IN",16,137),("RUN",28,137),("DOCK",42,137),
                    ("ESTOP AUX",55,137),("PIEZO",124,147),("SYNC (OC PU)",7,121),
                    ("FA249 20.32mm (1:TX)",145,146),
                    ("RUN OPEN -> OE_DE_n=H, DE=L",87,149),
                    ("BMI088",99,32),("INA228",94,10)]:
        out.append(legend(txt,x,y,.9))
    for i in range(4):
        out.append(legend(f"ToF {i+1}",21+18*i,10.5))
        out.append(legend(f"LEG {i+1}",173,BOB_Y+12+BOB_PITCH*i))
        by = BOB_Y + BOB_PITCH*i
        bx0, by0, bx1, by1 = BOB_X-2.54, by-8.89, BOB_X+20.32, by+19.05
        for bi, (cx, cy, dx, dy) in enumerate([
                (bx0, by0, 3.5, 3.5), (bx1, by0, -3.5, 3.5),
                (bx0, by1, 3.5, -3.5), (bx1, by1, -3.5, -3.5)]):
            out.append(f'(gr_line (start {cx:.2f} {cy:.2f}) (end {cx+dx:.2f} {cy:.2f}) '
                       f'(stroke (width 0.14) (type solid)) (layer "F.SilkS") '
                       f'(uuid "{uid(f"silk/bob_cx_{i}_{bi}")}"))')
            out.append(f'(gr_line (start {cx:.2f} {cy:.2f}) (end {cx:.2f} {cy+dy:.2f}) '
                       f'(stroke (width 0.14) (type solid)) (layer "F.SilkS") '
                       f'(uuid "{uid(f"silk/bob_cy_{i}_{bi}")}"))')
    fa = pos["J13"][0]
    for name, y in (("top", -1.19), ("bot", 8.81)):
        out.append(f'(gr_line (start {coords(fa+2+y*1j)}) (end {coords(fa+18.32+y*1j)}) '
                   f'(stroke (width 0.15) (type solid)) (layer "F.SilkS") '
                   f'(uuid "{uid("silk/fa249_"+name)}"))')
    out.append(f'(gr_rect (start {coords(fa-1.34-1.19j)}) (end {coords(fa+21.66+8.81j)}) '
               f'(stroke (width 0.10) (type solid)) (fill none) (layer "F.Fab") '
               f'(uuid "{uid("fab/fa249_box")}"))')
    x0,y0,x1,y1 = nucleo_bounds(pos["J11"][0])
    for ci, (cx, cy, dx, dy) in enumerate([
            (x0,y0,4,4), (x1,y0,-4,4), (x0,y1,4,-4), (x1,y1,-4,-4)]):
        out.append(f'(gr_line (start {cx} {cy}) (end {cx+dx} {cy}) (stroke (width 0.15) (type solid)) '
                   f'(layer "F.SilkS") (uuid "{uid(f"silk/nuc_cx_{ci}")}"))')
        out.append(f'(gr_line (start {cx} {cy}) (end {cx} {cy+dy}) (stroke (width 0.15) (type solid)) '
                   f'(layer "F.SilkS") (uuid "{uid(f"silk/nuc_cy_{ci}")}"))')
    # Bottom solder-side helper legends (mirrored for reading from bottom).
    out.append(legend("HyperNova EE", 38, 47, 5.0, True, "B.SilkS", "b_title"))
    out.append(f'(gr_line (start 14 53) (end 62 53) (stroke (width 0.25) (type solid)) '
               f'(layer "B.SilkS") (uuid "{uid("silk/back_logo_line")}"))')
    out.append(legend("STM32 Nucleo Carrier Board", 38, 56, 1.35, layer="B.SilkS"))
    out.append(legend("J1 12V IN (1:+12V)", 17, 138, .9, False, "B.SilkS", "b_j1"))
    out.append(legend("CN7.1", pos["J11"][0].real, 83, .9, False, "B.SilkS", "b_cn7"))
    out.append(legend("CN10.1", pos["J12"][0].real, 22, .9, False, "B.SilkS", "b_cn10"))
    out.append(legend("FA249 20.32mm", 144, 142, .9, False, "B.SilkS", "b_fa249"))
    for i, net in enumerate("GND VIN12_PROT E5V COMM_3V3 MCU_3V3 FAST_OK OE_DE_n DE1".split()):
        out.append(legend(net,63+i*6,146 if i%2 else 144.5,.85))
    out.append(legend("HyperNova EE | STM32 Nucleo Carrier Board", 118, 2, 1.0, True))
    out.append(legend("HyperNova EE", 100, 43.2, 2.6, True))
    out.append(f'(gr_line (start 87.5 45.6) (end 112.5 45.6) (stroke (width 0.20) (type solid)) '
               f'(layer "F.SilkS") (uuid "{uid("silk/front_logo_line")}"))')
    out.append(legend("STM32 Nucleo Carrier Board", 100, 47.4, .85))
    out.append(legend("<- USB", 11, 53))
    out.append(legend("B1 / RESET", 42, 53))
    out.append(f'(gr_rect (start 34 49) (end 50 57) (stroke (width 0.2) (type solid)) '
               f'(fill none) (layer "F.SilkS") (uuid "{uid("silk/buttons")}"))')
    for ref in ("J11", "J12"):
        pin1 = pos[ref][0]
        dot = pin1 + 2.2j
        out.append(f'(gr_circle (center {coords(dot)}) (end {coords(dot+.35)}) '
                   f'(stroke (width 0.15) (type solid)) (fill solid) (layer "F.SilkS") '
                   f'(uuid "{uid("pin1/"+ref)}"))')
    router = Router(pads)
    router.run()
    oe_length = sum(abs(a-b) for net, a, b, _, _ in router.tracks if net == "OE_DE_n")
    if oe_length > 35:
        router.errors.append(f"OE_DE_n total length (incl. TP7 probe stub) {oe_length:.3f} mm exceeds 35 mm")
    print(f"OE_DE_n total length (incl. TP7 stub): {oe_length:.3f} mm")
    if router.errors:
        for message in router.errors:
            print(message, file=sys.stderr)
        return 1
    router.stitch_returns()
    for i,(net,a,b,layer,width) in enumerate(router.tracks):
        side = ("F.Cu","B.Cu")[layer]
        out.append(f'(segment (start {coords(a)}) (end {coords(b)}) (width {num(width)}) '
                   f'(layer "{side}") (net {quote(net)}) (uuid "{uid(f"track/{i}")}"))')
    for i,(net,p,size) in enumerate(router.vias):
        out.append(f'(via (at {coords(p)}) (size {size}) (drill 0.3) (layers "F.Cu" "B.Cu") '
                   f'(net {quote(net)}) (uuid "{uid(f"via/{i}")}"))')
    for layer in ("F.Cu","In2.Cu","B.Cu"):
        out.append(zone("GND",layer,.4,WIDTH-.4))
    out.extend(zone(net,"In1.Cu",x0,x1) for net,x0,x1 in ISLANDS)
    out.extend(washer_keepout(ref,pos[ref][0]) for ref in ("H1","H2","H3","H4"))
    out.append(")")
    with BOARD.open("w",encoding="utf-8",newline="\n") as output:
        output.write("\n".join(out)+"\n")
    print(f"{len(pads)} physical pads including mechanical/coupon; "
          f"{len(router.tracks)} segments, {len(router.vias)} vias")
    return 0


if __name__ == "__main__":
    sys.exit(main())
