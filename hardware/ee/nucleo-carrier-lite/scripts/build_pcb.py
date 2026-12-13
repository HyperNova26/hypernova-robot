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
from check_a02_clearance import (graphic_geometry, polygon, DEFAULT_LAYERS, TOKEN, box, children, field, parse_sexpr,
                                 read_component, union_distance)


KICAD = Path(__file__).resolve().parents[1] / "kicad"
BOARD = KICAD / "nucleo-carrier-lite.kicad_pcb"
LIBRARY = Path(os.environ.get("KICAD10_FOOTPRINT_DIR",
               r"C:\Program Files\KiCad\10.0\share\kicad\footprints"))
WIDTH, HEIGHT = 127, 105
WASHER_RADIUS = 4.0
STEP = .25
NX, NY = int(WIDTH / STEP) + 1, int(HEIGHT / STEP) + 1
PLANE = NX * NY
POWER = set("VIN12_RAW VIN12_FUSED VIN12_PROT E5V_RAW E5V COMM_RAW COMM_3V3 MCU_3V3".split())
EDGE_CU = .60  # poured zones
ROUTE_EDGE = 3.0  # track and via copper
ZONE_CORNER_R = 2.40
MIN_DRILL_CENTER_TO_SMD = .35
# In2 is the uninterrupted reference. The In1 MCU peninsula includes the
# whole SPI corridor. Widen the F3 feed around the Morpho row and take a
# separate B.Cu bridge to the south-east sensor supply.
L, R, T, B = EDGE_CU, WIDTH-EDGE_CU, EDGE_CU, HEIGHT-EDGE_CU
ISLANDS = {
    "E5V": [(L,68),(41.5,68),(41.5,B),(L,B)],
    "MCU_3V3": [(L,T),(85,T),(85,46),(57,46),(57,78),(53,78),(53,81),(42,81),(42,67.5),(L,67.5)],
    "COMM_3V3": [(85.5,T),(R,T),(R,81.5),(60.5,81.5),(60.5,91.75),
                 (58.25,91.75),(58.25,B),(42,B),(42,81.5),(53.5,81.5),
                 (53.5,78.5),(57.5,78.5),(57.5,46.5),(85.5,46.5)],
    "MCU_EAST": [(61,82),(R,82),(R,B),(58.75,B),(58.75,92.25),(61,92.25)],
}
BACK_LOGO = (5, 26, 31, 33.5)
FRONT_LOGO = BACK_LOGO

NAMESPACE = uuid.UUID("9642d13a-c019-5497-a461-2ac607a4310b")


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

    # H2 is inboard to clear the first plug and latch.
    for i, (x, y) in enumerate(((5, 5), (108.75, 4.5), (123, 100.9), (5, 100)), 1):
        put(f"H{i}", x, y)
    put("J11", 34, 76.75, 90)
    put("J12", 34, 76.75-60.96, 90)
    row("J17 J18", 12.5, 5.5, 14)
    row("J19 J20", 76.25, 5.25, 13.25)
    put("J16", 46, 5.75, 90)
    put("C10", 41, 5.75, 180)
    put("R69", 46.7, 21.25, -90)
    put("R70", 51.78, 19.35, -90)
    put("R71", 50.15, 9.75, 180)
    for i in range(4):
        y = 11.25 + i*20
        put(f"J{i+7}", 120.5, y+1.25, 90)
        put(f"R{i+35}", 115.75, y, 90)
        put(f"D{i+17}", 111.5, y, 180)
        put(f"U{i+4}", 101.5, y)
        put(f"C{i+11}", 103, y-4.15, 180)
        put(f"R{i+64}", 94.75, y, 180)
        put(f"R{i+21}", 90.25, y, 0)
        put(f"R{i+25}", 90.25, y+4.25, 0)
        put(f"D{i+13}", 101.5, y+5.25, 180)
        put(f"R{i+5}", 107, y+5.25)
        # R9 flanks the inboard mounting hole, directly above R35.
        put(f"R{i+9}", 107 if i else 115.75, y-5.25)
    put("J13", 88.5, 85.8)
    put("J14", 108.82, 93.42, 180)
    put("J15", 118.5, 87.6, -90)
    put("R39", 113.25, 88.6, -90)
    put("C8", 85.5, 89.93, 90)
    put("C9", 112.5, 93.75)
    put("PS1", 17.5, 88, 90)
    put("PS2", 41.5, 88.5, 90)
    put("J1", 14.75, 98.75, 180)
    put("J2", 51, 98.5)
    put("J22", 5.75, 86.5, -90)
    put("J23", 111, 99)
    put("J24", 63.5, 98.5)
    put("J25", 80, 98.5)
    row("TP2 TP3 TP4", 33.5, 99, 5.5)
    put("TP1", 4.5, 94.25)
    row("TP7 TP8 TP9 TP6 TP5", 87, 99.25, 3.9)
    put("TP10", 10.5, 93.25)
    put("TP11", 112.5, 17)
    put("U1", 63, 59)
    put("U2", 78, 59)
    put("U3", 56, 36)
    put("Q1", 78, 29)
    put("Q2", 60, 50.25)
    put("Q3", 65, 50.25)
    put("R72", 60, 47.25)
    put("R73", 65, 47.25)
    put("R74", 55, 49.25)
    row("D4 D5 D6", 88, 79.75, 8)
    row("R44 R45 R46", 66, 69.5, 6)
    put("F1", 20.75, 98)
    put("D1", 27.5, 99.9)
    put("D_REV1", 27.25, 95.75, 180)
    put("C_IN1", 10.9, 86, 90)
    put("C_IN2", 10.9, 90.1, -90)
    put("C_IN3", 35, 87.5, 90)
    put("C_RAW5", 30, 88)
    put("F2", 30, 85.5)
    put("C_E5V1", 30, 82.75, 180)
    put("C_E5V2", 30, 80.25, 180)
    put("D2", 28.25, 76.5, 180)
    put("C_RAW3", 53.75, 88.5)
    put("F3", 54, 92)
    put("C_COM1", 53.75, 85.9, 180)
    put("C_COM2", 53.75, 83.5, 180)
    put("D3", 55.75, 80.5, 180)
    put("D7", 57.65, 94.4)
    put("D8", 7, 62)
    put("C1", 66, 53.25)
    put("C2", 82.5, 50.5)
    put("C3", 59, 29.5)
    put("R1", 46, 95.5)
    put("R2", 59, 89.75, 90)
    put("R68", 61.25, 89.75, 90)
    put("R3", 54, 56)
    put("R4", 69.75, 52, 90)
    put("R34", 51, 70)
    row("R13 R14 R15 R16", 33, 48, 6)
    row("R17 R18 R19 R20", 33, 52, 6)
    put("R42", 6, 57)
    put("R43", 7, 54)
    put("R47", 73.5, 29)
    put("R48", 81.5, 33)
    put("R49", 76.5, 33)
    put("R50", 70, 33)
    row("R51 R52 R53 R54", 33, 42, 5)
    put("R55", 61.9, 93)
    for i,x in enumerate((64.75, 70, 75.25, 80.5)):
        put(f"R{56+i*2}", x, 93, 90)
        put(f"D{9+i}", x-.75, 86, 180)
        put(f"R{57+i*2}", x-.65, 89.75)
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


def build_jst_library(parts):
    """Keep the schematic IDs and KiCad library checks for the SMW250 holes."""
    # A project nickname shadows the whole global library, including PH and GH.
    folder = KICAD / "Connector_JST.pretty"
    folder.mkdir(exist_ok=True)
    jst = {p["ref"]: p["footprint"].split(":")[1] for p in parts
           if p["footprint"].startswith("Connector_JST:")}
    xh = {ref for ref, name in jst.items() if name.startswith("JST_XH_")}
    if xh != {"J1", "J2", "J7", "J8", "J9", "J10", "J15", "J24"}:
        raise ValueError(f"Unexpected SMW250 population: {sorted(xh)}")
    for name in sorted(set(jst.values())):
        source = LIBRARY / folder.name / (name + ".kicad_mod")
        fp = library_tree(source.read_text(encoding="utf-8"))
        if name.startswith("JST_XH_"):
            for pad in children(fp, "pad"):
                if pad[2] != "thru_hole" or field(pad, "size")[0] != "1.7":
                    raise ValueError(f"{name}: expected 1.70 mm wide plated XH pad")
                next(children(pad, "drill"))[1] = "1.05"
        body = "\n  ".join(map(sexpr, fp[2:]))
        (folder / source.name).write_text(
            f"(footprint {sexpr(fp[1])}\n  {body}\n)\n", encoding="utf-8", newline="\n")


def library(ident):
    lib, name = ident.split(":")
    root = KICAD if lib in ("CarrierNext", "CarrierLite", "Connector_JST") else LIBRARY
    folder = root / (lib + ".pretty")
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
    if ref == "F1":
        for model in children(fp,"model"):
            # KiCad ships no generic 1812 fuse solid. Use a scaled 1210 envelope.
            model[1]=Quoted("${KICAD10_3DMODEL_DIR}/Fuse.3dshapes/Fuse_1210_3225Metric.step")
            next(children(field(model,"scale"),"xyz"))[1:] = [4.5/3.2,3.2/2.5,1]
    if part.get("path"):
        fp.extend([["path", Quoted(part["path"])], ["sheetname", Quoted("")],
                   ["sheetfile", Quoted(BOARD.with_suffix(".kicad_sch").name)]])
    props = {**part.get("fields", {}), "Reference": ref, "Value": part["value"]}
    for prop in children(fp, "property"):
        if prop[1] in props:
            prop[2] = Quoted(props.pop(prop[1]))
        if prop[1] == "Reference":
            prop.append(["hide", "yes"])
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
        if net == "GND" and item[2] == "thru_hole":
            # The barrel already joins the solid inner ground plane.
            item.append(["zone_connect", 2])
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

    nuc = nucleo_bounds(origin)
    for fp in footprints:
        comp = read_component(fp, DEFAULT_LAYERS.split(","), True, False, False)
        if (comp.ref.startswith(("J", "PS", "H", "TP")) and comp.ref not in ("J11","J12")
                and any(intersects(nuc, sh.bounds) for sh in comp.shapes["F.Cu"])):
            raise ValueError(f"{comp.ref} encroaches on the installed Nucleo")

def intersects(a,b,margin=0):
    return a[0] < b[2]+margin and b[0] < a[2]+margin and a[1] < b[3]+margin and b[1] < a[3]+margin

def rectangle(ref,pos):
    """Installed module, including the two optional regulator families' union."""
    x,y = pos[ref][0].real,pos[ref][0].imag
    if ref == "J11":
        return nucleo_bounds(pos[ref][0])
    if ref == "J13":
        return x-1.34,y-1.19,x+21.66,y+8.81
    if ref == "J16":
        # Upright BMI088V1.0, centered on the 20.32 mm span of the socket.
        cx = x + 4*2.54
        return cx-13,y-2.5,cx+15,y+2.5
    if ref.startswith("PS"):
        return x-4.96,y-7.50,x+10.04,y+5.75
    raise ValueError(ref)

def module_checks(pos):
    bounds={ref:rectangle(ref,pos) for ref in ("J11","J13","J16","PS1","PS2")}
    for k,b in bounds.items():
        if min(b[0],b[1],WIDTH-b[2],HEIGHT-b[3]) < 0 or (k != "J11" and intersects(b,FRONT_LOGO)):
            raise ValueError(f"Module bounds or legend collision: {k}")
        for k2,b2 in bounds.items():
            if k < k2 and intersects(b,b2,.1):
                raise ValueError(f"{k} and {k2} overlap")
    return bounds


def trace_width(net):
    if net == "MCU_3V3":
        return .6
    if net in POWER:
        return 1.6 if net.startswith("VIN12_") else 1.2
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

    def paint(self, mask, margin, layers=None, value=1):
        # Rectangular, conservative dilation of copper bounds. Grid-aligned
        # track centre lines and pad-end escapes are reserved before routing.
        x0 = max(0, math.ceil((self.left-margin)/STEP))
        x1 = min(NX-1, math.floor((self.right+margin)/STEP))
        y0 = max(0, math.ceil((self.top-margin)/STEP))
        y1 = min(NY-1, math.floor((self.bottom+margin)/STEP))
        if x1 < x0:
            return
        fill = bytes((value,)) * (x1-x0+1)
        for layer in self.layers if layers is None else layers:
            start = layer*PLANE + y0*NX + x0
            for row in range(y0, y1+1):
                mask[start:start+len(fill)] = fill
                start += NX


class Router:
    def __init__(self, pads, ink=()):
        # This immutable bitmap is also the starting point for every negotiated
        # reroute. Even same-net copper cannot waive paste or ink exclusions.
        self.no_drill = bytearray(PLANE)
        self.fixed = set()
        self.by_pin = {(p.ref,p.number):p for p in pads}
        for left,top,right,bottom in ink:
            Obstacle("",(0,),left,top,right,bottom).paint(self.no_drill,.20)
        self.pads = pads
        self.objects = []
        self.tracks = []
        self.vias = []
        self.errors = []
        self.soft = None
        self.groups = collections.defaultdict(list)
        for p in pads:
            self.objects.append(Obstacle.copper(p.net, (0,1) if p.through else (0,),
                                                p.center-p.size/2, p.center+p.size/2, 0, p.through))
            if not p.through:
                self.objects[-1].paint(self.no_drill, MIN_DRILL_CENTER_TO_SMD)
            if p.net:
                self.groups[p.net].append(p)
            if re.fullmatch(r"H[1-4]",p.ref):
                self.objects.append(Obstacle.copper("",(0,1),p.center,p.center,WASHER_RADIUS,True))
        self.objects.append(Obstacle("", (1,), *BACK_LOGO, True))
        self.terminal_planes = collections.defaultdict(set)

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
        if self.no_drill[index(p)] or abs(location(index(p))-p) > 1e-7:
            raise ValueError(f"Via exclusion: {net} {p}")
        size = .6 if net in POWER or net == "GND" else .55
        self.vias.append((net, p, size))
        self.objects.append(Obstacle.copper(net, (0,1), p, p, size/2, True))

    def escape(self, p, needs_via, reserve_space=True):
        # Prefer a direct orthogonal launch for tight-pitch gull-wing pins.
        # Endpoints sit on the search grid. Through pads offer both layers.
        a = p.center
        near = [o for o in self.objects if o.left < a.real+8 and o.right > a.real-8
                and o.top < a.imag+8 and o.bottom > a.imag-8]
        regular = [o for o in near if o.net != p.net and 0 in o.layers]
        own_pads = [o for o in near if o.net == p.net and len(o.layers) == 1]
        if p.through:
            if p.ref in ("J11","J12"):
                direction = 1j if int(p.number)%2 else -1j
            elif p.ref == "J16":
                direction = 1j
            else:
                direction = 0
        else:
            direction = p.outward
        extent = (p.size.real if direction.real else p.size.imag) / 2
        reserve = needs_via or (not p.through and reserve_space)
        intent = a + direction * (extent + (1.0 if reserve else .35))
        if p.net == "OE_DE_n":
            intent = a
            reserve = False
        if p.through and direction:
            intent = a + direction * (extent + 1)

        center = location(index(intent))
        choices = sorted((center+complex(dx,dy)*STEP for dx in range(-6,7) for dy in range(-6,7)),
                         key=lambda q: (abs(q-intent), abs(q-a), q.real, q.imag))
        for q in choices:
            if min(q.real, q.imag, WIDTH-q.real, HEIGHT-q.imag) < ROUTE_EDGE + max(.30, trace_width(p.net)/2):
                continue
            lead = Obstacle.copper(p.net, (0,), a, q, trace_width(p.net)/2)
            if any(lead.gap(o) < .202 for o in regular):
                continue
            if reserve:
                if self.no_drill[index(q)]:
                    continue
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

    def trunks(self):
        """Reserve power, local protection and impedance-sensitive runs first."""
        def link(net, *path, layer=0):
            last = None
            for item in path:
                if isinstance(item, str):
                    p = self.by_pin[tuple(item.split("."))]
                    if p.net != net:
                        raise ValueError(f"{item}: expected {net}, found {p.net}")
                    self.fixed.add(id(p))
                    here = p.center
                else:
                    here = complex(*item)
                if last is not None:
                    self.track(net, last, here, layer)
                last = here

        def tap(net, *points):
            for x,y in points:
                self.via(net,complex(x,y))

        # The two 12 V feeds have no series vias. Each fuse feeds its own
        # output reservoir and an array of parallel plane taps.
        link("VIN12_RAW", "J1.1", "F1.1")
        link("VIN12_FUSED", "F1.2", (23.35,98), "D1.1", "D_REV1.2")
        link("VIN12_PROT", "D_REV1.1", (29.25,92.5))
        link("VIN12_PROT", "PS1.1", (17.5,91), (19,92.5), (40,92.5), (41.5,91), "PS2.1")
        link("VIN12_PROT", "C_IN2.1", "C_IN1.1", (16.975,87.475), "PS1.1")
        link("VIN12_PROT", "C_IN3.1", (41.025,88.975), "PS2.1")
        link("VIN12_PROT", "D_REV1.1", (33.5,95.75), "TP2.1")
        link("E5V_RAW", "PS1.3", "C_RAW5.1", "F2.1")
        link("E5V", "F2.2", "C_E5V1.1", "C_E5V2.1", "D2.1")
        link("E5V", "F2.2", (33,85.5), (33,84.5))
        link("E5V", "R1.1", (41,95.5), (39,97.5), "TP3.1")
        link("RUN_SEND", "R1.2", "J2.1")
        link("EXT_INTLK_RET", "J2.3", "D7.1", "R2.1", "R68.1")
        self.fixed.remove(id(self.by_pin["R68","1"]))
        link("NRST_GATE", "R74.2", "Q2.1")
        link("NRST_INV_n", "R72.2", "Q2.3", "Q3.1")
        link("NRST_BUF", "R73.2", "Q3.3")
        self.fixed.remove(id(self.by_pin["Q3","3"]))
        tap("E5V", (33,85.5), (33,84.5), (39,97.5))
        link("COMM_RAW", "PS2.3", "C_RAW3.1", "F3.1")
        link("COMM_3V3", "F3.2", (56.75,90.75), (56.75,87.5), "C_COM1.1",
             "C_COM2.1", "D3.1")
        tap("COMM_3V3", (56.75,90.75), (56.75,89.75), (56.75,88.75))
        link("COMM_3V3", "C8.1", "J13.3")
        link("COMM_3V3", "J13.3", (86,90.88), (86,80), layer=1)
        tap("COMM_3V3", (86,80))
        link("MCU_3V3", "C9.1", "J14.1")
        link("MCU_3V3", "C10.1", "J16.1")
        link("MCU_3V3", (49,79.5), (58,79.5), (62,83.5), layer=1)
        tap("MCU_3V3", (49,79.5), (62,83.5))

        # Short source launches, then B.Cu directly over In2. The MISO
        # connection is short enough to remain entirely on the front face.
        link("IMU_SCK", "J12.11", "R69.1")
        link("IMU_SCK_J16", "R69.2", (46.75,24))
        tap("IMU_SCK_J16", (46.75,24))
        link("IMU_SCK_J16", (46.75,24), (51.25,24), (55.59,19.66),
             (55.59,8.32), (56.16,7.75), "J16.5", layer=1)
        link("IMU_MOSI", "J12.15", "R70.1")
        link("IMU_MOSI_J16", "R70.2", (51.75,21.75))
        tap("IMU_MOSI_J16", (51.75,21.75))
        link("IMU_MOSI_J16", (51.75,21.75), (53.05,20.45),
             (53.05,8.32), (53.62,7.75), "J16.4", layer=1)
        link("IMU_MISO_J16", "J16.3", "R71.1")
        link("IMU_MISO", "R71.2", (50.51,11.0225), (50.51,14.52), "J12.13")

        for i in range(4):
            net = ("DOCK_PRESENT_EXT","CHG_ACTIVE_EXT","CHG_HEALTHY_EXT","ESTOP_EXT")[i]
            pin = f"J24.{i+3}" if i < 3 else "J25.2"
            res = f"R{56+2*i}.1"
            end = self.by_pin[tuple(res.split("."))].center.real
            if i in (0, 2):
                link(net, pin, (68.5+2.5*i,96.5), (end,96.5), res)
            else:
                link(net, pin, res)

        for i in range(4):
            # Flow through the termination and TVS pads, without branch
            # stubs to the protectors. Local returns go straight into In2.
            y = self.by_pin[f"U{i+4}", "6"].center.imag - .635
            for k,letter in enumerate("AB",1):
                sign = 1 if k==1 else -1
                net = f"RS485_{letter}{i+1}"
                link(net, f"J{i+7}.{k}", f"R{i+35}.{k}", f"D{i+17}.{k}",
                     (111.9,y+sign*1.5), (106,y+sign*1.5),
                     (105.135,y+sign*.635), f"U{i+4}.{k+5}")
                branch = "R35.2" if i==0 and k==2 else (107.9125 if k==1 else 106.0875,y+sign*1.5)
                link(net, branch,
                     f"R{i+(5 if k==1 else 9)}.{3-k}")
            link("GND", f"D{i+17}.3", (109,y))
            link("GND", f"U{i+4}.5", (102,y+2))
            tap("GND", (109,y), (102,y+2))
            link("COMM_3V3", f"U{i+4}.8", f"C{i+11}.1", (104,y-5.75))
            tap("COMM_3V3", (104,y-5.75))
            # Leave one terminal available for the gated DE fanout.
            link(f"DE{i+1}", f"U{i+4}.2", f"U{i+4}.3", f"R{i+64}.1")
            self.fixed.remove(id(self.by_pin[f"U{i+4}","3"]))
        for n,net in enumerate(("CANH","CANL"),1):
            y = 89.25 + (-.3 if n==1 else .3)
            link(net, f"J14.{4-n}", (109.8,y), (112.8,y), f"R39.{n}", f"J15.{n}")

    def prepare(self):
        self.trunks()
        planes = [(name if name!="MCU_EAST" else "MCU_3V3",
                   polygon([complex(x,y) for x,y in corners])) for name,corners in ISLANDS.items()]
        for p in self.pads:
            if not p.net or len(self.groups[p.net]) < 2 or id(p) in self.fixed:
                continue
            on_plane = p.net == "GND" or any(
                n == p.net and shape.inside_core(p.center)
                and min(abs(e.nearest(p.center)-p.center) for e in shape.edges) > 1
                for n,shape in planes)
            if on_plane:
                self.terminal_planes[p.net].add(id(p))
                if not p.through:
                    self.escape(p, True)
            else:
                self.escape(p, False)
        for p in self.pads:
            if p.through and p.net != "GND" and id(p) in self.terminal_planes[p.net]:
                self.escape(p, False)

    def masks(self, net):
        size = trace_width(net)
        track = bytearray(2*PLANE)
        via = self.no_drill.copy()
        frame = [Obstacle("",(0,1),0,0,WIDTH,0), Obstacle("",(0,1),0,HEIGHT,WIDTH,HEIGHT),
                 Obstacle("",(0,1),0,0,0,HEIGHT), Obstacle("",(0,1),WIDTH,0,WIDTH,HEIGHT)]
        for o in self.objects + frame:
            if o.net != net:
                margin = ROUTE_EDGE if not o.net and o in frame else .201
                o.paint(track, size/2+margin)
                o.paint(via, .30+margin, (0,))
            elif o.hole:
                o.paint(via, .35, (0,))
        return track, via

    def search(self, starts, tree, target, mask, via_mask, max_cost=None, diagonal=False):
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
        while queue and len(cost) <= (200000 if self.soft else 115000):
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
            horiz, vert = (10,18) if top else (18,10)
            moves = [(i+1,horiz),(i-1,horiz),(i+NX,vert),(i-NX,vert)]
            if diagonal:
                for dx,dy in ((1,NX),(1,-NX),(-1,NX),(-1,-NX)):
                    if not mask[i+dx] and not mask[i+dy]:
                        moves.append((i+dx+dy,14))
            if not via_mask[i % PLANE]:
                # Two drilled transitions need 0.25 mm web in addition to the
                # 0.30 mm drill. Track two grid steps after changing layers.
                j = i
                close_via = False
                for _ in range(3):
                    parent = prev.get(j)
                    if parent is None: break
                    if abs(j-parent)==PLANE:
                        close_via=True
                        break
                    j=parent
                if not close_via:
                    moves.append((i+PLANE if top else i-PLANE, 110))
            for j, weight in moves:
                penalty = 0
                if self.soft:
                    soft_track,soft_via = self.soft
                    penalty = soft_via[j % PLANE] if abs(j-i)==PLANE else soft_track[j]
                ng = g + weight + penalty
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
        roots = [p for p in pads if id(p) in on_plane] or [pads[0]]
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
            path = self.search(starts,tree,target,mask,via_mask)
            if not path:
                path = self.search(sorted(tree),set(starts),starts[0],mask,via_mask)[::-1]
            if not path:
                path = self.search(starts,tree,target,mask,via_mask,diagonal=True)
            if not path:
                self.errors.append(f"{p.ref}.{p.number}: no route for {net}")
                continue
            launch(path[0])
            prior_vias = len(self.vias)
            self.emit_path(net,path)
            for _,center,dia in self.vias[prior_vias:]:
                Obstacle.copper(net,(0,),center,center,dia/2).paint(via_mask,.281)
            add(p)
            launch(path[-1])
            tree.update(path)

    def run(self):
        self.prepare()
        nets = sorted(self.groups, key=lambda n: (
            0 if n == "OE_DE_n" else
            2 if n in POWER else 3 if n.startswith(("CAN","RS485")) else 4,
            len(self.groups[n]), n))
        # Route the long north-south controls before filling the Morpho escapes.
        priority = ("OE_DE_n", "MCU_TX_EN", "IMU_CS_GYR", "IMU_CS_ACC")
        nets.sort(key=lambda net: priority.index(net) if net in priority else len(priority))
        if self.errors:
            return
        # Keep fixed launches, power-plane taps and local differential pairs.
        # Negotiate obstructions one net at a time so a late escape does not
        # tear up previously solved areas across the entire board.
        base = self.tracks[:], self.vias[:], self.objects[:]
        routes = {}
        queue = collections.deque(n for n in nets if n!="GND" and len(self.groups[n])>1)
        history = collections.Counter()

        def load_routes():
            self.tracks,self.vias,self.objects = (lst[:] for lst in base)
            for tr,vi,ob in routes.values():
                self.tracks.extend(tr)
                self.vias.extend(vi)
                self.objects.extend(ob)

        for iteration in range(1400):
            if not queue:
                load_routes()
                return
            net=queue.popleft()
            load_routes()
            offset = len(self.tracks),len(self.vias),len(self.objects)
            self.route(net)
            if not self.errors:
                routes[net] = self.tracks[offset[0]:],self.vias[offset[1]:],self.objects[offset[2]:]
                continue
            original_errors=self.errors[:]
            self.errors.clear()
            tr_cost=bytearray(2*PLANE)
            via_cost=bytearray(PLANE)
            for other,(_,_,obs) in sorted(routes.items(),key=lambda kv:history[kv[0]]):
                penalty=min(250,175+history[other]*10)
                for ob in obs:
                    ob.paint(tr_cost,trace_width(net)/2+.205,value=penalty)
                    ob.paint(via_cost,.30+.205,(0,),value=penalty)
            fixed = base[2][:]
            if net not in POWER:
                for name,(_,_,obs) in routes.items():
                    if name in POWER:
                        fixed.extend(obs)
            self.tracks,self.vias,self.objects = [],[],fixed[:]
            self.soft=(tr_cost,via_cost)
            self.route(net)
            self.soft=None
            if self.errors:
                print("Static escape failed:",original_errors,self.errors,flush=True)
                load_routes()
                return
            new = self.tracks[:],self.vias[:],self.objects[len(fixed):]
            # This uses the same conservative rectangular copper bounds as
            # the search raster, with the fabrication copper clearance.
            conflicts=[other for other,(_,_,obs) in routes.items()
                       if any(a.gap(b)<.201 and any(l in b.layers for l in a.layers)
                              for a in new[2] for b in obs)]
            for other in conflicts:
                del routes[other]
                queue.append(other)
            history[net]+=1
            routes[net]=new
            print(f"Route {iteration+1}: {net}, reopen {','.join(conflicts)}; {len(queue)} pending",flush=True)
        load_routes()
        self.errors.append("Unresolved nets: "+", ".join(queue))

    def stitch_returns(self):
        # Tie both outer GND fills to the internal reference beside transitions.
        # Use a fresh physical-copper mask, including same-net lands/holes.
        mask = self.no_drill.copy()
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
                if min(q.real,q.imag,WIDTH-q.real,HEIGHT-q.imag) < ROUTE_EDGE + .30 or mask[index(q)]:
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
        if name.endswith(".Mask"):
            material = ' (color "Green")'
        thick = f" (thickness {num(thickness)})" if thickness else ""
        rows.append(f'(layer "{name}" (type "{kind}"){thick}{material})')
    return "(setup (stackup " + "\n".join(rows) + ") (aux_axis_origin 0 " + str(HEIGHT) + ") (pad_to_mask_clearance 0))"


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


def zone(name, layer, corners):
    net = "MCU_3V3" if name == "MCU_EAST" else name
    pts = []
    for x,y in corners:
        if x in (L,R) and y in (T,B):
            cx,cy = (3 if x==L else WIDTH-3), (3 if y==T else HEIGHT-3)
            first = {(L,T):180,(R,T):270,(R,B):0,(L,B):90}[x,y]
            for i in range(10):
                a = math.radians(first+i*10)
                pts.append(complex(cx+ZONE_CORNER_R*math.cos(a),cy+ZONE_CORNER_R*math.sin(a)))
        else:
            pts.append(complex(x,y))
    poly = " ".join(f"(xy {coords(p)})" for p in pts)
    # Thermal relief on the component face, solid connections on buried planes.
    spreader = net in ("VIN12_FUSED","VIN12_PROT")
    priority = "(priority 1)" if spreader else ""
    mode = "" if layer == "F.Cu" and not spreader else " yes"
    return (f'(zone (net {quote(net)}) (layer "{layer}") (uuid "{uid("zone/"+layer+"/"+name)}") '
            f'{priority} (hatch edge 0.5) (connect_pads{mode} (clearance 0.25)) (min_thickness 0.20) '
            f'(fill yes (thermal_gap 0.25) (thermal_bridge_width 0.25)) (polygon (pts {poly})))')


def washer_keepout(ref,center):
    radius = WASHER_RADIUS / math.cos(math.pi/48)
    pts = [center + radius*complex(math.cos(math.tau*i/48),math.sin(math.tau*i/48))
           for i in range(48)]
    polygon = " ".join(f"(xy {coords(p)})" for p in pts)
    return (f'(zone (net "") (layers "F.Cu" "In1.Cu" "In2.Cu" "B.Cu") '
            f'(uuid "{uid("washer/"+ref)}") (name "{ref} washer") (hatch edge 0.5) '
            '(connect_pads (clearance 0)) (min_thickness 0.2) '
            '(keepout (tracks not_allowed) (vias not_allowed) (pads allowed) '
            f'(copperpour not_allowed) (footprints allowed)) (polygon (pts {polygon})))')


def regulator_keepouts(pos,footprints):
    """Reserve the module overhang around the fitted 1x3 socket, on F.Cu only."""
    for ref in ("PS1","PS2"):
        left,top,right,bottom=rectangle(ref,pos)
        fp=next(fp for fp in footprints if any(p[1:3]==["Reference",ref] for p in children(fp,"property")))
        comp=read_component(fp,["F.CrtYd"],True,False,False)
        lands=[shape.bounds for shape in comp.shapes["F.Cu"]]
        cx0,cy0=min(b[0] for b in lands)-.2,min(b[1] for b in lands)-.2
        cx1,cy1=max(b[2] for b in lands)+.2,max(b[3] for b in lands)+.2
        for i,(x0,y0,x1,y1) in enumerate(((left,top,right,cy0),(left,cy1,right,bottom),
                                           (left,cy0,cx0,cy1),(cx1,cy0,right,cy1))):
            poly=" ".join(f"(xy {num(x)} {num(y)})" for x,y in ((x0,y0),(x1,y0),(x1,y1),(x0,y1)))
            yield (f'(zone (net "") (layer "F.Cu") (uuid "{uid(f"buck/{ref}/{i}")}") '
                   f'(name "{ref} module envelope {i+1}") (hatch edge 0.5) '
                   '(connect_pads (clearance 0)) (min_thickness 0.2) '
                   '(keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour allowed) '
                   f'(footprints not_allowed)) (polygon (pts {poly})))')


def footprint_ink(fp):
    origin = point(fp, "at")
    axis = turn(int(field(fp,"at")[2]))
    def place(p):
        return origin+axis*p
    for item in fp:
        if not isinstance(item,list) or field(item,"layer",[""])[0] != "F.SilkS":
            continue
        if item[0]=="fp_text":
            p = place(point(item,"at"))
            w = len(item[2])*.58
            yield (p.real-w,p.imag-.85,p.real+w,p.imag+.85)
        elif item[0].startswith("fp_"):
            for shape in graphic_geometry([item],place,body=False):
                if shape.filled:
                    yield shape.bounds
                else:
                    for e in shape.edges:
                        r = shape.radius
                        yield (min(e.a.real,e.b.real)-r,min(e.a.imag,e.b.imag)-r,
                               max(e.a.real,e.b.real)+r,max(e.a.imag,e.b.imag)+r)


def artwork(pos, footprints):
    bounds = module_checks(pos)
    art, ink = [], [FRONT_LOGO]
    for fp in footprints:
        ink.extend(footprint_ink(fp))
    def line(a,b,layer,tag,width=.16):
        art.append(f'(gr_line (start {coords(a)}) (end {coords(b)}) (stroke (width {num(width)}) '
                   f'(type solid)) (layer "{layer}") (uuid "{uid(tag)}"))')
        ink.append((min(a.real,b.real)-width/2,min(a.imag,b.imag)-width/2,
                    max(a.real,b.real)+width/2,max(a.imag,b.imag)+width/2))
    def label(txt,x,y,size=1,bold=False,side="F.SilkS"):
        art.append(legend(txt,x,y,size,bold,side,key=f"{side}/{txt}/{x}/{y}"))
        w = len(txt)*size*.56
        ink.append((x-w,y-.85*size,x+w,y+.85*size))
    for layer in ("F.SilkS","B.SilkS"):
        label("HyperNova EE",18,28,2.3,True,layer)
        line(6+30.43j,30+30.43j,layer,"brand/"+layer)
        label("STM32 Nucleo Carrier Board",18,32.35,1,False,layer)
        label("Rev L3",18,35.25,1.15,True,layer)
    label("PS1 5V (I50115) 1:VIN 2:G 3:OUT",16.5,70)
    label("PS2 3V3 (I33115) 1:VIN 2:G 3:OUT",36.5,66.75)
    label("PS1  5V",20,84.75)
    label("PS2  3V3",44,84.75)
    label("JP5=E5V ONLY (NO USB+12V)",19,40)
    label("USB",7.7,11)
    for i,tip in enumerate((5+11j,3+10.3j,3+11.7j)):
        line(2+11j,tip,"F.SilkS",f"usb/{i}",.2)
    label("FA249 PIN1 / VCC=COMM VIO=MCU",100,83.15)
    label("H L G",119,83.75)
    imu = pos["J16"][0]
    for pin,txt in ((1,"1:3V3"),(5,"BMI088V1.0"),(9,"9:INT3")):
        label(txt,imu.real+(pin-1)*2.54,1.6)
    for i,name in enumerate(("CAN","RUN","FAULT")):
        label(name,92+8*i,79.75)
    label("1",91.75,85.8)
    for i in range(4):
        p = pos[f"J{i+7}"][0]
        label(f"{i+1}  A B G",p.real+.3,p.imag+4.6)
        label(f"ToF {i+1}",pos[f"J{i+17}"][0].real+4,1.4)
    label("12V +/-",13.5,103.25,1.15,True)
    label("RUN ONLY XH-3P",53.5,103.5,1.15,True)
    label("PIEZO PH-3P 3V3",112.5,103.5)
    label("DOCK",68.5,103.5)
    label("ESTOP PH-2P",79.25,103.5)
    label("SYNC",4.5,92.05)
    for i,txt in enumerate(("GND","VIN","E5V","COMM","MCU","OE","RUN","PB2","NRST"),1):
        p = pos[f"TP{i}"][0]
        if i == 1:
            label("TP1",7.75,93.5)
            label("GND",7.75,95.25)
        elif i == 4:
            label("TP4",42,97.25)
            label(txt,44.5,101.25)
        else:
            label(f"TP{i}",p.real,p.imag+2.1)
            label(txt,p.real,p.imag+3.85)
    label("TP6 HIGH=TX OFF",95,96.5)
    label("TP10 GND",15.5,92.25)
    label("-",12.25,94)
    label("+",14.75,94)
    label("TP11 GND",112.5,19.4)
    return art,ink


def designators(footprints, pos, ink, vias):
    """Fit secondary markings only in open, post-assembly visible space."""
    occupied = list(ink)+list(module_checks(pos).values())
    occupied.extend((p.real-.3,p.imag-.3,p.real+.3,p.imag+.3) for _,p,d in vias)
    items = {}
    for fp in footprints:
        comp = read_component(fp,DEFAULT_LAYERS.split(","),True,False,False)
        shapes = [sh.bounds for sh in comp.shapes["F.Cu"]]
        items[comp.ref] = tuple(fn(b[i] for b in shapes) for i,fn in enumerate((min,min,max,max)))
    occupied.extend(items.values())
    for ref in sorted(items):
        if ref.startswith(("H","TP","PS","J")) or ref in ("D4","D5","D6"):
            continue
        x0,y0,x1,y1 = items[ref]
        cx,cy = (x0+x1)/2,(y0+y1)/2
        w,h = len(ref)*.56,.82
        for x,y in ((cx,y0-h-.25),(cx,y1+h+.25),(x0-w-.25,cy),(x1+w+.25,cy)):
            bb = (x-w,y-h,x+w,y+h)
            if min(x-w,y-h,WIDTH-x-w,HEIGHT-y-h)>.6 and not any(intersects(bb,q,.15) for q in occupied):
                yield legend(ref,round(x,3),round(y,3))
                occupied.append(bb)
                break


def main():
    data = json.loads((KICAD/"netlist.json").read_text(encoding="utf-8"))
    pos = placement()
    parts = list(data["components"])
    if {p["ref"] for p in parts} != set(pos):
        raise ValueError(f"placement/transfer mismatch: {set(pos) ^ {p['ref'] for p in parts}}")
    layers = [(0,"F.Cu","signal"), (4,"In1.Cu","power"), (6,"In2.Cu","power"), (2,"B.Cu","signal"),
              (9,"F.Adhes","user"),(11,"B.Adhes","user"),(13,"F.Paste","user"),(15,"B.Paste","user"),
              (5,"F.SilkS","user"),(7,"B.SilkS","user"),(1,"F.Mask","user"),(3,"B.Mask","user"),
              (25,"Edge.Cuts","user"),(27,"Margin","user"),(31,"F.CrtYd","user"),(29,"B.CrtYd","user"),
              (35,"F.Fab","user"),(33,"B.Fab","user")]
    out = ['(kicad_pcb (version 20260206) (generator "build_pcb") (generator_version "3.0")',
           '(general (thickness 1.6)) (paper "A3")',
           '(title_block (title "HyperNova Nucleo Carrier Lite") (rev "L3") '
           '(comment 1 "SPDX-License-Identifier: CERN-OHL-S-2.0"))',
           "(layers " + " ".join(f'({i} "{s}" {k})' for i,s,k in layers) + ")", stackup()]
    pads, footprints = [], []
    build_jst_library(parts)
    for part in parts:
        fp = library(part["footprint"])
        pads.extend(transfer(part,fp,pos[part["ref"]]))
        footprints.append(fp)
        out.append(sexpr(fp))
    verify_morpho(pads, footprints)
    out.extend(outline())
    art, ink = artwork(pos, footprints)
    out.extend(art)
    router = Router(pads, ink)
    router.run()
    if router.errors:
        for message in router.errors:
            print(message, file=sys.stderr)
        return 1
    router.stitch_returns()
    out.extend(designators(footprints,pos,ink,router.vias))
    for i,(net,a,b,layer,width) in enumerate(router.tracks):
        side = ("F.Cu","B.Cu")[layer]
        out.append(f'(segment (start {coords(a)}) (end {coords(b)}) (width {num(width)}) '
                   f'(layer "{side}") (net {quote(net)}) (uuid "{uid(f"track/{i}")}"))')
    for i,(net,p,size) in enumerate(router.vias):
        out.append(f'(via (at {coords(p)}) (size {size}) (drill 0.3) (layers "F.Cu" "B.Cu") '
                   f'(net {quote(net)}) (uuid "{uid(f"via/{i}")}"))')
    for layer in ("F.Cu","In2.Cu","B.Cu"):
        out.append(zone("GND",layer,[(L,T),(R,T),(R,B),(L,B)]))
    out.extend(zone(name,"In1.Cu",corners) for name,corners in ISLANDS.items())
    # Separate heat spreaders on both sides of the series SMA.
    out.append(zone("VIN12_FUSED","F.Cu",[(21.5,93.5),(26.65,93.5),(26.65,102),(21.5,102)]))
    out.append(zone("VIN12_PROT","F.Cu",[(27.1,91.5),(35,91.5),(35,98),(27.1,98)]))
    out.extend(regulator_keepouts(pos,footprints))
    out.extend(washer_keepout(ref,pos[ref][0]) for ref in ("H1","H2","H3","H4"))
    out.append(")")
    with BOARD.open("w",encoding="utf-8",newline="\n") as output:
        output.write("\n".join(out)+"\n")
    print(f"{len(pads)} physical pads including mechanical; "
          f"{len(router.tracks)} segments, {len(router.vias)} vias")
    return 0


if __name__ == "__main__":
    sys.exit(main())
