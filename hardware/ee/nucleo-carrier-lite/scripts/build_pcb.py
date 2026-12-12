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
WIDTH, HEIGHT = 150, 115
STEP = .25
NX, NY = int(WIDTH / STEP) + 1, int(HEIGHT / STEP) + 1
PLANE = NX * NY
POWER = set("VIN12_RAW VIN12_FUSED VIN12_PROT E5V_RAW E5V COMM_RAW COMM_3V3 MCU_3V3".split())
EDGE_CU = .60
ZONE_CORNER_R = 2.40
MIN_DRILL_CENTER_TO_SMD = .35
# Split In1 around the actual loads. The lower COMM arm reaches F3 and
# the upper arm supplies all four groups of buffer pullups.
L, R, T, B = EDGE_CU, WIDTH-EDGE_CU, EDGE_CU, HEIGHT-EDGE_CU
ISLANDS = {
    "E5V": [(L,T),(41.5,T),(41.5,B),(L,B)],
    "GND": [(42,34.5),(43.5,34.5),(43.5,81),(42,81)],
    "MCU_3V3": [(44,34.5),(82,34.5),(82,81),(44,81)],
    "COMM_3V3": [(42,T),(R,T),(R,67.5),(96,67.5),(96,B),(42,B),
                 (42,81.5),(82.5,81.5),(82.5,34),(42,34)],
    "MCU_EAST": [(96.5,68),(R,68),(R,B),(96.5,B)],
}
BACK_LOGO = (100, 88, 137, 98)
FRONT_LOGO = (100, 88, 137, 98)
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

    for i, (x, y) in enumerate(((5, 5), (WIDTH-5, 5), (WIDTH-5, HEIGHT-5), (5, HEIGHT-5)), 1):
        put(f"H{i}", x, y)
    # CN7 pad 1 datum, with Nucleo USB to the west.
    put("J11", 34, 78, 90)
    put("J12", 34, 78-60.96, 90)
    row("J17 J18 J19 J20", 14, 5, 18)
    for i, (x,y,leg_x) in enumerate(((89,15,112.95),(120.5,15,145),
                                     (89,47,112.95),(120.5,47,145))):
        put(f"J{i+3}",x,y)
        put(f"J{i+7}",leg_x,y+5.08,90)
        put(f"R{i+35}",leg_x-1.27,y+10.35)
        if i%2:
            put(f"R{i+64}",x-4.15,y+9.95,-90)
        else:
            put(f"R{i+64}",x-5,y+7.62,180)
    put("J13",90,70)
    put("J14",110.32,77.62,180)
    put("J15",116.9,72.54,-90)
    put("R39",107,82.75,180)
    # Keep C10 at its Stage 3 position. Pad 1 is west, pad 9 east.
    put("J16",125,72.75,90)
    put("PS1",16.5,90.75,90)
    put("PS2",38.5,90.75,90)
    put("J1",14.25,107.5,180)
    put("J2",52,107.5)
    put("J22",5.5,87,-90)
    put("J23",94,107)
    put("J24",109,108)
    put("J25",133,108)
    put("TP1",60,109)
    row("TP2 TP3 TP4", 33.5,109,5.5)
    row("TP7 TP8 TP9 TP6 TP5", 65.5,109,5.5)
    put("TP10",11,99)
    put("TP11",115,6.25)
    put("U1",62,94)
    put("U2",77,94)
    put("U3",71,59)
    put("Q1",94,97)
    row("D4 D5 D6",123.5,85.7,8)
    put("F1",20.5,107.5)
    put("D1",27.5,108.5)
    put("F2",24,98)
    put("F3",46.5,98)
    put("D2",30,99.1)
    put("D3",48.5,101.5)
    put("D7",55.5,99)
    put("D8",6,96.5)
    put("D_REV1",27,103.75,180)
    put("C_IN1",10.2,90,90)
    put("C_IN2",10.2,94.35,-90)
    put("C_IN3",32.1,90,90)
    put("C_RAW5",28.5,90.75)
    put("C_RAW3",50.5,90.75)
    put("C_E5V1",28.5,93.75)
    put("C_E5V2",28.5,96)
    put("C_COM1",50.5,93.75)
    put("C_COM2",50.75,96)
    put("C1",65.5,87.5)
    put("C2",82.5,85.5)
    put("C3",75.5,52.5)
    for i,(x,y) in enumerate(((83.5,14.5),(115,10),(83.5,47),(115,42)),4):
        put(f"C{i}",x,y,180 if i == 6 else 0)
    put("C8",86.25,75.08,180)
    put("C9",110.32,81.5,-90)
    put("C10",121.05,70.95,-90)
    put("R1",39.9125,105.5)
    put("R2",54.4,95)
    put("R68",54.4,92.5)
    put("R3",55,90)
    put("R4",69.8,88.25,90)
    put("R34",58,85.5)
    for i,(x,y) in enumerate(((104,3.8),(135,3.8),(104,36.1),(135,36.1))):
        put(f"D{i+13}",x-5.25,y,180)
        put(f"R{i+5}",x,y)
        put(f"R{i+9}",x+4.75,y)
    row("R13 R14 R15 R16",50,46,7)
    row("R17 R18 R19 R20",50,50,7)
    row("R21 R22 R23 R24",50,24,7)
    row("R25 R26 R27 R28",50,28,7)
    put("R42",5,100)
    put("R43",5,103)
    row("R44 R45 R46",44,60,8)
    put("R47",89,98.5)
    put("R48",98,100)
    put("R49",92.5,101.5)
    put("R50",85,100)
    row("R51 R52 R53 R54",43,56,5)
    put("R55",105,103)
    for i,x in enumerate((108.5,116.5,124.5,135)):
        put(f"R{56+i*2}",x,103.1,90)
        put(f"D{9+i}",x+3.1,100.3,180)
        put(f"R{57+i*2}",x-.65,99.6)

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
    if ref in ("D4","D5"):
        for model in children(fp,"model"):
            model[1]=Quoted(model[1].replace("LED_D3.0mm.step","LED_D3.0mm_Green.step"))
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
        return cx-12.75,y-2.5,cx+12.75,y+2.5
    if ref.startswith("PS"):
        return x-4.96,y-7.50,x+10.04,y+5.75
    return x-2.54,y-8.89,x+20.32,y+19.05

def module_checks(pos):
    bounds={ref:rectangle(ref,pos) for ref in ("J11","J3","J4","J5","J6","J13","J16","PS1","PS2")}
    for k,b in bounds.items():
        if min(b[0],b[1],WIDTH-b[2],HEIGHT-b[3]) < 0 or intersects(b,FRONT_LOGO):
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
                self.objects.append(Obstacle.copper("",(0,1),p.center,p.center,3.5,True))
        self.objects.append(Obstacle("", (1,), *BACK_LOGO, True))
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
        if self.no_drill[index(p)] or abs(location(index(p))-p) > 1e-7:
            raise ValueError(f"Via exclusion: {net} {p}")
        size = .6 if net in POWER or net == "GND" else .55
        self.vias.append((net, p, size))
        self.objects.append(Obstacle.copper(net, (0,1), p, p, size/2, True))

    def bus_pairs(self):
        """Join each module directly to its cable header as a coupled front-layer pair."""
        by_key={(p.ref,p.net):p for p in self.pads}
        pairs=[(f"J{3+i}",f"J{7+i}",f"RS485_A{i+1}",f"RS485_B{i+1}") for i in range(4)]
        pairs.append(("J14","J15","CANH","CANL"))
        for source,sink,net_a,net_b in pairs:
            ymid=(by_key[source,net_a].center.imag+by_key[source,net_b].center.imag)/2
            for net in (net_a,net_b):
                out, ext = by_key[source,net],by_key[sink,net]
                y=ymid+math.copysign(.25,out.center.imag-ymid)
                a=complex(out.center.real+abs(out.center.imag-y),y)
                b=complex(ext.center.real-abs(ext.center.imag-y),y)
                for p,q in ((out.center,a),(a,b),(b,ext.center)):
                    self.track(net,p,q,0)
                self.bus_roots[net].update((id(out),id(ext)))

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
                direction = -1j
            elif p.ref in ("J3","J4","J5","J6"):
                direction = -1 if int(p.number)<=5 else 1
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
        if p.through and id(p) in self.bus_roots[p.net]:
            intent = a
        elif p.through and direction:
            intent = a + direction * (extent + 1)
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
        """Lock the high-current paths and short local branches before grid search."""
        def link(net, *path, layer=0):
            last = None
            for item in path:
                if isinstance(item,str):
                    p = self.by_pin[tuple(item.split("."))]
                    if p.net != net:
                        raise ValueError(f"{item}: expected {net}, found {p.net}")
                    self.fixed.add(id(p))
                    here = p.center
                else:
                    here = complex(*item)
                if last is not None:
                    self.track(net,last,here,layer)
                last = here

        def tap(net, *points):
            for x,y in points:
                self.via(net,complex(x,y))

        link("VIN12_RAW","J1.1","F1.1")
        link("VIN12_FUSED","F1.2",(24.35,107.5),"D1.1","D_REV1.2")
        link("VIN12_PROT","D_REV1.1",(29,101.75))
        link("VIN12_PROT","PS1.1",(16.5,100.25),(18,101.75),(37,101.75),(38.5,100.25),"PS2.1")
        link("VIN12_PROT","C_IN2.1","C_IN1.1",(15.775,91.475),"PS1.1")
        link("VIN12_PROT","C_IN3.1",(37.775,91.475),"PS2.1")
        link("VIN12_PROT","D_REV1.1",(33.5,103.75),"TP2.1")
        for net,ps,cap,fuse,x in (("E5V_RAW","PS1","C_RAW5","F2",22.6),
                                  ("COMM_RAW","PS2","C_RAW3","F3",45.1)):
            link(net,ps+".3",cap+".1")
            link(net,(x,90.75),fuse+".1")
        link("E5V","F2.2",(26.5,99.1),"D2.1")
        link("E5V","D2.1","C_E5V2.1","C_E5V1.1")
        link("E5V","F2.2",(25.5,96),(25.5,95))
        link("E5V","R1.1",(39,107),"TP3.1")
        tap("E5V",(25.5,96),(25.5,95),(39,107))
        link("COMM_3V3","F3.2",(48,99.5),(47,99.5),"D3.1")
        link("COMM_3V3","F3.2",(49.75,98),"C_COM2.1","C_COM1.1")
        tap("COMM_3V3",(48,99.5),(47,99.5),(49.75,98))
        link("COMM_3V3","C8.1","J13.3")
        link("MCU_3V3","C9.1","J14.1")
        link("MCU_3V3","C10.1","J16.1")
        # Short feed between the logic and sensor regions, under the CAN adapter.
        link("MCU_3V3",(78,80),(100,80),layer=1)
        tap("MCU_3V3",(78,80),(100,80))

        for i in range(4):
            # The unprotected connector copper terminates directly at the series part.
            net = ("DOCK_PRESENT_EXT","CHG_ACTIVE_EXT","CHG_HEALTHY_EXT","ESTOP_EXT")[i]
            pin = f"J24.{i+3}" if i < 3 else "J25.2"
            res = f"R{56+2*i}.1"
            end = self.by_pin[tuple(res.split("."))].center.real
            if i == 0:
                link(net,pin,(114,105.75),(end,105.75),res)
            elif i == 2:
                link(net,pin,(119,105.75),(end,105.75),res)
            else:
                link(net,pin,res)
            leg = f"J{i+7}"
            for k,letter in enumerate("AB",1):
                src = self.by_pin[leg,str(k)].center
                dst = self.by_pin[f"R{i+35}",str(k)].center
                x = src.real + (-1.65 if k==1 else 1.65)
                link(f"RS485_{letter}{i+1}",f"{leg}.{k}",(x,src.imag+1.65),
                     (x,dst.imag-.38),f"R{i+35}.{k}",layer=1)

    def prepare(self):
        self.bus_pairs()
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
                margin = EDGE_CU if not o.net and o in frame else .201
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
        nets = sorted(nets, key=lambda net: 0 if net == "OE_DE_n" else 1)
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
    return "(setup (stackup " + "\n".join(rows) + ") (aux_axis_origin 0 115) (pad_to_mask_clearance 0))"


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
    radius = 3.5 / math.cos(math.pi/48)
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
        label("HyperNova EE",118,91.4,2.3,True,layer)
        line(106+93.83j,130+93.83j,layer,"brand/"+layer)
        label("STM32 Nucleo Carrier Board",118,95.75,1,False,layer)
    label("PS1 5V (I50115) 1:VIN 2:G 3:OUT",22.5,82.25)
    label("PS2 3V3 (I33115) 1:VIN 2:G 3:OUT",50,82.25)
    label("JP5=E5V ONLY (NO USB+12V)",77.25,82.25)
    label("USB",7.7,10)
    for i,tip in enumerate((5+10j,3+9.3j,3+10.7j)):
        line(2+10j,tip,"F.SilkS",f"usb/{i}",.2)
    label("BOB VCC DI RO RTS GND  /  G A B",111,1.35)
    label("FA249 PIN1 / VCC=COMM VIO=MCU",99.5,86.15)
    label("H L G",117,82.25)
    imu = pos["J16"][0]
    for pin,txt in ((1,"1:3V3"),(5,"BMI088V1.0"),(9,"9:INT3")):
        label(txt,imu.real+(pin-1)*2.54,imu.imag+4.5)
    label("CAN",128.8,85.7)
    label("RUN",136.8,85.7)
    label("FAULT",140.75,89.25)
    label("1",87,70)
    for i in range(4):
        p = pos[f"J{i+7}"][0]
        label(f"{i+1}  A B G",p.real+.3,p.imag+8.25)
        label(f"ToF {i+1}",pos[f"J{i+17}"][0].real+4,1.4)
    label("12V +/-",13,112.55,1.15,True)
    label("RUN XH-2P",53.25,112.95)
    label("PIEZO PH-3P 3V3",97,112.55)
    label("DOCK",114,113.2)
    label("ESTOP PH-2P",134,112.85)
    label("SYNC",5.3,93.2)
    label("Rev L2",24,112.6,1.15,True)
    for i,txt in enumerate(("GND","VIN","E5V","COMM","MCU","OE","RUN","PB2","NRST"),1):
        x = pos[f"TP{i}"][0].real
        label(f"TP{i}",x,111.5)
        label(txt,x,113.3)
    label("TP6 HIGH=TX OFF",81.5,105.75)
    label("TP10 GND",10.5,101.5)
    label("-",11.75,102.95)
    label("+",14.25,102.95)
    label("TP11 GND",115.5,3.65)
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
    out = ['(kicad_pcb (version 20260206) (generator "build_pcb") (generator_version "1.0")',
           '(general (thickness 1.6)) (paper "A3")',
           '(title_block (title "HyperNova Nucleo Carrier Lite") (rev "L2") '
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
    out.append(zone("VIN12_FUSED","F.Cu",[(21.5,102),(26.65,102),(26.65,110),(21.5,110)]))
    out.append(zone("VIN12_PROT","F.Cu",[(27.1,101),(35,101),(35,106.25),(27.1,106.25)]))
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
