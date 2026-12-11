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
BOARD = KICAD / "nucleo-carrier-lite.kicad_pcb"
LIBRARY = Path(os.environ.get("KICAD10_FOOTPRINT_DIR",
               r"C:\Program Files\KiCad\10.0\share\kicad\footprints"))
WIDTH, HEIGHT = 150, 115
STEP = .25
NX, NY = int(WIDTH / STEP) + 1, int(HEIGHT / STEP) + 1
PLANE = NX * NY
POWER = set("VIN12_RAW VIN12_FUSED VIN12_PROT E5V_RAW E5V COMM_RAW COMM_3V3 MCU_3V3".split())
ISLANDS = [("E5V", .4, 42), ("GND", 42.5, 49), ("MCU_3V3", 49.5, 82),
           ("COMM_3V3", 82.5, WIDTH - .4)]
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
        put(f"R{i+35}",leg_x,y+11,-90)
    put("J13",90,70)
    put("J14",110.32,77.62,180)
    put("J15",116.9,72.54,-90)
    put("R39",107,82.75,180)
    put("J16",125,70)
    put("PS1",14,90,90)
    put("PS2",37,90,90)
    put("J1",12,106)
    put("J2",53,107)
    put("J22",4.5,87,-90)
    put("J23",95,106)
    put("J24",109,106)
    put("J25",133,106)
    row("TP1 TP2 TP3 TP4 TP5 TP6", 59,110,6)
    put("U1",62,94)
    put("U2",77,94)
    put("U3",71,59)
    put("Q1",94,97)
    row("D4 D5 D6",107,100.15,9)
    put("F1",23,107)
    put("D1",32,107)
    put("F2",24,98)
    put("F3",43,98)
    put("D2",16,100)
    put("D3",36,101)
    put("D7",54,99)
    put("D8",6,97.8)
    put("D13",82,41)
    for i in range(4):
        put(f"D{i+9}",36+i*8,67)
    put("D_REV1",43,109)
    put("C_IN1",27.2,89)
    put("C_IN2",29.5,92)
    put("C_E5V1",21.75,101.4)
    put("C_E5V2",26,102)
    put("C_COM1",44,102)
    put("C_COM2",46.5,105)
    put("C1",65.5,87.5)
    put("C2",82.5,85.5)
    put("C3",75.5,52.5)
    for i,(x,y) in enumerate(((83.5,14.5),(115,10),(83.5,47),(115,42)),4):
        put(f"C{i}",x,y)
    put("C8",85,72.5)
    put("C9",110.5,83)
    put("C10",144.5,84.5)
    put("R1",54,103.2)
    put("R2",51,95)
    put("R3",55,90)
    put("R4",69.8,88.25,90)
    put("R34",58,83.5)
    for i,(x,y) in enumerate(((105,2.3),(132,2.3),(98,36.1),(132,36.1))):
        put(f"R{i+5}",x,y)
        put(f"R{i+9}",x+5,y)
    row("R13 R14 R15 R16",50,46,7)
    row("R17 R18 R19 R20",50,50,7)
    row("R21 R22 R23 R24",50,24,7)
    row("R25 R26 R27 R28",50,28,7)
    put("R42",5,101.2)
    put("R43",4.6,104.8)
    row("R44 R45 R46",44,60,8)
    put("R47",89,98.5)
    put("R48",98,100)
    put("R49",92.5,101.5)
    put("R50",85,100)
    row("R51 R52 R53 R54",43,56,5)
    put("R55",128,105)
    for i in range(4):
        put(f"R{56+i*2}",36+8*i,64)
        put(f"R{57+i*2}",36+8*i,70)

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
    folder = KICAD / (lib + ".pretty") if lib in ("CarrierNext","CarrierLite") else LIBRARY / (lib + ".pretty")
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
            model[1]=Quoted("${KIPRJMOD}/CarrierLite.3dshapes/SMD1812B200TF.wrl")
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
        return x-2.11,y-1.5,x+19.89,y+12.5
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
    def __init__(self, pads):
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
                direction = -1 if int(p.number)<=7 else 1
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

    def prepare(self):
        self.bus_pairs()
        for p in self.pads:
            if not p.net or len(self.groups[p.net]) < 2:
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
            horiz, vert = (10,43) if top else (43,10)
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
                    moves.append((i+PLANE if top else i-PLANE, 35))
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


def artwork(pos, pads, footprints):
    bounds = module_checks(pos)
    forbidden = list(bounds.values()) + [FRONT_LOGO]
    art = []
    def line(a,b,layer,tag,width=.15):
        art.append(f'(gr_line (start {coords(a)}) (end {coords(b)}) (stroke (width {num(width)}) '
                   f'(type solid)) (layer "{layer}") (uuid "{uid(tag)}"))')
    def label(txt,x,y,size=.8,bold=False,side="F.SilkS"):
        art.append(legend(txt,x,y,size,bold,side,key=f"{side}/{txt}/{x}/{y}"))
        if side == "F.SilkS":
            hw = max(1,len(txt)*size*.55)
            forbidden.append((x-hw,y-size,x+hw,y+size))
    for bx,by,size,layer in [(118,91.4,2.3,"F.SilkS"),(118,91.4,2.3,"B.SilkS")]:
        label("HyperNova EE",bx,by,size,True,layer)
        line(complex(bx-12,by+2.43),complex(bx+12,by+2.43),layer,"brand/"+layer,.16)
        label("STM32 Nucleo Carrier Board",bx,by+4.35,.88,False,layer)
    for ref in ("PS1","PS2"):
        x0,y0,x1,y1=bounds[ref]
        # 15 x 12 printed box; the mechanical reservation extends farther at both ends.
        a=complex(x0,y0+1); b=complex(x1,y1-.25)
        art.append(f'(gr_rect (start {coords(a)}) (end {coords(b)}) '
                   f'(stroke (width 0.14) (type solid)) (fill none) (layer "F.SilkS") '
                   f'(uuid "{uid(ref+"/outline")}"))')
        x,y = pos[ref][0].real,pos[ref][0].imag
        label("1:VIN  2:GND  3:VOUT",x+2.54,y+3.4,.80)
        label(ref + (" 5V" if ref=="PS1" else " 3V3"),x+2.54,y-3.75,.85)
    for ref in ("J3","J4","J5","J6","J11","J16"):
        x0,y0,x1,y1=bounds[ref]
        for i,(x,y,dx,dy) in enumerate(((x0,y0,1,1),(x1,y0,-1,1),(x1,y1,-1,-1),(x0,y1,1,-1))):
            for j,d in enumerate((complex(1.25*dx,0),complex(0,1.25*dy))):
                line(complex(x,y),complex(x,y)+d,"F.SilkS",f"module/{ref}/{i}/{j}")
    for i,net in enumerate(("GND","VIN12_PROT","E5V","COMM_3V3","MCU_3V3","OE_DE_n")):
        x,y=pos[f"TP{i+1}"][0].real, pos[f"TP{i+1}"][0].imag
        label(net,x,y+2.1+(i%2)*1.15,.80)
    items={}
    for fp in footprints:
        comp=read_component(fp,DEFAULT_LAYERS.split(","),True,False,False)
        shapes = [sh.bounds for sh in comp.shapes["F.Cu"]]
        if shapes:
            items[comp.ref] = (min(b[0] for b in shapes),min(b[1] for b in shapes),
                               max(b[2] for b in shapes),max(b[3] for b in shapes))
    forbidden += list(items.values())
    titles={"J1":"12V IN","J2":"RUN","J15":"CAN","J22":"SYNC","J23":"PIEZO","J24":"DOCK","J25":"ESTOP AUX"}
    titles.update({f"J{i+7}":f"LEG {i+1}" for i in range(4)})
    titles.update({f"J{i+17}":f"ToF {i+1}" for i in range(4)})
    for ref in sorted(items,key=lambda ref:(ref not in titles,ref)):
        if ref.startswith(("H","TP","PS")) or ref in bounds or ref in ("J12","J14"):
            continue
        # A component beneath a module has its designator in the assembly/Fab layers.
        x0,y0,x1,y1=items[ref]; cx=(x0+x1)/2; cy=(y0+y1)/2
        if any(l<cx<r and t<cy<b for l,t,r,b in bounds.values()):
            continue
        txt=titles.get(ref,ref)
        size = .83 if ref in titles else .80
        hw=len(txt)*size*.55+.15; hh=size*.76+.15
        found=False
        for dist in (.4,1.4,2.4,3.4):
            for frac in (0,-.25,.25):
                for x,y in ((cx+frac*(x1-x0),y0-hh-dist),(cx+frac*(x1-x0),y1+hh+dist),
                            (x0-hw-dist,cy+frac*(y1-y0)),(x1+hw+dist,cy+frac*(y1-y0))):
                    bb=x-hw,y-hh,x+hw,y+hh
                    if min(bb[0],bb[1],WIDTH-bb[2],HEIGHT-bb[3])>.6 and not any(intersects(bb,q,.16) for q in forbidden):
                        label(txt,round(x,3),round(y,3),size)
                        found=True
                        break
                if found: break
            if found: break
    return art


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
           '(title_block (title "HyperNova Nucleo Carrier Lite") (rev "L1") '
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
    out.extend(artwork(pos, pads, footprints))
    router = Router(pads)
    router.run()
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
