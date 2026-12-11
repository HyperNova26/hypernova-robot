#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Measure A02 assembly envelopes in KiCad board coordinates (mm, +Y down).

Closed body outlines represent occupied area, including their outer stroke.
Open artwork represents its stroked path. Distances use analytic line/circle
geometry, including rounded pads and arcs. A courtyard is a conservative proxy
for a physical body. Solder menisci and unmodelled hardware have no dimensions
in this format. DNP lands remain on the bare board in both population modes.
"""

import argparse
import cmath
from collections import defaultdict
from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
import sys
from typing import Optional


SIDES = ("F.Cu", "B.Cu")
DEFAULT_LAYERS = "F.Fab,B.Fab,F.CrtYd,B.CrtYd"
EPS = 1e-10  # mm; below KiCad's 1 nm coordinate resolution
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


def number(value):
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"non-finite dimension {value}")
    return result


def xy(values):
    return complex(number(values[0]), number(values[1]))


def rotation(at):
    return cmath.rect(1, -math.radians(number(at[2]))) if len(at) > 2 else 1


def dot(a, b):
    return (a.conjugate() * b).real


def cross(a, b):
    return (a.conjugate() * b).imag


@dataclass(frozen=True)
class Edge:
    a: complex
    b: complex
    # Circular edges are split at quadrant boundaries (never tessellated).
    center: Optional[complex] = None

    def admits(self, p):
        """Bounding box filter for a point already on the supporting line/circle."""
        return (min(self.a.real, self.b.real) - EPS <= p.real <= max(self.a.real, self.b.real) + EPS
                and min(self.a.imag, self.b.imag) - EPS <= p.imag <= max(self.a.imag, self.b.imag) + EPS)

    def nearest(self, p):
        if self.center is None:
            v = self.b - self.a
            if v == 0:
                return self.a
            t = max(0, min(1, dot(p - self.a, v) / dot(v, v)))
            return self.a + t * v
        v = p - self.center
        if v:
            q = self.center + v / abs(v) * abs(self.a - self.center)
            if self.admits(q):
                return q
        return min((self.a, self.b), key=lambda q: abs(q - p))


def arc_edges(a, mid, b):
    u, v = mid - a, b - a
    det = 2 * cross(u, v)
    if not det:
        raise ValueError("collinear or degenerate three-point arc")
    center = a + 1j * (u * dot(v, v) - v * dot(u, u)) / det
    start = cmath.phase(a - center)
    sign = 1 if det > 0 else -1
    sweep = (sign * (cmath.phase(b - center) - start)) % math.tau
    radius = abs(a - center)
    cuts = []
    for direction in (1, 1j, -1, -1j):
        t = (sign * (cmath.phase(direction) - start)) % math.tau
        if 1e-14 < t < sweep - 1e-14:
            cuts.append((t, center + radius * direction))
    points = [a, *(p for _, p in sorted(cuts)), b]
    return [Edge(p, q, center) for p, q in zip(points, points[1:])]


def line_arc_candidates(line, arc):
    """Interior extrema and intersections of a segment and circular arc."""
    v = line.b - line.a
    if not v:
        return
    direction = v / abs(v)
    foot = line.a + direction * dot(arc.center - line.a, direction)
    radius = abs(arc.a - arc.center)
    if line.admits(foot):
        for normal in (1j * direction, -1j * direction):
            p = arc.center + normal * radius
            if arc.admits(p):
                yield foot, p
    h2 = radius ** 2 - abs(foot - arc.center) ** 2
    if h2 >= 0:
        for offset in (-math.sqrt(h2), math.sqrt(h2)):
            p = foot + direction * offset
            if line.admits(p) and arc.admits(p):
                yield p, p


def interior_candidates(a, b):
    if a.center is None and b.center is None:
        va, vb = a.b - a.a, b.b - b.a
        det = cross(va, vb)
        if det:
            t = cross(b.a - a.a, vb) / det
            u = cross(b.a - a.a, va) / det
            if 0 <= t <= 1 and 0 <= u <= 1:
                p = a.a + t * va
                yield p, p
    elif a.center is None:
        yield from line_arc_candidates(a, b)
    elif b.center is None:
        for q, p in line_arc_candidates(b, a):
            yield p, q
    else:
        delta = b.center - a.center
        d = abs(delta)
        if d == 0:  # concentric: endpoint projections cover angular overlap
            return
        direction = delta / d
        ra, rb = abs(a.a - a.center), abs(b.a - b.center)
        for sa in (-ra, ra):
            for sb in (-rb, rb):
                p, q = a.center + sa * direction, b.center + sb * direction
                if a.admits(p) and b.admits(q):
                    yield p, q
        if abs(ra - rb) <= d <= ra + rb:
            t = (ra ** 2 - rb ** 2 + d ** 2) / (2 * d)
            h = math.sqrt(max(0, ra ** 2 - t ** 2))
            for offset in (-h, h):
                p = a.center + direction * complex(t, offset)
                if a.admits(p) and b.admits(p):
                    yield p, p


@dataclass
class Shape:
    edges: list
    radius: float = 0  # Minkowski sum with a disk (strokes and rounded pads)
    filled: bool = False

    def __post_init__(self):
        if self.radius < 0:
            raise ValueError("negative stroke or corner radius")
        points = [p for e in self.edges for p in (e.a, e.b)]
        self.bounds = (min(p.real for p in points) - self.radius,
                       min(p.imag for p in points) - self.radius,
                       max(p.real for p in points) + self.radius,
                       max(p.imag for p in points) + self.radius)

    def inside_core(self, p):
        if not self.filled:
            return False
        inside = False
        for e in self.edges:
            if (e.a.imag > p.imag) == (e.b.imag > p.imag):
                continue
            if e.center is None:
                t = (p.imag - e.a.imag) / (e.b.imag - e.a.imag)
                x = e.a.real + t * (e.b.real - e.a.real)
            else:
                radius = abs(e.a - e.center)
                dx = math.sqrt(max(0, radius ** 2 - (p.imag - e.center.imag) ** 2))
                side = e.a.real + e.b.real - 2 * e.center.real
                x = e.center.real + math.copysign(dx, side)
            if x > p.real:
                inside = not inside
        return inside


def shape_distance(a, b):
    p, q = a.edges[0].a, b.edges[0].a
    if a.inside_core(q):
        return 0., q, q
    if b.inside_core(p):
        return 0., p, p
    best = abs(q - p)
    for e in a.edges:
        for f in b.edges:
            candidates = [(v, f.nearest(v)) for v in (e.a, e.b)]
            candidates.extend((e.nearest(v), v) for v in (f.a, f.b))
            candidates.extend(interior_candidates(e, f))
            for x, y in candidates:
                gap = abs(y - x)
                if gap <= a.radius + b.radius:
                    common = x if gap == 0 else x + (y - x) * min(1, a.radius / gap)
                    return 0., common, common
                if gap < best:
                    best, p, q = gap, x, y
    direction = (q - p) / best
    return best - a.radius - b.radius, p + a.radius * direction, q - b.radius * direction


def disk(p, r):
    return Shape([Edge(p, p)], r)


def polygon(points, radius=0):
    return Shape([Edge(p, q) for p, q in zip(points, points[1:] + points[:1])], radius, True)


def box(center, axis, width, height, radius=0):
    """Rounded rectangle, including the point/segment cores of circles/ovals."""
    dx, dy = width / 2 - radius, height / 2 - radius
    if min(dx, dy) < 0:
        raise ValueError("corner radius exceeds half the smaller dimension")
    if dx == 0 or dy == 0:
        half = axis * complex(dx, dy)
        return Shape([Edge(center - half, center + half)], radius)
    return polygon([center + axis * complex(x, y)
                    for x, y in ((-dx, -dy), (dx, -dy), (dx, dy), (-dx, dy))], radius)


def closed_interiors(paths):
    """Every edge closing a cycle in the spanning forest encloses body material.

    Drawing order/direction, disconnected loops and attached open strokes do
    not change the envelope. The boundary ray test needs no edge orientation.
    """
    def key(p):
        return round(p.real, 9), round(p.imag, 9)

    graph = defaultdict(list)
    for path in paths:
        start, end = key(path[0].a), key(path[-1].b)
        parents = {start: None}
        pending = [start]
        while pending and end not in parents:
            here = pending.pop()
            for neighbor, edges in graph[here]:
                if neighbor not in parents:
                    parents[neighbor] = here, edges
                    pending.append(neighbor)
        if end in parents:
            loop = list(path)
            here = end
            while here != start:
                here, edges = parents[here]
                loop.extend(edges)
            yield Shape(loop, filled=True)
        else:
            graph[start].append((end, path))
            graph[end].append((start, path))


def graphic_geometry(graphics, place, *, body):
    """Closed body outlines are solid, while a custom pad honours copper fill."""
    shapes, paths = [], []
    for item in graphics:
        kind = item[0][3:]  # fp_* body art or gr_* custom pad copper

        def point(key):
            return place(xy(field(item, key)))

        stroke = field(item, "stroke", [])
        radius = number(field(stroke or item, "width", [0])[0]) / 2
        if radius < 0:
            raise ValueError("negative graphic stroke")
        default_fill = "yes" if kind == "poly" or radius == 0 else "no"
        fill = field(item, "fill", [default_fill])[0]
        if not body and fill not in ("yes", "solid", "no", "none"):
            raise ValueError(f"unsupported custom pad fill {fill}")
        filled = body or fill in ("yes", "solid")
        if kind == "rect":
            a, b = xy(field(item, "start")), xy(field(item, "end"))
            corner = number(field(item, "radius", [0])[0])
            center, axis = place((a + b) / 2), place(1) - place(0)
            w, h = abs(a.real - b.real), abs(a.imag - b.imag)
            if filled:
                shapes.append(box(center, axis, w + 2 * radius, h + 2 * radius, corner + radius))
            else:
                boundary = corner_outline(center, axis, w, h, corner, 0, ())
                shapes.append(Shape(boundary, radius))
        elif kind == "circle":
            c = point("center")
            r = abs(point("end") - c)
            if filled:
                shapes.append(disk(c, r + radius))
            else:
                pts = [c + r * v for v in (1, 1j, -1, -1j, 1)]
                shapes.append(Shape([Edge(p, q, c) for p, q in zip(pts, pts[1:])], radius))
        elif kind == "poly":
            edges = []
            first = last = None
            for vertex in field(item, "pts"):
                if vertex[0] == "xy":
                    p = q = place(xy(vertex[1:]))
                    arc = []
                elif vertex[0] == "arc":
                    p, mid, q = (place(xy(field(vertex, k))) for k in ("start", "mid", "end"))
                    arc = arc_edges(p, mid, q)
                else:
                    raise ValueError(f"unsupported polygon vertex {vertex[0]}")
                if first is None:
                    first = p
                elif last != p:
                    edges.append(Edge(last, p))
                edges.extend(arc)
                last = q
            if first != last:
                edges.append(Edge(last, first))
            if len(edges) < 2:
                raise ValueError("degenerate polygon")
            shapes.append(Shape(edges, radius, filled))
        elif kind in ("line", "arc"):
            a, b = point("start"), point("end")
            edges = [Edge(a, b)] if kind == "line" else arc_edges(a, point("mid"), b)
            paths.append(edges)
            shapes.append(Shape(edges, radius))
        else:
            raise ValueError(f"unsupported graphic primitive {item[0]}")
    if body:
        shapes.extend(closed_interiors(paths))
    return shapes


def corner_outline(center, axis, w, h, rounded, chamfer, corners):
    """Each corner can be cut, square, or rounded independently."""
    ends, edges = [], []
    for name, sx, sy in (("top_left", -1, -1), ("top_right", 1, -1),
                         ("bottom_right", 1, 1), ("bottom_left", -1, 1)):
        cut = chamfer if name in corners else rounded
        tip = center + axis * complex(sx * w / 2, sy * h / 2)
        p, q = tip - axis * sx * cut, tip - axis * 1j * sy * cut
        if sx == sy:
            p, q = q, p
        ends.append((p, q))
        if cut and name not in corners:
            c = p + q - tip
            mid = c + (tip - c) / math.sqrt(2)
            edges.extend(arc_edges(p, mid, q))
        elif p != q:
            edges.append(Edge(p, q))
    edges.extend(Edge(last[1], current[0]) for last, current in zip(ends[-1:] + ends[:-1], ends))
    return edges


def pad_geometry(pad, place, side):
    at = field(pad, "at")
    # In a board file the pad XY is footprint-local (already flipped on B.Cu).
    # Its own angle is absolute in the board frame, including the implicit 0.
    axis = rotation(at)
    stack = field(pad, "padstack", [])
    layer = next((v for v in children(stack, "layer") if v[1] == side), None)
    spec = layer or pad
    kind = field(spec, "shape", [pad[3]])[0]
    size = xy(field(spec, "size"))
    w, h = size.real, size.imag
    if min(w, h) <= 0:
        raise ValueError("non-positive pad size")
    offset_field = spec if layer else field(pad, "drill", [])
    center = place(xy(at)) + axis * xy(field(offset_field, "offset", [0, 0]))
    if kind == "circle":
        return [disk(center, w / 2)]
    if kind == "oval":
        return [box(center, axis, w, h, min(w, h) / 2)]
    if kind == "roundrect":
        radius = min(w, h) * number(field(spec, "roundrect_rratio", [.25])[0])
        corners = field(spec, "chamfer", [])
        if corners:
            cut = min(w, h) * number(field(spec, "chamfer_ratio")[0])
            return [Shape(corner_outline(center, axis, w, h, radius, cut, corners), filled=True)]
        return [box(center, axis, w, h, radius)]
    if kind == "rect":
        return [box(center, axis, w, h)]
    if kind == "trapezoid":
        delta = xy(field(spec, "rect_delta", [0, 0])) / 2
        dx, dy = delta.real, delta.imag
        vertices = [(-w/2-dy, h/2+dx), (w/2+dy, h/2-dx),
                    (w/2-dy, -h/2+dx), (-w/2+dy, -h/2-dx)]
        return [polygon([center + axis * complex(x, y) for x, y in vertices])]
    if kind == "custom":
        anchor = field(field(spec, "options", []), "anchor", ["circle"])[0]
        shapes = [box(center, axis, w, h) if anchor == "rect" else disk(center, w / 2)]
        primitives = field(spec, "primitives", [])
        shapes.extend(graphic_geometry(primitives, lambda p: center + axis * p, body=False))
        return shapes
    raise ValueError(f"unsupported pad shape {kind}")


@dataclass
class Component:
    ref: str
    side: str
    target: bool
    dnp: bool
    mounting_hole: bool
    shapes: dict
    body_sources: list


def read_component(node, body_layers, include_dnp, all_0402, ignore_holes):
    props = {p[1]: p[2] for p in children(node, "property")}
    ref = props.get("Reference") or next((t[2] for t in children(node, "fp_text")
                                         if t[1] == "reference"), "")
    if not ref:
        raise ValueError(f"missing Reference for {node[1]}")
    side = field(node, "layer")[0]
    if side not in SIDES:
        raise ValueError(f"{ref}: invalid footprint side {side}")
    desc = " ".join([node[1], props.get("Footprint", ""), props.get("Description", ""),
                     *field(node, "descr", [])])
    hole = bool(re.search(r"mounting[\s_-]*hole", desc, re.I))
    mechanical = hole or re.search(r"fiducial|test[\s_-]*point", desc, re.I)
    package = re.search(r"(?<!\d)(?:0402(?![\d]|[\s_-]*metric)|1005[\s_-]*metric)", desc, re.I)
    is_0402 = bool(package and not mechanical)
    dnp = "dnp" in field(node, "attr", []) or field(node, "dnp", ["no"])[0] == "yes"
    populated = include_dnp or not dnp
    target = is_0402 and (all_0402 or ref.upper().startswith("R")) and populated
    shapes = {s: [] for s in SIDES}
    sources = []
    result = Component(ref, side, target, dnp, hole, shapes, sources)
    if hole and ignore_holes:
        return result
    at = field(node, "at")
    origin, axis = xy(at), rotation(at)

    def place(p):
        return origin + axis * p

    try:
        pads = list(children(node, "pad"))
        for pad in pads:
            layers = field(pad, "layers")
            for s in SIDES:
                if (pad[2] in ("thru_hole", "np_thru_hole")
                        or s in layers or "*.Cu" in layers or "F&B.Cu" in layers):
                    shapes[s].extend(pad_geometry(pad, place, s))
        if not populated:
            return result
        artwork = defaultdict(list)
        for g in node:
            if (isinstance(g, list) and g and g[0].startswith("fp_")
                    and g[0] not in ("fp_text", "fp_text_box")):
                for layer in field(g, "layers", field(g, "layer", [])):
                    artwork[layer].append(g)
        for s in (SIDES if hole else (side,)):
            prefix = s[:2]
            selected = [l for l in body_layers if l.startswith(prefix) and artwork[l]]
            silk = prefix + "SilkS"
            if not artwork[prefix + "Fab"] and artwork[silk] and silk not in selected:
                selected.append(silk)
            for layer in selected:
                shapes[s].extend(graphic_geometry(artwork[layer], place, body=True))
            sources.extend(selected)
        if is_0402:
            # Standard two-terminal packages can have pin-1 origins or vertical
            # library geometry. The max body is centred on their terminal axis.
            centers = [place(xy(field(p, "at"))) for p in pads if p[2] == "smd"]
            center, long_axis = origin, axis
            if len(centers) == 2 and centers[0] != centers[1]:
                center = (centers[0] + centers[1]) / 2
                delta = centers[1] - centers[0]
                long_axis = delta / abs(delta)
            shapes[side].append(box(center, long_axis, 1.10, .60))
            sources.append("0402_max_body")
    except (ValueError, IndexError, TypeError) as exc:
        raise ValueError(f"{ref}: {exc}") from exc
    return result


def union_distance(left, right):
    best = (math.inf, 0j, 0j)
    for a in left:
        ax, ay, bx, by = a.bounds
        for b in right:
            cx, cy, dx, dy = b.bounds
            lower_bound = math.hypot(max(0, ax - dx, cx - bx), max(0, ay - dy, cy - by))
            if lower_bound < best[0]:
                match = shape_distance(a, b)
                if match[0] < best[0]:
                    best = match
                    if best[0] == 0:
                        return best
    return best


def measure(board, minimum=1.50, body_layers=DEFAULT_LAYERS, include_dnp=False,
            all_0402=False, ignore_mounting_holes=False, top_n=10):
    if not board or board[0] != "kicad_pcb":
        raise ValueError("expected (kicad_pcb ...)")
    if not math.isfinite(minimum) or minimum < 0 or top_n < 0:
        raise ValueError("clearance and top-n must be finite and non-negative")
    layers = list(dict.fromkeys(s.strip() for s in body_layers.split(",")))
    if any(not re.fullmatch(r"[FB]\.[^\s,]+", s) for s in layers):
        raise ValueError("body layers must be comma-separated F.* or B.* names")
    components = [read_component(fp, layers, include_dnp, all_0402, ignore_mounting_holes)
                  for fp in children(board, "footprint")]
    violations, passes = [], []
    for i, a in enumerate(components):
        if not a.target:
            continue
        for j, b in enumerate(components):
            if i == j or (b.target and a.side == b.side and j < i) or not b.shapes[a.side]:
                continue
            d, p, q = union_distance(a.shapes[a.side], b.shapes[a.side])
            margin = d - minimum
            if abs(margin) <= EPS:
                margin = 0.
            row = dict(ref_0402=a.ref, other_ref=b.ref, layer=a.side, distance_mm=d,
                       deficit_mm=max(0., -margin), margin_mm=margin,
                       point_a_xy=[p.real, p.imag], point_b_xy=[q.real, q.imag],
                       target_dnp=a.dnp, other_dnp=b.dnp, mounting_hole=b.mounting_hole)
            (violations if margin < 0 else passes).append(row)
    for rows in (passes, violations):
        rows.sort(key=lambda r: (r["distance_mm"], r["ref_0402"], r["other_ref"], r["layer"]))
    return dict(schema_version=1, units="mm", min_clearance_mm=minimum, body_layers=layers,
                include_dnp=include_dnp, all_0402=all_0402, ignore_mounting_holes=ignore_mounting_holes,
                total_footprints=len(components), count_0402=sum(c.target for c in components),
                checked_pairs=len(passes) + len(violations), violation_count=len(violations),
                worst_passing_margin_mm=passes[0]["margin_mm"] if passes else None,
                dnp_refs=[c.ref for c in components if c.dnp],
                body_unmodelled_refs=[c.ref for c in components if not c.body_sources
                                      and (not c.dnp or include_dnp)
                                      and not (ignore_mounting_holes and c.mounting_hole)],
                violations=violations, closest_passing=passes[:top_n])


def print_report(report):
    print("풋프린트/Footprints | 검사 대상/0402 | 검사 쌍/Pairs | 위반/Violations | 최소 합격 여유/Margin (mm)")
    margin = report["worst_passing_margin_mm"]
    print(" | ".join([*(str(report[k]) for k in ("total_footprints", "count_0402", "checked_pairs",
                                                 "violation_count")),
                      "N/A" if margin is None else f"{margin:.6f}"]))
    dnp_mode = "pads + fitted bodies" if report["include_dnp"] else "pads only"
    print(f"DNP ({dnp_mode}): {', '.join(report['dnp_refs']) or '-'}")
    if report["body_unmodelled_refs"]:
        print("몸체 도형 없음 / no body outline:", ", ".join(report["body_unmodelled_refs"]))
    for title, key in (("위반/FAIL", "violations"), ("근접 합격/Closest PASS", "closest_passing")):
        if report[key]:
            print(f"{title}   0402  other  layer  distance_mm  deficit_mm  margin_mm  point_a_xy  point_b_xy")
        for r in report[key]:
            tags = " [mounting hole]" if r["mounting_hole"] else ""
            tags += " [DNP]" if r["other_dnp"] or r["target_dnp"] else ""
            points = "  ".join("({:.6f}, {:.6f})".format(*r[k]) for k in ("point_a_xy", "point_b_xy"))
            print(f"  {r['ref_0402']}  {r['other_ref']}  {r['layer']}  {r['distance_mm']:.6f}  "
                  f"{r['deficit_mm']:.6f}  {r['margin_mm']:.6f}  {points}{tags}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", type=Path, metavar="BOARD.kicad_pcb")
    parser.add_argument("--min-clearance", type=float, default=1.50, help="minimum gap in mm (default 1.50)")
    parser.add_argument("--json", type=Path, metavar="PATH", help="write UTF-8 JSON measurements")
    parser.add_argument("--include-dnp", action="store_true", help="treat DNP bodies as fitted; always check lands")
    parser.add_argument("--body-layers", default=DEFAULT_LAYERS, help=f"body layer union (default {DEFAULT_LAYERS})")
    parser.add_argument("--all-0402", action="store_true", help="also check non-resistor 0402 packages as targets")
    parser.add_argument("--ignore-mounting-holes", action="store_true", help="exclude tagged mounting holes")
    parser.add_argument("--top-n", type=int, default=10, help="number of closest passing pairs to show (default 10)")
    args = parser.parse_args(argv)
    try:
        board = parse_sexpr(args.board.read_text(encoding="utf-8-sig"))
        report = measure(board, args.min_clearance, args.body_layers, args.include_dnp,
                         args.all_0402, args.ignore_mounting_holes, args.top_n)
        if args.json:
            if args.json.exists() and args.json.samefile(args.board):
                raise ValueError("report path points to the input board")
            args.json.write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
                                 encoding="utf-8")
        print_report(report)
    except (OSError, ValueError, IndexError, TypeError, OverflowError) as exc:
        print(f"A02 input/report error: {exc}", file=sys.stderr)
        return 2
    return int(bool(report["violations"]))


if __name__ == "__main__":
    sys.exit(main())
