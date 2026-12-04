# SPDX-License-Identifier: Apache-2.0
"""Synthetic A02 board fixtures in mm; no KiCad installation required."""

import cmath
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import check_a02_clearance as a02


SCRIPTS = Path(__file__).resolve().parent


def footprint(ref, items="", *, name="Device", at="0 0", side="F.Cu", legacy=False):
    reference = f'(fp_text reference {ref})' if legacy else f'(property "Reference" "{ref}")'
    return f'(footprint "{name}" (layer "{side}") (at {at}) {reference} {items})'


def resistor(ref="R1", x=0., y=0., angle=0, side="F.Cu", **kwargs):
    # Body ends at +/-0.55; land ends at +/-0.75. The gap is NOT a centre distance.
    pads = " ".join(f'(pad "{i}" smd rect (at {dx} 0 {angle}) (size .4 .4) (layers "{side}"))'
                    for i, dx in enumerate((-.55, .55), 1))
    return footprint(ref, pads, name="Resistor_SMD:R_0402_1005Metric", side=side,
                     at=f"{x} {y} {angle}", **kwargs)


def report(*components, **opts):
    return a02.measure(a02.parse_sexpr("(kicad_pcb " + " ".join(components) + ")"), **opts)


class ParserTests(unittest.TestCase):
    def test_quoted_tokens(self):
        tree = a02.parse_sexpr(r'(x ")" "(" (y "기판 \"A\" \\ (x);" -1.25))')
        self.assertEqual(tree, ["x", ")", "(", ["y", '기판 "A" \\ (x);', "-1.25"]])

    def test_bad_expressions(self):
        for text in ['(', ')', '("oops)', '(a)(b)', 'a', '() extra']:
            with self.subTest(text=text), self.assertRaises(ValueError):
                a02.parse_sexpr(text)

    def test_reference_versions_and_footprint_property(self):
        new = footprint("R4", '(property "Footprint" "R_1005Metric")')
        old = footprint("R7", '(descr "0402 (inch)")', at="-4.25 0", legacy=True)
        data = report(new, old)
        self.assertEqual(data["count_0402"], 2)
        row, = data["closest_passing"]
        self.assertEqual((row["ref_0402"], row["other_ref"]), ("R4", "R7"))

    def test_all_0402_excludes_non_components_and_metric_0402(self):
        parts = [footprint(ref, name=name) for ref, name in
                 [("C1", "C_0402"), ("FB1", "Bead_1005Metric"), ("R2", "R_01005_0402Metric"),
                  ("TP1", "TestPoint_0402"), ("FID1", "Fiducial_0402"), ("H1", "MountingHole_0402")]]
        self.assertEqual(report(*parts)["count_0402"], 0)
        self.assertEqual(report(*parts, all_0402=True)["count_0402"], 2)


class MeasurementTests(unittest.TestCase):
    def test_threshold_and_no_duplicate_or_self_pairs(self):
        self.assertEqual(report(resistor())["checked_pairs"], 0)
        for gap in (1.49, 1.50, 1.51):
            with self.subTest(gap=gap):
                data = report(resistor(), resistor("R2", 1.50 + gap))
                self.assertEqual(data["checked_pairs"], 1)
                self.assertEqual(data["violation_count"], int(gap < 1.50))
                row, = data["violations"] + data["closest_passing"]
                self.assertAlmostEqual(row["distance_mm"], gap)
                self.assertAlmostEqual(math.dist(row["point_a_xy"], row["point_b_xy"]), gap)
                self.assertAlmostEqual(row["point_a_xy"][0], .75)
                self.assertAlmostEqual(row["deficit_mm"], max(0., 1.5 - gap))

    def test_rotated_resistors(self):
        for angle in (45, 90, 180):
            with self.subTest(angle=angle):
                offset = cmath.rect(3.01, -math.radians(angle))
                data = report(resistor(angle=angle), resistor("R2", offset.real, offset.imag, angle))
                row, = data["closest_passing"]
                self.assertAlmostEqual(row["distance_mm"], 1.51)
                self.assertAlmostEqual(data["worst_passing_margin_mm"], .01)

    def test_pad_rotation_and_back_coordinates(self):
        # Local (1,2) at +90 deg maps to (12,19) on either side. A 2 x .4 pad
        # with absolute zero angle has its left edge at X=11, even on B.Cu.
        for side in a02.SIDES:
            for angle, expected in [("", 2.25), (" 0", 2.25), (" 90", 3.05)]:
                with self.subTest(side=side, angle=angle):
                    pad = f'(pad "1" smd rect (at 1 2{angle}) (size 2 .4) (layers "{side}"))'
                    part = footprint("U1", pad, side=side, at="10 20 90")
                    row, = report(resistor(x=8, y=19, side=side), part)["closest_passing"]
                    self.assertAlmostEqual(row["distance_mm"], expected)

    def test_opposite_side_smd_and_through_hole(self):
        smd = report(resistor(), resistor("R2", side="B.Cu"))
        self.assertEqual((smd["checked_pairs"], smd["violation_count"]), (0, 0))
        back_body = '(fp_rect (start -10 -10) (end 10 10) (layer "B.Fab"))'
        tht = footprint("J1", back_body + '(pad "1" thru_hole circle (at 0 0) (size 1 1)'
                        ' (drill .6) (layers "*.Cu" "*.Mask"))', at="2.25 0", side="B.Cu")
        for side, expected in [("F.Cu", 1.), ("B.Cu", 0.)]:
            row, = report(resistor(side=side), tht)["violations"]
            self.assertEqual(row["layer"], side)
            self.assertAlmostEqual(row["distance_mm"], expected)

    def test_union_all_layers_nominal_body_and_silk_fallback(self):
        target = footprint("R1", '(fp_rect (start -.3 -.1) (end .3 .1) (layer "F.Fab"))',
                           name="R_0402")
        fab = '(fp_rect (start 2.5 -1) (end 3 1) (layer "F.Fab"))'
        court = '(fp_rect (start 1.95 -.5) (end 3 .5) (layer "F.CrtYd"))'
        silk = '(fp_circle (center 1.5 0) (end 1.7 0) (layer "F.SilkS"))'
        for items, options, gap in [(fab + court + silk, {}, 1.4),
                                    (fab + court + silk, {"body_layers": "F.Fab"}, 1.95),
                                    (court + silk, {}, .75)]:
            with self.subTest(gap=gap):
                data = report(target, footprint("U1", items), **options)
                row, = data["closest_passing"] + data["violations"]
                self.assertAlmostEqual(row["distance_mm"], gap)

    def test_polygon_stroke_and_closed_line_arc_containment(self):
        polygon = '(fp_poly (pts (xy 2 0) (xy 4 -1) (xy 4 1)) (stroke (width .2)) (layer "F.Fab"))'
        row, = report(resistor(), footprint("U1", polygon))["violations"]
        self.assertAlmostEqual(row["distance_mm"], 1.15)
        arch = '(fp_arc (start -5 0) (mid 0 -5) (end 5 0) (layer "F.Fab"))'
        base = '(fp_line (start -5 0) (end 5 0) (layer "F.Fab"))'
        data = report(resistor(y=-2), footprint("J1", base + arch))
        self.assertEqual(data["violations"][0]["distance_mm"], 0.)

    def test_dnp_lands_and_population(self):
        part = footprint("R2", '(attr smd dnp) (pad "1" smd circle (at 0 0) (size .4 .4)'
                         ' (layers "F.Cu"))', name="R_0402", at="2.45 0")
        bare = report(resistor(), part)
        row, = bare["closest_passing"]
        self.assertEqual((bare["count_0402"], bare["dnp_refs"], row["other_dnp"]), (1, ["R2"], True))
        self.assertAlmostEqual(row["distance_mm"], 1.50)
        fitted = report(resistor(), part, include_dnp=True)
        self.assertEqual(fitted["count_0402"], 2)
        self.assertAlmostEqual(fitted["violations"][0]["distance_mm"], 1.15)

    def test_mounting_hole_tag_and_exclusion(self):
        hole = footprint("H1", '(fp_circle (center 0 0) (end 2 0) (layer "F.CrtYd"))',
                         name="MountingHole:M3", at="3.5 0")
        row, = report(resistor(), hole)["violations"]
        self.assertTrue(row["mounting_hole"])
        self.assertAlmostEqual(row["distance_mm"], .75)
        self.assertEqual(report(resistor(), hole, ignore_mounting_holes=True)["checked_pairs"], 0)

    def test_passing_order_and_limit(self):
        parts = [resistor(), resistor("R2", 3.1), resistor("R3", 8)]
        data = report(*parts, top_n=2)
        self.assertEqual(data["checked_pairs"], 3)
        self.assertEqual(len(data["closest_passing"]), 2)
        self.assertAlmostEqual(data["closest_passing"][1]["distance_mm"], 3.4)
        self.assertAlmostEqual(report(*parts, top_n=0)["worst_passing_margin_mm"], .1)


class GeometryTests(unittest.TestCase):
    def test_concave_body_keeps_recess(self):
        points = "(xy 0 0)(xy 6 0)(xy 6 6)(xy 4 6)(xy 4 2)(xy 0 2)"
        item = a02.parse_sexpr(f'(fp_poly (pts {points}) (layer "F.Fab"))')
        poly, = a02.graphic_geometry([item], lambda p: p, body=True)
        self.assertAlmostEqual(a02.shape_distance(poly, a02.disk(2+4j, .5))[0], 1.5)

    def test_custom_copper_outline_and_chamfer(self):
        custom = a02.parse_sexpr('(pad "1" smd custom (at 0 0) (size .1 .1)'
                                 ' (primitives (gr_circle (center 4 0) (end 5 0) (width .2) (fill no))))')
        parts = a02.pad_geometry(custom, lambda p: p, "F.Cu")
        self.assertAlmostEqual(a02.union_distance(parts, [a02.disk(4, 0)])[0], .9)
        chamfer = a02.parse_sexpr('(pad "1" smd roundrect (at 0 0) (size 2 2) (roundrect_rratio .1)'
                                  ' (chamfer_ratio .25) (chamfer top_left))')
        shape, = a02.pad_geometry(chamfer, lambda p: p, "F.Cu")
        for p, expected in [(-1-1j, .5 / math.sqrt(2)), (1+1j, .2 * (math.sqrt(2) - 1))]:
            self.assertAlmostEqual(a02.shape_distance(shape, a02.disk(p, 0))[0], expected)

    def test_unhandled_body_geometry_reports_the_component(self):
        curve = '(fp_curve (pts (xy 0 0) (xy 1 0) (xy 2 1) (xy 2 2)) (layer "F.Fab"))'
        with self.assertRaisesRegex(ValueError, "U1.*fp_curve"):
            report(resistor(), footprint("U1", curve))

    def test_arc_interior_against_line_and_arc(self):
        # A rotated direction ensures the closest points are not quadrant endpoints.
        axis = cmath.rect(1, .31)
        def arc(center, direction):
            points = [center + direction * cmath.rect(1, a) for a in (-.6, 0, .6)]
            return a02.Shape(a02.arc_edges(*points), .05)

        first = arc(0j, axis)
        line = a02.Shape([a02.Edge(axis * (2 - 1j), axis * (2 + 1j))], .1)
        for other, gap in [(line, .85), (arc(3 * axis, -axis), .90),
                           (arc(1.9 * axis, -axis), 0.)]:
            distance, p, q = a02.shape_distance(first, other)
            self.assertAlmostEqual(distance, gap)
            self.assertAlmostEqual(abs(p - q), gap)

    def test_rounded_pad_diagonal_and_stack_override(self):
        # AABB corners differ from the roundrect boundary on the diagonal.
        pad = '(pad "1" thru_hole roundrect (at 0 0) (size 2 2) (layers "*.Cu") (roundrect_rratio .25)'
        pad += ' (padstack (mode front_inner_back) (layer "B.Cu" (shape oval) (size 4 1))))'
        node = a02.parse_sexpr(pad)
        for side, point, gap in [("F.Cu", 2+2j, 1.5 * math.sqrt(2) - .5), ("B.Cu", 3+0j, 1.)]:
            shape, = a02.pad_geometry(node, lambda p: p, side)
            self.assertAlmostEqual(a02.shape_distance(shape, a02.disk(point, 0))[0], gap)


class CliTests(unittest.TestCase):
    def test_exit_codes_and_json_schema(self):
        with tempfile.TemporaryDirectory(dir=SCRIPTS) as folder:
            board = Path(folder) / "test board.kicad_pcb"
            output = Path(folder) / "report.json"
            cmd = [sys.executable, str(SCRIPTS / "check_a02_clearance.py"), str(board)]
            for x, code, key in [(3.01, 0, "closest_passing"), (2.99, 1, "violations")]:
                board.write_text(f'(kicad_pcb {resistor()} {resistor("R2", x)})', encoding="utf-8")
                run = subprocess.run(cmd + ["--json", str(output)], capture_output=True)
                self.assertEqual(run.returncode, code, run.stderr)
                self.assertIn(b"R2", run.stdout)
                data = json.loads(output.read_text(encoding="utf-8"))
                self.assertEqual((data["schema_version"], data["units"], data["checked_pairs"]), (1, "mm", 1))
                row, = data[key]
                self.assertTrue({"ref_0402", "other_ref", "layer", "distance_mm", "deficit_mm",
                                 "point_a_xy", "point_b_xy"} <= row.keys())
            for args in [["--min-clearance", "nan"], ["--top-n", "-1"], ["--json", str(board)]]:
                self.assertEqual(subprocess.run(cmd + args, capture_output=True).returncode, 2)
            for invalid in ['(kicad_pcb', '(wrong)', '(kicad_pcb (footprint "broken"))']:
                board.write_text(invalid, encoding="utf-8")
                self.assertEqual(subprocess.run(cmd, capture_output=True).returncode, 2)


if __name__ == "__main__":
    unittest.main()
