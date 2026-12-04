# SPDX-License-Identifier: Apache-2.0
import io
import json
from pathlib import Path
import unittest
from unittest.mock import patch

import count_assembly as counter


BOARD = """(kicad_pcb
  (footprint "BMI088" (fp_text reference "J11")
    (pad "1" thru_hole circle (at 0 0) (layers "*.Cu"))
    (pad "TAB" thru_hole oval (at 1 0) (layers "*.Cu"))
    (pad "" np_thru_hole circle (at 2 0) (layers "*.Cu")))
  (footprint "Connector:GH" (property "Reference" "BOB1")
    (pad "MP" smd rect (at 1 1) (layers "F.Cu"))
    (pad "MP" smd rect (at 1.0 1) (layers "F.Cu"))
    (pad "MP" smd rect (at -1 1) (layers "F.Cu"))
    (pad "" smd rect (at 3 1) (layers "F.Paste")))
  (footprint "R_0402_1005Metric_Pad" (property "Reference" "R1"))
  (footprint "R_01005_0402Metric" (property "Reference" "R2"))
  (footprint "RN_0402_1005Metric" (property "Reference" "RN1"))
  (footprint "R_0402_1005Metric" (property "Reference" "R3") (attr smd dnp))
  (footprint "Module" (property "Reference" "U1") (dnp yes))
  (footprint "Logo" (property "Reference" "G1") (attr board_only))
  (footprint "Coupon" (property "Reference" "X1") (attr exclude_from_bom))
  (footprint "MountingHole:Hole" (property "Reference" "H1"))
  (footprint "TestPoint_Pad" (property "Reference" "TP1"))
  (footprint "Fiducial" (property "Reference" "FID1")))"""


class AssemblyTest(unittest.TestCase):
    def setUp(self):
        self.parts = counter.read_board(BOARD)

    def test_population(self):
        row = counter.report(self.parts, {"J11": 2, "BOB": 2}, [])
        self.assertEqual((row["mounted_refs"], row["physical_parts"]), (5, 7))
        self.assertEqual((row["tht"], row["smt"], row["joints"]), (2, 2, 4))
        self.assertEqual(row["dnp"], ["R3", "U1"])
        self.assertEqual([p["ref"] for p in row["excluded"]], ["G1", "X1", "H1", "TP1", "FID1"])
        self.assertEqual(row["imperial_0402_resistors"], 1)
        self.assertEqual(row["mounted_by_prefix"], {"J": 1, "BOB": 1, "R": 2, "RN": 1})

    def test_unknown_or_invalid_population(self):
        for pieces, dni in [({"J12": 2}, []), ({"J11": True}, []), ({}, ["J12"]), ({}, "J11")]:
            with self.subTest(pieces=pieces, dni=dni), self.assertRaises(ValueError):
                counter.report(self.parts, pieces, dni)

    def test_cli_variants_and_json(self):
        files = {"board": BOARD, "map": '{"J": 2, "BOB": 2}',
                 "variants": '{"1ch":["J11","BOB1"],"2ch":["BOB1"],"4ch":[]}'}
        argv = ["count", "board", "--multi-part-map", "map", "--multi-part", "J11=3",
                "--variant-file", "variants", "--compare-p25", "--json", "output"]
        with patch("sys.argv", argv), patch("sys.stdout", new_callable=io.StringIO) as stream, \
                patch.object(Path, "read_text", lambda p, **kw: files[p.name]), \
                patch.object(Path, "write_text", autospec=True) as write:
            counter.main()
        rows = json.loads(stream.getvalue())
        self.assertEqual(json.loads(write.call_args.args[1]), rows)
        for variant, expected in [("1ch", (3, 0, 127, 501)), ("2ch", (6, 2, 132, 517)),
                                  ("4ch", (8, 4, 142, 549))]:
            row = rows[variant]
            self.assertEqual((row["physical_parts"], row["joints"], row["p25"]["physical_parts"],
                              row["p25"]["joints"]), expected)
        self.assertEqual(rows["1ch"]["dnp_count"], 4)


if __name__ == "__main__":
    unittest.main()
