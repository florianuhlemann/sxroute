#!/usr/bin/env python3
"""Tests of the Python side that need neither KiCad nor the router binary: rule reader, router.json, variant runner.
usage: python3 kicad/tests/test_python.py"""
import contextlib
import io
import json
import os
import sys
import tempfile
import unittest
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import project_rules as PR  # noqa: E402
import variants as V  # noqa: E402

CLASS = {"name": "Default", "track_width": 0.2, "clearance": 0.15, "via_diameter": 0.6, "via_drill": 0.3,
         "diff_pair_width": 0.2, "diff_pair_gap": 0.2}
BOARD = {"min_clearance": 0.1, "min_copper_edge_clearance": 0.3, "min_hole_clearance": 0.25, "min_hole_to_hole": 0.25,
         "min_track_width": 0.1, "min_via_diameter": 0.4, "min_through_hole_diameter": 0.2, "min_via_annular_width": 0.1}


def project(folder, dru="", prefs=None, classes=()):
    """a project without a board -> path of the board it would belong to"""
    base = os.path.join(folder, "b")
    with open(base + ".kicad_pro", "w") as fh:
        json.dump({"net_settings": {"classes": [CLASS, *classes]}, "board": {"design_settings": {"rules": BOARD}}}, fh)
    with open(base + ".kicad_dru", "w") as fh:
        fh.write("(version 1)\n" + dru)
    if prefs is not None:
        with open(os.path.join(folder, "router.json"), "w") as fh:
            json.dump(prefs, fh)
    return base + ".kicad_pcb"


class Rules(unittest.TestCase):
    def load(self, **kw):
        with tempfile.TemporaryDirectory() as t:
            return PR.load(project(t, **kw))

    def test_units(self):
        self.assertEqual([PR.mm(v) for v in ("0.2mm", "0.2", "10mil", "0.1in", "50um", "2deg", "x")],
                         [0.2, 0.2, 0.254, 2.54, 0.05, None, None])

    def test_partial_router_json_keeps_defaults(self):
        r = self.load(prefs={"pref_clearance": 0.5, "typo": 1, "_note": "x", "variants": {"score": {"via": 9}}})
        self.assertEqual(r["prefs"]["pref_clearance"], 0.5)
        self.assertEqual(r["prefs"]["unrouted_nets"], ["GND"])
        self.assertEqual((r["prefs"]["variants"]["score"]["via"], r["prefs"]["variants"]["score"]["open"]), (9, 1000))
        self.assertEqual([k for k, why in r["ignored"] if "unknown key" in why], ["typo"])

    def test_class_without_a_value_takes_the_default(self):
        r = self.load(classes=[{"name": "Thin", "track_width": 0.12, "clearance": None}])
        self.assertEqual((r["classes"]["Thin"]["width"], r["classes"]["Thin"]["clearance"]), (0.12, 0.15))

    def test_stricter_distance_wins(self):
        r = self.load(dru='(rule a (constraint clearance (min 0.2mm)))\n(rule b (constraint edge_clearance (min 0.1mm)))')
        self.assertEqual((r["global"]["clearance"], r["global"]["edge_clearance"]), (0.2, 0.3))

    def test_conditions_on_nets(self):
        x, y = ("SW_PH", ["Power"]), ("/SENSE1", ["Sense", "Default"])
        for cond, want in (("A.NetName == '*_ph' && (B.NetName == '/SENSE1' || B.NetName == '/SENSE2')", True), ("A.NetName == 'SW_PH'", True),
                           ("A.NetClass != 'Power'", False), ("!(A.NetClass == 'Power') || B.NetClass == 'Default'", True),
                           ("A.hasNetclass('Power') && B.hasNetclass('X')", False), ("'SW_??' == A.NetName", True), ("A.NetName == 'SW[_]PH'", False)):
            self.assertEqual(PR.net_condition(cond)[0](x, y), want, cond)
        for cond in ("", "A.Type == 'Via'", "A.NetName ==", "A.NetName == 'x' &&", "(A.NetName == 'x'", "A.NetName == B.NetName", "A.NetName == 'x' B"):
            self.assertIsNone(PR.net_condition(cond), cond)

    def test_rules_with_net_names(self):
        r = self.load(dru="(rule hv (constraint clearance (min 0.6mm)) (condition \"A.NetName == '/HV*'\"))"
                          "(rule wide (constraint track_width (min 0.5mm)) (condition \"A.NetName == '/HV1'\"))"
                          "(rule apart (constraint clearance (min 1mm)) (condition \"A.NetName == 'S?' && B.NetName == 'S?'\"))"
                          "(rule odd (constraint clearance (min 1mm)) (condition \"A.Layer == 'F.Cu'\"))")
        vals = {"width": 0.2, "clearance": 0.15}
        PR.assign_nets(r, {n: (["Default"], vals) for n in ("/HV1", "/HV2", "S1", "S2", "S3", "X")})
        self.assertEqual([(r["nets"][n]["clearance"], r["nets"][n]["width"]) for n in ("/HV1", "/HV2", "X")], [(0.6, 0.5), (0.6, 0.2), (0.15, 0.2)])
        got = PR.between_nets(r, sorted(r["nets"]))
        pairs = sorted(tuple(sorted((a, b))) for q in got for a in q["a"] for b in q["b"])
        self.assertEqual((pairs, {q["min"] for q in got}), ([("S1", "S2"), ("S1", "S3"), ("S2", "S3")], {1.0}))
        self.assertEqual([n for n, _ in r["ignored"]], ["odd"])

    def test_class_minimum_reaches_every_net_of_the_class(self):
        r = self.load(dru="(rule a (constraint clearance (min 0.4mm)) (condition \"A.NetClass == 'HV'\"))", classes=[dict(CLASS, name="HV")])
        vals = {"width": 0.6, "clearance": 0.15}
        PR.assign_nets(r, {"X": (["Power", "HV"], vals), "Y": (["Power"], vals)})
        self.assertEqual((PR.net_rule(r, "X")["clearance"], PR.net_rule(r, "Y")["clearance"]), (0.4, 0.15))
        self.assertEqual(PR.net_rule(r, "unknown")["names"], ["Default"])

    def test_hole_to_edge_widens_the_edge_clearance(self):
        rule = "(rule a (constraint physical_hole_clearance (min %s)) (condition \"B.Layer == 'Edge.Cuts'\"))"
        self.assertAlmostEqual(self.load(dru=rule % "0.6mm")["global"]["edge_clearance"], 0.45)      # 0.6 - ring 0.15
        self.assertAlmostEqual(self.load(dru=rule % "0.4mm")["global"]["edge_clearance"], 0.3)

    def test_rules_not_understood_are_listed(self):
        r = self.load(dru="(rule inner (constraint track_width (min 0.3mm)) (condition \"A.Layer == 'In1.Cu'\"))")
        self.assertEqual([n for n, _ in r["ignored"]], ["inner"])
        self.assertIn("In1.Cu", r["ignored"][0][1])

    def test_pairs(self):
        self.assertEqual(PR.pairs(["D_P", "D_N", "CLK", "X+", "X-", "STOP"]), [("D_P", "D_N"), ("X+", "X-")])


def result(**kw):
    seg = {"net": "A", "layer": "Bottom", "width": 0.2, "a": [0, 0], "b": [10, 0]}
    return dict({"segments": [seg], "vias": [], "unrouted": [], "conflicts": 0, "length": 10.0, "pairs": []}, **kw)


class Variants(unittest.TestCase):
    def test_bottom_layer_by_position_not_by_name(self):
        self.assertEqual(V.bcu_runs(result(), "Bottom"), (10.0, 10.0))
        self.assertEqual(V.bcu_runs(result(), "Top"), (0, 0.0))

    def test_open_pair_costs(self):
        pr = {"p": "A", "n": "B", "len_p": -1.0, "len_n": -1.0, "skew": None}
        self.assertEqual(V.score(result(pairs=[pr]), {}, "Bottom")[1]["skew"], 1)

    def test_similarity(self):
        a = V.fingerprint(result())
        self.assertEqual((V.similarity(a, a), V.similarity(a, set())), (1.0, 0.0))

    def test_all_variants_fail(self):
        with tempfile.TemporaryDirectory() as t:
            inp = os.path.join(t, "in.json")
            with open(inp, "w") as fh:
                json.dump({"nets": [], "pads": [], "layers": ["F.Cu"]}, fh)
            argv = ["variants.py", inp, os.path.join(t, "out"), "--pop", "2", "--gens", "2", "--bin", sys.executable]
            fail = mock.Mock(returncode=2, stdout="", stderr="sxroute: input: no such thing")
            with mock.patch.object(sys, "argv", argv), mock.patch.object(V.subprocess, "run", return_value=fail), \
                    contextlib.redirect_stdout(io.StringIO()), self.assertRaises(SystemExit) as e:
                V.main()
        self.assertIn("no such thing", str(e.exception))


if __name__ == "__main__":
    unittest.main()
