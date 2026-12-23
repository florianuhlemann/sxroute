#!/usr/bin/env python3
"""Adapter test on a small board made here, run with KiCad's Python: what the adapter reads from a KiCad project must
reach the router. The board has a notch in its outline (0.2 mm edge lines), net classes by wildcard, by direct
assignment and two on one net, a bare round hole and a bare slot beside straight nets, a filled copper drawing, a pair
with a one-pad member, and a router.json with one key and one typo. Routed, written back and checked with KiCad's DRC.

usage: <KiCad python> test_adapter.py <work dir> [--bin sxroute]
"""
import json
import math
import os
import shutil
import subprocess
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
ADAPTER = os.path.join(HERE, "..", "..", "kicad", "board_route.py")
F = pcbnew.FromMM


def V(x, y):
    return pcbnew.VECTOR2I(F(x), F(y))


def shape(b, kind, layer, p, q, width, filled=False):
    s = pcbnew.PCB_SHAPE(b)
    s.SetShape(kind)
    s.SetLayer(layer)
    s.SetStart(V(*p))
    s.SetEnd(V(*q))
    s.SetWidth(F(width))
    s.SetFilled(filled)
    b.Add(s)


def make(path):
    b = pcbnew.NewBoard(path)
    pts = [(0, 0), (30, 0), (30, 10), (20, 10), (20, 20), (30, 20), (30, 30), (0, 30)]
    for p, q in zip(pts, pts[1:] + pts[:1]):
        shape(b, pcbnew.SHAPE_T_SEGMENT, pcbnew.Edge_Cuts, p, q, 0.2)
    count = 0

    def pad(x, y, net=None, hole=None):
        nonlocal count
        count += 1
        f = pcbnew.FOOTPRINT(b)
        f.SetReference(f"P{count}")
        f.SetPosition(V(x, y))
        p = pcbnew.PAD(f)
        p.SetNumber("1")
        if hole:
            p.SetShape(pcbnew.PAD_SHAPE_CIRCLE if hole[0] == hole[1] else pcbnew.PAD_SHAPE_OVAL)
            p.SetSize(V(*hole))
            p.SetDrillShape(pcbnew.PAD_DRILL_SHAPE_CIRCLE if hole[0] == hole[1] else pcbnew.PAD_DRILL_SHAPE_OBLONG)
            p.SetDrillSize(V(*hole))
            p.SetAttribute(pcbnew.PAD_ATTRIB_NPTH)
            p.SetLayerSet(p.UnplatedHoleMask())
        else:
            p.SetShape(pcbnew.PAD_SHAPE_RECTANGLE)
            p.SetSize(V(0.8, 0.8))
            p.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
            p.SetLayerSet(p.SMDMask())
            n = b.FindNet(net)
            if not n or n.GetNetname() != net:
                n = pcbnew.NETINFO_ITEM(b, net)
                b.Add(n)
            p.SetNet(n)
        p.SetPosition(f.GetPosition())
        f.Add(p)
        b.Add(f)
    for net, *at in (("BUS", (27, 5), (27, 25)), ("+5V", (3, 3), (10, 3)), ("+3V3", (3, 6), (10, 6)), ("ASG", (3, 27), (10, 27)),
                     ("SIG", (3, 12), (15, 12)), ("SLOT", (3, 15.5), (15, 15.5)), ("TXT", (3, 20), (15, 20)),
                     ("USB_P", (5, 24)), ("USB_N", (8, 24), (12, 24))):
        for x, y in at:
            pad(x, y, net)
    pad(9, 12.55, hole=(1.0, 1.0))
    pad(9, 16.05, hole=(2.0, 1.0))
    shape(b, pcbnew.SHAPE_T_RECTANGLE, pcbnew.F_Cu, (8, 18), (10, 22), 0.1, filled=True)
    b.Save(path)


def set_rules(path):
    """net classes, their patterns and the hole rule into the project KiCad has just written"""
    pro = os.path.splitext(path)[0] + ".kicad_pro"
    with open(pro) as fh:
        d = json.load(fh)
    d["board"]["design_settings"]["rules"].update(min_hole_clearance=0.4, min_copper_edge_clearance=0.5)
    ns = d["net_settings"]
    base = ns["classes"][0]
    ns["classes"] = [base, dict(base, name="Power", track_width=0.6, priority=0), dict(base, name="Wide", track_width=0.4, priority=1)]
    ns["netclass_patterns"] = [{"pattern": p, "netclass": c} for p, c in (("+*", "Power"), ("+3*", "Wide"), ("B?S", "Wide"))]
    ns["netclass_assignments"] = {"ASG": ["Power"]}
    with open(pro, "w") as fh:
        json.dump(d, fh)


def main():
    work = os.path.abspath(sys.argv[1])
    more = ["--bin", sys.argv[sys.argv.index("--bin") + 1]] if "--bin" in sys.argv else []
    os.makedirs(work, exist_ok=True)
    src, out = os.path.join(work, "board.kicad_pcb"), os.path.join(work, "routed.kicad_pcb")
    make(src)
    pcbnew.GetSettingsManager().SaveProject()
    set_rules(src)
    with open(os.path.join(work, "router.json"), "w") as fh:
        json.dump({"pref_clearance": 0.3, "prefered_layers": 1}, fh)
    r = subprocess.run([sys.executable, ADAPTER, src, out, "--retries", "0"] + more, capture_output=True, text=True)
    if r.returncode:
        sys.exit(f"adapter failed\n{r.stdout[-2000:]}{r.stderr[-3000:]}")
    with open(os.path.join(work, "routed.out.json")) as fh:
        res = json.load(fh)
    segs = {}
    for s in res["segments"]:
        segs.setdefault(s["net"], []).append(s)
    checks = [(f"{net} is {want} mm wide", {s["width"] for s in segs.get(net, [])} == {want})
              for net, want in (("+5V", 0.6), ("+3V3", 0.6), ("ASG", 0.6), ("BUS", 0.4), ("SIG", 0.2))]
    checks.append(("every pad connected", not res["unrouted"]))
    # KiCad's DRC does not report a track across a drawing without a net: measured here
    near = [s for s in segs.get("TXT", []) if s["layer"] == "F.Cu" for k in range(201)
            for x, y in [[s["a"][i] + (s["b"][i] - s["a"][i]) * k / 200 for i in (0, 1)]]
            if math.hypot(max(7.95 - x, x - 10.05, 0), max(17.95 - y, y - 22.05, 0)) < 0.3 - 0.01]
    checks.append(("TXT goes around the copper drawing", not near))
    checks.append(("typo in router.json is named", "prefered_layers" in r.stdout))
    cli = shutil.which("kicad-cli") or "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli"
    rep = os.path.join(work, "drc.json")
    subprocess.run([cli, "pcb", "drc", "--severity-error", "--format", "json", "-o", rep, out], capture_output=True, text=True)
    with open(rep) as fh:
        drc = json.load(fh)
    # the test footprints are in no library
    errs = [f"{v['type']}: {v['description']}" for v in drc["violations"] if not v["type"].startswith("lib_")]
    checks.append((f"DRC without errors {errs}", not errs and not drc["unconnected_items"]))
    for what, good in checks:
        print("PASS" if good else "FAIL", what)
    sys.exit(0 if all(good for _, good in checks) else 1)


if __name__ == "__main__":
    main()
