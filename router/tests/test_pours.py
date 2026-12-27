#!/usr/bin/env python3
"""Pours and --update on a small two-layer board made here, run with KiCad's Python. GND is a pour on both layers; a
ring of tracks cuts one GND pad off on the front, another one stands where the front has no pour.

  1. without `stitch` the cut-off pads must be reported as open, although the router has nothing left to route;
  2. `rules`, `widen` and a clearance between two nets by name reach the router;
  3. with `stitch` every GND pad hangs on the main area and KiCad's DRC finds nothing unconnected;
  4. --update on that result changes no copper;
  5. a net renamed, a pad moved to another net and a track too close to a pad: only what is concerned is routed again.

usage: <KiCad python> test_pours.py <work dir> [--bin sxroute]
"""
import json
import math
import os
import shutil
import subprocess
import sys

import pcbnew
from test_adapter import ADAPTER, F, V, shape

sys.path.insert(0, os.path.dirname(ADAPTER))
from update import settle  # noqa: E402

BIN = ["--bin", sys.argv[sys.argv.index("--bin") + 1]] if "--bin" in sys.argv else []
checks = []


def check(what, good):
    checks.append(good)
    print("PASS" if good else "FAIL", what, flush=True)


def net(b, name):
    n = b.FindNet(name)
    if not n or n.GetNetname() != name:
        n = pcbnew.NETINFO_ITEM(b, name)
        b.Add(n)
    return n


def pad(b, ref, x, y, name, size=0.8):
    f = pcbnew.FOOTPRINT(b)
    f.SetReference(ref)
    f.SetPosition(V(x, y))
    p = pcbnew.PAD(f)
    p.SetNumber("1")
    p.SetShape(pcbnew.PAD_SHAPE_RECTANGLE)
    p.SetSize(V(size, size))
    p.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
    p.SetLayerSet(p.SMDMask())
    p.SetNet(net(b, name))
    p.SetPosition(f.GetPosition())
    f.Add(p)
    b.Add(f)


def track(b, name, p, q, locked=True):
    t = pcbnew.PCB_TRACK(b)
    t.SetStart(V(*p))
    t.SetEnd(V(*q))
    t.SetWidth(F(0.2))
    t.SetLayer(pcbnew.F_Cu)
    t.SetNet(net(b, name))
    t.SetLocked(locked)
    b.Add(t)


def make(path):
    b = pcbnew.NewBoard(path)
    pts = [(0, 0), (30, 0), (30, 20), (0, 20)]
    for p, q in zip(pts, pts[1:] + pts[:1]):
        shape(b, pcbnew.SHAPE_T_SEGMENT, pcbnew.Edge_Cuts, p, q, 0.1)
    for ref, x, y, n in (("G1", 3, 3, "GND"), ("G2", 27, 17, "GND"), ("G3", 15, 10, "GND"), ("G4", 3, 17, "GND"),
                         ("A1", 5, 6, "SIG_A"), ("A2", 25, 6, "SIG_A"), ("B1", 5, 14, "SIG_B"), ("B2", 25, 14, "SIG_B"),
                         ("C1", 8, 3, "SIG_C"), ("C2", 22, 17, "SIG_C"), ("R1", 12, 7, "RING"), ("R2", 18, 13, "RING")):
        pad(b, ref, x, y, n)
    ring = [(12, 7), (18, 7), (18, 13), (12, 13), (12, 7)]
    for p, q in zip(ring, ring[1:]):
        track(b, "RING", p, q)
    # around G4 no pour is allowed on the front
    z = pcbnew.ZONE(b)
    z.SetIsRuleArea(True)
    z.SetLayer(pcbnew.F_Cu)
    z.SetDoNotAllowZoneFills(True)
    z.SetDoNotAllowTracks(False)
    z.SetDoNotAllowVias(False)
    z.SetDoNotAllowPads(False)
    z.SetDoNotAllowFootprints(False)
    z.Outline().NewOutline()
    for x, y in ((1, 15), (5, 15), (5, 19), (1, 19)):
        z.Outline().Append(F(x), F(y))
    b.Add(z)
    for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
        z = pcbnew.ZONE(b)
        z.SetLayer(layer)
        z.SetNet(net(b, "GND"))
        o = z.Outline()
        o.NewOutline()
        for x, y in ((0.5, 0.5), (29.5, 0.5), (29.5, 19.5), (0.5, 19.5)):
            o.Append(F(x), F(y))
        z.SetLocalClearance(F(0.3))
        z.SetMinThickness(F(0.25))
        b.Add(z)
    b.Save(path)
    pcbnew.GetSettingsManager().SaveProject()


def route(src, dst, prefs, *args):
    with open(os.path.join(os.path.dirname(src), "router.json"), "w") as fh:
        json.dump(prefs, fh)
    r = subprocess.run([sys.executable, ADAPTER, src, dst, "--retries", "0", *BIN, *args], capture_output=True, text=True)
    if r.returncode:
        sys.exit(f"adapter failed\n{r.stdout[-3000:]}{r.stderr[-3000:]}")
    with open(os.path.splitext(dst)[0] + ".out.json") as fh:
        return json.load(fh), r.stdout


def drc(path):
    cli = shutil.which("kicad-cli") or "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli"
    rep = os.path.splitext(path)[0] + ".drc.json"
    subprocess.run([cli, "pcb", "drc", "--severity-error", "--refill-zones", "--format", "json", "-o", rep, path], capture_output=True, text=True)
    with open(rep) as fh:
        d = json.load(fh)
    return [v["type"] for v in d["violations"] if not v["type"].startswith("lib_")], d["unconnected_items"]


def copper(path):
    b = pcbnew.LoadBoard(path)
    return {(t.m_Uuid.AsString(), t.GetNetname(), t.GetLayer(), t.GetStart().x, t.GetStart().y, t.GetEnd().x, t.GetEnd().y) for t in b.GetTracks()}


def main():
    work = os.path.abspath(sys.argv[1])
    os.makedirs(work, exist_ok=True)
    src, plain, good = (os.path.join(work, n + ".kicad_pcb") for n in ("board", "plain", "good"))
    make(src)
    o, log = route(src, plain, {})
    check(f"without stitch: cut-off GND pads reported ({len(o['open_pour'])})", not o["unrouted"] and len(o["open_pour"]) >= 1 and "OPEN" in log)
    # rules, wider tracks and a clearance between two nets by name, from router.json and .kicad_dru
    ruled = os.path.join(work, "ruled.kicad_pcb")
    dru = os.path.splitext(src)[0] + ".kicad_dru"
    with open(dru, "w") as fh:
        fh.write("(version 1)\n(rule apart (constraint clearance (min 1.5mm)) (condition \"A.NetName == 'SIG_A' && B.NetName == 'RI*'\"))\n"
                 "(rule odd (constraint clearance (min 1mm)) (condition \"A.Layer == 'In1.Cu'\"))\n")
    o, log = route(src, ruled, {"rules": [{"pads": ["G1.1", "G4.1"], "layers": ["F.Cu"], "max_vias": 0, "max_length": 16}, {"net": "SIG_C", "max_vias": 0},
                                          {"pads": ["B1.1", "B2.1"], "max_length": 5}], "widen": {"nets": ["SIG_A"], "max": 1.0}})
    r = o["rules"]
    check(f"rules: {[(q['net'], q['ok'], q['why']) for q in r]}", [q["ok"] for q in r] == [True, True, False])
    check("a rule that cannot be kept leaves the net open and says why", any(u[0] == "SIG_B" for u in o["unrouted"]) and "NOT MET" in log)
    check("widened track", max(s["width"] for s in o["segments"] if s["net"] == "SIG_A") == 1.0)
    far = [math.hypot(max(12 - x, x - 18, 0), max(7 - y, y - 13, 0)) - 0.1 - s["width"] / 2 for s in o["segments"] if s["net"] == "SIG_A" and s["layer"] == "F.Cu"
           for k in range(101) for x, y in [[s["a"][i] + (s["b"][i] - s["a"][i]) * k / 100 for i in (0, 1)]]]
    check(f"clearance between two nets by name: {min(far, default=9):.2f} mm", min(far, default=9) >= 1.5 - 0.01)
    check("ignored rule is named", "rule 'odd' is ignored" in log)
    os.remove(dru)

    st = {"stitch": {"nets": ["GND"], "pitch": 5, "vias": [[0.5, 0.3]]}}
    o, log = route(src, good, st)
    check(f"with stitch: {o['stitch_vias']} vias, open {o['open_pour']}", not o["unrouted"] and not o["open_pour"] and o["stitch_vias"] > 5)
    errs, unc = drc(good)
    check(f"DRC: {errs}, {len(unc)} unconnected", not errs and not unc)
    b = pcbnew.LoadBoard(good)
    check("a track joins the pad without a pour", any(s["net"] == "GND" for s in o["segments"]))
    check("the zones delete islands again", all(z.GetIslandRemovalMode() == pcbnew.ISLAND_REMOVAL_MODE_ALWAYS for z in b.Zones() if not z.GetIsRuleArea()))

    same = os.path.join(work, "same.kicad_pcb")
    o, log = route(good, same, st, "--update")
    check("--update without a change: the same copper", copper(good) == copper(same) and not o["segments"] and not o["vias"])

    # in memory, before KiCad has renamed anything itself
    b = pcbnew.LoadBoard(good)
    for f in b.GetFootprints():
        if f.GetReference() in ("A1", "A2"):
            list(f.Pads())[0].SetNet(net(b, "NEW"))
    n = len(list(b.GetTracks()))
    freed, renamed, warn = settle(b)
    check(f"settle: tracks take the new name {renamed}", not freed and not warn and [r[:2] for r in renamed] == [("SIG_A", "NEW")] and len(list(b.GetTracks())) == n)

    # SIG_A renamed at its pads, B2 now belongs to SIG_C, a track of SIG_C too close to A1
    b = pcbnew.LoadBoard(good)
    at = {f.GetReference(): list(f.Pads())[0] for f in b.GetFootprints()}
    for ref, n in (("A1", "NEW"), ("A2", "NEW"), ("B2", "SIG_C")):
        at[ref].SetNet(net(b, n))
    track(b, "SIG_C", (8, 3), (5.55, 5.45), locked=False)
    changed, after = os.path.join(work, "changed.kicad_pcb"), os.path.join(work, "after.kicad_pcb")
    b.Save(changed)
    shutil.copy(os.path.splitext(good)[0] + ".kicad_pro", os.path.splitext(changed)[0] + ".kicad_pro")
    o, log = route(changed, after, st, "--update")
    with open(os.path.join(work, "after.update.json")) as fh:
        up = json.load(fh)
    old, new = copper(changed), copper(after)
    # (KiCad may already have renamed the tracks when it loaded or saved the board)
    a_old = {(c[0], *c[2:]) for c in copper(good) if c[1] == "SIG_A"}
    check("renamed net keeps its tracks", a_old and a_old == {(c[0], *c[2:]) for c in new if c[1] == "NEW"})
    gone = {c for c in old if c[0] not in {x[0] for x in new}}
    check(f"released: only SIG_B and SIG_C ({len(gone)} pieces), one by the DRC", gone and {c[1] for c in gone} <= {"SIG_B", "SIG_C"}
          and len(gone) == len(up["released"]) and any(q["why"].startswith("DRC") for q in up["released"]))
    errs, unc = drc(after)
    check(f"after the change: open {o['unrouted']} {o['open_pour']}, DRC {errs}, {len(unc)} unconnected", not o["unrouted"] and not o["open_pour"] and not errs and not unc)
    sys.exit(0 if all(checks) else 1)


if __name__ == "__main__":
    main()
