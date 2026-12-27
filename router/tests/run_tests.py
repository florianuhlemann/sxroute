#!/usr/bin/env python3
"""sxroute feature tests.

Small boards built so that exactly one feature is needed; each case runs with the feature on and, as the negative
control, with it off (or with the opposite setting). Usage: run_tests.py [path to sxroute binary] [case ...]
"""
import concurrent.futures
import json
import math
import os
import random
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
args = [a for a in sys.argv[1:]]
BIN = args.pop(0) if args and os.path.exists(args[0]) else os.path.join(HERE, "..", "target", "release", "sxroute")
ONLY = set(args)


def pad(net, x, y, hw=0.15, hh=0.15, **kw):
    d = {"net": net, "x": x, "y": y, "hw": hw, "hh": hh, "shape": "rect", "layers": []}
    d.update(kw)
    return d


def wall(x0, y0, x1, y1):
    return pad(-1, (x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2, (y1 - y0) / 2)


def board(nets, pads, w=10.0, h=6.0, **kw):
    d = {"grid": 0.05, "outline": [0, 0, w, h], "edge_clearance": 0.3, "layers": ["F.Cu"], "nets": nets,
         "pads": pads, "iterations": 30, "verbose": True}
    d.update(kw)
    return d


def net(name, prio, pref=None):
    n = {"name": name, "width": 0.25, "clearance": 0.2, "priority": prio}
    if pref:
        n["pref_clearance"] = pref
    return n


# ------------------------------------------------------------------ geometry for independent checks

def d_pt_seg(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0 if L2 < 1e-12 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def d_seg_seg(a, b, c, d):
    def o(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    d1, d2, d3, d4 = o(a, b, c), o(a, b, d), o(c, d, a), o(c, d, b)
    if d1 * d2 < 0 and d3 * d4 < 0:
        return 0.0
    return min(d_pt_seg(a, c, d), d_pt_seg(b, c, d), d_pt_seg(c, a, b), d_pt_seg(d, a, b))


def inside(p, poly):
    c = False
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        if (a[1] > p[1]) != (b[1] > p[1]) and p[0] < a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]):
            c = not c
    return c


def d_seg_poly(a, b, poly):
    if inside(a, poly) or inside(b, poly):
        return 0.0
    return min(d_seg_seg(a, b, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))


def length(o, name=None):
    return sum(math.dist(g["a"], g["b"]) for g in o["segments"] if name is None or g["net"] == name)


def run(d, **flags):
    d = dict(d)
    d.update(flags)
    r = subprocess.run([BIN], input=json.dumps(d), capture_output=True, text=True)
    if r.returncode:
        return {"_rc": r.returncode, "_err": r.stderr}, r.stderr
    o = json.loads(r.stdout)
    o["_doubled"] = doubled(o)
    return o, r.stderr


def doubled(o):
    """copper that is in the output more than once (either direction)"""
    k = [(g["net"], g["layer"], *sorted((tuple(g["a"]), tuple(g["b"])))) for g in o["segments"]]
    k += [(v["net"], v["x"], v["y"]) for v in o["vias"]]
    return len(k) - len(set(k))


def summary(o):
    if "_rc" in o:
        return f"exit {o['_rc']}"
    return f"unrouted {len(o['unrouted'])} conflicts {o['conflicts']} len {o['length']:.2f}"


# ------------------------------------------------------------------ the original four cases

def two_channels():
    # A (first) takes the lower, narrow channel; B can only use that one, A could use the upper one
    walls = [wall(3.5, 0, 6.5, 1.9), wall(3.5, 2.7, 6.5, 4.4), wall(3.5, 5.2, 6.5, 6.0)]
    return board([net("A", 2), net("B", 1)], walls + [pad(0, 0.8, 3.3), pad(0, 9.2, 3.3), pad(1, 0.8, 1.0), pad(1, 9.2, 1.0)])


def one_wide_channel():
    # one channel for two tracks; A (generous preferred clearance) runs in its middle and must be shoved aside
    walls = [wall(3.5, 0, 6.5, 1.9), wall(3.5, 3.1, 6.5, 6.0)]
    return board([net("A", 2, pref=0.45), net("B", 1)], walls + [pad(0, 0.8, 3.6), pad(0, 9.2, 3.6), pad(1, 0.8, 1.0), pad(1, 9.2, 1.0)])


def pair_case():
    # a differential pair with turns, matched to 0.15 mm
    d = board([net("DP", 1), net("DN", 1)], [pad(0, 0.8, 1.0), pad(0, 9.2, 6.2), pad(1, 0.8, 1.6), pad(1, 9.2, 6.8),
                                          wall(4.0, 2.6, 5.0, 3.6)], w=10.0, h=8.0)
    d["pairs"] = [{"p": 0, "n": 1, "gap": 0.2, "max_skew": 0.15, "ends_p": [0, 1], "ends_n": [2, 3]}]
    return d


def check_basic(name):
    def chk(o1, e1, o0, e0):
        good = not o1["unrouted"] and o1["conflicts"] == 0 and len(o0["unrouted"]) > 0
        if name == "rip-up":
            good = good and "(kept)" in e1 and "ripped [\"A\"]" in e1
        if name == "shove":
            good = good and "shoved [\"A\"]" in e1 and "(kept)" in e1 and o1["stats"]["shoves"] >= 1
        return good, summary(o1), summary(o0)
    return chk


def check_pair(o1, e1, o0, e0):
    p = o1["pairs"][0]
    good = p["skew"] <= 0.15 and not o1["unrouted"] and o1["conflicts"] == 0
    s1 = summary(o1) + f" skew {p['skew']:.3f} bumps {p['bumps']}"
    s0 = summary(o0) + f" skew {abs(length(o0, 'DP') - length(o0, 'DN')):.3f}"
    return good, s1, s0


# ------------------------------------------------------------------ 1.1 fixed copper

def fixed_block():
    # one channel; a fixed segment of net A crosses it: B must stay unrouted, never pass through
    walls = [wall(3.5, 0, 6.5, 2.9), wall(3.5, 3.7, 6.5, 6.0)]
    d = board([net("B", 1), net("A", 1)], walls + [pad(0, 0.8, 3.3), pad(0, 9.2, 3.3)])
    d["fixed"] = {"segments": [{"net": 1, "layer": 0, "width": 0.25, "a": [5.0, 2.5], "b": [5.0, 4.1]}], "vias": []}
    return d


def check_fixed_block(o1, e1, o0, e0):
    f = ((5.0, 2.5), (5.0, 4.1))
    near = [g for g in o1["segments"] if d_seg_seg(g["a"], g["b"], *f) - 0.125 - g["width"] / 2 < 0.2 - 1e-4]
    good = len(o1["unrouted"]) == 1 and not near and o1["conflicts"] == 0 and not o0["unrouted"]
    return good, summary(o1) + f" too close {len(near)}", summary(o0)


def fixed_tree():
    # A's fixed copper already runs most of the way: only the gap is routed, starting from any cell of it
    d = board([net("A", 1)], [pad(0, 0.8, 1.0), pad(0, 9.2, 5.0)])
    d["fixed"] = {"segments": [{"net": 0, "layer": 0, "width": 0.25, "a": [0.8, 1.0], "b": [8.0, 1.0]},
                               {"net": 0, "layer": 0, "width": 0.25, "a": [8.0, 1.0], "b": [9.0, 2.0]}], "vias": []}
    return d


def check_fixed_tree(o1, e1, o0, e0):
    dup = [g for g in o1["segments"] if abs(g["a"][1] - 1.0) < 0.05 and abs(g["b"][1] - 1.0) < 0.05]
    good = not o1["unrouted"] and o1["conflicts"] == 0 and o1["length"] < 4.5 and not dup and o0["length"] > 8.0
    return good, summary(o1) + f" doubled {len(dup)}", summary(o0)


def roundtrip_board():
    # six two-pin nets on two layers that must cross; half of them are routed, then fixed
    pads = []
    nets = []
    for k in range(6):
        nets.append(net(f"N{k}", 1))
        y = 1.0 + k * 1.0
        if k % 2 == 0:
            pads += [pad(k, 0.8, y), pad(k, 11.2, 7.0 - y)]
        else:
            pads += [pad(k, 0.8 + k * 1.5, 0.8), pad(k, 0.8 + k * 1.5, 7.2)]
    return board(nets, pads, w=12.0, h=8.0, layers=["F.Cu", "B.Cu"], via={"dia": 0.6, "drill": 0.3, "cost": 1.5})


LOCK = ("N0", "N2", "N4")


def roundtrip_inputs():
    d = roundtrip_board()
    first, _ = run(d)
    assert "_rc" not in first and not first["unrouted"], ("first routing failed", first)
    idx = {n["name"]: i for i, n in enumerate(d["nets"])}
    li = {n: i for i, n in enumerate(d["layers"])}
    fx = {"segments": [{"net": idx[g["net"]], "layer": li[g["layer"]], "width": g["width"], "a": g["a"], "b": g["b"]}
                       for g in first["segments"] if g["net"] in LOCK],
          "vias": [{"net": idx[v["net"]], "x": v["x"], "y": v["y"], "dia": v["dia"], "drill": v["drill"]}
                   for v in first["vias"] if v["net"] in LOCK]}
    return d, fx


def check_roundtrip(fx):
    def chk(o1, e1, o0, e0):
        again = [g for g in o1["segments"] if g["net"] in LOCK] + [v for v in o1["vias"] if v["net"] in LOCK]
        # independent clearance check of the new copper against the fixed copper (same layer)
        names = ["N%d" % k for k in range(6)]
        bad = 0
        for g in o1["segments"]:
            for f in fx["segments"]:
                if names[f["net"]] != g["net"] and ["F.Cu", "B.Cu"][f["layer"]] == g["layer"]:
                    if d_seg_seg(g["a"], g["b"], f["a"], f["b"]) - g["width"] / 2 - f["width"] / 2 < 0.2 - 1e-4:
                        bad += 1
            for v in fx["vias"]:
                if names[v["net"]] != g["net"] and d_pt_seg((v["x"], v["y"]), g["a"], g["b"]) - g["width"] / 2 - v["dia"] / 2 < 0.2 - 1e-4:
                    bad += 1
        redo = [g for g in o0["segments"] if g["net"] in LOCK]
        good = not again and not bad and not o1["unrouted"] and o1["conflicts"] == 0 and len(redo) > 0
        return good, summary(o1) + f" locked re-emitted {len(again)} too close {bad}", summary(o0) + f" locked re-routed {len(redo)}"
    return chk


# ------------------------------------------------------------------ 1.2 kept zones

ZONE = [[3.0, 1.0], [7.0, 1.0], [7.0, 5.0], [3.0, 5.0]]


def zone_case():
    # pour of Z with both Z pads inside; S would take the short cut straight through it
    d = board([net("S", 1), net("Z", 1)], [pad(0, 0.8, 3.5), pad(0, 9.2, 3.5), pad(1, 3.5, 2.0), pad(1, 6.5, 2.0)])
    d["zones"] = [{"net": 1, "layer": 0, "outline": ZONE, "holes": [], "policy": "keep"}]
    return d


def check_zone(o1, e1, o0, e0):
    s1 = [g for g in o1["segments"] if g["net"] == "S"]
    close = [g for g in s1 if d_seg_poly(g["a"], g["b"], ZONE) - g["width"] / 2 < 0.2 - 1e-4]
    z1 = [g for g in o1["segments"] if g["net"] == "Z"]
    cut = [g for g in o0["segments"] if g["net"] == "S" and d_seg_poly(g["a"], g["b"], ZONE) < 1e-6]
    good = not o1["unrouted"] and o1["conflicts"] == 0 and s1 and not close and not z1 and cut
    return good, summary(o1) + f" S in pour {len(close)} Z tracks {len(z1)}", summary(o0) + f" S through pour {len(cut)}"


# ------------------------------------------------------------------ 1.3 polygon rule areas

L_AREA = [[2.0, 4.5], [7.0, 4.5], [7.0, 1.5], [8.0, 1.5], [8.0, 6.0], [2.0, 6.0]]


def poly_keepout():
    # an L-shaped rule area; the target pad sits inside its bounding box but outside the L
    d = board([net("A", 1)], [pad(0, 0.8, 2.5), pad(0, 6.0, 2.5)])
    d["keepouts"] = [{"layer": None, "tracks": True, "vias": True, "x0": 2.0, "y0": 1.5, "x1": 8.0, "y1": 6.0, "poly": L_AREA}]
    return d


def poly_bbox_only():
    d = poly_keepout()
    d["keepouts"] = [dict(d["keepouts"][0], poly=[])]
    return d


def check_poly(o1, e1, o0, e0):
    inl = [g for g in o1["segments"] if d_seg_poly(g["a"], g["b"], L_AREA) - g["width"] / 2 < -1e-6]
    good = not o1["unrouted"] and o1["conflicts"] == 0 and not inl and len(o0["unrouted"]) == 1
    return good, summary(o1) + f" in area {len(inl)}", summary(o0)


# ------------------------------------------------------------------ 1.4 scale: window, memory limit

def window_case():
    # two pads close together, a wall between them reaching far beyond the first search window
    return board([net("A", 1)], [pad(0, 14.0, 2.0), pad(0, 16.0, 2.0), wall(14.6, 0.0, 15.4, 8.5)], w=30.0, h=10.0)


def check_window(o1, e1, o0, e0):
    good = not o1["unrouted"] and o1["stats"]["widened"] >= 1 and len(o0["unrouted"]) == 1
    return good, summary(o1) + f" widened {o1['stats']['widened']}", summary(o0)


def check_mem(o1, e1, o0, e0):
    good = o1.get("_rc") == 3 and "above mem_limit" in e1 and "_rc" not in o0 and not o0["unrouted"]
    return good, summary(o1), summary(o0)


# ------------------------------------------------------------------ 2.2 preferred direction per layer

def dir_case():
    # two nets corner to corner across a two-layer board; top layer horizontal, bottom vertical
    d = board([net("A", 1), net("B", 1)], [pad(0, 1.0, 1.0), pad(0, 11.0, 7.0), pad(1, 1.0, 7.0), pad(1, 11.0, 1.0)],
              w=12.0, h=8.0, layers=["F.Cu", "B.Cu"], via={"dia": 0.6, "drill": 0.3, "cost": 0.5})
    d["layer_dir"] = ["h", "v"]
    return d


def share(o, dirs=("h", "v")):
    out = []
    for li, (lname, dr) in enumerate(zip(["F.Cu", "B.Cu"], dirs)):
        segs = [g for g in o["segments"] if g["layer"] == lname]
        tot = sum(math.dist(g["a"], g["b"]) for g in segs)
        ok = sum(math.dist(g["a"], g["b"]) for g in segs
                 if (dr == "h" and abs(g["a"][1] - g["b"][1]) < 1e-6) or (dr == "v" and abs(g["a"][0] - g["b"][0]) < 1e-6))
        out.append(ok / tot if tot else 1.0)
    return out


def check_dir(o1, e1, o0, e0):
    s1, s0 = share(o1), share(o0)
    rep = {x[0]: round(x[2], 2) for x in o1["layer_dir_share"]}
    good = not o1["unrouted"] and o1["conflicts"] == 0 and min(s1) >= 0.8 and min(s0) < 0.8 and abs(rep["F.Cu"] - s1[0]) < 0.01
    return (good, summary(o1) + f" share F/B {s1[0]:.2f}/{s1[1]:.2f}", summary(o0) + f" share {s0[0]:.2f}/{s0[1]:.2f}")


# ------------------------------------------------------------------ 2.4 fan-out vias for pour/plane nets

def fanout_case():
    # three SMD pads of GND (not routed); the third is boxed in by walls so that no stub can leave it
    walls = [wall(7.0, 2.0, 7.6, 4.0), wall(8.4, 2.0, 9.0, 4.0), wall(7.6, 2.0, 8.4, 2.6), wall(7.6, 3.4, 8.4, 4.0)]
    g = dict(net("GND", 1), route=False)
    d = board([net("S", 1), g], walls + [pad(0, 0.8, 1.0), pad(0, 9.2, 1.0), pad(1, 2.0, 3.0, layers=[0]),
                                          pad(1, 5.0, 3.0, layers=[0]), pad(1, 8.0, 3.0, layers=[0])],
              layers=["F.Cu", "B.Cu"], via={"dia": 0.6, "drill": 0.3, "cost": 1.5})
    d["fanout"] = {"nets": [1], "max": 1.5, "vias": [[0.45, 0.25]]}
    return d


def check_fanout(o1, e1, o0, e0):
    gv = [v for v in o1["vias"] if v["net"] == "GND"]
    near = all(min(math.dist((v["x"], v["y"]), p) for p in ((2, 3), (5, 3), (8, 3))) <= 1.5 + 1e-6 for v in gv)
    stubs = [g for g in o1["segments"] if g["net"] == "GND"]
    good = (len(gv) == 2 and near and len(stubs) == 2 and len(o1["fanout_failed"]) == 1 and not o1["unrouted"]
            and o1["conflicts"] == 0 and not [v for v in o0["vias"] if v["net"] == "GND"])
    return (good, summary(o1) + f" GND vias {len(gv)} failed {len(o1['fanout_failed'])}",
            summary(o0) + f" GND vias {len([v for v in o0['vias'] if v['net'] == 'GND'])}")


# ------------------------------------------------------------------ 1.4 speed: corridor, closed-in pads, threads

def corridor_case():
    # a long net whose far pad sits in a pocket open only at the back: a plain search floods the board first
    walls = [wall(35.0, 3.0, 35.6, 9.0), wall(35.0, 3.0, 38.0, 3.6), wall(35.0, 8.4, 38.0, 9.0)]
    return board([net("A", 1)], walls + [pad(0, 1.0, 6.0), pad(0, 36.5, 6.0)], w=40.0, h=12.0, expand_limit=250_000)


def check_corridor(o1, e1, o0, e0):
    good = not o1["unrouted"] and o1["conflicts"] == 0 and o1["stats"]["corridors"] >= 1 and len(o0["unrouted"]) == 1
    return good, summary(o1) + f" corridors {o1['stats']['corridors']}", summary(o0)


def closed_case():
    # A's third pad is walled in: found once, the other two still get connected; the control has a gap in the wall
    box = [wall(7.0, 2.0, 9.4, 2.4), wall(7.0, 4.0, 9.4, 4.4), wall(7.0, 2.0, 7.4, 4.4)]
    return board([net("A", 1)], box + [wall(9.0, 2.0, 9.4, 4.4), pad(0, 1.0, 1.0), pad(0, 1.0, 5.0), pad(0, 8.2, 3.2)], w=12.0)


def check_closed(o1, e1, o0, e0):
    good = (len(o1["unrouted"]) == 1 and o1["unrouted"][0][1] == 6 and o1["stats"]["closed_in"] == 1 and o1["iterations"] == 1
            and length(o1) > 3.5 and not o0["unrouted"] and o0["stats"]["closed_in"] == 0)
    return good, summary(o1) + f" closed in {o1['stats']['closed_in']}", summary(o0)


def many_board():
    # 40 short nets criss-cross on two layers: several per batch
    rnd = random.Random(5)
    spots = [(1.0 + 1.6 * i, 1.0 + 1.6 * j) for i in range(12) for j in range(9)]
    rnd.shuffle(spots)
    pads = [pad(k // 2, *spots[k]) for k in range(80)]
    return board([net(f"M{k}", 1) for k in range(40)], pads, w=20.0, h=15.0, layers=["F.Cu", "B.Cu"],
                 via={"dia": 0.6, "drill": 0.3, "cost": 1.5}, expand_limit=300_000)


def check_threads(o1, e1, o0, e0):
    a, b = [json.dumps([o["segments"], o["vias"]]) for o in (o1, o0)]
    c, _ = run(many_board(), threads=1, batch=1)
    other = json.dumps([c["segments"], c["vias"]]) != a
    good = a == b and other and o1["stats"]["threads"] == 4 and o0["stats"]["threads"] == 1
    return good, summary(o1) + (" same copper" if a == b else " DIFFERENT"), summary(o0) + f" batch 1 differs: {other}"


# ------------------------------------------------------------------ 2.3 broadside

def broad_case():
    # A is fixed on the first layer; B joins two pads on the second layer exactly below it
    d = board([net("A", 1), net("B", 1)], [pad(1, 2.0, 3.0, layers=[1]), pad(1, 28.0, 3.0, layers=[1])], w=30.0,
              layers=["In2.Cu", "In3.Cu"], via={"dia": 0.6, "drill": 0.3, "cost": 1.5})
    d["fixed"] = {"segments": [{"net": 0, "layer": 0, "width": 0.25, "a": [1.0, 3.0], "b": [29.0, 3.0]}], "vias": []}
    d["broadside"] = {"layers": [[0, 1]], "max_run": 10.0, "cost": 2.0}
    return d


def run_on_top(o):
    """independent: length of B's copper on In3.Cu that overlaps A's fixed track (y = 3, width 0.25)"""
    return sum(abs(g["b"][0] - g["a"][0]) for g in o["segments"]
               if g["layer"] == "In3.Cu" and abs(g["a"][1] - g["b"][1]) < 1e-6 and abs(g["a"][1] - 3.0) < 0.25 - 1e-6)


def check_broad(o1, e1, o0, e0):
    # and the hard stop: in a channel that forces B under A the net stays open instead of running there
    d = broad_case()
    d["pads"] += [dict(wall(3.0, 0.0, 27.0, 2.7), layers=[1]), dict(wall(3.0, 3.3, 27.0, 6.0), layers=[1])]
    d["nets"][1]["clearance"] = 0.1
    d["pads"] += [dict(wall(3.0, 0.0, 27.0, 2.4), layers=[0]), dict(wall(3.0, 3.6, 27.0, 6.0), layers=[0])]
    o2, _ = run(d)
    o3, _ = run(d, broadside=None)
    r1, r0 = run_on_top(o1), run_on_top(o0)
    rep_ = max([x[2] for x in o1["broadside"]], default=0.0)
    good = (not o1["unrouted"] and o1["conflicts"] == 0 and r1 <= 10.0 and abs(rep_ - r1) < 0.6 and r0 > 20.0
            and len(o2["unrouted"]) == 1 and run_on_top(o2) == 0 and not o3["unrouted"] and run_on_top(o3) > 20)
    return good, summary(o1) + f" run {r1:.1f}, forced: open {len(o2['unrouted'])}", summary(o0) + f" run {r0:.1f}"


# ------------------------------------------------------------------ 2.1 bus bundles

def bus_case():
    # 8-bit bus between two facing SOICs, one shifted down, through a gap in a wall; listed out of order
    nets = [net(f"D{k}", 1) for k in range(8)]
    pads = []
    for k in range(8):
        pads.append(pad(k, 3.0, 2.0 + k * 1.27, 0.75, 0.3, layers=[0], ref="U1", num=str(k)))
        pads.append(pad(k, 27.0, 8.0 + k * 1.27, 0.75, 0.3, layers=[0], ref="U2", num=str(k)))
    pads += [wall(13, 0, 17, 6), wall(13, 13, 17, 20)]
    d = board(nets, pads, w=30.0, h=20.0, layers=["F.Cu", "B.Cu"], via={"dia": 0.6, "drill": 0.3, "cost": 0.5})
    d["bundles"] = [{"nets": [3, 0, 6, 1, 7, 2, 5, 4], "order": "auto", "gap": 0.2}]
    return d


def crossings(o, names):
    """independent: crossings between members seen from above (same layer or not)"""
    def o3(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    gs = [g for g in o["segments"] if g["net"] in names]
    n = 0
    for i, g in enumerate(gs):
        for h in gs[:i]:
            if g["net"] != h["net"] and o3(g["a"], g["b"], h["a"]) * o3(g["a"], g["b"], h["b"]) < 0 and o3(h["a"], h["b"], g["a"]) * o3(h["a"], h["b"], g["b"]) < 0:
                n += 1
    return n


def check_bus(o1, e1, o0, e0):
    names = [f"D{k}" for k in range(8)]
    x1, x0 = crossings(o1, names), crossings(o0, names)
    b = o1["bundles"][0]
    good = (not o1["unrouted"] and o1["conflicts"] == 0 and x1 == 0 and b["crossings"] == 0 and b["same_layer"] == 0
            and b["nets"] == names and not o0["unrouted"] and x0 > 0)
    return good, summary(o1) + f" crossings {x1}", summary(o0) + f" crossings {x0}"


# ------------------------------------------------------------------ pads at other angles

def angle_case(exact=True):
    # a 45-degree channel between two long pads; their bounding boxes cover the whole board
    r = math.sqrt(0.5)
    slabs = []
    for sg in (1, -1):
        p = pad(-1, 5.0 - sg * 0.6 * r, 3.0 + sg * 0.6 * r, (6.0 + 0.2) * r, (6.0 + 0.2) * r)
        if exact:
            p["axis"] = [6.0, 0.2, r, r]
        slabs.append(p)
    return board([net("A", 1)], slabs + [pad(0, 2.7, 0.7), pad(0, 7.3, 5.3)])


def check_angle(o1, e1, o0, e0):
    r = math.sqrt(0.5)
    close = 0
    for g in o1["segments"]:
        for sg in (1, -1):
            c = (5.0 - sg * 0.6 * r, 3.0 + sg * 0.6 * r)
            a, b = (c[0] - 6 * r, c[1] - 6 * r), (c[0] + 6 * r, c[1] + 6 * r)
            close += d_seg_seg(g["a"], g["b"], a, b) - 0.2 - g["width"] / 2 < 0.2 - 1e-4
    good = not o1["unrouted"] and o1["conflicts"] == 0 and not close and len(o0["unrouted"]) == 1
    return good, summary(o1) + f" too close {close}", summary(o0)


# ------------------------------------------------------------------ 3.1 pin swap

def swap_case():
    # U1 -> switch U2 -> U3, six channels on one layer, the switch's channels in reverse order on both sides
    nets = [net(f"A{k}", 1) for k in range(6)] + [net(f"B{k}", 1) for k in range(6)]
    pads = []
    for k in range(6):
        y, yr = 1.5 + 1.2 * k, 7.5 - 1.2 * k
        pads += [pad(k, 1.0, y, ref="U1", num=str(k)), pad(k, 10.0, yr, ref="U2", num=f"L{k}"),
                 pad(6 + k, 12.0, yr, ref="U2", num=f"R{k}"), pad(6 + k, 21.0, y, ref="U3", num=str(k))]
    d = board(nets, pads, w=22.0, h=9.0)
    d["swap_groups"] = [{"pads": [4 * k + 1 for k in range(6)], "linked": [[4 * k + 2 for k in range(6)]]}]
    return d


def check_swap(o1, e1, o0, e0):
    d = swap_case()
    sw = {(n, a): b for n, a, b in o1["swaps"]}
    left = {a: b for (n, a), b in sw.items() if n[0] == "A"}
    right = {a: b for (n, a), b in sw.items() if n[0] == "B"}
    # both sides of a channel move together, and every net keeps exactly one place
    linked = all(right.get(a + 1) == b + 1 for a, b in left.items()) and len(left) == len(right)
    perm = sorted(left) == sorted(left.values())
    # the copper really ends on the new pads
    at = lambda n, p: any(math.dist(e, (d["pads"][p]["x"], d["pads"][p]["y"])) < 0.05
                          for g in o1["segments"] if g["net"] == n for e in (g["a"], g["b"]))
    ends = all(at(n, b) for (n, a), b in sw.items())
    good = (not o1["unrouted"] and o1["conflicts"] == 0 and len(sw) == 12 and linked and perm and ends
            and len(o0["unrouted"]) > 0 and not o0["swaps"])
    return good, summary(o1) + f" moved {len(sw)}", summary(o0)


# ------------------------------------------------------------------ 3.3 length rules

def length_case():
    # A must be as long as R within 1 mm; C has a maximum it cannot meet behind a wall
    d = board([net("R", 1), net("A", 1), net("C", 1)],
              [pad(0, 1.0, 1.0), pad(0, 19.0, 1.0), pad(1, 1.0, 5.0), pad(1, 13.0, 5.0), pad(2, 14.0, 8.0), pad(2, 18.0, 8.0),
               wall(15.8, 5.0, 16.2, 10.0)], w=20.0, h=10.0)
    d["lengths"] = [{"net": 1, "ends": [2, 3], "reference": 0, "ref_ends": [0, 1], "tol": 1.0},
                    {"net": 2, "ends": [4, 5], "max_length": 5.0}]
    return d


def check_length(o1, e1, o0, e0):
    a, r, a0 = length(o1, "A"), length(o1, "R"), length(o0, "A")
    x, c = o1["lengths"]
    good = (not o1["unrouted"] and o1["conflicts"] == 0 and abs(a - r) <= 1.0 + 1e-3 and x["ok"] and x["bumps"] > 0
            and abs(x["length"] - a) < 0.01 and not c["ok"] and c["length"] > 5.0 and abs(a0 - r) > 4.0)
    return good, summary(o1) + f" A {a:.1f} / R {r:.1f} mm", summary(o0) + f" A {a0:.1f}"


# ------------------------------------------------------------------ 3.4 diagnostics

def check_diag(o1, e1, o0, e0):
    hot, _ = run(two_channels(), **dict(OFF, pathfinder=True, diagnostics=True))
    c = hot["congestion"]
    lay = c["layers"][0]
    k = max(range(len(lay)), key=lambda i: lay[i])
    x, y = c["x0"] + (k % c["nx"] + 0.5) * c["size"], c["y0"] + (k // c["nx"] + 0.5) * c["size"]
    # the contested square is in the lower channel (y 1.9 .. 2.7), which both nets want
    good = (o1["blocked_by"] == [["B", ["A"]]] and lay[k] > 0 and 3.0 < x < 7.0 and 1.0 < y < 4.0
            and o0["congestion"] is None and o0["blocked_by"] == [])
    return good, summary(o1) + f" {o1['blocked_by']}", summary(o0)


OFF = {"chain": 0, "pathfinder": False, "ripup": False, "shove": False}


def branch_case():
    # small power block: the third pad of a wide net is reached best straight on from the second one, not by an early
    # branch off the trunk
    nets = [dict(name=n, width=w, clearance=c, pref_clearance=0.3, priority=p, route=r) for n, w, c, p, r in
            [('N0', 0.5, 0.2, -99, True), ('N1', 0.5, 0.2, -99, False), ('N2', 0.25, 0.15, -99, True), ('N3', 0.5, 0.2, -99, True)]]
    pts = [(3, 3.86, 2.745, 0.45, 0.475, 'rect', None), (1, 5.41, 2.745, 0.45, 0.475, 'rect', None), (0, 4.86, 11.545, 0.45, 0.475, 'rect', None),
           (1, 6.41, 11.545, 0.45, 0.475, 'rect', None), (0, 3.035, 11.47, 0.475, 0.45, 'rect', None), (1, 3.035, 13.02, 0.475, 0.45, 'rect', None),
           (1, 10.973, 12.045, 0.487, 0.7, 'rect', None), (2, 9.098, 12.045, 0.487, 0.7, 'rect', None), (0, 7.01, 13.845, 0.4, 0.475, 'rect', None),
           (2, 8.66, 13.845, 0.4, 0.475, 'rect', None), (0, 5.235, 13.445, 0.5, 0.5, 'circle', None), (1, 11.435, 2.545, 0.5, 0.5, 'circle', None),
           (-1, 11.27, 8.67, 1.425, 1.275, 'rect', None), (3, 3.295, 4.865, 1.1, 0.6, 'rect', None), (1, 9.595, 7.145, 3.2, 2.9, 'rect', None),
           (0, 3.295, 9.425, 1.1, 0.6, 'rect', None)]
    pads = [pad(n, x, y, hw, hh, layers=[0], shape=sh, **({"width": w} if w else {})) for n, x, y, hw, hh, sh, w in pts]
    return board(nets, pads, w=14.585, h=16.12, edge_clearance=0.5, bend45=0.15, bend90=0.6)


def check_branch(o1, e1, o0, e0):
    good = not o1["unrouted"] and o1["conflicts"] == 0 and o1["length"] < 12.6 and o0["length"] > 13.0
    return good, summary(o1), summary(o0)


def one_piece_case():
    # crowded one-layer board (found by a random search) where pull-tight cut a branch off its trunk
    widths = [0.2, 0.2, 0.3, 0.3, 0.2, 0.2, 0.2, 0.3]
    pts = [(1, 4.6, 7.35), (2, 9.5, 2.2), (3, 2.3, 4.6), (4, 10.6, 1.35), (6, 10.6, 2.2), (7, 11.8, 1.1),
           (1, 9.75, 5.9), (2, 8.3, 2.55), (3, 5.9, 3.75), (4, 10.6, 7.35), (6, 9.5, 4.7), (7, 7.35, 7.0),
           (1, 5.8, 2.55), (2, 9.4, 7.35), (3, 3.5, 1.35), (4, 3.75, 5.9), (6, 8.55, 3.4), (7, 10.6, 3.5),
           (1, 5.8, 8.2), (3, 3.4, 2.55), (4, 5.9, 6.15), (6, 1.1, 8.3), (7, 1.0, 7.1), (1, 6.15, 1.0),
           (2, 4.6, 8.3), (4, 10.7, 5.9), (6, 7.1, 3.75), (7, 1.0, 3.4), (1, 1.35, 4.6), (2, 11.8, 8.2),
           (3, 6.15, 4.7), (4, 7.1, 8.2), (6, 4.95, 3.75), (7, 3.4, 8.3)]
    nets = [{"name": f"N{k}", "width": w, "clearance": 0.15, "pref_clearance": 0.2, "priority": 1} for k, w in enumerate(widths)]
    return board(nets, [pad(n, x, y, 0.2, 0.2, layers=[0]) for n, x, y in pts], w=13.0, h=9.4, hole_clearance=0.25, hole_copper=0.2,
                 verbose=False, via={"dia": 0.6, "drill": 0.3, "cost": 1.5}, expand_limit=300_000)


def pieces(d, o):
    """nets whose pads are not in one piece although they are not reported as open (one layer, own geometry)"""
    bad = []
    for n, nt in enumerate(d["nets"]):
        if any(u[0] == nt["name"] for u in o["unrouted"]):
            continue
        its = [(p["x"], p["y"], p["x"], p["y"], p["hw"]) for p in d["pads"] if p["net"] == n]
        np_ = len(its)
        its += [(*g["a"], *g["b"], g["width"] / 2) for g in o["segments"] if g["net"] == nt["name"]]
        if np_ < 2:
            continue
        seen, todo = {0}, [0]
        while todo:
            a = its[todo.pop()]
            for k, b in enumerate(its):
                if k not in seen and d_seg_seg(a[:2], a[2:4], b[:2], b[2:4]) <= a[4] + b[4]:
                    seen.add(k)
                    todo.append(k)
        if not set(range(np_)) <= seen:
            bad.append(nt["name"])
    return bad


def check_one_piece(o1, e1, o0, e0):
    d = one_piece_case()
    whole = pieces(d, o1)
    # control: the same result without the longest track of a finished net must be noticed
    open_ = {u[0] for u in o1["unrouted"]}
    segs = [g for g in o1["segments"] if g["net"] not in open_]
    cut = max(segs, key=lambda g: math.dist(g["a"], g["b"]))
    found = pieces(d, dict(o1, segments=[g for g in o1["segments"] if g is not cut]))
    good = not whole and o1["stats"].get("split_found", 0) == 0 and cut["net"] in found
    return good, summary(o1) + f" cut off, not reported: {len(whole)}", f"one track removed: {len(found)} found"


def dense_case(seed, n=15, big=5):
    # small two-layer board, pads on a 1.2 mm raster: one net with many pads, the others with two
    rnd = random.Random(seed)
    spots = [(0.9 + 1.2 * i, 0.9 + 1.2 * j) for i in range(7) for j in range(5)]
    rnd.shuffle(spots)
    own = [0] * big + [k for k in range(1, n) for _ in (0, 1)]
    return board([net(f"M{k}", 1) for k in range(n)], [pad(o, *spots[i], layers=[0]) for i, o in enumerate(own)], w=9.0, h=7.0,
                 layers=["F.Cu", "B.Cu"], via={"dia": 0.6, "drill": 0.3, "cost": 1.5}, expand_limit=300_000, threads=1, verbose=False)


def check_chain(o1, e1, o0, e0):
    d = dense_case(0)
    b1, _ = run(dense_case(3))
    b0, _ = run(dense_case(3), chain=0)
    # nothing touches: every pair of segments of different nets on one layer, measured here
    sg = o1["segments"]
    w = {n["name"]: n["clearance"] for n in d["nets"]}
    near = [1 for i, g in enumerate(sg) for h in sg[i + 1:] if g["net"] != h["net"] and g["layer"] == h["layer"]
            and d_seg_seg(g["a"], g["b"], h["a"], h["b"]) - (g["width"] + h["width"]) / 2 < w[g["net"]] - 1e-3]
    good = (not o1["unrouted"] and not o1["conflicts"] and not near and o0["unrouted"] and o1["stats"]["chain_steps"] > 0
            and o1["stats"]["split_found"] == 0 and len(b1["unrouted"]) < len(b0["unrouted"]))
    return good, summary(o1) + f" steps {o1['stats']['chain_steps']}, 2nd board {len(b1['unrouted'])}", summary(o0) + f", 2nd {len(b0['unrouted'])}"


def wide_root_case(neck=0.2):
    # supply net 0.4 mm wide: its largest pad sits between two neighbours and may only be left with 0.2 mm, the other
    # two need full width
    walls = [wall(3.0, 1.0, 4.6, 1.3), wall(3.0, 2.0, 4.6, 2.3)]
    return board([dict(net("V", 1), width=0.4)], walls + [dict(pad(0, 3.9, 1.65, 0.75, 0.1), width=neck), pad(0, 8.0, 1.0, 0.2, 0.2), pad(0, 8.0, 4.5, 0.2, 0.2)])


def check_wide_root(o1, e1, o0, e0):
    wide = [g for g in o1["segments"] if g["width"] == 0.4]
    good = not o1["unrouted"] and o1["conflicts"] == 0 and len(wide) >= 1 and len(o0["unrouted"]) > 0
    return good, summary(o1) + f" full-width pieces {len(wide)}", summary(o0)


def refine_case():
    """a finished routing whose net A still runs around something that is gone; B lies beside the direct way"""
    d = board([net("A", 1), net("B", 1)], [pad(0, 1, 3), pad(0, 9, 3), pad(1, 3, 4.5), pad(1, 7, 4.5)])
    sg = lambda n, a, b: {"net": n, "layer": 0, "width": 0.25, "a": a, "b": b}
    d["start"] = {"segments": [sg(0, [1, 3], [1, 1]), sg(0, [1, 1], [9, 1]), sg(0, [9, 1], [9, 3]), sg(1, [3, 4.5], [7, 4.5])]}
    return d


def check_refine(o1, e1, o0, e0):
    def ln(o, n):
        return sum(math.dist(s["a"], s["b"]) for s in o["segments"] if s["net"] == n)
    good = not o1["unrouted"] and o1["conflicts"] == 0 and ln(o1, "A") < 8.05 and abs(ln(o1, "B") - 4) < 1e-6 and ln(o0, "A") > 11.9
    return good, summary(o1) + f" A {ln(o1, 'A'):.1f} mm", f"A {ln(o0, 'A'):.1f} mm"


# ------------------------------------------------------------------ holes, start, input checks

def hole_case():
    # nets of five pads each on a tight board, a quarter of the pads plated through; holes need 0.5 mm between them
    r = random.Random(6)
    spots = [(1 + 1.2 * i, 1 + 1.2 * j) for i in range(9) for j in range(7)]
    r.shuffle(spots)
    pads = [pad(k % 5, x, y, 0.45, 0.45, shape="circle", drill=0.6) if r.random() < 0.25 else
            pad(k % 5, x, y, 0.25, 0.25, layers=[r.randrange(2)]) for k, (x, y) in enumerate(spots[:30])]
    return board([dict(net(f"N{k}", 1), width=0.2, clearance=0.15) for k in range(5)], pads, w=12.0, h=9.4, layers=["F.Cu", "B.Cu"],
                 via={"dia": 0.6, "drill": 0.3, "cost": 0.4}, hole_clearance=0.5, hole_copper=0.25)


def check_holes(o1, e1, o0, e0):
    def close(o):
        return sum(math.dist((v["x"], v["y"]), (p["x"], p["y"])) - 0.15 - 0.3 < 0.5 - 1e-4
                   for v in o["vias"] for p in hole_case()["pads"] if p.get("drill"))
    good = close(o1) == 0 and close(o0) > 0 and not o1["unrouted"] and o1["conflicts"] == 0 and o1["vias"]
    return good, summary(o1) + f" too close {close(o1)}", summary(o0) + f" too close {close(o0)}"


def bare_hole_case():
    # a bare 1 mm hole just beside the straight way
    return board([net("A", 1)], [pad(0, 1, 3), pad(0, 9, 3), pad(-1, 5, 3.75, 0.5, 0.5, shape="circle", drill=1.0)], hole_copper=0.5)


def check_bare_hole(o1, e1, o0, e0):
    def gap(o):
        return min(d_pt_seg((5, 3.75), g["a"], g["b"]) - 0.5 - g["width"] / 2 for g in o["segments"])
    good = gap(o1) >= 0.5 - 1e-4 > gap(o0) and not o1["unrouted"]
    return good, summary(o1) + f" gap {gap(o1):.2f}", summary(o0) + f" gap {gap(o0):.2f}"


def start_fanout_case():
    # the finished routing, fan-out copper included, goes in again as `start`
    d = fanout_case()
    o, _ = run(d)
    ix, li = {n["name"]: i for i, n in enumerate(d["nets"])}, {n: i for i, n in enumerate(d["layers"])}
    st = {"segments": [dict(g, net=ix[g["net"]], layer=li[g["layer"]]) for g in o["segments"]], "vias": [dict(v, net=ix[v["net"]]) for v in o["vias"]]}
    return d, {"start": st}, {}


def check_start_fanout(o1, e1, o0, e0):
    k1, k0 = (sum(v["net"] == "GND" for v in o["vias"]) for o in (o1, o0))
    return k1 == k0 == 2 and not o1["unrouted"], summary(o1) + f" GND vias {k1}", summary(o0) + f" GND vias {k0}"


# ------------------------------------------------------------------ fan-out next to copper and pads of its own net

TWO = {"layers": ["F.Cu", "B.Cu"], "via": {"dia": 0.6, "drill": 0.3, "cost": 1.5}, "hole_clearance": 0.5, "hole_copper": 0.2}


def as_fixed(o, d, **kw):
    ix, li = {n["name"]: i for i, n in enumerate(d["nets"])}, {n: i for i, n in enumerate(d["layers"])}
    return {"segments": [dict(g, net=ix[g["net"]], layer=li[g["layer"]], **kw) for g in o["segments"]],
            "vias": [dict(v, net=ix[v["net"]], **kw) for v in o["vias"]]}


def fanout_again_case():
    # the fan-out of a first run is fixed copper in the second
    d = board([dict(net("GND", 1), route=False)], [pad(0, 5, 3, 0.4, 0.4, layers=[0])], fanout={"nets": [0], "max": 1.5}, **TWO)
    return d, {"fixed": as_fixed(run(d)[0], d)}, {}


def check_fanout_again(o1, e1, o0, e0):
    good = not o1["vias"] and o1["stats"]["fanout_skipped"] == 1 and len(o0["vias"]) == 1
    return good, f"new vias {len(o1['vias'])}", f"vias {len(o0['vias'])}"


def fanout_pads_case():
    # to the right of the narrow pad lies another pad of the same net, everything else is closed
    pads = [pad(0, 3, 4, 0.15, 0.7, layers=[0]), pad(0, 3.95, 4, 0.6, 0.7, layers=[0]), wall(0, 0, 2.6, 8), wall(2.6, 0, 12, 3.1), wall(2.6, 4.9, 12, 8)]
    d = board([dict(net("GND", 1), route=False, clearance=0.15)], pads, w=12, h=8, **TWO)
    return d, {"fanout": {"nets": [0], "max": 1.5}}, {"fanout": {"nets": [0], "max": 1.5, "in_pad": [1]}}


def check_fanout_pads(o1, e1, o0, e0):
    def inside(o):
        return sum(abs(v["x"] - p["x"]) < p["hw"] + 0.3 and abs(v["y"] - p["y"]) < p["hh"] + 0.3 for v in o["vias"] for p in fanout_pads_case()[0]["pads"][:2])
    return inside(o1) == 0 and inside(o0) > 0, f"vias in or at pads {inside(o1)}", f"in_pad: {inside(o0)}"


def own_via_case():
    # A changes layer where the wall ends; a fixed via of A stands just there
    pads = [pad(0, 1, 3, layers=[0]), pad(0, 9, 3, layers=[1])]
    return board([net("A", 1)], pads, **TWO, keepouts=[{"layer": None, "x0": a, "y0": 0, "x1": b, "y1": 6, "tracks": False, "vias": True} for a, b in ((0, 4.6), (5.8, 10))],
                 fixed={"segments": [], "vias": [{"net": 0, "x": 5.2, "y": 0.8, "dia": 0.6, "drill": 0.3, "layers": [0]}, {"net": 0, "x": 5.2, "y": 3, "dia": 0.6, "drill": 0.3, "layers": [0]}]})


def check_own_via(o1, e1, o0, e0):
    def near(o):
        return min((math.dist((v["x"], v["y"]), (5.2, y)) - 0.3 for v in o["vias"] for y in (0.8, 3)), default=9)
    good = not o1["unrouted"] and o1["vias"] and near(o1) >= 0.5 - 1e-3 > near(o0)
    return good, summary(o1) + f" hole to hole {near(o1):.2f}", summary(o0) + f" {near(o0):.2f}"


def t_branch_case():
    # three pads: the branch used to end in a 0.07 mm piece inside the trunk
    ps = [pad(0, x, y, 0.4, 0.4, layers=[0]) for x, y in ((4.075, 6.15), (8.45, 3.5), (3.525, 1.05))]
    return board([dict(net("N", 1), width=0.2, clearance=0.15, pref_clearance=0.3)], ps, w=12, h=8, **TWO)


def check_t_branch(o1, e1, o0, e0):
    def short(o):
        return sum(math.dist(g["a"], g["b"]) < 0.1 for g in o["segments"])
    more, open_ = 0, 0
    for s in range(20):
        r = random.Random(s)
        d = t_branch_case()
        d["pads"] = [pad(0, round(1 + 10 * r.random(), 2), round(1 + 6 * r.random(), 2), 0.4, 0.4, layers=[0]) for _ in range(3)]
        o, _ = run(d)
        more, open_ = more + (short(o) > 0), open_ + len(o["unrouted"]) + len(pieces(d, o))
    return short(o1) == 0 and more <= 1 and not open_, f"pieces under 0.1 mm: {short(o1)}, on 20 random boards: {more}", summary(o0)


# ------------------------------------------------------------------ rules

def rule_case():
    # A: a short way over the other layer, a long one around the wall on its own
    pads = [pad(0, 1, 3, layers=[0]), pad(0, 9, 3, layers=[0]), pad(-1, 5, 4.3, 0.2, 4.3, layers=[0])]
    pads = [dict(p, ref="U1", num=str(k)) for k, p in enumerate(pads)]
    return board([net("A", 1)], pads, h=10.0, **TWO)


def rules(**kw):
    return {"rules": [dict({"pads": [0, 1]}, **kw)]}


def check_rule_vias(o1, e1, o0, e0):
    d = rule_case()
    lay, _ = run(d, **rules(layers=[0]))
    r = o1["rules"][0]
    good = not o1["unrouted"] and not o1["vias"] and r["ok"] and r["vias"] == 0 and abs(r["length"] - length(o1)) < 0.6 and len(o0["vias"]) == 2
    good = good and not lay["unrouted"] and {g["layer"] for g in lay["segments"]} == {"F.Cu"}
    return good, summary(o1) + f" vias {len(o1['vias'])}", summary(o0) + f" vias {len(o0['vias'])}"


def check_rule_length(o1, e1, o0, e0):
    # around the wall it is longer than allowed: the net must stay open, with the reason; without the via ban it fits
    d = rule_case()
    free, _ = run(d, **rules(max_length=8.8))
    far, _ = run(d, **rules(max_length=7))
    r = o1["rules"][0]
    good = o1["unrouted"] and not r["ok"] and r["length"] is None and r["why"] == "no way within the limits to U1.1"
    good = good and not o0["unrouted"] and o0["rules"][0]["ok"]
    good = good and not free["unrouted"] and free["rules"][0]["length"] <= 8.8 and free["rules"][0]["ok"]
    good = good and far["unrouted"] and "at least" in far["rules"][0]["why"] and far["stats"]["hopeless"] == 1
    return good, summary(o1) + f": {r['why']}", summary(o0) + f" {o0['rules'][0]['length']:.2f} mm"


def rule_first_case():
    # A may not be longer than nearly straight. B has a higher priority and takes the only channel, unless A is `first`
    walls = [wall(3.5, 0, 6.5, 2.6), wall(3.5, 3.4, 6.5, 5.2)]
    pads = [pad(0, 0.8, 3), pad(0, 9.2, 3), pad(1, 0.8, 4.2), pad(1, 9.2, 4.2)] + walls
    return board([net("A", 1), net("B", 5)], pads, h=7.0)


def check_rule_first(o1, e1, o0, e0):
    r = o1["rules"][0]
    good = not o1["unrouted"] and o1["conflicts"] == 0 and r["ok"] and r["length"] <= 8.8
    return good, summary(o1) + f" A {r['length'] or -1:.2f}", summary(o0) + f" A {length(o0, 'A'):.2f}"


def chain_rule_case():
    # source, capacitor, load: the nearest neighbours would join source and load first
    return board([net("5V", 1)], [pad(0, 2, 2), pad(0, 5, 5.5), pad(0, 3.4, 2), pad(0, 8, 2)], h=7.0)


def order_kept(d, o, order):
    """no track of the net joins pads of `order` except through the pad between them: without that pad the ends part"""
    ok = not pieces(d, o)
    for k in range(1, len(order) - 1):
        q = d["pads"][order[k]]
        rest = [g for g in o["segments"] if d_pt_seg((q["x"], q["y"]), g["a"], g["b"]) > 1e-6]
        two = dict(d, pads=[d["pads"][order[k - 1]], d["pads"][order[k + 1]]])
        ok = ok and bool(pieces(two, dict(o, segments=rest)))
    return ok


def check_rule_chain(o1, e1, o0, e0):
    d, order = chain_rule_case(), [0, 1, 2, 3]
    k1, k0 = order_kept(d, o1, order), order_kept(d, o0, order)
    good = not o1["unrouted"] and k1 and not k0 and o1["rules"][0]["ok"]
    return good, summary(o1) + f" in order: {k1}", summary(o0) + f" in order: {k0}"


def pour_rule_case():
    # two pads of a net left to the pours, joined by a rule; the third pad stays with the pour
    pads = [pad(0, 2, 3, layers=[0]), pad(0, 5, 3, layers=[0]), pad(0, 8, 3, layers=[0])]
    return board([dict(net("GND", 1), route=False)], pads, **TWO)


def check_pour_rule(o1, e1, o0, e0):
    r = o1["rules"][0]
    good = r["ok"] and r["net"] == "GND" and abs(r["length"] - 3) < 0.1 and abs(length(o1, "GND") - 3) < 0.1 and not o1["unrouted"] and not o0["segments"]
    return good, summary(o1), summary(o0)


# ------------------------------------------------------------------ clearances between nets, stitching, widening

def between_case():
    # one wide channel, both nets go through; the rule asks for 0.6 mm between them
    walls = [wall(3.5, 0, 6.5, 1.5), wall(3.5, 3.3, 6.5, 6.0)]
    return board([dict(net("A", 1), pref_clearance=0.2), dict(net("B", 1), pref_clearance=0.2)],
                 walls + [pad(0, 0.8, 2.6), pad(0, 9.2, 2.6), pad(1, 0.8, 3.6), pad(1, 9.2, 3.6)])


def check_between(o1, e1, o0, e0):
    def gap(o):
        s = o["segments"]
        return min(d_seg_seg(g["a"], g["b"], h["a"], h["b"]) - 0.25 for g in s for h in s if g["net"] == "A" and h["net"] == "B")
    good = not o1["unrouted"] and o1["conflicts"] == 0 and gap(o1) >= 0.6 - 1e-3 > gap(o0) and not o0["unrouted"]
    return good, summary(o1) + f" gap {gap(o1):.2f}", summary(o0) + f" gap {gap(o0):.2f}"


def stitch_case():
    # a track of A on both sides of the first spots; the third spot of entry 0 is free, entry 1 has none
    pads = [pad(0, 1, 3, layers=[0]), pad(0, 9, 3, layers=[0]), pad(1, 5, 5, layers=[0])]
    return board([net("A", 1), dict(net("GND", 1), route=False)], pads, **TWO)


def check_stitch(o1, e1, o0, e0):
    v = [(q["x"], q["y"]) for q in o1["vias"] if q["net"] == "GND"]
    good = v == [(5, 1.5)] and o1["stitch_failed"] == [1] and not o0["vias"]
    return good, summary(o1) + f" GND vias {v}", summary(o0)


def check_widen(o1, e1, o0, e0):
    w1, w0 = ({round(g["width"], 2) for g in o["segments"] if g["net"] == "A"} for o in (o1, o0))
    inside = [g["width"] for g in o1["segments"] if g["net"] == "A" and 3.6 < (g["a"][0] + g["b"][0]) / 2 < 6.4]
    d, walls = widen_case(), widen_case()["pads"][2:]
    near = min(d_seg_poly(g["a"], g["b"], [(w["x"] - w["hw"], w["y"] - w["hh"]), (w["x"] + w["hw"], w["y"] - w["hh"]), (w["x"] + w["hw"], w["y"] + w["hh"]),
                                         (w["x"] - w["hw"], w["y"] + w["hh"])]) - g["width"] / 2 for g in o1["segments"] for w in walls)
    good = w0 == {0.25} and max(w1) == 1.2 and inside and max(inside) < 0.8 and near >= 0.2 - 1e-3 and not pieces(d, o1)
    return good, summary(o1) + f" widths {min(w1)} .. {max(w1)}, gap {near:.2f}", f"widths {w0}"


def widen_case():
    return board([net("A", 1)], [pad(0, 0.8, 3), pad(0, 9.2, 3), wall(3.5, 0, 6.5, 2.5), wall(3.5, 3.5, 6.5, 6.0)])


# ------------------------------------------------------------------ stopping, diagnosis, version

def check_stall(o1, e1, o0, e0):
    s1, s0 = o1["stats"], o0["stats"]
    good = s1["chain_end"] == "stall" and s1["chain_steps"] < s0["chain_steps"] and len(o1["unrouted"]) >= len(o0["unrouted"]) and not o1["conflicts"]
    return good, summary(o1) + f" steps {s1['chain_steps']} ({s1['chain_end']})", summary(o0) + f" steps {s0['chain_steps']}"


def check_stop():
    """a time limit and an interrupt signal: exit 0 with legal copper, nets that are not finished reported as open"""
    d = dense_case(3, n=15)
    d["pads"] = [dict(p, x=p["x"] + 9 * i, y=p["y"] + 7 * j) for i in range(5) for j in range(5) for p in [dict(q) for q in d["pads"]]]
    n0 = len(d["nets"])
    d["nets"] = [dict(n, name=f"{n['name']}_{k}") for k in range(25) for n in d["nets"]]
    for k, p in enumerate(d["pads"]):
        p["net"] += n0 * (k // (len(d["pads"]) // 25))
    d.update(outline=[0, 0, 45, 35], chain=100000, chain_stall=0, verbose=True)
    out, info = [], []
    for how in ("limit", "signal"):
        t0 = time.time()
        r = subprocess.Popen([BIN], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        if how == "signal":
            r.stdin.write(json.dumps(d))
            r.stdin.close()
            r.stdin = None
            time.sleep(1.5)
            r.send_signal(signal.SIGINT)
            so, _ = r.communicate()
        else:
            so, _ = r.communicate(json.dumps(dict(d, time_limit=1.0)))
        o = json.loads(so) if r.returncode == 0 else {}
        done = {g["net"] for g in o.get("segments", [])} | {u[0] for u in o.get("unrouted", [])}
        out.append(o and o["conflicts"] == 0 and o["stats"]["stopped"] == {"limit": "time limit", "signal": "signal"}[how]
                   and len(done) == len(d["nets"]) and doubled(o) == 0 and time.time() - t0 < 30)
        info.append(f"{how}: {len(o.get('unrouted', []))} open, {time.time() - t0:.1f} s")
    return all(out), "; ".join(info), ""


def check_closed_by(o1, e1, o0, e0):
    c = o1["closed_by"][0] if o1["closed_by"] else {"by": []}
    kinds = {(w["kind"], w["net"]) for w in c["by"]}
    good = c.get("pad") == 0 and ("track", "B") in kinds and ("pad", "C") in kinds and ("fan-out via", "GND") in kinds and not o0["closed_by"]
    return good, summary(o1) + f" {sorted((k, n or '') for k, n in kinds)}", summary(o0)


def closed_by_case():
    # A's left pad: a fixed track of B on three sides, a pad of C and the fan-out via of a GND pad close the fourth; vias only fit there
    box = [([1, 1.5], [1, 4.5]), ([1, 1.5], [3.4, 1.5]), ([1, 4.5], [3.4, 4.5])]
    pads = [pad(0, 2, 3, layers=[0]), pad(0, 8, 3, layers=[0]), pad(1, 8, 1), pad(2, 3.2, 2.2, 0.3, 0.55), pad(3, 4.2, 3.5, 0.2, 0.2, layers=[0])]
    nets = [net("A", 1), net("B", 1), net("C", 1), dict(net("GND", 1), route=False)]
    area = lambda x0, y0, x1, y1: {"layer": None, "x0": x0, "y0": y0, "x1": x1, "y1": y1, "tracks": False, "vias": True}
    return board(nets, pads, fanout={"nets": [3], "max": 1.5}, **TWO,
                 keepouts=[area(0, 0, 2.8, 6), area(3.6, 0, 10, 6), area(2.8, 0, 3.6, 3.1), area(2.8, 3.9, 3.6, 6)], fixed={"segments": [{"net": 1, "layer": 0, "width": 0.3, "a": a, "b": b} for a, b in box], "vias": []})


def check_version():
    v = subprocess.run([BIN, "--version"], capture_output=True, text=True).stdout.split()
    o, _ = run(two_channels())
    with open(os.path.join(HERE, "..", "Cargo.toml")) as fh:
        want = next(ln.split('"')[1] for ln in fh if ln.startswith("version"))
    good = len(v) == 2 and v[0] == "sxroute" and v[1].split("+")[0] == want and o["version"] == v[1]
    return good, f"--version {v[-1]}, in the output {o['version']}", ""


def check_open_pair(o1, e1, o0, e0):
    p, q = o1["pairs"][0], o0["pairs"][0]
    good = p["skew"] is None and o1["stats"]["hopeless"] == len(o1["unrouted"]) > 0 and q["skew"] <= 0.15 and o0["stats"]["hopeless"] == 0
    return good, summary(o1) + f" skew {p['skew']}", summary(o0) + f" skew {q['skew']:.3f}"


BAD_INPUT = {                       # change -> word the message must have
    "grid": ({"grid": 0}, "grid"), "outline": ({"outline": [10, 6, 0, 0]}, "outline"), "layers": ({"layers": []}, "layers"),
    "pad net": ({"pads": [pad(9, 1, 1)]}, "pad 0"), "pair": ({"pairs": [{"p": 0, "n": 7, "gap": 0.2, "ends_p": [0, 1], "ends_n": [2, 3]}]}, "pairs"),
    "start": ({"start": {"segments": [{"net": 0, "layer": 9, "width": 0.2, "a": [1, 1], "b": [2, 1]}], "vias": []}}, "start"),
    "rule": ({"rules": [{"pads": [0, 2]}]}, "rule 0"), "rule net": ({"rules": [{"net": 5}]}, "rule 0"), "rule empty": ({"rules": [{}]}, "rule 0"),
    "clearances": ({"clearances": [{"a": [0], "b": [9], "min": 1}]}, "clearances"), "stitch": ({"stitch": [{"net": 9, "spots": []}]}, "stitch"),
    "widen": ({"widen": [{"net": 9, "max": 1}]}, "widen"),
    "direct": ({"direct": [{"a": 0, "b": 99, "max": 5}]}, "direct"), "direction": ({"layer_dir": ["x"]}, "layer_dir"),
}


def check_bad_input():
    d = two_channels()
    wrong = []
    for name, (change, word) in BAD_INPUT.items():
        o, e = run(d, **change)
        if o.get("_rc") != 2 or word not in e or "panicked" in e:
            wrong.append(name)
    r = subprocess.run([BIN], input="{", capture_output=True, text=True)
    if r.returncode != 2 or "JSON" not in r.stderr:
        wrong.append("broken JSON")
    o, e = run(d, itterations=3)
    if "_rc" in o or "itterations" not in e:
        wrong.append("typo not named")
    return not wrong, f"{len(BAD_INPUT) + 2} inputs, wrong {wrong}", "exit 0 on good input"


def cases():
    return [
        ("holes", lambda: (hole_case(), {}, {"pads": [dict(p, drill=0) for p in hole_case()["pads"]]}), check_holes,
         "vias keep hole_clearance from plated holes, also in their own net; control without `drill`: too close"),
        ("bare-hole", lambda: (bare_hole_case(), {}, {"hole_copper": 0}), check_bare_hole,
         "tracks keep hole_copper from a bare hole; control: only the net clearance"),
        ("start-fanout", start_fanout_case, check_start_fanout, "a routing with fan-out vias as `start`: none doubled"),
        ("fanout-again", fanout_again_case, check_fanout_again, "the fan-out as fixed copper: no second via at the pad; control: one via"),
        ("fanout-pads", fanout_pads_case, check_fanout_pads, "no fan-out via in or at another pad of the net; control: that pad in `in_pad`"),
        ("own-via", lambda: (own_via_case(), {}, {"hole_clearance": 0}), check_own_via, "new vias keep hole_clearance from fixed vias of their own net; control: no such rule"),
        ("t-branch", lambda: (t_branch_case(), {}, {}), check_t_branch, "branches end on the trunk's centre line, no rests under 0.1 mm"),
        ("rule-vias", lambda: (rule_case(), rules(max_vias=0), {}), check_rule_vias,
         "max_vias 0 and layers: around the wall on its own layer; control: 2 vias"),
        ("rule-length", lambda: (rule_case(), rules(max_vias=0, max_length=8.8), rules(max_vias=0, max_length=17)), check_rule_length,
         "longer than max_length: open, with the reason; control with room: routed"),
        ("rule-first", lambda: (rule_first_case(), rules(max_length=8.8, first=True), {}), check_rule_first,
         "`first` with a maximum gets the straight channel although B comes before it; both routed"),
        ("rule-chain", lambda: (chain_rule_case(), rules(pads=[0, 1, 2, 3], chain=True), {}), check_rule_chain,
         "pads joined in the order of the rule, never past the pad between; control: nearest first"),
        ("rule-pour", lambda: (pour_rule_case(), rules(), {}), check_pour_rule, "a rule on a net left to the pours: only its pads are joined"),
        ("between", lambda: (between_case(), {"clearances": [{"a": [0], "b": [1], "min": 0.6}]}, {}), check_between,
         "clearance rule between two nets: 0.6 mm; control: the net clearance"),
        ("stitch", lambda: (stitch_case(), {"stitch": [{"net": 1, "spots": [[5, 3], [5, 3.3], [5, 1.5]]}, {"net": 1, "spots": [[2, 3], [3, 3]]}]}, {}), check_stitch,
         "first legal spot of each entry gets a via, an entry without one is named"),
        ("widen", lambda: (widen_case(), {"widen": [{"net": 0, "max": 1.2}]}, {}), check_widen,
         "finished track as wide as the clearances allow, up to max; control: class width"),
        ("chain-stall", lambda: (dense_case(1, n=16), {"chain": 600, "chain_stall": 40}, {"chain": 600, "chain_stall": 0}), check_stall,
         "the chain ends after chain_stall nets without gain; control: runs on"),
        ("closed-by", lambda: (closed_by_case(), {}, {"fixed": {}, "fanout": None}), check_closed_by,
         "what closes a pad in is named: kind, net; fan-out vias apart"),
        ("stop", None, check_stop, "time_limit and SIGINT: legal result, every net routed or reported open"),
        ("version", None, check_version, "--version and the output carry the version of Cargo.toml"),
        ("open-pair", lambda: (dict(pair_case(), pads=pair_case()["pads"] + [wall(4.5, 0, 5.5, 8.0)]), {}, pair_case()), check_open_pair,
         "pair cut off by a wall: skew null, pads counted as hopeless; control without the wall: matched"),
        ("bad-input", None, check_bad_input, "exit 2 and a message that names the field, never a panic; unknown fields are named"),
        ("refine", lambda: (refine_case(), {}, {"refine": False}), check_refine,
         "last pass: A's leftover detour goes, B stays; control keeps the detour"),
        ("chain", lambda: (dense_case(0), {}, {"chain": 0}), check_chain,
         "dense boards the negotiation leaves open: closed by a chain of moves, legal, big net in one piece; control: open pads"),
        ("wide-root", lambda: (wide_root_case(), {}, {"pads": wide_root_case(None)["pads"]}), check_wide_root,
         "largest pad necked down by its neighbours: the full-width pads still find each other; control: that pad without neck-down stays shut"),
        ("pathfinder", lambda: (two_channels(), dict(OFF, pathfinder=True), OFF), check_basic("pathfinder"), "all pads routed, 0 conflicts"),
        ("rip-up", lambda: (two_channels(), dict(OFF, ripup=True), OFF), check_basic("rip-up"), "log 'ripped [A] ... (kept)', all routed"),
        ("shove", lambda: (one_wide_channel(), dict(OFF, shove=True), OFF), check_basic("shove"), "log 'shoved [A] ... (kept)', all routed"),
        ("pair", lambda: (pair_case(), {}, {"pairs": []}), check_pair, "skew <= 0.15 mm"),
        ("fixed-block", lambda: (fixed_block(), {}, {"fixed": {}}), check_fixed_block,
         "fixed copper across B's only channel: B unrouted, never through; control without it routes"),
        ("fixed-tree", lambda: (fixed_tree(), {}, {"fixed": {}}), check_fixed_tree,
         "only the gap after A's fixed copper is routed (< 4.5 mm), nothing doubled"),
        ("roundtrip", None, None, "locked nets not emitted again, rest complete and clear of them; control re-routes them"),
        ("zone-keep", lambda: (zone_case(), {}, {"zones": [dict(zone_case()["zones"][0], policy="yield")]}), check_zone,
         "keep: S around the pour, Z pads joined by it; yield: S cuts through"),
        ("poly-area", lambda: (poly_keepout(), {}, {"keepouts": poly_bbox_only()["keepouts"]}), check_poly,
         "L-shaped area as polygon: pad in its bbox reachable; bbox-only control: unrouted"),
        ("window", lambda: (window_case(), {}, {"window_widen": False}), check_window,
         "search window widened around a long wall; control without widening fails"),
        ("mem-limit", lambda: (window_case(), {"mem_limit": 0.001}, {"mem_limit": 0}), check_mem,
         "refuses with a clear message above mem_limit; control routes"),
        ("layer-dir", lambda: (dir_case(), {}, {"layer_dir": []}), check_dir,
         "F.Cu h / B.Cu v: >= 80 % of each layer's length in its direction; control without: below"),
        ("fanout", lambda: (fanout_case(), {}, {"fanout": None}), check_fanout,
         "two GND pads get a via within 1.5 mm, the boxed-in one is reported; control: no vias"),
        ("corridor", lambda: (corridor_case(), {"corridor_after": 40_000}, {"corridor_after": 0}), check_corridor,
         "far pad in a pocket: found through the coarse way within the same state limit; control without it fails"),
        ("closed-in", lambda: (closed_case(), {}, {"pads": closed_case()["pads"][:3] + closed_case()["pads"][4:]}), check_closed,
         "walled-in pad reported at once, the rest routed; control with a gap in the wall routes all"),
        ("threads", lambda: (many_board(), {"threads": 4}, {"threads": 1}), check_threads,
         "4 threads and 1 thread give the same copper; batch size does change it"),
        ("bus", lambda: (bus_case(), {}, {"bundles": []}), check_bus,
         "8-bit bus: order from the pins, no member crosses another on any layer; control crosses"),
        ("pad-angle", lambda: (angle_case(), {}, {"pads": angle_case(False)["pads"]}), check_angle,
         "channel between two 45-degree pads is used; control with their bounding boxes: unrouted"),
        ("pin-swap", lambda: (swap_case(), {}, {"swap_groups": []}), check_swap,
         "reversed switch channels swapped on both sides together: all routed on one layer; control: open pads"),
        ("length", lambda: (length_case(), {}, {"lengths": []}), check_length,
         "A within 1 mm of R through 45-degree bumps, max_length violation reported; control: far apart"),
        ("diagnostics", lambda: (two_channels(), dict(OFF, diagnostics=True), OFF), check_diag,
         "B is blocked by A; hottest square in the contested channel; control: no output"),
        ("broadside", lambda: (broad_case(), {}, {"broadside": None}), check_broad,
         "run on top of A <= 10 mm; forced channel: left open; control runs > 20 mm on top"),
        ("branch", lambda: (branch_case(), {}, {"layer_dir": ["v"], "dir_cost": 3.0}), check_branch,
         "branches leave the trunk where the way is shortest (< 12.6 mm); control, a preferred direction: longer"),
        ("one-piece", lambda: (one_piece_case(), {}, {"pulltight": False}), check_one_piece,
         "crowded board: every net not reported open is one piece; control: a removed track is noticed"),
    ]


def one(case):
    name, make, chk, crit = case
    if name in ("bad-input", "stop", "version"):
        return name, crit, chk(), ""
    if name == "roundtrip":
        d, fx = roundtrip_inputs()
        o1, e1 = run(dict(d, fixed=fx))
        o0, e0 = run(d)
        chk = check_roundtrip(fx)
    else:
        d, on, off = make()
        o1, e1 = run(d, **on)
        o0, e0 = run(d, **off)
    try:
        good, s1, s0 = chk(o1, e1, o0, e0)
        twice = o1.get("_doubled", 0) + o0.get("_doubled", 0)
        return name, crit, (good and not twice, s1 + (f" {twice} DOUBLED" if twice else ""), s0), e1
    except (KeyError, TypeError, IndexError, ValueError) as ex:
        return name, crit, (False, summary(o1) + f" ({ex!r})", summary(o0)), e1


def main():
    ok_all = True
    print(f"{'case':12} {'feature on':52} {'control':36} result")
    with concurrent.futures.ThreadPoolExecutor(4) as ex:
        results = list(ex.map(one, [c for c in cases() if not ONLY or c[0] in ONLY]))
    for name, crit, (good, s1, s0), e1 in results:
        ok_all &= bool(good)
        print(f"{name:12} {s1:52} {s0:36} {'PASS' if good else 'FAIL'}  ({crit})")
        for line in e1.splitlines():
            if line.startswith(("ripped", "pair")):
                print("             ", line)
    sys.exit(0 if ok_all else 1)


if __name__ == "__main__":
    main()
