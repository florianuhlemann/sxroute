#!/usr/bin/env python3
"""Synthetic large board for scale tests: 180 x 110 mm, four routed
layers (two GND planes not routed), a 16x16 BGA at 1.0 mm pitch, a 13x13 PGA, 14 TSSOP bus switches, two 3x32
connectors, a 21-line address bus to four switches, about 400 routed nets, a +5V pour kept on B.Cu and some fixed
copper (BGA dog-bones).

usage: gen_big.py <out.json> [--layers 4] [--grid 0.05]
"""
import json
import random
import sys

random.seed(7)
out = sys.argv[1]
NL = int(sys.argv[sys.argv.index("--layers") + 1]) if "--layers" in sys.argv else 4
GRID = float(sys.argv[sys.argv.index("--grid") + 1]) if "--grid" in sys.argv else 0.05
W, H = 180.0, 110.0
nets, pads = [], []
fixed = {"segments": [], "vias": []}


def net(name, w=0.127, c=0.127, route=True):
    nets.append({"name": name, "width": w, "clearance": c, "pref_clearance": 0.2, "priority": 1, "route": route,
                 "via_dia": 0.6, "via_drill": 0.3})
    return len(nets) - 1


GND = net("GND", route=False)


def pad(n, x, y, hw, hh, shape="rect", layers=(0,), ref="", num=""):
    pads.append({"net": n, "x": round(x, 4), "y": round(y, 4), "hw": hw, "hh": hh, "shape": shape,
                 "layers": list(layers), "ref": ref, "num": num})
    return len(pads) - 1


# BGA 16x16, 1.0 mm pitch, centre (90, 55); rings 0..3 signals (some GND), inner 8x8 GND
bga = {}
for i in range(16):
    for j in range(16):
        x, y = 82.5 + i, 47.5 + j
        ring = min(i, j, 15 - i, 15 - j)
        bga[(i, j)] = (x, y, ring)
sig_balls = [(i, j) for (i, j), (_, _, r) in bga.items() if r <= 3 and (i + j) % 5 != 0]
for (i, j), (x, y, r) in bga.items():
    if (i, j) not in sig_balls:
        pad(GND, x, y, 0.2, 0.2, "circle", (0,), "U2", f"{i},{j}")

# PGA 13x13 at 2.54, THT, centre (35, 55), outer 3 rings populated
pga = []
for i in range(13):
    for j in range(13):
        if min(i, j, 12 - i, 12 - j) <= 2:
            pga.append((19.76 + i * 2.54, 39.76 + j * 2.54))
random.shuffle(pga)

# two 3x32 connectors (VG96-like), THT 2.54, along the top and bottom edge, right half
conn = []
for row in range(3):
    for k in range(32):
        conn.append((100 + k * 2.54, 4.0 + row * 2.54))
        conn.append((100 + k * 2.54, 101.0 + row * 2.54))
random.shuffle(conn)


# 14 TSSOP-24 (0.65 pitch), pads 0.2 x 0.75 on F.Cu
def tssop(cx, cy):
    ps = []
    for k in range(12):
        ps.append((cx - 3.0, cy - 3.575 + k * 0.65))
        ps.append((cx + 3.0, cy - 3.575 + k * 0.65))
    return ps


switches = [tssop(65 + (k % 7) * 13.0, 20.0 if k < 7 else 90.0) for k in range(14)]

# BGA signals -> connectors (60) and switches (rest)
sw_free = [list(range(24)) for _ in switches]
for k, b in enumerate(sig_balls):
    n = net(f"FPGA_{k}")
    x, y, _ = bga[b]
    pad(n, x, y, 0.2, 0.2, "circle", (0,), "U2", f"{b[0]},{b[1]}")
    if k < 60 and conn:
        cx, cy = conn.pop()
        pad(n, cx, cy, 0.5, 0.5, "circle", (), "J1", str(k))
    else:
        s = k % 14
        if sw_free[s]:
            p = sw_free[s].pop(random.randrange(len(sw_free[s])))
            sx, sy = switches[s][p]
            pad(n, sx, sy, 0.375, 0.1, "rect", (0,), f"U{10 + s}", str(p))
        else:
            cx, cy = conn.pop()
            pad(n, cx, cy, 0.5, 0.5, "circle", (), "J2", str(k))

# address bus: 21 lines, CPU pin -> four switches (5-pin nets)
for a in range(21):
    n = net(f"CPU_A{a}")
    x, y = pga.pop()
    pad(n, x, y, 0.6, 0.6, "circle", (), "U1", f"A{a}")
    for s in range(4):
        if sw_free[s]:
            p = sw_free[s].pop(0)
            sx, sy = switches[s][p]
            pad(n, sx, sy, 0.375, 0.1, "rect", (0,), f"U{10 + s}", str(p))

# data bus CPU -> remaining connector pins, IDE-like
for d in range(16):
    n = net(f"IDE_D{d}")
    x, y = pga.pop()
    pad(n, x, y, 0.6, 0.6, "circle", (), "U1", f"D{d}")
    cx, cy = conn.pop()
    pad(n, cx, cy, 0.5, 0.5, "circle", (), "J1", f"D{d}")

# local 2-pin nets: 0402 pairs between free switch pins and PGA pins / each other
k = 0
while len([n for n in nets if n["route"]]) < 400 and pga:
    s = random.randrange(14)
    if not sw_free[s]:
        if all(not f for f in sw_free):
            break
        continue
    p = sw_free[s].pop()
    sx, sy = switches[s][p]
    n = net(f"L{k}")
    pad(n, sx, sy, 0.375, 0.1, "rect", (0,), f"U{10 + s}", str(p))
    x, y = pga.pop() if random.random() < 0.5 and pga else (sx + random.uniform(-15, 15), sy + random.uniform(8, 25) * (1 if sy < 55 else -1))
    pad(n, x, y, 0.3, 0.25, "rect", (0,), f"R{k}", "1")
    k += 1

# +5V pour on B.Cu (kept) with its pads inside, and a supply net
P5 = net("+5V", w=0.4, c=0.2)
for k in range(6):
    pad(P5, 150 + k * 4.0, 60.0, 0.5, 0.5, "circle", (), f"C{100 + k}", "1")
pad(P5, 120.0, 30.0, 0.6, 0.6, "circle", (), "J3", "1")
zones = [{"net": P5, "layer": NL - 1, "outline": [[140, 45], [178, 45], [178, 80], [140, 80]], "holes": [], "policy": "keep"}]

# fixed copper: dog-bones for the ring-0/1 signal balls of the BGA's left side (stub + via), on F.Cu
for k, b in enumerate(sig_balls):
    x, y, r = bga[b]
    if b[0] == 0 and r == 0:
        n = next(i for i, p in enumerate(pads) if p["ref"] == "U2" and p["num"] == f"{b[0]},{b[1]}")
        n = pads[n]["net"]
        fixed["segments"].append({"net": n, "layer": 0, "width": 0.127, "a": [x, y], "b": [x - 0.5, y + 0.5]})
        fixed["vias"].append({"net": n, "x": x - 0.5, "y": y + 0.5, "dia": 0.6, "drill": 0.3})

d = {"grid": GRID, "outline": [0, 0, W, H], "edge_clearance": 0.3, "hole_clearance": 0.25, "hole_copper": 0.2,
     "layers": ["F.Cu", "In2.Cu", "In3.Cu", "B.Cu"][:NL] if NL <= 4 else [f"L{i}" for i in range(NL)],
     "via": {"dia": 0.6, "drill": 0.3, "cost": 1.5}, "nets": nets, "pads": pads, "zones": zones, "fixed": fixed,
     "iterations": 40, "expand_limit": 20_000_000, "verbose": True, "mem_limit": 8}
json.dump(d, open(out, "w"))
print(f"{out}: {W}x{H} mm, {NL} layers, {sum(n['route'] for n in nets)} routed nets, {len(pads)} pads, "
      f"{len(fixed['segments'])} fixed segments, {len(fixed['vias'])} fixed vias")
