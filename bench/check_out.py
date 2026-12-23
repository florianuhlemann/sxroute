#!/usr/bin/env python3
"""Independent check of a router result (own geometry, not the router's): clearance between copper of different nets
(new and fixed tracks, vias, pads at any angle, kept zones), hole to hole (vias and pad holes, also within one net), copper
to pad holes, board edge, and that every net not reported open is one piece.
usage: check_out.py <in.json> <out.json>"""
import json
import math
import sys
from collections import defaultdict

d, o = json.load(open(sys.argv[1])), json.load(open(sys.argv[2]))
ix = {n["name"]: i for i, n in enumerate(d["nets"])}
L = {n: i for i, n in enumerate(d["layers"])}
NL = len(L)
clr = [n["clearance"] for n in d["nets"]]
fx = d.get("fixed") or {}
items = []      # kind, net, layers, geometry, radius, drill
for g in o["segments"]:
    items.append(("s", ix[g["net"]], {L[g["layer"]]}, (g["a"], g["b"]), g["width"] / 2, 0))
for g in fx.get("segments", []):
    items.append(("f", g["net"], {g["layer"]}, (g["a"], g["b"]), g["width"] / 2, 0))
for v in o["vias"]:
    items.append(("s", ix[v["net"]], set(range(NL)), ([v["x"], v["y"]],) * 2, v["dia"] / 2, v["drill"]))
for v in fx.get("vias", []):
    items.append(("f", v["net"], set(v.get("layers") or range(NL)), ([v["x"], v["y"]],) * 2, v["dia"] / 2, v["drill"]))
npad = len(items)
for p in d["pads"]:
    ls = set(p.get("layers") or range(NL))
    if p["shape"] == "circle":
        items.append(("p", p["net"], ls, ([p["x"], p["y"]],) * 2, p["hw"], p.get("drill", 0)))
    else:
        hw, hh, ux, uy = p.get("axis") or (p["hw"], p["hh"], 1.0, 0.0)
        c = [(p["x"] + a * hw * ux - b * hh * uy, p["y"] + a * hw * uy + b * hh * ux) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        items.append(("r", p["net"], ls, c, 0, p.get("drill", 0)))


def ps(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    q = dx * dx + dy * dy
    t = 0 if q < 1e-12 else max(0, min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / q))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def ss(a, b, c, e):
    f = lambda p, q, r: (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    if f(a, b, c) * f(a, b, e) < 0 and f(c, e, a) * f(c, e, b) < 0:
        return 0.0
    return min(ps(a, c, e), ps(b, c, e), ps(c, a, b), ps(e, a, b))


def inside(p, poly):
    c = False
    for i in range(len(poly)):
        a, b = poly[i], poly[i - 1]
        if (a[1] > p[1]) != (b[1] > p[1]) and p[0] < a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]):
            c = not c
    return c


def sides(c):
    return [(c[i - 1], c[i]) for i in range(len(c))]


def centre(a):
    return [sum(p[k] for p in a[3]) / len(a[3]) for k in (0, 1)]


def dist(a, b):
    if a[0] == b[0] == "r":
        if inside(a[3][0], b[3]) or inside(b[3][0], a[3]):
            return 0.0
        return min(ss(*e, *f) for e in sides(a[3]) for f in sides(b[3]))
    if a[0] == "r":
        a, b = b, a
    if b[0] == "r":
        if inside(a[3][0], b[3]) or inside(a[3][1], b[3]):
            return -a[4]
        return min(ss(*a[3], *e) for e in sides(b[3])) - a[4]
    return ss(*a[3], *b[3]) - a[4] - b[4]


def bb(x, m):
    xs, ys = [p[0] for p in x[3]], [p[1] for p in x[3]]
    m += x[4]
    return min(xs) - m, min(ys) - m, max(xs) + m, max(ys) + m


grid = defaultdict(list)
for i, x in enumerate(items):
    r = bb(x, 0.3)
    for u in range(int(r[0] // 2), int(r[2] // 2) + 1):
        for v in range(int(r[1] // 2), int(r[3] // 2) + 1):
            grid[u, v].append(i)
par = list(range(len(items)))


def find(i):
    while par[i] != i:
        par[i] = par[par[i]]
        i = par[i]
    return i


seen, bad, holes = set(), [], []
for cell in grid.values():
    for k, i in enumerate(cell):
        for j in cell[:k]:
            a, b = items[i], items[j]
            if (j, i) in seen or (a[0] in "fpr" and b[0] in "fpr" and a[1] != b[1]):
                continue
            seen.add((j, i))
            # holes: two drills, and copper of another net beside a drill
            if a[5] and b[5] and math.dist(centre(a), centre(b)) - a[5] / 2 - b[5] / 2 < d["hole_clearance"] - 1.1e-4:
                holes.append((a[1], b[1]))
            for h, t in ((a, b), (b, a)):
                if h[0] in "pr" and h[5] and t[0] == "s" and h[1] != t[1] and ps(centre(h), *t[3]) - t[4] - h[5] / 2 < d.get("hole_copper", 0) - 1.1e-4:
                    holes.append((h[1], t[1]))
            if a[1] == b[1] and a[1] >= 0:
                if a[2] & b[2] and dist(a, b) <= 1e-6:
                    par[find(i)] = find(j)
                continue
            if a[2] & b[2]:
                need = max(clr[a[1]] if a[1] >= 0 else 0, clr[b[1]] if b[1] >= 0 else 0)
                if dist(a, b) < need - 1.1e-4:
                    bad.append((round(dist(a, b), 4), need, a[:4], b[:4]))
x0, y0, x1, y1 = d["outline"]
edge = sum(1 for a in items if a[0] == "s" for p in a[3] if min(p[0] - x0, x1 - p[0], p[1] - y0, y1 - p[1]) - a[4] < d["edge_clearance"] - 1e-4)


zone = 0
zj = {}
for z in d.get("zones", []):
    if z["policy"] != "keep" or z.get("holes"):
        continue
    e = [(z["outline"][i - 1], z["outline"][i]) for i in range(len(z["outline"]))]
    for i, a in enumerate(items):
        if z["layer"] not in a[2] or a[0] == "r":
            continue
        hit = inside(a[3][0], z["outline"]) or inside(a[3][1], z["outline"])
        if a[1] == z["net"]:
            if hit:
                par[find(i)] = find(zj.setdefault(id(z), i))
        elif a[0] == "s" and (hit or min(ss(*a[3], *q) for q in e) - a[4] < clr[a[1]] - 1.1e-4):
            zone += 1
open_ = {ix[n] for n, _ in o["unrouted"]}
split = []
for n, s in enumerate(d["nets"]):
    if s.get("route", True) and n not in open_:
        roots = {find(npad + i) for i, p in enumerate(d["pads"]) if p["net"] == n and p.get("target", True)}
        if len(roots) > 1:
            split.append(s["name"])
print(f"clearance {len(bad)}, holes {len(holes)}, edge {edge}, in kept zones {zone}, split but not reported {len(split)} {split[:5]}; "
      f"reported open {len(o['unrouted'])}; checked {len(seen)} neighbour pairs")
for b in bad[:5]:
    print("  ", b)
sys.exit(1 if bad or holes or edge or zone or split else 0)
