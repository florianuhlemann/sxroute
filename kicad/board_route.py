"""Route a whole KiCad board with sxroute: extract -> route -> write back -> fill zones.

Usage (KiCad python):
  board_route.py <in.kicad_pcb> <out.kicad_pcb> [--bin <sxroute>] [--router-json router.json]
                 [--grid] [--iterations] [--via-cost] [--off ...] [--layer-cost 1,1.3] [--apply out.json]
                 [--keep locked|all|none|classes:Clock,Power|nets:<file>] [--update] [--mem-limit 8] [--drc] [--plot]
Keeps the placement, zones and rule areas. Tracks and vias selected by --keep (default: the locked ones) stay byte for
byte as they are and go to the router as fixed copper; every other track and via is removed, and only new copper is
written back. --update is for a routed board after a change: all copper that still fits stays (update.py).
Every design rule comes from the board's .kicad_pro / .kicad_dru, router preferences from router.json
(project_rules.py); the rules used, with their source, are written to <out>.rules.md.
"""
import argparse
import fnmatch
import json
import math
import os
import re
import shutil
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
import zlib
from collections import Counter, defaultdict

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pours  # noqa: E402
import project_rules as PR  # noqa: E402
import update as UP  # noqa: E402

T, F = pcbnew.ToMM, pcbnew.FromMM


def read_net_classes(b, rules):
    """the classes of every net and the values that follow from them, as KiCad resolves them"""
    def val(nc, has, get, k, scale=T):
        return scale(getattr(nc, get)()) if getattr(nc, has)() else rules["classes"]["Default"][k]
    found = {}
    for name, info in b.GetNetsByName().items():
        nc = info.GetNetClassSlow()
        names = sorted((c for c in rules["classes"] if nc.ContainsNetclassWithName(c)), key=lambda c: rules["classes"][c]["order"]) or ["Default"]
        found[str(name)] = (names, {
            "width": val(nc, "HasTrackWidth", "GetTrackWidth", "width"), "clearance": val(nc, "HasClearance", "GetClearance", "clearance"),
            "via_dia": val(nc, "HasViaDiameter", "GetViaDiameter", "via_dia"), "via_drill": val(nc, "HasViaDrill", "GetViaDrill", "via_drill"),
            "pair_width": val(nc, "HasDiffPairWidth", "GetDiffPairWidth", "pair_width"),
            "pair_gap": val(nc, "HasDiffPairGap", "GetDiffPairGap", "pair_gap")})
    PR.assign_nets(rules, found)


def board_outline(b, clearance):
    """-> (box [x0, y0, x1, y1] around the board outline, rule areas for what lies inside the box but outside the board:
    notches, slots, holes, rounded corners), widened by the edge clearance"""
    ps = pcbnew.SHAPE_POLY_SET()
    if not b.GetBoardPolygonOutlines(ps, False) or not ps.OutlineCount():
        sys.exit("the board outline (Edge.Cuts) is not closed: KiCad cannot tell what is inside the board")
    bb = ps.BBox()
    box = pcbnew.SHAPE_POLY_SET()
    box.NewOutline()
    for x, y in ((bb.GetLeft(), bb.GetTop()), (bb.GetRight(), bb.GetTop()), (bb.GetRight(), bb.GetBottom()), (bb.GetLeft(), bb.GetBottom())):
        box.Append(x, y)
    box.BooleanSubtract(ps)
    # 0.005 mm for the chords of rounded edges
    box.Inflate(F(clearance + 0.005), pcbnew.CORNER_STRATEGY_ROUND_ALL_CORNERS, F(0.005))
    return [round(T(v), 4) for v in (bb.GetLeft(), bb.GetTop(), bb.GetRight(), bb.GetBottom())], areas(box, [None])


def areas(ps, layers, tracks=True, vias=True):
    """polygon set -> rule areas for the router, one per polygon and layer (None: every layer)"""
    out = []
    for outline, holes in poly_rings(ps):
        if len(outline) < 3:
            continue
        xs, ys = [p[0] for p in outline], [p[1] for p in outline]
        for layer in layers:
            out.append({"layer": layer, "x0": min(xs), "y0": min(ys), "x1": max(xs), "y1": max(ys), "poly": outline,
                        "holes": holes, "tracks": tracks, "vias": vias})
    return out


def pad_hole(p, x, y, rules):
    """hole of a pad whose copper is centred at x, y -> (drill for the router, rule areas). The router knows round
    holes in the middle of a pad; a slot or a hole off the middle becomes rule areas"""
    d, at = p.GetDrillSize(), p.GetPosition()
    if d.x <= 0:
        return 0.0, []
    if d.x == d.y and math.hypot(T(at.x) - x, T(at.y) - y) < 0.01:
        return T(d.x), []
    g = rules["global"]
    ring = min((c["via_dia"] - c["via_drill"]) / 2 for c in rules["classes"].values())
    bare = p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH
    keep = []
    # bare hole: no copper near it at all (KiCad counts a bare slot as board edge as well); every hole: no via whose
    # hole would come too close
    free = max(g["hole_copper"], g["edge_clearance"]) if d.x != d.y else g["hole_copper"]
    for on, dist, tracks in ((bare, free, True), (True, max(0.0, g["hole_to_hole"] - ring), False)):
        if on:
            ps = pcbnew.SHAPE_POLY_SET()
            p.TransformHoleToPolygon(ps, F(dist), F(0.005), pcbnew.ERROR_OUTSIDE)
            keep += areas(ps, [None], tracks=tracks)
    return 0.0, keep


def copper_graphics(b, RL, idx):
    """drawings and text on routed copper layers (board and footprints) as kept zones: other nets keep their clearance.
    A drawing without a net that lies on pads of one net belongs to that net"""
    out = []
    pads = [p for f in b.GetFootprints() for p in f.Pads()]
    for q in list(b.GetDrawings()) + [q for f in b.GetFootprints() for q in list(f.GraphicalItems()) + [f.Reference(), f.Value()]]:
        if isinstance(q, pcbnew.PCB_TEXT) and not q.IsVisible():
            continue
        for i, l in enumerate(RL):
            if not q.IsOnLayer(l):
                continue
            ps = pcbnew.SHAPE_POLY_SET()
            q.TransformShapeToPolygon(ps, l, 0, F(0.005), pcbnew.ERROR_OUTSIDE)
            ps.Simplify()
            net = q.GetNetname() if isinstance(q, pcbnew.BOARD_CONNECTED_ITEM) else ""
            if not net:
                on = set()
                for p in pads:
                    if p.IsOnLayer(l) and p.GetBoundingBox().Intersects(ps.BBox()):
                        x = pcbnew.SHAPE_POLY_SET()
                        p.TransformShapeToPolygon(x, l, 0, F(0.005), pcbnew.ERROR_INSIDE)
                        x.BooleanIntersection(ps)
                        if x.OutlineCount():
                            on.add(p.GetNetname())
                if len(on) > 1:
                    print(f"note: copper drawing on {b.GetLayerName(l)} joins pads of {', '.join(sorted(on))} (a net tie?): not an obstacle")
                    continue
                net = on.pop() if on else ""
            for outline, holes in poly_rings(ps):
                if len(outline) >= 3:
                    out.append({"net": idx.get(net, -1), "layer": i, "outline": outline, "holes": holes, "policy": "keep", "name": "drawing"})
    return out


def route_layers(b, pf):
    """copper layers the router may use: router.json "route_layers" (list of names) or "auto": every outer layer plus
    every inner layer that is not a plane (a zone covering >= plane_cover of the board on that layer)"""
    cu = list(b.GetEnabledLayers().CuStack())
    want = pf.get("route_layers", "auto")
    if want != "auto":
        ids = [b.GetLayerID(n) for n in want]
        return [l for l in cu if l in ids], []
    eb = b.GetBoardEdgesBoundingBox()
    area = T(eb.GetWidth()) * T(eb.GetHeight())
    planes = []
    for l in cu:
        if l in (pcbnew.F_Cu, pcbnew.B_Cu):
            continue
        cover = max((z.Outline().Area() / 1e12 for z in b.Zones() if not z.GetIsRuleArea() and z.IsOnLayer(l)), default=0)
        if cover >= pf.get("plane_cover", 0.8) * area:
            planes.append(l)
    return [l for l in cu if l not in planes], planes


def small_vias(spec, g, what):
    """the smaller via sizes a router.json entry allows, without those the project or the drill sizes do not"""
    dmin = max(0.3, g.get("min_drill", 0.0))
    out = []
    for v in spec.get("vias", []):
        if v[1] >= dmin - 1e-9:
            out.append(v)
        else:
            print(f"{what}: via {v[0]}/{v[1]} dropped, drill under {dmin} mm")
    return out


def pin_rules(pf, pin, pads, idx, layers):
    """router.json "rules" -> the router's: pads and layers as indices"""
    out = []
    for q in pf.get("rules", []):
        chain = "chain" in q
        ps = [pin(x) for x in q.get("chain", q.get("pads", []))]
        e = {"pads": ps, "chain": chain, "first": bool(q.get("first", False))}
        on = {pads[i]["net"] for i in ps}
        if ps and (len(ps) < 2 or len(on) != 1 or -1 in on):
            sys.exit(f"router.json rules: {q}: needs at least two pads, all on one net")
        if q.get("net") is not None:
            if q["net"] not in idx:
                sys.exit(f"router.json rules: no net {q['net']}")
            e["net"] = idx[q["net"]]
            if ps and on != {e["net"]}:
                sys.exit(f"router.json rules: {q}: the pads are not on net {q['net']}")
        elif not ps:
            sys.exit(f"router.json rules: {q}: needs pads or a net")
        if "layers" in q:
            bad = [n for n in q["layers"] if n not in layers]
            if bad or not q["layers"]:
                sys.exit(f"router.json rules: {q}: not a routed layer: {', '.join(bad)}")
            e["layers"] = [layers.index(n) for n in q["layers"]]
        for k in ("max_vias", "max_length"):
            if k in q:
                e[k] = q[k]
        more = sorted(set(q) - {"pads", "chain", "net", "layers", "max_vias", "max_length", "first"})
        if more:
            print(f"warning: router.json rules: unknown {', '.join(more)} (a typo?)")
        out.append(e)
    return out


def extract(b, rules, grid, iterations, via_cost):
    """-> (the router's input, pairs, the uuid of each pad in the input)"""
    g, pf = rules["global"], rules["prefs"]
    RL, planes = route_layers(b, pf)
    rules["sources"].append(("route layers", ", ".join(b.GetLayerName(l) for l in RL), "board stack + router.json route_layers"))
    if planes:
        rules["sources"].append(("plane layers (not routed)", ", ".join(b.GetLayerName(l) for l in planes), "zone covers the board"))
    names = sorted({p.GetNetname() for f in b.GetFootprints() for p in f.Pads() if p.GetNetname()})
    idx = {n: i for i, n in enumerate(names)}
    routed = [n for n in names if n not in pf["unrouted_nets"]]
    count = Counter(p.GetNetname() for f in b.GetFootprints() for p in f.Pads())
    PAIRS = PR.pairs([n for n in routed if count[n] > 1])          # a member with one pad has nothing to route
    in_pair = {n for pr in PAIRS for n in pr}
    nets = []
    for n in names:
        c = PR.net_rule(rules, n)
        e = {"name": n, "width": c["pair_width"] if n in in_pair else c["width"],
             "clearance": max(c["clearance"], g["clearance"]),
             "pref_clearance": max(c["clearance"], g["clearance"], pf["pref_clearance"]),
             "priority": next((pf["priority"][k] for k in c["names"] if k in pf["priority"]), 1), "route": n not in pf["unrouted_nets"],
             "via_dia": c["via_dia"], "via_drill": c["via_drill"]}
        if set(c["names"]) & set(pf["critical"]):
            e["critical"] = True
        if n in in_pair:
            e["shovable"] = False
        nets.append(e)
    pads, hole_areas, pad_ids = [], [], []
    for f in b.GetFootprints():
        for p in f.Pads():
            bb = p.GetBoundingBox()
            on = [i for i, l in enumerate(RL) if p.IsOnLayer(l)]
            if not on:
                if p.GetDrillSize().x <= 0:
                    continue
                on = list(range(len(RL)))          # NPTH hole: an obstacle on every layer
            layers = [] if len(on) == len(RL) else on
            circle = p.GetShape(pcbnew.F_Cu) == pcbnew.PAD_SHAPE_CIRCLE
            d = {"net": idx.get(p.GetNetname(), -1), "x": T(bb.GetCenter().x), "y": T(bb.GetCenter().y),
                 "hw": T(bb.GetWidth()) / 2, "hh": T(bb.GetHeight()) / 2, "shape": "circle" if circle else "rect",
                 "layers": layers, "ref": f.GetReference(), "num": p.GetNumber()}
            # a long pad at another angle: its own axes instead of the bounding box
            ang = p.GetOrientation().AsDegrees() % 90
            if not circle and min(ang, 90 - ang) > 0.01 and p.GetShape(pcbnew.F_Cu) in (
                    pcbnew.PAD_SHAPE_RECTANGLE, pcbnew.PAD_SHAPE_ROUNDRECT, pcbnew.PAD_SHAPE_OVAL, pcbnew.PAD_SHAPE_CHAMFERED_RECT):
                sz, th = p.GetSize(pcbnew.F_Cu), p.GetOrientation().AsRadians()
                d["axis"] = [T(sz.x) / 2, T(sz.y) / 2, math.cos(th), -math.sin(th)]     # KiCad: y down, angle against the clock
            d["drill"], more = pad_hole(p, d["x"], d["y"], rules)
            hole_areas += more
            pads.append(d)
            pad_ids.append(UP.uid(p))
    fixed = fixed_copper(b, RL, idx)
    # neck-down (skill: "necked only at fine-pitch pads"): a track leaving a pad must fit between the pad's foreign
    # neighbours with their clearance (the larger of the two classes) and the router's half-grid margin
    marg = grid / 2
    hsh = defaultdict(list)                       # 1.5 mm buckets: the neighbour search is linear, not quadratic
    for q in pads:
        hsh[(int(q["x"] // 1.5), int(q["y"] // 1.5))].append(q)
    every = list(range(len(RL)))
    for d in pads:
        if d["net"] < 0:
            continue
        w = nets[d["net"]]["width"]
        lim = w
        if d["shape"] != "circle":
            lim = min(lim, 2 * min(d["axis"][:2] if "axis" in d else (d["hw"], d["hh"])))
        bx, by = int(d["x"] // 1.5), int(d["y"] // 1.5)
        near = [q for i in (-1, 0, 1) for j in (-1, 0, 1) for q in hsh.get((bx + i, by + j), ())]
        for q in near:
            if q is d or q["net"] == d["net"] or not (set(q["layers"] or every) & set(d["layers"] or every)):
                continue
            if abs(q["x"] - d["x"]) > 1.5 or abs(q["y"] - d["y"]) > 1.5:
                continue
            gap = ((max(abs(d["x"] - q["x"]) - q["hw"], 0)) ** 2 + (max(abs(d["y"] - q["y"]) - q["hh"], 0)) ** 2) ** 0.5
            c = max(nets[d["net"]]["clearance"], nets[q["net"]]["clearance"] if q["net"] >= 0 else 0)
            lim = min(lim, 2 * (gap - c - marg) - 0.002)
        lim = max(g["min_track"], int(lim * 100) / 100)       # 0.01 mm steps, never below the project minimum
        if lim < w - 1e-6:
            d["width"] = lim
    outline, off_board = board_outline(b, g["edge_clearance"])
    keep = rule_areas(b, RL) + off_board + hole_areas
    zones = copper_zones(b, RL, idx, pf) + copper_graphics(b, RL, idx)
    out = {"grid": grid, "outline": outline,
           "edge_clearance": g["edge_clearance"], "hole_clearance": g["hole_to_hole"], "hole_copper": g["hole_copper"],
           "layers": [b.GetLayerName(l) for l in RL],
           "via": {"dia": rules["classes"]["Default"]["via_dia"], "drill": rules["classes"]["Default"]["via_drill"], "cost": via_cost},
           "nets": nets, "pads": pads, "keepouts": keep, "zones": zones, "fixed": fixed, "iterations": iterations,
           "expand_limit": int(pf.get("expand_limit", 6_000_000)), "verbose": True}
    # preferred direction per routed layer (router.json "layer_dir": {"In2.Cu": "h", "In3.Cu": "v"})
    ld = pf.get("layer_dir", {})
    if ld:
        out["layer_dir"] = [ld.get(n, "any") for n in out["layers"]]
        out["dir_cost"] = pf.get("dir_cost", 1.0)
        rules["sources"].append(("layer directions", ", ".join(f"{n} {d}" for n, d in zip(out["layers"], out["layer_dir"])), "router.json layer_dir"))
    # fan-out vias for pour and plane nets (router.json "fanout")
    fo = pf.get("fanout") or {}
    if fo.get("nets"):
        in_pad = [i for i, q in enumerate(pads) if q["num"] and f"{q['ref']}.{q['num']}" in fo.get("in_pad", [])]
        out["fanout"] = {"nets": [idx[n] for n in fo["nets"] if n in idx], "max": fo.get("max", 1.5), "vias": small_vias(fo, g, "fanout"),
                         "in_pad": in_pad}
        rules["sources"].append(("fan-out vias", f"{', '.join(fo['nets'])} within {fo.get('max', 1.5)} mm", "router.json fanout"))
    # buses (router.json "bundles") and broadside coupling (router.json "broadside")
    out["bundles"] = bundles(pf.get("bundles", []), nets, {n for pr in PAIRS for n in pr})
    for q in out["bundles"]:
        rules["sources"].append(("bundle", ", ".join(nets[i]["name"] for i in q["nets"]), f"router.json bundles, gap {q['gap']}, order {q['order']}"))
    bs = pf.get("broadside")
    if bs:
        li = {n: i for i, n in enumerate(out["layers"])}
        lp = [[li[p], li[q]] for p, q in bs["layers"] if p in li and q in li]
        if lp:
            out["broadside"] = {"layers": lp, "max_run": bs.get("max_run", 10.0), "cost": bs.get("cost", 2.0)}
            rules["sources"].append(("broadside", f"{bs['layers']} at most {bs.get('max_run', 10.0)} mm", "router.json broadside"))
    # length rules and pin-swap groups (router.json "lengths", "swap_groups"): pads are written "U2.A1"
    at = {f"{q['ref']}.{q['num']}": i for i, q in enumerate(pads) if q["num"]}

    def pin(s):
        if s not in at:
            sys.exit(f"router.json: no pad {s}")
        return at[s]
    ls = []
    for q in pf.get("lengths", []):
        ends = [pin(x) for x in q["ends"]]
        e = {"net": pads[ends[0]]["net"], "ends": ends, "tol": q.get("tol", 0.0)}
        if "max_length" in q:
            e["max_length"] = q["max_length"]
        if "ref_ends" in q:
            e["ref_ends"] = [pin(x) for x in q["ref_ends"]]
            e["reference"] = pads[e["ref_ends"][0]]["net"]
        for es, what in ((ends, "ends"), (e.get("ref_ends", ends), "ref_ends")):
            if pads[es[0]]["net"] != pads[es[1]]["net"] or pads[es[0]]["net"] < 0:
                sys.exit(f"router.json lengths: {what} of {q} are not on one net")
        ls.append(e)
    out["lengths"] = ls
    out["swap_groups"] = [{"pads": [pin(x) for x in q["pads"]], "linked": [[pin(x) for x in l] for l in q.get("linked", [])]}
                          for q in pf.get("swap_groups", [])]
    out["rules"] = pin_rules(pf, pin, pads, idx, out["layers"])
    for q in pf.get("rules", []):
        rules["sources"].append(("connection rule", ", ".join(f"{k} {v}" for k, v in q.items()), "router.json rules"))
    out["clearances"] = [{"a": [idx[n] for n in q["a"]], "b": [idx[n] for n in q["b"]], "min": q["min"]} for q in PR.between_nets(rules, names)]
    wd = pf.get("widen") or {}
    wide = [n for n in names if any(fnmatch.fnmatchcase(n, x) for x in wd.get("nets", [])) or set(wd.get("classes", [])) & set(PR.net_rule(rules, n)["names"])]
    out["widen"] = [{"net": idx[n], "max": wd.get("max", 1.5)} for n in wide]
    if wide:
        rules["sources"].append(("widened tracks", f"{', '.join(wide)} up to {wd.get('max', 1.5)} mm", "router.json widen"))
    # pairs: each member is measured between its two pads farthest apart
    pl = []

    def far_ends(net):
        ps = [i for i, q in enumerate(pads) if q["net"] == idx[net]]
        return max(([a, c] for a in ps for c in ps if a < c), default=None,
                   key=lambda e: (pads[e[0]]["x"] - pads[e[1]]["x"]) ** 2 + (pads[e[0]]["y"] - pads[e[1]]["y"]) ** 2)
    for pn, nn in PAIRS:
        ep, en = far_ends(pn), far_ends(nn)
        if ep and en:
            gap = max(PR.net_rule(rules, pn)["pair_gap"], g["clearance"])
            pl.append({"p": idx[pn], "n": idx[nn], "gap": gap, "max_skew": pf["pair_max_skew"], "ends_p": ep, "ends_n": en})
    # a pair already laid in fixed copper (a locked block) is done; the router only couples and matches the rest
    fixed_nets = {f["net"] for f in fixed["segments"]} | {v["net"] for v in fixed["vias"]}
    pl = [q for q in pl if q["p"] not in fixed_nets and q["n"] not in fixed_nets]
    out["pairs"] = pl
    return out, PAIRS, pad_ids


def joined_by_pours(b, data, pad_ids):
    """--update: what a pour already joins needs neither a track nor a fan-out via"""
    number, skip = {u: i for i, u in enumerate(pad_ids)}, []
    with_zone = {z.GetNetname() for z in b.Zones() if not z.GetIsRuleArea()}
    for n in data["nets"]:
        if n["name"] not in with_zone:
            continue
        for k, p in enumerate(pours.pieces(b, n["name"])):
            ids = [number[UP.uid(x)] for x in p.pads if UP.uid(x) in number]
            if n["route"]:
                for i in ids:
                    data["pads"][i]["join"] = k
            elif k == 0:
                skip += ids
    if "fanout" in data:
        data["fanout"]["skip"] = skip


def bundles(spec, nets, in_pair):
    """router.json "bundles" -> [{nets (indices), order, gap}]. "auto": nets that share a name up to a trailing number
    (CPU_A0, CPU_A1, ...), at least four of them; a list: names or patterns with *"""
    free = [i for i, n in enumerate(nets) if n["route"] and n["name"] not in in_pair]
    out = []
    if spec == "auto":
        groups = {}
        for i in free:
            m = re.match(r"^(.*[A-Za-z_])(\d+)$", nets[i]["name"])
            if m and not re.match(r"^(Net-|unconnected-)", nets[i]["name"].lstrip("/")):
                groups.setdefault(m.group(1), []).append((int(m.group(2)), i))
        spec = [{"idx": [i for _, i in sorted(g)]} for _, g in sorted(groups.items()) if len(g) >= 4]
    for b in spec or []:
        ids = b.get("idx")
        if ids is None:
            ids = []
            for pat in b["nets"]:
                ids += sorted((i for i in free if fnmatch.fnmatchcase(nets[i]["name"], pat) and i not in ids),
                              key=lambda i: [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", nets[i]["name"])])
        if len(ids) >= 2:
            gap = b.get("gap") or max(nets[i]["clearance"] for i in ids)
            out.append({"nets": ids, "order": b.get("order", "auto"), "gap": gap})
    return out


def poly_rings(sps):
    """SHAPE_POLY_SET -> [(outline, [holes])] in mm"""
    def ring(ch):
        return [[round(T(ch.CPoint(k).x), 5), round(T(ch.CPoint(k).y), 5)] for k in range(ch.PointCount())]
    out = []
    for i in range(sps.OutlineCount()):
        out.append((ring(sps.Outline(i)), [ring(sps.Hole(i, h)) for h in range(sps.HoleCount(i))]))
    return out


def rule_areas(b, RL):
    """rule areas of the board and of the footprints, as polygons with holes, per routed layer"""
    zs = list(b.Zones()) + [z for f in b.GetFootprints() for z in f.Zones()]
    keep = []
    for z in zs:
        if not z.GetIsRuleArea() or not (z.GetDoNotAllowTracks() or z.GetDoNotAllowVias()):
            continue
        ls = [i for i, l in enumerate(RL) if z.IsOnLayer(l)]
        if not ls:
            continue
        keep += areas(z.Outline(), [None] if len(ls) == len(RL) else ls, bool(z.GetDoNotAllowTracks()), bool(z.GetDoNotAllowVias()))
    return keep


def zone_policy(z, pf):
    """router.json "zone_policy": {"default": "auto", "<zone name or net>": "keep" | "yield"}. auto: zones of nets left
    to the pours (unrouted_nets, e.g. GND) and zones without a net yield (they are refilled after routing); every other
    zone is kept whole (foreign tracks keep their clearance from it, its pads count as connected by it)"""
    pol = pf.get("zone_policy", {})
    for key in (z.GetZoneName(), z.GetNetname()):
        if key and key in pol:
            return pol[key]
    d = pol.get("default", "auto")
    if d != "auto":
        return d
    return "yield" if (not z.GetNetname() or z.GetNetname() in pf["unrouted_nets"]) else "keep"


def copper_zones(b, RL, idx, pf):
    """filled polygons of every copper zone on a routed layer (fill them first: the board in memory already has the
    copper that will not be kept removed)"""
    out = []
    for z in b.Zones():
        if z.GetIsRuleArea():
            continue
        pol = zone_policy(z, pf)
        for i, l in enumerate(RL):
            if not z.IsOnLayer(l):
                continue
            for outline, holes in poly_rings(z.GetFilledPolysList(l)):
                if len(outline) >= 3:
                    out.append({"net": idx.get(z.GetNetname(), -1), "layer": i, "outline": outline, "holes": holes,
                                "policy": pol, "name": z.GetZoneName()})
    return out


def keep_filter(spec, rules):
    """--keep: which existing tracks and vias stay (fixed copper): locked (default) | all | none | classes:A,B |
    nets:<file with one net name per line>"""
    if spec in ("locked", "", None):
        return lambda t: t.IsLocked()
    if spec == "all":
        return lambda t: True
    if spec == "none":
        return lambda t: False
    if spec.startswith("classes:"):
        cls = set(spec[8:].split(","))
        return lambda t: bool(cls & set(PR.net_rule(rules, t.GetNetname())["names"]))
    if spec.startswith("nets:"):
        names = {ln.strip() for ln in open(spec[5:]) if ln.strip() and not ln.startswith("#")}
        return lambda t: t.GetNetname() in names
    raise SystemExit(f"--keep {spec!r}: use locked, all, none, classes:A,B or nets:<file>")


def strip(b, keep):
    """remove every track, arc and via that is not kept; the kept ones are not touched at all"""
    n = 0
    for t in list(b.GetTracks()):
        if not keep(t):
            b.Delete(t)
            n += 1
    return n


def fixed_copper(b, RL, idx, more=None, quiet=False):
    """the tracks, arcs and vias still on the board (the kept ones) as fixed copper for the router: real segments
    (arcs as chords of at most 0.01 mm sagitta) and vias with their layer span. `more`: uuid -> further fields"""
    more = more or {}
    cu = {l: i for i, l in enumerate(RL)}
    segs, vias = [], []
    for t in b.GetTracks():
        net = idx.get(t.GetNetname(), -1)
        if t.Type() == pcbnew.PCB_VIA_T:
            top, bot = t.TopLayer(), t.BottomLayer()
            stack = list(b.GetEnabledLayers().CuStack())
            span = stack[min(stack.index(top), stack.index(bot)):max(stack.index(top), stack.index(bot)) + 1]
            ls = [cu[l] for l in span if l in cu]
            vias.append({"net": net, "x": T(t.GetX()), "y": T(t.GetY()), "dia": T(t.GetWidth(pcbnew.F_Cu)),
                         "drill": T(t.GetDrillValue()), "layers": [] if len(ls) == len(RL) else ls, **more.get(UP.uid(t), {})})
            continue
        if t.GetLayer() not in cu:
            continue
        w = T(t.GetWidth())
        if t.Type() == pcbnew.PCB_ARC_T:
            c, r = t.GetCenter(), T(t.GetRadius())
            cx, cy = T(c.x), T(c.y)
            a0 = math.atan2(T(t.GetStart().y) - cy, T(t.GetStart().x) - cx)
            ang = t.GetAngle().AsRadians()
            k = max(2, int(abs(ang) / (2 * math.acos(max(-1.0, 1 - 0.01 / max(r, 0.01))))) + 1)
            pts = [(cx + r * math.cos(a0 + ang * j / k), cy + r * math.sin(a0 + ang * j / k)) for j in range(k + 1)]
            pts[0], pts[-1] = (T(t.GetStart().x), T(t.GetStart().y)), (T(t.GetEnd().x), T(t.GetEnd().y))
        else:
            pts = [(T(t.GetStart().x), T(t.GetStart().y)), (T(t.GetEnd().x), T(t.GetEnd().y))]
        for p, q in zip(pts, pts[1:]):
            segs.append({"net": net, "layer": cu[t.GetLayer()], "width": w, "a": list(p), "b": list(q), **more.get(UP.uid(t), {})})
    if not quiet:
        print(f"fixed copper: {len(segs)} segments, {len(vias)} vias", flush=True)
    return {"segments": segs, "vias": vias}


def apply(b, res):
    """add the router's new copper (nothing is removed here: strip() did that before routing). The zones are not refilled"""
    names_layer = {b.GetLayerName(l): l for l in b.GetEnabledLayers().CuStack()}
    for s in res["segments"]:
        t = pcbnew.PCB_TRACK(b)
        t.SetStart(pcbnew.VECTOR2I(F(s["a"][0]), F(s["a"][1])))
        t.SetEnd(pcbnew.VECTOR2I(F(s["b"][0]), F(s["b"][1])))
        t.SetWidth(F(s["width"]))
        t.SetLayer(names_layer[s["layer"]])
        t.SetNet(b.FindNet(s["net"]))
        b.Add(t)
    for v in res["vias"]:
        via = pcbnew.PCB_VIA(b)
        via.SetPosition(pcbnew.VECTOR2I(F(v["x"]), F(v["y"])))
        via.SetViaType(pcbnew.VIATYPE_THROUGH)
        via.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
        via.SetWidth(F(v["dia"]))
        via.SetDrill(F(v["drill"]))
        via.SetNet(b.FindNet(v["net"]))
        b.Add(via)


def fill(b):
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())


def side_run(a, b, data, pf, join=None, **changes):
    """a short router run around the copper that is on the board now, everything else switched off. `join`: uuid ->
    fields for pads and copper. -> the router's result, its copper already on the board"""
    RL, idx = [b.GetLayerID(n) for n in data["layers"]], {n["name"]: i for i, n in enumerate(data["nets"])}
    d = dict(data, zones=[z for z in data["zones"] if z["name"] == "drawing"] + copper_zones(b, RL, idx, pf),
             fixed=fixed_copper(b, RL, idx, join, quiet=True), nets=[dict(n, route=False) for n in data["nets"]],
             pairs=[], bundles=[], lengths=[], swap_groups=[], rules=[], widen=[], direct=[], stitch=[], diagnostics=False, verbose=False, threads=1)
    d.pop("fanout", None)
    d.update(changes)
    r = Run(a.bin, d, quiet=True)
    r.p.wait()
    for t in r.ts:
        t.join()
    if r.p.returncode:
        sys.exit(f"router failed ({r.p.returncode}): {''.join(r.log)[-600:]}")
    res = json.loads(r.out)
    apply(b, res)
    return res


def finish_pours(a, b, data, pf, g, pad_ids, res, raster=True):
    """The nets left to the pours: with router.json "stitch" join their areas by vias (a raster, then one per loose
    area) and what is still loose by tracks; always look what hangs together. Everything new goes into `res`; the pads
    that are not on the main area of their net become res["open_pour"]"""
    names = [n["name"] for n in data["nets"] if not n["route"]]
    idx = {n["name"]: i for i, n in enumerate(data["nets"])}
    st = pf.get("stitch") or {}
    nets = [n for n in st.get("nets", []) if n in names]
    for n in set(st.get("nets", [])) - set(nets):
        print(f"warning: router.json stitch: {n} is no net of this board that is left to the pours")
    number = {u: i for i, u in enumerate(pad_ids)}
    count = Counter()

    def add(new, what):
        res["segments"] += new["segments"]
        res["vias"] += new["vias"]
        count[what] += len(new["vias"])
        return len(new["vias"]) + len(new["segments"])
    if nets:
        vias, pitch = small_vias(st, g, "stitch"), st.get("pitch", 2.54)
        # KiCad deletes areas without a connection when it fills: not before they had their chance
        modes = [(z, z.GetIslandRemovalMode()) for z in b.Zones() if z.GetNetname() in nets and not z.GetIsRuleArea()]
        for z, _ in modes:
            z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_NEVER)
        fill(b)
        if raster and pitch > 0:
            spots = [{"net": idx[n], "spots": s} for n in nets for s in pours.grid_spots(pours.pieces(b, n), pitch, data["outline"])]
            if spots:
                add(side_run(a, b, data, pf, stitch=spots), "raster")
        for _ in range(4):
            fill(b)
            want = []
            for n in nets:
                ps = pours.pieces(b, n)
                for p in ps[1:]:
                    if p.areas and (p.pads or p.mm2() >= 1.0):
                        s = pours.island_spots(p, ps[0])
                        if s:
                            want.append({"net": idx[n], "spots": s, "vias": vias})
            if not want or not add(side_run(a, b, data, pf, stitch=want), "areas"):
                break
        # pads that no area reaches: a track to the nearest copper of the main piece
        join, loose = {}, []
        for n in nets:
            ps = pours.pieces(b, n)
            for k, p in enumerate(ps):
                e = {"join": k + 1} if p.pads or k == 0 else {"net": -1}
                join.update({UP.uid(x): e for x in p.pads + p.vias + p.tracks})
            if any(p.pads for p in ps[1:]):
                loose.append(n)
        if loose:
            pads = [dict(p, **join.get(u, {})) for p, u in zip(data["pads"], pad_ids)]
            add(side_run(a, b, data, pf, join, pads=pads, nets=[dict(n, route=n["name"] in loose) for n in data["nets"]]), "tracks")
        for z, m in modes:
            z.SetIslandRemovalMode(m)
    fill(b)
    res["open_pour"], res["stitch_vias"] = [], count["raster"] + count["areas"]
    if nets:
        print(f"stitching {', '.join(nets)}: {count['raster']} vias in the raster, {count['areas']} for loose areas")
    for n, (total, loose, ps) in pours.check(b, names).items():
        res["open_pour"] += [[n, number[UP.uid(p)]] for p in loose if UP.uid(p) in number]
        print(f"pour {n}: {total - len(loose)} of {total} pads on the main area" + (f", {len(loose)} OPEN" if loose else ""))


def plot_open(b, data, res, path):
    """SVG of the open connections: part outlines (pad boxes) and a line from each open pad to the nearest pad of its
    net that is not open"""
    pads = data["pads"]
    eb = b.GetBoardEdgesBoundingBox()
    x0, y0, w, h = T(eb.GetLeft()), T(eb.GetTop()), T(eb.GetWidth()), T(eb.GetHeight())
    open_ = {i for _, i in res["unrouted"]}
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="{x0 - 1} {y0 - 1} {w + 2} {h + 2}" width="{int((w + 2) * 10)}">',
           f'<rect x="{x0}" y="{y0}" width="{w}" height="{h}" fill="#fff" stroke="#888" stroke-width="0.1"/>']
    for f in b.GetFootprints():
        bb = f.GetBoundingBox(False)
        out.append(f'<rect x="{T(bb.GetLeft()):.3f}" y="{T(bb.GetTop()):.3f}" width="{T(bb.GetWidth()):.3f}" '
                   f'height="{T(bb.GetHeight()):.3f}" fill="none" stroke="#bbb" stroke-width="0.05"/>')
    for p in pads:
        if p.get("ref"):
            out.append(f'<rect x="{p["x"] - p["hw"]:.3f}" y="{p["y"] - p["hh"]:.3f}" width="{2 * p["hw"]:.3f}" '
                       f'height="{2 * p["hh"]:.3f}" fill="#ccc"/>')
    for i in open_:
        p = pads[i]
        mates = [q for k, q in enumerate(pads) if q["net"] == p["net"] and k not in open_ and q.get("ref")]
        if mates:
            q = min(mates, key=lambda q: (q["x"] - p["x"]) ** 2 + (q["y"] - p["y"]) ** 2)
            out.append(f'<line x1="{p["x"]:.3f}" y1="{p["y"]:.3f}" x2="{q["x"]:.3f}" y2="{q["y"]:.3f}" stroke="#d00" stroke-width="0.12"/>')
        out.append(f'<circle cx="{p["x"]:.3f}" cy="{p["y"]:.3f}" r="0.35" fill="none" stroke="#d00" stroke-width="0.1"/>')
        out.append(f'<text x="{p["x"] + 0.4:.3f}" y="{p["y"] - 0.4:.3f}" font-size="0.7" fill="#d00">'
                   f'{data["nets"][p["net"]]["name"]} {p.get("ref", "")}.{p.get("num", "")}</text>')
    out.append("</svg>")
    open(path, "w").write("\n".join(out))
    print(f"open connections: {len(open_)} -> {path}")


def plot_congestion(data, res, base):
    """negotiation history per layer: <base>.congestion.json and one greyscale-to-red PNG per layer (10 px per mm square)"""
    c = res.get("congestion")
    if not c:
        return
    json.dump(dict(c, names=data["layers"]), open(base + ".congestion.json", "w"))
    top = max((max(l) for l in c["layers"]), default=0) or 1.0
    px = 10
    for name, lay in zip(data["layers"], c["layers"]):
        rows = []
        for j in range(c["ny"]):
            row = b"".join((lambda f: bytes((255, int(255 * (1 - f)), int(255 * (1 - f)))))((lay[j * c["nx"] + i] / top) ** 0.5) * px
                           for i in range(c["nx"]))
            rows += [b"\0" + row] * px

        def chunk(k, d):
            return struct.pack(">I", len(d)) + k + d + struct.pack(">I", zlib.crc32(k + d))
        head = struct.pack(">IIBBBBB", c["nx"] * px, c["ny"] * px, 8, 2, 0, 0, 0)
        fn = f"{base}.{name.replace('.', '_')}.congestion.png"
        open(fn, "wb").write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", head) + chunk(b"IDAT", zlib.compress(b"".join(rows))) + chunk(b"IEND", b""))
    print(f"congestion: {base}.congestion.json and one PNG per layer")


def run_drc(path):
    """kicad-cli DRC with zone refill; prints the error count by type and the unconnected items"""
    cli = shutil.which("kicad-cli") or "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli"
    if not os.path.exists(cli):
        print("--drc: kicad-cli not found")
        return
    rep = os.path.splitext(path)[0] + ".drc.json"
    subprocess.run([cli, "pcb", "drc", "--severity-all", "--refill-zones", "--format", "json", "-o", rep, path],
                   capture_output=True, text=True)
    try:
        d = json.load(open(rep))
    except (OSError, ValueError):
        print("--drc: no report written")
        return
    errs = Counter(v["type"] for v in d.get("violations", []) if v.get("severity") == "error")
    warns = sum(1 for v in d.get("violations", []) if v.get("severity") != "error")
    unc = d.get("unconnected_items", [])
    print(f"DRC: {sum(errs.values())} errors {dict(errs)}, {warns} warnings, {len(unc)} unconnected items -> {rep}")
    for u in unc[:20]:
        print("  unconnected:", " / ".join(i.get("description", "") for i in u.get("items", [])))


class Run:
    """one sxroute process; its progress lines ("[  12.3 s] round 2: ...") go to stderr while it works"""

    def __init__(self, binary, data, tag="", quiet=False):
        self.t0, self.log, self.out, self.data, self.quiet = time.time(), [], "", data, quiet
        # a session of its own: an interrupt from the keyboard reaches it only through ask_to_stop
        self.p = subprocess.Popen([binary], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, start_new_session=True)
        self.ts = [threading.Thread(target=f, daemon=True) for f in (lambda: self._err(tag), self._read, self._write)]
        for t in self.ts:
            t.start()

    def _err(self, tag):
        for ln in self.p.stderr:
            self.log.append(ln)
            if ln.startswith("warning") or (not self.quiet and ln.startswith(("[", "memory"))):
                sys.stderr.write(tag + ln)
                sys.stderr.flush()

    def _read(self):
        self.out = self.p.stdout.read()

    def _write(self):
        try:
            self.p.stdin.write(json.dumps(self.data))
            self.p.stdin.close()
        except BrokenPipeError:
            pass                                      # it refused to start (e.g. mem_limit); the return code says so

    def done(self):
        return self.p.poll() is not None and not any(t.is_alive() for t in self.ts)

    def ask_to_stop(self):
        """the router ends as soon as it can and writes the best state it has"""
        if self.p.poll() is None:
            self.p.send_signal(signal.SIGINT)

    def stop(self):
        self.p.kill()
        self.p.wait()
        for t in self.ts:
            t.join()


def route_tries(a, data):
    """up to 1 + --retries runs, --jobs at the same time: the first clean result (or one whose open pads no try can
    connect) wins and stops the others, otherwise the best one counts. After an interrupt (Ctrl-C, SIGTERM) the runs end
    with what they have and no further one starts; a second interrupt ends everything at once.
    Returns (result, log, "seed .., batch ..") or (None, reason, "")."""
    cores = os.cpu_count() or 2
    x0, y0, x1, y1 = data["outline"]
    mcells = (x1 - x0) * (y1 - y0) / data["grid"] ** 2 * len(data["layers"]) / 1e6
    fit = int(float(data.get("mem_limit") or 8) / (0.9 + 0.03 * mcells))        # GB per run, rough
    jobs = max(1, min(a.jobs, 1 + a.retries, fit))
    # another number of nets routed together changes tight spots more than another seed does
    todo = [(a.seed + k, (4, 16, 1, 8)[k % 4]) for k in range(1 + a.retries)]
    running, best, why = [], None, "every try ran over the time limit"
    asked = []

    def on_signal(sig, _):
        if asked:
            raise KeyboardInterrupt
        asked.append(sig)
        print("stopping: the best state so far is written (once more: end at once)", flush=True)
        todo.clear()
        for _, r in running:
            r.ask_to_stop()
    before = {s: signal.signal(s, on_signal) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        while todo or running:
            while todo and len(running) < jobs:
                sd, bt = todo.pop(0)
                name = f"seed {sd}, batch {bt}"
                running.append((name, Run(a.bin, dict(data, seed=sd, batch=bt, threads=max(1, cores // jobs)),
                                          f"{name}: " if jobs > 1 else "")))
            time.sleep(0.05)
            for e in list(running):
                name, r = e
                if not r.done():
                    if time.time() - r.t0 > a.timeout + 120:          # it should have ended by itself
                        r.stop()
                        running.remove(e)
                        print(f"{name}: over {a.timeout:.0f} s", flush=True)
                    continue
                running.remove(e)
                log = "".join(r.log)
                if r.p.returncode:
                    why = f"router failed ({r.p.returncode}): {log[-600:]}"
                    print(f"{name}: {why}", flush=True)
                    continue
                c = json.loads(r.out)
                print(f"{name}: {len(c['unrouted'])} pad(s) open, {c['conflicts']} conflicts, {time.time() - r.t0:.0f} s"
                      + (f" (stopped: {c['stats']['stopped']})" if c["stats"].get("stopped") else ""), flush=True)
                if best is None or (len(c["unrouted"]), c["conflicts"]) < (len(best[0]["unrouted"]), best[0]["conflicts"]):
                    best = (c, log, name)
                if not c["unrouted"] and not c["conflicts"]:
                    return best
                if not c["conflicts"] and len(c["unrouted"]) == c["stats"]["hopeless"]:
                    print("every open pad is closed in by fixed things: another try cannot connect it", flush=True)
                    return best
    finally:
        for s, h in before.items():
            signal.signal(s, h)
        for _, r in running:
            r.stop()
    return best or (None, why, "")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("inp")
    ap.add_argument("out")
    ap.add_argument("--bin", default=None, help="sxroute binary (default: $SXROUTE, router/target/release, ../bin)")
    ap.add_argument("--router-json", default=None, help="router preferences (default: router.json next to the board, then router.default.json)")
    ap.add_argument("--grid", type=float, default=None)
    ap.add_argument("--iterations", type=int, default=None)
    ap.add_argument("--via-cost", type=float, default=None)
    ap.add_argument("--chain", type=int, default=None, help="chained rip-up: at most this many nets routed again (default: router.json)")
    ap.add_argument("--off", default="", help="comma list of features to switch off: pathfinder,ripup,shove,pulltight,pairs")
    ap.add_argument("--layer-cost", default="", help="cost factors per layer, e.g. 1,1.3")
    ap.add_argument("--apply", default="", help="router output .json to write into the board instead of routing")
    ap.add_argument("--extract-only", action="store_true", help="write <out>.in.json and <out>.rules.md, do not route")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--retries", type=int, default=3, help="further tries while pads stay open, each with the next seed and "
                    "another batch size (tight spots such as crossing pair pins depend on both)")
    ap.add_argument("--jobs", type=int, default=1, help="tries at the same time (fewer when the "
                    "memory limit asks for it). Above 1 the first clean result wins, so it can differ between runs")
    ap.add_argument("--keep", default="locked", help="existing tracks and vias that stay as fixed copper: locked "
                    "(default), all, none, classes:Clock,Power, nets:<file>")
    ap.add_argument("--update", action="store_true", help="the board is routed and something has changed: keep all copper that "
                    "still fits the nets and rules, release the rest, route what is open; <out>.update.json lists both")
    ap.add_argument("--mem-limit", type=float, default=None, help="GB; the router refuses to start above it")
    ap.add_argument("--timeout", type=float, default=3600, help="seconds per router run; over it the run ends with the best state it has")
    ap.add_argument("--drc", action="store_true", help="run kicad-cli DRC (zones refilled) on the result and print it")
    ap.add_argument("--plot", action="store_true", help="write <out>.open.svg (open connections over the parts) and "
                    "<out>.congestion.json / .<layer>.png (where the nets fought for room), and name the nets in the way")
    a = ap.parse_args()
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    b = pcbnew.LoadBoard(a.inp)
    base = os.path.splitext(a.inp)[0]
    rules = PR.load(a.inp, a.router_json)
    pf = rules["prefs"]
    read_net_classes(b, rules)
    if a.update:
        if a.keep != "locked" or a.apply:
            sys.exit("--update keeps all copper that fits: not together with --keep or --apply")
        a.keep = "all"
    removed = strip(b, keep_filter(a.keep, rules))
    print(f"--keep {a.keep}: {len(list(b.GetTracks()))} tracks/vias kept, {removed} removed", flush=True)

    def save():
        b.Save(a.out)
        ob = os.path.splitext(a.out)[0]
        for ext in (".kicad_pro", ".kicad_dru"):
            if os.path.exists(base + ext):
                shutil.copy(base + ext, ob + ext)
    if a.apply:
        res = json.load(open(a.apply))
        apply(b, res)
        fill(b)
        for n, (total, loose, _) in pours.check(b, [n for n in pf["unrouted_nets"] if b.FindNet(n)]).items():
            print(f"pour {n}: {total - len(loose)} of {total} pads on the main area" + (f", {len(loose)} OPEN" if loose else ""))
        save()
        print(f"applied {a.apply}: {len(res['segments'])} pieces, {len(res['vias'])} vias -> {a.out}")
        if a.drc:
            run_drc(a.out)
        return
    a.bin = PR.find_bin(a.bin)
    change = {}
    if a.update:
        freed, renamed, warn = UP.settle(b)
        with tempfile.TemporaryDirectory() as t:
            more, w = UP.release_errors(b, a.inp, t)
        change = {"released": freed + more, "renamed": renamed}
        for old, new, k in renamed:
            print(f"update: {k} pieces of {old or 'no net'} now belong to {new}")
        for q in change["released"]:
            print(f"update: released {q['kind']} of {q['net'] or 'no net'} at {q['a'][0]}, {q['a'][1]}: {q['why']}")
        for x in warn + w:
            print("warning: update:", x)
    fill(b)          # zone fills as they will be around the kept copper
    data, PAIRS, pad_ids = extract(b, rules, *(pf[k] if v is None else v for k, v in (("grid", a.grid), ("iterations", a.iterations), ("via_cost", a.via_cost))))
    if a.mem_limit is not None:
        data["mem_limit"] = a.mem_limit
    elif "mem_limit" in pf:
        data["mem_limit"] = pf["mem_limit"]
    data["chain"] = pf["chain"] if a.chain is None else a.chain
    data["chain_stall"], data["chain_time"], data["time_limit"] = pf["chain_stall"], pf["chain_time"], a.timeout
    if a.update:
        joined_by_pours(b, data, pad_ids)
    rep = PR.report(rules, PAIRS)
    open(os.path.splitext(a.out)[0] + ".rules.md", "w").write(f"# Rules used for {os.path.basename(a.out)}\n\n{rep}\n")
    for name, why in rules["ignored"]:
        print(f"warning: router.json: {name}: {why}" if why.startswith("unknown key") else f"warning: rule '{name}' is ignored: {why}")
    for p in rules["problems"]:
        print("RULE PROBLEM:", p)
    if rules["problems"]:
        sys.exit("fix the project rules first")
    print(f"rules: {len(rules['sources'])} from the project and router.json, {len(rules['ignored'])} ignored, "
          f"pairs {PAIRS} -> {os.path.splitext(a.out)[0]}.rules.md")
    for f in filter(None, a.off.split(",")):
        if f == "pairs":
            data["pairs"] = []
        else:
            data[f] = False
    if a.layer_cost:
        data["layer_cost"] = [float(x) for x in a.layer_cost.split(",")]
    ix = {f"{p.get('ref')}.{p.get('num')}": i for i, p in enumerate(data["pads"]) if p.get("ref")}
    data["direct"] = [{"a": ix[x], "b": ix[y], "max": m} for x, y, m in pf.get("variants", {}).get("direct", []) if x in ix and y in ix]
    data["diagnostics"] = a.plot
    jin = os.path.splitext(a.out)[0] + ".in.json"
    json.dump(data, open(jin, "w"))
    kz = sum(1 for z in data["zones"] if z["policy"] == "keep")
    print(f"{len(data['nets'])} nets ({sum(n['route'] for n in data['nets'])} routed), {len(data['pads'])} pads, "
          f"{len(data['keepouts'])} rule areas, {kz} kept / {len(data['zones']) - kz} yielding zone polygons -> {jin}", flush=True)
    if a.extract_only:
        return
    t0 = time.time()
    res, log, name = route_tries(a, data)
    if res is None:
        sys.exit("router: " + log)
    sys.stderr.write(log[-4000:])
    print(f"{name} used", flush=True)
    jout = os.path.splitext(a.out)[0] + ".out.json"
    json.dump(res, open(jout, "w"))
    print(f"routed in {time.time() - t0:.1f} s: {len(res['segments'])} pieces, {len(res['vias'])} vias, "
          f"length {res['length']:.0f} mm, conflicts {res['conflicts']}, unrouted pads {len(res['unrouted'])}", flush=True)
    keys = [(p.get("ref", "?"), p.get("num", "")) for p in data["pads"]]
    for n, i in res["unrouted"]:
        print(f"  unrouted: {n} {keys[i][0]}.{keys[i][1]}")
    for n, pt in res.get("unrouted_copper", []):
        print(f"  unrouted: {n} fixed copper at {pt[0]:.2f}, {pt[1]:.2f}")
    for n, i in res.get("fanout_failed", []):
        print(f"  no fan-out via: {n} {keys[i][0]}.{keys[i][1]}")
    for q in res.get("bundles", []):
        print(f"  bundle {q['nets'][0]} .. {q['nets'][-1]} ({len(q['nets'])}): {q['crossings']} crossings, {q['same_layer']} on the same layer")
    for x, y, run in res.get("broadside", [])[:10]:
        print(f"  broadside {x} / {y}: {run:.2f} mm")
    parts = {}
    for n, i in res["unrouted"]:
        parts[keys[i][0]] = parts.get(keys[i][0], 0) + 1
    if parts:
        print("  open pads per part:", ", ".join(f"{k}: {v}" for k, v in sorted(parts.items(), key=lambda e: (-e[1], e[0]))))
    for q in res.get("lengths", []):
        want = [f"max {q['max_length']}"] if q["max_length"] is not None else []
        want += [f"{q['reference']} {q['ref_length'] or -1:.2f} +/- {q['tol']}"] if q["reference"] else []
        print(f"  length {q['net']}: {q['length']:.2f} mm ({', '.join(want)}), {q['bumps']} bump(s): {'ok' if q['ok'] else 'NOT MET'}")
    for n, by in res.get("blocked_by", []):
        if by:
            print(f"  {n}: way held by {', '.join(by[:8])}")
    for q in res.get("closed_by", []):
        print(f"  {q['net']} {'.'.join(keys[q['pad']])} is closed in by fixed things, nearest first:")
        for w in q["by"]:
            what = w["kind"] + (f" {'.'.join(keys[w['pad']])}" if w["pad"] is not None else "") + (f" of {w['net']}" if w["net"] else "")
            print(f"    {what} at {w['x']:.2f}, {w['y']:.2f} ({w['distance']:.2f} mm away)")
    for q in res.get("rules", []):
        what = " - ".join(".".join(keys[i]) for i in q["pads"]) or "whole net"
        size = "open" if q["length"] is None else f"{q['length']:.2f} mm, {q['vias']} via(s)"
        print(f"  rule {q['net']} {what}: {size}: {'ok' if q['ok'] else 'NOT MET: ' + q['why']}")
    if res.get("swaps"):
        sw = os.path.splitext(a.out)[0] + ".swaps.csv"
        with open(sw, "w") as fh:
            fh.write("net,old_pin,new_pin\n")
            for n, p, q in res["swaps"]:
                fh.write(f"{n},{'.'.join(keys[p])},{'.'.join(keys[q])}\n")
        print(f"  pin swap: {len(res['swaps'])} pins changed -> {sw}. The netlist is NOT changed: until the schematic follows, "
              "the board shows shorts at these pins")
    for pr in res.get("pairs", []):
        print(f"  pair {pr['p']} / {pr['n']}: {pr['len_p']:.3f} / {pr['len_n']:.3f} mm, skew {'unknown (open)' if pr['skew'] is None else format(pr['skew'], '.3f') + ' mm'}, {pr['bumps']} bump(s)")
    print("  stats:", json.dumps(res.get("stats", {})))
    apply(b, res)
    finish_pours(a, b, data, pf, rules["global"], pad_ids, res, raster=not a.update)
    json.dump(res, open(jout, "w"))
    save()
    for n, i in res["open_pour"]:
        print(f"  not on the main area: {n} {'.'.join(keys[i])}")
    print(f"open connections: {len(res['unrouted'])} pads of routed nets, {len(res['open_pour'])} pads at the pours")
    if a.update:
        change["new"] = [dict(s, kind="track") for s in res["segments"]] + [dict(v, kind="via") for v in res["vias"]]
        json.dump(change, open(os.path.splitext(a.out)[0] + ".update.json", "w"), indent=1)
        print(f"update: {len(change['released'])} pieces released, {len(change['new'])} new -> {os.path.splitext(a.out)[0]}.update.json")
    print("->", a.out)
    if a.plot:
        plot_open(b, data, res, os.path.splitext(a.out)[0] + ".open.svg")
        plot_congestion(data, res, os.path.splitext(a.out)[0])
    if a.drc:
        run_drc(a.out)


if __name__ == "__main__":
    main()
