"""Nets left to the copper pours (router.json "unrouted_nets", typically GND): does everything hang together?

KiCad's own connectivity counts all islands of one zone as one thing, so this looks at the filled polygons themselves:
  pieces(b, net)            the connected pieces of a net: pads, vias, tracks and single filled areas
  check(b, nets, pads)      pads that are not on the main piece of their net
  grid_spots, island_spots  where stitching vias could go (the router decides where they are legal)
"""
import math
from collections import defaultdict

import pcbnew

T, F = pcbnew.ToMM, pcbnew.FromMM
SLACK = 2000            # nm: copper that overlaps by less than this does not count as joined


class Area:
    """one filled polygon of a zone on one layer"""

    def __init__(self, layer, poly):
        self.layer, self.poly = layer, poly
        bb = poly.BBox()
        self.box = (bb.GetLeft(), bb.GetTop(), bb.GetRight(), bb.GetBottom())
        self.mm2 = poly.Area() / 1e12

    def near(self, box, d=0):
        a = self.box
        return a[0] <= box[2] + d and box[0] <= a[2] + d and a[1] <= box[3] + d and box[1] <= a[3] + d

    def has(self, x, y):
        """is the point (nm) inside?"""
        return self.near((x, y, x, y)) and self.poly.Contains(pcbnew.VECTOR2I(int(x), int(y)))


class Piece:
    def __init__(self):
        self.pads, self.vias, self.tracks, self.areas = [], [], [], []

    def mm2(self):
        return sum(a.mm2 for a in self.areas)


def areas(b, net):
    out = []
    for z in b.Zones():
        if z.GetIsRuleArea() or z.GetNetname() != net:
            continue
        for l in z.GetLayerSet().CuStack():
            ps = z.GetFilledPolysList(l)
            out += [Area(l, ps.Subset(i, i + 1)) for i in range(ps.OutlineCount()) if ps.Outline(i).PointCount() > 2]
    return out


def box_of(it):
    bb = it.GetBoundingBox()
    return bb.GetLeft(), bb.GetTop(), bb.GetRight(), bb.GetBottom()


def chords(t):
    """a track as straight pieces (an arc as chords)"""
    if t.Type() != pcbnew.PCB_ARC_T:
        return [pcbnew.SEG(t.GetStart(), t.GetEnd())]
    c, r = t.GetCenter(), t.GetRadius()
    a0, ang = math.atan2(t.GetStart().y - c.y, t.GetStart().x - c.x), t.GetAngle().AsRadians()
    k = max(4, int(abs(ang) / 0.2) + 1)
    ps = [pcbnew.VECTOR2I(int(c.x + r * math.cos(a0 + ang * i / k)), int(c.y + r * math.sin(a0 + ang * i / k))) for i in range(k + 1)]
    return [pcbnew.SEG(p, q) for p, q in zip(ps, ps[1:])]


def pieces(b, net, tracks=None):
    """-> the pieces of a net, the main one first (most filled area, then most pads). `tracks`: only these"""
    cu = list(b.GetEnabledLayers().CuStack())
    ars = areas(b, net)
    pads = [p for f in b.GetFootprints() for p in f.Pads() if p.GetNetname() == net and any(p.IsOnLayer(l) for l in cu)]
    trk = [t for t in (b.GetTracks() if tracks is None else tracks) if t.GetNetname() == net]
    items = ars + pads + trk
    up = list(range(len(items)))

    def find(i):
        while up[i] != i:
            up[i] = up[up[i]]
            i = up[i]
        return i
    kind = ["a"] * len(ars) + ["p"] * len(pads) + ["v" if t.Type() == pcbnew.PCB_VIA_T else "t" for t in trk]
    boxes = [a.box for a in ars] + [box_of(x) for x in pads + trk]
    on = [{a.layer} for a in ars] + [{l for l in cu if x.IsOnLayer(l)} for x in pads + trk]
    shapes = {}

    def pad_shape(i, l):
        if (i, l) not in shapes:
            s = pcbnew.SHAPE_POLY_SET()
            items[i].TransformShapeToPolygon(s, l, 0, F(0.005), pcbnew.ERROR_INSIDE)
            shapes[i, l] = s
        return shapes[i, l]
    segs = {i: chords(items[i]) for i in range(len(items)) if kind[i] == "t"}

    def ball(i):
        return items[i].GetPosition(), items[i].GetWidth(items[i].TopLayer()) // 2 - SLACK

    def poly_meets(poly, j, l):
        """does the thing j (a pad, via or track) touch the polygon on layer l?"""
        if kind[j] == "p":
            s = pcbnew.SHAPE_POLY_SET(pad_shape(j, l))
            s.BooleanIntersection(poly)
            return s.OutlineCount() > 0
        if kind[j] == "v":
            at, r = ball(j)
            return poly.Collide(at, r)
        return any(poly.Collide(s, items[j].GetWidth() // 2 - SLACK) for s in segs[j])

    def touch(i, j):
        """i comes before j in the order areas, pads, tracks"""
        both = on[i] & on[j]
        if not both:
            return False
        if kind[i] == "a":
            if kind[j] == "a":      # two zones of the net that meet
                s = pcbnew.SHAPE_POLY_SET(items[i].poly)
                s.Inflate(SLACK, pcbnew.CORNER_STRATEGY_ALLOW_ACUTE_CORNERS, F(0.005))
                s.BooleanIntersection(items[j].poly)
                return s.OutlineCount() > 0
            return poly_meets(items[i].poly, j, items[i].layer)
        if kind[i] == "p":
            return any(poly_meets(pad_shape(i, l), j, l) for l in both)
        if kind[i] == "v" or kind[j] == "v":
            v, o = (i, j) if kind[i] == "v" else (j, i)
            at, r = ball(v)
            if kind[o] == "v":
                p, r2 = ball(o)
                return math.hypot(p.x - at.x, p.y - at.y) <= r + r2
            return any(s.Distance(at) <= r + items[o].GetWidth() // 2 for s in segs[o])
        d = (items[i].GetWidth() + items[j].GetWidth()) // 2 - SLACK
        return any(s.Distance(u) <= d for s in segs[i] for u in segs[j])
    # candidates by squares of 2 mm; the areas are few and large, they are asked directly
    sq = defaultdict(list)
    step = F(2.0)
    for i, bx in enumerate(boxes):
        if kind[i] == "a":
            near = [k for k in range(i) if ars[k].near(bx, SLACK)]
        else:
            cells = [(x, y) for x in range(bx[0] // step, bx[2] // step + 1) for y in range(bx[1] // step, bx[3] // step + 1)]
            near = [k for k in range(len(ars)) if ars[k].near(bx)]
            near += sorted({k for c in cells for k in sq[c] if boxes[k][0] <= bx[2] and bx[0] <= boxes[k][2] and boxes[k][1] <= bx[3] and bx[1] <= boxes[k][3]})
            for c in cells:
                sq[c].append(i)
        for k in near:
            if find(k) == find(i):
                continue
            if touch(k, i):
                up[find(i)] = find(k)
    got = defaultdict(Piece)
    for i, x in enumerate(items):
        p = got[find(i)]
        {"a": p.areas, "p": p.pads, "v": p.vias, "t": p.tracks}[kind[i]].append(x)
    return sorted(got.values(), key=lambda p: (-p.mm2(), -len(p.pads), -len(p.vias)))


def check(b, nets):
    """-> {net: (pads in all, [pads that are not on the main piece], pieces)} for the nets with at least two pads"""
    out = {}
    for net in nets:
        ps = pieces(b, net)
        n = sum(len(p.pads) for p in ps)
        if n > 1:
            out[net] = (n, [q for p in ps[1:] for q in p.pads], ps)
    return out


def grid_spots(ps, pitch, box):
    """one entry per square of `pitch` mm where the net has filled area on at least two layers and no via or plated hole
    yet: the points to try, the middle of the square first"""
    ars = [a for p in ps for a in p.areas]
    holes = [x.GetPosition() for p in ps for x in p.vias + [q for q in p.pads if q.GetDrillSize().x > 0]]
    taken = {(math.floor(T(h.x) / pitch), math.floor(T(h.y) / pitch)) for h in holes}
    d = pitch / 4
    tries = [(0, 0), (d, 0), (-d, 0), (0, d), (0, -d), (d, d), (-d, -d), (d, -d), (-d, d)]
    out = []
    for i in range(math.floor(box[0] / pitch), math.ceil(box[2] / pitch)):
        for j in range(math.floor(box[1] / pitch), math.ceil(box[3] / pitch)):
            if (i, j) in taken:
                continue
            spots = []
            for dx, dy in tries:
                x, y = (i + 0.5) * pitch + dx, (j + 0.5) * pitch + dy
                if len({a.layer for a in ars if a.has(F(x), F(y))}) > 1:
                    spots.append([round(x, 4), round(y, 4)])
            if spots:
                out.append(spots)
    return out


def island_spots(piece, main, step=0.2, most=400):
    """points where a via joins a loose piece to the main one: inside filled areas of both, on different layers. The ones
    nearest to a pad of the piece come first"""
    out = []
    for a in piece.areas:
        others = [m for m in main.areas if m.layer != a.layer and m.near(a.box)]
        if not others:
            continue
        pads = [p.GetPosition() for p in piece.pads if p.IsOnLayer(a.layer)] or [a.poly.BBox().GetCenter()]
        d = F(step)
        for x in range(a.box[0] // d * d + d // 2, a.box[2], d):
            for y in range(a.box[1] // d * d + d // 2, a.box[3], d):
                if a.has(x, y) and any(m.has(x, y) for m in others):
                    out.append((min(math.hypot(x - p.x, y - p.y) for p in pads), [round(T(x), 4), round(T(y), 4)]))
    out.sort()
    return [s for _, s in out[:: max(1, len(out) // most)]]
