"""--update: a routed board after a change of the schematic, the placement or the rules. All copper stays, except what
does not fit any more:
  1. tracks whose net has only been renamed take the new name (settle);
  2. tracks that end on a pad of another net go, with the dangling rests this leaves (settle);
  3. tracks and vias in a DRC error go the same way (release_errors).
Locked copper is never removed, only named. A board without a change comes out with the same copper.
"""
import json
import math
import os
import shutil
import subprocess
from collections import Counter, defaultdict

import pcbnew
from pours import SLACK, box_of, chords

T, F = pcbnew.ToMM, pcbnew.FromMM
# errors that new tracks do not mend
NOT_COPPER = {"track_dangling", "via_dangling", "unconnected_items"}


def uid(x):
    return x.m_Uuid.AsString()


def is_via(t):
    return t.Type() == pcbnew.PCB_VIA_T


def describe(b, t, why=""):
    d = {"net": t.GetNetname(), "kind": "via" if is_via(t) else "track", "a": [round(T(t.GetStart().x), 4), round(T(t.GetStart().y), 4)]}
    if not is_via(t):
        d.update(layer=b.GetLayerName(t.GetLayer()), b=[round(T(t.GetEnd().x), 4), round(T(t.GetEnd().y), 4)])
    return dict(d, why=why) if why else d


class Copper:
    """the tracks and vias of a board, the pads they touch and the tracks of their net they touch"""

    def __init__(self, b):
        self.b = b
        self.cu = list(b.GetEnabledLayers().CuStack())
        self.items = {uid(t): t for t in b.GetTracks()}
        self.gone = {}                      # uuid -> description of a released piece
        self.segs = {u: [] if is_via(t) else chords(t) for u, t in self.items.items()}
        self.on = {u: {l for l in self.cu if t.IsOnLayer(l)} for u, t in self.items.items()}
        self.squares, self.step = defaultdict(list), F(2.0)
        for u, t in self.items.items():
            for c in self.cells(box_of(t)):
                self.squares[c].append(u)
        self.pads = defaultdict(list)       # uuid -> pads whose copper it touches
        for f in b.GetFootprints():
            for p in f.Pads():
                self.find_tracks(p)
        self.mates = {u: [] for u in self.items}
        for u, t in self.items.items():
            for v in self.near(box_of(t)):
                if v > u and self.items[v].GetNetCode() == t.GetNetCode() and self.touch(u, v):
                    self.mates[u].append(v)
                    self.mates[v].append(u)

    def cells(self, bx):
        s = self.step
        return [(x, y) for x in range(bx[0] // s, bx[2] // s + 1) for y in range(bx[1] // s, bx[3] // s + 1)]

    def near(self, bx):
        return sorted({u for c in self.cells(bx) for u in self.squares[c]})

    def radius(self, u):
        t = self.items[u]
        return (t.GetWidth(t.TopLayer()) if is_via(t) else t.GetWidth()) // 2

    def find_tracks(self, p):
        shape = {}
        for u in self.near(box_of(p)):
            t, r = self.items[u], self.radius(u) - SLACK
            for l in self.on[u]:
                if not p.IsOnLayer(l):
                    continue
                if l not in shape:
                    shape[l] = pcbnew.SHAPE_POLY_SET()
                    p.TransformShapeToPolygon(shape[l], l, 0, F(0.005), pcbnew.ERROR_INSIDE)
                if shape[l].Collide(t.GetPosition(), r) if is_via(t) else any(shape[l].Collide(s, r) for s in self.segs[u]):
                    self.pads[u].append(p)
                    break

    def touch(self, u, v):
        if not self.on[u] & self.on[v]:
            return False
        d = self.radius(u) + self.radius(v) - SLACK
        a, c = self.items[u], self.items[v]
        if is_via(a) and is_via(c):
            return math.hypot(a.GetX() - c.GetX(), a.GetY() - c.GetY()) <= d
        if is_via(a) or is_via(c):
            at = (a if is_via(a) else c).GetPosition()
            return any(s.Distance(at) <= d for s in self.segs[v if is_via(a) else u])
        return any(s.Distance(q) <= d for s in self.segs[u] for q in self.segs[v])

    def clusters(self):
        """tracks and vias of one net that touch each other"""
        seen = set()
        for u in self.items:
            if u in seen:
                continue
            seen.add(u)
            got = [u]
            for x in got:
                more = [v for v in self.mates[x] if v not in seen]
                seen.update(more)
                got += more
            yield got

    def in_zone(self, t, at):
        return any(not z.GetIsRuleArea() and z.GetNetCode() == t.GetNetCode() and any(z.IsOnLayer(l) for l in self.cu if t.IsOnLayer(l))
                   and z.Outline().Contains(at) for z in self.b.Zones())

    def loose(self, u):
        """does the piece end in nothing? (a track end or a via that joins at most one other thing)"""
        t = self.items[u]
        mates = [v for v in self.mates[u] if v not in self.gone]
        own = [p for p in self.pads[u] if p.GetNetCode() == t.GetNetCode()]
        if is_via(t):
            return len(mates) + len(own) < 2 and not self.in_zone(t, t.GetPosition())
        r = self.radius(u)
        for at in (t.GetStart(), t.GetEnd()):
            held = any((math.hypot(self.items[v].GetX() - at.x, self.items[v].GetY() - at.y) if is_via(self.items[v]) else
                        min(s.Distance(at) for s in self.segs[v])) <= r + self.radius(v) - SLACK for v in mates)
            if not held and not any(p.HitTest(at, r) for p in own) and not self.in_zone(t, at):
                return True
        return False

    def release(self, uuids, why):
        """take pieces out, then the rests that dangle because of it"""
        todo = [(u, why) for u in uuids]
        while todo:
            u, w = todo.pop()
            if u in self.gone or self.items[u].IsLocked():
                continue
            self.gone[u] = describe(self.b, self.items[u], w)
            todo += [(v, "rest of a released track") for v in self.mates[u] if v not in self.gone and self.loose(v)]

    def delete(self):
        for u in self.gone:
            self.b.Delete(self.items[u])
        return list(self.gone.values())


def settle(b):
    """steps 1 and 2 -> (released pieces, renamed [(old, new, pieces)], warnings)"""
    c = Copper(b)
    known = {p.GetNetname() for f in b.GetFootprints() for p in f.Pads()}
    renamed, warn = Counter(), []
    for group in list(c.clusters()):
        name = c.items[group[0]].GetNetname()
        count = Counter(q for q in {uid(p): p.GetNetname() for u in group for p in c.pads[u]}.values())
        if not count and name in known or set(count) == {name}:
            continue
        real = {n: k for n, k in count.items() if n}
        if not real:
            c.release(group, "its net has no pad here any more")
        else:
            if name not in real:
                new = min(real, key=lambda n: (-real[n], n))
                for u in group:
                    c.items[u].SetNet(b.FindNet(new))
                renamed[name, new] += len(group)
                name = new
            wrong = [u for u in group if any(p.GetNetname() != name for p in c.pads[u])]
            c.release(wrong, "on a pad of another net")
        left = [u for u in group if u not in c.gone and any(p.GetNetname() != name for p in c.pads[u])]
        if left or (not real and any(u not in c.gone for u in group)):
            warn.append(f"locked copper of {name or 'no net'} does not fit the pads any more")
    return c.delete(), [(o, n, k) for (o, n), k in renamed.items()], warn


def release_errors(b, src, work):
    """step 3: DRC on a copy (with the project files of `src`) -> (released pieces, warnings)"""
    cli = shutil.which("kicad-cli") or "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli"
    if not os.path.exists(cli):
        return [], ["kicad-cli not found: copper that breaks a rule is not looked for"]
    tmp = os.path.join(work, "update.kicad_pcb")
    b.Save(tmp)
    for ext in (".kicad_pro", ".kicad_dru"):
        if os.path.exists(os.path.splitext(src)[0] + ext):
            shutil.copy(os.path.splitext(src)[0] + ext, os.path.splitext(tmp)[0] + ext)
    rep = os.path.join(work, "update.json")
    subprocess.run([cli, "pcb", "drc", "--severity-error", "--refill-zones", "--format", "json", "-o", rep, tmp], capture_output=True, text=True)
    try:
        with open(rep) as fh:
            found = json.load(fh)["violations"]
    except (OSError, ValueError, KeyError):
        return [], ["the DRC gave no report: copper that breaks a rule is not looked for"]
    c, warn = Copper(b), []
    for v in found:
        if v["type"] in NOT_COPPER:
            continue
        mine = [i["uuid"] for i in v.get("items", []) if i.get("uuid") in c.items]
        if not mine or any(u in c.gone for u in mine):
            continue
        free = [u for u in mine if not c.items[u].IsLocked()]
        if free:
            # of two, the piece of the net with less copper
            size = Counter(t.GetNetname() for t in c.items.values())
            c.release([min(free, key=lambda u: (size[c.items[u].GetNetname()], u))], f"DRC: {v['type']}")
        else:
            warn.append(f"locked copper in a DRC error: {v.get('description', v['type'])}")
    return c.delete(), warn
