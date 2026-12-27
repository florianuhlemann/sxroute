"""Design rules for the router, read from the KiCad project.

Sources, in this order:
  1. <board>.kicad_pro  net classes (track width, clearance, via diameter / drill, diff-pair width / gap) and the
                        board-setup minimums (design_settings.rules). Which class a net belongs to is asked from KiCad
                        itself (assign_nets): patterns, direct assignments and several classes on one net;
  2. <board>.kicad_dru  custom rules: unconditional ones, and clearances and track widths whose condition asks only for
                        net names and net classes (A.NetName, B.NetClass, ... with *, &&, ||, ! and brackets). For distances
                        (clearances, edge, hole) the stricter of board setup and rule file is used: a router that is
                        stricter than DRC can never cause a DRC error. Via-size minimums follow KiCad's precedence
                        (a custom rule overrides the board-setup value);
  3. router.json           what KiCad has no field for: preferred ("generous") clearance, routing priority per class,
                        classes that are shoved rather than ripped up, pair skew, variant-runner weights.
Differential pairs follow KiCad's own naming convention: two nets that differ only in a trailing P/N or +/-.
Anything the reader does not understand is listed in `ignored`, never dropped silently.

usage: python3 project_rules.py <board.kicad_pcb> [router.json]   (prints the rule table)
"""
import fnmatch
import glob
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def find_bin(explicit=None):
    """the sxroute binary: explicit path, $SXROUTE, a cargo build in ../router, or a prebuilt one in ../bin"""
    cands = [explicit, os.environ.get("SXROUTE"),
             os.path.join(HERE, "..", "router", "target", "release", "sxroute")] + sorted(glob.glob(os.path.join(HERE, "..", "bin", "sxroute*")))
    for c in cands:
        if c and os.path.exists(c):
            return os.path.abspath(c)
    raise SystemExit("sxroute binary not found: build it (cd router && cargo build --release) or set SXROUTE")


def find_router_json(board, explicit=None):
    """explicit path, else router.json next to the board, else the defaults shipped with the router
    (router.default.json)"""
    cands = [explicit] if explicit else []
    cands += [os.path.join(os.path.dirname(os.path.abspath(board)), "router.json"),
              os.path.join(HERE, "router.default.json")]
    for c in cands:
        if c and os.path.exists(c):
            return os.path.abspath(c)
    raise SystemExit("no router.json found (looked at: " + ", ".join(filter(None, cands)) + ")")


def load_prefs(path):
    """router.json over the shipped defaults: a key that is missing keeps its default, also inside "variants".
    Keys that start with _ are comments. -> (prefs, unknown keys)"""
    with open(os.path.join(HERE, "router.default.json")) as fh:
        prefs = json.load(fh)
    with open(path) as fh:
        own = json.load(fh)
    own = {k: v for k, v in own.items() if not k.startswith("_")}
    unknown = sorted(k for k in own if k not in prefs)
    var = {k: v for k, v in prefs["variants"].items() if not k.startswith("_")}
    for k, v in own.pop("variants", {}).items():
        var[k] = dict(var[k], **v) if isinstance(var.get(k), dict) else v
    prefs.update(own)
    prefs["variants"] = var
    return prefs, unknown


UNITS = {None: 1.0, "mm": 1.0, "mil": 0.0254, "in": 25.4, "um": 0.001}
DISTANCE = {"clearance": "clearance", "edge_clearance": "edge_clearance", "hole_clearance": "hole_copper",
            "hole_to_hole": "hole_to_hole", "physical_hole_clearance": "hole_edge"}
NOT_ROUTING = {"silk_clearance", "text_height", "text_thickness", "courtyard_clearance"}


def sexp(text):
    """minimal s-expression reader (KiCad rule files): nested lists of strings"""
    toks = re.findall(r'"(?:[^"\\]|\\.)*"|\(|\)|[^\s()]+', re.sub(r"(?m)^\s*#.*$", "", text))
    stack = [[]]
    for t in toks:
        if t == "(":
            stack.append([])
        elif t == ")":
            x = stack.pop()
            stack[-1].append(x)
        else:
            stack[-1].append(t[1:-1] if t.startswith('"') else t)
    return stack[0]


def mm(v):
    """a length of a rule file in mm, None if it is not a plain number with a unit"""
    m = re.fullmatch(r"(\d+\.?\d*|\.\d+)(mm|mil|in|um)?", v)
    return float(m.group(1)) * UNITS[m.group(2)] if m else None


def read_dru(path):
    """-> list of (name, constraint, {min/max/opt: mm}, condition or None)"""
    if not os.path.exists(path):
        return []
    out = []
    with open(path) as fh:
        text = fh.read()
    for r in sexp(text):
        if not (isinstance(r, list) and r and r[0] == "rule"):
            continue
        name, cond, cons = r[1], None, []
        for item in r[2:]:
            if isinstance(item, list) and item[0] == "condition":
                cond = item[1]
            elif isinstance(item, list) and item[0] == "constraint":
                vals = {}
                for v in item[2:]:
                    if isinstance(v, list) and len(v) == 2 and v[0] in ("min", "max", "opt"):
                        vals[v[0]] = mm(v[1])
                    elif isinstance(v, str):
                        vals.setdefault("args", []).append(v)
                cons.append((item[1], vals))
        for c, vals in cons:
            out.append((name, c, vals, cond))
    return out


TOKEN = re.compile(r"\s*(?:(&&|\|\||==|!=|!|\(|\))|([AB])\.(NetName|NetClass)\b|([AB])\.hasNetclass\(\s*'([^']*)'\s*\)|'([^']*)')")


def net_condition(cond):
    """A rule condition made only of net names and net classes -> (test(a, b), uses A, uses B); a and b are
    (net name, [class names]). None for any other condition."""
    toks, at = [], 0
    cond = cond.strip()
    while at < len(cond):
        m = TOKEN.match(cond, at)
        if not m:
            return None
        op, side, field, side2, cls, text = m.groups()
        toks.append(("op", op) if op else ("field", side, field) if side else ("has", side2, cls) if side2 else ("text", text))
        at = m.end()
    used = {t[1] for t in toks if t[0] in ("field", "has")}

    def like(value, pattern):           # as KiCad compares: any case, * and ? in the pattern
        return fnmatch.fnmatchcase(value.lower(), re.sub(r"\[", "[[]", pattern.lower()))

    def take(*want):
        if toks and toks[0] in [("op", w) for w in want]:
            return toks.pop(0)[1]
        return None

    def either():
        parts = [both()]
        while take("||"):
            parts.append(both())
        return lambda a, b: any(p(a, b) for p in parts)

    def both():
        parts = [single()]
        while take("&&"):
            parts.append(single())
        return lambda a, b: all(p(a, b) for p in parts)

    def single():
        if take("!"):
            x = single()
            return lambda a, b: not x(a, b)
        if take("("):
            x = either()
            if not take(")"):
                raise ValueError
            return x
        t = toks.pop(0)
        if t[0] == "has":
            return lambda a, b: any(like(c, t[2]) for c in (a if t[1] == "A" else b)[1])
        op = take("==", "!=")
        u = toks.pop(0)
        if t[0] == "text":
            t, u = u, t
        if not op or t[0] != "field" or u[0] != "text":
            raise ValueError

        def same(a, b):
            name, classes = a if t[1] == "A" else b
            return any(like(v, u[1]) for v in ([name] if t[2] == "NetName" else classes))
        return same if op == "==" else lambda a, b: not same(a, b)
    try:
        test = either()
    except (ValueError, IndexError):
        return None
    return None if toks else (test, "A" in used, "B" in used)


def between_nets(rules, names):
    """the clearance rules between two nets -> [{"a": [nets], "b": [nets], "min": mm}], each pair of nets once per rule"""
    out = []
    of = [(n, net_rule(rules, n)["names"]) for n in names]
    for _, lo, test in rules["between"]:
        rows = {}               # nets that go with the same others
        for n in of:
            hit = tuple(m[0] for m in of if m is not n and (test(n, m) or test(m, n)))
            if hit:
                rows.setdefault(hit, []).append(n[0])
        seen = set()
        for hit, a in rows.items():
            b = [m for m in hit if m not in seen]
            seen.update(a)
            if b:
                out.append({"a": a, "b": b, "min": lo})
    return out


def pair_partner(name, names):
    for a, b in (("P", "N"), ("+", "-")):
        if name.endswith(a) and name[:-1] + b in names:
            return name[:-1] + b
    return None


def load(board, router_json=None):
    base = os.path.splitext(board)[0]
    with open(base + ".kicad_pro") as fh:
        pro = json.load(fh)
    rj = find_router_json(board, router_json)
    prefs, unknown = load_prefs(rj)
    ns = pro["net_settings"]
    bs = pro["board"]["design_settings"]["rules"]
    src = []          # (rule, value, source) for the report
    ignored = [(k, "unknown key in router.json (a typo?)") for k in unknown]

    def note(k, v, s):
        src.append((k, v, s))
        return v

    classes = {}
    # KiCad leaves a value out where a class does not set it: the Default class counts then
    dflt = next(c for c in ns["classes"] if c["name"] == "Default")
    for c in (dict(dflt, **{k: v for k, v in c.items() if v is not None}) for c in ns["classes"]):
        n = c["name"]
        classes[n] = {"width": c["track_width"], "clearance": c["clearance"], "via_dia": c["via_diameter"],
                      "via_drill": c["via_drill"], "order": 2**31 if n == "Default" else c.get("priority", 0), "pair_width": c["diff_pair_width"], "pair_gap": c["diff_pair_gap"]}
        note(f"class {n}", f"width {c['track_width']}, clearance {c['clearance']}, via {c['via_diameter']}/{c['via_drill']}, "
                           f"pair {c['diff_pair_width']}/{c['diff_pair_gap']}", ".kicad_pro net_settings.classes")
    class_min = {}    # minimums per class from the rule file
    net_min = []      # (width or clearance, mm, test) for the nets a condition names
    between = []      # (rule, mm, test) for clearances between two nets
    g = {"clearance": bs["min_clearance"], "edge_clearance": bs["min_copper_edge_clearance"],
         "hole_copper": bs["min_hole_clearance"], "hole_to_hole": bs["min_hole_to_hole"], "hole_edge": 0.0,
         "min_track": bs["min_track_width"], "min_via_dia": bs["min_via_diameter"], "min_drill": bs["min_through_hole_diameter"],
         "min_annular": bs["min_via_annular_width"]}
    gs = {k: ".kicad_pro board setup" for k in g}
    for name, c, vals, cond in read_dru(base + ".kicad_dru"):
        lo = vals.get("min")
        if c in NOT_ROUTING:
            continue
        m = re.fullmatch(r"A\.NetClass == '([^']+)'", cond or "")
        if m and c in ("clearance", "track_width") and lo is not None and m.group(1) in classes:
            k = "clearance" if c == "clearance" else "width"
            classes[m.group(1)][k] = max(classes[m.group(1)][k], lo)
            class_min.setdefault(m.group(1), {})[k] = classes[m.group(1)][k]
            note(f"class {m.group(1)} {k}", classes[m.group(1)][k], f".kicad_dru '{name}'")
            continue
        if c == "physical_hole_clearance" and cond == "B.Layer == 'Edge.Cuts'" and lo is not None:
            g["hole_edge"], gs["hole_edge"] = max(g["hole_edge"], lo), f".kicad_dru '{name}'"
            continue
        if cond is None and c in DISTANCE and lo is not None:
            k = DISTANCE[c]
            if lo > g[k]:
                g[k], gs[k] = lo, f".kicad_dru '{name}'"
            continue
        via_min = {"via_diameter": "min_via_dia", "annular_width": "min_annular"}
        if c in via_min and lo is not None and cond in (None, "A.Type == 'Via'"):
            g[via_min[c]], gs[via_min[c]] = lo, f".kicad_dru '{name}' (overrides board setup)"
            continue
        if c == "hole_size" and lo is not None and cond in (None, "A.Type == 'Via'", "A.Type == 'Pad'"):
            if cond != "A.Type == 'Pad'":
                g["min_drill"], gs["min_drill"] = lo, f".kicad_dru '{name}'"
            continue
        if c == "track_width" and lo is not None and cond in (None, "A.Type == 'Track'"):
            g["min_track"], gs["min_track"] = max(g["min_track"], lo), f".kicad_dru '{name}'"
            continue
        by_net = net_condition(cond or "") if c in ("clearance", "track_width") and lo is not None else None
        if by_net:
            test, a, b = by_net
            if not (a and b):
                net_min.append(("clearance" if c == "clearance" else "width", lo, test))
            elif c == "clearance":
                between.append((name, lo, test))
            if not (a and b) or c == "clearance":
                note(f"{c} where {cond}", lo, f".kicad_dru '{name}'")
                continue
        if c == "disallow" and set(vals.get("args", [])) <= {"micro_via", "buried_via", "blind_via"}:
            continue              # the router only makes through vias
        ignored.append((name, f"constraint {c}, condition {cond!r}: not understood by the router"))
    # hole to board edge: a via's copper is kept so far away that its hole is far enough as well
    ring = min((c["via_dia"] - c["via_drill"]) / 2 for c in classes.values())
    if g["hole_edge"] - ring > g["edge_clearance"]:
        g["edge_clearance"], gs["edge_clearance"] = round(g["hole_edge"] - ring, 4), gs["hole_edge"] + ", less the annular ring"
    for k in g:
        note(k, g[k], gs[k])
    # via sizes of every class against the minimums
    problems = []
    for n, c in classes.items():
        ann = (c["via_dia"] - c["via_drill"]) / 2
        if c["via_dia"] < g["min_via_dia"] - 1e-9 or c["via_drill"] < g["min_drill"] - 1e-9 or ann < g["min_annular"] - 1e-9:
            problems.append(f"class {n}: via {c['via_dia']}/{c['via_drill']} below the minimum "
                            f"({g['min_via_dia']}/{g['min_drill']}, annular {g['min_annular']})")
        if c["width"] < g["min_track"] - 1e-9:
            problems.append(f"class {n}: track {c['width']} below the minimum {g['min_track']}")
    for k in ("pref_clearance", "priority", "critical", "pair_max_skew"):
        note(f"router {k}", prefs[k], os.path.relpath(rj))
    return {"classes": classes, "class_min": class_min, "nets": {}, "global": g, "prefs": prefs, "sources": src,
            "ignored": ignored, "problems": problems, "net_min": net_min, "between": between}


def assign_nets(rules, found):
    """found: {net: (class names, most important first; {width, clearance, ...} as KiCad resolved them)}. The minimums a
    rule file sets for a class count for every net that has the class."""
    for net, (names, vals) in found.items():
        vals = dict(vals)
        for c in names:
            for k, lo in rules["class_min"].get(c, {}).items():
                vals[k] = max(vals[k], lo)
        for k, lo, test in rules["net_min"]:
            if test((net, names), (net, names)):
                vals[k] = max(vals[k], lo)
        rules["nets"][net] = dict(vals, names=names)


def net_rule(rules, net):
    """widths, clearance and via of a net, and `names`: its classes, most important first"""
    return rules["nets"].get(net) or dict(rules["classes"]["Default"], names=["Default"])


def pairs(names):
    """KiCad's diff-pair naming: (P, N) per pair"""
    s = set(names)
    return [(n, m) for n in sorted(names) for m in [pair_partner(n, s)] if m]


def report(rules, pairs_found=()):
    lines = ["| rule | value | source |", "|---|---|---|"]
    lines += [f"| {k} | {v} | {s} |" for k, v, s in rules["sources"]]
    for p, n in pairs_found:
        lines.append(f"| pair | {p} / {n} | KiCad naming (P/N) |")
    for name, why in rules["ignored"]:
        lines.append(f"| ignored | {name} | {why} |")
    for p in rules["problems"]:
        lines.append(f"| PROBLEM | {p} | |")
    return "\n".join(lines)


if __name__ == "__main__":
    r = load(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
    print(report(r))
