"""Design rules for the router, read from the KiCad project.

Sources, in this order:
  1. <board>.kicad_pro  net classes (track width, clearance, via diameter / drill, diff-pair width / gap), the net
                        class patterns, and the board-setup minimums (design_settings.rules);
  2. <board>.kicad_dru  custom rules: unconditional ones and those with a plain net-class condition. For distances
                        (clearances, edge, hole) the stricter of board setup and rule file is used: a router that is
                        stricter than DRC can never cause a DRC error. Via-size minimums follow KiCad's precedence
                        (a custom rule overrides the board-setup value);
  3. router.json           what KiCad has no field for: preferred ("generous") clearance, routing priority per class,
                        classes that are shoved rather than ripped up, pair skew, variant-runner weights.
Differential pairs follow KiCad's own naming convention: two nets that differ only in a trailing P/N or +/-.
Anything the reader does not understand is listed in `ignored`, never dropped silently.

usage: python3 project_rules.py <board.kicad_pcb> [router.json]   (prints the rule table)
"""
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def find_bin(explicit=None):
    """the sxroute binary: explicit path, $SXROUTE, a cargo build in ../router, or a prebuilt one in ../bin"""
    import glob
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
    m = re.fullmatch(r"([0-9.]+)(mm|mil)?", v)
    if not m:
        return None
    x = float(m.group(1))
    return x * 0.0254 if m.group(2) == "mil" else x


def read_dru(path):
    """-> list of (name, constraint, {min/max/opt: mm}, condition or None)"""
    if not os.path.exists(path):
        return []
    out = []
    for r in sexp(open(path).read()):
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


def pair_partner(name, names):
    for a, b in (("P", "N"), ("+", "-")):
        if name.endswith(a) and name[:-1] + b in names:
            return name[:-1] + b
    return None


def load(board, router_json=None):
    base = os.path.splitext(board)[0]
    pro = json.load(open(base + ".kicad_pro"))
    rj = find_router_json(board, router_json)
    prefs = json.load(open(rj))
    ns = pro["net_settings"]
    bs = pro["board"]["design_settings"]["rules"]
    src = []          # (rule, value, source) for the report
    ignored = []

    def note(k, v, s):
        src.append((k, v, s))
        return v

    classes = {}
    for c in ns["classes"]:
        n = c["name"]
        classes[n] = {"width": c["track_width"], "clearance": c["clearance"], "via_dia": c["via_diameter"],
                      "via_drill": c["via_drill"], "pair_width": c["diff_pair_width"], "pair_gap": c["diff_pair_gap"]}
        note(f"class {n}", f"width {c['track_width']}, clearance {c['clearance']}, via {c['via_diameter']}/{c['via_drill']}, "
                           f"pair {c['diff_pair_width']}/{c['diff_pair_gap']}", ".kicad_pro net_settings.classes")
    patterns = {p["pattern"]: p["netclass"] for p in ns.get("netclass_patterns", [])}
    g = {"clearance": bs["min_clearance"], "edge_clearance": bs["min_copper_edge_clearance"],
         "hole_copper": bs["min_hole_clearance"], "hole_to_hole": bs["min_hole_to_hole"], "hole_edge": 0.0,
         "min_track": bs["min_track_width"], "min_via_dia": bs["min_via_diameter"], "min_drill": bs["min_through_hole_diameter"],
         "min_annular": bs["min_via_annular_width"]}
    gs = {k: ".kicad_pro board setup" for k in g}
    for name, c, vals, cond in read_dru(base + ".kicad_dru"):
        lo = vals.get("min")
        if c in NOT_ROUTING:
            continue
        if cond and re.search(r"In[12]\.Cu", cond):
            ignored.append((name, "inner layers, the board has 2"))
            continue
        m = re.fullmatch(r"A\.NetClass == '([^']+)'", cond or "")
        if m and c in ("clearance", "track_width") and lo is not None and m.group(1) in classes:
            k = "clearance" if c == "clearance" else "width"
            classes[m.group(1)][k] = max(classes[m.group(1)][k], lo)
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
        if c == "disallow" and set(vals.get("args", [])) <= {"micro_via", "buried_via", "blind_via"}:
            continue              # the router only makes through vias
        ignored.append((name, f"constraint {c}, condition {cond!r}: not understood by the router"))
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
    return {"classes": classes, "patterns": patterns, "global": g, "prefs": prefs, "sources": src,
            "ignored": ignored, "problems": problems}


def net_class(rules, net):
    return rules["patterns"].get(net, "Default")


def pairs(rules, names):
    """KiCad's diff-pair naming: (P, N) per pair, the class of the P net gives width and gap"""
    out = []
    s = set(names)
    for n in sorted(names):
        m = pair_partner(n, s)
        if m:
            out.append((n, m))
    return out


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
