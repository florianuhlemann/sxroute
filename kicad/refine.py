#!/usr/bin/env python3
"""Last pass on a finished routing: each net alone, everything else fixed, on a more direct route.

  refine.py <in.json> <out.json> <new.out.json> [--router-json router.json]

Several weightings run at the same time; the best by the board score of variants.py wins. The start counts as well,
so the result is never worse.
"""
import argparse
import concurrent.futures as cf
import json
import os
import subprocess

import project_rules as PR
import variants as V


def start_of(base, out):
    ix = {n["name"]: i for i, n in enumerate(base["nets"])}
    L = {l: i for i, l in enumerate(base["layers"])}
    return {"segments": [{"net": ix[s["net"]], "layer": L[s["layer"]], "width": s["width"], "a": s["a"], "b": s["b"]} for s in out["segments"]],
            "vias": [{"net": ix[v["net"]], "x": v["x"], "y": v["y"], "dia": v["dia"], "drill": v["drill"]} for v in out["vias"]]}


def direct_of(base, rules):
    ix = {f"{p.get('ref')}.{p.get('num')}": i for i, p in enumerate(base["pads"]) if p.get("ref")}
    return [{"a": ix[a], "b": ix[b], "max": m} for a, b, m in rules if a in ix and b in ix]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("inp"), ap.add_argument("out"), ap.add_argument("new")
    ap.add_argument("--router-json", default=None, help="default: router.json next to the input, else the shipped defaults")
    ap.add_argument("--bin", default=None, help="sxroute binary (default: $SXROUTE, router/target/release, ../bin)")
    ap.add_argument("--rip", action="store_true", help="also move the nets in the way (3 x the time)")
    a = ap.parse_args()
    a.bin, a.router_json = PR.find_bin(a.bin), PR.find_router_json(a.inp, a.router_json)
    base, out0 = json.load(open(a.inp)), json.load(open(a.out))
    if out0.get("swaps"):
        raise SystemExit("this routing has swapped pins: the last pass would connect them by the old netlist. Route again "
                         "after the schematic follows the swap")
    vr = PR.load_prefs(a.router_json)[0]["variants"]
    V.W.update(vr["score"])
    V.DIRECT[:] = vr.get("direct", [])
    spec = {base["nets"][p["p"]]["name"]: p["max_skew"] for p in base.get("pairs", [])}

    def total(o):
        s, parts = V.score(o, spec, base["layers"][-1])
        c, bad = V.direct_cost(base, o)
        return s + c, dict(parts, direct=bad)
    jobs = [(v, b, nc) for v in (1.5, 2.5) for b in (1.0, 1.25, 1.5) for nc in (1.5, 2.5)]

    def one(j):
        d = dict(base, start=start_of(base, out0), direct=direct_of(base, V.DIRECT), refine_rip=a.rip, threads=1, verbose=True,
                 layer_cost=[1.0] * (len(base["layers"]) - 1) + [j[1]], via=dict(base["via"], cost=j[0]), near_cost=j[2])
        r = subprocess.run([a.bin], input=json.dumps(d), capture_output=True, text=True)
        if r.returncode:
            return j, None, r.stderr[-400:]
        return j, json.loads(r.stdout), r.stderr
    s0, p0 = total(out0)
    print(f"start: score {s0:.1f} {p0}")
    best = (s0, out0, None, "")
    with cf.ThreadPoolExecutor(min(6, os.cpu_count() or 2)) as ex:       # about 1 GB each
        for j, o, log in ex.map(one, jobs):
            if o is None:
                print(j, "failed", log)
                continue
            s, p = total(o)
            print(f"via {j[0]} bottom {j[1]} near {j[2]}: score {s:.1f}, {o['length']:.0f} mm, {len(o['vias'])} vias, bottom {p['bcu']:.0f} mm, longest {p['bcu_run']:.0f}, "
                  f"open {p['open']}, conflicts {p['conflict']}, uncoupled {p['uncoupled']:.2f}, direct {p['direct']}, {o['millis'] / 1000:.0f} s")
            if s < best[0]:
                best = (s, o, j, log)
    json.dump(best[1], open(a.new, "w"))
    print("best:", best[2], round(best[0], 1))
    print("\n".join(l for l in best[3].splitlines() if l.startswith("refine")))


if __name__ == "__main__":
    main()
