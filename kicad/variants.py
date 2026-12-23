#!/usr/bin/env python3
"""Variant runner for sxroute: many routings of one board, scored, de-duplicated, the best kept.

What varies:
  * the routing order: random within each priority class (seed), later guided: nets that had trouble in a good
    variant move to the front;
  * the cost weights, which change what "best" means: via cost, bottom-layer (ground plane) cost, bend costs,
    near-clearance cost, pair coupling.
Every result gets a copper fingerprint; a variant whose copper is more than SIMILAR alike an elite one is a
duplicate and does not take an elite place. Scoring is the board score below (lower is better).

Weight ranges, score weights and the duplicate threshold come from router.json ("variants") over the shipped defaults.

usage: variants.py <router input .json> <out dir> [--gens 5] [--pop 16] [--elite 6] [--workers 8] [--seed 1]
                   [--router-json router.json]
"""
import argparse
import heapq
import json
import math
import os
import random
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import project_rules as PR  # noqa: E402

SIMILAR = 0.85                      # Jaccard similarity of the copper above which two results count as the same
RANGES = {                          # weight: (default, low, high)
    "via_cost": (1.5, 0.8, 3.0),
    "layer_b": (1.0, 1.0, 1.6),     # cost factor of the last routed layer (the ground pour)
    "bend45": (0.15, 0.08, 0.3),
    "bend90": (0.6, 0.3, 1.2),
    "near_cost": (2.0, 0.8, 3.5),
    "pair_weight": (1.5, 0.8, 2.5),
}
W = {"open": 1000, "conflict": 300, "length": 0.05, "via": 0.5, "pieces": 0.05, "bcu": 0.05, "bcu_run": 0.3,
     "skew": 300, "uncoupled": 20}


DIRECT = []                         # router.json variants.direct, see direct_cost


def params_default():
    return {k: v[0] for k, v in RANGES.items()}


def params_random(rng):
    return {k: round(rng.uniform(lo, hi), 3) for k, (_, lo, hi) in RANGES.items()}


def mutate(p, rng, amount=0.15):
    q = dict(p)
    for k, (_, lo, hi) in RANGES.items():
        if rng.random() < 0.5:
            q[k] = round(min(hi, max(lo, q[k] * (1 + rng.uniform(-amount, amount)))), 3)
    return q


def dps(px, py, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    l2 = dx * dx + dy * dy
    t = 0 if l2 < 1e-12 else max(0.0, min(1.0, ((px - a[0]) * dx + (py - a[1]) * dy) / l2))
    return math.hypot(px - a[0] - t * dx, py - a[1] - t * dy)


def coupling(out, p, n):
    """share of the second member's length within 0.3 mm edge gap of the first (same layer)"""
    P = [s for s in out["segments"] if s["net"] == p]
    tot = cpl = 0.0
    for s in (s for s in out["segments"] if s["net"] == n):
        L = math.dist(s["a"], s["b"])
        k = max(1, int(L / 0.1))
        for i in range(k):
            x = s["a"][0] + (i + .5) / k * (s["b"][0] - s["a"][0])
            y = s["a"][1] + (i + .5) / k * (s["b"][1] - s["a"][1])
            d = min((dps(x, y, t["a"], t["b"]) - t["width"] / 2 - s["width"] / 2 for t in P if t["layer"] == s["layer"]), default=9)
            tot += L / k
            cpl += L / k if d <= 0.3 else 0
    return cpl / tot if tot else 0.0


def bcu_runs(out, bottom):
    """signal length on the bottom layer and its longest connected run (the longest slot cut into the ground plane)"""
    segs = [s for s in out["segments"] if s["layer"] == bottom]
    key = lambda p: (round(p[0], 3), round(p[1], 3))
    parent = list(range(len(segs)))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    ends = {}
    for i, s in enumerate(segs):
        for p in (s["a"], s["b"]):
            k = (s["net"], key(p))
            if k in ends:
                parent[find(i)] = find(ends[k])
            else:
                ends[k] = i
    run = {}
    for i, s in enumerate(segs):
        run[find(i)] = run.get(find(i), 0) + math.dist(s["a"], s["b"])
    return sum(run.values()), max(run.values(), default=0.0)


def track_path(base, out, a, b):
    """length (mm) of the shortest way between pads a and b ("ref.num") on tracks of their net, fixed ones included,
    without passing a via; None if there is none. Through-hole pads join the layers."""
    find = lambda k: next(i for i, p in enumerate(base["pads"]) if f"{p.get('ref')}.{p.get('num')}" == k)
    ia, ib = find(a), find(b)
    net = base["pads"][ia]["net"]
    if base["pads"][ib]["net"] != net:
        raise SystemExit(f"direct: {a} and {b} are not on one net")
    name, L = base["nets"][net]["name"], base["layers"]
    segs = [(s["layer"], s["a"], s["b"]) for s in out["segments"] if s["net"] == name]
    segs += [(L[s["layer"]], s["a"], s["b"]) for s in base.get("fixed", {}).get("segments", []) if s["net"] == net]
    pts = {}
    for l, p, q in segs:
        for x in (p, q):
            pts.setdefault(l, set()).add((round(x[0], 3), round(x[1], 3)))
    adj = {}

    def link(u, v, d):
        adj.setdefault(u, []).append((v, d))
        adj.setdefault(v, []).append((u, d))
    for l, p, q in segs:                       # branch points on a piece split it
        on = sorted((math.dist(p, x), x) for x in pts[l] if dps(x[0], x[1], p, q) < 0.02)
        for (d1, x1), (d2, x2) in zip(on, on[1:]):
            link((l, x1), (l, x2), d2 - d1)
    for i, p in enumerate(base["pads"]):
        if p["net"] != net:
            continue
        on_l = [L[k] if isinstance(k, int) else k for k in p.get("layers") or range(len(L))]
        for l in on_l:
            for x in pts.get(l, ()):
                if abs(x[0] - p["x"]) <= p["hw"] and abs(x[1] - p["y"]) <= p["hh"]:
                    link(("pad", i), (l, x), math.dist(x, (p["x"], p["y"])))
    dist, todo = {("pad", ia): 0.0}, [(0.0, 0, ("pad", ia))]
    n = 0
    while todo:
        d, _, u = heapq.heappop(todo)
        if u == ("pad", ib):
            return d
        if d > dist[u]:
            continue
        for v, w in adj.get(u, []):
            if d + w < dist.get(v, 1e9):
                n += 1
                dist[v] = d + w
                heapq.heappush(todo, (d + w, n, v))
    return None


def direct_cost(base, out):
    """router.json variants.direct: [pad, pad, max mm]: a way on tracks without a via must exist (supply passed from
    socket to socket, supply pin to its decoupling cap: 1000 if not) and not be longer than max (8 per mm above)."""
    c, bad = 0.0, []
    for a, b, mx in DIRECT:
        d = track_path(base, out, a, b)
        if d is None:
            c += 1000
            bad.append(f"{a}-{b} via")
        elif d > mx:
            c += 8 * (d - mx)
            bad.append(f"{a}-{b} {d:.1f}")
    return c, bad


def fingerprint(out):
    return {(s["net"], s["layer"], tuple(sorted((tuple(round(v, 1) for v in s["a"]), tuple(round(v, 1) for v in s["b"])))))
            for s in out["segments"]}


def similarity(a, b):
    return len(a & b) / max(1, len(a | b))


def score(out, pairs_spec, bottom):
    bl, br = bcu_runs(out, bottom)
    parts = {"open": len(out["unrouted"]), "conflict": out["conflicts"], "length": out["length"], "via": len(out["vias"]),
             "pieces": len(out["segments"]), "bcu": bl, "bcu_run": br, "skew": 0, "uncoupled": 0.0}
    for pr in out.get("pairs", []):
        if pr["len_p"] < 0 or pr["len_n"] < 0 or pr["skew"] > pairs_spec.get(pr["p"], 0.15):
            parts["skew"] += 1
        parts["uncoupled"] += 1 - coupling(out, pr["p"], pr["n"])
    return sum(W[k] * v for k, v in parts.items()), parts


THREADS = 1           # per router; main() shares the cores between the workers


def run_one(binary, base, var, timeout):
    d = dict(base)
    p = var["params"]
    d.update({"seed": var["seed"], "verbose": False, "threads": THREADS, "bend45": p["bend45"], "bend90": p["bend90"],
              "near_cost": p["near_cost"], "refine": False, "pair_weight": p["pair_weight"], "layer_cost": [1.0] * (len(d["layers"]) - 1) + [p["layer_b"]]})   # layer_b: the bottom layer
    if d.get("via"):
        d["via"] = dict(d["via"], cost=p["via_cost"])
    if var.get("order"):
        d["order"] = var["order"]
    t0 = time.time()
    try:
        r = subprocess.run([binary], input=json.dumps(d), capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return var, None, f"over {timeout:.0f} s", time.time() - t0
    if r.returncode:
        return var, None, r.stderr.strip()[-400:] or f"exit code {r.returncode}", time.time() - t0
    return var, json.loads(r.stdout), "", time.time() - t0


def guided_order(base, out, rng):
    """net order: nets with trouble first (most trouble first), the rest by priority, random within a class"""
    names = [n["name"] for n in base["nets"]]
    tr = dict(out.get("trouble", []))
    idx = [i for i, n in enumerate(base["nets"]) if n.get("route", True)]
    rng.shuffle(idx)
    idx.sort(key=lambda i: (-tr.get(names[i], 0), -base["nets"][i].get("priority", 0)))
    # one or two random swaps among the troubled ones keep the search moving
    k = sum(1 for i in idx if tr.get(names[i], 0) > 0)
    for _ in range(rng.randint(0, 2)):
        if k >= 2:
            a, b = rng.randrange(k), rng.randrange(k)
            idx[a], idx[b] = idx[b], idx[a]
    return idx


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("inp")
    ap.add_argument("outdir")
    ap.add_argument("--bin", default=None, help="sxroute binary (default: $SXROUTE, router/target/release, ../bin)")
    ap.add_argument("--gens", type=int, default=5)
    ap.add_argument("--pop", type=int, default=16)
    ap.add_argument("--elite", type=int, default=6)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--init", default="", help="variants.jsonl of an earlier run: its clean variants are the first generation")
    ap.add_argument("--timeout", type=float, default=240)
    ap.add_argument("--router-json", default=None, help="default: router.json next to the input, else the shipped defaults")
    a = ap.parse_args()
    a.bin = PR.find_bin(a.bin)
    a.router_json = PR.find_router_json(a.inp, a.router_json)
    global SIMILAR
    vcfg = PR.load_prefs(a.router_json)[0]["variants"]
    RANGES.update({k: tuple(v) for k, v in vcfg["ranges"].items()})
    W.update(vcfg["score"])
    SIMILAR = vcfg["similar"]
    DIRECT.extend(vcfg.get("direct", []))
    print(f"variant settings from {a.router_json}: {len(RANGES)} weights, "
          f"duplicate above {SIMILAR:.2f}", flush=True)
    os.makedirs(a.outdir, exist_ok=True)
    base = json.load(open(a.inp))
    names = [n["name"] for n in base["nets"]]
    pairs_spec = {names[p["p"]]: p.get("max_skew", 0.15) for p in base.get("pairs", [])}
    rng = random.Random(a.seed)
    log = open(os.path.join(a.outdir, "variants.jsonl"), "w")
    elites = []        # (score, parts, var, out, fp)
    seen = 0
    pop = [{"id": 0, "gen": 0, "seed": 0, "params": params_default(), "origin": "default"}]
    while len(pop) < a.pop:
        pop.append({"id": len(pop), "gen": 0, "seed": rng.randrange(1, 10**6), "params": params_random(rng), "origin": "random"})
    if a.init:                      # restart from the clean results of an earlier run, scored again
        old = [json.loads(l) for l in open(a.init)]
        old = [x["var"] for x in old if not x.get("failed") and not x["parts"]["open"] and not x["parts"]["conflict"]]
        pop = [dict(v, id=k, gen=0, origin=f"run before, {v['id']}") for k, v in enumerate(old)] + pop
        pop = [dict(v, id=k) for k, v in enumerate(pop[:max(a.pop, len(old))])]
    nid = len(pop)
    global THREADS
    THREADS = max(1, (os.cpu_count() or 2) // max(1, a.workers))
    t_start = time.time()
    for gen in range(a.gens):
        with ThreadPoolExecutor(a.workers) as ex:
            results = list(ex.map(lambda v: run_one(a.bin, base, v, a.timeout), pop))
        cands = list(elites)
        dup = failed = 0
        for var, out, why, dt in results:
            seen += 1
            if out is None:
                failed += 1
                log.write(json.dumps({"var": var, "failed": True, "why": why, "seconds": dt}) + "\n")
                continue
            sc, parts = score(out, pairs_spec, base["layers"][-1])
            dc, parts["direct"] = direct_cost(base, out)
            sc += dc
            fp = fingerprint(out)
            log.write(json.dumps({"var": var, "score": sc, "parts": parts, "seconds": dt}) + "\n")
            cands.append((sc, parts, var, out, fp))
        # elites: best first, a result too alike an elite already taken is a duplicate
        cands.sort(key=lambda c: c[0])
        new = []
        for c in cands:
            if all(similarity(c[4], e[4]) < SIMILAR for e in new):
                new.append(c)
            elif c[2]["gen"] == gen:
                dup += 1
            if len(new) == a.elite:
                break
        elites = new
        log.flush()
        if not elites:
            sys.exit(f"all {len(results)} variants failed, the last one: {results[-1][2]}")
        best = elites[0]
        print(f"gen {gen}: {len(results)} variants ({failed} failed, {dup} duplicates), best {best[0]:.1f} "
              f"(open {best[1]['open']}, len {best[1]['length']:.0f}, vias {best[1]['via']}, B.Cu {best[1]['bcu']:.0f} mm, "
              f"longest B.Cu run {best[1]['bcu_run']:.1f} mm, uncoupled {best[1]['uncoupled']:.2f}) from variant {best[2]['id']} "
              f"({best[2]['origin']}), elites {[round(e[0], 1) for e in elites]}, {time.time() - t_start:.0f} s", flush=True)
        if gen == a.gens - 1:
            break
        # next generation: half mutated elites with a guided order, a quarter weight mutations only, rest random
        pop = []
        while len(pop) < a.pop:
            e = elites[len(pop) % len(elites)]
            u = rng.random()
            if u < 0.5:
                v = {"params": mutate(e[2]["params"], rng), "seed": rng.randrange(1, 10**6), "order": guided_order(base, e[3], rng),
                     "origin": f"guided order from {e[2]['id']}"}
            elif u < 0.75:
                v = {"params": mutate(e[2]["params"], rng, 0.3), "seed": rng.randrange(1, 10**6), "origin": f"weights from {e[2]['id']}"}
            else:
                v = {"params": params_random(rng), "seed": rng.randrange(1, 10**6), "origin": "random"}
            v.update({"id": nid, "gen": gen + 1})
            nid += 1
            pop.append(v)
    # results: the elites, how different they are, their router outputs
    summary = []
    for k, (sc, parts, var, out, fp) in enumerate(elites):
        json.dump(out, open(os.path.join(a.outdir, f"elite{k}.out.json"), "w"))
        summary.append({"rank": k, "score": sc, "parts": parts, "var": var})
    sims = [[round(similarity(x[4], y[4]), 2) for y in elites] for x in elites]
    json.dump({"elites": summary, "similarity": sims, "variants_run": seen, "seconds": time.time() - t_start},
              open(os.path.join(a.outdir, "summary.json"), "w"), indent=1)
    print(f"{seen} variants in {time.time() - t_start:.0f} s; elite similarity (1 = identical copper):")
    for row in sims:
        print("   ", row)


if __name__ == "__main__":
    main()
