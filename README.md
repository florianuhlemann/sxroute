# sxroute — a KiCad autorouter with negotiated congestion

sxroute routes a placed KiCad board: every net except the ones you leave to copper pours (GND by default).
It is a grid router written in Rust, with a small Python adapter that runs inside KiCad's own Python.

- **Octilinear A\*** on a 0.05 mm grid (0°/45°/90°), with bend costs, so tracks come out straight and without zig-zags.
  Tracks start and end at the pad centre.
- **PathFinder negotiated congestion.** All nets are routed, overlaps are allowed at first and then get dearer every
  round, until no conflict is left. Only nets in a conflict are re-routed. A stalled negotiation (two nets swapping
  places) is detected and broken up.
- **Rip-up and retry, push-and-shove.** A net that still cannot be routed rips up or shoves aside the nets in its
  way. The repair is kept only if it really helps.
- **Fixed copper stays.** Locked tracks and vias (or all, by net class, by list) stay byte for byte as they are. They
  are obstacles for other nets and part of their own net's tree.
- **Kept copper zones** on routed layers, polygon rule areas (also those inside footprints), pads at any angle.
- **Large boards.** Up to `batch` nets (default 4) are searched at the same time, in the last pass one per core. The
  number of threads never changes the result: the same input gives the same board on every machine. Memory is estimated first and kept under a limit.
- **Optional, off by default:** preferred direction per layer, fan-out vias for plane nets, bus bundles, a limit on
  broadside coupling, length rules, pin swapping.
- **Last pass.** When everything is routed, each net is taken out alone and routed again with all other copper fixed.
  The new way is kept only if it is cheaper, until nothing improves. This removes detours a net took early for a
  neighbour that has moved since.
- **Pull-tight** on the finished copper: corners are cut where that stays legal.
- **Differential pairs**, found from KiCad's naming convention (`…P`/`…N` or `…+`/`…-`). They are routed coupled at
  the gap from the net class and length-matched with 45° bumps to the skew you allow.
- **Vias** are through vias, sized per net class. Hole-to-hole (also to the holes of pads) and hole-to-copper rules are
  checked.
- **Any board outline**: notches, slots, cut-outs and rounded corners. Drawings and text on copper layers are obstacles.
- **Any number of copper layers.** Inner layers that carry a board-wide zone count as planes and stay unrouted.
- **Generous clearance as a preference.** Copper closer than `pref_clearance` (but not closer than the rule) costs
  extra.
- **A variant runner** routes many variations in parallel (seed, cost weights, guided net order), scores them,
  drops near-duplicates and keeps the best few.

All design rules come from your KiCad project. Nothing is typed in twice.

## Contents

| Path | What |
|---|---|
| `router/` | the router (Rust), with `tests/run_tests.py` (30 feature tests, with negative controls), `tests/test_adapter.py` (a generated KiCad board through the adapter and DRC) and `tests/test_keep.py` (KiCad round trip of locked copper) |
| `kicad/board_route.py` | the adapter: board → router input → route → tracks and vias back into the board, zones refilled |
| `kicad/project_rules.py` | reads the rules from `.kicad_pro` / `.kicad_dru` and your `router.json`, and writes the rule report |
| `kicad/variants.py` | the variant runner |
| `kicad/refine.py` | the last pass again on a finished routing, with several cost weightings |
| `kicad/tests/test_python.py` | tests of rule reader and variant runner, without KiCad |
| `kicad/router.default.json` | default router preferences; copy it next to your board as `router.json` |
| `bench/` | `gen_big.py` (synthetic large board), `check_out.py` (geometry check of a result, independent of the router) |
| `tools/make_dist.sh` | packs sources, adapter, docs and a binary for this machine into `build/dist/sxroute-<version>.zip` |
| `CHANGELOG.md` | what changed between versions |
| `docs/` | audit reports (German); not in the package |

## Requirements

- **KiCad 10** (tested with 10.0.7). Use the Python that ships with it, because the adapter needs `pcbnew`. On macOS
  that is `/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3`; on
  Windows/Linux, the `python` from KiCad's installation.
- **Rust 1.80 or newer**, only to build the router (<https://rustup.rs>). The two dependencies (serde, serde_json)
  are fetched by cargo on the first build.
- **Memory:** see [Measurements](#measurements). The router prints its estimate first, uses fewer threads when
  they would not fit, and refuses to start above `mem_limit` (default 8 GB).

## Quick start

```bash
cd router && cargo build --release && cd ..
python3 router/tests/run_tests.py router/target/release/sxroute     # 30 feature tests, all should PASS

KP=/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3
cp kicad/router.default.json /path/to/project/router.json             # then adapt it, see below
$KP kicad/board_route.py /path/to/project/board.kicad_pcb /path/to/out/board_routed.kicad_pcb
```

The input board is never changed. In the output board locked tracks and vias stay untouched (`--keep`), every other
track and via is removed first, then the new routing is added. Zones are refilled; placement, zones and rule areas stay as they are. Next to the output you get:

| File | What |
|---|---|
| `board_routed.rules.md` | every rule the router used, with its value and source file, plus what it ignored |
| `board_routed.in.json` / `.out.json` | router input and output (JSON, see below) |
| `board_routed.kicad_pro` / `.kicad_dru` | copies, so KiCad opens the result with the same rules |

**Always run KiCad's DRC on the result** (with `--schematic-parity` when the schematic is next to it):

```bash
kicad-cli pcb drc --severity-all --refill-zones --format json -o drc.json /path/to/out/board_routed.kicad_pcb
```

Options of `board_route.py`:

| Option | What |
|---|---|
| `--router-json FILE` | router preferences. The default lookup is `router.json` next to the board, then `kicad/router.default.json` |
| `--bin FILE` | router binary. The default lookup is `$SXROUTE`, then `router/target/release/sxroute`, then `bin/sxroute*` (in a package made with `tools/make_dist.sh`) |
| `--grid`, `--iterations`, `--via-cost` | override the values from `router.json` |
| `--layer-cost 1,1,1.3` | cost factor per routed layer, e.g. a dearer bottom layer that carries the ground pour |
| `--keep locked` | what stays as fixed copper: `locked` (default), `all`, `none`, `classes:Clock,Power`, `nets:FILE` (one name per line) |
| `--mem-limit 8` | memory limit in GB |
| `--timeout 3600` | seconds per routing |
| `--drc` | run `kicad-cli pcb drc` on the result (zones refilled) and print errors and unconnected items |
| `--plot` | open connections as SVG, congestion per layer as JSON and PNG, and for every open net who holds its way |
| `--off pathfinder,ripup,shove,pulltight,pairs` | switch features off (for comparisons) |
| `--extract-only` | write the router input and the rule report, don't route |
| `--seed N`, `--retries 3` | start seed, and how many further tries (next seed, another batch size) while pads stay open that another try could connect |
| `--jobs N` | tries at the same time (default 1). With more, the first clean result wins, so it can differ between runs |
| `--apply out.json` | write a router output (e.g. a variant) into the board instead of routing |

## Where the rules come from

| Rule | Source |
|---|---|
| track width, clearance, via diameter/drill per net class | `.kicad_pro`, Board Setup → Net Classes |
| net → class assignment | asked from KiCad itself: patterns with wildcards, direct assignments, several classes on one net |
| diff-pair width and gap | the net class of the pair (`diff_pair_width`, `diff_pair_gap`) |
| minimum clearance, edge clearance, hole clearance, hole-to-hole, minimum track/via/drill/annular ring | `.kicad_pro`, Board Setup → Constraints |
| custom rules | `.kicad_dru`: rules without a condition, rules with `A.NetClass == '…'` for clearance and track width, and hole to board edge |
| board outline | the closed outline on `Edge.Cuts` |

For distances, the stricter of Board Setup and the rule file is used. A router that is stricter than DRC never
causes a DRC error. For via-size minimums the rule file overrides Board Setup, as in KiCad.

Rules the reader does not understand are listed as "ignored" in the rule report, never dropped silently.
Silkscreen and courtyard rules don't concern routing and are skipped. A net class whose via or track lies below the
minimums stops the adapter before routing.

`router.json` holds only what KiCad has no field for. A key you leave out keeps its default from
`kicad/router.default.json`; a key the adapter does not know is named in a warning:

| Key | What |
|---|---|
| `pref_clearance` | preferred clearance in mm: closer copper costs extra, never a rule |
| `priority` | routing order between net classes, higher first, e.g. `{"Power": 8, "USB": 7, "Default": 1}` |
| `critical` | net classes that are shoved rather than ripped up |
| `pair_max_skew` | allowed length difference within a diff pair in mm |
| `unrouted_nets` | nets left to the copper pours, e.g. `["GND"]` |
| `route_layers` | `"auto"` (outer layers plus inner layers that are not planes) or a list like `["F.Cu", "B.Cu"]` |
| `plane_cover` | share of the board a zone must cover for its inner layer to count as a plane (0.8) |
| `zone_policy` | zones on routed layers: `keep` (tracks go around, pads inside count as connected) or `yield` (may be cut, refilled later). `auto`: zones of `unrouted_nets` and without a net yield, others are kept. Per zone name or net |
| `mem_limit` | GB |
| `expand_limit` | how far one search may go (states, default 6,000,000). Higher finds more on large, full boards and takes longer |
| `layer_dir`, `dir_cost` | preferred direction per layer, e.g. `{"In2.Cu": "h", "In3.Cu": "v"}` |
| `fanout` | `{"nets": ["GND"], "max": 1.5, "vias": [[0.45, 0.3]]}`: a via for every SMD pad of these nets, smaller sizes as fallback; pads without one are listed |
| `bundles` | `"auto"` or `[{"nets": ["CPU_A*"], "gap": 0.15}]`: buses routed side by side in pin order |
| `broadside` | `{"layers": [["In2.Cu", "In3.Cu"]], "max_run": 10, "cost": 2}`: limits tracks on top of each other |
| `lengths` | `[{"ends": ["U1.5", "U3.2"], "max_length": 60}]`, or with `ref_ends` and `tol` a match to another net |
| `swap_groups` | `[{"pads": ["U7.2", "U7.5"], "linked": [["U7.3", "U7.6"]]}]`: exchangeable pins; result in `<out>.swaps.csv`, the netlist is not changed |
| `grid`, `iterations`, `via_cost` | router defaults |
| `variants` | weight ranges, score weights and duplicate threshold of the variant runner |

## Variant runner

The router is deterministic per seed. Different seeds give different but nearly equally good boards: in one test,
16 seeds produced 16 distinct boards, 23–64 % of the copper differed, and total length varied by ±0.5 %.
What really changes the result are the cost weights.

The runner varies:
- the seed;
- the via cost, bottom-layer cost, bend costs, near-clearance cost and pair coupling;
- from the second generation on, the net order: nets that caused trouble in a good variant go first.

```bash
$KP kicad/board_route.py board.kicad_pcb out/board.kicad_pcb --extract-only     # writes out/board.in.json
python3 kicad/variants.py out/board.in.json out/variants --gens 5 --pop 16 --workers 8
$KP kicad/board_route.py board.kicad_pcb out/best.kicad_pcb --apply out/variants/elite0.out.json
```

Each result gets a score: open pads, conflicts, length, vias, segment count, bottom-layer length, the longest
bottom-layer run (a slot cut into the ground pour), pair skew and pair coupling. Lower is better.

Each result also gets a copper fingerprint, and anything more than 85 % alike a kept result counts as a duplicate.
`summary.json` lists the elite with its weights, and how alike the kept boards are.

Variants run without the last pass, which would cost time on every one. Run it on the winner:

```bash
python3 kicad/refine.py out/board.in.json out/variants/elite0.out.json out/best.out.json
$KP kicad/board_route.py board.kicad_pcb out/best.kicad_pcb --apply out/best.out.json
```

`refine.py` tries 12 cost weightings, up to 6 at the same time, and keeps the best by the same score. The start counts too, so the
result never scores worse. It refuses a routing with swapped pins.

Two optional keys under `variants` in `router.json`:
- `score`: the weights of the score.
- `direct`: `[["J1.3", "J2.3", 30], …]`, pad pairs that must be joined by track without a via, within the given length in
  mm. A variant that misses one is scored down; the last pass never breaks one that holds.

## Router input and output (JSON)

Use these formats if you drive `sxroute` without KiCad: it reads JSON on stdin and writes JSON on stdout. All
lengths are in mm. Exit code 2 means the input is not usable (the message names the field), 3 that it needs more than
`mem_limit`. Unknown fields are ignored with a warning.

**Input, main fields**

| Field | What |
|---|---|
| `grid` | grid pitch |
| `outline` | `[x0, y0, x1, y1]` |
| `edge_clearance` | copper to board edge |
| `hole_clearance` | hole to hole, also within one net |
| `hole_copper` | hole to copper of other nets |
| `layers` | copper layer names, top to bottom |
| `via` | `{dia, drill, cost}` |
| `nets[]` | `{name, width, clearance, pref_clearance, priority, route, via_dia, via_drill, critical, shovable}` |
| `pads[]` | `{net (index, -1 = none), x, y, hw, hh (half sizes), shape: rect/circle, layers: [] = all, width (neck-down)}` |
| `pads[].drill` | diameter of a round hole in the middle of the pad, 0 = none |
| `pads[].axis` | `[half length, half width, ux, uy]` for a pad at another angle; `ref` names its part |
| `keepouts[]` | `{layer (null = all), poly, holes, tracks, vias}`, or a box `x0, y0, x1, y1` |
| `fixed` | `{segments: [{net, layer, width, a, b}], vias: [{net, x, y, dia, drill, layers}]}`: existing copper that stays |
| `zones[]` | `{net, layer, outline, holes, policy: keep/yield}` |
| `layer_dir[]`, `dir_cost` | `any`, `h` or `v` per layer |
| `fanout` | `{nets, max, vias: [[dia, drill]]}` |
| `bundles[]` | `{nets, order: auto/fixed, gap}`; `bundle_cross`: cost of a crossing inside a bundle |
| `broadside` | `{layers: [[i, j]], max_run, cost}` |
| `lengths[]` | `{net, ends, max_length, reference, ref_ends, tol}` |
| `swap_groups[]` | `{pads, linked}` (pad indices) |
| `mem_limit`, `threads`, `batch` | GB; 0 = one per core, fewer where memory is short; nets negotiated at the same time, default 4 (changes the result, and caps the threads outside the last pass) |
| `expand_limit`, `corridor_after` | states per search; from how many states on a coarse search leads the way |
| `pairs[]` | `{p, n, gap, max_skew, ends_p, ends_n}` (net and pad indices) |
| `iterations`, `seed`, `order` | optional net-index order for round 1 |
| tuning | `bend45`, `bend90`, `near_cost`, `layer_cost[]`, `pair_weight` |
| `refine`, `refine_rip` | last pass: each net alone on a more direct way with everything else fixed (on); also move the nets in its way (off) |
| `start` | a finished routing to improve: only the last pass runs |
| `direct` | pad pairs that stay joined by track without a via |
| feature flags | `pathfinder`, `ripup`, `shove`, `pulltight`, `verbose` (progress on stderr) |

**Output**

| Field | What |
|---|---|
| `segments[]` | `{net, layer, width, a, b}` |
| `vias[]` | `{net, x, y, dia, drill}` |
| `unrouted` | `[[net, pad index], …]` |
| `conflicts`, `length`, `iterations`, `millis` | totals |
| `pairs[]` | `{p, n, len_p, len_n, skew, bumps}`; an open member has length −1, `skew` is null then |
| `unrouted_copper` | open pieces of fixed copper |
| `fanout_failed`, `bundles`, `broadside`, `lengths`, `swaps`, `layer_dir_share` | results of the optional features |
| `blocked_by`, `congestion` | with `diagnostics: true` |
| `stats` | rip-ups, shoves, pull-tight gain, times, threads, memory estimate; `hopeless`: open pads closed in by fixed things, which no other seed can connect |
| `trouble` | per net, how often it was in a conflict |

## Measurements

Version 0.4.0, Apple silicon, 8 cores, 24 GB, seed 0, one try, default settings:

| Board | Time (0.3.0) | Peak memory (0.3.0) | Open pads |
|---|---|---|---|
| 86 × 60 mm, 2 layers, 72 routed nets | 6.0 s (10.5 s) | 0.98 GB (0.67 GB) | 0 |
| same parts, 4 layers | 13.7 s (16.8 s) | 1.26 GB (1.02 GB) | 1 |
| same parts, 6 layers | 21.0 s (25.1 s) | 1.70 GB (1.33 GB) | 1 |
| 2 layers with fixed copper | 4.5 s (8.3 s) | 0.89 GB (0.59 GB) | 0 |

Both versions make exactly the same copper on these four. The time is saved in the last pass, which now uses all cores
and therefore more memory; `threads` or `mem_limit` keep it lower.

The synthetic 180 × 110 mm board (4 routed layers, 345 nets, 846 pads, BGA) took 73 min and 2.45 GB with version 0.2.0
on a busy machine, and 22 pads stayed open. It has not been measured since.

## Limits (know them before you rely on it)

**Routing**
- Through vias only: no blind, buried or micro vias.
- Pour nets (GND) are not routed. On a 2-layer board the pours connect them; add stitching vias yourself.
- Fan-out vias for plane nets are placed only for the nets in `fanout`. Pads where none fits are listed: do those by
  hand.

**Tight spots depend on the seed**
- Some spots have only a few legal solutions. Example: the interleaved D+/D− contacts of a USB-C receptacle, where
  one member must cross the other through two vias. Whether the router finds such a solution depends on the order.
- The number of nets routed together (`batch`) matters more there than the seed. This is why `board_route.py` changes
  both when it tries again (`--retries`). A pad can still stay open: it is listed then.

**Multilayer and size**
- Tested on 2-, 4- and 6-layer boards of 86 × 60 mm and on a synthetic 180 × 110 mm board, see [Measurements](#measurements).
- A coarse search leads long nets on large boards. It can miss a way that a full search would find.
- The variant runner gives each variant `--timeout` seconds (default 240).

**Geometry**
- A copper drawing that joins pads of several nets (a net tie) is not an obstacle; the adapter names it.
- Plated slots: the ring of the pad is taken to cover the hole-to-copper rule.
- Octilinear only: no arcs, no any-angle tracks.
- Length matching uses 45° bumps on straight pieces. It lengthens, it never shortens: a `max_length` that is missed is
  reported.
- The grid is 0.05 mm by default. Very fine pitch (0.4 mm) works through neck-down at the pad, but routes more slowly.

**Rules**
- Bundles follow the neighbour where that is worth it, not everywhere; the fan-in at the pins is free.
- Custom `.kicad_dru` rules with complex conditions (layers, footprints, areas) are listed as ignored, not
  applied.

**Your responsibility**
- The result is a proposal. Check it in KiCad: DRC, connectivity, critical loops and return paths. The router knows
  geometry and rules, not your circuit.

## License

MIT, see `LICENSE`.
