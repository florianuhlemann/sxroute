# Changelog — sxroute

## 0.5.0 — 2026-12-27

From routing two dense boards with 230 to 290 nets on two signal layers.

**New**
- Pours are checked: a pad that does not hang on the main area of its net is reported as open (`open_pour`). Before,
  "0 open" said nothing about GND. `stitch` joins the areas with vias and loose pads with tracks.
- `rules`: layers, vias and length of single connections, the order of the pads (`chain`), `first`. They hold while
  routing; what cannot keep them stays open with the reason.
- `--update`: route a changed board again and keep all copper that still fits.
- `widen`: supply tracks as wide as the clearances allow.
- Clearances and track widths for net names and net classes from `.kicad_dru`, also between two nets. Every ignored rule
  is named in a warning.
- What closes a pad in is named with kind, part, net and place (`closed_by`), the router's own fan-out apart.
- A run that is over its time or interrupted writes the best state it has. The chain ends when it stalls (`chain_stall`,
  `chain_time`).
- `--version` and the output name the git state of a build that is no release.
- Chained rip-up (`chain`, on by default, 400 steps). The repair accepted a move only when it helped at once. In a dense
  field the way out needs a row of moves that each open as many pads as they close. An open net now takes the cheapest
  way through other nets, those nets are taken out and wait their turn, and contested cells get dearer. A net with more
  than 3 terminals loses only the pieces in the way. After drifting more than 25 open pads off, it goes back to the best state.
  A net that is still open after its turn is queued again (6 turns), and when nothing waits any more the chain starts
  again from the best state (40 times at most). It hands on the state with the fewest open pads it has seen.
  Two nets that only throw each other out six turns in a row make everything within 2 mm of the spot give way.

**Fixed**
- Fan-out set a second via at pads that fixed copper already joins to one, and vias in other pads of the same net.
- Branches ended in a 0.07 mm piece inside the trunk (`track_dangling` in the DRC).
- The chained rip-up put out the same short track several times.
- New vias keep the hole-to-hole distance from fixed vias of their own net.
- A supply net whose largest pad is narrowed by its neighbours (fine-pitch pin) started its tree at that pad; the
  full-width pads could not join there and were all reported as closed in. The tree now starts at one of the widest pads.

## 0.4.0 — 2026-12-23

From the audit of 0.3.0 (`docs/audit-0.3.0.md`).

**Fixed, results on real boards could be wrong**
- Net classes come from KiCad itself. Wildcard patterns, direct assignments and several classes on one net were ignored
  before: such nets got the Default width.
- Board outline with notches, cut-outs, slots and rounded corners, for any line width. Before, only its bounding box
  counted.
- Copper keeps its distance from bare holes, and vias from the holes of pads, also in their own net.
- Drawings and text on copper layers are obstacles.
- `physical_hole_clearance` to the board edge is applied, not only listed.

**Fixed, crashes and misleading output**
- A pair member with a single pad, a `router.json` with only some keys, a variant run in which every variant fails.
- `start` after fan-out no longer doubles the fan-out vias.
- The router checks its input: exit code 2 and a message that names the field instead of a panic. Unknown fields and
  unknown `router.json` keys are named in a warning.
- `pairs[].skew` is null while a member is open (was 0).

**Faster**, same copper: the last pass uses all cores and skips nets nothing has changed for; the flood fill uses bit
marks. 16 to 46 % less time on the test boards, 24 to 51 % more memory.
- No further tries when every open pad is closed in by fixed things.

**Changed**
- `sxroute --version`, `--help`.
- Removed: `--keep-locked` (use `--keep locked`) and the input fields `ripup_k`, `shove_steps`, `pf_cap`,
  `window_margin`, `fixed_margin`, `h_weight`, `nets[].root`, which nothing set.
- The router source is split into modules. New tests: 5 router cases (30 in all), Rust unit tests, Python tests, a
  generated KiCad board. CI, LICENSE.

## 0.3.0 — 2026-12-23

- **Last pass** (`refine`, on by default): every net alone on a more direct way, everything else fixed, until nothing
  improves. On an 86 × 60 mm board: length 1455 → 1418 mm, bottom layer 684 → 495 mm, one net 65 → 38 mm, vias 69 → 77.
  `refine_rip` also moves the nets in the way (off by default: 0.1 % for three times the time).
- `kicad/refine.py`: the last pass on a finished routing, 12 weightings in parallel. Router input `start`.
- `direct`: pad pairs that must be joined by track without a via; checked by the variant runner, kept by the last pass.
- Variant runner: `--init` starts from the clean results of an earlier run.
- Adapter: `router.json` is looked up next to the board only, then the shipped defaults.
- Test cases: 25.

## 0.2.0 — 2026-12-23

- Fixed copper (`--keep locked|all|none|classes:|nets:`), kept byte for byte and used as part of its net.
- Kept zones on routed layers, polygon rule areas (also inside footprints), pads at any angle.
- Preferred direction per layer, fan-out vias, bus bundles, broadside limit, length rules, pin swapping.
- Parallel search with a result that does not depend on the number of threads; memory estimate and limit. The 2-layer
  test board went from 20.6 s to 3.3 s, the 6-layer one from 413 s to 12.7 s.
- `--drc`, `--plot`, `--jobs`; open pads per part, nets in the way of an open net.
- Fixed: pull-tight could cut a branch off its net without reporting it (also in 0.1.0). Copper that does not hold
  together is now always reported as open.

## 0.1.0 — 2026-12-19

- First version: octilinear A* on a 0.05 mm grid, PathFinder negotiation, rip-up and retry, push-and-shove, pull-tight,
  differential pairs with length matching, vias, any number of layers.
- KiCad adapter with rules from `.kicad_pro` / `.kicad_dru`, variant runner.
