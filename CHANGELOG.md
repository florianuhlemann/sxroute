# Changelog — sxroute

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
