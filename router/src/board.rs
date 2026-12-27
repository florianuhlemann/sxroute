//! The router's state: nets, terminals, rules between nets, fan-out.

use crate::geom::*;
use crate::input::*;
use crate::raster::*;
use crate::rules::*;
use crate::util::*;

#[derive(Clone, PartialEq)]
pub(crate) struct Seg {
    pub(crate) l: usize,
    pub(crate) w: f64,
    pub(crate) a: [f64; 2],
    pub(crate) b: [f64; 2],
}

#[derive(Clone, Default)]
pub(crate) struct Route {
    pub(crate) segs: Vec<Seg>,
    pub(crate) vias: Vec<[f64; 2]>,
    /// terminals (indices into the net's terminal list) that could not be connected
    pub(crate) unrouted: Vec<usize>,
}

impl Route {
    /// the same track or via twice in one net is of no use to anybody (a track counts the same in both directions)
    pub(crate) fn drop_doubles(&mut self) {
        let mut k = 0;
        while k < self.segs.len() {
            let s = &self.segs[k];
            let twin =
                |t: &Seg| t.l == s.l && t.w >= s.w - 1e-9 && ((same(t.a, s.a) && same(t.b, s.b)) || (same(t.a, s.b) && same(t.b, s.a)));
            if self.segs[..k].iter().any(twin) {
                self.segs.remove(k);
            } else {
                k += 1;
            }
        }
        let mut seen: Vec<[f64; 2]> = Vec::new();
        self.vias.retain(|v| {
            let new = !seen.iter().any(|u| same(*u, *v));
            seen.push(*v);
            new
        });
    }
}

pub(crate) struct Router {
    pub(crate) g: f64,
    pub(crate) x0: f64,
    pub(crate) y0: f64,
    pub(crate) nx: usize,
    pub(crate) ny: usize,
    pub(crate) nl: usize,
    pub(crate) marg: f64,
    pub(crate) inp: Input,
    /// target pads of each net
    pub(crate) net_pads: Vec<Vec<usize>>,
    /// every pad of each net (targets and fixed-copper pads)
    pub(crate) all_pads: Vec<Vec<usize>>,
    pub(crate) fsegs_of: Vec<Vec<usize>>,
    pub(crate) fvias_of: Vec<Vec<usize>>,
    pub(crate) zones_of: Vec<Vec<usize>>,
    /// kept zones first, then rule areas
    pub(crate) polys: Vec<Poly>,
    pub(crate) terms: Vec<Vec<Terminal>>,
    pub(crate) hist: Vec<f32>, // per layer * ncell + cell
    pub(crate) partner: Vec<Option<usize>>,
    /// ordered bundles, each net's bundle, and the member it follows with the gap
    pub(crate) bundles: Vec<Vec<usize>>,
    pub(crate) bundle_of: Vec<Option<usize>>,
    pub(crate) leader: Vec<Option<(usize, f64)>>,
    /// direction raster for the broadside cost: per layer and cell, how many tracks run there in each of 4 directions
    pub(crate) broad: TKey,
    /// no step on top of a foreign parallel track at all (last resort for nets over max_run)
    pub(crate) broad_hard: bool,
    pub(crate) stats: Stats,
    pub(crate) trouble: Vec<usize>,
    /// one per thread
    pub(crate) scratch: Vec<Scratch>,
    pub(crate) threads: usize,
    pub(crate) pg: Pages,
    /// per net, once known: which terminals are closed in by fixed things
    pub(crate) dead: Vec<Option<Vec<bool>>>,
    pub(crate) tkeys: Vec<TKey>,
    pub(crate) vkeys: Vec<VKey>,
    pub(crate) clock: u64,
    pub(crate) key_budget: usize,
    pub(crate) pad_bk: Buckets,
    pub(crate) fseg_bk: Buckets,
    pub(crate) fvia_bk: Buckets,
    /// widest reach of any rule (clearance + widths), for bucket queries
    pub(crate) reach: f64,
    pub(crate) t0: std::time::Instant,
    /// fixed copper from this index on was made here (fan-out) and is written out
    pub(crate) gen_seg0: usize,
    pub(crate) gen_via0: usize,
    pub(crate) fanout_failed: Vec<(usize, usize)>,
    /// rules between two nets: the group of each net and the clearance between two groups
    pub(crate) group_of: Vec<usize>,
    pub(crate) group_clr: Vec<Vec<f64>>,
    /// rules on each net, and for each net the one of the input (rules split nets that are left to the pours)
    pub(crate) rules_of: Vec<Vec<usize>>,
    pub(crate) input_net: Vec<usize>,
    pub(crate) stitch_failed: Vec<usize>,
}

pub(crate) const GB: f64 = 1024.0 * 1024.0 * 1024.0;
/// at most this many blocking nets are ripped up for one failed net
pub(crate) const RIPUP_K: usize = 3;
/// chained rip-up: price of running through another net's copper (per mm), and what a contested cell gains each time
pub(crate) const CHAIN_PRICE: f32 = 20.0;
pub(crate) const CHAIN_BUMP: f32 = 2.0;
/// more open pads than this above the best state: back to it
pub(crate) const CHAIN_DRIFT: usize = 25;
/// a net with at most this many terminals is ripped up whole, a larger one only where it is in the way
pub(crate) const CHAIN_WHOLE: usize = 3;
/// chained rip-up: turns in a row a net may stay open before it is left alone
pub(crate) const CHAIN_TRIES: usize = 6;
/// chained rip-up: starts from the best state in a row without a gain before it gives up
pub(crate) const CHAIN_BACK: usize = 40;
/// chained rip-up: turns two nets may only rip each other before everything within CHAIN_AREA mm gives way
pub(crate) const CHAIN_DUEL: usize = 6;
pub(crate) const CHAIN_AREA: f64 = 2.0;
/// at most this many grid steps sideways per shove
pub(crate) const SHOVE_STEPS: usize = 40;
/// cap of the present-overlap price in the negotiation (beyond it A* only searches the whole board for nothing)
pub(crate) const PF_CAP: f32 = 64.0;
/// A* searches the net's bounding box plus this margin (mm) first, then a 4x margin, then the whole board
pub(crate) const WINDOW_MARGIN: f64 = 3.0;
/// the last pass takes a new route only when it is cheaper by this (mm)
pub(crate) const MIN_GAIN: f64 = 0.3;
/// A* states carry their page slot in 18 bits
pub(crate) const MAX_PAGES: usize = 1 << 18;

impl Router {
    pub(crate) fn new(mut inp: Input) -> Router {
        let input_net = split_rule_nets(&mut inp);
        let mut rules_of = vec![Vec::new(); inp.nets.len()];
        for (i, r) in inp.rules.iter().enumerate() {
            let n = r.pads.first().map_or_else(|| r.net.unwrap(), |&p| inp.pads[p].net as usize);
            rules_of[n].push(i);
        }
        for n in (0..inp.nets.len()).filter(|&n| !rules_of[n].is_empty()) {
            // moved sideways a track gets longer
            inp.nets[n].shovable = false;
        }
        let g = inp.grid;
        let [x0, y0, x1, y1] = inp.outline;
        let nx = ((x1 - x0) / g).round() as usize + 1;
        let ny = ((y1 - y0) / g).round() as usize + 1;
        let nl = inp.layers.len();
        let nn = inp.nets.len();
        let mut net_pads = vec![Vec::new(); nn];
        let mut all_pads = vec![Vec::new(); nn];
        for (i, p) in inp.pads.iter().enumerate() {
            if p.net >= 0 && (p.net as usize) < nn {
                all_pads[p.net as usize].push(i);
                if p.target {
                    net_pads[p.net as usize].push(i);
                }
            }
        }
        let mut fsegs_of = vec![Vec::new(); nn];
        let mut fvias_of = vec![Vec::new(); nn];
        for (i, s) in inp.fixed.segments.iter().enumerate() {
            if s.net >= 0 && (s.net as usize) < nn {
                fsegs_of[s.net as usize].push(i);
            }
        }
        for (i, v) in inp.fixed.vias.iter().enumerate() {
            if v.net >= 0 && (v.net as usize) < nn {
                fvias_of[v.net as usize].push(i);
            }
        }
        let all = (1u64 << nl) - 1;
        let mut polys = Vec::new();
        let mut zones_of = vec![Vec::new(); nn];
        for z in &inp.zones {
            if z.policy != "keep" || z.outline.len() < 3 {
                continue;
            }
            let mut rings = vec![z.outline.clone()];
            rings.extend(z.holes.iter().cloned());
            if z.net >= 0 && (z.net as usize) < nn {
                zones_of[z.net as usize].push(polys.len());
            }
            polys.push(Poly::new(&rings, 1u64 << z.layer, z.net, true, true, true));
        }
        for k in &inp.keepouts {
            let mut rings =
                if k.poly.len() >= 3 { vec![k.poly.clone()] } else { vec![vec![[k.x0, k.y0], [k.x1, k.y0], [k.x1, k.y1], [k.x0, k.y1]]] };
            rings.extend(k.holes.iter().cloned());
            let layers = match k.layer {
                Some(l) => 1u64 << l,
                None => all,
            };
            polys.push(Poly::new(&rings, layers, -2, false, k.tracks, k.vias));
        }
        let mut partner = vec![None; nn];
        for pr in &inp.pairs {
            partner[pr.p] = Some(pr.n);
            partner[pr.n] = Some(pr.p);
        }
        let bbx = [x0 - 1.0, y0 - 1.0, x1 + 1.0, y1 + 1.0];
        let mut pad_bk = Buckets::new(bbx, 1.0);
        for (i, p) in inp.pads.iter().enumerate() {
            pad_bk.insert([p.x - p.hw, p.y - p.hh, p.x + p.hw, p.y + p.hh], i as u32);
        }
        let mut fseg_bk = Buckets::new(bbx, 1.0);
        for (i, s) in inp.fixed.segments.iter().enumerate() {
            fseg_bk.insert(seg_bb(s.a, s.b, s.width / 2.0), i as u32);
        }
        let mut fvia_bk = Buckets::new(bbx, 1.0);
        for (i, v) in inp.fixed.vias.iter().enumerate() {
            fvia_bk.insert([v.x - v.dia / 2.0, v.y - v.dia / 2.0, v.x + v.dia / 2.0, v.y + v.dia / 2.0], i as u32);
        }
        let maxc = inp.nets.iter().map(|n| n.clearance.max(n.pref_clearance.unwrap_or(0.0))).fold(0.0f64, f64::max);
        let maxc = inp.clearances.iter().map(|r| r.min).fold(maxc, f64::max);
        let (group_of, group_clr) = Self::net_groups(&inp);
        let maxw = inp
            .nets
            .iter()
            .map(|n| n.width.max(n.via_dia.unwrap_or(0.0)))
            .fold(0.0f64, f64::max)
            .max(inp.via.as_ref().map_or(0.0, |v| v.dia))
            .max(inp.fixed.segments.iter().map(|s| s.width).fold(0.0, f64::max))
            .max(inp.fixed.vias.iter().map(|v| v.dia).fold(0.0, f64::max));
        let reach = maxc.max(inp.hole_clearance).max(inp.hole_copper) + 2.0 * maxw + 0.05;
        let ncell = nx * ny;
        let mut r = Router {
            trouble: vec![0; nn],
            partner,
            bundles: Vec::new(),
            bundle_of: vec![None; nn],
            leader: vec![None; nn],
            broad: TKey::default(),
            broad_hard: false,
            stats: Stats::default(),
            g,
            x0,
            y0,
            nx,
            ny,
            nl,
            marg: 0.5 * g, // grid snapping; the exact end geometry is checked again in conflicts()
            hist: vec![0.0; nx * ny * nl],
            scratch: Vec::new(),
            threads: 1,
            pg: Pages::new(nx, ny, nl),
            dead: vec![None; nn],
            net_pads,
            all_pads,
            fsegs_of,
            fvias_of,
            zones_of,
            polys,
            terms: Vec::new(),
            tkeys: Vec::new(),
            vkeys: Vec::new(),
            clock: 0,
            key_budget: usize::MAX,
            pad_bk,
            fseg_bk,
            fvia_bk,
            reach,
            t0: std::time::Instant::now(),
            gen_seg0: inp.fixed.segments.len(),
            gen_via0: inp.fixed.vias.len(),
            fanout_failed: Vec::new(),
            group_of,
            group_clr,
            rules_of,
            input_net,
            stitch_failed: Vec::new(),
            inp,
        };
        r.fanout();
        r.drop_doubled_start();
        r.terms = (0..nn).map(|n| r.build_terms(n)).collect();
        r.build_bundles();
        // memory: A* pages of each thread (at most what one search may touch), history, and one cached obstacle raster
        // per (clearance, preferred clearance, width) key and per via key
        let scratch = (Scratch::cap(r.inp.expand_limit, r.pg.count()) * PAGE_BYTES) as f64 + 0.03 * GB;
        let hist = (ncell * nl * if r.inp.broadside.is_some() { 8 } else { 4 }) as f64;
        let tk = (ncell * nl * 4) as f64;
        let vk = (ncell * 2) as f64;
        let (mut keys, mut vkeys): (Vec<Key>, Vec<Key>) = (Vec::new(), Vec::new());
        for n in (0..nn).filter(|&n| r.inp.nets[n].route && r.terms[n].len() > 1) {
            for w in r.widths(n) {
                let k = r.tkey_of(n, w);
                if !keys.contains(&k) {
                    keys.push(k);
                }
            }
            let k = r.vkey_of(n);
            if r.inp.via.is_some() && nl > 1 && !vkeys.contains(&k) {
                vkeys.push(k);
            }
        }
        let all_keys = keys.len() as f64 * tk + vkeys.len() as f64 * vk;
        let lim = r.inp.mem_limit * GB;
        // as many threads as there are cores, fewer when their pages and all rasters would not fit the limit
        let cores = std::thread::available_parallelism().map_or(1, |n| n.get());
        r.threads = if r.inp.threads > 0 { r.inp.threads } else { cores };
        if lim > 0.0 {
            let room = ((lim - hist - 0.15 * GB - all_keys) / scratch).floor().max(1.0) as usize;
            r.threads = r.threads.min(room);
        }
        r.stats.threads = r.threads;
        let one = scratch + hist + 0.15 * GB;
        let base = r.threads as f64 * scratch + hist + 0.15 * GB;
        let est = if lim > 0.0 { base + all_keys.min((lim - base).max(tk + vk)) } else { base + all_keys };
        r.stats.mem_estimate_gb = est / GB;
        if r.inp.verbose || r.inp.progress {
            eprintln!(
                "memory estimate {:.2} GB: grid {}x{} x {} layers, {} thread(s) x {:.2} GB A*, history {:.2} GB, {} track raster(s) x {:.0} MB, {} via raster(s) x {:.0} MB{}",
                est / GB, nx, ny, nl, r.threads, scratch / GB, hist / GB, keys.len(), tk / 1048576.0, vkeys.len(), vk / 1048576.0,
                if lim > 0.0 { format!(", limit {:.1} GB", r.inp.mem_limit) } else { String::new() }
            );
        }
        if lim > 0.0 && one + tk + vk > lim {
            eprintln!(
                "sxroute: needs at least {:.2} GB, above mem_limit {:.1} GB. Use a coarser grid, fewer routed layers or a higher --mem-limit.",
                (one + tk + vk) / GB, r.inp.mem_limit
            );
            std::process::exit(3);
        }
        if lim > 0.0 {
            r.key_budget = (lim - base).max(tk + vk) as usize;
        }
        r
    }

    /// extra cost per mm of a piece with direction (dx, dy) on layer l (preferred direction)
    pub(crate) fn dir_pen(&self, l: usize, dx: f64, dy: f64) -> f64 {
        let (ax, ay) = (dx.abs(), dy.abs());
        if ax + ay < 1e-12 {
            return 0.0;
        }
        match self.inp.layer_dir.get(l).map(|s| s.as_str()) {
            Some("h") => self.inp.dir_cost * ay / (ax + ay),
            Some("v") => self.inp.dir_cost * ax / (ax + ay),
            _ => 0.0,
        }
    }

    pub(crate) fn has_dir(&self, l: usize) -> bool {
        matches!(self.inp.layer_dir.get(l).map(|s| s.as_str()), Some("h") | Some("v"))
    }

    /// length weighted by the direction cost
    pub(crate) fn wlen(&self, l: usize, a: [f64; 2], b: [f64; 2]) -> f64 {
        norm(sub(b, a)) * (1.0 + self.dir_pen(l, b[0] - a[0], b[1] - a[1]))
    }

    /// cost factor of a layer, never below 1 (the search estimate relies on it)
    pub(crate) fn layer_cost(&self, l: usize) -> f64 {
        self.inp.layer_cost.get(l).copied().unwrap_or(1.0).max(1.0)
    }

    pub(crate) fn elapsed(&self) -> f64 {
        self.t0.elapsed().as_secs_f64()
    }

    /// asked to stop, or over `time_limit`: every phase ends as soon as it can with legal copper
    pub(crate) fn halted(&self) -> bool {
        stop_asked() || (self.inp.time_limit > 0.0 && self.elapsed() > self.inp.time_limit)
    }

    pub(crate) fn all_layers(&self) -> u64 {
        (1u64 << self.nl) - 1
    }

    pub(crate) fn pad_mask(&self, i: usize) -> u64 {
        let p = &self.inp.pads[i];
        if p.layers.is_empty() {
            self.all_layers()
        } else {
            p.layers.iter().fold(0, |m, &l| m | (1u64 << l))
        }
    }

    pub(crate) fn fvia_mask(&self, i: usize) -> u64 {
        let v = &self.inp.fixed.vias[i];
        if v.layers.is_empty() {
            self.all_layers()
        } else {
            v.layers.iter().fold(0, |m, &l| m | (1u64 << l))
        }
    }

    /// a routing to start from already holds the fan-out copper that was just made again
    pub(crate) fn drop_doubled_start(&mut self) {
        let Some(mut st) = self.inp.start.take() else { return };
        let (gs, gv) = (&self.inp.fixed.segments[self.gen_seg0..], &self.inp.fixed.vias[self.gen_via0..]);
        st.segments.retain(|s| {
            !gs.iter()
                .any(|g| g.net == s.net && g.layer == s.layer && ((same(g.a, s.a) && same(g.b, s.b)) || (same(g.a, s.b) && same(g.b, s.a))))
        });
        st.vias.retain(|v| !gv.iter().any(|g| g.net == v.net && same([g.x, g.y], [v.x, v.y])));
        self.inp.start = Some(st);
    }

    /// Fan-out: each SMD pad of a pour/plane net gets a via within `max` of its centre on a straight
    /// (octilinear) stub, the shortest legal one; first the net's via size, then the fallback sizes. Pads that fixed
    /// copper already joins to a via are left alone
    pub(crate) fn fanout(&mut self) {
        let fo = match self.inp.fanout.clone() {
            Some(f) => f,
            None => return,
        };
        for &n in &fo.nets {
            let mut sizes = vec![[self.vdia(n), self.vdrill(n)]];
            sizes.extend(fo.vias.iter().copied());
            let through = |i: usize| self.inp.pads[i].layers.is_empty();
            // pads that the copper already there joins to a via or a through-hole pad
            let served: FxSet<usize> = self
                .build_terms(n)
                .into_iter()
                .filter(|t| t.pads.iter().any(|&i| through(i)) || t.fvias.iter().any(|&v| self.fvia_mask(v).count_ones() > 1))
                .flat_map(|t| t.pads)
                .collect();
            let smd: Vec<usize> = self.all_pads[n].iter().copied().filter(|&i| !through(i) && !fo.in_pad.contains(&i)).collect();
            for &pi in &self.all_pads[n].clone() {
                let p = self.inp.pads[pi].clone();
                if p.layers.is_empty() || !p.target {
                    continue; // through-hole pads reach the plane already
                }
                if served.contains(&pi) || fo.skip.contains(&pi) {
                    self.stats.fanout_skipped += 1;
                    continue;
                }
                let first = if fo.in_pad.contains(&pi) { 0.0 } else { self.g };
                let l = p.layers[0];
                let w = self.inp.nets[n].width.min(2.0 * p.hw.min(p.hh)).max(0.1);
                let mut done = false;
                'size: for sz in &sizes {
                    let (vd, vdr) = (sz[0], sz[1]);
                    // candidates along the 8 directions, from just outside the pad to `max`, shortest first
                    let mut cands: Vec<(f64, usize, [f64; 2])> = Vec::new();
                    for (k, &(di, dj)) in DIRS.iter().enumerate() {
                        let u = unit([di as f64, dj as f64]);
                        let mut t = first;
                        while t <= fo.max + 1e-9 {
                            let v = add([p.x, p.y], mul(u, t));
                            // not in the solder area of any pad of the net: solder would run off into the hole
                            if smd.iter().all(|&q| self.inp.pads[q].dist(v[0], v[1]) >= vd / 2.0 + 0.05) {
                                cands.push((t, (k + 1) % 2, v)); // diagonals first on equal length (dog-bone)
                            }
                            t += self.g;
                        }
                    }
                    cands.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.cmp(&b.1)));
                    for (_, _, v) in cands {
                        let stub = Seg { l, w, a: [p.x, p.y], b: v };
                        if self.via_bad_sz(n, v, vd, vdr, false, 1e-6) || self.seg_bad(n, &stub, false, 1e-6) {
                            continue;
                        }
                        if !same(stub.a, v) {
                            let si = self.inp.fixed.segments.len();
                            self.inp.fixed.segments.push(FixedSeg { net: n as i64, layer: l, width: w, a: stub.a, b: v, join: None });
                            self.fseg_bk.insert(seg_bb(stub.a, v, w / 2.0), si as u32);
                            self.fsegs_of[n].push(si);
                        }
                        let vi = self.inp.fixed.vias.len();
                        self.inp.fixed.vias.push(FixedVia {
                            net: n as i64,
                            x: v[0],
                            y: v[1],
                            dia: vd,
                            drill: vdr,
                            layers: Vec::new(),
                            join: None,
                        });
                        self.fvia_bk.insert([v[0] - vd / 2.0, v[1] - vd / 2.0, v[0] + vd / 2.0, v[1] + vd / 2.0], vi as u32);
                        self.fvias_of[n].push(vi);
                        self.stats.fanout_vias += 1;
                        done = true;
                        break 'size;
                    }
                }
                if !done {
                    self.fanout_failed.push((n, pi));
                }
            }
        }
        if self.inp.verbose || self.inp.progress {
            eprintln!(
                "fan-out: {} vias, {} pads already had one, {} pads without",
                self.stats.fanout_vias,
                self.stats.fanout_skipped,
                self.fanout_failed.len()
            );
        }
    }

    /// terminals of net n: pads, fixed copper and kept zones of the net joined by geometric contact (union-find),
    /// and pads that share a `join` id. A group counts as a terminal when it holds a target pad or fixed copper.
    pub(crate) fn build_terms(&self, n: usize) -> Vec<Terminal> {
        let mut items: Vec<Item> = Vec::new();
        items.extend(self.all_pads[n].iter().map(|&i| Item::Pad(i)));
        items.extend(self.fsegs_of[n].iter().map(|&i| Item::FSeg(i)));
        items.extend(self.fvias_of[n].iter().map(|&i| Item::FVia(i)));
        items.extend(self.zones_of[n].iter().map(|&i| Item::Poly(i)));
        let k = items.len();
        let mut par = Groups::new(k);
        let bbm = |it: Item| -> ([f64; 4], u64) {
            match it {
                Item::Pad(i) => {
                    let p = &self.inp.pads[i];
                    ([p.x - p.hw, p.y - p.hh, p.x + p.hw, p.y + p.hh], self.pad_mask(i))
                }
                Item::FSeg(i) => {
                    let s = &self.inp.fixed.segments[i];
                    (seg_bb(s.a, s.b, s.width / 2.0), 1u64 << s.layer)
                }
                Item::FVia(i) => {
                    let v = &self.inp.fixed.vias[i];
                    ([v.x - v.dia / 2.0, v.y - v.dia / 2.0, v.x + v.dia / 2.0, v.y + v.dia / 2.0], self.fvia_mask(i))
                }
                Item::Poly(i) => (self.polys[i].bb, self.polys[i].layers),
            }
        };
        let e = 1e-4;
        let touch = |a: Item, b: Item| -> bool {
            let ((ba, ma), (bb, mb)) = (bbm(a), bbm(b));
            if ma & mb == 0 || ba[0] > bb[2] + e || bb[0] > ba[2] + e || ba[1] > bb[3] + e || bb[1] > ba[3] + e {
                return false;
            }
            match (a, b) {
                (Item::Pad(i), Item::Pad(j)) => {
                    let (p, q) = (&self.inp.pads[i], &self.inp.pads[j]);
                    p.join.is_some() && p.join == q.join
                }
                (Item::Pad(i), Item::FSeg(j)) | (Item::FSeg(j), Item::Pad(i)) => {
                    let s = &self.inp.fixed.segments[j];
                    self.inp.pads[i].seg_dist(s.a, s.b) <= s.width / 2.0 + e
                }
                (Item::Pad(i), Item::FVia(j)) | (Item::FVia(j), Item::Pad(i)) => {
                    let v = &self.inp.fixed.vias[j];
                    self.inp.pads[i].dist(v.x, v.y) <= v.dia / 2.0 + e
                }
                (Item::Pad(i), Item::Poly(z)) | (Item::Poly(z), Item::Pad(i)) => {
                    let (p, pz) = (&self.inp.pads[i], &self.polys[z]);
                    pz.inside([p.x, p.y])
                        || pz.edges_near([p.x - p.hw, p.y - p.hh, p.x + p.hw, p.y + p.hh], e).iter().any(|&k| {
                            let (u, v) = pz.edges[k as usize];
                            p.seg_dist(u, v) <= e
                        })
                }
                (Item::FSeg(i), Item::FSeg(j)) => {
                    let (s, t) = (&self.inp.fixed.segments[i], &self.inp.fixed.segments[j]);
                    seg_seg(s.a, s.b, t.a, t.b) <= (s.width + t.width) / 2.0 + e
                }
                (Item::FSeg(i), Item::FVia(j)) | (Item::FVia(j), Item::FSeg(i)) => {
                    let (s, v) = (&self.inp.fixed.segments[i], &self.inp.fixed.vias[j]);
                    dist_pt_seg(v.x, v.y, s.a[0], s.a[1], s.b[0], s.b[1]) <= (s.width + v.dia) / 2.0 + e
                }
                (Item::FSeg(i), Item::Poly(z)) | (Item::Poly(z), Item::FSeg(i)) => {
                    let s = &self.inp.fixed.segments[i];
                    self.polys[z].seg_closer(s.a, s.b, s.width / 2.0 + e)
                }
                (Item::FVia(i), Item::FVia(j)) => {
                    let (v, u) = (&self.inp.fixed.vias[i], &self.inp.fixed.vias[j]);
                    norm(sub([v.x, v.y], [u.x, u.y])) <= (v.dia + u.dia) / 2.0 + e
                }
                (Item::FVia(i), Item::Poly(z)) | (Item::Poly(z), Item::FVia(i)) => {
                    let v = &self.inp.fixed.vias[i];
                    self.polys[z].pt_closer([v.x, v.y], v.dia / 2.0 + e)
                }
                (Item::Poly(_), Item::Poly(_)) => false,
            }
        };
        // things with a join id: joined directly (they need not overlap)
        let mut by_join: FxMap<i64, usize> = FxMap::default();
        for (ii, it) in items.iter().enumerate() {
            let id = match *it {
                Item::Pad(i) => self.inp.pads[i].join,
                Item::FSeg(i) => self.inp.fixed.segments[i].join,
                Item::FVia(i) => self.inp.fixed.vias[i].join,
                Item::Poly(_) => None,
            };
            if let Some(j) = id {
                par.join(ii, *by_join.entry(j).or_insert(ii));
            }
        }
        for i in 0..k {
            for j in (i + 1)..k {
                if let (Item::Pad(_), Item::Pad(_)) = (items[i], items[j]) {
                    continue;
                }
                if touch(items[i], items[j]) {
                    par.join(i, j);
                }
            }
        }
        let wn = self.inp.nets[n].width;
        let mut groups: FxMap<usize, Terminal> = FxMap::default();
        let mut order: Vec<usize> = Vec::new();
        for i in 0..k {
            let rt = par.find(i);
            if !groups.contains_key(&rt) {
                order.push(rt);
            }
            let t = groups.entry(rt).or_default();
            match items[i] {
                Item::Pad(p) => {
                    t.pads.push(p);
                    if self.inp.pads[p].target {
                        t.targets.push(p);
                    }
                }
                Item::FSeg(s) => t.fsegs.push(s),
                Item::FVia(v) => t.fvias.push(v),
                Item::Poly(z) => t.zones.push(z),
            }
        }
        let mut out = Vec::new();
        for rt in order {
            let mut t = groups.remove(&rt).unwrap();
            if t.targets.is_empty() && t.fsegs.is_empty() && t.fvias.is_empty() {
                continue;
            }
            t.width = t.targets.iter().map(|&p| self.inp.pads[p].width.unwrap_or(wn).min(wn)).fold(wn, f64::min);
            out.push(t);
        }
        out
    }

    /// a point that stands for a terminal (reports, area rip-up)
    pub(crate) fn term_pos(&self, n: usize, t: usize) -> [f64; 2] {
        let tm = &self.terms[n][t];
        if let Some(&p) = tm.targets.first().or(tm.pads.first()) {
            return [self.inp.pads[p].x, self.inp.pads[p].y];
        }
        if let Some(&s) = tm.fsegs.first() {
            return self.inp.fixed.segments[s].a;
        }
        if let Some(&v) = tm.fvias.first() {
            return [self.inp.fixed.vias[v].x, self.inp.fixed.vias[v].y];
        }
        [0.0, 0.0]
    }

    pub(crate) fn xy(&self, c: usize) -> (f64, f64) {
        (self.x0 + (c % self.nx) as f64 * self.g, self.y0 + (c / self.nx) as f64 * self.g)
    }

    pub(crate) fn cell(&self, x: f64, y: f64) -> Option<usize> {
        let i = ((x - self.x0) / self.g).round();
        let j = ((y - self.y0) / self.g).round();
        if i < 0.0 || j < 0.0 || i as usize >= self.nx || j as usize >= self.ny {
            return None;
        }
        Some(j as usize * self.nx + i as usize)
    }

    pub(crate) fn pclr(&self, a: usize, b: i64) -> f64 {
        self.pcls(a as i64).max(self.pcls(b)).max(self.between(self.group_of[a], b))
    }

    /// clearance that a rule between two nets asks for: a net of group g and net m
    pub(crate) fn between(&self, g: usize, m: i64) -> f64 {
        if g == 0 || m < 0 || m as usize >= self.group_of.len() {
            0.0
        } else {
            self.group_clr[g][self.group_of[m as usize]]
        }
    }

    /// Nets that the same rules between nets name in the same way form a group (0: named by none), so that the obstacle
    /// rasters can be shared. -> (group of each net, clearance per pair of groups)
    fn net_groups(inp: &Input) -> (Vec<usize>, Vec<Vec<f64>>) {
        let sides = |n: usize| -> Vec<(bool, bool)> { inp.clearances.iter().map(|r| (r.a.contains(&n), r.b.contains(&n))).collect() };
        let mut kinds: Vec<Vec<(bool, bool)>> = vec![vec![(false, false); inp.clearances.len()]];
        let of = (0..inp.nets.len())
            .map(|n| {
                let s = sides(n);
                kinds.iter().position(|k| *k == s).unwrap_or_else(|| {
                    kinds.push(s);
                    kinds.len() - 1
                })
            })
            .collect();
        let need = |x: &[(bool, bool)], y: &[(bool, bool)]| {
            let hit = inp.clearances.iter().zip(x.iter().zip(y)).filter(|(_, (p, q))| (p.0 && q.1) || (p.1 && q.0));
            hit.map(|(r, _)| r.min).fold(0.0, f64::max)
        };
        let clr = kinds.iter().map(|x| kinds.iter().map(|y| need(x, y)).collect()).collect();
        (of, clr)
    }

    /// own clearance of a net (0 for no net)
    pub(crate) fn cls(&self, m: i64) -> f64 {
        if m < 0 || m as usize >= self.inp.nets.len() {
            0.0
        } else {
            self.inp.nets[m as usize].clearance
        }
    }

    pub(crate) fn pcls(&self, m: i64) -> f64 {
        if m < 0 || m as usize >= self.inp.nets.len() {
            0.0
        } else {
            let n = &self.inp.nets[m as usize];
            n.pref_clearance.unwrap_or(n.clearance)
        }
    }

    pub(crate) fn vdia(&self, n: usize) -> f64 {
        self.inp.nets[n].via_dia.or(self.inp.via.as_ref().map(|v| v.dia)).unwrap_or(0.0)
    }

    pub(crate) fn vdrill(&self, n: usize) -> f64 {
        self.inp.nets[n].via_drill.or(self.inp.via.as_ref().map(|v| v.drill)).unwrap_or(0.0)
    }

    /// least centre distance of a via of net a to a via of net b: copper clearance or hole-to-hole, the larger
    pub(crate) fn via_via(&self, a: usize, b: usize) -> f64 {
        (self.clr(a, b as i64) + self.vdia(a) / 2.0 + self.vdia(b) / 2.0)
            .max(self.inp.hole_clearance + self.vdrill(a) / 2.0 + self.vdrill(b) / 2.0)
    }

    /// least distance from the centre of a via of net v to the copper edge of net t: copper clearance from the
    /// via pad, or hole clearance from the drill, the larger
    pub(crate) fn via_cu(&self, v: usize, t: usize) -> f64 {
        (self.clr(v, t as i64) + self.vdia(v) / 2.0).max(self.inp.hole_copper + self.vdrill(v) / 2.0)
    }

    pub(crate) fn clr(&self, a: usize, b: i64) -> f64 {
        self.cls(a as i64).max(self.cls(b)).max(self.between(self.group_of[a], b))
    }

    pub(crate) fn mates(&self, n: usize) -> Vec<usize> {
        self.bundle_of[n].map_or(Vec::new(), |b| self.bundles[b].iter().copied().filter(|&m| m != n).collect())
    }

    /// the bundles in routing order, and who follows whom
    pub(crate) fn build_bundles(&mut self) {
        for b in self.inp.bundles.clone() {
            let mut m: Vec<usize> = Vec::new();
            for &n in &b.nets {
                if self.inp.nets[n].route
                    && self.terms[n].len() > 1
                    && self.partner[n].is_none()
                    && self.bundle_of[n].is_none()
                    && !m.contains(&n)
                {
                    m.push(n);
                }
            }
            if m.len() < 2 {
                continue;
            }
            if b.order == "auto" {
                // the part that most members have a pad on; its pins along the longer side of their box
                let mut cnt: std::collections::BTreeMap<&str, usize> = std::collections::BTreeMap::new();
                for &n in &m {
                    let mut parts: Vec<&str> =
                        self.all_pads[n].iter().map(|&p| self.inp.pads[p].part.as_str()).filter(|p| !p.is_empty()).collect();
                    parts.sort_unstable();
                    parts.dedup();
                    parts.into_iter().for_each(|p| *cnt.entry(p).or_default() += 1);
                }
                let src = cnt.iter().max_by(|a, b| a.1.cmp(b.1).then(b.0.cmp(a.0))).map(|(p, _)| p.to_string()).unwrap_or_default();
                let at = |n: usize| -> [f64; 2] {
                    let ps = &self.all_pads[n];
                    let p = ps.iter().find(|&&p| !src.is_empty() && self.inp.pads[p].part == src).or(ps.first());
                    p.map_or([0.0, 0.0], |&p| [self.inp.pads[p].x, self.inp.pads[p].y])
                };
                let sp =
                    |k: usize| m.iter().map(|&n| at(n)[k]).fold(f64::MIN, f64::max) - m.iter().map(|&n| at(n)[k]).fold(f64::MAX, f64::min);
                let ax = if sp(0) >= sp(1) { 0 } else { 1 };
                let mut key: Vec<(f64, f64, usize)> = m.iter().map(|&n| (at(n)[ax], at(n)[1 - ax], n)).collect();
                key.sort_by(|a, b| a.partial_cmp(b).unwrap());
                m = key.into_iter().map(|k| k.2).collect();
            }
            for (k, &n) in m.iter().enumerate() {
                self.bundle_of[n] = Some(self.bundles.len());
                if k > 0 {
                    self.leader[n] = Some((m[k - 1], b.gap));
                }
            }
            self.bundles.push(m);
        }
    }

    /// the track widths net n is routed with
    pub(crate) fn widths(&self, n: usize) -> Vec<f64> {
        let mut v: Vec<f64> = Vec::new();
        for t in &self.terms[n] {
            if !v.iter().any(|w| (w - t.width).abs() < 1e-9) {
                v.push(t.width);
            }
        }
        v
    }

    /// the terminal the tree grows from: the one with the most fixed copper, else the largest pad
    pub(crate) fn term_weight(&self, t: &Terminal) -> f64 {
        let pad = t.pads.iter().map(|&p| self.inp.pads[p].hw * self.inp.pads[p].hh).fold(0.0, f64::max);
        (t.fsegs.len() + t.fvias.len() + 50 * t.zones.len()) as f64 * 1e3 + pad
    }

    pub(crate) fn pair_gap(&self, n: usize) -> f64 {
        self.inp.pairs.iter().find(|p| p.p == n || p.n == n).map_or(0.0, |p| p.gap)
    }
}
