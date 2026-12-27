//! Routing one net: A* on the grid, coarse search and corridor for long nets.

use crate::board::*;
use crate::geom::*;
use crate::raster::*;
use crate::rules::*;
use crate::util::*;

impl Router {
    /// route one net
    pub(crate) fn route_one(&mut self, n: usize, routes: &[Route], pf: f32, strict: bool) -> Route {
        self.route_batch(&[n], routes, pf, strict).pop().unwrap()
    }

    /// route several nets at the same time, each against the same `routes` (they do not see each other's new
    /// copper). The result depends on the batch, never on the number of threads.
    pub(crate) fn route_batch(&mut self, ns: &[usize], routes: &[Route], pf: f32, strict: bool) -> Vec<Route> {
        self.prep(ns, routes);
        let nth = self.threads.min(ns.len()).max(1);
        let mut scr = std::mem::take(&mut self.scratch);
        while scr.len() < nth {
            scr.push(Scratch::default());
        }
        let mut res: Vec<Option<(Route, Vec<bool>)>> = vec![None; ns.len()];
        if nth == 1 {
            for (k, &n) in ns.iter().enumerate() {
                res[k] = Some(self.route_net(&mut scr[0], n, routes, pf, strict));
            }
        } else {
            let next = std::sync::atomic::AtomicUsize::new(0);
            let out = std::sync::Mutex::new(&mut res);
            let me = &*self;
            std::thread::scope(|sp| {
                for sc in scr.iter_mut().take(nth) {
                    let (next, out) = (&next, &out);
                    sp.spawn(move || loop {
                        let k = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                        if k >= ns.len() {
                            break;
                        }
                        let r = me.route_net(sc, ns[k], routes, pf, strict);
                        out.lock().unwrap()[k] = Some(r);
                    });
                }
            });
        }
        for sc in &mut scr {
            self.stats.expanded += std::mem::take(&mut sc.expanded);
            self.stats.searches += std::mem::take(&mut sc.searches);
            self.stats.widened += std::mem::take(&mut sc.widened);
            self.stats.limit_hits += std::mem::take(&mut sc.limit_hits);
            self.stats.corridors += std::mem::take(&mut sc.corridors);
        }
        self.scratch = scr;
        res.into_iter()
            .zip(ns)
            .map(|(r, &n)| {
                let (rt, dead) = r.unwrap();
                self.dead[n] = Some(dead);
                rt
            })
            .collect()
    }

    /// Terminals closed in by fixed things (pads, fixed copper, kept zones, rule areas, edge): a flood from the
    /// terminal over every cell a track or via of this net may use ends before it meets another terminal. No order
    /// of the nets changes that, so they are found once and never searched for again.
    pub(crate) fn closed_in(&self, marks: &mut Marks, n: usize, views: &[(f64, View)]) -> Vec<bool> {
        let terms = &self.terms[n];
        let nc = self.nx * self.ny;
        let cells: Vec<Vec<u32>> =
            terms.iter().map(|t| self.term_cells(t, t.width).iter().map(|&(c, l, _)| (l * nc + c) as u32).collect()).collect();
        let mut owner: FxMap<u32, usize> = FxMap::default();
        for (t, cs) in cells.iter().enumerate() {
            for &k in cs {
                owner.entry(k).or_insert(t);
            }
        }
        (0..terms.len())
            .map(|t| {
                let v = &views.iter().find(|(w, _)| (w - terms[t].width).abs() < 1e-9).unwrap().1;
                self.pocket(marks, v, &cells[t], false, |k| owner.get(&k).is_some_and(|&o| o != t))
            })
            .collect()
    }

    /// Flood from `start` over the cells a track or via of this net may use (`strict`: other nets' copper blocks too).
    /// True when it ends, after at most 60 000 cells, without meeting a cell that is `met`.
    pub(crate) fn pocket<F: Fn(u32) -> bool>(&self, marks: &mut Marks, v: &View, start: &[u32], strict: bool, met: F) -> bool {
        const LIMIT: usize = 60_000;
        let nc = self.nx * self.ny;
        let shut = |c: [u8; 4]| c[HARD] > 0 || (strict && c[SOFT] > 0);
        let mut todo: Vec<u32> = start.to_vec();
        todo.sort_unstable();
        todo.dedup();
        if todo.iter().any(|&k| met(k)) {
            return false;
        }
        marks.reset(self.pg.count());
        for &k in &todo {
            let c = k as usize % nc;
            marks.set(&self.pg, k as usize / nc, c % self.nx, c / self.nx);
        }
        let mut seen = todo.len();
        while let Some(k) = todo.pop() {
            if seen > LIMIT {
                return false;
            }
            let (l, c) = (k as usize / nc, k as usize % nc);
            let (i, j) = (c % self.nx, c / self.nx);
            for (di, dj) in DIRS {
                let (ni, nj) = (i as i64 + di as i64, j as i64 + dj as i64);
                if ni < 0 || nj < 0 || ni >= self.nx as i64 || nj >= self.ny as i64 || shut(v.cell_ij(l, ni as usize, nj as usize)) {
                    continue;
                }
                // a marked cell was asked for `met` when it was marked
                if marks.set(&self.pg, l, ni as usize, nj as usize) {
                    let k2 = (l * nc + nj as usize * self.nx + ni as usize) as u32;
                    if met(k2) {
                        return false;
                    }
                    seen += 1;
                    todo.push(k2);
                }
            }
            let vc = if self.nl > 1 { v.via_ij(i, j) } else { [1, 1] };
            if vc[VHARD] == 0 && !(strict && vc[VSOFT] > 0) {
                for l2 in 0..self.nl {
                    if l2 != l && !shut(v.cell_ij(l2, i, j)) && marks.set(&self.pg, l2, i, j) {
                        let k2 = (l2 * nc + c) as u32;
                        if met(k2) {
                            return false;
                        }
                        seen += 1;
                        todo.push(k2);
                    }
                }
            }
        }
        true
    }

    /// cells where net n starts from or ends on a terminal: pad centres, fixed copper (with its direction, for the
    /// 45-degree branch rule), and a band just inside each kept zone of the net
    pub(crate) fn term_cells(&self, t: &Terminal, w: f64) -> Vec<(usize, usize, usize)> {
        let mut v = Vec::new();
        for &pi in &t.pads {
            let p = &self.inp.pads[pi];
            if let Some(c) = self.cell(p.x, p.y) {
                for l in 0..self.nl {
                    if p.on(l) {
                        v.push((c, l, NONE));
                    }
                }
            }
        }
        for &si in &t.fsegs {
            let s = &self.inp.fixed.segments[si];
            let (a, b) = (s.a, s.b);
            let d = (((b[1] - a[1]).atan2(b[0] - a[0]) / std::f64::consts::FRAC_PI_4).round() as i64).rem_euclid(8) as usize;
            let k = (norm(sub(b, a)) / self.g).ceil().max(1.0) as usize;
            for q in 0..=k {
                let f = q as f64 / k as f64;
                if let Some(c) = self.cell(a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])) {
                    v.push((c, s.layer, d % 4));
                }
            }
        }
        for &vi in &t.fvias {
            let fv = &self.inp.fixed.vias[vi];
            let m = self.fvia_mask(vi);
            if let Some(c) = self.cell(fv.x, fv.y) {
                for l in 0..self.nl {
                    if m & (1u64 << l) != 0 {
                        v.push((c, l, NONE));
                    }
                }
            }
        }
        for &z in &t.zones {
            let p = &self.polys[z];
            let (lo, hi) = (w / 2.0 + 0.5 * self.g, w / 2.0 + 2.0 * self.g);
            let mut cand: FxSet<usize> = FxSet::default();
            for &(a, b) in &p.edges {
                self.stamp_area(
                    seg_bb(a, b, 0.0),
                    hi,
                    |x, y| dist_pt_seg(x, y, a[0], a[1], b[0], b[1]),
                    |c| {
                        cand.insert(c);
                    },
                );
            }
            let mut cs: Vec<usize> = cand.into_iter().collect();
            cs.sort_unstable();
            for c in cs {
                let (x, y) = self.xy(c);
                if p.inside([x, y]) && !p.pt_closer([x, y], lo) {
                    for l in 0..self.nl {
                        if p.on(l) {
                            v.push((c, l, NONE));
                        }
                    }
                }
            }
        }
        v
    }

    /// boxes (with layers) of a terminal's copper, for the A* estimate
    pub(crate) fn term_rects(&self, t: &Terminal) -> Vec<([f64; 4], u64)> {
        let mut v = Vec::new();
        for &pi in &t.pads {
            let p = &self.inp.pads[pi];
            v.push(([p.x - p.hw, p.y - p.hh, p.x + p.hw, p.y + p.hh], self.pad_mask(pi)));
        }
        for &si in &t.fsegs {
            let s = &self.inp.fixed.segments[si];
            v.push((seg_bb(s.a, s.b, 0.0), 1u64 << s.layer));
        }
        for &vi in &t.fvias {
            let f = &self.inp.fixed.vias[vi];
            v.push(([f.x, f.y, f.x, f.y], self.fvia_mask(vi)));
        }
        for &z in &t.zones {
            v.push((self.polys[z].bb, self.polys[z].layers));
        }
        v
    }

    /// A* from the tree (sources) to any goal cell, inside the window [i0, j0, i1, j1] (cells). Returns the path
    /// as (cell, layer) from source to goal.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn astar(
        &self,
        sc: &mut Scratch,
        rs: &View,
        sources: &[(usize, usize, usize)], // (cell, layer, track direction class or NONE)
        goal: &FxSet<u32>,
        rects: &[([f64; 4], u64)],
        pf: f32,
        strict: bool,
        win: [usize; 4],
        limit: usize,
        corr: &[bool],
        lim: &Limits,
        wt: Weights,
    ) -> Option<Vec<(usize, usize)>> {
        let pf = pf * wt.soft;
        let ncell = self.nx * self.ny;
        let ntx = self.nx.div_ceil(TILE);
        // broadside: the facing layers of each layer, and the price (rising with the overlap price)
        let (faces, bcost): (Vec<Vec<usize>>, f32) = match &self.inp.broadside {
            Some(b) => (
                (0..self.nl)
                    .map(|l| {
                        b.layers
                            .iter()
                            .filter_map(|p| {
                                if p[0] == l {
                                    Some(p[1])
                                } else if p[1] == l {
                                    Some(p[0])
                                } else {
                                    None
                                }
                            })
                            .filter(|&x| x < self.nl)
                            .collect()
                    })
                    .collect(),
                b.cost as f32 * (pf / 4.0).max(1.0),
            ),
            None => (vec![Vec::new(); self.nl], 0.0),
        };
        let mate_c = self.inp.bundle_cross as f32 * (pf / 2.0).max(1.0);
        let max_pages = Scratch::cap(self.inp.expand_limit, self.pg.count());
        sc.begin(self.pg.count());
        sc.limit_hit = false;
        let g = self.g as f32;
        let b45 = self.inp.bend45 as f32;
        let b90 = self.inp.bend90 as f32;
        let (x0, y0, gg, nx) = (self.x0, self.y0, self.g, self.nx);
        let via_c = self.inp.via.as_ref().map_or(0.0, |v| v.cost) * wt.via;
        let hist_c = 0.5 * wt.soft;
        let lcost: Vec<f32> = (0..self.nl).map(|l| if wt.soft < 1.0 { 1.0 } else { self.layer_cost(l) as f32 }).collect();
        let pairw = self.inp.pair_weight as f32;
        let near_c = self.inp.near_cost as f32 * wt.soft;
        let dpen: Vec<f32> = (0..self.nl * 8)
            .map(|k| {
                let (di, dj) = DIRS[k % 8];
                self.dir_pen(k / 8, di as f64, dj as f64) as f32 * wt.soft
            })
            .collect();
        // many goal boxes: their common bounding box (still a lower bound)
        let merged: Vec<([f64; 4], u64)>;
        let rects = if rects.len() > 48 {
            let bb = rects.iter().fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |b, (r, _)| {
                [b[0].min(r[0]), b[1].min(r[1]), b[2].max(r[2]), b[3].max(r[3])]
            });
            merged = vec![(bb, u64::MAX)];
            &merged[..]
        } else {
            rects
        };
        // octile distance to the nearest goal box, plus a via where that box is not on this layer (consistent:
        // reaching a goal on another layer costs at least one via)
        let h = |i: usize, j: usize, l: usize| -> f32 {
            let (x, y) = (x0 + i as f64 * gg, y0 + j as f64 * gg);
            let mut best = f64::MAX;
            for (r, m) in rects {
                let dx = (r[0] - x).max(x - r[2]).max(0.0);
                let dy = (r[1] - y).max(y - r[3]).max(0.0);
                let mut o = dx.max(dy) + (SQ2 - 1.0) * dx.min(dy);
                if m & (1u64 << l) == 0 {
                    o += via_c;
                }
                if o < best {
                    best = o;
                }
            }
            best as f32
        };
        // states are numbered slot << 14 | cell in page << 4 | direction
        let pg = self.pg;
        let mut buckets = std::mem::take(&mut sc.buckets);
        // bucket queue: f in steps of a fifth of a grid step; the newest entry of a bucket goes first (depth first
        // among equals). The estimate is consistent except beside a pair partner or bundle neighbour, where the
        // coupling discount can make f fall: such an entry goes into the current bucket
        let inv = 5.0 / g;
        let mut base = f32::MAX;
        for &(c, l, _) in sources {
            base = base.min(h(c % nx, c / nx, l));
        }
        let (mut cur, mut top, mut pushed) = (0usize, 0usize, 0usize);
        macro_rules! push {
            ($f:expr, $g:expr, $s:expr) => {{
                let k = ((($f - base) * inv) as usize).clamp(cur, 1 << 21);
                if k >= buckets.len() {
                    buckets.resize_with(k + 1 + k / 4, Vec::new);
                }
                top = top.max(k);
                buckets[k].push(($g, $s as u32));
                pushed += 1;
            }};
        }
        // track direction at source cells: leaving along the track costs 0, at 45 deg 0, at 90 deg (a T) bend90
        let mut src_dir: FxMap<u32, usize> = FxMap::default();
        for &(c, l, td) in sources {
            if lim.layers & (1u64 << l) == 0 {
                continue;
            }
            let (i, j) = (c % nx, c / nx);
            let sl = sc.slot(pg.page(l, i, j));
            let q = Pages::local(i, j);
            let p = &mut sc.pages[sl];
            if p.g[q][NONE] > 0.0 {
                p.g[q][NONE] = 0.0;
                p.par[q][NONE] = 255;
                push!(h(i, j, l), 0.0f32, sl << 14 | q << 4 | NONE);
            }
            if td != NONE {
                src_dir.insert((l * ncell + c) as u32, td);
            }
        }
        let via = self.inp.via.clone();
        let mut expanded = 0usize;
        let [wi0, wj0, wi1, wj1] = win;
        let mut found = None;
        'search: while cur <= top {
            let (gc, s) = match buckets.get_mut(cur).and_then(|b| b.pop()) {
                Some(e) => e,
                None => {
                    cur += 1;
                    continue;
                }
            };
            let (slot, q, d) = (s as usize >> 14, (s as usize >> 4) & (PC - 1), s as usize & 15);
            if gc > sc.pages[slot].g[q][d] {
                continue;
            }
            let p0 = sc.org[slot] as usize;
            let (l, pj, pi) = (p0 / (pg.npx * pg.npy), (p0 / pg.npx) % pg.npy, p0 % pg.npx);
            let (ci, cj) = ((pi << PB) + (q & (PS - 1)), (pj << PB) + (q >> PB));
            let lc = l * ncell + cj * nx + ci;
            if sc.pages[slot].par[q][d] != 255 && goal.contains(&(lc as u32)) {
                // reconstruct
                let mut path = vec![(cj * nx + ci, l)];
                let (mut kl, mut ki, mut kj, mut kd) = (l, ci, cj, d);
                loop {
                    let sl = sc.pt[pg.page(kl, ki, kj)] as usize - 1;
                    let p = sc.pages[sl].par[Pages::local(ki, kj)][kd];
                    if p == 255 {
                        break;
                    }
                    if kd < 8 {
                        ki = (ki as i32 - DIRS[kd].0) as usize;
                        kj = (kj as i32 - DIRS[kd].1) as usize;
                        kd = p as usize;
                    } else {
                        kl = (p / 8) as usize;
                        kd = (p % 8) as usize;
                    }
                    path.push((kj * nx + ki, kl));
                }
                path.reverse();
                found = Some(path);
                break 'search;
            }
            // directions this cell was already left in without a bend by a cheaper arrival: a later arrival cannot be
            // better there. (Counting 45-degree bends as well was faster, but the small losses added up along a way:
            // branches left the trunk too early, up to 10 % more track on small blocks.)
            let done = sc.pages[slot].left[q];
            expanded += 1;
            if expanded > limit || sc.npages > max_pages {
                sc.limit_hit = true;
                break 'search;
            }
            let mut mark = 0u8;
            for nd in 0..8 {
                if done & (1 << nd) != 0 {
                    continue;
                }
                let mut extra = 0.0f32;
                if d != NONE {
                    match turn(d, nd) {
                        0 => mark |= 1 << nd,
                        1 => extra += b45,
                        2 => extra += b90,
                        _ => continue, // acute or reverse
                    }
                } else {
                    mark |= 1 << nd;
                    if let Some(&td) = src_dir.get(&(lc as u32)) {
                        // branching off an existing track of this net: td is the track's direction (undirected)
                        let t = turn(td, nd).min(turn((td + 4) % 8, nd));
                        if t == 2 {
                            extra += b90;
                        }
                    }
                }
                let (di, dj) = DIRS[nd];
                let (ni, nj) = (ci as i32 + di, cj as i32 + dj);
                if ni < wi0 as i32 || nj < wj0 as i32 || ni > wi1 as i32 || nj > wj1 as i32 {
                    continue;
                }
                let (ni, nj) = (ni as usize, nj as usize);
                if !corr.is_empty() && !corr[nj / TILE * ntx + ni / TILE] {
                    continue;
                }
                let cell = rs.cell_ij(l, ni, nj);
                if cell[HARD] > 0 {
                    continue;
                }
                let occ = cell[SOFT];
                if strict && occ > 0 {
                    continue;
                }
                let k2 = l * ncell + nj * nx + ni;
                if !lim.avoid.is_empty() && lim.avoid.contains(&(k2 as u32)) {
                    continue;
                }
                let mut broad = 0.0;
                if !faces[l].is_empty() && faces[l].iter().any(|&lp| rs.broad_at(lp, ni, nj, nd)) {
                    if self.broad_hard {
                        continue;
                    }
                    broad = bcost;
                }
                // charged on entering a bundle mate's track, not for every cell of it
                let mate = if !rs.mates.is_empty()
                    && rs.mates.contains(&((nj * nx + ni) as u32))
                    && !rs.mates.contains(&((cj * nx + ci) as u32))
                {
                    mate_c
                } else {
                    0.0
                };
                let step = if nd % 2 == 1 { g * SQ2 as f32 } else { g };
                let nearc = if cell[NEAR] > 0 || cell[SNEAR] > 0 { near_c } else { 0.0 };
                let gf = if !rs.guide.is_empty() && rs.guide.contains(&(k2 as u32)) { 1.0 / (1.0 + pairw) } else { 1.0 };
                // the coupling discount applies to the length only, never to overlap, history or near-clearance costs
                let cost =
                    step * lcost[l] * (gf + dpen[l * 8 + nd] + nearc + if occ > 0 { pf } else { 0.0 } + hist_c * self.hist[k2] + broad)
                        + extra
                        + mate;
                let ng = gc + cost;
                let sl2 = sc.slot(pg.page(l, ni, nj));
                let q2 = Pages::local(ni, nj);
                let p2 = &mut sc.pages[sl2];
                if ng < p2.g[q2][nd] {
                    p2.g[q2][nd] = ng;
                    p2.par[q2][nd] = d as u8;
                    push!(ng + h(ni, nj, l), ng, sl2 << 14 | q2 << 4 | nd);
                }
            }
            sc.pages[slot].left[q] |= mark;
            // via: change layer here (the first arrival is the cheapest)
            if let Some(v) = &via {
                if self.nl > 1 && wt.vias && d != NONE && !sc.pages[slot].via[q] {
                    sc.pages[slot].via[q] = true;
                    let vc = rs.via_ij(ci, cj);
                    if vc[VHARD] == 0 && !(strict && vc[VSOFT] > 0) {
                        let ng = gc + via_c as f32 + if vc[VSOFT] > 0 { pf * v.dia as f32 } else { 0.0 };
                        for l2 in 0..self.nl {
                            if l2 == l || lim.layers & (1u64 << l2) == 0 || rs.cell_ij(l2, ci, cj)[HARD] > 0 {
                                continue;
                            }
                            let sl2 = sc.slot(pg.page(l2, ci, cj));
                            let p2 = &mut sc.pages[sl2];
                            if ng < p2.g[q][NONE] {
                                p2.g[q][NONE] = ng;
                                p2.par[q][NONE] = (l * 8 + d) as u8;
                                push!(ng + h(ci, cj, l2), ng, sl2 << 14 | q << 4 | NONE);
                            }
                        }
                    }
                }
            }
        }
        sc.expanded += expanded as u64;
        if pushed > 4_000_000 {
            buckets = Vec::new(); // do not hold on to the memory of a very large search
        } else {
            for b in buckets.iter_mut().take(top + 1).skip(cur) {
                b.clear();
            }
        }
        sc.buckets = buckets;
        found
    }

    /// The way from the tree to the nearest goal on tiles of 8 x 8 cells: a tile costs the mean of its free cells
    /// (length, preferred clearance, overlap, history), a tile without a free cell is closed. Only a guess where
    /// the fine search should look, never copper.
    pub(crate) fn coarse(
        &self,
        rs: &View,
        sources: &[(usize, usize, usize)],
        goal: &FxSet<u32>,
        rects: &[([f64; 4], u64)],
        pf: f32,
        strict: bool,
    ) -> Option<Vec<usize>> {
        use std::cmp::Reverse;
        let (tx, ty) = (self.nx.div_ceil(TILE), self.ny.div_ceil(TILE));
        let nt = tx * ty;
        let nc = self.nx * self.ny;
        let tile_of = |c: usize| (c / self.nx) / TILE * tx + (c % self.nx) / TILE;
        let near_c = self.inp.near_cost as f32;
        let via_c = self.inp.via.as_ref().map_or(0.0, |v| v.cost) as f32;
        let mut cost = vec![0.0f32; nt * self.nl]; // 0: not computed yet, MAX: closed
        let mut vias = vec![0u8; nt]; // 0: not computed yet, 1: none, 2: possible
        let mut g = vec![f32::MAX; nt * self.nl];
        let mut par = vec![u32::MAX; nt * self.nl];
        let goals: FxSet<u32> = goal.iter().map(|&k| ((k as usize / nc) * nt + tile_of(k as usize % nc)) as u32).collect();
        let starts: FxSet<u32> = sources.iter().map(|s| (s.1 * nt + tile_of(s.0)) as u32).collect();
        let tl = TILE as f64 * self.g;
        // one box around all goals: a lower bound is enough here
        let bb = rects
            .iter()
            .fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |b, (r, _)| [b[0].min(r[0]), b[1].min(r[1]), b[2].max(r[2]), b[3].max(r[3])]);
        let h = |t: usize| -> f32 {
            let (x, y) = (self.x0 + ((t % tx) as f64 + 0.5) * tl, self.y0 + ((t / tx) as f64 + 0.5) * tl);
            let dx = (bb[0] - x).max(x - bb[2]).max(0.0);
            let dy = (bb[1] - y).max(y - bb[3]).max(0.0);
            (dx.max(dy) + (SQ2 - 1.0) * dx.min(dy)) as f32
        };
        let mut eval = |l: usize, t: usize| -> f32 {
            let k = l * nt + t;
            if cost[k] == 0.0 {
                let (i0, j0) = (t % tx * TILE, t / tx * TILE);
                let (mut sum, mut free) = (0.0f32, 0usize);
                for j in j0..(j0 + TILE).min(self.ny) {
                    for i in i0..(i0 + TILE).min(self.nx) {
                        let c = rs.cell_ij(l, i, j);
                        if c[HARD] > 0 || (strict && c[SOFT] > 0) {
                            continue;
                        }
                        free += 1;
                        sum += 1.0
                            + if c[NEAR] > 0 || c[SNEAR] > 0 { near_c } else { 0.0 }
                            + if c[SOFT] > 0 { pf } else { 0.0 }
                            + 0.5 * self.hist[l * nc + j * self.nx + i];
                    }
                }
                cost[k] = if free == 0 { f32::MAX } else { sum / free as f32 };
            }
            cost[k]
        };
        let mut pq = std::collections::BinaryHeap::new();
        let mut st: Vec<u32> = starts.into_iter().collect();
        st.sort_unstable();
        for k in st {
            g[k as usize] = 0.0;
            pq.push(Reverse((h(k as usize % nt).to_bits(), k)));
        }
        while let Some(Reverse((fb, k))) = pq.pop() {
            let k = k as usize;
            let (l, t) = (k / nt, k % nt);
            if f32::from_bits(fb) > g[k] + h(t) + 1e-4 {
                continue;
            }
            if goals.contains(&(k as u32)) {
                let mut way = vec![t];
                let mut q = k;
                while par[q] != u32::MAX {
                    q = par[q] as usize;
                    way.push(q % nt);
                }
                return Some(way);
            }
            let (ti, tj) = ((t % tx) as i32, (t / tx) as i32);
            let here = match eval(l, t) {
                f32::MAX => 1.0, // the start tile may be closed around a pad
                c => c,
            };
            for (d, (di, dj)) in DIRS.iter().enumerate() {
                let (ni, nj) = (ti + di, tj + dj);
                if ni < 0 || nj < 0 || ni >= tx as i32 || nj >= ty as i32 {
                    continue;
                }
                let t2 = nj as usize * tx + ni as usize;
                let k2 = l * nt + t2;
                let c2 = match eval(l, t2) {
                    f32::MAX if goals.contains(&(k2 as u32)) => 1.0,
                    f32::MAX => continue,
                    c => c,
                };
                let len = (tl * if d % 2 == 1 { SQ2 } else { 1.0 }) as f32;
                let ng = g[k] + len * 0.5 * (here + c2);
                if ng < g[k2] {
                    g[k2] = ng;
                    par[k2] = k as u32;
                    pq.push(Reverse(((ng + h(t2)).to_bits(), k2 as u32)));
                }
            }
            if vias[t] == 0 {
                let (i0, j0) = (t % tx * TILE, t / tx * TILE);
                let any = (j0..(j0 + TILE).min(self.ny)).any(|j| {
                    (i0..(i0 + TILE).min(self.nx)).any(|i| {
                        let v = rs.via_ij(i, j);
                        v[VHARD] == 0 && !(strict && v[VSOFT] > 0)
                    })
                });
                vias[t] = 1 + any as u8;
            }
            if vias[t] == 2 {
                for l2 in 0..self.nl {
                    let k2 = l2 * nt + t;
                    if l2 != l && g[k] + via_c < g[k2] && eval(l2, t) < f32::MAX {
                        g[k2] = g[k] + via_c;
                        par[k2] = k as u32;
                        pq.push(Reverse(((g[k2] + h(t)).to_bits(), k2 as u32)));
                    }
                }
            }
        }
        None
    }

    /// the tiles within `wide` tiles of a coarse way
    pub(crate) fn corridor(&self, way: &[usize], wide: usize) -> Vec<bool> {
        let (tx, ty) = (self.nx.div_ceil(TILE), self.ny.div_ceil(TILE));
        let mut v = vec![false; tx * ty];
        for &t in way {
            let (i, j) = (t % tx, t / tx);
            for jj in j.saturating_sub(wide)..(j + wide + 1).min(ty) {
                v[jj * tx + i.saturating_sub(wide)..jj * tx + (i + wide + 1).min(tx)].fill(true);
            }
        }
        v
    }

    /// One search from the tree to the nearest goal: first in a window around both, then in wider ones, along a corridor
    /// when it gets too large. Also tells that the whole board was searched with only fixed things in the way.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn seek(
        &self,
        sc: &mut Scratch,
        view: &View,
        srcs: &[(usize, usize, usize)],
        goal: &FxSet<u32>,
        rects: &[([f64; 4], u64)],
        job: &Job,
        lim: &Limits,
        wt: Weights,
    ) -> (Option<Vec<(usize, usize)>>, bool) {
        if goal.is_empty() || srcs.is_empty() {
            return (None, false);
        }
        let (pf, strict) = (job.pf, job.strict);
        // search window: the bounding box of sources and goals plus a margin, widened when the search fails
        let ncell = self.nx * self.ny;
        let (mut i0, mut j0, mut i1, mut j1) = (usize::MAX, usize::MAX, 0usize, 0usize);
        for c in srcs.iter().map(|s| s.0).chain(goal.iter().map(|&k| k as usize % ncell)) {
            let (i, j) = (c % self.nx, c / self.nx);
            i0 = i0.min(i);
            j0 = j0.min(j);
            i1 = i1.max(i);
            j1 = j1.max(j);
        }
        let span = (i1 - i0).max(j1 - j0) as f64 * self.g;
        let m0 = WINDOW_MARGIN.max(0.25 * span);
        let mults: &[f64] = if self.inp.window_widen { &[1.0, 4.0, 1e9] } else { &[1.0] };
        let whole = [0, 0, self.nx - 1, self.ny - 1];
        let mut path = None;
        for &mult in mults {
            let m = ((m0 * mult / self.g).ceil()).min(1e7) as usize;
            let win = [i0.saturating_sub(m), j0.saturating_sub(m), (i1 + m).min(self.nx - 1), (j1 + m).min(self.ny - 1)];
            sc.searches += 1;
            let ca = self.inp.corridor_after;
            let first = if ca == 0 { self.inp.expand_limit } else { self.inp.expand_limit.min(ca) };
            path = self.astar(sc, view, srcs, goal, rects, pf, strict, win, first, &[], lim, wt);
            if sc.limit_hit && ca > 0 {
                // too many states: find the way on coarse tiles first, then search only along it
                sc.corridors += 1;
                let way = self.coarse(view, srcs, goal, rects, pf, strict);
                for wide in [4, 12] {
                    if let (None, Some(way)) = (&path, &way) {
                        let corr = self.corridor(way, wide);
                        path = self.astar(sc, view, srcs, goal, rects, pf, strict, whole, self.inp.expand_limit, &corr, lim, wt);
                    }
                }
                if path.is_none() && !strict && self.inp.expand_limit > first {
                    path = self.astar(sc, view, srcs, goal, rects, pf, strict, whole, self.inp.expand_limit, &[], lim, wt);
                }
                sc.limit_hits += path.is_none() as usize;
                // all of this looked at the whole board: a wider window would only repeat it
                break;
            }
            sc.limit_hits += sc.limit_hit as usize;
            // widen only when the window itself was exhausted, not when the search ran into its limit
            if path.is_some() || sc.limit_hit || win == whole {
                return (path.clone(), path.is_none() && !sc.limit_hit && !strict && win == whole);
            }
            sc.widened += 1;
        }
        (path, false)
    }

    /// A grid path becomes copper of net n: layer runs with vias between them, straightened, ends on the pad centres.
    /// Returns the cells of the new tracks, with their direction
    pub(crate) fn lay_path(
        &self,
        n: usize,
        view: &View,
        path: &[(usize, usize)],
        w: f64,
        straighten: bool,
        rt: &mut Route,
    ) -> Vec<(usize, usize, usize)> {
        let mut new = Vec::new();
        // split into layer runs; vias at changes
        let mut runs: Vec<(usize, Vec<usize>)> = Vec::new();
        for &(c, l) in path {
            match runs.last_mut() {
                Some((rl, v)) if *rl == l => v.push(c),
                _ => {
                    if let Some((_, v)) = runs.last() {
                        let (x, y) = self.xy(*v.last().unwrap());
                        rt.vias.push([x, y]);
                    }
                    runs.push((l, vec![c]));
                }
            }
        }
        let nruns = runs.len();
        for (ri_, (l, run)) in runs.into_iter().enumerate() {
            if run.len() < 2 {
                continue;
            }
            let pts = self.corners(&run);
            let pts = if self.inp.pulltight && straighten { self.pull_tight(view, l, &pts) } else { pts };
            let mut mm: Vec<[f64; 2]> = pts.iter().map(|p| [self.x0 + p.0 as f64 * self.g, self.y0 + p.1 as f64 * self.g]).collect();
            self.snap_run(n, l, &mut mm, ri_ == 0, ri_ + 1 == nruns);
            Self::drop_micro_jogs(&mut mm, 3.0 * self.g, 2.0 * self.g);
            for w2 in mm.windows(2) {
                let (a, b) = (w2[0], w2[1]);
                rt.segs.push(Seg { l, w, a, b });
                // nearest of the 8 directions (the snapped end piece may be a few degrees off)
                let d = (((b[1] - a[1]).atan2(b[0] - a[0]) / std::f64::consts::FRAC_PI_4).round() as i64).rem_euclid(8) as usize;
                let len = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
                let k = (len / self.g).round().max(1.0) as usize;
                for t in 0..=k {
                    let f = t as f64 / k as f64;
                    if let Some(c) = self.cell(a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])) {
                        new.push((c, l, d % 4));
                    }
                }
            }
        }
        new
    }

    /// Route net n against `routes` (its own entry there is ignored). Also returns which terminals are closed in by
    /// fixed things and cannot be reached in any order.
    pub(crate) fn route_net(&self, sc: &mut Scratch, n: usize, routes: &[Route], pf: f32, strict: bool) -> (Route, Vec<bool>) {
        let wn = self.inp.nets[n].width;
        let terms = self.terms[n].clone();
        let mut rt = Route::default();
        if terms.len() < 2 {
            return (rt, vec![false; terms.len()]);
        }
        let ncell = self.nx * self.ny;
        // this net's view of the shared rasters
        let widths = self.widths(n);
        let mut tp = std::mem::take(&mut sc.tp);
        let mut vp = std::mem::take(&mut sc.vp);
        let mut bp = std::mem::take(&mut sc.bp);
        if self.inp.broadside.is_some() {
            self.patch_b(n, &mut bp);
        }
        let mates = self.mate_cells(n, routes);
        while tp.len() < widths.len() {
            tp.push(Patch::default());
        }
        let tks: Vec<usize> = widths.iter().map(|&w| self.find_tkey(self.tkey_of(n, w))).collect();
        for (k, &ki) in tks.iter().enumerate() {
            self.patch_t(ki, n, &mut tp[k]);
        }
        let vi = if self.inp.via.is_some() && self.nl > 1 {
            let vi = self.find_vkey(self.vkey_of(n));
            self.patch_v(vi, n, &mut vp);
            Some(vi)
        } else {
            None
        };
        let no_guide: FxSet<u32> = FxSet::default();
        let mut dead = match &self.dead[n] {
            Some(d) => d.clone(),
            None => {
                let views: Vec<(f64, View)> = widths
                    .iter()
                    .enumerate()
                    .map(|(k, &w)| {
                        (
                            w,
                            View {
                                pg: self.pg,
                                t: &self.tkeys[tks[k]],
                                tp: &tp[k],
                                v: vi.map(|v| (&self.vkeys[v], &vp)),
                                guide: &no_guide,
                                mates: &no_guide,
                                b: None,
                                ncell,
                            },
                        )
                    })
                    .collect();
                self.closed_in(&mut sc.marks, n, &views)
            }
        };
        let job = Job { n, terms: &terms, pf, strict };
        // the connections that rules ask for come first; a pad they cannot reach stays open, with all that hangs on it
        let joined = if self.rules_of[n].iter().any(|&r| !self.inp.rules[r].pads.is_empty()) {
            let guide = self.guide_cells(n, wn, routes);
            let views = |w: f64| {
                let k = widths.iter().position(|x| (x - w).abs() < 1e-9).unwrap();
                View {
                    pg: self.pg,
                    t: &self.tkeys[tks[k]],
                    tp: &tp[k],
                    v: vi.map(|v| (&self.vkeys[v], &vp)),
                    guide: &guide,
                    mates: &mates,
                    b: self
                        .inp
                        .broadside
                        .as_ref()
                        .map(|_| (&self.broad, &bp, (w / 2.0 / self.g).round() as i32, (w / 2.0 / self.g / SQ2).round() as i32)),
                    ncell,
                }
            };
            self.route_rules(sc, &job, &views, &mut dead, &mut rt)
        } else {
            Joined { comp: (0..terms.len()).collect(), copper: vec![Vec::new(); terms.len()], failed: Vec::new() }
        };
        let shut_out = |t: usize| joined.failed.iter().any(|&f| joined.comp[f] == joined.comp[t]);
        let alive: Vec<usize> = (0..terms.len()).filter(|&t| !dead[t] && !shut_out(t)).collect();
        let pick =
            |v: &[usize]| v.iter().copied().max_by(|&a, &b| self.term_weight(&terms[a]).partial_cmp(&self.term_weight(&terms[b])).unwrap());
        // the root is one of the widest terminals: a pad that needs full width must find full-width copper to join, and
        // a root narrowed by its neighbours (a fine-pitch pin) would shut all of them out
        let wide: Vec<usize> =
            alive.iter().copied().filter(|&t| terms[t].width > alive.iter().map(|&u| terms[u].width).fold(0.0, f64::max) - 1e-9).collect();
        let root = pick(&wide).unwrap_or_else(|| pick(&(0..terms.len()).collect::<Vec<_>>()).unwrap());
        let main = joined.members(root);
        rt.unrouted = (0..terms.len()).filter(|t| !main.contains(t) && (dead[*t] || shut_out(*t))).collect();
        // every cell of the root terminal's copper is a source
        let mut sources: Vec<(usize, usize, usize)> = main.iter().flat_map(|&t| self.term_cells(&terms[t], wn)).collect();
        // power copper only: the sources the power pads may connect to
        let mut power_sources = sources.clone();
        let add_copper =
            |all: &mut Vec<(usize, usize, usize)>, power: &mut Vec<(usize, usize, usize)>, cu: &[(usize, usize, usize, f64)]| {
                all.extend(cu.iter().map(|c| (c.0, c.1, c.2)));
                power.extend(cu.iter().filter(|c| c.3 > wn - 1e-9).map(|c| (c.0, c.1, c.2)));
            };
        add_copper(&mut sources, &mut power_sources, &joined.copper[joined.comp[root]]);
        let mut lim = self.net_limits(n);
        let mut left: Vec<usize> = alive.iter().copied().filter(|t| !main.contains(t)).collect();
        loop {
            if left.is_empty() {
                break;
            }
            // power pads first, then the signal taps (narrower), each group to its own sources
            let wmax = left.iter().map(|&t| terms[t].width).fold(0.0f64, f64::max);
            let group: Vec<usize> = left.iter().copied().filter(|&t| (terms[t].width - wmax).abs() < 1e-9).collect();
            let is_power = (wmax - wn).abs() < 1e-9;
            let w = wmax;
            let wk = widths.iter().position(|x| (x - w).abs() < 1e-9).unwrap();
            let mut goal: FxSet<u32> = FxSet::default();
            let mut owner: FxMap<u32, usize> = FxMap::default();
            let mut rects = Vec::new();
            for &t in &group {
                for (c, l, _) in self.term_cells(&terms[t], w) {
                    let k = (l * ncell + c) as u32;
                    goal.insert(k);
                    owner.entry(k).or_insert(t);
                }
                rects.extend(self.term_rects(&terms[t]));
                for &(c, l, _, cw) in &joined.copper[joined.comp[t]] {
                    if cw > w - 1e-9 {
                        let k = (l * ncell + c) as u32;
                        goal.insert(k);
                        owner.entry(k).or_insert(t);
                        let (x, y) = self.xy(c);
                        rects.push(([x, y, x, y], 1u64 << l));
                    }
                }
            }
            let guide = self.guide_cells(n, w, routes);
            let view = View {
                pg: self.pg,
                t: &self.tkeys[tks[wk]],
                tp: &tp[wk],
                v: vi.map(|v| (&self.vkeys[v], &vp)),
                guide: &guide,
                mates: &mates,
                b: self
                    .inp
                    .broadside
                    .as_ref()
                    .map(|_| (&self.broad, &bp, (w / 2.0 / self.g).round() as i32, (w / 2.0 / self.g / SQ2).round() as i32)),
                ncell,
            };
            let srcs = if is_power { &power_sources } else { &sources };
            // other nets' copper as walls: a goal or the tree already walled in is found by a short flood, not by
            // searching the whole board
            if strict {
                let src: FxSet<u32> = srcs.iter().map(|s| (s.1 * ncell + s.0) as u32).collect();
                let mut shut: Vec<usize> = group
                    .iter()
                    .copied()
                    .filter(|&t| {
                        let cs: Vec<u32> = self.term_cells(&terms[t], w).iter().map(|&(c, l, _)| (l * ncell + c) as u32).collect();
                        self.pocket(&mut sc.marks, &view, &cs, true, |k| src.contains(&k) || (goal.contains(&k) && owner[&k] != t))
                    })
                    .collect();
                if shut.is_empty() && src.len() < 20_000 {
                    let cs: Vec<u32> = src.iter().copied().collect();
                    if self.pocket(&mut sc.marks, &view, &cs, true, |k| goal.contains(&k)) {
                        shut = group.clone();
                    }
                }
                if !shut.is_empty() {
                    rt.unrouted.extend(shut.iter().copied());
                    left.retain(|p| !shut.contains(p));
                    continue;
                }
            }
            let (path, hopeless) = self.connect(sc, &view, &job, srcs, &goal, &rects, &lim);
            if hopeless {
                // only fixed things are in the way: for good
                group.iter().for_each(|&t| dead[t] = true);
            }
            let path = match path {
                Some(p) => p,
                None => {
                    rt.unrouted.extend(group.iter().copied());
                    left.retain(|p| !group.contains(p));
                    continue;
                }
            };
            let (gc, gl) = *path.last().unwrap();
            let reached = owner[&((gl * ncell + gc) as u32)];
            // the new copper becomes part of the tree
            let (s0, v0) = (rt.segs.len(), rt.vias.len());
            for c in self.lay_path(n, &view, &path, w, true, &mut rt) {
                sources.push(c);
                if is_power {
                    power_sources.push(c);
                }
            }
            lim.len -= rt.segs[s0..].iter().map(seg_len).sum::<f64>();
            lim.vias = lim.vias.saturating_sub(rt.vias.len() - v0);
            // and with the terminal everything that the rules joined to it
            for u in joined.members(reached) {
                for c in self.term_cells(&terms[u], wn) {
                    sources.push(c);
                    if is_power {
                        power_sources.push(c);
                    }
                }
                left.retain(|&p| p != u);
            }
            add_copper(&mut sources, &mut power_sources, &joined.copper[joined.comp[reached]]);
        }
        sc.tp = tp;
        sc.vp = vp;
        sc.bp = bp;
        (rt, dead)
    }
}
