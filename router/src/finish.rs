//! After routing: stitching vias, wider supply tracks, and what stands around pads that nothing can reach.

use crate::board::*;
use crate::geom::*;
use crate::input::*;
use crate::raster::*;
use crate::util::*;

/// widened tracks are cut into pieces of at most this length (mm), each as wide as its own surroundings allow
const WIDEN_PIECE: f64 = 1.0;
/// steps of the width (mm)
const WIDEN_STEP: f64 = 0.05;
/// at most this many obstacles are named per closed-in pad
const WALLS: usize = 6;

impl Wall {
    /// a track or via is one thing at one place; zones, areas and the edge are met at many points and named once
    fn is_piece(&self) -> bool {
        self.kind.ends_with("track") || self.kind.ends_with("via")
    }
}

impl Router {
    /// `stitch`: one via per entry, on the first spot where it is legal against everything, the routed copper included
    pub(crate) fn stitch(&mut self, routes: &[Route]) {
        for (k, s) in std::mem::take(&mut self.inp.stitch).into_iter().enumerate() {
            let n = s.net;
            let smd: Vec<usize> = self.all_pads[n].iter().copied().filter(|&i| !self.inp.pads[i].layers.is_empty()).collect();
            let sizes: Vec<[f64; 2]> = std::iter::once([self.vdia(n), self.vdrill(n)]).chain(s.vias.iter().copied()).collect();
            let fits = |v: [f64; 2], [vd, vdr]: [f64; 2]| {
                let far = |s: &Seg| dist_pt_seg(v[0], v[1], s.a[0], s.a[1], s.b[0], s.b[1]) - s.w / 2.0;
                smd.iter().all(|&q| self.inp.pads[q].dist(v[0], v[1]) >= vd / 2.0 + 0.05)
                    && !self.via_bad_sz(n, v, vd, vdr, false, 1e-6)
                    && routes.iter().enumerate().all(|(m, r)| {
                        let need = (self.clr(n, m as i64) + vd / 2.0).max(self.inp.hole_copper + vdr / 2.0);
                        (m == n || r.segs.iter().all(|s| far(s) >= need - 1e-6))
                            && r.vias.iter().all(|u| {
                                let d = norm(sub(*u, v));
                                d >= self.inp.hole_clearance + (vdr + self.vdrill(m)) / 2.0 - 1e-6
                                    && (m == n
                                        || (d >= self.clr(n, m as i64) + (vd + self.vdia(m)) / 2.0 - 1e-6
                                            && d >= self.inp.hole_copper + (vdr.max(self.vdrill(m)) + vd.max(self.vdia(m))) / 2.0 - 1e-6))
                            })
                    })
            };
            match sizes.iter().flat_map(|&z| s.spots.iter().map(move |&v| (v, z))).find(|&(v, z)| fits(v, z)) {
                Some((v, [vd, vdr])) => {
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
                    self.stats.stitch_vias += 1;
                }
                None => self.stitch_failed.push(k),
            }
        }
    }

    /// `widen`: the finished tracks of these nets, piece by piece as wide as the clearances allow
    pub(crate) fn widen(&mut self, routes: &mut [Route]) {
        for spec in self.inp.widen.clone() {
            let n = spec.net;
            let old = std::mem::take(&mut routes[n].segs);
            let mut new: Vec<Seg> = Vec::new();
            for s in old {
                let k = (seg_len(&s) / WIDEN_PIECE).ceil().max(1.0) as usize;
                let first = new.len();
                for i in 0..k {
                    let at = |i: usize| if i == k { s.b } else { add(s.a, mul(sub(s.b, s.a), i as f64 / k as f64)) };
                    let mut p = Seg { a: at(i), b: at(i + 1), ..s.clone() };
                    // the widest step that fits; wider never fits where narrower does not
                    let (mut lo, mut hi) = (0, ((spec.max - s.w) / WIDEN_STEP + 1e-9).max(0.0) as usize);
                    while lo < hi {
                        let mid = (lo + hi).div_ceil(2);
                        p.w = s.w + mid as f64 * WIDEN_STEP;
                        if self.copper_ok(n, std::slice::from_ref(&p), &[], routes, false) {
                            lo = mid;
                        } else {
                            hi = mid - 1;
                        }
                    }
                    p.w = s.w + lo as f64 * WIDEN_STEP;
                    self.stats.widened_tracks += (lo > 0) as usize;
                    match new[first..].last_mut() {
                        Some(q) if q.w == p.w => q.b = p.b,
                        _ => new.push(p),
                    }
                }
            }
            routes[n].segs = new;
        }
    }

    /// For every open pad that only fixed things keep from the rest of its net: these things. The space the pad can reach is
    /// flooded, and what stands at its border is named, the nearest first.
    pub(crate) fn closed_by(&self, routes: &[Route]) -> Vec<ClosedOut> {
        let mut out = Vec::new();
        for (n, rt) in routes.iter().enumerate() {
            let Some(dead) = &self.dead[n] else { continue };
            for &t in rt.unrouted.iter().filter(|&&t| dead[t]) {
                let tm = &self.terms[n][t];
                if let Some(&pad) = tm.targets.first().or(tm.pads.first()) {
                    out.push(ClosedOut { net: self.inp.nets[n].name.clone(), pad, by: self.walls(n, tm, self.term_pos(n, t)) });
                }
            }
        }
        out
    }

    fn walls(&self, n: usize, tm: &Terminal, from: [f64; 2]) -> Vec<Wall> {
        const LIMIT: usize = 20_000;
        let vias = self.nl > 1 && self.inp.via.is_some();
        let mut seen: FxSet<(usize, usize)> = self.term_cells(tm, tm.width).into_iter().map(|c| (c.0, c.1)).collect();
        let mut todo: Vec<(usize, usize)> = seen.iter().copied().collect();
        let mut found: Vec<Wall> = Vec::new();
        while let Some((c, l)) = todo.pop() {
            if seen.len() > LIMIT {
                break;
            }
            let (i, j) = ((c % self.nx) as i64, (c / self.nx) as i64);
            for (di, dj) in DIRS {
                let (ni, nj) = (i + di as i64, j + dj as i64);
                if ni < 0 || nj < 0 || ni >= self.nx as i64 || nj >= self.ny as i64 {
                    continue;
                }
                let c2 = nj as usize * self.nx + ni as usize;
                if !seen.insert((c2, l)) {
                    continue;
                }
                let (x, y) = self.xy(c2);
                let here = self.obstacles(n, l, [x, y], tm.width, from);
                if here.is_empty() {
                    todo.push((c2, l));
                }
                for w in here {
                    match found.iter_mut().find(|q| {
                        (q.kind, &q.net, q.pad) == (w.kind, &w.net, w.pad)
                            && (w.pad.is_some() || !w.is_piece() || same([q.x, q.y], [w.x, w.y]))
                    }) {
                        Some(q) if w.distance < q.distance => *q = w,
                        Some(_) => {}
                        None => found.push(w),
                    }
                }
            }
            let (x, y) = self.xy(c);
            if vias && !self.via_bad(n, [x, y], false, -self.marg - 1e-6) {
                todo.extend((0..self.nl).filter(|&l2| l2 != l && seen.insert((c, l2))).map(|l2| (c, l2)));
            }
        }
        found.sort_by(|a, b| a.distance.partial_cmp(&b.distance).unwrap());
        found.truncate(WALLS);
        found
    }

    /// the fixed things that keep a track of net n (width w) away from the point p on layer l, measured at least as
    /// strictly as in the rasters
    fn obstacles(&self, n: usize, l: usize, p: [f64; 2], w: f64, from: [f64; 2]) -> Vec<Wall> {
        let marg = self.marg + 1e-6;
        let mut out = Vec::new();
        if !self.seg_bad(n, &Seg { l, w, a: p, b: p }, false, -marg) {
            return out;
        }
        let name = |m: i64| (m >= 0).then(|| self.inp.nets[m as usize].name.clone());
        let mut put =
            |kind, m: i64, pad, at: [f64; 2]| out.push(Wall { kind, net: name(m), pad, x: at[0], y: at[1], distance: norm(sub(at, from)) });
        let near = |a: [f64; 2], b: [f64; 2]| {
            let u = sub(b, a);
            add(a, mul(u, (dot(sub(from, a), u) / dot(u, u).max(1e-12)).clamp(0.0, 1.0)))
        };
        let half = w / 2.0 + marg;
        let box_ = seg_bb(p, p, w / 2.0 + self.reach);
        let mut cand = Vec::new();
        self.pad_bk.query(box_, &mut cand);
        for &i in &cand {
            let q = &self.inp.pads[i as usize];
            let hole = self.hole_reach(i as usize).is_some_and(|r| norm(sub(p, [q.x, q.y])) < r + half);
            if q.net != n as i64 && q.on(l) && (hole || q.dist(p[0], p[1]) < self.clr(n, q.net) + half) {
                put("pad", q.net, Some(i as usize), [q.x, q.y]);
            }
        }
        self.fseg_bk.query(box_, &mut cand);
        for &i in &cand {
            let f = &self.inp.fixed.segments[i as usize];
            if f.net != n as i64
                && f.layer == l
                && dist_pt_seg(p[0], p[1], f.a[0], f.a[1], f.b[0], f.b[1]) < self.clr(n, f.net) + f.width / 2.0 + half
            {
                put(if i as usize >= self.gen_seg0 { "fan-out track" } else { "track" }, f.net, None, near(f.a, f.b));
            }
        }
        self.fvia_bk.query(box_, &mut cand);
        for &i in &cand {
            let v = &self.inp.fixed.vias[i as usize];
            let need = (self.clr(n, v.net) + v.dia / 2.0).max(self.inp.hole_copper + v.drill / 2.0) + half;
            if v.net != n as i64 && self.fvia_mask(i as usize) & (1u64 << l) != 0 && norm(sub(p, [v.x, v.y])) < need {
                put(if i as usize >= self.gen_via0 { "fan-out via" } else { "via" }, v.net, None, [v.x, v.y]);
            }
        }
        for q in self.polys.iter().filter(|q| q.on(l) && q.net != n as i64) {
            if q.zone && q.pt_closer(p, self.clr(n, q.net) + half) {
                put("zone", q.net, None, p);
            } else if !q.zone && q.tracks && q.pt_closer(p, half) {
                put("rule area", -1, None, p);
            }
        }
        let [x0, y0, x1, y1] = self.inp.outline;
        if (p[0] - x0).min(x1 - p[0]).min(p[1] - y0).min(y1 - p[1]) < self.inp.edge_clearance + half {
            put("board edge", -1, None, p);
        }
        out
    }
}
