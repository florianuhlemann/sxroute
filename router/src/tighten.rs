//! Straightening finished copper: pull-tight, snapping to pads, stubs.

use crate::board::*;
use crate::geom::*;
use crate::raster::*;

impl Router {
    /// straight check for pull-tight: hard-free, and (when clean) free of other nets' copper
    pub(crate) fn seg_free(&self, rs: &View, l: usize, a: (f64, f64), b: (f64, f64), near_ok: bool) -> bool {
        let len = ((b.0 - a.0).powi(2) + (b.1 - a.1).powi(2)).sqrt();
        let k = (len / (self.g * 0.5)).ceil().max(1.0) as usize;
        for t in 0..=k {
            let f = t as f64 / k as f64;
            match self.cell(a.0 + f * (b.0 - a.0), a.1 + f * (b.1 - a.1)) {
                Some(c) => {
                    let k = rs.cell(l, c);
                    if k[HARD] > 0 || k[SOFT] > 0 || ((k[NEAR] > 0 || k[SNEAR] > 0) && !near_ok) {
                        return false;
                    }
                }
                None => return false,
            }
        }
        true
    }

    pub(crate) fn octi(a: (i64, i64), b: (i64, i64)) -> bool {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        dx == 0 || dy == 0 || dx.abs() == dy.abs()
    }

    pub(crate) fn dir_of(a: (i64, i64), b: (i64, i64)) -> usize {
        let (dx, dy) = ((b.0 - a.0).signum() as i32, (b.1 - a.1).signum() as i32);
        DIRS.iter().position(|&d| d == (dx, dy)).unwrap_or(0)
    }

    /// corner points of a single-layer grid path
    pub(crate) fn corners(&self, run: &[usize]) -> Vec<(i64, i64)> {
        let ij = |c: usize| ((c % self.nx) as i64, (c / self.nx) as i64);
        let mut pts = vec![ij(run[0])];
        for k in 1..run.len() {
            let p = ij(run[k]);
            if pts.len() >= 2 {
                let a = pts[pts.len() - 2];
                let b = pts[pts.len() - 1];
                if Self::dir_of(a, b) == Self::dir_of(b, p) {
                    let last = pts.len() - 1;
                    pts[last] = p;
                    continue;
                }
            }
            if *pts.last().unwrap() != p {
                pts.push(p);
            }
        }
        pts
    }

    /// broadside: would a track of the net in this view run on top of a foreign one at this cell?
    pub(crate) fn on_top(&self, rs: &View, l: usize, c: usize, dir: usize) -> bool {
        match (&self.inp.broadside, &rs.b) {
            (Some(b), Some(_)) => b.layers.iter().any(|p| {
                let lp = if p[0] == l {
                    p[1]
                } else if p[1] == l {
                    p[0]
                } else {
                    return false;
                };
                lp < self.nl && rs.broad_at(lp, c % self.nx, c / self.nx, dir)
            }),
            _ => false,
        }
    }

    /// pull-tight: replace runs of corners by one octilinear segment or two (one knee) where the copper stays free
    pub(crate) fn pull_tight(&self, rs: &View, l: usize, pts: &[(i64, i64)]) -> Vec<(i64, i64)> {
        if pts.len() <= 2 {
            return pts.to_vec();
        }
        let mm = |p: (i64, i64)| (self.x0 + p.0 as f64 * self.g, self.y0 + p.1 as f64 * self.g);
        // does the original path from corner i to corner j pass through the near zone anywhere?
        let near_seg = |a: (i64, i64), b: (i64, i64)| -> bool {
            let (pa, pb) = (mm(a), mm(b));
            let len = ((pb.0 - pa.0).powi(2) + (pb.1 - pa.1).powi(2)).sqrt();
            let k = (len / (self.g * 0.5)).ceil().max(1.0) as usize;
            (0..=k).any(|t| {
                let f = t as f64 / k as f64;
                self.cell(pa.0 + f * (pb.0 - pa.0), pa.1 + f * (pb.1 - pa.1)).is_some_and(|c| rs.near(l, c))
            })
        };
        let near_used = |i: usize, j: usize| (i..j).any(|k| near_seg(pts[k], pts[k + 1]));
        // on a layer with a preferred direction a short cut must not cost more than the path it replaces
        // (nor leave the band next to a pair partner or bundle neighbour for a merely shorter way)
        let dirl = self.has_dir(l) || !rs.guide.is_empty() || rs.b.is_some();
        let bc = self.inp.broadside.as_ref().map_or(0.0, |b| b.cost);
        let nc = self.nx * self.ny;
        let wl = |a: (i64, i64), b: (i64, i64)| {
            let (pa, pb) = (mm(a), mm(b));
            let len = self.wlen(l, [pa.0, pa.1], [pb.0, pb.1]);
            if rs.guide.is_empty() && rs.b.is_none() {
                return len;
            }
            let dir = Self::dir4([pa.0, pa.1], [pb.0, pb.1]);
            let k = (a.0 - b.0).abs().max((a.1 - b.1).abs()).max(1);
            let (mut hit, mut top) = (0, 0);
            for t in 0..=k {
                let (i, j) = ((a.0 * (k - t) + b.0 * t + k / 2) / k, (a.1 * (k - t) + b.1 * t + k / 2) / k);
                let c = j as usize * self.nx + i as usize;
                hit += rs.guide.contains(&((l * nc + c) as u32)) as usize;
                top += self.on_top(rs, l, c, dir) as usize;
            }
            let share = |x: usize| x as f64 / (k + 1) as f64;
            len * (1.0 - share(hit) * (1.0 - 1.0 / (1.0 + self.inp.pair_weight)) + share(top) * bc)
        };
        let worse = |i: usize, j: usize, cand: &[(i64, i64)]| -> bool {
            dirl && cand.windows(2).map(|w| wl(w[0], w[1])).sum::<f64>() > (i..j).map(|k| wl(pts[k], pts[k + 1])).sum::<f64>() + 1e-9
        };
        let mut out = vec![pts[0]];
        let mut i = 0;
        while i < pts.len() - 1 {
            let mut took = false;
            for j in ((i + 2)..pts.len()).rev() {
                let (a, b) = (pts[i], pts[j]);
                let prev_dir = if out.len() >= 2 { Some(Self::dir_of(out[out.len() - 2], out[out.len() - 1])) } else { None };
                let ok_turn = |from: Option<usize>, to: usize| from.map_or(true, |f| turn(f, to) <= 2);
                if Self::octi(a, b) {
                    let d = Self::dir_of(a, b);
                    if ok_turn(prev_dir, d) && !worse(i, j, &[a, b]) && self.seg_free(rs, l, mm(a), mm(b), near_used(i, j)) {
                        out.push(b);
                        i = j;
                        took = true;
                        break;
                    }
                } else {
                    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                    let m = dx.abs().min(dy.abs());
                    let diag = (dx.signum() * m, dy.signum() * m);
                    for knee in [(a.0 + diag.0, a.1 + diag.1), (b.0 - diag.0, b.1 - diag.1)] {
                        let (d1, d2) = (Self::dir_of(a, knee), Self::dir_of(knee, b));
                        if ok_turn(prev_dir, d1)
                            && turn(d1, d2) <= 1
                            && !worse(i, j, &[a, knee, b])
                            && self.seg_free(rs, l, mm(a), mm(knee), near_used(i, j))
                            && self.seg_free(rs, l, mm(knee), mm(b), near_used(i, j))
                        {
                            out.push(knee);
                            out.push(b);
                            i = j;
                            took = true;
                            break;
                        }
                    }
                    if took {
                        break;
                    }
                }
            }
            if !took {
                i += 1;
                out.push(pts[i]);
            }
        }
        out
    }

    /// exact pad-centre ends. The grid path starts/ends at the grid cell nearest the pad centre (at most 0.035 mm
    /// off). Here the end points move onto the exact centres and the corners next to them move to where the
    /// pieces' own (octilinear) lines meet, so every piece keeps its direction.
    pub(crate) fn snap_run(&self, n: usize, l: usize, pts: &mut [[f64; 2]], snap_start: bool, snap_end: bool) {
        let m = pts.len();
        if m < 2 {
            return;
        }
        let centre = |p: [f64; 2]| -> Option<[f64; 2]> {
            self.net_pads[n]
                .iter()
                .map(|&i| &self.inp.pads[i])
                .filter(|q| q.on(l) && ((q.x - p[0]).abs() <= self.g && (q.y - p[1]).abs() <= self.g))
                .map(|q| [q.x, q.y])
                .next()
        };
        let cs = if snap_start { centre(pts[0]) } else { None };
        let ce = if snap_end { centre(pts[m - 1]) } else { None };
        let dir = |a: [f64; 2], b: [f64; 2]| [b[0] - a[0], b[1] - a[1]];
        let lim = 2.0 * self.g;
        let close = |a: [f64; 2], b: [f64; 2]| ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt() <= lim;
        if m == 2 {
            // one straight piece: both ends on the centres (pads on one axis stay exact; otherwise a few hundredths off)
            if let Some(c) = cs {
                pts[0] = c;
            }
            if let Some(c) = ce {
                pts[1] = c;
            }
            return;
        }
        let u0 = dir(pts[0], pts[1]);
        let ul = dir(pts[m - 2], pts[m - 1]);
        if m == 3 {
            let s = cs.unwrap_or(pts[0]);
            let e = ce.unwrap_or(pts[2]);
            if let Some(x) = intersect(s, u0, e, ul) {
                if close(x, pts[1]) {
                    pts[0] = s;
                    pts[1] = x;
                    pts[2] = e;
                    return;
                }
            }
            pts[0] = s;
            pts[2] = e;
            return;
        }
        if let Some(c) = cs {
            let u1 = dir(pts[1], pts[2]);
            if let Some(x) = intersect(c, u0, pts[2], u1) {
                if close(x, pts[1]) {
                    pts[1] = x;
                }
            }
            pts[0] = c;
        }
        if let Some(c) = ce {
            let u2 = dir(pts[m - 3], pts[m - 2]);
            if let Some(x) = intersect(c, ul, pts[m - 3], u2) {
                if close(x, pts[m - 2]) {
                    pts[m - 2] = x;
                }
            }
            pts[m - 1] = c;
        }
    }

    /// a piece shorter than `short` between two longer ones is removed: its neighbours are extended to where
    /// their lines meet (if that point is within `lim` of the piece); interior pieces only, ends stay on pad centres
    pub(crate) fn drop_micro_jogs(pts: &mut Vec<[f64; 2]>, short: f64, lim: f64) {
        let mut k = 1;
        while pts.len() >= 4 && k + 2 < pts.len() {
            let len = ((pts[k + 1][0] - pts[k][0]).powi(2) + (pts[k + 1][1] - pts[k][1]).powi(2)).sqrt();
            if len < short {
                let (p, q) = (pts[k - 1], pts[k + 2]);
                let u = [pts[k][0] - p[0], pts[k][1] - p[1]];
                let v = [q[0] - pts[k + 1][0], q[1] - pts[k + 1][1]];
                if let Some(x) = intersect(p, u, q, v) {
                    let d1 = ((x[0] - pts[k][0]).powi(2) + (x[1] - pts[k][1]).powi(2)).sqrt();
                    let d2 = ((x[0] - pts[k + 1][0]).powi(2) + (x[1] - pts[k + 1][1]).powi(2)).sqrt();
                    // the new corner must lie ahead on both lines (no reversal) and near the old piece
                    let ahead = dot(sub(x, p), u) > 0.0 && {
                        let w = [q[0] - x[0], q[1] - x[1]];
                        w[0] * v[0] + w[1] * v[1] > 0.0
                    };
                    let turn_ok = {
                        let c = (u[0] * v[0] + u[1] * v[1]) / ((u[0].hypot(u[1])) * (v[0].hypot(v[1])) + 1e-12);
                        c > -1e-6 // at most 90 degrees between the joined pieces
                    };
                    if ahead && turn_ok && d1.max(d2) <= lim {
                        pts[k] = x;
                        pts.remove(k + 1);
                        continue;
                    }
                }
            }
            k += 1;
        }
    }

    /// remove dangling copper: a segment with an end that touches nothing of its net
    pub(crate) fn remove_stubs(&self, routes: &mut [Route], only: Option<usize>) -> usize {
        let mut removed = 0;
        for n in 0..routes.len() {
            if only.is_some_and(|o| o != n) {
                continue;
            }
            let mut keep: Vec<Seg> = Vec::new(); // loose at one end, but the net needs them
            loop {
                let rt = &routes[n];
                let conn = |i: usize, e: [f64; 2], l: usize| -> bool {
                    self.on_own_fixed(n, l, e, 1e-4)
                        || self.all_pads[n].iter().any(|&pi| {
                            let p = &self.inp.pads[pi];
                            p.on(l) && p.dist(e[0], e[1]) <= 1e-4
                        })
                        || rt.vias.iter().any(|v| norm(sub(*v, e)) <= self.vdia(n) / 2.0)
                        || rt
                            .segs
                            .iter()
                            .enumerate()
                            .any(|(k, t)| k != i && t.l == l && dist_pt_seg(e[0], e[1], t.a[0], t.a[1], t.b[0], t.b[1]) <= t.w / 2.0)
                };
                let bad = rt.segs.iter().enumerate().position(|(i, s)| {
                    !keep.iter().any(|k| k.l == s.l && k.a == s.a && k.b == s.b)
                        && (seg_len(s) < 1e-6 || !conn(i, s.a, s.l) || !conn(i, s.b, s.l))
                });
                match bad {
                    Some(i) => {
                        let mut new = rt.clone();
                        let s = new.segs.remove(i);
                        if self.split_terms(n, &new).len() > self.split_terms(n, rt).len() {
                            keep.push(s);
                            continue;
                        }
                        routes[n] = new;
                        removed += 1;
                    }
                    None => break,
                }
            }
        }
        removed
    }

    /// Bits no longer than the copper is wide, where a branch meets its trunk: the search saves the price of a right angle
    /// with a tiny 45-degree step whose two ends both lie in the trunk's copper. The branch goes straight to the
    /// trunk's centre line instead. A bit that nothing needs (both ends joined by other copper) goes as well.
    pub(crate) fn clean_taps(&self, routes: &mut [Route], only: Option<usize>) -> usize {
        let mut cleaned = 0;
        for n in (0..routes.len()).filter(|&n| only.map_or(true, |o| o == n)) {
            let mut i = 0;
            while i < routes[n].segs.len() {
                match self.clean_tap(n, &routes[n], i, routes) {
                    Some(new) => {
                        routes[n] = new;
                        cleaned += 1;
                        i = 0;
                    }
                    None => i += 1,
                }
            }
        }
        cleaned
    }

    /// net n without its short piece i, None when it has to stay
    fn clean_tap(&self, n: usize, rt: &Route, i: usize, routes: &[Route]) -> Option<Route> {
        let s = &rt.segs[i];
        if seg_len(s) > s.w.min(4.0 * self.g) {
            return None;
        }
        // centre lines (routed or fixed) on this layer, except piece i and `but`
        let lines = |but: usize| -> Vec<([f64; 2], [f64; 2], f64)> {
            let own = rt.segs.iter().enumerate().filter(move |(k, t)| *k != i && *k != but && t.l == s.l).map(|(_, t)| (t.a, t.b, t.w));
            let fixed = self.fsegs_of[n].iter().map(|&k| &self.inp.fixed.segments[k]).filter(|f| f.layer == s.l);
            own.chain(fixed.map(|f| (f.a, f.b, f.width))).collect()
        };
        let far = |p: [f64; 2], t: &([f64; 2], [f64; 2], f64)| dist_pt_seg(p[0], p[1], t.0[0], t.0[1], t.1[0], t.1[1]);
        let holds = |new: &Route| {
            let mut new = new.clone();
            new.unrouted.clone_from(&rt.unrouted);
            (self.split_terms(n, &new).len() <= self.split_terms(n, rt).len()).then_some(new)
        };
        for (on, off) in [(s.a, s.b), (s.b, s.a)] {
            let at = Self::ends_at(rt, s.l, off, i);
            if at.len() != 1 || self.fixed_point(n, rt, s.l, off) || self.fixed_point(n, rt, s.l, on) {
                continue;
            }
            let b = &rt.segs[at[0]];
            let start = if same(b.a, off) { b.b } else { b.a };
            for t in lines(at[0]) {
                if far(on, &t) > t.2 / 2.0 || far(off, &t) > t.2 / 2.0 {
                    continue;
                }
                let Some(x) = intersect(start, sub(off, start), t.0, sub(t.1, t.0)) else { continue };
                if far(x, &t) > 1e-6 || norm(sub(x, off)) > 4.0 * self.g || dot(sub(x, start), sub(off, start)) <= 1e-9 {
                    continue;
                }
                let nb = Seg { l: b.l, w: b.w, a: start, b: x };
                if self.taps_lost(n, rt, &[i, at[0]], std::slice::from_ref(&nb))
                    || !self.copper_ok(n, std::slice::from_ref(&nb), &[], routes, false)
                {
                    continue;
                }
                let mut new = rt.clone();
                new.segs[at[0]] = nb;
                new.segs.remove(i);
                if let Some(new) = holds(&new) {
                    return Some(new);
                }
            }
        }
        // every other track that ends here still ends on something without this piece
        let held = |p: [f64; 2]| {
            Self::ends_at(rt, s.l, p, i).into_iter().all(|k| self.fixed_point(n, rt, s.l, p) || lines(k).iter().any(|t| far(p, t) < 1e-4))
        };
        if !held(s.a) || !held(s.b) {
            return None;
        }
        let mut new = rt.clone();
        new.segs.remove(i);
        holds(&new)
    }

    /// Pull-tight on the finished, legal copper: a corner b between a-b and b-c goes when a->c
    /// (straight, or with one 45-degree knee) is legal with the preferred clearance and shorter. Pair members keep
    /// their coupled run.
    pub(crate) fn pull_tight_final(&self, routes: &mut [Route], only: Option<usize>) -> f64 {
        let mut gain = 0.0;
        for n in 0..routes.len() {
            // the tracks of a `chain` must not come together before its pads
            let chained = self.rules_of[n].iter().any(|&r| self.inp.rules[r].chain);
            if chained || self.partner[n].is_some() || self.bundle_of[n].is_some() || only.is_some_and(|o| o != n) {
                continue;
            }
            let mut passes = 0;
            'again: loop {
                passes += 1;
                if passes > 400 {
                    break;
                }
                let rt = routes[n].clone();
                for i in 0..rt.segs.len() {
                    for end in 0..2 {
                        let s1 = &rt.segs[i];
                        let (a, b) = if end == 0 { (s1.a, s1.b) } else { (s1.b, s1.a) };
                        if self.fixed_point(n, &rt, s1.l, b) {
                            continue;
                        }
                        let at_b = Self::ends_at(&rt, s1.l, b, i);
                        if at_b.len() != 1 {
                            continue;
                        }
                        let k = at_b[0];
                        let s2 = &rt.segs[k];
                        if (s2.w - s1.w).abs() > 1e-9
                            || rt.segs.iter().enumerate().any(|(q, t)| {
                                q != i && q != k && t.l == s1.l && dist_pt_seg(b[0], b[1], t.a[0], t.a[1], t.b[0], t.b[1]) < 1e-6
                            })
                        {
                            continue;
                        }
                        let c = if same(s2.a, b) { s2.b } else { s2.a };
                        let old = self.wlen(s1.l, a, b) + self.wlen(s1.l, b, c);
                        let mut cands: Vec<Vec<[f64; 2]>> = Vec::new();
                        if octi_f(a, c) {
                            cands.push(vec![a, c]);
                        } else {
                            let (dx, dy) = (c[0] - a[0], c[1] - a[1]);
                            let m = dx.abs().min(dy.abs());
                            let dg = [dx.signum() * m, dy.signum() * m];
                            for kn in [add(a, dg), sub(c, dg)] {
                                if !same(kn, b) {
                                    cands.push(vec![a, kn, c]);
                                }
                            }
                        }
                        for pts in cands {
                            let len: f64 = pts.windows(2).map(|w| self.wlen(s1.l, w[0], w[1])).sum();
                            if (len > old - 1e-6 && pts.len() > 2) || (self.has_dir(s1.l) && len > old + 1e-9) {
                                continue;
                            }
                            // corners at a and c: no acute angle against the copper that stays there
                            let ok_end = |p: [f64; 2], d_new: [f64; 2], skip: [usize; 2]| {
                                let others: Vec<&Seg> = rt
                                    .segs
                                    .iter()
                                    .enumerate()
                                    .filter(|(q, t)| !skip.contains(q) && t.l == s1.l && (same(t.a, p) || same(t.b, p)))
                                    .map(|(_, t)| t)
                                    .collect();
                                let lim = if others.len() == 1 { 1e-6 } else { 0.7072 };
                                others.iter().all(|t| {
                                    let d_o = unit(if same(t.a, p) { sub(t.b, t.a) } else { sub(t.a, t.b) });
                                    dot(d_o, d_new) <= lim
                                })
                            };
                            let np = pts.len();
                            if !self.fixed_point(n, &rt, s1.l, a) && !ok_end(a, unit(sub(pts[1], pts[0])), [i, k]) {
                                continue;
                            }
                            if !self.fixed_point(n, &rt, s1.l, c) && !ok_end(c, unit(sub(pts[np - 2], pts[np - 1])), [i, k]) {
                                continue;
                            }
                            if np == 3 && dot(unit(sub(pts[1], pts[0])), unit(sub(pts[2], pts[1]))) < 0.7 {
                                continue;
                            }
                            let segs: Vec<Seg> = pts.windows(2).map(|w| Seg { l: s1.l, w: s1.w, a: w[0], b: w[1] }).collect();
                            if self.taps_lost(n, &rt, &[i, k], &segs) {
                                continue;
                            }
                            if !self.copper_ok(n, &segs, &[], routes, true) {
                                continue;
                            }
                            if let Some(b) = &self.inp.broadside {
                                let mut t = routes.to_vec();
                                t[n].segs.extend(segs.iter().cloned());
                                if self.broad_runs(&t, Some(n)).iter().any(|r| r.2 > b.max_run) {
                                    continue;
                                }
                            }
                            let mut new = rt.clone();
                            let (hi, lo) = (i.max(k), i.min(k));
                            new.segs.remove(hi);
                            new.segs.remove(lo);
                            new.segs.extend(segs);
                            // the net must hold together as before (tracks of one net may cross without a common end)
                            if self.split_terms(n, &new).len() > self.split_terms(n, &rt).len() {
                                continue;
                            }
                            routes[n] = new;
                            gain += old - len;
                            continue 'again;
                        }
                    }
                }
                break;
            }
        }
        gain
    }

    pub(crate) fn tidy(&self, routes: &mut [Route], n: usize) {
        self.remove_stubs(routes, Some(n));
        if self.inp.pulltight {
            self.pull_tight_final(routes, Some(n));
            self.remove_stubs(routes, Some(n));
        }
        self.clean_taps(routes, Some(n));
    }
}
