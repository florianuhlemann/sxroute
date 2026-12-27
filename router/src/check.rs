//! Exact checks on finished copper: clearances, holes, connectivity, and what stands in the way.

use crate::board::*;
use crate::geom::*;
use crate::input::*;
use crate::raster::*;
use crate::util::*;

impl Router {
    /// Runs of two nets on top of each other on facing layers: (net, net, longest connected run in mm, segment pairs of
    /// it as in conflicts()). Fixed copper takes part with its net, or -1; `only`: runs with this net.
    #[allow(clippy::type_complexity)]
    pub(crate) fn broad_runs(&self, routes: &[Route], only: Option<usize>) -> Vec<(i64, i64, f64, Vec<(usize, usize, usize, usize)>)> {
        let Some(bs) = &self.inp.broadside else { return Vec::new() };
        let facing = |a: usize, b: usize| bs.layers.iter().any(|p| (p[0] == a && p[1] == b) || (p[0] == b && p[1] == a));
        let fixed = usize::MAX - 1;
        // (net, seg index or `fixed`, layer, width, a, b)
        let mut it: Vec<(i64, usize, usize, f64, [f64; 2], [f64; 2])> = Vec::new();
        for (n, r) in routes.iter().enumerate() {
            it.extend(r.segs.iter().enumerate().map(|(i, g)| (n as i64, i, g.l, g.w, g.a, g.b)));
        }
        it.extend(self.inp.fixed.segments.iter().map(|f| (f.net, fixed, f.layer, f.width, f.a, f.b)));
        it.retain(|x| bs.layers.iter().any(|p| p.contains(&x.2)));
        let [x0, y0, x1, y1] = self.inp.outline;
        let mut bk = Buckets::new([x0 - 1.0, y0 - 1.0, x1 + 1.0, y1 + 1.0], 1.0);
        for (k, x) in it.iter().enumerate() {
            bk.insert(seg_bb(x.4, x.5, x.3 / 2.0), k as u32);
        }
        // overlap pieces per net pair
        type Piece = (usize, f64, f64, (usize, usize, usize, usize)); // item, from, to, conflict entry
        let mut per: std::collections::BTreeMap<(i64, i64), Vec<Piece>> = std::collections::BTreeMap::new();
        let mut cand = Vec::new();
        for (k, s) in it.iter().enumerate() {
            if only.is_some_and(|o| s.0 != o as i64) {
                continue;
            }
            bk.query(seg_bb(s.4, s.5, s.3 / 2.0), &mut cand);
            for &q in &cand {
                let t = &it[q as usize];
                if t.0 == s.0 || !facing(s.2, t.2) || (s.1 == fixed && t.1 == fixed) || (only.is_none() && q as usize <= k) {
                    continue;
                }
                let (ls, lt) = (norm(sub(s.5, s.4)), norm(sub(t.5, t.4)));
                if ls < 1e-6 || lt < 1e-6 {
                    continue;
                }
                // the part of s within reach of t, whatever their directions (a zigzag on top of t is a run too); the
                // distance to t is convex along s, so that part is one interval
                let u = unit(sub(s.5, s.4));
                let need = (s.3 + t.3) / 2.0 - 1e-6;
                let d = |x: f64| {
                    let p = add(s.4, mul(u, x));
                    dist_pt_seg(p[0], p[1], t.4[0], t.4[1], t.5[0], t.5[1])
                };
                let (mut x0, mut x1) = (0.0, ls);
                for _ in 0..40 {
                    let (p, q) = (x0 + (x1 - x0) / 3.0, x1 - (x1 - x0) / 3.0);
                    if d(p) <= d(q) {
                        x1 = q
                    } else {
                        x0 = p
                    }
                }
                let m = 0.5 * (x0 + x1);
                if d(m) > need {
                    continue;
                }
                let edge = |out: f64| {
                    if d(out) <= need {
                        return out;
                    }
                    let (mut i, mut o) = (m, out);
                    for _ in 0..30 {
                        let c = 0.5 * (i + o);
                        if d(c) <= need {
                            i = c
                        } else {
                            o = c
                        }
                    }
                    i
                };
                let (lo, hi) = (edge(0.0), edge(ls));
                if hi - lo < 1e-3 {
                    continue;
                }
                let (a, b) = if s.0 <= t.0 { (s, t) } else { (t, s) };
                let cf = if a.1 == fixed {
                    (b.0 as usize, b.1, b.0 as usize, fixed)
                } else if b.1 == fixed {
                    (a.0 as usize, a.1, a.0 as usize, fixed)
                } else {
                    (a.0 as usize, a.1, b.0 as usize, b.1)
                };
                per.entry((a.0, b.0)).or_default().push((k, lo, hi, cf));
            }
        }
        // pieces that meet (around a common bend) are one run
        per.into_iter()
            .map(|((a, b), mut raw)| {
                // overlapping stretches of one segment (on top of two neighbouring pieces) count once
                raw.sort_by(|x, y| (x.0, x.1).partial_cmp(&(y.0, y.1)).unwrap());
                let mut ps: Vec<([f64; 2], [f64; 2], f64, Vec<(usize, usize, usize, usize)>)> = Vec::new();
                let mut last: (usize, f64) = (usize::MAX, 0.0);
                for (k, lo, hi, cf) in raw {
                    let x = &it[k];
                    let at = |t: f64| add(x.4, mul(unit(sub(x.5, x.4)), t));
                    if last.0 == k && lo <= last.1 + 1e-6 {
                        let p = ps.last_mut().unwrap();
                        if hi > last.1 {
                            p.1 = at(hi);
                            last.1 = hi;
                        }
                        p.3.push(cf);
                    } else {
                        ps.push((at(lo), at(hi), x.3 * 2.0, vec![cf]));
                        last = (k, hi);
                    }
                }
                let mut par = Groups::new(ps.len());
                for i in 0..ps.len() {
                    for j in 0..i {
                        let (p, q) = (&ps[i], &ps[j]);
                        if seg_seg(p.0, p.1, q.0, q.1) < p.2.max(q.2) {
                            par.join(i, j);
                        }
                    }
                }
                let mut len = vec![0.0; ps.len()];
                for i in 0..ps.len() {
                    len[par.find(i)] += norm(sub(ps[i].1, ps[i].0));
                }
                let top = (0..ps.len()).max_by(|&x, &y| len[x].partial_cmp(&len[y]).unwrap()).unwrap();
                let cf = (0..ps.len()).filter(|&i| par.find(i) == top).flat_map(|i| ps[i].3.clone()).collect();
                (a, b, len[top], cf)
            })
            .collect()
    }

    /// crossings between members of a bundle: seen from above, and on the same layer
    pub(crate) fn bundle_crossings(&self, b: &[usize], routes: &[Route]) -> (usize, usize) {
        let x = self.crossing_segs(b, routes);
        (x.len(), x.iter().filter(|c| routes[c.0].segs[c.1].l == routes[c.2].segs[c.3].l).count())
    }

    pub(crate) fn crossing_segs(&self, b: &[usize], routes: &[Route]) -> Vec<(usize, usize, usize, usize)> {
        let side = |a: [f64; 2], b: [f64; 2], p: [f64; 2]| (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
        let mut out = Vec::new();
        for (k, &m) in b.iter().enumerate() {
            for &n in &b[..k] {
                for (i, s) in routes[m].segs.iter().enumerate() {
                    for (j, t) in routes[n].segs.iter().enumerate() {
                        if side(s.a, s.b, t.a) * side(s.a, s.b, t.b) < 0.0 && side(t.a, t.b, s.a) * side(t.a, t.b, s.b) < 0.0 {
                            out.push((m, i, n, j));
                        }
                    }
                }
            }
        }
        out
    }

    /// exact check of one new track piece of net n against everything that is not routed copper: board edge,
    /// foreign pads, foreign fixed copper, foreign kept zones, rule areas. `pref`: preferred clearance.
    pub(crate) fn seg_bad(&self, n: usize, s: &Seg, pref: bool, tol: f64) -> bool {
        let cl = |m: i64| if pref { self.pclr(n, m) } else { self.clr(n, m) };
        let [ox0, oy0, ox1, oy1] = self.inp.outline;
        let edge = |p: [f64; 2]| (p[0] - ox0).min(ox1 - p[0]).min(p[1] - oy0).min(oy1 - p[1]);
        let ec = self.inp.edge_clearance + s.w / 2.0;
        if edge(s.a) < ec - tol || edge(s.b) < ec - tol {
            return true;
        }
        let mut cand = Vec::new();
        let qb = seg_bb(s.a, s.b, s.w / 2.0 + self.reach);
        self.pad_bk.query(qb, &mut cand);
        for &pi in &cand {
            let p = &self.inp.pads[pi as usize];
            if p.net == n as i64 || !p.on(s.l) {
                continue;
            }
            let need = cl(p.net) + s.w / 2.0;
            if p.seg_dist(s.a, s.b) < need - tol {
                return true;
            }
            if self.hole_reach(pi as usize).is_some_and(|r| dist_pt_seg(p.x, p.y, s.a[0], s.a[1], s.b[0], s.b[1]) < r + s.w / 2.0 - tol) {
                return true;
            }
        }
        self.fseg_bk.query(qb, &mut cand);
        for &fi in &cand {
            let f = &self.inp.fixed.segments[fi as usize];
            if f.net == n as i64 || f.layer != s.l {
                continue;
            }
            if seg_seg(s.a, s.b, f.a, f.b) - s.w / 2.0 - f.width / 2.0 < cl(f.net) - tol {
                return true;
            }
        }
        self.fvia_bk.query(qb, &mut cand);
        for &vi in &cand {
            let v = &self.inp.fixed.vias[vi as usize];
            if v.net == n as i64 || self.fvia_mask(vi as usize) & (1u64 << s.l) == 0 {
                continue;
            }
            let d = dist_pt_seg(v.x, v.y, s.a[0], s.a[1], s.b[0], s.b[1]) - s.w / 2.0;
            if d < cl(v.net) + v.dia / 2.0 - tol || d < self.inp.hole_copper + v.drill / 2.0 - tol {
                return true;
            }
        }
        for p in &self.polys {
            if !p.on(s.l) {
                continue;
            }
            if p.zone {
                if p.net != n as i64 && p.seg_closer(s.a, s.b, cl(p.net) + s.w / 2.0 - tol) {
                    return true;
                }
            } else if p.tracks && p.seg_closer(s.a, s.b, s.w / 2.0 - tol) {
                return true;
            }
        }
        false
    }

    /// the same for a new via of net n
    pub(crate) fn via_bad(&self, n: usize, v: [f64; 2], pref: bool, tol: f64) -> bool {
        self.via_bad_sz(n, v, self.vdia(n), self.vdrill(n), pref, tol)
    }

    pub(crate) fn via_bad_sz(&self, n: usize, v: [f64; 2], vd: f64, vdr: f64, pref: bool, tol: f64) -> bool {
        let cl = |m: i64| if pref { self.pclr(n, m) } else { self.clr(n, m) };
        let [ox0, oy0, ox1, oy1] = self.inp.outline;
        if (v[0] - ox0).min(ox1 - v[0]).min(v[1] - oy0).min(oy1 - v[1]) < self.inp.edge_clearance + vd / 2.0 - tol {
            return true;
        }
        let mut cand = Vec::new();
        let qb = [v[0] - vd - self.reach, v[1] - vd - self.reach, v[0] + vd + self.reach, v[1] + vd + self.reach];
        self.pad_bk.query(qb, &mut cand);
        for &pi in &cand {
            let p = &self.inp.pads[pi as usize];
            if p.net != n as i64 && p.dist(v[0], v[1]) - vd / 2.0 < cl(p.net) - tol {
                return true;
            }
            if p.net != n as i64 && self.hole_reach(pi as usize).is_some_and(|r| norm(sub(v, [p.x, p.y])) < r + vd / 2.0 - tol) {
                return true;
            }
            if p.drill > 0.0 && norm(sub(v, [p.x, p.y])) < self.inp.hole_clearance + vdr / 2.0 + p.drill / 2.0 - tol {
                return true;
            }
        }
        self.fseg_bk.query(qb, &mut cand);
        for &fi in &cand {
            let f = &self.inp.fixed.segments[fi as usize];
            if f.net == n as i64 {
                continue;
            }
            let d = dist_pt_seg(v[0], v[1], f.a[0], f.a[1], f.b[0], f.b[1]) - f.width / 2.0;
            if d < cl(f.net) + vd / 2.0 - tol || d < self.inp.hole_copper + vdr / 2.0 - tol {
                return true;
            }
        }
        self.fvia_bk.query(qb, &mut cand);
        for &wi in &cand {
            let w = &self.inp.fixed.vias[wi as usize];
            let d = norm(sub(v, [w.x, w.y]));
            if d < self.inp.hole_clearance + vdr / 2.0 + w.drill / 2.0 - tol {
                return true;
            }
            if w.net != n as i64 && d < cl(w.net) + vd / 2.0 + w.dia / 2.0 - tol {
                return true;
            }
        }
        for p in &self.polys {
            if p.layers == 0 {
                continue;
            }
            if p.zone {
                if p.net != n as i64 && p.pt_closer(v, cl(p.net) + vd / 2.0 - tol) {
                    return true;
                }
            } else if p.vias && p.pt_closer(v, vd / 2.0 - tol) {
                return true;
            }
        }
        false
    }

    pub(crate) fn conflicts(&self, routes: &[Route]) -> Vec<(usize, usize, usize, usize)> {
        self.conflicts_with(routes, None)
    }

    /// the same for one net against all others (`only`), when nothing else has moved
    pub(crate) fn conflicts_with(&self, routes: &[Route], only: Option<usize>) -> Vec<(usize, usize, usize, usize)> {
        // (net a, seg a, net b, seg b) pairs closer than allowed; seg index usize::MAX = via;
        // copper against something fixed (pad, fixed copper, kept zone, rule area, edge) is (net, seg, net, usize::MAX - 1)
        let mut out = Vec::new();
        for (a, rt) in routes.iter().enumerate().filter(|(a, _)| only.map_or(true, |o| o == *a)) {
            for (i, s) in rt.segs.iter().enumerate() {
                if self.seg_bad(a, s, false, 1e-4) {
                    out.push((a, i, a, usize::MAX - 1));
                }
            }
            for v in &rt.vias {
                if self.via_bad(a, *v, false, 1e-4) {
                    out.push((a, usize::MAX, a, usize::MAX - 1));
                }
            }
        }
        // routed copper against routed copper of other nets, through a bucket grid
        let [x0, y0, x1, y1] = self.inp.outline;
        let mut bk = Buckets::new([x0 - 1.0, y0 - 1.0, x1 + 1.0, y1 + 1.0], 1.0);
        let mut items: Vec<(usize, usize, bool)> = Vec::new(); // (net, index, is via)
        for (a, rt) in routes.iter().enumerate() {
            for (i, s) in rt.segs.iter().enumerate() {
                bk.insert(seg_bb(s.a, s.b, s.w / 2.0), items.len() as u32);
                items.push((a, i, false));
            }
            let r = self.vdia(a) / 2.0;
            for (i, v) in rt.vias.iter().enumerate() {
                bk.insert([v[0] - r, v[1] - r, v[0] + r, v[1] + r], items.len() as u32);
                items.push((a, i, true));
            }
        }
        let mut cand = Vec::new();
        for (ia, &(a, i, va)) in items.iter().enumerate().filter(|(_, it)| only.map_or(true, |o| o == it.0)) {
            let qb = if va {
                let v = routes[a].vias[i];
                [v[0] - self.reach, v[1] - self.reach, v[0] + self.reach, v[1] + self.reach]
            } else {
                let s = &routes[a].segs[i];
                seg_bb(s.a, s.b, s.w / 2.0 + self.reach)
            };
            bk.query(qb, &mut cand);
            for &ib in &cand {
                let (b, j, vb) = items[ib as usize];
                if (only.is_none() && ib as usize <= ia) || b == a {
                    continue;
                }
                let bad = match (va, vb) {
                    (false, false) => {
                        let (s, t) = (&routes[a].segs[i], &routes[b].segs[j]);
                        s.l == t.l && seg_seg(s.a, s.b, t.a, t.b) - s.w / 2.0 - t.w / 2.0 < self.clr(a, b as i64) - 1e-4
                    }
                    (false, true) => {
                        let (s, v) = (&routes[a].segs[i], routes[b].vias[j]);
                        dist_pt_seg(v[0], v[1], s.a[0], s.a[1], s.b[0], s.b[1]) - s.w / 2.0 < self.via_cu(b, a) - 1e-4
                    }
                    (true, false) => {
                        let (v, t) = (routes[a].vias[i], &routes[b].segs[j]);
                        dist_pt_seg(v[0], v[1], t.a[0], t.a[1], t.b[0], t.b[1]) - t.w / 2.0 < self.via_cu(a, b) - 1e-4
                    }
                    (true, true) => norm(sub(routes[a].vias[i], routes[b].vias[j])) < self.via_via(a, b) - 1e-4,
                };
                if bad {
                    let (ka, kb) = (if va { usize::MAX } else { i }, if vb { usize::MAX } else { j });
                    out.push(if a < b { (a, ka, b, kb) } else { (b, kb, a, ka) });
                }
            }
        }
        if let Some(b) = &self.inp.broadside {
            for (_, _, run, cf) in self.broad_runs(routes, None) {
                if run > b.max_run {
                    out.extend(cf);
                }
            }
        }
        out
    }

    /// exact legality of new copper of net n against everything else (pads, keep-outs, edge, other nets).
    /// `pref`: use the preferred clearance (pull-tight keeps generous air) instead of the minimum.
    pub(crate) fn copper_ok(&self, n: usize, segs: &[Seg], vias: &[[f64; 2]], routes: &[Route], pref: bool) -> bool {
        let cl = |m: i64| if pref { self.pclr(n, m) } else { self.clr(n, m) };
        for s in segs {
            if self.seg_bad(n, s, pref, 1e-6) {
                return false;
            }
            let (sx0, sy0, sx1, sy1) = (s.a[0].min(s.b[0]), s.a[1].min(s.b[1]), s.a[0].max(s.b[0]), s.a[1].max(s.b[1]));
            for (m, rt) in routes.iter().enumerate() {
                if m == n {
                    continue;
                }
                let need = cl(m as i64);
                for t in &rt.segs {
                    if t.l != s.l {
                        continue;
                    }
                    let r = need + s.w / 2.0 + t.w / 2.0;
                    if t.a[0].min(t.b[0]) > sx1 + r
                        || t.a[0].max(t.b[0]) < sx0 - r
                        || t.a[1].min(t.b[1]) > sy1 + r
                        || t.a[1].max(t.b[1]) < sy0 - r
                    {
                        continue;
                    }
                    if seg_seg(s.a, s.b, t.a, t.b) - s.w / 2.0 - t.w / 2.0 < need - 1e-6 {
                        return false;
                    }
                }
                for v in &rt.vias {
                    if dist_pt_seg(v[0], v[1], s.a[0], s.a[1], s.b[0], s.b[1]) - s.w / 2.0 - self.vdia(m) / 2.0 < need - 1e-6
                        || dist_pt_seg(v[0], v[1], s.a[0], s.a[1], s.b[0], s.b[1]) - s.w / 2.0 < self.via_cu(m, n) - 1e-6
                    {
                        return false;
                    }
                }
            }
        }
        let vd = self.vdia(n);
        for v in vias {
            if self.via_bad(n, *v, pref, 1e-6) {
                return false;
            }
            for (m, rt) in routes.iter().enumerate() {
                if m == n {
                    continue;
                }
                let need = cl(m as i64);
                for t in &rt.segs {
                    if dist_pt_seg(v[0], v[1], t.a[0], t.a[1], t.b[0], t.b[1]) - t.w / 2.0 - vd / 2.0 < need - 1e-6
                        || dist_pt_seg(v[0], v[1], t.a[0], t.a[1], t.b[0], t.b[1]) - t.w / 2.0 < self.via_cu(n, m) - 1e-6
                    {
                        return false;
                    }
                }
                for w in &rt.vias {
                    if norm(sub(*v, *w)) - vd / 2.0 - self.vdia(m) / 2.0 < need - 1e-6
                        || norm(sub(*v, *w)) < self.inp.hole_clearance + self.vdrill(n) / 2.0 + self.vdrill(m) / 2.0 - 1e-6
                    {
                        return false;
                    }
                }
            }
        }
        true
    }

    /// own copper of net n that is not routed: fixed segments and vias, kept zones; does p (on layer l) touch it?
    pub(crate) fn on_own_fixed(&self, n: usize, l: usize, p: [f64; 2], slack: f64) -> bool {
        self.fsegs_of[n].iter().any(|&k| {
            let f = &self.inp.fixed.segments[k];
            f.layer == l && dist_pt_seg(p[0], p[1], f.a[0], f.a[1], f.b[0], f.b[1]) <= f.width / 2.0 + slack
        }) || self.fvias_of[n].iter().any(|&k| {
            let v = &self.inp.fixed.vias[k];
            self.fvia_mask(k) & (1u64 << l) != 0 && norm(sub(p, [v.x, v.y])) <= v.dia / 2.0 + slack
        }) || self.zones_of[n].iter().any(|&z| self.polys[z].on(l) && self.polys[z].inside(p))
    }

    /// a point of net n's copper on layer l that must not move: a via, or inside one of the net's pads
    pub(crate) fn fixed_point(&self, n: usize, rt: &Route, l: usize, p: [f64; 2]) -> bool {
        rt.vias.iter().any(|v| same(*v, p))
            || self.all_pads[n].iter().any(|&pi| {
                let pd = &self.inp.pads[pi];
                pd.on(l) && pd.dist(p[0], p[1]) <= 1e-6
            })
            || self.on_own_fixed(n, l, p, 0.0)
    }

    /// true when something of net n that touched one of the segments `old` (a branch that ends in the middle of it, a
    /// via, a pad centre, fixed copper) would touch none of the segments `new` that replace them
    pub(crate) fn taps_lost(&self, n: usize, rt: &Route, old: &[usize], new: &[Seg]) -> bool {
        let on = |s: &Seg, p: [f64; 2]| dist_pt_seg(p[0], p[1], s.a[0], s.a[1], s.b[0], s.b[1]) <= s.w / 2.0 + 1e-6;
        let lost = |l: usize, p: [f64; 2]| {
            old.iter().any(|&k| rt.segs[k].l == l && on(&rt.segs[k], p)) && !new.iter().any(|s| s.l == l && on(s, p))
        };
        old.iter().map(|&k| rt.segs[k].l).any(|l| {
            rt.segs.iter().enumerate().any(|(k, t)| !old.contains(&k) && t.l == l && (lost(l, t.a) || lost(l, t.b)))
                || rt.vias.iter().any(|&v| lost(l, v))
                || self.all_pads[n].iter().any(|&p| self.inp.pads[p].on(l) && lost(l, [self.inp.pads[p].x, self.inp.pads[p].y]))
                || self.fsegs_of[n].iter().any(|&k| {
                    let f = &self.inp.fixed.segments[k];
                    f.layer == l && (lost(l, f.a) || lost(l, f.b))
                })
                || self.fvias_of[n]
                    .iter()
                    .any(|&k| self.fvia_mask(k) & (1u64 << l) != 0 && lost(l, [self.inp.fixed.vias[k].x, self.inp.fixed.vias[k].y]))
        })
    }

    /// terminals of net n that the finished copper does not join to the largest piece, and that are not reported open
    pub(crate) fn split_terms(&self, n: usize, rt: &Route) -> Vec<usize> {
        let (nt, ns) = (self.terms[n].len(), rt.segs.len());
        let mut par = Groups::new(nt + ns + rt.vias.len());
        let rv = self.vdia(n) / 2.0;
        for (i, s) in rt.segs.iter().enumerate() {
            for (j, t) in rt.segs.iter().enumerate().skip(i + 1) {
                if s.l == t.l && seg_seg(s.a, s.b, t.a, t.b) <= (s.w + t.w) / 2.0 {
                    par.join(nt + i, nt + j);
                }
            }
            for (j, v) in rt.vias.iter().enumerate() {
                if dist_pt_seg(v[0], v[1], s.a[0], s.a[1], s.b[0], s.b[1]) <= rv + s.w / 2.0 {
                    par.join(nt + i, nt + ns + j);
                }
            }
        }
        for (k, tm) in self.terms[n].iter().enumerate() {
            let pt = |l: usize, p: [f64; 2]| {
                tm.pads.iter().any(|&i| self.inp.pads[i].on(l) && self.inp.pads[i].dist(p[0], p[1]) <= 1e-4)
                    || tm.zones.iter().any(|&z| self.polys[z].on(l) && self.polys[z].inside(p))
            };
            for (i, s) in rt.segs.iter().enumerate() {
                if pt(s.l, s.a)
                    || pt(s.l, s.b)
                    || tm.pads.iter().any(|&i| {
                        self.inp.pads[i].on(s.l)
                            && dist_pt_seg(self.inp.pads[i].x, self.inp.pads[i].y, s.a[0], s.a[1], s.b[0], s.b[1]) <= s.w / 2.0
                    })
                    || tm.fsegs.iter().any(|&f| {
                        let f = &self.inp.fixed.segments[f];
                        f.layer == s.l && seg_seg(s.a, s.b, f.a, f.b) <= (s.w + f.width) / 2.0
                    })
                    || tm.fvias.iter().any(|&f| {
                        let v = &self.inp.fixed.vias[f];
                        self.fvia_mask(f) & (1u64 << s.l) != 0
                            && dist_pt_seg(v.x, v.y, s.a[0], s.a[1], s.b[0], s.b[1]) <= (s.w + v.dia) / 2.0
                    })
                {
                    par.join(k, nt + i);
                }
            }
            for (j, v) in rt.vias.iter().enumerate() {
                if (0..self.inp.layers.len()).any(|l| pt(l, *v) || self.on_fixed_of(tm, l, *v, rv)) {
                    par.join(k, nt + ns + j);
                }
            }
        }
        let roots: Vec<usize> = (0..nt).map(|k| par.find(k)).collect();
        let main = (0..nt)
            .filter(|k| !rt.unrouted.contains(k))
            .map(|k| roots[k])
            .max_by_key(|r| (roots.iter().filter(|x| *x == r).count(), std::cmp::Reverse(*r)));
        (0..nt).filter(|k| !rt.unrouted.contains(k) && Some(roots[*k]) != main).collect()
    }

    pub(crate) fn on_fixed_of(&self, tm: &Terminal, l: usize, p: [f64; 2], r: f64) -> bool {
        tm.fsegs.iter().any(|&k| {
            let f = &self.inp.fixed.segments[k];
            f.layer == l && dist_pt_seg(p[0], p[1], f.a[0], f.a[1], f.b[0], f.b[1]) <= f.width / 2.0 + r
        }) || tm.fvias.iter().any(|&k| {
            let v = &self.inp.fixed.vias[k];
            self.fvia_mask(k) & (1u64 << l) != 0 && norm(sub(p, [v.x, v.y])) <= v.dia / 2.0 + r
        })
    }

    /// Safety net at the end: whatever step it was, copper that does not hold together is reported as open
    pub(crate) fn report_split(&mut self, routes: &mut [Route]) {
        for n in 0..routes.len() {
            if !self.inp.nets[n].route || self.terms[n].len() < 2 {
                continue;
            }
            let lost = self.split_terms(n, &routes[n]);
            if !lost.is_empty() {
                eprintln!("warning: net {} is not in one piece, {} pad(s) reported as open", self.inp.nets[n].name, lost.len());
                self.stats.split_found += lost.len();
                routes[n].unrouted.extend(lost);
            }
        }
    }

    /// for every open net: the nets whose copper lies on the way it would take
    pub(crate) fn blockers(&mut self, routes: &[Route]) -> Vec<(String, Vec<String>)> {
        let mut out = Vec::new();
        for f in (0..routes.len()).filter(|&n| !routes[n].unrouted.is_empty()).collect::<Vec<_>>() {
            let mut names: Vec<usize> = Vec::new();
            if self.open_live(f, &routes[f]) > 0 {
                let mut tmp = routes.to_vec();
                tmp[f] = self.route_one(f, routes, 1.0, false);
                for (a, _, b, j) in self.conflicts(&tmp) {
                    if j != usize::MAX - 1 && (a == f || b == f) {
                        names.push(if a == f { b } else { a });
                    }
                }
                names.sort_unstable();
                names.dedup();
            }
            out.push((self.inp.nets[f].name.clone(), names.into_iter().map(|n| self.inp.nets[n].name.clone()).collect()));
        }
        out
    }

    /// the negotiation history summed over squares of 1 mm
    pub(crate) fn congestion(&self) -> Congestion {
        let k = (1.0 / self.g).round().max(1.0) as usize;
        let (cx, cy) = (self.nx.div_ceil(k), self.ny.div_ceil(k));
        let nc = self.nx * self.ny;
        let layers = (0..self.nl)
            .map(|l| {
                let mut v = vec![0.0f32; cx * cy];
                for c in 0..nc {
                    v[(c / self.nx) / k * cx + (c % self.nx) / k] += self.hist[l * nc + c];
                }
                v
            })
            .collect();
        Congestion { size: k as f64 * self.g, x0: self.x0, y0: self.y0, nx: cx, ny: cy, layers }
    }
}
