//! The last pass: each net alone on a more direct way.

use crate::board::*;
use crate::geom::*;
use crate::input::*;

impl Router {
    /// what a route costs, in mm: length by layer, vias, and the length closer to foreign copper than preferred
    pub(crate) fn route_cost(&self, n: usize, rt: &Route, routes: &[Route]) -> f64 {
        let via = self.inp.via.as_ref().map_or(0.0, |v| v.cost);
        let mut c = via * rt.vias.len() as f64 + 1000.0 * rt.unrouted.len() as f64;
        for s in &rt.segs {
            c += self.wlen(s.l, s.a, s.b) * self.layer_cost(s.l);
            let k = (seg_len(s) / 0.5).ceil().max(1.0) as usize;
            for i in 0..k {
                let at = |f: f64| add(s.a, mul(sub(s.b, s.a), f));
                let pc = Seg { l: s.l, w: s.w, a: at(i as f64 / k as f64), b: at((i + 1) as f64 / k as f64) };
                let len = seg_len(&pc);
                if !self.copper_ok(n, &[pc], &[], routes, true) {
                    c += self.inp.near_cost * len;
                }
            }
        }
        c
    }

    /// length between the pads of a `direct` rule on tracks only (fixed ones included), None without such a way
    pub(crate) fn direct_len(&self, d: &DirectSpec, routes: &[Route]) -> Option<f64> {
        let n = self.inp.pads[d.a].net as usize;
        let mut rt = Route { segs: routes[n].segs.clone(), ..Route::default() };
        rt.segs.extend(self.inp.fixed.segments.iter().filter(|f| f.net == n as i64).map(|f| Seg {
            l: f.layer,
            w: f.width,
            a: f.a,
            b: f.b,
        }));
        self.path_len(&rt, [d.a, d.b]).map(|x| x.0)
    }

    /// every `direct` rule that held before still holds
    pub(crate) fn direct_kept(&self, old: &[Route], new: &[Route]) -> bool {
        self.inp.direct.iter().all(|d| match (self.direct_len(d, old), self.direct_len(d, new)) {
            (Some(a), Some(b)) => b <= a.max(d.max) + 1e-6,
            (Some(_), None) => false,
            _ => true,
        })
    }

    /// The last pass (see `refine`). Pairs and bundles keep their coupled run.
    pub(crate) fn refine(&mut self, routes: &mut Vec<Route>) {
        // the negotiation's memory of contested cells would keep nets out of ways that are free now
        let hist = std::mem::take(&mut self.hist);
        self.hist = vec![0.0; hist.len()];
        let nn = routes.len();
        // which state of the board (and which own cost) each net was last tried against without success: trying it
        // again could only give the same answer
        let mut state = 0usize;
        let mut tried: Vec<Option<(usize, u64)>> = vec![None; nn];
        for pass in 1..=6 {
            let mut changed = 0;
            let mut cost: Vec<f64> = (0..nn).map(|n| self.route_cost(n, &routes[n], routes)).collect();
            // most expensive nets against their straight distance first
            let mut order: Vec<(f64, usize)> = (0..nn)
                .filter(|&n| self.inp.nets[n].route && self.terms[n].len() > 1 && self.free_net(n) && !routes[n].segs.is_empty())
                .map(|n| {
                    let ps: Vec<[f64; 2]> = (0..self.terms[n].len()).map(|t| self.term_pos(n, t)).collect();
                    let mut d = vec![f64::MAX; ps.len()];
                    let mut left: Vec<usize> = (1..ps.len()).collect();
                    let (mut u, mut mst) = (0usize, 0.0);
                    while !left.is_empty() {
                        for &k in &left {
                            d[k] = d[k].min(octile(ps[u], ps[k]));
                        }
                        let i = (0..left.len()).min_by(|&i, &j| d[left[i]].partial_cmp(&d[left[j]]).unwrap()).unwrap();
                        u = left.swap_remove(i);
                        mst += d[u];
                    }
                    (cost[n] - mst, n)
                })
                .collect();
            order.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap().then(a.1.cmp(&b.1)));
            let mut at = 0;
            while at < order.len() && !self.halted() {
                // several nets at the same time, each alone against the same board. Their results are taken in order; after
                // the first change the rest is thrown away and tried again, so the outcome is that of one net after another
                let width = if self.inp.refine_rip { 1 } else { self.threads };
                let mut group: Vec<(usize, usize)> = Vec::new();
                while at < order.len() && group.len() < width {
                    let n = order[at].1;
                    if tried[n] != Some((state, cost[n].to_bits())) && cost[n] - self.least_cost(n) >= MIN_GAIN {
                        group.push((at, n));
                    }
                    at += 1;
                }
                let ns: Vec<usize> = group.iter().map(|g| g.1).collect();
                for ((pos, n), r) in group.into_iter().zip(self.route_batch(&ns, routes, 1.0, true)) {
                    if self.try_direct(routes, &mut cost, n, r) {
                        state += 1;
                        changed += 1;
                        if !self.inp.refine_rip {
                            at = pos + 1;
                            break;
                        }
                    } else {
                        tried[n] = Some((state, cost[n].to_bits()));
                    }
                    if self.inp.refine_rip && self.refine_with_foes(routes, &mut cost, n) {
                        state += 1;
                        changed += 1;
                    }
                }
            }
            if self.inp.progress {
                eprintln!(
                    "[{:7.1} s] last pass {pass}: {changed} change(s), {:.1} mm saved so far",
                    self.elapsed(),
                    self.stats.refine_gain
                );
            }
            if changed == 0 || self.halted() {
                break;
            }
        }
        self.hist = hist;
    }

    /// a net the last pass may move (pairs and bundles keep their coupled run)
    pub(crate) fn free_net(&self, n: usize) -> bool {
        self.partner[n].is_none() && self.bundle_of[n].is_none()
    }

    /// no route of the net can cost less than this: the octilinear distance when it only joins two single pads, else 0
    pub(crate) fn least_cost(&self, n: usize) -> f64 {
        let ts = &self.terms[n];
        if ts.len() != 2 || ts.iter().any(|t| t.pads.len() != 1 || !t.fsegs.is_empty() || !t.fvias.is_empty() || !t.zones.is_empty()) {
            return 0.0;
        }
        // the ends may lie up to a grid step beside the pad centres
        (octile(self.term_pos(n, 0), self.term_pos(n, 1)) - 4.0 * self.g).max(0.0)
    }

    /// first step of the last pass: take the new route `r` of net n when it is legal and cheaper
    pub(crate) fn try_direct(&mut self, routes: &mut Vec<Route>, cost: &mut [f64], n: usize, r: Route) -> bool {
        let mut cur = routes.clone();
        cur[n] = r;
        self.tidy(&mut cur, n);
        let c = self.route_cost(n, &cur[n], &cur);
        if c >= cost[n] - MIN_GAIN
            || cur[n].unrouted.len() > routes[n].unrouted.len()
            || !self.split_terms(n, &cur[n]).is_empty()
            || !self.conflicts(&cur).is_empty()
            || !self.direct_kept(routes, &cur)
        {
            return false;
        }
        if self.inp.verbose {
            eprintln!("refine {}: {:.1} -> {:.1}", self.inp.nets[n].name, cost[n], c);
        }
        self.stats.refined += 1;
        self.stats.refine_gain += cost[n] - c;
        cost[n] = c;
        *routes = cur;
        true
    }

    /// second step (`refine_rip`): net n first, then the nets on its direct way
    pub(crate) fn refine_with_foes(&mut self, routes: &mut Vec<Route>, cost: &mut [f64], n: usize) -> bool {
        let wish = self.route_one(n, routes, 1.0, false);
        if !wish.unrouted.is_empty() || self.route_cost(n, &wish, &vec![Route::default(); routes.len()]) > cost[n] - 1.0 {
            return false;
        }
        let mut tmp = routes.clone();
        tmp[n] = wish;
        let mut foes: Vec<usize> = self
            .conflicts(&tmp)
            .into_iter()
            .filter(|c| c.3 != usize::MAX - 1)
            .filter_map(|(a, _, b, _)| {
                if a == n {
                    Some(b)
                } else if b == n {
                    Some(a)
                } else {
                    None
                }
            })
            .collect();
        foes.sort_unstable();
        foes.dedup();
        if foes.is_empty() || foes.len() > RIPUP_K || foes.iter().any(|&f| !self.free_net(f)) {
            return false;
        }
        let mut cur = routes.clone();
        cur[n] = Route::default();
        for &f in &foes {
            cur[f] = Route::default();
        }
        let all: Vec<usize> = std::iter::once(n).chain(foes.iter().copied()).collect();
        for &m in &all {
            cur[m] = self.route_one(m, &cur, 1.0, true);
        }
        for &m in &all {
            self.tidy(&mut cur, m);
        }
        let before: f64 = all.iter().map(|&m| self.route_cost(m, &routes[m], routes)).sum();
        let after: f64 = all.iter().map(|&m| self.route_cost(m, &cur[m], &cur)).sum();
        if after < before - MIN_GAIN
            && all.iter().all(|&m| cur[m].unrouted.len() <= routes[m].unrouted.len() && self.split_terms(m, &cur[m]).is_empty())
            && self.conflicts(&cur).is_empty()
            && self.direct_kept(routes, &cur)
        {
            if self.inp.verbose {
                eprintln!(
                    "refine {} with {:?}: {before:.1} -> {after:.1}",
                    self.inp.nets[n].name,
                    foes.iter().map(|&f| &self.inp.nets[f].name).collect::<Vec<_>>()
                );
            }
            self.stats.refined += all.len();
            self.stats.refine_gain += before - after;
            *routes = cur;
            for &m in &all {
                cost[m] = self.route_cost(m, &routes[m], routes);
            }
            return true;
        }
        false
    }
}
