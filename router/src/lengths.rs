//! Length matching of pairs and length rules, pin swapping.

use crate::board::*;
use crate::geom::*;
use crate::input::*;

/// minimum-cost assignment (Hungarian method, O(n^3)): row i goes to column result[i]
pub(crate) fn hungarian(cost: &[Vec<f64>]) -> Vec<usize> {
    let n = cost.len();
    let (mut u, mut v) = (vec![0.0; n + 1], vec![0.0; n + 1]);
    let (mut p, mut way) = (vec![0usize; n + 1], vec![0usize; n + 1]);
    for i in 1..=n {
        p[0] = i;
        let mut j0 = 0;
        let mut minv = vec![f64::MAX; n + 1];
        let mut used = vec![false; n + 1];
        loop {
            used[j0] = true;
            let (i0, mut delta, mut j1) = (p[j0], f64::MAX, 0);
            for j in 1..=n {
                if !used[j] {
                    let c = cost[i0 - 1][j - 1] - u[i0] - v[j];
                    if c < minv[j] {
                        minv[j] = c;
                        way[j] = j0;
                    }
                    if minv[j] < delta {
                        delta = minv[j];
                        j1 = j;
                    }
                }
            }
            for j in 0..=n {
                if used[j] {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
            if p[j0] == 0 {
                break;
            }
        }
        while j0 != 0 {
            let j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        }
    }
    let mut to = vec![0; n];
    for j in 1..=n {
        to[p[j] - 1] = j - 1;
    }
    to
}

/// a stretch of a routed way: segment, which stretch of it (branches cut it), length
type Bit = (usize, usize, f64);

impl Router {
    /// routed length between two pads of a net, along its copper `rt` (vias join the layers); with the segments used
    pub(crate) fn path_len(&self, rt: &Route, ends: [usize; 2]) -> Option<(f64, Vec<usize>)> {
        self.find_path(rt, ends).map(|(l, bits)| (l, bits.into_iter().map(|b| b.0).collect()))
    }

    /// that way in bits
    pub(crate) fn path_bits(&self, rt: &Route, ends: [usize; 2]) -> Option<Vec<Bit>> {
        self.find_path(rt, ends).map(|x| x.1)
    }

    fn find_path(&self, rt: &Route, ends: [usize; 2]) -> Option<(f64, Vec<Bit>)> {
        let key = |p: [f64; 2]| ((p[0] * 1e4).round() as i64, (p[1] * 1e4).round() as i64);
        let mut ids: std::collections::HashMap<(i64, i64), usize> = std::collections::HashMap::new();
        let mut pts: Vec<[f64; 2]> = Vec::new();
        let id = |p: [f64; 2], ids: &mut std::collections::HashMap<(i64, i64), usize>, pts: &mut Vec<[f64; 2]>| -> usize {
            *ids.entry(key(p)).or_insert_with(|| {
                pts.push(p);
                pts.len() - 1
            })
        };
        let mut edges: Vec<(usize, usize, f64, usize)> = Vec::new();
        let all_ends: Vec<([f64; 2], usize)> = rt
            .segs
            .iter()
            .flat_map(|s| [(s.a, s.l), (s.b, s.l)])
            .chain(rt.vias.iter().flat_map(|v| (0..self.nl).map(move |l| (*v, l))))
            .collect();
        for (i, s) in rt.segs.iter().enumerate() {
            // a branch that lands in the middle of this segment splits it there
            let u = sub(s.b, s.a);
            let l2 = dot(u, u).max(1e-12);
            let mut cut: Vec<(f64, [f64; 2])> = vec![(0.0, s.a), (1.0, s.b)];
            for &(e, l) in &all_ends {
                if l == s.l && !same(e, s.a) && !same(e, s.b) && dist_pt_seg(e[0], e[1], s.a[0], s.a[1], s.b[0], s.b[1]) < 1e-4 {
                    cut.push((dot(sub(e, s.a), u) / l2, e));
                }
            }
            cut.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap());
            for w in cut.windows(2) {
                let (a, b) = (id(w[0].1, &mut ids, &mut pts), id(w[1].1, &mut ids, &mut pts));
                if a != b {
                    edges.push((a, b, norm(sub(w[1].1, w[0].1)), i));
                }
            }
        }
        // ends of the net's pads that sit inside a pad (not at its centre) join the centre
        let mut pad_node = [0usize; 2];
        for (e, &pi) in ends.iter().enumerate() {
            let p = &self.inp.pads[pi];
            let c = id([p.x, p.y], &mut ids, &mut pts);
            pad_node[e] = c;
            for s in &rt.segs {
                for q in [s.a, s.b] {
                    if p.on(s.l) && p.dist(q[0], q[1]) <= 1e-4 {
                        let k = id(q, &mut ids, &mut pts);
                        if k != c {
                            edges.push((c, k, norm(sub(q, [p.x, p.y])), usize::MAX));
                        }
                    }
                }
            }
        }
        let nn = pts.len();
        let mut adj = vec![Vec::new(); nn];
        for (e, &(a, b, w, _)) in edges.iter().enumerate() {
            adj[a].push((b, w, e));
            adj[b].push((a, w, e));
        }
        let mut dist = vec![f64::MAX; nn];
        let mut prev: Vec<Option<(usize, usize)>> = vec![None; nn]; // node before, edge
        dist[pad_node[0]] = 0.0;
        let mut done = vec![false; nn];
        loop {
            let mut u = usize::MAX;
            let mut best = f64::MAX;
            for k in 0..nn {
                if !done[k] && dist[k] < best {
                    best = dist[k];
                    u = k;
                }
            }
            if u == usize::MAX || u == pad_node[1] {
                break;
            }
            done[u] = true;
            for &(v, w, i) in &adj[u] {
                if dist[u] + w < dist[v] {
                    dist[v] = dist[u] + w;
                    prev[v] = Some((u, i));
                }
            }
        }
        if dist[pad_node[1]] == f64::MAX {
            return None;
        }
        let mut used = Vec::new();
        let mut k = pad_node[1];
        while let Some((u, e)) = prev[k] {
            let (_, _, len, seg) = edges[e];
            if seg != usize::MAX {
                used.push((seg, e, len));
            }
            k = u;
        }
        Some((dist[pad_node[1]], used))
    }

    /// one 45-degree bump (trapezoid) that makes net m up to d longer, on a straight piece of `on_path`, away from
    /// `other` where possible
    pub(crate) fn place_bump(&self, routes: &mut [Route], m: usize, other: Option<usize>, on_path: &[usize], d: f64) -> bool {
        let need_h = d / (2.0 * (SQ2 - 1.0));
        let mut order = on_path.to_vec();
        order.sort_by(|&a, &b| seg_len(&routes[m].segs[b]).partial_cmp(&seg_len(&routes[m].segs[a])).unwrap());
        for &i in &order {
            let s = routes[m].segs[i].clone();
            let len = seg_len(&s);
            let (m0, flat) = (0.25, 0.15);
            let hfit = (len - 2.0 * m0 - flat) / 2.0;
            let h = need_h.min(hfit).min(1.0);
            if h < 0.05 {
                continue;
            }
            let u = unit(sub(s.b, s.a));
            let v = [-u[1], u[0]];
            let mid = mul(add(s.a, s.b), 0.5);
            let pd = |q: [f64; 2]| {
                other
                    .iter()
                    .flat_map(|&o| routes[o].segs.iter())
                    .filter(|t| t.l == s.l)
                    .map(|t| dist_pt_seg(q[0], q[1], t.a[0], t.a[1], t.b[0], t.b[1]))
                    .fold(f64::MAX, f64::min)
            };
            let first = if pd(add(mid, mul(v, 0.3))) >= pd(sub(mid, mul(v, 0.3))) { 1.0 } else { -1.0 };
            for sign in [first, -first] {
                let vv = mul(v, sign);
                let mut t0 = m0;
                while t0 + 2.0 * h + flat <= len - m0 + 1e-9 {
                    let p0 = add(s.a, mul(u, t0));
                    let p1 = add(p0, mul(add(u, vv), h));
                    let p2 = add(p1, mul(u, flat));
                    let p3 = add(p2, mul(sub(u, vv), h));
                    let pts = [s.a, p0, p1, p2, p3, s.b];
                    let segs: Vec<Seg> = pts.windows(2).map(|w| Seg { l: s.l, w: s.w, a: w[0], b: w[1] }).collect();
                    if !self.taps_lost(m, &routes[m], &[i], &segs) && self.copper_ok(m, &segs, &[], routes, false) {
                        routes[m].segs.remove(i);
                        routes[m].segs.extend(segs);
                        return true;
                    }
                    t0 += 0.1;
                }
            }
        }
        false
    }

    /// length rules outside pairs: too short against the reference gets bumps; everything else is only reported
    pub(crate) fn match_lengths(&self, routes: &mut [Route]) -> Vec<LengthOut> {
        self.inp
            .lengths
            .iter()
            .map(|sp| {
                let refl = match (sp.reference, sp.ref_ends) {
                    (Some(r), Some(e)) => self.path_len(&routes[r], e).map(|x| x.0),
                    _ => None,
                };
                let mut bumps = 0;
                let mut len = -1.0;
                for _ in 0..200 {
                    let Some((l, path)) = self.path_len(&routes[sp.net], sp.ends) else { break };
                    len = l;
                    match refl {
                        // aim a little inside the tolerance (the smallest bump adds 0.04 mm)
                        Some(r) if l < r - sp.tol && self.place_bump(routes, sp.net, None, &path, (r - 0.98 * sp.tol - l).max(0.045)) => {
                            bumps += 1
                        }
                        _ => break,
                    }
                }
                let ok = len >= 0.0
                    && sp.max_length.map_or(true, |m| len <= m + 1e-6)
                    && (sp.reference.is_none() || refl.is_some_and(|r| (len - r).abs() <= sp.tol + 1e-6));
                LengthOut {
                    net: self.inp.nets[sp.net].name.clone(),
                    length: len,
                    max_length: sp.max_length,
                    reference: sp.reference.map(|r| self.inp.nets[r].name.clone()),
                    ref_length: refl,
                    tol: sp.tol,
                    bumps,
                    ok,
                }
            })
            .collect()
    }

    /// New places for the nets inside each swap group, by the least total distance from a pad to where the net leaves
    /// the group in this routing (minimum-length matching also removes crossings). Returns the moves
    /// (from pad, to pad), pads without a net included.
    pub(crate) fn swaps(&self, routes: &[Route], by_route: bool) -> Vec<(usize, usize)> {
        let mut out = Vec::new();
        let paired = |n: usize| self.partner[n].is_some();
        for g in &self.inp.swap_groups {
            let mut lists = vec![g.pads.clone()];
            lists.extend(g.linked.iter().filter(|l| l.len() == g.pads.len()).cloned());
            // places that take part: no pair member and no fixed copper on any pad of them
            let free: Vec<usize> = (0..g.pads.len())
                .filter(|&k| {
                    lists.iter().all(|l| {
                        let p = &self.inp.pads[l[k]];
                        p.net < 0
                            || (!paired(p.net as usize)
                                && self.inp.nets[p.net as usize].route
                                && !self.on_own_fixed(p.net as usize, *p.layers.first().unwrap_or(&0), [p.x, p.y], p.hw.min(p.hh)))
                    })
                })
                .collect();
            let m = free.len();
            if m < 2 {
                continue;
            }
            // cost of the content of place i standing on place j
            let mut cost = vec![vec![0.0f64; m]; m];
            for l in &lists {
                let bb = free
                    .iter()
                    .map(|&k| &self.inp.pads[l[k]])
                    .fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |b, p| [b[0].min(p.x), b[1].min(p.y), b[2].max(p.x), b[3].max(p.y)]);
                let outside = |p: [f64; 2]| p[0] < bb[0] - 1.0 || p[0] > bb[2] + 1.0 || p[1] < bb[1] - 1.0 || p[1] > bb[3] + 1.0;
                for (i, &ki) in free.iter().enumerate() {
                    let pi = &self.inp.pads[l[ki]];
                    if pi.net < 0 {
                        continue;
                    }
                    let n = pi.net as usize;
                    // where the net leaves the group: its routed point nearest to the pad outside the group's box, else
                    // its nearest other pad
                    let d0 = |q: &[f64; 2]| norm(sub(*q, [pi.x, pi.y]));
                    let near = |v: Vec<[f64; 2]>| v.into_iter().min_by(|a, b| d0(a).partial_cmp(&d0(b)).unwrap());
                    let esc = near(
                        routes[n]
                            .segs
                            .iter()
                            .flat_map(|s| {
                                let k = (norm(sub(s.b, s.a)) / 0.25).ceil().max(1.0) as usize;
                                (0..=k).map(move |t| add(s.a, mul(sub(s.b, s.a), t as f64 / k as f64)))
                            })
                            .filter(|p| by_route && outside(*p))
                            .collect(),
                    )
                    .or_else(|| {
                        near(self.net_pads[n].iter().filter(|&&q| q != l[ki]).map(|&q| [self.inp.pads[q].x, self.inp.pads[q].y]).collect())
                    });
                    if let Some(e) = esc {
                        for (j, &kj) in free.iter().enumerate() {
                            let q = &self.inp.pads[l[kj]];
                            cost[i][j] += norm(sub(e, [q.x, q.y]));
                        }
                    }
                }
            }
            let to = hungarian(&cost);
            let sum = |f: &dyn Fn(usize) -> usize| (0..m).map(|i| cost[i][f(i)]).sum::<f64>();
            if sum(&|i| to[i]) > sum(&|i| i) - 1e-6 {
                continue;
            }
            for l in &lists {
                for i in 0..m {
                    if to[i] != i {
                        out.push((l[free[i]], l[free[to[i]]]));
                    }
                }
            }
        }
        out
    }

    /// length matching: 45-degree bumps (trapezoids) on straight pieces of the shorter member, on the side away
    /// from the partner, until the difference is below a quarter of the allowed skew
    pub(crate) fn match_pair(&self, routes: &mut [Route], pr: &PairSpec) -> (f64, f64, usize) {
        let mut bumps = 0;
        for _ in 0..12 {
            let (lp, sp) = match self.path_len(&routes[pr.p], pr.ends_p) {
                Some(x) => x,
                None => return (-1.0, -1.0, bumps),
            };
            let (ln, sn) = match self.path_len(&routes[pr.n], pr.ends_n) {
                Some(x) => x,
                None => return (lp, -1.0, bumps),
            };
            let d = (lp - ln).abs();
            if d <= if self.inp.start.is_some() { pr.max_skew } else { pr.max_skew / 4.0 } {
                return (lp, ln, bumps);
            }
            let (m, other, on_path) = if lp < ln { (pr.p, pr.n, sp) } else { (pr.n, pr.p, sn) };
            let placed = self.place_bump(routes, m, Some(other), &on_path, d);
            bumps += placed as usize;
            if !placed {
                return (lp, ln, bumps);
            }
        }
        let lp = self.path_len(&routes[pr.p], pr.ends_p).map_or(-1.0, |x| x.0);
        let ln = self.path_len(&routes[pr.n], pr.ends_n).map_or(-1.0, |x| x.0);
        (lp, ln, bumps)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hungarian_beats_greedy() {
        // taking the cheapest cell first (0) would cost 0 + 9; the best assignment costs 1 + 2
        assert_eq!(hungarian(&[vec![0.0, 1.0], vec![2.0, 9.0]]), vec![1, 0]);
    }
}
