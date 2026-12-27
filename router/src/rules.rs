//! Limits on single connections (`rules`): which layers, how many vias, how much track may join some pads of a net.

use crate::board::*;
use crate::geom::*;
use crate::input::*;
use crate::raster::*;
use crate::util::*;

/// What a connection may use
#[derive(Clone)]
pub(crate) struct Limits {
    pub(crate) layers: u64,
    pub(crate) len: f64,
    pub(crate) vias: usize,
    /// cells of the net's own copper it must not run along (the pads of a `chain`)
    pub(crate) avoid: FxSet<u32>,
}

/// How one search weighs things. `soft` scales every cost except length, bends and vias: other nets' copper, preferred
/// clearance, layers, directions, contested cells
#[derive(Clone, Copy)]
pub(crate) struct Weights {
    pub(crate) soft: f32,
    pub(crate) via: f64,
    pub(crate) vias: bool,
}
pub(crate) const USUAL: Weights = Weights { soft: 1.0, via: 1.0, vias: true };

/// the pads of a rule joined, or not
#[derive(Default)]
pub(crate) struct Joined {
    /// component of each terminal of the net: terminals joined by rules share one
    pub(crate) comp: Vec<usize>,
    /// per component: cells of its new copper (cell, layer, direction) with their track width
    pub(crate) copper: Vec<Vec<(usize, usize, usize, f64)>>,
    /// terminals that no way within the limits reaches
    pub(crate) failed: Vec<usize>,
}

impl Joined {
    fn join(&mut self, a: usize, b: usize) {
        let (to, from) = (self.comp[a], self.comp[b]);
        if to != from {
            self.comp.iter_mut().filter(|c| **c == from).for_each(|c| *c = to);
            let more = std::mem::take(&mut self.copper[from]);
            self.copper[to].extend(more);
        }
    }
    pub(crate) fn members(&self, t: usize) -> Vec<usize> {
        (0..self.comp.len()).filter(|&u| self.comp[u] == self.comp[t]).collect()
    }
}

/// what `Router::connect` needs to know about the net that is being routed
pub(crate) struct Job<'a> {
    pub(crate) n: usize,
    pub(crate) terms: &'a [Terminal],
    pub(crate) pf: f32,
    pub(crate) strict: bool,
}

/// Pads that a rule names on a net that is not routed (left to the pours) become a net of their own, together with the
/// fixed copper that joins them: that net is routed, the rest stays with the pours. -> for each net the one of the input
pub(crate) fn split_rule_nets(inp: &mut Input) -> Vec<usize> {
    let mut org: Vec<usize> = (0..inp.nets.len()).collect();
    for r in 0..inp.rules.len() {
        let pads = inp.rules[r].pads.clone();
        let Some(&p0) = pads.first() else { continue };
        let real = org[inp.pads[p0].net as usize];
        // a pour that is kept whole already joins its pads
        if inp.nets[real].route || inp.zones.iter().any(|z| z.net == real as i64 && z.policy == "keep") {
            continue;
        }
        let of = |n: i64| n >= 0 && org[n as usize] == real;
        #[derive(Clone, Copy, PartialEq)]
        enum It {
            P(usize),
            S(usize),
            V(usize),
        }
        let mut rest: Vec<It> = (0..inp.pads.len()).filter(|&i| of(inp.pads[i].net) && !pads.contains(&i)).map(It::P).collect();
        rest.extend((0..inp.fixed.segments.len()).filter(|&i| of(inp.fixed.segments[i].net)).map(It::S));
        rest.extend((0..inp.fixed.vias.len()).filter(|&i| of(inp.fixed.vias[i].net)).map(It::V));
        let on = |v: &FixedVia, l: usize| v.layers.is_empty() || v.layers.contains(&l);
        let touch = |a: It, b: It| -> bool {
            let e = 1e-4;
            match (a, b) {
                (It::P(i), It::P(j)) => inp.pads[i].join.is_some() && inp.pads[i].join == inp.pads[j].join,
                (It::P(i), It::S(j)) | (It::S(j), It::P(i)) => {
                    let s = &inp.fixed.segments[j];
                    inp.pads[i].on(s.layer) && inp.pads[i].seg_dist(s.a, s.b) <= s.width / 2.0 + e
                }
                (It::P(i), It::V(j)) | (It::V(j), It::P(i)) => {
                    let (p, v) = (&inp.pads[i], &inp.fixed.vias[j]);
                    (v.layers.is_empty() || p.layers.is_empty() || p.layers.iter().any(|&l| on(v, l)))
                        && p.dist(v.x, v.y) <= v.dia / 2.0 + e
                }
                (It::S(i), It::S(j)) => {
                    let (s, t) = (&inp.fixed.segments[i], &inp.fixed.segments[j]);
                    s.layer == t.layer && seg_seg(s.a, s.b, t.a, t.b) <= (s.width + t.width) / 2.0 + e
                }
                (It::S(i), It::V(j)) | (It::V(j), It::S(i)) => {
                    let (s, v) = (&inp.fixed.segments[i], &inp.fixed.vias[j]);
                    on(v, s.layer) && dist_pt_seg(v.x, v.y, s.a[0], s.a[1], s.b[0], s.b[1]) <= (s.width + v.dia) / 2.0 + e
                }
                (It::V(i), It::V(j)) => {
                    let (v, u) = (&inp.fixed.vias[i], &inp.fixed.vias[j]);
                    norm([v.x - u.x, v.y - u.y]) <= (v.dia + u.dia) / 2.0 + e
                }
            }
        };
        let mut got: Vec<It> = pads.iter().map(|&i| It::P(i)).collect();
        let mut k = 0;
        while k < got.len() {
            let a = got[k];
            let (near, far): (Vec<It>, Vec<It>) = rest.into_iter().partition(|&b| {
                // whatever an earlier rule already took out of the net comes along as a whole
                let taken = |x: It| match x {
                    It::P(i) => inp.pads[i].net,
                    It::S(i) => inp.fixed.segments[i].net,
                    It::V(i) => inp.fixed.vias[i].net,
                };
                touch(a, b) || (taken(a) != real as i64 && taken(a) == taken(b))
            });
            got.extend(near);
            rest = far;
            k += 1;
        }
        let new = inp.nets.len();
        for it in got {
            match it {
                It::P(i) => inp.pads[i].net = new as i64,
                It::S(i) => inp.fixed.segments[i].net = new as i64,
                It::V(i) => inp.fixed.vias[i].net = new as i64,
            }
        }
        inp.nets.push(NetSpec { route: true, ..inp.nets[real].clone() });
        org.push(real);
        let lists = inp.clearances.iter_mut().flat_map(|c| [&mut c.a, &mut c.b]).chain(inp.fanout.iter_mut().map(|f| &mut f.nets));
        lists.filter(|l| l.contains(&real)).for_each(|l| l.push(new));
        if let Some(max) = inp.widen.iter().find(|w| w.net == real).map(|w| w.max) {
            inp.widen.push(WidenSpec { net: new, max });
        }
    }
    org
}

impl Router {
    /// the limits on every track of net n (rules without pads)
    pub(crate) fn net_limits(&self, n: usize) -> Limits {
        let mut l = Limits { layers: self.all_layers(), len: f64::INFINITY, vias: usize::MAX, avoid: FxSet::default() };
        self.rules_of[n].iter().map(|&r| &self.inp.rules[r]).filter(|r| r.pads.is_empty()).for_each(|r| self.tighten_limits(&mut l, r));
        l
    }

    fn tighten_limits(&self, l: &mut Limits, r: &RuleSpec) {
        if let Some(ls) = &r.layers {
            l.layers &= ls.iter().fold(0, |m, &x| m | (1u64 << x));
        }
        l.len = l.len.min(r.max_length.unwrap_or(f64::INFINITY));
        l.vias = l.vias.min(r.max_vias.unwrap_or(usize::MAX));
    }

    /// length and layer changes of a grid path
    fn path_use(&self, path: &[(usize, usize)]) -> (f64, usize) {
        let (mut len, mut vias) = (0.0, 0);
        for w in path.windows(2) {
            if w[0].1 != w[1].1 {
                vias += 1;
            } else {
                let diag = w[0].0 % self.nx != w[1].0 % self.nx && w[0].0 / self.nx != w[1].0 / self.nx;
                len += if diag { SQ2 } else { 1.0 } * self.g;
            }
        }
        (len, vias)
    }

    /// The best way within the limits. The usual search comes first; when its way is too long or has too many vias, others
    /// follow that care less and less about anything but length. Also tells when no order of the nets can help.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn connect(
        &self,
        sc: &mut Scratch,
        view: &View,
        job: &Job,
        srcs: &[(usize, usize, usize)],
        goal: &FxSet<u32>,
        rects: &[([f64; 4], u64)],
        lim: &Limits,
    ) -> (Option<Vec<(usize, usize)>>, bool) {
        let mut wt = Weights { vias: lim.vias > 0, ..USUAL };
        let bound = lim.len < f64::INFINITY || (lim.vias > 0 && lim.vias < usize::MAX);
        for soft in [1.0, 0.25, 0.05, 0.0, 0.0] {
            wt.soft = soft;
            let (path, hopeless) = self.seek(sc, view, srcs, goal, rects, job, lim, wt);
            let Some(p) = path else { return (None, hopeless && wt.vias == (lim.vias > 0)) };
            if !bound {
                return (Some(p), false);
            }
            let (len, vias) = self.path_use(&p);
            // the ends move onto the pad centres afterwards: up to a grid step longer
            let (long, holes) = (len > lim.len - self.g, vias > lim.vias);
            if !long && !holes {
                return (Some(p), false);
            }
            if long && !holes && soft == 0.0 && !job.strict {
                return (None, true); // the shortest way there is, with only fixed things in it
            }
            if holes {
                (wt.via, wt.vias) = (8.0, wt.via == 1.0);
            }
        }
        (None, false)
    }

    /// join the pads of every rule of the net first, each within its limits
    pub(crate) fn route_rules<'a>(
        &self,
        sc: &mut Scratch,
        job: &Job,
        views: &dyn Fn(f64) -> View<'a>,
        dead: &mut [bool],
        rt: &mut Route,
    ) -> Joined {
        let nt = job.terms.len();
        let mut j = Joined { comp: (0..nt).collect(), copper: vec![Vec::new(); nt], failed: Vec::new() };
        let ncell = self.nx * self.ny;
        for r in self.rules_of[job.n].iter().map(|&r| &self.inp.rules[r]).filter(|r| !r.pads.is_empty()) {
            let mut ts: Vec<usize> = Vec::new();
            for t in r.pads.iter().filter_map(|p| job.terms.iter().position(|t| t.pads.contains(p))) {
                if ts.last() != Some(&t) && (r.chain || !ts.contains(&t)) {
                    ts.push(t);
                }
            }
            let mut lim = self.net_limits(job.n);
            self.tighten_limits(&mut lim, r);
            let seg0 = rt.segs.len();
            // from here on one after the other (chain), or from the tree so far to the nearest pad left
            let mut tree = vec![ts[0]];
            let mut left: Vec<usize> = ts[1..].to_vec();
            if !r.chain {
                let wide =
                    (0..ts.len()).max_by(|&a, &b| job.terms[ts[a]].width.partial_cmp(&job.terms[ts[b]].width).unwrap().then(b.cmp(&a)));
                tree = vec![ts.swap_remove(wide.unwrap())];
                left = ts;
            }
            while !left.is_empty() {
                if r.chain {
                    if j.comp[left[0]] == j.comp[tree[0]] && rt.segs.len() == seg0 {
                        tree = vec![left.remove(0)]; // joined by an earlier rule
                        continue;
                    }
                } else if let Some(k) = left.iter().position(|&t| j.comp[t] == j.comp[tree[0]]) {
                    tree.push(left.remove(k));
                    continue;
                }
                let goals: Vec<usize> = if r.chain { vec![left[0]] } else { left.clone() };
                let wmax = goals.iter().map(|&t| job.terms[t].width).fold(0.0, f64::max);
                let goals: Vec<usize> = goals.into_iter().filter(|&t| job.terms[t].width > wmax - 1e-9).collect();
                // sources: the pads, and (not in a chain) the copper that joins them
                let mut src: Vec<(usize, usize, usize, f64)> = Vec::new();
                for &t in &tree {
                    src.extend(self.term_cells(&job.terms[t], job.terms[t].width).into_iter().map(|c| (c.0, c.1, c.2, job.terms[t].width)));
                }
                if !r.chain {
                    src.extend(j.copper[j.comp[tree[0]]].iter().copied());
                }
                let w = wmax.min(src.iter().map(|s| s.3).fold(0.0, f64::max));
                let src: Vec<(usize, usize, usize)> = src.into_iter().filter(|s| s.3 > w - 1e-9).map(|s| (s.0, s.1, s.2)).collect();
                let (mut goal, mut owner, mut rects) = (FxSet::default(), FxMap::default(), Vec::new());
                for &t in &goals {
                    for (c, l, _) in self.term_cells(&job.terms[t], w) {
                        let k = (l * ncell + c) as u32;
                        goal.insert(k);
                        owner.entry(k).or_insert(t);
                    }
                    rects.extend(self.term_rects(&job.terms[t]));
                }
                lim.avoid = if r.chain { self.own_way(&rt.segs[seg0..], w, &job.terms[tree[0]], &goal) } else { FxSet::default() };
                let view = views(w);
                let live = !goals.iter().all(|&t| dead[t]) && !dead[tree[0]];
                let (path, hopeless) = if live { self.connect(sc, &view, job, &src, &goal, &rects, &lim) } else { (None, true) };
                let Some(path) = path else {
                    for &t in &goals {
                        dead[t] |= hopeless;
                        j.failed.push(t);
                        if !rt.unrouted.contains(&t) {
                            rt.unrouted.push(t);
                        }
                    }
                    left.retain(|t| !goals.contains(t));
                    if r.chain {
                        tree = goals; // go on from there
                    }
                    continue;
                };
                let to = owner[&((path.last().unwrap().1 * ncell + path.last().unwrap().0) as u32)];
                let (s0, v0) = (rt.segs.len(), rt.vias.len());
                let cells = self.lay_path(job.n, &view, &path, w, lim.avoid.is_empty() && !r.chain, rt);
                j.copper[j.comp[tree[0]]].extend(cells.into_iter().map(|c| (c.0, c.1, c.2, w)));
                j.join(tree[0], to);
                lim.len -= rt.segs[s0..].iter().map(seg_len).sum::<f64>();
                lim.vias = lim.vias.saturating_sub(rt.vias.len() - v0);
                left.retain(|&t| t != to);
                if r.chain {
                    tree = vec![to];
                } else {
                    tree.push(to);
                }
            }
        }
        j
    }

    /// Cells where a track of width w would run along the copper `segs` of its own net. Free are the pads it comes from; at
    /// a pad hardly wider than the tracks also the first bit of the way out.
    fn own_way(&self, segs: &[Seg], w: f64, from: &Terminal, goal: &FxSet<u32>) -> FxSet<u32> {
        let nc = self.nx * self.ny;
        let mut v = FxSet::default();
        for s in segs {
            let r = (w + s.w) / 2.0 + self.marg;
            self.stamp_area(
                seg_bb(s.a, s.b, 0.0),
                r,
                |x, y| dist_pt_seg(x, y, s.a[0], s.a[1], s.b[0], s.b[1]),
                |c| {
                    let (x, y) = self.xy(c);
                    let k = (s.l * nc + c) as u32;
                    let leaves = |p: &PadSpec| p.on(s.l) && p.dist(x, y) <= (r - p.hw.min(p.hh)).max(0.0);
                    if !from.pads.iter().any(|&p| leaves(&self.inp.pads[p])) && !goal.contains(&k) {
                        v.insert(k);
                    }
                },
            );
        }
        v
    }

    /// what became of every rule, measured on the finished copper (fixed copper counts too)
    pub(crate) fn rule_report(&self, routes: &[Route]) -> Vec<RuleOut> {
        self.inp.rules.iter().map(|r| self.rule_state(r, routes)).collect()
    }

    fn rule_state(&self, r: &RuleSpec, routes: &[Route]) -> RuleOut {
        let n = r.pads.first().map_or_else(|| r.net.unwrap(), |&p| self.inp.pads[p].net as usize);
        let mut all = Route { segs: routes[n].segs.clone(), vias: routes[n].vias.clone(), unrouted: Vec::new() };
        let own = all.segs.len();
        for f in self.fsegs_of[n].iter().map(|&k| &self.inp.fixed.segments[k]) {
            all.segs.push(Seg { l: f.layer, w: f.width, a: f.a, b: f.b });
        }
        all.vias.extend(self.fvias_of[n].iter().map(|&k| [self.inp.fixed.vias[k].x, self.inp.fixed.vias[k].y]));
        let name = |p: usize| format!("{}.{}", self.inp.pads[p].part, self.inp.pads[p].num);
        let (mut bits, mut open): (Vec<(usize, usize, f64)>, Vec<String>) = (Vec::new(), Vec::new());
        if r.pads.is_empty() {
            bits = routes[n].segs.iter().enumerate().map(|(i, s)| (i, 0, seg_len(s))).collect();
            open.extend(routes[n].unrouted.iter().filter_map(|&t| self.terms[n][t].pads.first()).map(|&p| name(p)));
        }
        for k in 1..r.pads.len() {
            let ends = [if r.chain { r.pads[k - 1] } else { r.pads[0] }, r.pads[k]];
            match self.path_bits(&all, ends) {
                Some(b) => bits.extend(b),
                None if self.terms[n].iter().any(|t| ends.iter().all(|p| t.pads.contains(p))) => {} // joined by a zone or an id
                None => open.push(name(ends[1])),
            }
        }
        bits.sort_by_key(|b| (b.0, b.1));
        bits.dedup_by_key(|b| (b.0, b.1));
        let len: f64 = bits.iter().map(|b| b.2).sum();
        // a via counts where the way changes its layer
        let at = |v: [f64; 2]| {
            let hit = bits
                .iter()
                .map(|b| &all.segs[b.0])
                .filter(|s| dist_pt_seg(v[0], v[1], s.a[0], s.a[1], s.b[0], s.b[1]) < self.vdia(n) / 2.0);
            hit.fold(0u64, |m, s| m | (1u64 << s.l)).count_ones() > 1
        };
        let vias = if r.pads.is_empty() { routes[n].vias.len() } else { all.vias.iter().filter(|v| at(**v)).count() };
        let mut why: Vec<String> = Vec::new();
        if !open.is_empty() {
            let far = if r.pads.is_empty() { 0.0 } else { self.least_track(r) };
            if r.max_length.is_some_and(|m| far > m) {
                why.push(format!("the pads are {far:.2} mm of track apart at least, allowed are {}", r.max_length.unwrap()));
            } else {
                why.push(format!("no way within the limits to {}", open.join(", ")));
            }
        }
        if let Some(m) = r.max_length.filter(|&m| len > m + 1e-3) {
            why.push(format!("{len:.2} mm, allowed are {m}"));
        }
        if let Some(m) = r.max_vias.filter(|&m| vias > m) {
            why.push(format!("{vias} vias, allowed are {m}"));
        }
        if let Some(ls) = &r.layers {
            if bits.iter().any(|b| b.0 < own && !ls.contains(&all.segs[b.0].l)) {
                why.push("track on another layer".into());
            }
        }
        let done = open.is_empty();
        RuleOut {
            net: self.inp.nets[n].name.clone(),
            pads: r.pads.clone(),
            length: done.then_some(len),
            vias: done.then_some(vias),
            ok: why.is_empty(),
            why: why.join("; "),
        }
    }

    /// no track that joins the pads of a rule is shorter than this
    fn least_track(&self, r: &RuleSpec) -> f64 {
        let at = |p: usize| [self.inp.pads[p].x, self.inp.pads[p].y];
        if r.chain {
            r.pads.windows(2).map(|w| octile(at(w[0]), at(w[1]))).sum()
        } else {
            r.pads.iter().flat_map(|&a| r.pads.iter().map(move |&b| octile(at(a), at(b)))).fold(0.0, f64::max)
        }
    }
}
