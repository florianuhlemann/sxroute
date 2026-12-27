//! The run as a whole: negotiated congestion, rip-up, shove, finishing steps.

use crate::board::*;
use crate::geom::*;
use crate::input::*;
use crate::raster::*;
use crate::util::*;

/// where the negotiation ended
struct Negotiated {
    order: Vec<usize>,
    /// nets still in conflict or with pads left
    dirty: Vec<usize>,
    /// price of an overlap in the last round
    pf: f32,
    conflicts: usize,
    /// rounds run (0: negotiation is switched off)
    rounds: usize,
    /// the round with the fewest nets in trouble: their number, the routes, the nets
    best_round: Option<(usize, Vec<Route>, Vec<usize>)>,
}

impl Router {
    pub(crate) fn bump_history(&mut self, routes: &[Route], cf: &[(usize, usize, usize, usize)]) {
        for &(a, i, b, j) in cf {
            for (n, k) in [(a, i), (b, j)] {
                if k >= usize::MAX - 1 {
                    continue;
                }
                let s = routes[n].segs[k].clone();
                let len = ((s.b[0] - s.a[0]).powi(2) + (s.b[1] - s.a[1]).powi(2)).sqrt();
                let steps = (len / self.g).ceil().max(1.0) as usize;
                for t in 0..=steps {
                    let f = t as f64 / steps as f64;
                    if let Some(c) = self.cell(s.a[0] + f * (s.b[0] - s.a[0]), s.a[1] + f * (s.b[1] - s.a[1])) {
                        self.hist[s.l * self.nx * self.ny + c] += 1.0;
                    }
                }
            }
        }
    }

    /// segments of rt on layer l with an end at p (except `skip`)
    pub(crate) fn ends_at(rt: &Route, l: usize, p: [f64; 2], skip: usize) -> Vec<usize> {
        rt.segs.iter().enumerate().filter(|(k, t)| *k != skip && t.l == l && (same(t.a, p) || same(t.b, p))).map(|(k, _)| k).collect()
    }

    /// Push-and-shove: move segment j of net b sideways, on its own layer, its two neighbours
    /// keep their directions (their shared corners slide along them), until it is legal and clear of the copper
    /// `away` (net f). A segment of a third net in the way is shoved along, at most `depth` 2.
    pub(crate) fn shove_seg(&self, routes: &[Route], b: usize, j: usize, away: &[Seg], f: usize, depth: usize) -> Option<Vec<Route>> {
        if !self.inp.nets[b].shovable || j >= routes[b].segs.len() {
            return None;
        }
        let rt = &routes[b];
        let s = rt.segs[j].clone();
        if self.fixed_point(b, rt, s.l, s.a) || self.fixed_point(b, rt, s.l, s.b) {
            return None;
        }
        let (na, nb) = (Self::ends_at(rt, s.l, s.a, j), Self::ends_at(rt, s.l, s.b, j));
        if na.len() != 1 || nb.len() != 1 || na[0] == nb[0] {
            return None;
        }
        // no branch of the net lands on the segment itself
        if rt.segs.iter().enumerate().any(|(k, t)| {
            k != j
                && t.l == s.l
                && [t.a, t.b]
                    .iter()
                    .any(|e| !same(*e, s.a) && !same(*e, s.b) && dist_pt_seg(e[0], e[1], s.a[0], s.a[1], s.b[0], s.b[1]) < 1e-6)
        }) {
            return None;
        }
        let u = unit(sub(s.b, s.a));
        let v = [-u[1], u[0]];
        let far = |k: usize, p: [f64; 2]| if same(rt.segs[k].a, p) { rt.segs[k].b } else { rt.segs[k].a };
        let (qa, qb) = (far(na[0], s.a), far(nb[0], s.b));
        let (da, db) = (unit(sub(s.a, qa)), unit(sub(s.b, qb)));
        let fixed_only: Vec<Route> = vec![Route::default(); routes.len()];
        for sign in [1.0, -1.0] {
            for step in 1..=SHOVE_STEPS {
                let p0 = add(s.a, mul(v, sign * step as f64 * self.g));
                let (a2, b2) = match (intersect(qa, da, p0, u), intersect(qb, db, p0, u)) {
                    (Some(a2), Some(b2)) => (a2, b2),
                    _ => break,
                };
                if dot(sub(a2, qa), da) < 0.05 || dot(sub(b2, qb), db) < 0.05 || dot(sub(b2, a2), u) < 0.05 {
                    break; // a neighbour or the segment itself would vanish: further out only gets worse
                }
                let mv = |t: &Seg, from: [f64; 2], to: [f64; 2]| {
                    let mut t = t.clone();
                    if same(t.a, from) {
                        t.a = to;
                    } else {
                        t.b = to;
                    }
                    t
                };
                let mut sj = s.clone();
                sj.a = a2;
                sj.b = b2;
                let cand = vec![mv(&rt.segs[na[0]], s.a, a2), sj, mv(&rt.segs[nb[0]], s.b, b2)];
                // clear of the wish copper with the router's grid margin on both sides: the strict
                // re-route snaps to the grid and keeps its margin
                let room = self.clr(b, f as i64) + 2.0 * self.marg;
                let clear = cand.iter().all(|c| {
                    away.iter().filter(|w| w.l == c.l).all(|w| seg_seg(c.a, c.b, w.a, w.b) - c.w / 2.0 - w.w / 2.0 >= room - 1e-6)
                });
                if !clear || self.taps_lost(b, rt, &[na[0], j, nb[0]], &cand) {
                    continue;
                }
                let apply = |rs: &mut Vec<Route>| {
                    rs[b].segs[na[0]] = cand[0].clone();
                    rs[b].segs[j] = cand[1].clone();
                    rs[b].segs[nb[0]] = cand[2].clone();
                };
                if self.copper_ok(b, &cand, &[], routes, false) {
                    let mut nr = routes.to_vec();
                    apply(&mut nr);
                    return Some(nr);
                }
                // only another net's segment in the way? shove that one too
                if depth < 2 && self.copper_ok(b, &cand, &[], &fixed_only, false) {
                    let blocker = routes.iter().enumerate().filter(|(m, _)| *m != b && *m != f).find_map(|(m, r2)| {
                        r2.segs
                            .iter()
                            .enumerate()
                            .find(|(_, t)| {
                                cand.iter().any(|c| {
                                    c.l == t.l && seg_seg(c.a, c.b, t.a, t.b) - c.w / 2.0 - t.w / 2.0 < self.clr(b, m as i64) - 1e-6
                                })
                            })
                            .map(|(k, _)| (m, k))
                    });
                    if let Some((c, k)) = blocker {
                        if let Some(mut nr) = self.shove_seg(routes, c, k, &cand, b, depth + 1) {
                            if self.copper_ok(b, &cand, &[], &nr, false) {
                                apply(&mut nr);
                                return Some(nr);
                            }
                        }
                    }
                }
            }
        }
        None
    }

    /// Area rip-up, the fallback when the targeted repair fails (typically two nets that must cross at
    /// interleaved pins, e.g. the D+/D- contacts of a USB-C receptacle): every net with copper near the failed
    /// net's open pads is ripped up, then the failed net, its pair partner and the rest are routed again in
    /// several orders (failed net first, partner first) and radii. The first legal result with fewer open pads is
    /// kept; otherwise nothing changes.
    pub(crate) fn area_ripup(&mut self, f: usize, order: &[usize], routes: &mut Vec<Route>, pf: f32) {
        let before: usize = routes.iter().map(|r| r.unrouted.len()).sum();
        let spots: Vec<[f64; 2]> = routes[f].unrouted.iter().map(|&t| self.term_pos(f, t)).collect();
        if spots.is_empty() {
            return;
        }
        let pm = self.partner[f];
        for &rad in &[1.5f64, 3.0, 5.0] {
            let near = |rt: &Route| {
                rt.segs.iter().any(|sg| spots.iter().any(|p| dist_pt_seg(p[0], p[1], sg.a[0], sg.a[1], sg.b[0], sg.b[1]) < rad))
                    || rt.vias.iter().any(|v| spots.iter().any(|p| ((v[0] - p[0]).powi(2) + (v[1] - p[1]).powi(2)).sqrt() < rad))
            };
            let mut hood: Vec<usize> = (0..routes.len()).filter(|&n| n != f && (near(&routes[n]) || Some(n) == pm)).collect();
            if let Some(p) = pm {
                if !hood.contains(&p) {
                    hood.push(p);
                }
            }
            let firsts: Vec<Vec<usize>> = match pm {
                Some(p) => vec![vec![f, p], vec![p, f]],
                None => vec![vec![f]],
            };
            for first in firsts {
                let mut cur = routes.clone();
                cur[f] = Route::default();
                for &n in &hood {
                    cur[n] = Route::default();
                }
                let mut seq = first.clone();
                seq.extend(order.iter().copied().filter(|n| hood.contains(n) && !first.contains(n)));
                for &n in &seq {
                    let r = self.route_one(n, &cur, pf, true);
                    cur[n] = r;
                }
                let after: usize = cur.iter().map(|r| r.unrouted.len()).sum();
                let ok = after < before && self.conflicts(&cur).is_empty();
                if self.inp.verbose {
                    eprintln!(
                        "area rip-up r={rad} mm around {} ({} nets, {} first): unrouted pads {before} -> {after} ({})",
                        self.inp.nets[f].name,
                        hood.len() + 1,
                        self.inp.nets[first[0]].name,
                        if ok { "kept" } else { "undone" }
                    );
                }
                if ok {
                    *routes = cur;
                    self.stats.ripups_kept += hood.len();
                    return;
                }
                self.stats.ripups_undone += hood.len();
            }
        }
    }

    /// open terminals of a route that some order of the nets could still connect (not closed in by fixed things)
    pub(crate) fn open_live(&self, n: usize, rt: &Route) -> usize {
        rt.unrouted.iter().filter(|&&t| !self.dead[n].as_ref().is_some_and(|d| d[t])).count()
    }

    pub(crate) fn run(&mut self) -> (Vec<Route>, usize, usize) {
        let nn = self.inp.nets.len();
        if let Some(st) = self.inp.start.clone() {
            return self.run_from(&st);
        }
        let order = self.net_order();
        let mut routes = vec![Route::default(); nn];
        let mut nego = self.negotiate(order, &mut routes);
        self.stats.t_negotiate = self.elapsed();
        if self.halted() {
            self.lift_conflicts(&nego.order, &mut routes);
            nego.conflicts = 0;
        } else if nego.conflicts > 0 {
            self.route_strict(&mut nego, &mut routes);
        }
        let Negotiated { order, pf, conflicts: mut last_cf, rounds, .. } = nego;
        if self.inp.ripup && self.inp.chain > 0 {
            self.chain(&order, &mut routes);
        }
        if self.inp.ripup || self.inp.shove {
            self.repair(&order, &mut routes, pf);
            last_cf = self.conflicts(&routes).len();
        }
        self.uncross_bundles(&mut routes, pf, last_cf);
        if let Some(max_run) = self.inp.broadside.as_ref().map(|b| b.max_run) {
            self.end_broadside(&mut routes, pf, max_run);
            last_cf = self.conflicts(&routes).len();
        }
        self.stats.t_repair = self.elapsed() - self.stats.t_negotiate;
        if self.inp.progress {
            eprintln!("[{:7.1} s] negotiation and repair done, finishing (stubs, pull-tight)", self.elapsed());
        }
        // clean-up and finishing: dangling stubs, pull-tight on the legal copper, length matching of the pairs
        self.stats.stubs_removed += self.remove_stubs(&mut routes, None);
        if self.inp.pulltight {
            self.stats.pulltight_gain = self.pull_tight_final(&mut routes, None);
            self.stats.stubs_removed += self.remove_stubs(&mut routes, None);
        }
        self.stats.stubs_removed += self.clean_taps(&mut routes, None);
        if self.inp.refine {
            self.refine(&mut routes);
        }
        last_cf = last_cf.max(self.conflicts(&routes).len());
        self.report_split(&mut routes);
        self.stats.closed_in = self.dead.iter().flatten().map(|d| d.iter().filter(|&&x| x).count()).sum();
        self.stats.t_finish = self.elapsed() - self.stats.t_negotiate - self.stats.t_repair;
        (routes, last_cf, rounds)
    }

    /// a finished routing comes in: only the last pass runs
    fn run_from(&mut self, st: &FixedIn) -> (Vec<Route>, usize, usize) {
        let mut routes = vec![Route::default(); self.inp.nets.len()];
        for g in &st.segments {
            routes[g.net as usize].segs.push(Seg { l: g.layer, w: g.width, a: g.a, b: g.b });
        }
        for v in &st.vias {
            routes[v.net as usize].vias.push([v.x, v.y]);
        }
        routes.iter_mut().for_each(Route::drop_doubles);
        self.report_split(&mut routes);
        if self.inp.ripup && self.inp.chain > 0 {
            let order = self.net_order();
            self.chain(&order, &mut routes);
            self.stats.stubs_removed += self.remove_stubs(&mut routes, None);
        }
        self.stats.stubs_removed += self.clean_taps(&mut routes, None);
        if self.inp.refine {
            self.refine(&mut routes);
        }
        let cf = self.conflicts(&routes).len();
        (routes, cf, 0)
    }

    /// the order of the nets in the first round
    fn net_order(&self) -> Vec<usize> {
        let nn = self.inp.nets.len();
        let mut order: Vec<usize> = (0..nn).filter(|&n| self.inp.nets[n].route && self.terms[n].len() > 1).collect();
        // priority first, then small nets first; a seed shuffles equal priorities
        let mut rng = self.inp.seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        let mut key: Vec<(f64, f64, u64, usize)> = order
            .iter()
            .map(|&n| {
                let ps: Vec<[f64; 2]> = (0..self.terms[n].len()).map(|t| self.term_pos(n, t)).collect();
                let bx = ps.iter().map(|p| p[0]).fold(f64::MIN, f64::max) - ps.iter().map(|p| p[0]).fold(f64::MAX, f64::min);
                let by = ps.iter().map(|p| p[1]).fold(f64::MIN, f64::max) - ps.iter().map(|p| p[1]).fold(f64::MAX, f64::min);
                rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                let first = self.rules_of[n].iter().any(|&r| self.inp.rules[r].first);
                (-self.inp.nets[n].priority - if first { 1e9 } else { 0.0 }, bx + by, if self.inp.seed == 0 { 0 } else { rng >> 33 }, n)
            })
            .collect();
        key.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.2.cmp(&b.2)).then(a.1.partial_cmp(&b.1).unwrap()));
        order = key.into_iter().map(|k| k.3).collect();
        if !self.inp.order.is_empty() {
            let mut o: Vec<usize> = Vec::new();
            for &n in &self.inp.order {
                if order.contains(&n) && !o.contains(&n) {
                    o.push(n);
                }
            }
            for &n in &order {
                if !o.contains(&n) {
                    o.push(n);
                }
            }
            order = o;
        }
        // a pair's second member right after its first (it follows its partner's copper)
        for pr in &self.inp.pairs {
            if let (Some(ip), Some(_)) = (order.iter().position(|&x| x == pr.p), order.iter().position(|&x| x == pr.n)) {
                order.retain(|&x| x != pr.n);
                let ip = order.iter().position(|&x| x == pr.p).unwrap_or(ip);
                order.insert(ip + 1, pr.n);
            }
        }
        // a bundle's members one after the other, where its first member stood
        for b in &self.bundles {
            if let Some(ip) = order.iter().position(|x| b.contains(x)) {
                order.retain(|x| !b.contains(x));
                order.splice(ip..ip, b.iter().copied());
            }
        }
        order
    }

    /// PathFinder rounds until nothing is in conflict or nothing moves any more
    fn negotiate(&mut self, mut order: Vec<usize>, routes: &mut Vec<Route>) -> Negotiated {
        let nn = self.inp.nets.len();
        let mut pf = 0.5f32;
        let mut it = 0;
        let mut last_cf = usize::MAX;
        let maxit = if self.inp.pathfinder { self.inp.iterations } else { 0 };
        // PathFinder: round 1 routes every net with other nets' copper as a cost; later rounds re-route only the
        // dirty nets (in a conflict, or with pads left), history makes contested cells dearer every round
        let mut dirty: Vec<usize> = order.clone();
        let (mut stall, mut breaks) = (0usize, 0usize);
        let mut best_cf = usize::MAX;
        let mut foes: FxSet<(usize, usize)> = FxSet::default();
        let boxes: Vec<[f64; 4]> = (0..nn)
            .map(|n| {
                (0..self.terms[n].len()).map(|t| self.term_pos(n, t)).fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |b, p| {
                    [b[0].min(p[0] - 1.0), b[1].min(p[1] - 1.0), b[2].max(p[0] + 1.0), b[3].max(p[1] + 1.0)]
                })
            })
            .collect();
        let mut best_legal: Option<((usize, usize), Vec<Route>)> = None;
        let mut cross_rounds = 0usize;
        let mut best_round: Option<(usize, Vec<Route>, Vec<usize>)> = None;
        while it < maxit {
            it += 1;
            let mut todo: Vec<usize> = order.iter().copied().filter(|n| dirty.contains(n)).collect();
            let ndirty = todo.len();
            let mut last_p = self.elapsed();
            // several nets at a time: few enough that most of the others are up to date, and never two that were
            // in conflict with each other in the last round (they would swap places for ever) or a pair
            let size = ndirty.div_ceil(12).clamp(1, self.inp.batch.max(1));
            // nets whose boxes overlap get in each other's way unseen: at most four of them together, two in late
            // rounds (sixteen at once made the conflicts grow again on a full 180 x 110 mm board)
            let crowd = if it <= 8 { 3 } else { 1 };
            while !todo.is_empty() && !self.halted() {
                let batch = self.pick_batch(&todo, size, crowd, &boxes, &foes);
                todo.retain(|n| !batch.contains(n));
                let rs = self.route_batch(&batch, routes, pf, false);
                for (&n, r) in batch.iter().zip(rs) {
                    // a net never loses pads to a later round (late rounds are expensive; A* may hit its limit)
                    if it == 1 || r.unrouted.len() <= routes[n].unrouted.len() {
                        routes[n] = r;
                    }
                }
                if self.inp.progress && self.elapsed() - last_p > 10.0 {
                    last_p = self.elapsed();
                    eprintln!("[{:7.1} s] round {it}: {}/{ndirty} nets", last_p, ndirty - todo.len());
                }
            }
            let mut cf = self.conflicts(routes);
            last_cf = cf.len();
            // members of a bundle that cross are negotiated like a conflict for some rounds (dearer cells, both moved);
            // the best legal state on the way is kept
            let cross: Vec<(usize, usize, usize, usize)> = self.bundles.iter().flat_map(|b| self.crossing_segs(b, routes)).collect();
            if !cross.is_empty() || best_legal.is_some() {
                let key = (routes.iter().map(|r| r.unrouted.len()).sum::<usize>(), cross.len());
                if cf.is_empty() && best_legal.as_ref().map_or(true, |b| key < b.0) {
                    best_legal = Some((key, routes.to_vec()));
                }
                cross_rounds += cf.is_empty() as usize;
                if cross_rounds < 12 && it < maxit {
                    cf.extend(cross);
                }
            }
            let mut d: Vec<usize> = cf.iter().flat_map(|&(a, _, b, j)| if j == usize::MAX - 1 { vec![a] } else { vec![a, b] }).collect();
            foes = cf.iter().filter(|c| c.3 != usize::MAX - 1).map(|c| (c.0, c.2)).collect();
            d.extend((0..nn).filter(|&n| self.open_live(n, &routes[n]) > 0));
            let pm: Vec<usize> = d.iter().filter_map(|&n| self.partner[n]).collect();
            d.extend(pm);
            // a bundle moves as one: all of it in the first rounds, later the direct follower only
            let fol: Vec<usize> = (0..nn)
                .filter(|&n| match (self.bundle_of[n], self.leader[n]) {
                    (Some(b), _) if it <= 6 => self.bundles[b].iter().any(|m| d.contains(m)),
                    (_, Some((m, _))) => d.contains(&m),
                    _ => false,
                })
                .collect();
            d.extend(fol);
            d.sort();
            d.dedup();
            for &n in &d {
                self.trouble[n] += 1;
            }
            if self.inp.verbose || self.inp.progress {
                let unr: usize = routes.iter().map(|r| r.unrouted.len()).sum();
                eprintln!(
                    "[{:7.1} s] round {it}: conflicts {} unrouted {unr} vias {} re-routed {} next {}",
                    self.elapsed(),
                    cf.len(),
                    routes.iter().map(|r| r.vias.len()).sum::<usize>(),
                    dirty.len(),
                    d.len()
                );
            }
            if self.inp.verbose && cf.len() <= 6 {
                for &(a, i, b, j) in &cf {
                    let at =
                        |n: usize, k: usize| if k < routes[n].segs.len() { format!("{:?}", routes[n].segs[k].a) } else { "via/pad".into() };
                    eprintln!("   {} {} <-> {} {}", self.inp.nets[a].name, at(a, i), self.inp.nets[b].name, at(b, j));
                }
            }
            if cf.is_empty() || self.halted() {
                dirty = d;
                break;
            }
            // the round with the fewest nets in trouble is where the strict phase starts from
            if best_round.as_ref().map_or(true, |b| d.len() < b.0) {
                best_round = Some((d.len(), routes.to_vec(), d.clone()));
            }
            self.bump_history(routes, &cf);
            // the overlap price is capped: beyond it A* only searches the whole board for nothing
            pf = (pf * 1.6).min(PF_CAP);
            // stall: no new best conflict count for 4 rounds (nets swapping places, counts oscillating).
            // Then the copper around the conflicts is re-routed too, the conflicting nets first; after three
            // such breaks the negotiation ends and rip-up takes over.
            if cf.len() < best_cf {
                best_cf = cf.len();
                stall = 0;
            } else {
                stall += 1;
            }
            if stall >= 4 {
                if breaks >= 3 {
                    if self.inp.verbose {
                        eprintln!("round {it}: negotiation stalled, on to rip-up");
                    }
                    dirty = d;
                    break;
                }
                breaks += 1;
                stall = 0;
                let mut hood = Self::nets_near(&cf, &d, routes);
                if self.inp.verbose {
                    eprintln!("round {it}: stall, re-routing {} nets around the conflict as well", hood.len());
                }
                let mut nd = d.clone();
                nd.append(&mut hood);
                // conflicting nets first in this round's order
                let mut front: Vec<usize> = order.iter().copied().filter(|n| d.contains(n)).collect();
                front.extend(order.iter().copied().filter(|n| !d.contains(n)));
                order = front;
                dirty = nd;
                continue;
            }
            dirty = d;
        }
        if let Some((key, r)) = best_legal {
            let now: usize = self.bundles.iter().map(|b| self.crossing_segs(b, routes).len()).sum();
            if last_cf > 0 || key < (routes.iter().map(|r| r.unrouted.len()).sum(), now) {
                *routes = r;
                last_cf = 0;
            }
        }
        Negotiated { order, dirty, pf, conflicts: last_cf, rounds: it, best_round }
    }

    /// the nets of `todo` that are routed together next: at most `size`; with more than `crowd` others whose boxes it
    /// meets a net waits, as it does for the member it follows, its pair partner and last round's opponents
    fn pick_batch(&self, todo: &[usize], size: usize, crowd: usize, boxes: &[[f64; 4]], foes: &FxSet<(usize, usize)>) -> Vec<usize> {
        let meet = |a: usize, b: usize| {
            boxes[a][0] < boxes[b][2] && boxes[b][0] < boxes[a][2] && boxes[a][1] < boxes[b][3] && boxes[b][1] < boxes[a][3]
        };
        let mut batch = vec![todo[0]];
        let mut waits: Vec<usize> = Vec::new();
        for &n in todo.iter().skip(1).take(6 * size) {
            if batch.len() >= size {
                break;
            }
            // a follower waits for the member it follows
            if self.leader[n].is_some_and(|(m, _)| batch.contains(&m) || waits.contains(&m)) {
                waits.push(n);
                continue;
            }
            if batch.iter().filter(|&&b| meet(b, n)).count() <= crowd
                && batch.iter().all(|&b| self.partner[n] != Some(b) && !foes.contains(&(b.min(n), b.max(n))))
            {
                batch.push(n);
            } else {
                waits.push(n);
            }
        }
        batch
    }

    /// nets with copper around the conflicts that are not in trouble themselves
    fn nets_near(cf: &[(usize, usize, usize, usize)], d: &[usize], routes: &[Route]) -> Vec<usize> {
        let mut spots: Vec<[f64; 2]> = Vec::new();
        for &(a, i, b, j) in cf {
            for (n, k) in [(a, i), (b, j)] {
                if k < routes[n].segs.len() {
                    let sg = &routes[n].segs[k];
                    spots.push(mul(add(sg.a, sg.b), 0.5));
                    spots.push(sg.a);
                    spots.push(sg.b);
                }
            }
        }
        let r = 2.0;
        (0..routes.len())
            .filter(|&n| {
                !d.contains(&n)
                    && routes[n].segs.iter().any(|sg| spots.iter().any(|p| dist_pt_seg(p[0], p[1], sg.a[0], sg.a[1], sg.b[0], sg.b[1]) < r))
            })
            .collect()
    }

    /// no clean solution: route conflicting nets again with other copper as a hard obstacle
    fn route_strict(&mut self, nego: &mut Negotiated, routes: &mut Vec<Route>) {
        let nn = routes.len();
        // one net of each conflict is enough: the ones in most conflicts go, the others keep their copper
        if let (Some((k, r, d)), true) = (nego.best_round.take(), nego.rounds > 0) {
            if k < nego.dirty.len() {
                *routes = r;
                nego.dirty = d;
            }
        }
        let bad: Vec<usize> = if nego.rounds == 0 {
            nego.order.clone()
        } else {
            let mut out: Vec<usize> = (0..nn).filter(|&n| nego.dirty.contains(&n) && !routes[n].unrouted.is_empty()).collect();
            self.add_conflicting(&mut out, routes);
            let pm: Vec<usize> = out.iter().filter_map(|&n| self.partner[n]).collect();
            out.extend(pm);
            out.sort_unstable();
            out.dedup();
            out
        };
        if self.inp.verbose {
            eprintln!("strict phase: {} nets routed again", bad.len());
        }
        for &n in &bad {
            routes[n] = Route::default();
        }
        for &n in &nego.order {
            if bad.contains(&n) {
                let r = if self.halted() { self.ripped(n) } else { self.route_one(n, routes, nego.pf, true) };
                routes[n] = r;
            }
        }
        nego.conflicts = self.conflicts(routes).len();
    }

    /// add nets to `out` until no two others are in conflict, the ones in most conflicts first
    fn add_conflicting(&self, out: &mut Vec<usize>, routes: &[Route]) {
        let nn = routes.len();
        let mut foes: Vec<FxSet<usize>> = vec![FxSet::default(); nn];
        for (a, _, b, j) in self.conflicts(routes) {
            if j == usize::MAX - 1 || a == b {
                out.push(a);
            } else {
                foes[a].insert(b);
                foes[b].insert(a);
            }
        }
        loop {
            let left = |n: usize| if out.contains(&n) { 0 } else { foes[n].iter().filter(|m| !out.contains(m)).count() };
            match (0..nn).map(|n| (left(n), std::cmp::Reverse(n))).max() {
                Some((c, std::cmp::Reverse(n))) if c > 0 => out.push(n),
                _ => break,
            }
        }
    }

    /// stopped in the middle of the negotiation: nets in conflict lose their copper, nets not routed yet count as open
    fn lift_conflicts(&self, order: &[usize], routes: &mut [Route]) {
        let mut out = Vec::new();
        self.add_conflicting(&mut out, routes);
        for &n in order {
            if out.contains(&n) || (routes[n].segs.is_empty() && routes[n].vias.is_empty()) {
                routes[n] = self.ripped(n);
            }
        }
    }

    /// Chained rip-up. `repair` accepts a move only when it helps at once; in a dense field the way out often needs a
    /// row of moves that each open as many pads as they close. Here the open net takes the cheapest way through
    /// other nets' copper, every net in that way is taken out and waits its turn, and the contested cells get dearer,
    /// so the nets spread out instead of swapping places. The copper is legal after every step.
    fn chain(&mut self, order: &[usize], routes: &mut Vec<Route>) {
        use std::collections::VecDeque;
        if !self.conflicts(routes).is_empty() {
            return;
        }
        let live = |me: &Self, r: &[Route]| -> usize { r.iter().enumerate().map(|(n, x)| me.open_live(n, x)).sum() };
        let mut queue: VecDeque<usize> = order.iter().copied().filter(|&n| self.open_live(n, &routes[n]) > 0).collect();
        let start = live(self, routes);
        let mut best = (start, routes.to_vec());
        let mut cur = routes.to_vec();
        let (mut steps, mut back, mut gained) = (0, 0, 0);
        let t0 = self.elapsed();
        let mut tries = vec![0usize; cur.len()]; // turns in a row that left the net open
        let (mut duel, mut rounds) = ((usize::MAX, usize::MAX), 0); // two nets that only rip each other, and for how long
        while steps < self.inp.chain && !self.halted() {
            if self.inp.chain_stall > 0 && steps - gained >= self.inp.chain_stall {
                self.stats.chain_end = "stall";
                break;
            }
            if self.inp.chain_time > 0.0 && self.elapsed() - t0 > self.inp.chain_time {
                self.stats.chain_end = "time";
                break;
            }
            let Some(f) = queue.pop_front() else {
                // nothing waits, but some net gave up: start over from the best state with what was learned
                back += 1;
                if back > CHAIN_BACK || best.0 == 0 {
                    break;
                }
                cur = best.1.clone();
                queue = order.iter().copied().filter(|&n| self.open_live(n, &cur[n]) > 0).collect();
                if queue.is_empty() {
                    break; // what is open is not among the nets of this run
                }
                let k = back % queue.len();
                queue.rotate_left(k);
                tries.fill(0);
                continue;
            };
            steps += 1;
            let mut tmp = cur.clone();
            tmp[f] = if cur[f].segs.is_empty() || self.partner[f].is_some() || !self.rules_of[f].is_empty() {
                self.route_one(f, &cur, CHAIN_PRICE, false)
            } else {
                self.route_rest(f, &cur, CHAIN_PRICE, false)
            };
            self.remove_stubs(&mut tmp, Some(f));
            let rest = self.open_live(f, &tmp[f]);
            if !self.split_terms(f, &tmp[f]).is_empty() || (rest > 0 && !cur[f].segs.is_empty()) {
                // a kept piece only grazes a pad (that does not count as joined), or the kept pieces do not all meet:
                // the net is routed as a whole
                let whole = self.route_one(f, &cur, CHAIN_PRICE, false);
                if !self.split_terms(f, &tmp[f]).is_empty() || self.open_live(f, &whole) < rest {
                    tmp[f] = whole;
                }
            }
            let mut out: Vec<usize> = Vec::new();
            let mut cut: FxSet<(usize, bool, usize)> = FxSet::default();
            let mut fixed = false;
            let mut at = None; // where this net meets the others
            for (a, i, b, j) in self.conflicts_with(&tmp, Some(f)) {
                if j == usize::MAX - 1 {
                    fixed |= a == f;
                    continue;
                }
                let (mine, other, theirs) = if a == f { (i, b, j) } else { (j, a, i) };
                self.bump_contest(&tmp[f], mine, &tmp[other], theirs);
                at = at.or_else(|| tmp[f].segs.get(mine).map(|s| mul(add(s.a, s.b), 0.5))).or_else(|| tmp[f].vias.first().copied());
                if theirs == usize::MAX {
                    // a via conflict does not say which via: all of them near this copper
                    let hits = self.vias_near(&tmp[other], &tmp[f], mine);
                    cut.extend(hits.into_iter().map(|v| (other, true, v)));
                } else {
                    cut.insert((other, false, theirs));
                }
                if !out.contains(&other) {
                    out.push(other);
                }
            }
            if self.inp.verbose {
                let nm: Vec<&str> = out.iter().map(|&b| self.inp.nets[b].name.as_str()).collect();
                eprintln!(
                    "chain {steps} [{:.1} s] {} rips {nm:?}{}",
                    self.elapsed(),
                    self.inp.nets[f].name,
                    if fixed { " FIXED" } else { "" }
                );
            }
            if fixed {
                // the smoothed way touches something fixed: another turn, with the others moved meanwhile
                queue.push_back(f);
                continue;
            }
            let meets = if out.len() == 1 { (f.min(out[0]), f.max(out[0])) } else { (usize::MAX, usize::MAX) };
            rounds = if out.len() == 1 && meets == duel { rounds + 1 } else { 0 };
            duel = meets;
            if let (true, Some(c)) = (rounds >= CHAIN_DUEL, at) {
                // the two only throw each other out: everything around the spot gives way and is laid again after them
                rounds = 0;
                for (b, rt) in tmp.iter().enumerate().filter(|(b, _)| *b != f) {
                    let n0 = cut.len();
                    cut.extend(
                        rt.segs
                            .iter()
                            .enumerate()
                            .filter(|(_, s)| dist_pt_seg(c[0], c[1], s.a[0], s.a[1], s.b[0], s.b[1]) < CHAIN_AREA)
                            .map(|(k, _)| (b, false, k)),
                    );
                    cut.extend(rt.vias.iter().enumerate().filter(|(_, v)| norm(sub(**v, c)) < CHAIN_AREA).map(|(k, _)| (b, true, k)));
                    if cut.len() > n0 && !out.contains(&b) {
                        out.push(b);
                    }
                }
            }
            for b in out.clone() {
                // the members of a pair, or of a bundle, follow each other's copper
                for m in self.partner[b].into_iter().chain((0..cur.len()).filter(|&m| self.leader[m].is_some_and(|l| l.0 == b))) {
                    if m != f && !out.contains(&m) {
                        out.push(m);
                    }
                }
            }
            for &b in &out {
                tmp[b] = if self.terms[b].len() > CHAIN_WHOLE && self.partner[b].is_none() && self.rules_of[b].is_empty() {
                    // a net with many pads loses only the pieces in the way
                    let mut left = Route::default();
                    left.segs
                        .extend(tmp[b].segs.iter().enumerate().filter(|(k, _)| !cut.contains(&(b, false, *k))).map(|(_, s)| s.clone()));
                    left.vias.extend(tmp[b].vias.iter().enumerate().filter(|(k, _)| !cut.contains(&(b, true, *k))).map(|(_, v)| *v));
                    self.pieces(b, left).0
                } else {
                    self.ripped(b)
                };
                if !queue.contains(&b) {
                    queue.push_back(b);
                }
            }
            cur = tmp;
            let open = live(self, &cur);
            if self.open_live(f, &cur[f]) == 0 {
                tries[f] = 0;
            } else if tries[f] < CHAIN_TRIES {
                // not all of it found a way: another turn, with the others moved meanwhile
                tries[f] += 1;
                queue.push_back(f);
            }
            if self.inp.progress && steps % 50 == 0 {
                eprintln!("[{:7.1} s] chain {steps}: {open} pads open, {} nets waiting, best {}", self.elapsed(), queue.len(), best.0);
            }
            if open < best.0 {
                best = (open, cur.clone());
                back = 0;
                gained = steps;
                if open == 0 {
                    break;
                }
            } else if open > best.0 + CHAIN_DRIFT {
                // too far off: back to the best state, with what was learned about the contested cells and another
                // net first
                back += 1;
                cur = best.1.clone();
                queue = order.iter().copied().filter(|&n| self.open_live(n, &cur[n]) > 0).collect();
                let k = back % queue.len().max(1);
                queue.rotate_left(k);
                tries.fill(0);
            }
        }
        self.stats.chain_steps += steps;
        self.stats.chain_gain += start - best.0;
        if self.inp.verbose && start > 0 {
            eprintln!("chained rip-up: {steps} nets routed again, open pads {start} -> {}", best.0);
        }
        *routes = best.1;
    }

    /// Vias of `b` too close to copper `i` of `a` (all of them when `a`'s own item is a via)
    fn vias_near(&self, b: &Route, a: &Route, i: usize) -> Vec<usize> {
        (0..b.vias.len())
            .filter(|&k| {
                let v = b.vias[k];
                match a.segs.get(i) {
                    Some(s) => dist_pt_seg(v[0], v[1], s.a[0], s.a[1], s.b[0], s.b[1]) < self.reach,
                    None => a.vias.iter().any(|u| norm(sub(*u, v)) < 2.0 * self.reach),
                }
            })
            .collect()
    }

    /// What is left of a net after a cut: copper that still holds a pad stays, loose copper goes. Returns the net's
    /// route and its terminals with the copper as part of them, numbered as if
    /// `left` stood at the end of `inp.fixed`.
    fn pieces(&mut self, n: usize, left: Route) -> (Route, Vec<Terminal>) {
        let (s0, v0) = (self.inp.fixed.segments.len(), self.inp.fixed.vias.len());
        let (vd, vdr) = (self.vdia(n), self.vdrill(n));
        for g in &left.segs {
            self.fsegs_of[n].push(self.inp.fixed.segments.len());
            self.inp.fixed.segments.push(FixedSeg { net: n as i64, layer: g.l, width: g.w, a: g.a, b: g.b, join: None });
        }
        for v in &left.vias {
            self.fvias_of[n].push(self.inp.fixed.vias.len());
            self.inp.fixed.vias.push(FixedVia { net: n as i64, x: v[0], y: v[1], dia: vd, drill: vdr, layers: Vec::new(), join: None });
        }
        let mut terms = self.build_terms(n);
        self.fsegs_of[n].retain(|&i| i < s0);
        self.fvias_of[n].retain(|&i| i < v0);
        terms.retain(|t| !t.pads.is_empty() || t.fsegs.iter().any(|&i| i < s0) || t.fvias.iter().any(|&i| i < v0));
        let wn = self.inp.nets[n].width;
        let mut rt = Route::default();
        for t in &mut terms {
            // a piece with full-width copper is joined at full width
            t.width = t.fsegs.iter().map(|&i| self.inp.fixed.segments[i].width).fold(t.width, f64::max).min(wn);
            rt.segs.extend(t.fsegs.iter().filter(|&&i| i >= s0).map(|&i| left.segs[i - s0].clone()));
            rt.vias.extend(t.fvias.iter().filter(|&&i| i >= v0).map(|&i| left.vias[i - v0]));
        }
        // open is every pad outside the piece with the most pads
        let main = (0..terms.len()).max_by_key(|&k| (self.terms_in(n, &terms[k]).len(), std::cmp::Reverse(k)));
        rt.unrouted = (0..terms.len()).filter(|&k| Some(k) != main).flat_map(|k| self.terms_in(n, &terms[k])).collect();
        self.inp.fixed.segments.truncate(s0);
        self.inp.fixed.vias.truncate(v0);
        (rt, terms)
    }

    /// the net's own terminals inside a piece (terminal with kept copper)
    fn terms_in(&self, n: usize, piece: &Terminal) -> Vec<usize> {
        let inside = |t: &Terminal| match (t.pads.first(), t.fsegs.first(), t.fvias.first()) {
            (Some(p), _, _) => piece.pads.contains(p),
            (_, Some(s), _) => piece.fsegs.contains(s),
            (_, _, Some(v)) => piece.fvias.contains(v),
            _ => false,
        };
        (0..self.terms[n].len()).filter(|&k| inside(&self.terms[n][k])).collect()
    }

    /// Join the pieces of net n: its copper in `routes` stays and counts as part of the terminals
    fn route_rest(&mut self, n: usize, routes: &[Route], pf: f32, strict: bool) -> Route {
        // the obstacle rasters are built before the kept copper is put among the fixed things
        self.prep(&[n], routes);
        let (kept, terms) = self.pieces(n, routes[n].clone());
        let (s0, v0) = (self.inp.fixed.segments.len(), self.inp.fixed.vias.len());
        // `pieces` numbered the copper of the uncut route: the same list goes back for the search
        let (vd, vdr) = (self.vdia(n), self.vdrill(n));
        self.inp.fixed.segments.extend(routes[n].segs.iter().map(|g| FixedSeg {
            net: n as i64,
            layer: g.l,
            width: g.w,
            a: g.a,
            b: g.b,
            join: None,
        }));
        self.inp.fixed.vias.extend(routes[n].vias.iter().map(|v| FixedVia {
            net: n as i64,
            x: v[0],
            y: v[1],
            dia: vd,
            drill: vdr,
            layers: Vec::new(),
            join: None,
        }));
        let own = std::mem::replace(&mut self.terms[n], terms);
        let dead = self.dead[n].take();
        let mut rt = self.route_one(n, routes, pf, strict);
        let terms = std::mem::replace(&mut self.terms[n], own);
        self.dead[n] = dead;
        self.inp.fixed.segments.truncate(s0);
        self.inp.fixed.vias.truncate(v0);
        rt.unrouted = rt.unrouted.iter().flat_map(|&t| self.terms_in(n, &terms[t])).collect();
        rt.segs.extend(kept.segs);
        rt.vias.extend(kept.vias);
        // the way into a kept piece can repeat a bit of it, once more in every turn of the net
        rt.drop_doubles();
        rt
    }

    /// a net without copper: every pad but the first is open
    fn ripped(&self, n: usize) -> Route {
        Route { unrouted: (1..self.terms[n].len()).collect(), ..Route::default() }
    }

    /// make the cells dearer where net copper `a` (segment or via) meets copper `b` of another net
    fn bump_contest(&mut self, a: &Route, i: usize, b: &Route, j: usize) {
        let near = |p: [f64; 2]| match b.segs.get(j) {
            Some(s) => dist_pt_seg(p[0], p[1], s.a[0], s.a[1], s.b[0], s.b[1]) < self.reach,
            None => true,
        };
        let mut hit: Vec<usize> = Vec::new();
        match a.segs.get(i) {
            Some(s) => {
                let steps = (seg_len(s) / self.g).ceil().max(1.0) as usize;
                for t in 0..=steps {
                    let f = t as f64 / steps as f64;
                    let p = [s.a[0] + f * (s.b[0] - s.a[0]), s.a[1] + f * (s.b[1] - s.a[1])];
                    if let (true, Some(c)) = (near(p), self.cell(p[0], p[1])) {
                        hit.push(s.l * self.nx * self.ny + c);
                    }
                }
            }
            // a via: the copper of the other net makes room next time
            None => {
                if let Some(s) = b.segs.get(j) {
                    for p in [s.a, s.b, mul(add(s.a, s.b), 0.5)] {
                        if let Some(c) = self.cell(p[0], p[1]) {
                            hit.push(s.l * self.nx * self.ny + c);
                        }
                    }
                }
            }
        }
        hit.sort_unstable();
        hit.dedup();
        for k in hit {
            self.hist[k] += CHAIN_BUMP;
        }
    }

    /// repair: a net with pads left finds its wish path (other copper only a cost);
    /// the nets in its way (at most k) are shoved sideways (critical nets, or when rip-up is off) or ripped up
    /// (shove failed, or ordinary nets). The failed net is routed first, then the ripped ones. Kept only if
    /// fewer pads stay unconnected and the copper is legal.
    fn repair(&mut self, order: &[usize], routes: &mut Vec<Route>, pf: f32) {
        for _pass in 0..2 {
            let failed: Vec<usize> = order.iter().copied().filter(|&n| self.open_live(n, &routes[n]) > 0).collect();
            if failed.is_empty() {
                break;
            }
            for f in failed {
                if self.halted() {
                    return;
                }
                self.free_way(f, order, routes, pf);
            }
        }
    }

    /// one repair attempt for net f
    fn free_way(&mut self, f: usize, order: &[usize], routes: &mut Vec<Route>, pf: f32) {
        let nn = routes.len();
        let before: usize = routes.iter().map(|r| r.unrouted.len()).sum();
        let wish = self.route_one(f, routes, 1.0, false);
        if !wish.unrouted.is_empty() && wish.unrouted.len() >= routes[f].unrouted.len() {
            if self.inp.verbose {
                eprintln!("net {}: blocked by fixed copper (pads, keep-outs, edge), no rip-up or shove helps", self.inp.nets[f].name);
            }
            return;
        }
        let mut tmp = routes.to_vec();
        tmp[f] = wish.clone();
        let mut per: std::collections::HashMap<usize, Vec<usize>> = std::collections::HashMap::new();
        for (a, i, b, j) in self.conflicts(&tmp) {
            if j == usize::MAX - 1 {
                continue;
            }
            if a == f && b != f {
                per.entry(b).or_default().push(j);
            } else if b == f && a != f {
                per.entry(a).or_default().push(i);
            }
        }
        let mut blockers: Vec<(usize, Vec<usize>)> = per.into_iter().collect();
        blockers.sort_by(|x, y| y.1.len().cmp(&x.1.len()).then(x.0.cmp(&y.0)));
        blockers.truncate(RIPUP_K);
        if blockers.is_empty() {
            return;
        }
        let saved = routes.to_vec();
        let (mut ripped, mut shoved): (Vec<usize>, Vec<usize>) = (Vec::new(), Vec::new());
        for (b, segs) in &blockers {
            let b = *b;
            let shove_first = self.inp.shove && self.inp.nets[b].shovable && (self.inp.nets[b].critical || !self.inp.ripup);
            let mut done = false;
            if shove_first {
                let mut js = segs.clone();
                js.sort();
                js.dedup();
                let mut cur = routes.to_vec();
                let mut ok = true;
                for &j in &js {
                    match self.shove_seg(&cur, b, j, &wish.segs, f, 0) {
                        Some(nr) => cur = nr,
                        None => {
                            ok = false;
                            break;
                        }
                    }
                }
                if ok {
                    *routes = cur;
                    shoved.push(b);
                    done = true;
                }
            }
            if !done && self.inp.ripup {
                routes[b] = Route::default();
                ripped.push(b);
                for pm in self.partner[b].into_iter().chain((0..nn).filter(|&m| self.leader[m].is_some_and(|l| l.0 == b))) {
                    if !ripped.contains(&pm) && pm != f {
                        routes[pm] = Route::default();
                        ripped.push(pm);
                    }
                }
            }
        }
        routes[f] = Route::default();
        let r = self.route_one(f, routes, pf, true);
        routes[f] = r;
        for &n in order {
            if ripped.contains(&n) {
                let r = self.route_one(n, routes, pf, true);
                routes[n] = r;
            }
        }
        let after: usize = routes.iter().map(|r| r.unrouted.len()).sum();
        let ok = after < before && self.conflicts(routes).is_empty();
        if self.inp.verbose {
            let nm = |v: &Vec<usize>| v.iter().map(|&b| self.inp.nets[b].name.clone()).collect::<Vec<_>>();
            eprintln!(
                "ripped {:?} shoved {:?} to free net {}: unrouted pads {} -> {} ({})",
                nm(&ripped),
                nm(&shoved),
                self.inp.nets[f].name,
                before,
                after,
                if ok { "kept" } else { "undone" }
            );
        }
        if ok {
            self.stats.ripups_kept += ripped.len();
            self.stats.shoves += shoved.len();
        } else {
            self.stats.ripups_undone += ripped.len();
            *routes = saved;
            if self.inp.ripup {
                self.area_ripup(f, order, routes, pf);
            }
        }
    }

    /// bundles that still cross: route the whole bundle once more against the finished rest, forwards and
    /// backwards; kept only when it crosses less, leaves nothing more open and is legal
    fn uncross_bundles(&mut self, routes: &mut Vec<Route>, pf: f32, legal: usize) {
        for bi in 0..self.bundles.len() {
            let b = self.bundles[bi].clone();
            let (x0, _) = self.bundle_crossings(&b, routes);
            if x0 == 0 {
                continue;
            }
            let open = |r: &[Route]| r.iter().map(|x| x.unrouted.len()).sum::<usize>();
            let gap = b.iter().find_map(|&n| self.leader[n]).map_or(0.0, |l| l.1);
            let keep = self.leader.clone();
            let mut best = (x0, routes.to_vec());
            for rev in [false, true] {
                let seq: Vec<usize> = if rev { b.iter().rev().copied().collect() } else { b.clone() };
                let mut cur = routes.to_vec();
                for &n in &seq {
                    cur[n] = Route::default();
                }
                for (k, &n) in seq.iter().enumerate() {
                    self.leader[n] = if k > 0 { Some((seq[k - 1], gap)) } else { None };
                }
                for &n in &seq {
                    let r = self.route_one(n, &cur, pf, true);
                    cur[n] = r;
                }
                let x = self.bundle_crossings(&b, &cur).0;
                if x < best.0 && open(&cur) <= open(routes) && self.conflicts(&cur).len() <= legal {
                    best = (x, cur);
                }
            }
            self.leader = keep;
            if self.inp.verbose {
                eprintln!("bundle of {} from {}: crossings {x0} -> {}", self.inp.nets[b[0]].name, b.len(), best.0);
            }
            *routes = best.1;
        }
    }

    /// broadside, last resort: a net still running on top of another for more than max_run is routed again with
    /// every such cell closed; where that fails it stays open and is reported
    fn end_broadside(&mut self, routes: &mut [Route], pf: f32, max_run: f64) {
        for _ in 0..routes.len() {
            let Some(bad) = self.broad_runs(routes, None).into_iter().find(|r| r.2 > max_run) else { break };
            let len = |n: usize| routes[n].segs.iter().map(seg_len).sum::<f64>();
            let mut who: Vec<usize> = bad.3.iter().flat_map(|c| [c.0, c.2]).collect();
            who.sort_unstable();
            who.dedup();
            let n = who.into_iter().min_by(|&x, &y| len(x).partial_cmp(&len(y)).unwrap()).unwrap();
            self.broad_hard = true;
            let r = self.route_one(n, routes, pf, true);
            self.broad_hard = false;
            routes[n] = r;
        }
    }
}
