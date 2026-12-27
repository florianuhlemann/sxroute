//! From the finished routes to the JSON output; pin swapping, which routes the board again.

use crate::board::*;
use crate::geom::*;
use crate::input::*;

impl Router {
    /// Pin swapping: new places from the first routing, then everything once more; the better of the two stays.
    /// `text` is the input. -> (net, pad it had, pad it has now)
    pub(crate) fn swap_pins(
        &mut self,
        text: &str,
        routes: &mut Vec<Route>,
        conflicts: &mut usize,
        iterations: &mut usize,
    ) -> Vec<(usize, usize, usize)> {
        let via = self.inp.via.as_ref().map_or(0.0, |v| v.cost);
        let score = |rs: &[Route], c: usize| {
            (
                rs.iter().map(|x| x.unrouted.len()).sum::<usize>() + c,
                rs.iter().map(|x| x.segs.iter().map(seg_len).sum::<f64>() + via * x.vias.len() as f64).sum::<f64>(),
            )
        };
        // which pad's net stands on each pad now
        let mut from: Vec<usize> = (0..self.inp.pads.len()).collect();
        let org: Vec<i64> = self.inp.pads.iter().map(|p| if p.net < 0 { p.net } else { self.input_net[p.net as usize] as i64 }).collect();
        // by the routed ways out of the group, by the straight distance to the other pads, and by the ways once more
        for by_route in [true, false, true] {
            let sw = self.swaps(routes, by_route);
            if sw.is_empty() || self.halted() {
                continue;
            }
            let mut from2 = from.clone();
            for &(a, b) in &sw {
                from2[b] = from[a];
            }
            let mut inp2: Input = serde_json::from_str(text).expect("input JSON");
            for (p, q) in inp2.pads.iter_mut().zip(&from2) {
                p.net = org[*q];
            }
            // one router at a time in memory
            self.scratch = Vec::new();
            self.tkeys = Vec::new();
            self.vkeys = Vec::new();
            let mut r2 = Router::new(inp2);
            let (routes2, conflicts2, it2) = r2.run();
            let (a, b) = (score(routes, *conflicts), score(&routes2, conflicts2));
            if self.inp.verbose {
                eprintln!(
                    "pin swap: {} pins changed, open + conflicts {} -> {}, length + vias {:.1} -> {:.1} ({})",
                    sw.len(),
                    a.0,
                    b.0,
                    a.1,
                    b.1,
                    if b < a { "kept" } else { "undone" }
                );
            }
            if b < a {
                (*self, *routes, *conflicts, *iterations, from) = (r2, routes2, conflicts2, it2, from2);
            }
        }
        from.iter().enumerate().filter(|(p, &q)| *p != q && org[q] >= 0).map(|(p, &q)| (org[q] as usize, q, p)).collect()
    }

    /// everything the caller gets; conflicts, iterations and time are filled in by main
    pub(crate) fn output(
        &mut self,
        routes: &[Route],
        pairs: Vec<PairOut>,
        lengths: Vec<LengthOut>,
        swaps: &[(usize, usize, usize)],
    ) -> Output {
        let mut tr = self.trouble.clone();
        for (n, rt) in routes.iter().enumerate() {
            tr[n] += 10 * rt.unrouted.len();
        }
        let trouble = tr.iter().enumerate().filter(|(_, &t)| t > 0).map(|(n, &t)| (self.inp.nets[n].name.clone(), t)).collect();
        let mut layer_dir_share = Vec::new();
        for l in 0..self.nl {
            if !self.has_dir(l) {
                continue;
            }
            let h = self.inp.layer_dir[l] == "h";
            let (mut tot, mut good) = (0.0, 0.0);
            for rt in routes {
                for sg in rt.segs.iter().filter(|s| s.l == l) {
                    let (dx, dy) = ((sg.b[0] - sg.a[0]).abs(), (sg.b[1] - sg.a[1]).abs());
                    tot += norm(sub(sg.b, sg.a));
                    if (h && dy < 1e-6) || (!h && dx < 1e-6) {
                        good += norm(sub(sg.b, sg.a));
                    }
                }
            }
            layer_dir_share.push((self.inp.layers[l].clone(), self.inp.layer_dir[l].clone(), if tot > 0.0 { good / tot } else { 1.0 }));
        }
        let mut out = Output {
            version: env!("SXROUTE_VERSION"),
            segments: vec![],
            vias: vec![],
            unrouted: vec![],
            unrouted_copper: vec![],
            conflicts: 0,
            length: 0.0,
            iterations: 0,
            millis: 0,
            pairs,
            stats: self.stats.clone(),
            trouble,
            layer_dir_share,
            fanout_failed: vec![],
            broadside: vec![],
            bundles: vec![],
            lengths: vec![],
            rules: self.rule_report(routes),
            stitch_failed: self.stitch_failed.clone(),
            closed_by: self.closed_by(routes),
            blocked_by: vec![],
            congestion: None,
            swaps: vec![],
        };
        for (n, rt) in routes.iter().enumerate() {
            let ns = &self.inp.nets[n];
            for sg in &rt.segs {
                out.length += ((sg.b[0] - sg.a[0]).powi(2) + (sg.b[1] - sg.a[1]).powi(2)).sqrt();
                out.segments.push(SegOut { net: ns.name.clone(), layer: self.inp.layers[sg.l].clone(), width: sg.w, a: sg.a, b: sg.b });
            }
            for p in &rt.vias {
                out.vias.push(ViaOut { net: ns.name.clone(), x: p[0], y: p[1], dia: self.vdia(n), drill: self.vdrill(n) });
            }
            for &t in &rt.unrouted {
                let tm = &self.terms[n][t];
                match tm.targets.first().or(tm.pads.first()) {
                    Some(&p) => out.unrouted.push((ns.name.clone(), p)),
                    None => out.unrouted_copper.push((ns.name.clone(), self.term_pos(n, t))),
                }
            }
        }
        // fan-out stubs and vias made here are new copper too
        for f in &self.inp.fixed.segments[self.gen_seg0..] {
            out.length += norm(sub(f.b, f.a));
            out.segments.push(SegOut {
                net: self.inp.nets[f.net as usize].name.clone(),
                layer: self.inp.layers[f.layer].clone(),
                width: f.width,
                a: f.a,
                b: f.b,
            });
        }
        for v in &self.inp.fixed.vias[self.gen_via0..] {
            out.vias.push(ViaOut { net: self.inp.nets[v.net as usize].name.clone(), x: v.x, y: v.y, dia: v.dia, drill: v.drill });
        }
        out.fanout_failed = self.fanout_failed.iter().map(|&(n, p)| (self.inp.nets[n].name.clone(), p)).collect();
        out.broadside = self
            .broad_runs(routes, None)
            .into_iter()
            .filter(|x| x.2 >= 1.0)
            .map(|(a, b, run, _)| {
                let nm = |n: i64| self.inp.nets.get(n as usize).map_or("-".to_string(), |x| x.name.clone());
                (nm(a), nm(b), (run * 1000.0).round() / 1000.0)
            })
            .collect();
        out.broadside.sort_by(|a, b| b.2.partial_cmp(&a.2).unwrap().then_with(|| (&a.0, &a.1).cmp(&(&b.0, &b.1))));
        for b in &self.bundles {
            let (crossings, same_layer) = self.bundle_crossings(b, routes);
            out.bundles.push(BundleOut { nets: b.iter().map(|&n| self.inp.nets[n].name.clone()).collect(), crossings, same_layer });
        }
        out.lengths = lengths;
        out.swaps = swaps.iter().map(|&(n, a, b)| (self.inp.nets[n].name.clone(), a, b)).collect();
        if self.inp.diagnostics {
            out.blocked_by = self.blockers(routes);
            out.congestion = Some(self.congestion());
        }
        out
    }
}
