//! Obstacle rasters: which cells a piece of copper blocks, kept up to date per rule key.

use crate::board::*;
use crate::geom::*;
use crate::raster::*;
use crate::util::*;

impl Router {
    /// visit the cells whose centre lies within r of the shape given by dist()
    pub(crate) fn stamp_area<F: Fn(f64, f64) -> f64, G: FnMut(usize)>(&self, bb: [f64; 4], r: f64, dist: F, mut set: G) {
        if bb[2] + r < self.x0 || bb[3] + r < self.y0 {
            return;
        }
        let i0 = (((bb[0] - r - self.x0) / self.g).floor().max(0.0)) as usize;
        let j0 = (((bb[1] - r - self.y0) / self.g).floor().max(0.0)) as usize;
        let i1 = ((((bb[2] + r - self.x0) / self.g).ceil()) as i64).clamp(0, self.nx as i64 - 1) as usize;
        let j1 = ((((bb[3] + r - self.y0) / self.g).ceil()) as i64).clamp(0, self.ny as i64 - 1) as usize;
        for j in j0..=j1 {
            for i in i0..=i1 {
                let (x, y) = (self.x0 + i as f64 * self.g, self.y0 + j as f64 * self.g);
                if dist(x, y) < r {
                    set(j * self.nx + i);
                }
            }
        }
    }

    /// visit once each cell inside the polygon or within r of its outline
    pub(crate) fn poly_cells(&self, p: &Poly, r: f64, f: &mut dyn FnMut(usize)) {
        if p.edges.is_empty() {
            return;
        }
        let bb = [p.bb[0] - r.max(0.0), p.bb[1] - r.max(0.0), p.bb[2] + r.max(0.0), p.bb[3] + r.max(0.0)];
        let (xe, ye) = (self.x0 + (self.nx - 1) as f64 * self.g, self.y0 + (self.ny - 1) as f64 * self.g);
        if bb[2] < self.x0 || bb[3] < self.y0 || bb[0] > xe || bb[1] > ye {
            return;
        }
        let i0 = (((bb[0] - self.x0) / self.g).floor().max(0.0)) as usize;
        let j0 = (((bb[1] - self.y0) / self.g).floor().max(0.0)) as usize;
        let i1 = ((((bb[2] - self.x0) / self.g).ceil()) as i64).clamp(0, self.nx as i64 - 1) as usize;
        let j1 = ((((bb[3] - self.y0) / self.g).ceil()) as i64).clamp(0, self.ny as i64 - 1) as usize;
        let (wi, wj) = (i1 - i0 + 1, j1 - j0 + 1);
        let mut bits = vec![0u64; (wi * wj).div_ceil(64)];
        let mut xs = Vec::new();
        for j in j0..=j1 {
            let y = self.y0 + j as f64 * self.g;
            p.crossings(y, &mut xs);
            xs.sort_by(|a, b| a.partial_cmp(b).unwrap());
            for pr in xs.chunks(2) {
                if pr.len() < 2 {
                    continue;
                }
                let ia = ((pr[0] - self.x0) / self.g).ceil().max(i0 as f64) as i64;
                let ib = ((pr[1] - self.x0) / self.g).floor().min(i1 as f64) as i64;
                for i in ia..=ib {
                    let k = (j - j0) * wi + (i as usize - i0);
                    bits[k >> 6] |= 1u64 << (k & 63);
                }
            }
        }
        if r > 0.0 {
            for &(a, b) in &p.edges {
                self.stamp_area(
                    seg_bb(a, b, 0.0),
                    r,
                    |x, y| dist_pt_seg(x, y, a[0], a[1], b[0], b[1]),
                    |c| {
                        let (i, j) = (c % self.nx, c / self.nx);
                        if i >= i0 && i <= i1 && j >= j0 && j <= j1 {
                            let k = (j - j0) * wi + (i - i0);
                            bits[k >> 6] |= 1u64 << (k & 63);
                        }
                    },
                );
            }
        }
        for (wd, &word) in bits.iter().enumerate() {
            let mut w = word;
            while w != 0 {
                let b = w.trailing_zeros() as usize;
                w &= w - 1;
                let k = wd * 64 + b;
                f((j0 + k / wi) * self.nx + i0 + k % wi);
            }
        }
    }

    // -------------------------------------------------------------- obstacle raster cache

    /// clearance of the copper a raster is made for from copper of net m, and the preferred one
    fn gap(&self, k: Key, m: i64) -> f64 {
        k.c.max(self.cls(m)).max(self.between(k.group, m))
    }

    fn pgap(&self, k: Key, m: i64) -> f64 {
        k.pc.max(self.pcls(m)).max(self.between(k.group, m))
    }

    pub(crate) fn static_items(&self) -> Vec<Item> {
        let mut v: Vec<Item> = (0..self.inp.pads.len()).map(Item::Pad).collect();
        v.extend((0..self.inp.fixed.segments.len()).map(Item::FSeg));
        v.extend((0..self.inp.fixed.vias.len()).map(Item::FVia));
        v.extend((0..self.polys.len()).map(Item::Poly));
        v
    }

    pub(crate) fn own_items(&self, n: usize) -> Vec<Item> {
        let mut v: Vec<Item> = self.all_pads[n].iter().map(|&i| Item::Pad(i)).collect();
        v.extend(self.fsegs_of[n].iter().map(|&i| Item::FSeg(i)));
        v.extend(self.fvias_of[n].iter().map(|&i| Item::FVia(i)));
        v.extend(self.zones_of[n].iter().map(|&i| Item::Poly(i)));
        v
    }

    /// Fixed copper gets no grid margin: it lies off the grid, and half a step more blocked the free member of a locked
    /// USB pair at the receptacle pins. The exact checks catch what the smaller margin lets through.
    pub(crate) fn stamp_static_t<F: FnMut(usize, usize, usize)>(&self, k: Key, it: Item, f_: &mut F) {
        let (w, mg) = (k.w, self.marg);
        match it {
            Item::Pad(i) => {
                let p = &self.inp.pads[i];
                let (rh, rp) = (self.gap(k, p.net) + w / 2.0 + mg, self.pgap(k, p.net) + w / 2.0 + mg);
                let bb = [p.x - p.hw, p.y - p.hh, p.x + p.hw, p.y + p.hh];
                for l in 0..self.nl {
                    if p.on(l) {
                        self.stamp_area(bb, rh, |x, y| p.dist(x, y), |cc| f_(l, cc, HARD));
                        self.stamp_area(bb, rp, |x, y| p.dist(x, y), |cc| f_(l, cc, NEAR));
                        if let Some(r) = self.hole_reach(i) {
                            self.stamp_area([p.x, p.y, p.x, p.y], r + w / 2.0 + mg, |x, y| (x - p.x).hypot(y - p.y), |cc| f_(l, cc, HARD));
                        }
                    }
                }
            }
            Item::FSeg(i) => {
                let f = &self.inp.fixed.segments[i];
                let l = f.layer;
                let rh = self.gap(k, f.net) + w / 2.0 + f.width / 2.0 - 1e-4;
                let rp = self.pgap(k, f.net) + w / 2.0 + f.width / 2.0 + mg;
                let bb = seg_bb(f.a, f.b, 0.0);
                let d = |x: f64, y: f64| dist_pt_seg(x, y, f.a[0], f.a[1], f.b[0], f.b[1]);
                self.stamp_area(bb, rh, d, |cc| f_(l, cc, HARD));
                self.stamp_area(bb, rp, d, |cc| f_(l, cc, NEAR));
            }
            Item::FVia(i) => {
                let v = &self.inp.fixed.vias[i];
                let m = self.fvia_mask(i);
                let rh = (self.gap(k, v.net) + v.dia / 2.0).max(self.inp.hole_copper + v.drill / 2.0) + w / 2.0 - 1e-4;
                let rp = self.pgap(k, v.net) + v.dia / 2.0 + w / 2.0 + mg;
                let d = |x: f64, y: f64| ((x - v.x).powi(2) + (y - v.y).powi(2)).sqrt();
                for l in 0..self.nl {
                    if m & (1u64 << l) != 0 {
                        self.stamp_area([v.x, v.y, v.x, v.y], rh, d, |cc| f_(l, cc, HARD));
                        self.stamp_area([v.x, v.y, v.x, v.y], rp.max(rh), d, |cc| f_(l, cc, NEAR));
                    }
                }
            }
            Item::Poly(i) => {
                let p = &self.polys[i];
                for l in 0..self.nl {
                    if !p.on(l) {
                        continue;
                    }
                    if p.zone {
                        let (rh, rp) = (self.gap(k, p.net) + w / 2.0 + mg, self.pgap(k, p.net) + w / 2.0 + mg);
                        self.poly_cells(p, rh, &mut |cc| f_(l, cc, HARD));
                        self.poly_cells(p, rp, &mut |cc| f_(l, cc, NEAR));
                    } else if p.tracks {
                        self.poly_cells(p, w / 2.0 + mg, &mut |cc| f_(l, cc, HARD));
                    }
                }
            }
        }
    }

    /// routed copper of net m into a track key: `soft` (minimum clearance) and/or `snear` (preferred clearance)
    pub(crate) fn stamp_route_t<F: FnMut(usize, usize, usize)>(&self, k: Key, m: usize, rt: &Route, soft: bool, near: bool, f_: &mut F) {
        let (w, mg) = (k.w, self.marg);
        for sg in &rt.segs {
            let bb = seg_bb(sg.a, sg.b, 0.0);
            let d = |x: f64, y: f64| dist_pt_seg(x, y, sg.a[0], sg.a[1], sg.b[0], sg.b[1]);
            let l = sg.l;
            if soft {
                let r = self.gap(k, m as i64) + w / 2.0 + sg.w / 2.0 + mg;
                self.stamp_area(bb, r, d, |cc| f_(l, cc, SOFT));
            }
            if near {
                let r = self.pgap(k, m as i64) + w / 2.0 + sg.w / 2.0 + mg;
                self.stamp_area(bb, r, d, |cc| f_(l, cc, SNEAR));
            }
        }
        if soft && self.inp.via.is_some() {
            let rv = (self.gap(k, m as i64) + self.vdia(m) / 2.0).max(self.inp.hole_copper + self.vdrill(m) / 2.0) + w / 2.0 + mg;
            for p in &rt.vias {
                for l in 0..self.nl {
                    self.stamp_area(
                        [p[0], p[1], p[0], p[1]],
                        rv,
                        |x, y| ((x - p[0]).powi(2) + (y - p[1]).powi(2)).sqrt(),
                        |cc| f_(l, cc, SOFT),
                    );
                }
            }
        }
    }

    pub(crate) fn build_tkey(&self, key: Key) -> TKey {
        let n = self.nx * self.ny * self.nl;
        let nc = self.nx * self.ny;
        let mut k = TKey { key, cells: vec![[0; 4]; n], stamped: vec![Route::default(); self.inp.nets.len()], used: 0, pinned: false };
        let re = self.inp.edge_clearance + key.w / 2.0 + self.marg;
        self.edge_cells(re, &mut |cc| {
            for l in 0..self.nl {
                bump(&mut k.cells[l * nc + cc][HARD], 1);
            }
        });
        for it in self.static_items() {
            self.stamp_static_t(key, it, &mut |l, cc, q| bump(&mut k.cells[l * nc + cc][q], 1));
        }
        k
    }

    /// cells closer than re to the board outline
    pub(crate) fn edge_cells(&self, re: f64, f: &mut dyn FnMut(usize)) {
        let [ox0, oy0, ox1, oy1] = self.inp.outline;
        for j in 0..self.ny {
            let y = self.y0 + j as f64 * self.g;
            if y - oy0 < re || oy1 - y < re {
                for i in 0..self.nx {
                    f(j * self.nx + i);
                }
                continue;
            }
            let mut il = 0;
            while il < self.nx && self.x0 + il as f64 * self.g - ox0 < re {
                f(j * self.nx + il);
                il += 1;
            }
            let mut ir = self.nx;
            while ir > il && ox1 - (self.x0 + (ir - 1) as f64 * self.g) < re {
                ir -= 1;
                f(j * self.nx + ir);
            }
        }
    }

    /// distance from the centre of pad i that copper of other nets must keep because of the pad's hole
    pub(crate) fn hole_reach(&self, i: usize) -> Option<f64> {
        let d = self.inp.pads[i].drill;
        (d > 0.0).then_some(self.inp.hole_copper + d / 2.0)
    }

    /// cells where a via with drill `vdr` would come too close to the hole of pad i
    pub(crate) fn stamp_pad_hole<F: FnMut(usize)>(&self, i: usize, vdr: f64, f_: &mut F) {
        let p = &self.inp.pads[i];
        if p.drill > 0.0 {
            let r = self.inp.hole_clearance + vdr / 2.0 + p.drill / 2.0 + self.marg;
            self.stamp_area([p.x, p.y, p.x, p.y], r, |x, y| (x - p.x).hypot(y - p.y), f_);
        }
    }

    pub(crate) fn stamp_static_v<F: FnMut(usize)>(&self, k: Key, it: Item, f_: &mut F) {
        let (vd, vdr, mg) = (k.w, k.drill, self.marg);
        match it {
            Item::Pad(i) => {
                let p = &self.inp.pads[i];
                let r = self.gap(k, p.net) + vd / 2.0 + mg;
                self.stamp_area([p.x - p.hw, p.y - p.hh, p.x + p.hw, p.y + p.hh], r, |x, y| p.dist(x, y), &mut *f_);
                if let Some(r) = self.hole_reach(i) {
                    self.stamp_area([p.x, p.y, p.x, p.y], r + vd / 2.0 + mg, |x, y| (x - p.x).hypot(y - p.y), &mut *f_);
                }
                self.stamp_pad_hole(i, vdr, f_);
            }
            Item::FSeg(i) => {
                let f = &self.inp.fixed.segments[i];
                let r = (self.gap(k, f.net) + vd / 2.0).max(self.inp.hole_copper + vdr / 2.0) + f.width / 2.0 - 1e-4;
                self.stamp_area(seg_bb(f.a, f.b, 0.0), r, |x, y| dist_pt_seg(x, y, f.a[0], f.a[1], f.b[0], f.b[1]), &mut *f_);
            }
            Item::FVia(i) => {
                let v = &self.inp.fixed.vias[i];
                let r = (self.gap(k, v.net) + vd / 2.0 + v.dia / 2.0).max(self.inp.hole_clearance + vdr / 2.0 + v.drill / 2.0) - 1e-4;
                self.stamp_area([v.x, v.y, v.x, v.y], r, |x, y| ((x - v.x).powi(2) + (y - v.y).powi(2)).sqrt(), &mut *f_);
            }
            Item::Poly(i) => {
                let p = &self.polys[i];
                if p.layers == 0 {
                    return;
                }
                if p.zone {
                    self.poly_cells(p, self.gap(k, p.net) + vd / 2.0 + mg, f_);
                } else if p.vias {
                    self.poly_cells(p, vd / 2.0 + mg, f_);
                }
            }
        }
    }

    pub(crate) fn stamp_route_v<F: FnMut(usize)>(&self, k: Key, m: usize, rt: &Route, f_: &mut F) {
        let (vd, vdr, mg) = (k.w, k.drill, self.marg);
        let cm = self.gap(k, m as i64);
        for sg in &rt.segs {
            let r = (cm + vd / 2.0).max(self.inp.hole_copper + vdr / 2.0) + sg.w / 2.0 + mg;
            self.stamp_area(seg_bb(sg.a, sg.b, 0.0), r, |x, y| dist_pt_seg(x, y, sg.a[0], sg.a[1], sg.b[0], sg.b[1]), &mut *f_);
        }
        let r2 = (cm + vd / 2.0 + self.vdia(m) / 2.0).max(self.inp.hole_clearance + vdr / 2.0 + self.vdrill(m) / 2.0) + mg;
        for p in &rt.vias {
            self.stamp_area([p[0], p[1], p[0], p[1]], r2, |x, y| ((x - p[0]).powi(2) + (y - p[1]).powi(2)).sqrt(), &mut *f_);
        }
    }

    pub(crate) fn build_vkey(&self, key: Key) -> VKey {
        let nc = self.nx * self.ny;
        let mut k = VKey { key, cells: vec![[0; 2]; nc], stamped: vec![Route::default(); self.inp.nets.len()], used: 0, pinned: false };
        self.edge_cells(self.inp.edge_clearance + key.w / 2.0 + self.marg, &mut |cc| bump(&mut k.cells[cc][VHARD], 1));
        for it in self.static_items() {
            self.stamp_static_v(key, it, &mut |cc| bump(&mut k.cells[cc][VHARD], 1));
        }
        k
    }

    pub(crate) fn key_bytes(&self) -> usize {
        self.tkeys.iter().filter(|k| !k.cells.is_empty()).count() * self.nx * self.ny * self.nl * 4
            + self.vkeys.iter().filter(|k| !k.cells.is_empty()).count() * self.nx * self.ny * 2
    }

    /// drop least recently used rasters (not in use) until `need` more bytes fit the budget
    pub(crate) fn evict(&mut self, need: usize) {
        while self.key_bytes() + need > self.key_budget {
            let t = self
                .tkeys
                .iter()
                .enumerate()
                .filter(|(_, k)| !k.pinned && !k.cells.is_empty())
                .min_by_key(|(_, k)| k.used)
                .map(|(i, k)| (i, k.used));
            let v = self
                .vkeys
                .iter()
                .enumerate()
                .filter(|(_, k)| !k.pinned && !k.cells.is_empty())
                .min_by_key(|(_, k)| k.used)
                .map(|(i, k)| (i, k.used));
            match (t, v) {
                (Some((i, ut)), Some((_, uv))) if ut <= uv => self.tkeys[i] = TKey { key: self.tkeys[i].key, ..Default::default() },
                (Some((i, _)), None) => self.tkeys[i] = TKey { key: self.tkeys[i].key, ..Default::default() },
                (_, Some((j, _))) => self.vkeys[j] = VKey { key: self.vkeys[j].key, ..Default::default() },
                (None, None) => break,
            }
        }
    }

    pub(crate) fn get_tkey(&mut self, key: Key) -> usize {
        self.clock += 1;
        let i = self.tkeys.iter().position(|k| k.key == key).unwrap_or_else(|| {
            self.tkeys.push(TKey { key, ..Default::default() });
            self.tkeys.len() - 1
        });
        if self.tkeys[i].cells.is_empty() {
            self.evict(self.nx * self.ny * self.nl * 4);
            self.tkeys[i] = self.build_tkey(key);
            self.stats.rasters_built += 1;
        }
        self.tkeys[i].used = self.clock;
        i
    }

    pub(crate) fn get_vkey(&mut self, key: Key) -> usize {
        self.clock += 1;
        let i = self.vkeys.iter().position(|k| k.key == key).unwrap_or_else(|| {
            self.vkeys.push(VKey { key, ..Default::default() });
            self.vkeys.len() - 1
        });
        if self.vkeys[i].cells.is_empty() {
            self.evict(self.nx * self.ny * 2);
            self.vkeys[i] = self.build_vkey(key);
            self.stats.rasters_built += 1;
        }
        self.vkeys[i].used = self.clock;
        i
    }

    /// the raster keys of net n: tracks of width w, and vias
    pub(crate) fn tkey_of(&self, n: usize, w: f64) -> Key {
        Key { c: self.inp.nets[n].clearance, pc: self.pcls(n as i64), w, drill: 0.0, group: self.group_of[n] }
    }

    pub(crate) fn vkey_of(&self, n: usize) -> Key {
        Key { c: self.inp.nets[n].clearance, pc: 0.0, w: self.vdia(n), drill: self.vdrill(n), group: self.group_of[n] }
    }

    /// bring the routed copper in a key up to date with `routes`
    pub(crate) fn sync_t(&mut self, ki: usize, routes: &[Route]) {
        let mut k = std::mem::take(&mut self.tkeys[ki]);
        let nc = self.nx * self.ny;
        let key = k.key;
        for m in 0..routes.len() {
            let tgt = &routes[m];
            if k.stamped[m].segs != tgt.segs || k.stamped[m].vias != tgt.vias {
                let old = std::mem::take(&mut k.stamped[m]);
                self.stamp_route_t(key, m, &old, true, true, &mut |l, cc, q| bump(&mut k.cells[l * nc + cc][q], -1));
                self.stamp_route_t(key, m, tgt, true, true, &mut |l, cc, q| bump(&mut k.cells[l * nc + cc][q], 1));
                k.stamped[m] = Route { segs: tgt.segs.clone(), vias: tgt.vias.clone(), unrouted: Vec::new() };
            }
        }
        self.tkeys[ki] = k;
    }

    pub(crate) fn sync_v(&mut self, vi: usize, routes: &[Route]) {
        let mut k = std::mem::take(&mut self.vkeys[vi]);
        let key = k.key;
        for m in 0..routes.len() {
            let tgt = &routes[m];
            if k.stamped[m].segs != tgt.segs || k.stamped[m].vias != tgt.vias {
                let old = std::mem::take(&mut k.stamped[m]);
                self.stamp_route_v(key, m, &old, &mut |cc| bump(&mut k.cells[cc][VSOFT], -1));
                self.stamp_route_v(key, m, tgt, &mut |cc| bump(&mut k.cells[cc][VSOFT], 1));
                k.stamped[m] = Route { segs: tgt.segs.clone(), vias: tgt.vias.clone(), unrouted: Vec::new() };
            }
        }
        self.vkeys[vi] = k;
    }

    /// net n's own view of a track key: its static copper and its old route taken out; a pair member also takes its
    /// partner's copper out of the preferred-clearance counter
    pub(crate) fn patch_t(&self, ki: usize, n: usize, p: &mut Patch<4>) {
        let k = &self.tkeys[ki];
        let nc = self.nx * self.ny;
        let key = k.key;
        p.reset(self.pg.count());
        let mut f = |l: usize, cc: usize, q: usize| bump(&mut p.at(&self.pg, &k.cells, nc, l, cc)[q], -1);
        for it in self.own_items(n) {
            self.stamp_static_t(key, it, &mut f);
        }
        self.stamp_route_t(key, n, &k.stamped[n], true, true, &mut f);
        for pm in self.partner[n].into_iter().chain(self.mates(n)) {
            self.stamp_route_t(key, pm, &k.stamped[pm], false, true, &mut f);
        }
    }

    pub(crate) fn mate_cells(&self, n: usize, routes: &[Route]) -> FxSet<u32> {
        let mut v: FxSet<u32> = FxSet::default();
        for m in self.mates(n) {
            for s in &routes[m].segs {
                self.stamp_area(
                    seg_bb(s.a, s.b, 0.0),
                    0.75 * self.g,
                    |x, y| dist_pt_seg(x, y, s.a[0], s.a[1], s.b[0], s.b[1]),
                    |c| {
                        v.insert(c as u32);
                    },
                );
            }
        }
        v
    }

    pub(crate) fn dir4(a: [f64; 2], b: [f64; 2]) -> usize {
        (((b[1] - a[1]).atan2(b[0] - a[0]) / std::f64::consts::FRAC_PI_4).round() as i64).rem_euclid(4) as usize
    }

    pub(crate) fn stamp_dir<F: FnMut(usize, usize, usize)>(&self, l: usize, w: f64, a: [f64; 2], b: [f64; 2], f: &mut F) {
        if !same(a, b) {
            let d = Self::dir4(a, b);
            self.stamp_area(seg_bb(a, b, 0.0), w / 2.0 + self.marg, |x, y| dist_pt_seg(x, y, a[0], a[1], b[0], b[1]), |c| f(l, c, d));
        }
    }

    pub(crate) fn sync_b(&mut self, routes: &[Route]) {
        let mut k = std::mem::take(&mut self.broad);
        let nc = self.nx * self.ny;
        if k.cells.is_empty() {
            k.cells = vec![[0; 4]; nc * self.nl];
            k.stamped = vec![Route::default(); routes.len()];
            for f in &self.inp.fixed.segments {
                self.stamp_dir(f.layer, f.width, f.a, f.b, &mut |l, c, q| bump(&mut k.cells[l * nc + c][q], 1));
            }
        }
        for m in 0..routes.len() {
            if k.stamped[m].segs != routes[m].segs {
                for (r, sign) in [(&k.stamped[m], -1i8), (&routes[m], 1)] {
                    for g in &r.segs {
                        self.stamp_dir(g.l, g.w, g.a, g.b, &mut |l, c, q| bump(&mut k.cells[l * nc + c][q], sign));
                    }
                }
                k.stamped[m] = routes[m].clone();
            }
        }
        self.broad = k;
    }

    pub(crate) fn patch_b(&self, n: usize, p: &mut Patch<4>) {
        let nc = self.nx * self.ny;
        p.reset(self.pg.count());
        let mut f = |l: usize, c: usize, q: usize| bump(&mut p.at(&self.pg, &self.broad.cells, nc, l, c)[q], -1);
        for &i in &self.fsegs_of[n] {
            let g = &self.inp.fixed.segments[i];
            self.stamp_dir(g.layer, g.width, g.a, g.b, &mut f);
        }
        for g in &self.broad.stamped[n].segs {
            self.stamp_dir(g.l, g.w, g.a, g.b, &mut f);
        }
    }

    pub(crate) fn patch_v(&self, vi: usize, n: usize, p: &mut Patch<2>) {
        let k = &self.vkeys[vi];
        let nc = self.nx * self.ny;
        let key = k.key;
        p.reset(self.pg.npx * self.pg.npy);
        for it in self.own_items(n) {
            self.stamp_static_v(key, it, &mut |cc| bump(&mut p.at(&self.pg, &k.cells, nc, 0, cc)[VHARD], -1));
        }
        self.stamp_route_v(key, n, &k.stamped[n], &mut |cc| bump(&mut p.at(&self.pg, &k.cells, nc, 0, cc)[VSOFT], -1));
        // no via inside a pad of this net either (via-in-pad), SMD pads only
        for &i in &self.all_pads[n] {
            let q = &self.inp.pads[i];
            if !q.layers.is_empty() {
                self.stamp_area(
                    [q.x - q.hw, q.y - q.hh, q.x + q.hw, q.y + q.hh],
                    key.w / 2.0 + 0.05,
                    |x, y| q.dist(x, y),
                    |cc| bump(&mut p.at(&self.pg, &k.cells, nc, 0, cc)[VHARD], 1),
                );
            }
            // the holes of its own pads stay obstacles
            self.stamp_pad_hole(i, key.drill, &mut |cc| bump(&mut p.at(&self.pg, &k.cells, nc, 0, cc)[VHARD], 1));
        }
        // and those of its own fixed vias
        for v in self.fvias_of[n].iter().map(|&i| &self.inp.fixed.vias[i]) {
            let r = self.inp.hole_clearance + key.drill / 2.0 + v.drill / 2.0 - 1e-4;
            self.stamp_area(
                [v.x, v.y, v.x, v.y],
                r,
                |x, y| (x - v.x).hypot(y - v.y),
                |cc| bump(&mut p.at(&self.pg, &k.cells, nc, 0, cc)[VHARD], 1),
            );
        }
    }

    /// build and sync every raster the nets `ns` need (kept in memory until the next call)
    pub(crate) fn prep(&mut self, ns: &[usize], routes: &[Route]) {
        self.tkeys.iter_mut().for_each(|k| k.pinned = false);
        self.vkeys.iter_mut().for_each(|k| k.pinned = false);
        let (mut ts, mut vs): (Vec<usize>, Vec<usize>) = (Vec::new(), Vec::new());
        for &n in ns {
            if self.terms[n].len() < 2 {
                continue;
            }
            for w in self.widths(n) {
                let k = self.get_tkey(self.tkey_of(n, w));
                self.tkeys[k].pinned = true;
                if !ts.contains(&k) {
                    ts.push(k);
                }
            }
            if self.inp.via.is_some() && self.nl > 1 {
                let k = self.get_vkey(self.vkey_of(n));
                self.vkeys[k].pinned = true;
                if !vs.contains(&k) {
                    vs.push(k);
                }
            }
        }
        if self.inp.broadside.is_some() {
            self.sync_b(routes);
        }
        for k in ts {
            self.sync_t(k, routes);
        }
        for k in vs {
            self.sync_v(k, routes);
        }
    }

    pub(crate) fn find_tkey(&self, key: Key) -> usize {
        self.tkeys.iter().position(|k| k.key == key).expect("raster not prepared")
    }

    pub(crate) fn find_vkey(&self, key: Key) -> usize {
        self.vkeys.iter().position(|k| k.key == key).expect("raster not prepared")
    }

    /// guide band for the second member of a pair: one grid step wide, at the pair gap from the partner's copper
    /// (only the second member follows; both following each other chase without end)
    pub(crate) fn guide_cells(&self, n: usize, w: f64, routes: &[Route]) -> FxSet<u32> {
        let mut guide: FxSet<u32> = FxSet::default();
        let lead = self.inp.pairs.iter().find(|p| p.n == n).map(|p| (p.p, self.pair_gap(n))).or(self.leader[n]);
        if let Some((pm, gap)) = lead {
            let gap = gap.max(self.clr(n, pm as i64) + self.marg);
            let nc = self.nx * self.ny;
            let g = self.g;
            for s in &routes[pm].segs {
                let pitch = w / 2.0 + s.w / 2.0 + gap;
                self.stamp_area(
                    seg_bb(s.a, s.b, 0.0),
                    pitch + g,
                    |x, y| {
                        let d = dist_pt_seg(x, y, s.a[0], s.a[1], s.b[0], s.b[1]);
                        if d >= pitch - 1e-9 && d <= pitch + g {
                            0.0
                        } else {
                            f64::MAX
                        }
                    },
                    |c| {
                        guide.insert((s.l * nc + c) as u32);
                    },
                );
            }
        }
        guide
    }
}
