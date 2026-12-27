//! Data structures of the search: obstacle rasters, A* pages, buckets.

use crate::board::*;
use crate::geom::*;
use crate::util::*;

/// What a raster is made for: clearance, preferred clearance, track width (tracks) or via diameter and drill (vias;
/// `pc` is not used there), and the group of the net in the rules between two nets
#[derive(Clone, Copy, Default)]
pub(crate) struct Key {
    pub(crate) c: f64,
    pub(crate) pc: f64,
    pub(crate) w: f64,
    pub(crate) drill: f64,
    pub(crate) group: usize,
}
impl PartialEq for Key {
    fn eq(&self, o: &Key) -> bool {
        let eq = |a: f64, b: f64| (a - b).abs() < 1e-9;
        eq(self.c, o.c) && eq(self.pc, o.pc) && eq(self.w, o.w) && eq(self.drill, o.drill) && self.group == o.group
    }
}

/// Obstacle counters for tracks of one key, per layer and cell. Counters,
/// not booleans, so that one net's own copper can be taken out and put back (u8, saturating and then sticky:
/// a saturated cell stays blocked, which is only ever stricter).
#[derive(Default)]
pub(crate) struct TKey {
    pub(crate) key: Key,
    /// per layer * ncell + cell, interleaved (one cache line per lookup): [HARD] pads, fixed copper, kept zones,
    /// rule areas, board edge; [NEAR] static items within the preferred clearance; [SOFT] other nets' routed copper
    /// (present occupancy), updated on commit and rip-up; [SNEAR] routed copper within the preferred clearance
    pub(crate) cells: Vec<[u8; 4]>,
    pub(crate) stamped: Vec<Route>,
    pub(crate) used: u64,
    pub(crate) pinned: bool,
}

/// the same for via centres of one key: one counter per cell (a via spans all layers)
#[derive(Default)]
pub(crate) struct VKey {
    pub(crate) key: Key,
    /// [VHARD] static copper, holes, edge; [VSOFT] other nets' routed copper
    pub(crate) cells: Vec<[u8; 2]>,
    pub(crate) stamped: Vec<Route>,
    pub(crate) used: u64,
    pub(crate) pinned: bool,
}

pub(crate) const HARD: usize = 0;
pub(crate) const NEAR: usize = 1;
pub(crate) const SOFT: usize = 2;
pub(crate) const SNEAR: usize = 3;
pub(crate) const VHARD: usize = 0;
pub(crate) const VSOFT: usize = 1;

#[inline]
pub(crate) fn bump(v: &mut u8, s: i8) {
    if *v != 255 {
        if s > 0 {
            *v += 1;
        } else {
            *v = v.saturating_sub(1);
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) enum Item {
    Pad(usize),
    FSeg(usize),
    FVia(usize),
    Poly(usize),
}

/// one terminal of a net: a pad, or a group of pads, fixed copper and kept zones of the net that touch each other
#[derive(Clone, Default)]
pub(crate) struct Terminal {
    pub(crate) pads: Vec<usize>,
    pub(crate) targets: Vec<usize>,
    pub(crate) fsegs: Vec<usize>,
    pub(crate) fvias: Vec<usize>,
    pub(crate) zones: Vec<usize>,
    pub(crate) width: f64,
}

/// side length of the square pages the A* state and the raster patches are kept in (cells, a power of two)
pub(crate) const PB: usize = 5;
pub(crate) const PS: usize = 1 << PB;
pub(crate) const PC: usize = PS * PS;
/// side length of the tiles of the coarse search (cells)
pub(crate) const TILE: usize = 8;

/// geometry of the page grid
#[derive(Clone, Copy, Default)]
pub(crate) struct Pages {
    pub(crate) nx: usize,
    pub(crate) npx: usize,
    pub(crate) npy: usize,
    pub(crate) nl: usize,
}
impl Pages {
    pub(crate) fn new(nx: usize, ny: usize, nl: usize) -> Pages {
        Pages { nx, npx: nx.div_ceil(PS), npy: ny.div_ceil(PS), nl }
    }
    pub(crate) fn count(&self) -> usize {
        self.npx * self.npy * self.nl
    }
    #[inline]
    pub(crate) fn page(&self, l: usize, i: usize, j: usize) -> usize {
        (l * self.npy + (j >> PB)) * self.npx + (i >> PB)
    }
    #[inline]
    pub(crate) fn local(i: usize, j: usize) -> usize {
        ((j & (PS - 1)) << PB) | (i & (PS - 1))
    }
}

/// a net's private view of a shared raster: only the pages its own copper touches are copied and changed, the
/// shared raster itself is never written while nets are being routed (several threads read it)
pub(crate) struct Patch<const N: usize> {
    pub(crate) pt: Vec<u32>,
    pub(crate) used: Vec<u32>,
    pub(crate) pages: Vec<Box<[[u8; N]; PC]>>,
}
impl<const N: usize> Default for Patch<N> {
    fn default() -> Self {
        Patch { pt: Vec::new(), used: Vec::new(), pages: Vec::new() }
    }
}
impl<const N: usize> Patch<N> {
    pub(crate) fn reset(&mut self, count: usize) {
        if self.pt.len() != count {
            self.pt = vec![0; count];
        } else {
            for &p in &self.used {
                self.pt[p as usize] = 0;
            }
        }
        self.used.clear();
    }
    /// the counters of one cell for writing (copies its page from the shared raster on first use)
    pub(crate) fn at(&mut self, pg: &Pages, base: &[[u8; N]], ncell: usize, l: usize, c: usize) -> &mut [u8; N] {
        let (i, j) = (c % pg.nx, c / pg.nx);
        let p = pg.page(l, i, j);
        if self.pt[p] == 0 {
            self.used.push(p as u32);
            let k = self.used.len();
            if self.pages.len() < k {
                self.pages.push(Box::new([[0; N]; PC]));
            }
            self.pt[p] = k as u32;
            let (i0, j0) = (i & !(PS - 1), j & !(PS - 1));
            let ny = ncell / pg.nx;
            let w = PS.min(pg.nx - i0);
            for jj in 0..PS.min(ny - j0) {
                let b = l * ncell + (j0 + jj) * pg.nx + i0;
                self.pages[k - 1][jj * PS..jj * PS + w].copy_from_slice(&base[b..b + w]);
            }
        }
        &mut self.pages[self.pt[p] as usize - 1][Pages::local(i, j)]
    }
    #[inline]
    pub(crate) fn get(&self, pg: &Pages, base: &[[u8; N]], ncell: usize, l: usize, i: usize, j: usize) -> [u8; N] {
        match self.pt[pg.page(l, i, j)] {
            0 => base[l * ncell + j * pg.nx + i],
            k => self.pages[k as usize - 1][Pages::local(i, j)],
        }
    }
}

/// A* state of one page: per cell and arrival direction (8, plus NONE) the cost and the predecessor (its direction,
/// or for a via its layer*8 + direction; 255 = source); per cell the directions already left with no or a 45-degree
/// bend, and whether the vias were tried
pub(crate) struct StPage {
    pub(crate) g: [[f32; 9]; PC],
    pub(crate) par: [[u8; 9]; PC],
    pub(crate) left: [u8; PC],
    pub(crate) via: [bool; PC],
}
pub(crate) const PAGE_BYTES: usize = std::mem::size_of::<StPage>();

/// cells a flood has reached, one bit each, kept in pages (a flood touches few of them)
#[derive(Default)]
pub(crate) struct Marks {
    pub(crate) pt: Vec<u32>,
    pub(crate) used: Vec<u32>,
    pub(crate) bits: Vec<[u64; PC / 64]>,
}
impl Marks {
    pub(crate) fn reset(&mut self, count: usize) {
        if self.pt.len() != count {
            self.pt = vec![0; count];
        } else {
            for &p in &self.used {
                self.pt[p as usize] = 0;
            }
        }
        self.used.clear();
        self.bits.clear();
    }
    /// mark a cell; true when it was not marked before
    #[inline]
    pub(crate) fn set(&mut self, pg: &Pages, l: usize, i: usize, j: usize) -> bool {
        let p = pg.page(l, i, j);
        if self.pt[p] == 0 {
            self.used.push(p as u32);
            self.bits.push([0; PC / 64]);
            self.pt[p] = self.bits.len() as u32;
        }
        let q = Pages::local(i, j);
        let w = &mut self.bits[self.pt[p] as usize - 1][q >> 6];
        let new = *w & (1 << (q & 63)) == 0;
        *w |= 1 << (q & 63);
        new
    }
}

/// one thread's working memory: A* pages (only where the search goes), a bucket queue, the raster patches
#[derive(Default)]
pub(crate) struct Scratch {
    pub(crate) pt: Vec<u32>,
    pub(crate) org: Vec<u32>,
    pub(crate) pages: Vec<Box<StPage>>,
    pub(crate) npages: usize,
    pub(crate) buckets: Vec<Vec<(f32, u32)>>,
    pub(crate) tp: Vec<Patch<4>>,
    pub(crate) vp: Patch<2>,
    pub(crate) bp: Patch<4>,
    pub(crate) marks: Marks,
    /// the last search stopped at expand_limit (a wider window would not help)
    pub(crate) limit_hit: bool,
    pub(crate) expanded: u64,
    pub(crate) searches: usize,
    pub(crate) widened: usize,
    pub(crate) limit_hits: usize,
    pub(crate) corridors: usize,
}
impl Scratch {
    pub(crate) fn begin(&mut self, count: usize) {
        if self.pt.len() != count {
            self.pt = vec![0; count];
        } else {
            for k in 0..self.npages {
                self.pt[self.org[k] as usize] = 0;
            }
        }
        self.npages = 0;
        self.org.clear();
    }
    /// most pages one search may use (a search that needs more counts as having hit its limit)
    pub(crate) fn cap(limit: usize, count: usize) -> usize {
        (limit / (PC / 2) + 64).min(count).min(MAX_PAGES - 8)
    }
    /// slot of a page, fresh when the search gets there for the first time
    #[inline]
    pub(crate) fn slot(&mut self, p: usize) -> usize {
        match self.pt[p] {
            0 => self.fresh(p),
            k => k as usize - 1,
        }
    }
    #[cold]
    pub(crate) fn fresh(&mut self, p: usize) -> usize {
        let k = self.npages;
        if self.pages.len() == k {
            self.pages.push(Box::new(StPage { g: [[f32::MAX; 9]; PC], par: [[255; 9]; PC], left: [0; PC], via: [false; PC] }));
        } else {
            let q = &mut self.pages[k];
            q.g.fill([f32::MAX; 9]);
            q.left.fill(0);
            q.via.fill(false);
        }
        self.org.push(p as u32);
        self.npages += 1;
        self.pt[p] = k as u32 + 1;
        k
    }
}

/// what A* reads for one net: the track key, the via key (both with the net's own copper taken out), and the guide
/// band
pub(crate) struct View<'a> {
    pub(crate) pg: Pages,
    pub(crate) t: &'a TKey,
    pub(crate) tp: &'a Patch<4>,
    pub(crate) v: Option<(&'a VKey, &'a Patch<2>)>,
    pub(crate) guide: &'a FxSet<u32>,
    /// cells on another bundle member's track, any layer
    pub(crate) mates: &'a FxSet<u32>,
    /// broadside: direction raster and half the track width in cells
    pub(crate) b: Option<(&'a TKey, &'a Patch<4>, i32, i32)>,
    pub(crate) ncell: usize,
}
impl<'a> View<'a> {
    #[inline]
    pub(crate) fn cell_ij(&self, l: usize, i: usize, j: usize) -> [u8; 4] {
        self.tp.get(&self.pg, &self.t.cells, self.ncell, l, i, j)
    }
    #[inline]
    pub(crate) fn cell(&self, l: usize, c: usize) -> [u8; 4] {
        self.cell_ij(l, c % self.pg.nx, c / self.pg.nx)
    }
    pub(crate) fn near(&self, l: usize, c: usize) -> bool {
        let k = self.cell(l, c);
        k[NEAR] > 0 || k[SNEAR] > 0
    }
    /// a foreign track runs in direction nd on layer lp below or above a track of this net at (i, j)
    pub(crate) fn broad_at(&self, lp: usize, i: usize, j: usize, nd: usize) -> bool {
        let Some((k, p, ho, hd)) = self.b else { return false };
        let (di, dj) = DIRS[(nd + 2) % 8];
        let r = if nd % 2 == 1 { hd } else { ho };
        let ny = self.ncell / self.pg.nx;
        [0, -r, r].iter().any(|&q| {
            let (x, y) = (i as i32 + q * di, j as i32 + q * dj);
            x >= 0 && y >= 0 && x < self.pg.nx as i32 && y < ny as i32 && {
                // the same way or 45 degrees off; crossing it at a right angle is free
                let c = p.get(&self.pg, &k.cells, self.ncell, lp, x as usize, y as usize);
                c[nd % 4] > 0 || c[(nd + 1) % 4] > 0 || c[(nd + 3) % 4] > 0
            }
        })
    }
    #[inline]
    pub(crate) fn via_ij(&self, i: usize, j: usize) -> [u8; 2] {
        self.v.map_or([1, 1], |(v, p)| p.get(&self.pg, &v.cells, self.ncell, 0, i, j))
    }
}

/// a uniform bucket grid of boxes for neighbour queries
pub(crate) struct Buckets {
    pub(crate) s: f64,
    pub(crate) x0: f64,
    pub(crate) y0: f64,
    pub(crate) nx: usize,
    pub(crate) ny: usize,
    pub(crate) cells: Vec<Vec<u32>>,
}
impl Buckets {
    pub(crate) fn new(bb: [f64; 4], s: f64) -> Buckets {
        let nx = (((bb[2] - bb[0]) / s).ceil() as usize).max(1) + 1;
        let ny = (((bb[3] - bb[1]) / s).ceil() as usize).max(1) + 1;
        Buckets { s, x0: bb[0], y0: bb[1], nx, ny, cells: vec![Vec::new(); nx * ny] }
    }
    pub(crate) fn range(&self, bb: [f64; 4]) -> (usize, usize, usize, usize) {
        let f = |v: f64, o: f64, n: usize| (((v - o) / self.s).floor().max(0.0) as usize).min(n - 1);
        (f(bb[0], self.x0, self.nx), f(bb[1], self.y0, self.ny), f(bb[2], self.x0, self.nx), f(bb[3], self.y0, self.ny))
    }
    pub(crate) fn insert(&mut self, bb: [f64; 4], id: u32) {
        let (i0, j0, i1, j1) = self.range(bb);
        for j in j0..=j1 {
            for i in i0..=i1 {
                self.cells[j * self.nx + i].push(id);
            }
        }
    }
    pub(crate) fn query(&self, bb: [f64; 4], out: &mut Vec<u32>) {
        out.clear();
        let (i0, j0, i1, j1) = self.range(bb);
        for j in j0..=j1 {
            for i in i0..=i1 {
                out.extend_from_slice(&self.cells[j * self.nx + i]);
            }
        }
        out.sort_unstable();
        out.dedup();
    }
}

pub(crate) fn seg_bb(a: [f64; 2], b: [f64; 2], r: f64) -> [f64; 4] {
    [a[0].min(b[0]) - r, a[1].min(b[1]) - r, a[0].max(b[0]) + r, a[1].max(b[1]) + r]
}
