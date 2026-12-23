//! sxroute: a grid router for printed circuit boards.
//!
//! Core design: net classes (width, clearance, priority), a uniform grid at about half the clearance, octilinear A*
//! (length + bend costs + via cost), vias as layer changes, negotiated rip-up (PathFinder: overlaps allowed
//! early, made more expensive every round), pull-tight afterwards. Style: shortest path, branches onto an
//! existing track preferably at 45 degrees (a T costs a 90-degree bend), generous clearance.
//!
//! JSON in on stdin, JSON out on stdout. Units mm.

use serde::{Deserialize, Serialize};
use std::io::Read;

// ------------------------------------------------------------------ input / output

#[derive(Deserialize)]
struct Input {
    grid: f64,
    outline: [f64; 4],
    #[serde(default = "d_edge")]
    edge_clearance: f64,
    layers: Vec<String>,
    #[serde(default)]
    via: Option<ViaSpec>,
    #[serde(default = "d_b45")]
    bend45: f64,
    #[serde(default = "d_b90")]
    bend90: f64,
    nets: Vec<NetSpec>,
    pads: Vec<PadSpec>,
    #[serde(default)]
    keepouts: Vec<Keepout>,
    #[serde(default = "d_iter")]
    iterations: usize,
    #[serde(default)]
    seed: u64,
    #[serde(default = "d_limit")]
    expand_limit: usize,
    #[serde(default = "d_near")]
    near_cost: f64,
    #[serde(default)]
    verbose: bool,
    /// feature flags (PathFinder, rip-up, shove, ...): each step can be switched off
    #[serde(default = "d_true")]
    pathfinder: bool,
    #[serde(default = "d_true")]
    ripup: bool,
    #[serde(default = "d_true")]
    pulltight: bool,
    /// at most this many blocking nets are ripped up for one failed net
    #[serde(default = "d_ripk")]
    ripup_k: usize,
    /// push-and-shove: a blocking segment is moved sideways instead of ripping its net up
    #[serde(default = "d_true")]
    shove: bool,
    /// at most this many grid steps sideways per shove
    #[serde(default = "d_shove_steps")]
    shove_steps: usize,
    /// differential pairs: routed coupled (the second member follows the first at the pair gap), then matched
    #[serde(default)]
    pairs: Vec<PairSpec>,
    /// cost factor per layer (>= 1), e.g. a dearer bottom layer that is the ground plane
    #[serde(default)]
    layer_cost: Vec<f64>,
    /// coupling: a pair member's step inside the band at the gap from its partner costs 1 / (1 + pair_weight)
    #[serde(default = "d_pairw")]
    pair_weight: f64,
    /// drill edge to drill edge between vias of different nets (DRU hole-to-hole)
    #[serde(default)]
    hole_clearance: f64,
    /// drill edge to copper of another net (board setup "min hole clearance")
    #[serde(default)]
    hole_copper: f64,
    /// routing order (net indices) for round 1, e.g. from a guided order search; missing nets follow in the default order
    #[serde(default)]
    order: Vec<usize>,
    /// cap of the present-overlap price in the negotiation (stops A* from searching the whole board for nothing)
    #[serde(default = "d_pfcap")]
    pf_cap: f64,
    /// copper that already exists and stays (locked tracks and vias): an obstacle for other nets, part of its own
    /// net's tree; never ripped up, shoved or written out again
    #[serde(default)]
    fixed: FixedIn,
    /// filled copper zones on routed layers (one entry per filled polygon)
    #[serde(default)]
    zones: Vec<ZoneSpec>,
    /// memory limit in GB: the router stops before routing when its estimate is above it, and keeps its cache of
    /// obstacle rasters below it (0: no limit)
    #[serde(default = "d_mem")]
    mem_limit: f64,
    /// A* searches the net's bounding box plus this margin (mm) first, then a 4x margin, then the whole board
    #[serde(default = "d_win")]
    window_margin: f64,
    /// widen the window when the search fails (false only for tests)
    #[serde(default = "d_true")]
    window_widen: bool,
    /// progress lines on stderr (round, nets left, conflicts, elapsed time), also without `verbose`
    #[serde(default = "d_true")]
    progress: bool,
    /// raster margin around fixed copper, in grid steps (pads keep 0.5; default 0). Fixed copper lies off the grid; a
    /// half-step margin there blocked the free member of a locked USB pair at the receptacle pins. The exact
    /// checks catch what the smaller margin lets through
    #[serde(default = "d_fmarg")]
    fixed_margin: f64,
    /// weight on the A* estimate (1: shortest path; above 1: fewer states searched, paths up to that factor longer
    /// before pull-tight)
    #[serde(default = "d_hw")]
    h_weight: f64,
    /// a search that takes more states than this is stopped and repeated inside a corridor: a coarse search on 8 x 8
    /// cell tiles finds the way, the fine search stays within 4 (then 12) tiles of it. 0: never
    #[serde(default = "d_corr")]
    corridor_after: usize,
    /// preferred direction per routed layer: "any" (default), "h" or "v". A step against it costs `dir_cost`
    /// per mm extra, a 45-degree step half of that
    #[serde(default)]
    layer_dir: Vec<String>,
    #[serde(default = "d_dirc")]
    dir_cost: f64,
    /// fan-out vias for pour and plane nets: every SMD pad of these nets gets a via on a short stub before signal
    /// routing; the stub and via then count as fixed copper (and are written out as new copper)
    #[serde(default)]
    fanout: Option<FanoutSpec>,
    /// worker threads (0: one per core, fewer when their memory would not fit mem_limit). The result does not depend
    /// on it
    #[serde(default)]
    threads: usize,
    /// at most this many nets are routed at the same time, without seeing each other's new copper (1: strictly one
    /// after the other). Changes the result, not only the speed
    #[serde(default = "d_batch")]
    batch: usize,
    /// broadside coupling: tracks on facing signal layers must not run on top of each other for long
    #[serde(default)]
    broadside: Option<BroadSpec>,
    /// buses routed as a unit: each member next to the one before it, in the order of the source part's pins
    #[serde(default)]
    bundles: Vec<BundleSpec>,
    /// cost (mm) of crossing another member of the same bundle, on any layer
    #[serde(default = "d_bcross")]
    bundle_cross: f64,
    /// lengths outside pairs: a maximum, or a match to a reference net
    #[serde(default)]
    lengths: Vec<LengthSpec>,
    /// also write who holds the way of each open net, and the congestion per layer and square
    #[serde(default)]
    diagnostics: bool,
    /// pins whose nets may trade places
    #[serde(default)]
    swap_groups: Vec<SwapSpec>,
    /// last pass: every net is taken out alone and routed again with everything else fixed, kept only when cheaper.
    /// The negotiation re-routes only nets in a conflict, so a net that once made way for another keeps its detour
    #[serde(default = "d_true")]
    refine: bool,
    /// second step of that pass: a net whose direct way is taken goes first, the (at most ripup_k) nets in its way
    /// after it; kept only when all of them together are cheaper. Off by default: 3 x the time for 0.1 % less length on an 86 x 60 mm board
    #[serde(default)]
    refine_rip: bool,
    /// a finished routing to start from (net indices as in `fixed`): no negotiation, only the last pass
    #[serde(default)]
    start: Option<FixedIn>,
    /// pads that must stay joined by track without a via (supply pin to its capacitor, high-current links)
    #[serde(default)]
    direct: Vec<DirectSpec>,
}

#[derive(Deserialize, Clone)]
struct DirectSpec {
    a: usize,
    b: usize,
    max: f64,
}

#[derive(Deserialize, Clone)]
struct LengthSpec {
    net: usize,
    /// measured between these two pads (indices)
    ends: [usize; 2],
    #[serde(default)]
    max_length: Option<f64>,
    /// match: at least the length of net `reference` (between `ref_ends`) minus `tol`, at most plus `tol`; a net that
    /// is too short gets 45-degree bumps
    #[serde(default)]
    reference: Option<usize>,
    #[serde(default)]
    ref_ends: Option<[usize; 2]>,
    #[serde(default)]
    tol: f64,
}

#[derive(Deserialize, Clone)]
struct SwapSpec {
    /// pad indices whose nets may be exchanged; a pad without a net is a free place
    pads: Vec<usize>,
    /// further pad lists of the same length that are exchanged in the same way (the other side of a switch)
    #[serde(default)]
    linked: Vec<Vec<usize>>,
}
fn d_bcross() -> f64 { 3.0 }

#[derive(Deserialize, Clone)]
struct BroadSpec {
    /// facing layer pairs (indices)
    layers: Vec<[usize; 2]>,
    /// longest run (mm) of two nets on top of each other; a longer one is a conflict, and a net that cannot avoid it
    /// is left open
    #[serde(default = "d_maxrun")]
    max_run: f64,
    /// extra cost per mm on top of a foreign track running the same way
    #[serde(default = "d_bcost")]
    cost: f64,
}
fn d_maxrun() -> f64 { 10.0 }
fn d_bcost() -> f64 { 2.0 }

#[derive(Deserialize, Clone)]
struct BundleSpec {
    nets: Vec<usize>,
    /// "auto": by the members' pads along the edge of the part most of them start from; "fixed": as listed
    #[serde(default = "d_auto")]
    order: String,
    /// copper to copper distance between neighbours (mm)
    gap: f64,
}
fn d_auto() -> String { "auto".into() }
fn d_fmarg() -> f64 { 0.0 }
fn d_hw() -> f64 { 1.0 }
fn d_corr() -> usize { 2_000_000 }
fn d_dirc() -> f64 { 1.0 }
fn d_mem() -> f64 { 8.0 }
fn d_batch() -> usize { 4 }
fn d_win() -> f64 { 3.0 }

#[derive(Deserialize, Clone)]
struct FanoutSpec {
    nets: Vec<usize>,
    /// longest stub, pad centre to via centre (mm)
    #[serde(default = "d_fanmax")]
    max: f64,
    /// via sizes to try, [diameter, drill], first the net's own via, then these (e.g. one smaller size)
    #[serde(default)]
    vias: Vec<[f64; 2]>,
}
fn d_fanmax() -> f64 { 1.5 }

#[derive(Deserialize, Default, Clone)]
struct FixedIn {
    #[serde(default)]
    segments: Vec<FixedSeg>,
    #[serde(default)]
    vias: Vec<FixedVia>,
}

#[derive(Deserialize, Clone)]
struct FixedSeg {
    net: i64,
    layer: usize,
    width: f64,
    a: [f64; 2],
    b: [f64; 2],
}

#[derive(Deserialize, Clone)]
struct FixedVia {
    net: i64,
    x: f64,
    y: f64,
    dia: f64,
    drill: f64,
    /// layer indices the via spans; empty = all (through via)
    #[serde(default)]
    layers: Vec<usize>,
}

#[derive(Deserialize, Clone)]
struct ZoneSpec {
    net: i64,
    layer: usize,
    outline: Vec<[f64; 2]>,
    #[serde(default)]
    holes: Vec<Vec<[f64; 2]>>,
    /// "keep" (default): the pour stays whole, foreign copper keeps its clearance from it, pads of its net inside it
    /// count as connected; "yield": ignored by the router (cut and refilled afterwards)
    #[serde(default = "d_keep")]
    policy: String,
}
fn d_keep() -> String { "keep".into() }
fn d_pfcap() -> f64 { 64.0 }
fn d_ripk() -> usize { 3 }
fn d_shove_steps() -> usize { 40 }
fn d_pairw() -> f64 { 1.5 }
fn d_skew() -> f64 { 0.15 }

#[derive(Deserialize, Clone)]
struct PairSpec {
    p: usize,
    n: usize,
    /// edge-to-edge gap of the coupled run
    gap: f64,
    /// largest allowed length difference
    #[serde(default = "d_skew")]
    max_skew: f64,
    /// the two pads between which each member's length is measured and matched
    ends_p: [usize; 2],
    ends_n: [usize; 2],
}
fn d_near() -> f64 { 2.0 }
fn d_edge() -> f64 { 0.3 }
fn d_b45() -> f64 { 0.15 }
fn d_b90() -> f64 { 0.6 }
fn d_iter() -> usize { 40 }
fn d_limit() -> usize { 3_000_000 }

#[derive(Deserialize, Clone)]
struct ViaSpec {
    dia: f64,
    drill: f64,
    cost: f64,
}

#[derive(Deserialize, Clone)]
struct NetSpec {
    name: String,
    width: f64,
    clearance: f64,
    /// preferred clearance; copper closer than this but not closer than `clearance`
    /// is allowed at a cost per mm (`near_cost`)
    #[serde(default)]
    pref_clearance: Option<f64>,
    #[serde(default)]
    priority: f64,
    #[serde(default = "d_true")]
    route: bool,
    /// index into pads: where the tree starts (default: the largest pad of the net)
    #[serde(default)]
    root: Option<usize>,
    /// via of this net's class (default: the global via)
    #[serde(default)]
    via_dia: Option<f64>,
    #[serde(default)]
    via_drill: Option<f64>,
    /// may be shoved sideways (false: differential pairs, already matched nets)
    #[serde(default = "d_true")]
    shovable: bool,
    /// critical net (power, clock): when it blocks, it is shoved rather than ripped up
    #[serde(default)]
    critical: bool,
}
fn d_true() -> bool { true }

#[derive(Deserialize, Clone)]
struct PadSpec {
    net: i64,
    x: f64,
    y: f64,
    hw: f64,
    hh: f64,
    #[serde(default)]
    shape: String,
    /// layer indices; empty = all layers (through-hole)
    #[serde(default)]
    layers: Vec<usize>,
    /// width of the connection to this pad when it is a signal tap of a power net (default: the net's width).
    /// Pads at the net width (the power pads) are connected first and only to each other.
    #[serde(default)]
    width: Option<f64>,
    /// false: fixed copper (a pre-routed block's track or via, or a pad already joined by it): an obstacle for
    /// other nets, never a target of its own net
    #[serde(default = "d_true")]
    target: bool,
    /// pads and fixed-copper pieces already joined by locked copper share an id: the router treats the group
    /// as one terminal and may start from or end on any of its pieces (otherwise it would
    /// run a second track along the locked one)
    #[serde(default)]
    join: Option<i64>,
    /// part reference (bundle order)
    #[serde(default, rename = "ref")]
    part: String,
    /// a rectangle at another angle than 0 / 90 degrees: [half length, half width, ux, uy], u = unit vector of its
    /// long axis. hw / hh stay its bounding box
    #[serde(default)]
    axis: Option<[f64; 4]>,
}

#[derive(Deserialize, Clone)]
struct Keepout {
    #[serde(default)]
    layer: Option<usize>,
    /// what the area forbids (KiCad rule area: "do not allow tracks" / "do not allow vias")
    #[serde(default = "d_true")]
    tracks: bool,
    #[serde(default = "d_true")]
    vias: bool,
    /// bounding box (used when no polygon is given)
    #[serde(default)]
    x0: f64,
    #[serde(default)]
    y0: f64,
    #[serde(default)]
    x1: f64,
    #[serde(default)]
    y1: f64,
    /// the area's outline as a polygon, with holes; rasterised by point-in-polygon
    #[serde(default)]
    poly: Vec<[f64; 2]>,
    #[serde(default)]
    holes: Vec<Vec<[f64; 2]>>,
}

#[derive(Serialize)]
struct SegOut {
    net: String,
    layer: String,
    width: f64,
    a: [f64; 2],
    b: [f64; 2],
}

#[derive(Serialize)]
struct ViaOut {
    net: String,
    x: f64,
    y: f64,
    dia: f64,
    drill: f64,
}

#[derive(Serialize)]
struct Output {
    segments: Vec<SegOut>,
    vias: Vec<ViaOut>,
    /// (net name, pad index) of pads that could not be connected
    unrouted: Vec<(String, usize)>,
    /// (net name, point) of fixed-copper groups without a pad that could not be joined to the rest of their net
    unrouted_copper: Vec<(String, [f64; 2])>,
    conflicts: usize,
    length: f64,
    iterations: usize,
    millis: u128,
    pairs: Vec<PairOut>,
    stats: Stats,
    /// per net: rounds in a conflict or with pads left (negotiation trouble), +10 if still open at the end
    trouble: Vec<(String, usize)>,
    /// per layer with a preferred direction: (layer, direction, share of its track length running that way)
    layer_dir_share: Vec<(String, String, f64)>,
    /// (net, pad index) of pour/plane pads that got no fan-out via
    fanout_failed: Vec<(String, usize)>,
    /// longest run of two nets on top of each other on facing layers (net, net, mm), longest first
    broadside: Vec<(String, String, f64)>,
    bundles: Vec<BundleOut>,
    lengths: Vec<LengthOut>,
    /// per open net: the nets whose copper lies on its best way (empty: fixed things alone close it in)
    blocked_by: Vec<(String, Vec<String>)>,
    congestion: Option<Congestion>,
    /// net, pad it was on, pad it is on now (swap_groups)
    swaps: Vec<(String, usize, usize)>,
}

#[derive(Serialize)]
struct LengthOut {
    net: String,
    length: f64,
    max_length: Option<f64>,
    reference: Option<String>,
    ref_length: Option<f64>,
    tol: f64,
    bumps: usize,
    ok: bool,
}

/// how contested each square of the board was during the negotiation
#[derive(Serialize)]
struct Congestion {
    /// side of a square, mm; first square at (x0, y0)
    size: f64,
    x0: f64,
    y0: f64,
    nx: usize,
    ny: usize,
    /// per routed layer, row by row
    layers: Vec<Vec<f32>>,
}

#[derive(Serialize)]
struct BundleOut {
    /// members in routing order
    nets: Vec<String>,
    /// places where two members cross, seen from above, and on the same layer
    crossings: usize,
    same_layer: usize,
}

#[derive(Serialize)]
struct PairOut {
    p: String,
    n: String,
    len_p: f64,
    len_n: f64,
    skew: f64,
    bumps: usize,
}

#[derive(Serialize, Default, Clone)]
struct Stats {
    ripups_kept: usize,
    ripups_undone: usize,
    /// pads found cut off at the end and reported as open (should stay 0)
    split_found: usize,
    shoves: usize,
    pulltight_gain: f64,
    stubs_removed: usize,
    /// last pass: nets given a more direct way, and the cost (mm equivalent) saved
    refined: usize,
    refine_gain: f64,
    /// A* searches, and how many had to widen their window
    searches: usize,
    widened: usize,
    /// obstacle rasters built (one per clearance / width key; rebuilt after eviction)
    rasters_built: usize,
    /// memory estimate at start, GB
    mem_estimate_gb: f64,
    threads: usize,
    /// terminals closed in by fixed things (no order of the nets can connect them)
    closed_in: usize,
    fanout_vias: usize,
    /// A* states expanded in all searches; searches stopped at expand_limit
    expanded: u64,
    limit_hits: usize,
    /// searches repeated inside a corridor
    corridors: usize,
    /// seconds in: negotiation, strict re-route + repair, finishing (stubs, pull-tight, matching)
    t_negotiate: f64,
    t_repair: f64,
    t_finish: f64,
}

// ------------------------------------------------------------------ small fast hash (no extra crates)

#[derive(Default, Clone, Copy)]
struct Fx(u64);
impl std::hash::Hasher for Fx {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, b: &[u8]) {
        for &x in b {
            self.write_u64(x as u64);
        }
    }
    fn write_u32(&mut self, x: u32) {
        self.write_u64(x as u64)
    }
    fn write_usize(&mut self, x: usize) {
        self.write_u64(x as u64)
    }
    fn write_u64(&mut self, x: u64) {
        self.0 = (self.0.rotate_left(5) ^ x).wrapping_mul(0x517c_c1b7_2722_0a95);
    }
}
type FxB = std::hash::BuildHasherDefault<Fx>;
type FxMap<K, V> = std::collections::HashMap<K, V, FxB>;
type FxSet<K> = std::collections::HashSet<K, FxB>;

// ------------------------------------------------------------------ polygons (zones, rule areas)

/// a polygon with holes (even-odd), its edges bucketed by rows for point-in-polygon and distance queries
struct Poly {
    edges: Vec<([f64; 2], [f64; 2])>,
    rows: Vec<Vec<u32>>,
    rh: f64,
    bb: [f64; 4],
    layers: u64,
    /// zone: its net; rule area: -2
    net: i64,
    zone: bool,
    tracks: bool,
    vias: bool,
}

impl Poly {
    fn new(rings: &[Vec<[f64; 2]>], layers: u64, net: i64, zone: bool, tracks: bool, vias: bool) -> Poly {
        let mut edges = Vec::new();
        let mut bb = [f64::MAX, f64::MAX, f64::MIN, f64::MIN];
        for r in rings {
            for k in 0..r.len() {
                let (a, b) = (r[k], r[(k + 1) % r.len()]);
                if !same(a, b) {
                    edges.push((a, b));
                }
                bb = [bb[0].min(a[0]), bb[1].min(a[1]), bb[2].max(a[0]), bb[3].max(a[1])];
            }
        }
        if edges.is_empty() {
            bb = [0.0, 0.0, 0.0, 0.0];
        }
        let rh = 0.5;
        let nrow = (((bb[3] - bb[1]) / rh).floor() as usize) + 1;
        let mut rows = vec![Vec::new(); nrow];
        for (i, e) in edges.iter().enumerate() {
            let (ya, yb) = (e.0[1].min(e.1[1]), e.0[1].max(e.1[1]));
            let r0 = ((ya - bb[1]) / rh).floor().max(0.0) as usize;
            let r1 = (((yb - bb[1]) / rh).floor() as usize).min(nrow - 1);
            for r in r0..=r1 {
                rows[r].push(i as u32);
            }
        }
        Poly { edges, rows, rh, bb, layers, net, zone, tracks, vias }
    }
    fn on(&self, l: usize) -> bool {
        self.layers & (1u64 << l) != 0
    }
    fn row(&self, y: f64) -> Option<usize> {
        if y < self.bb[1] || y > self.bb[3] {
            return None;
        }
        Some((((y - self.bb[1]) / self.rh).floor() as usize).min(self.rows.len() - 1))
    }
    /// x of the crossings of the horizontal line y with the edges (half-open rule, each edge once)
    fn crossings(&self, y: f64, out: &mut Vec<f64>) {
        out.clear();
        if let Some(r) = self.row(y) {
            for &i in &self.rows[r] {
                let (p, q) = self.edges[i as usize];
                if (p[1] > y) != (q[1] > y) {
                    out.push(p[0] + (y - p[1]) * (q[0] - p[0]) / (q[1] - p[1]));
                }
            }
        }
    }
    fn inside(&self, p: [f64; 2]) -> bool {
        if p[0] < self.bb[0] || p[0] > self.bb[2] {
            return false;
        }
        let mut xs = Vec::new();
        self.crossings(p[1], &mut xs);
        xs.iter().filter(|&&x| x > p[0]).count() % 2 == 1
    }
    /// edges whose bounding box comes within r of the box bb
    fn edges_near(&self, bb: [f64; 4], r: f64) -> Vec<u32> {
        let (y0, y1) = (bb[1] - r, bb[3] + r);
        if y1 < self.bb[1] || y0 > self.bb[3] || bb[2] + r < self.bb[0] || bb[0] - r > self.bb[2] {
            return Vec::new();
        }
        let r0 = ((y0.max(self.bb[1]) - self.bb[1]) / self.rh).floor() as usize;
        let r1 = (((y1.min(self.bb[3]) - self.bb[1]) / self.rh).floor() as usize).min(self.rows.len() - 1);
        let mut v: Vec<u32> = Vec::new();
        for row in &self.rows[r0..=r1] {
            for &i in row {
                let (p, q) = self.edges[i as usize];
                if p[0].min(q[0]) <= bb[2] + r && p[0].max(q[0]) >= bb[0] - r && p[1].min(q[1]) <= y1 && p[1].max(q[1]) >= y0 {
                    v.push(i);
                }
            }
        }
        v.sort_unstable();
        v.dedup();
        v
    }
    /// is the segment a-b closer than `need` to the polygon's area (inside counts as 0)?
    fn seg_closer(&self, a: [f64; 2], b: [f64; 2], need: f64) -> bool {
        if self.inside(a) || self.inside(b) {
            return true;
        }
        let bb = [a[0].min(b[0]), a[1].min(b[1]), a[0].max(b[0]), a[1].max(b[1])];
        self.edges_near(bb, need.max(0.0)).iter().any(|&i| {
            let (p, q) = self.edges[i as usize];
            seg_seg(a, b, p, q) < need
        })
    }
    fn pt_closer(&self, p: [f64; 2], need: f64) -> bool {
        self.seg_closer(p, p, need)
    }
}

// ------------------------------------------------------------------ cached obstacle rasters

/// Obstacle counters for tracks of one (clearance, preferred clearance, width) key, per layer and cell. Counters,
/// not booleans, so that one net's own copper can be taken out and put back (u8, saturating and then sticky:
/// a saturated cell stays blocked, which is only ever stricter).
#[derive(Default)]
struct TKey {
    c: f64,
    pc: f64,
    w: f64,
    /// per layer * ncell + cell, interleaved (one cache line per lookup): [HARD] pads, fixed copper, kept zones,
    /// rule areas, board edge; [NEAR] static items within the preferred clearance; [SOFT] other nets' routed copper
    /// (present occupancy), updated on commit and rip-up; [SNEAR] routed copper within the preferred clearance
    cells: Vec<[u8; 4]>,
    stamped: Vec<Route>,
    used: u64,
    pinned: bool,
}

/// the same for via centres of one (clearance, via diameter, drill) key: one counter per cell (a via spans all layers)
#[derive(Default)]
struct VKey {
    c: f64,
    vd: f64,
    vdr: f64,
    /// [VHARD] static copper, holes, edge; [VSOFT] other nets' routed copper
    cells: Vec<[u8; 2]>,
    stamped: Vec<Route>,
    used: u64,
    pinned: bool,
}

const HARD: usize = 0;
const NEAR: usize = 1;
const SOFT: usize = 2;
const SNEAR: usize = 3;
const VHARD: usize = 0;
const VSOFT: usize = 1;

#[inline]
fn bump(v: &mut u8, s: i8) {
    if *v != 255 {
        if s > 0 {
            *v += 1;
        } else {
            *v = v.saturating_sub(1);
        }
    }
}

#[derive(Clone, Copy)]
enum Item {
    Pad(usize),
    FSeg(usize),
    FVia(usize),
    Poly(usize),
}

/// one terminal of a net: a pad, or a group of pads, fixed copper and kept zones of the net that touch each other
#[derive(Clone, Default)]
struct Terminal {
    pads: Vec<usize>,
    targets: Vec<usize>,
    fsegs: Vec<usize>,
    fvias: Vec<usize>,
    zones: Vec<usize>,
    width: f64,
}

/// side length of the square pages the A* state and the raster patches are kept in (cells, a power of two)
const PB: usize = 5;
const PS: usize = 1 << PB;
const PC: usize = PS * PS;
/// side length of the tiles of the coarse search (cells)
const TILE: usize = 8;

/// geometry of the page grid
#[derive(Clone, Copy, Default)]
struct Pages {
    nx: usize,
    npx: usize,
    npy: usize,
    nl: usize,
}
impl Pages {
    fn new(nx: usize, ny: usize, nl: usize) -> Pages {
        Pages { nx, npx: nx.div_ceil(PS), npy: ny.div_ceil(PS), nl }
    }
    fn count(&self) -> usize {
        self.npx * self.npy * self.nl
    }
    #[inline]
    fn page(&self, l: usize, i: usize, j: usize) -> usize {
        (l * self.npy + (j >> PB)) * self.npx + (i >> PB)
    }
    #[inline]
    fn local(i: usize, j: usize) -> usize {
        ((j & (PS - 1)) << PB) | (i & (PS - 1))
    }
}

/// a net's private view of a shared raster: only the pages its own copper touches are copied and changed, the
/// shared raster itself is never written while nets are being routed (several threads read it)
struct Patch<const N: usize> {
    pt: Vec<u32>,
    used: Vec<u32>,
    pages: Vec<Box<[[u8; N]; PC]>>,
}
impl<const N: usize> Default for Patch<N> {
    fn default() -> Self {
        Patch { pt: Vec::new(), used: Vec::new(), pages: Vec::new() }
    }
}
impl<const N: usize> Patch<N> {
    fn reset(&mut self, count: usize) {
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
    fn at(&mut self, pg: &Pages, base: &[[u8; N]], ncell: usize, l: usize, c: usize) -> &mut [u8; N] {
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
    fn get(&self, pg: &Pages, base: &[[u8; N]], ncell: usize, l: usize, i: usize, j: usize) -> [u8; N] {
        match self.pt[pg.page(l, i, j)] {
            0 => base[l * ncell + j * pg.nx + i],
            k => self.pages[k as usize - 1][Pages::local(i, j)],
        }
    }
}

/// A* state of one page: per cell and arrival direction (8, plus NONE) the cost and the predecessor (its direction,
/// or for a via its layer*8 + direction; 255 = source); per cell the directions already left with no or a 45-degree
/// bend, and whether the vias were tried
struct StPage {
    g: [[f32; 9]; PC],
    par: [[u8; 9]; PC],
    left: [u8; PC],
    via: [bool; PC],
}
const PAGE_BYTES: usize = std::mem::size_of::<StPage>();

/// one thread's working memory: A* pages (only where the search goes), a bucket queue, the raster patches
#[derive(Default)]
struct Scratch {
    pt: Vec<u32>,
    org: Vec<u32>,
    pages: Vec<Box<StPage>>,
    npages: usize,
    buckets: Vec<Vec<(f32, u32)>>,
    tp: Vec<Patch<4>>,
    vp: Patch<2>,
    bp: Patch<4>,
    /// the last search stopped at expand_limit (a wider window would not help)
    limit_hit: bool,
    expanded: u64,
    searches: usize,
    widened: usize,
    limit_hits: usize,
    corridors: usize,
}
impl Scratch {
    fn begin(&mut self, count: usize) {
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
    fn cap(limit: usize, count: usize) -> usize {
        (2 * limit / PC + 64).min(count)
    }
    /// slot of a page, fresh when the search gets there for the first time
    #[inline]
    fn slot(&mut self, p: usize) -> usize {
        match self.pt[p] {
            0 => self.fresh(p),
            k => k as usize - 1,
        }
    }
    #[cold]
    fn fresh(&mut self, p: usize) -> usize {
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
struct View<'a> {
    pg: Pages,
    t: &'a TKey,
    tp: &'a Patch<4>,
    v: Option<(&'a VKey, &'a Patch<2>)>,
    guide: &'a FxSet<u32>,
    /// cells on another bundle member's track, any layer
    mates: &'a FxSet<u32>,
    /// broadside: direction raster and half the track width in cells
    b: Option<(&'a TKey, &'a Patch<4>, i32, i32)>,
    ncell: usize,
}
impl<'a> View<'a> {
    #[inline]
    fn cell_ij(&self, l: usize, i: usize, j: usize) -> [u8; 4] {
        self.tp.get(&self.pg, &self.t.cells, self.ncell, l, i, j)
    }
    #[inline]
    fn cell(&self, l: usize, c: usize) -> [u8; 4] {
        self.cell_ij(l, c % self.pg.nx, c / self.pg.nx)
    }
    fn near(&self, l: usize, c: usize) -> bool {
        let k = self.cell(l, c);
        k[NEAR] > 0 || k[SNEAR] > 0
    }
    /// a foreign track runs in direction nd on layer lp below or above a track of this net at (i, j)
    fn broad_at(&self, lp: usize, i: usize, j: usize, nd: usize) -> bool {
        let Some((k, p, ho, hd)) = self.b else { return false };
        let (di, dj) = DIRS[(nd + 2) % 8];
        let r = if nd % 2 == 1 { hd } else { ho };
        let ny = self.ncell / self.pg.nx;
        [0, -r, r].iter().any(|&q| {
            let (x, y) = (i as i32 + q * di, j as i32 + q * dj);
            x >= 0 && y >= 0 && x < self.pg.nx as i32 && y < ny as i32
                && {
                    // the same way or 45 degrees off; crossing it at a right angle is free
                    let c = p.get(&self.pg, &k.cells, self.ncell, lp, x as usize, y as usize);
                    c[nd % 4] > 0 || c[(nd + 1) % 4] > 0 || c[(nd + 3) % 4] > 0
                }
        })
    }
    #[inline]
    fn via_ij(&self, i: usize, j: usize) -> [u8; 2] {
        self.v.map_or([1, 1], |(v, p)| p.get(&self.pg, &v.cells, self.ncell, 0, i, j))
    }
}

/// a uniform bucket grid of boxes for neighbour queries
struct Buckets {
    s: f64,
    x0: f64,
    y0: f64,
    nx: usize,
    ny: usize,
    cells: Vec<Vec<u32>>,
}
impl Buckets {
    fn new(bb: [f64; 4], s: f64) -> Buckets {
        let nx = (((bb[2] - bb[0]) / s).ceil() as usize).max(1) + 1;
        let ny = (((bb[3] - bb[1]) / s).ceil() as usize).max(1) + 1;
        Buckets { s, x0: bb[0], y0: bb[1], nx, ny, cells: vec![Vec::new(); nx * ny] }
    }
    fn range(&self, bb: [f64; 4]) -> (usize, usize, usize, usize) {
        let f = |v: f64, o: f64, n: usize| (((v - o) / self.s).floor().max(0.0) as usize).min(n - 1);
        (f(bb[0], self.x0, self.nx), f(bb[1], self.y0, self.ny), f(bb[2], self.x0, self.nx), f(bb[3], self.y0, self.ny))
    }
    fn insert(&mut self, bb: [f64; 4], id: u32) {
        let (i0, j0, i1, j1) = self.range(bb);
        for j in j0..=j1 {
            for i in i0..=i1 {
                self.cells[j * self.nx + i].push(id);
            }
        }
    }
    fn query(&self, bb: [f64; 4], out: &mut Vec<u32>) {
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

fn seg_bb(a: [f64; 2], b: [f64; 2], r: f64) -> [f64; 4] {
    [a[0].min(b[0]) - r, a[1].min(b[1]) - r, a[0].max(b[0]) + r, a[1].max(b[1]) + r]
}

// ------------------------------------------------------------------ geometry

const DIRS: [(i32, i32); 8] = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)];
const NONE: usize = 8;
const SQ2: f64 = std::f64::consts::SQRT_2;

fn turn(a: usize, b: usize) -> usize {
    let d = (a + 8 - b) % 8;
    d.min(8 - d)
}

fn dist_pt_seg(px: f64, py: f64, ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    let (dx, dy) = (bx - ax, by - ay);
    let l2 = dx * dx + dy * dy;
    let t = if l2 < 1e-12 { 0.0 } else { (((px - ax) * dx + (py - ay) * dy) / l2).clamp(0.0, 1.0) };
    ((px - ax - t * dx).powi(2) + (py - ay - t * dy).powi(2)).sqrt()
}

fn seg_seg(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> f64 {
    // proper intersection -> 0
    let o = |p: [f64; 2], q: [f64; 2], r: [f64; 2]| (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
    let (d1, d2, d3, d4) = (o(a, b, c), o(a, b, d), o(c, d, a), o(c, d, b));
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)) {
        return 0.0;
    }
    dist_pt_seg(a[0], a[1], c[0], c[1], d[0], d[1])
        .min(dist_pt_seg(b[0], b[1], c[0], c[1], d[0], d[1]))
        .min(dist_pt_seg(c[0], c[1], a[0], a[1], b[0], b[1]))
        .min(dist_pt_seg(d[0], d[1], a[0], a[1], b[0], b[1]))
}

fn seg_rect_dist(a: [f64; 2], b: [f64; 2], r: [f64; 4]) -> f64 {
    let inside = |p: [f64; 2]| p[0] >= r[0] && p[0] <= r[2] && p[1] >= r[1] && p[1] <= r[3];
    if inside(a) || inside(b) {
        return 0.0;
    }
    let c = [[r[0], r[1]], [r[2], r[1]], [r[2], r[3]], [r[0], r[3]]];
    (0..4).map(|i| seg_seg(a, b, c[i], c[(i + 1) % 4])).fold(f64::MAX, f64::min)
}

fn sub(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] - b[0], a[1] - b[1]]
}
fn add(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] + b[0], a[1] + b[1]]
}
fn mul(a: [f64; 2], k: f64) -> [f64; 2] {
    [a[0] * k, a[1] * k]
}
fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn norm(a: [f64; 2]) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: [f64; 2]) -> [f64; 2] {
    let l = norm(a).max(1e-12);
    [a[0] / l, a[1] / l]
}
fn same(a: [f64; 2], b: [f64; 2]) -> bool {
    (a[0] - b[0]).abs() < 1e-6 && (a[1] - b[1]).abs() < 1e-6
}
/// p + t*d meets q + s*e
fn intersect(p: [f64; 2], d: [f64; 2], q: [f64; 2], e: [f64; 2]) -> Option<[f64; 2]> {
    let cr = d[0] * e[1] - d[1] * e[0];
    if cr.abs() < 1e-9 {
        return None;
    }
    let w = sub(q, p);
    let t = (w[0] * e[1] - w[1] * e[0]) / cr;
    Some(add(p, mul(d, t)))
}
fn octi_f(a: [f64; 2], b: [f64; 2]) -> bool {
    let (dx, dy) = ((b[0] - a[0]).abs(), (b[1] - a[1]).abs());
    dx < 1e-6 || dy < 1e-6 || (dx - dy).abs() < 1e-6
}
fn seg_len(s: &Seg) -> f64 {
    norm(sub(s.b, s.a))
}

impl PadSpec {
    /// a point in the pad's own axes
    fn own(&self, q: [f64; 4], p: [f64; 2]) -> [f64; 2] {
        let d = [p[0] - self.x, p[1] - self.y];
        [d[0] * q[2] + d[1] * q[3], d[1] * q[2] - d[0] * q[3]]
    }
    fn seg_dist(&self, a: [f64; 2], b: [f64; 2]) -> f64 {
        if let Some(q) = self.axis {
            return seg_rect_dist(self.own(q, a), self.own(q, b), [-q[0], -q[1], q[0], q[1]]);
        }
        if self.shape == "circle" {
            dist_pt_seg(self.x, self.y, a[0], a[1], b[0], b[1]) - self.hw
        } else {
            seg_rect_dist(a, b, [self.x - self.hw, self.y - self.hh, self.x + self.hw, self.y + self.hh])
        }
    }
    fn dist(&self, px: f64, py: f64) -> f64 {
        if let Some(q) = self.axis {
            let p = self.own(q, [px, py]);
            let (dx, dy) = ((p[0].abs() - q[0]).max(0.0), (p[1].abs() - q[1]).max(0.0));
            return (dx * dx + dy * dy).sqrt();
        }
        if self.shape == "circle" {
            ((px - self.x).powi(2) + (py - self.y).powi(2)).sqrt() - self.hw
        } else {
            let dx = ((px - self.x).abs() - self.hw).max(0.0);
            let dy = ((py - self.y).abs() - self.hh).max(0.0);
            (dx * dx + dy * dy).sqrt()
        }
    }
    fn on(&self, l: usize) -> bool {
        self.layers.is_empty() || self.layers.contains(&l)
    }
}

// ------------------------------------------------------------------ routed copper

#[derive(Clone, PartialEq)]
struct Seg {
    l: usize,
    w: f64,
    a: [f64; 2],
    b: [f64; 2],
}

#[derive(Clone, Default)]
struct Route {
    segs: Vec<Seg>,
    vias: Vec<[f64; 2]>,
    /// terminals (indices into the net's terminal list) that could not be connected
    unrouted: Vec<usize>,
}

// ------------------------------------------------------------------ the router

struct Router {
    g: f64,
    x0: f64,
    y0: f64,
    nx: usize,
    ny: usize,
    nl: usize,
    marg: f64,
    inp: Input,
    /// target pads of each net
    net_pads: Vec<Vec<usize>>,
    /// every pad of each net (targets and fixed-copper pads)
    all_pads: Vec<Vec<usize>>,
    fsegs_of: Vec<Vec<usize>>,
    fvias_of: Vec<Vec<usize>>,
    zones_of: Vec<Vec<usize>>,
    /// kept zones first, then rule areas
    polys: Vec<Poly>,
    terms: Vec<Vec<Terminal>>,
    hist: Vec<f32>, // per layer * ncell + cell
    partner: Vec<Option<usize>>,
    /// ordered bundles, each net's bundle, and the member it follows with the gap
    bundles: Vec<Vec<usize>>,
    bundle_of: Vec<Option<usize>>,
    leader: Vec<Option<(usize, f64)>>,
    /// direction raster for the broadside cost: per layer and cell, how many tracks run there in each of 4 directions
    broad: TKey,
    /// no step on top of a foreign parallel track at all (last resort for nets over max_run)
    broad_hard: bool,
    stats: Stats,
    trouble: Vec<usize>,
    /// one per thread
    scratch: Vec<Scratch>,
    threads: usize,
    pg: Pages,
    /// per net, once known: which terminals are closed in by fixed things
    dead: Vec<Option<Vec<bool>>>,
    tkeys: Vec<TKey>,
    vkeys: Vec<VKey>,
    clock: u64,
    key_budget: usize,
    pad_bk: Buckets,
    fseg_bk: Buckets,
    fvia_bk: Buckets,
    /// widest reach of any rule (clearance + widths), for bucket queries
    reach: f64,
    t0: std::time::Instant,
    /// fixed copper from this index on was made here (fan-out) and is written out
    gen_seg0: usize,
    gen_via0: usize,
    fanout_failed: Vec<(usize, usize)>,
}

const GB: f64 = 1024.0 * 1024.0 * 1024.0;

impl Router {
    fn new(inp: Input) -> Router {
        let g = inp.grid;
        let [x0, y0, x1, y1] = inp.outline;
        let nx = ((x1 - x0) / g).round() as usize + 1;
        let ny = ((y1 - y0) / g).round() as usize + 1;
        let nl = inp.layers.len();
        if nl > 31 {
            eprintln!("sxroute: at most 31 routed layers");
            std::process::exit(2);
        }
        let nn = inp.nets.len();
        let mut net_pads = vec![Vec::new(); nn];
        let mut all_pads = vec![Vec::new(); nn];
        for (i, p) in inp.pads.iter().enumerate() {
            if p.net >= 0 && (p.net as usize) < nn {
                all_pads[p.net as usize].push(i);
                if p.target {
                    net_pads[p.net as usize].push(i);
                }
            }
        }
        let mut fsegs_of = vec![Vec::new(); nn];
        let mut fvias_of = vec![Vec::new(); nn];
        for (i, s) in inp.fixed.segments.iter().enumerate() {
            if s.net >= 0 && (s.net as usize) < nn {
                fsegs_of[s.net as usize].push(i);
            }
        }
        for (i, v) in inp.fixed.vias.iter().enumerate() {
            if v.net >= 0 && (v.net as usize) < nn {
                fvias_of[v.net as usize].push(i);
            }
        }
        let all = if nl >= 64 { u64::MAX } else { (1u64 << nl) - 1 };
        let mut polys = Vec::new();
        let mut zones_of = vec![Vec::new(); nn];
        for z in &inp.zones {
            if z.policy != "keep" || z.layer >= nl || z.outline.len() < 3 {
                continue;
            }
            let mut rings = vec![z.outline.clone()];
            rings.extend(z.holes.iter().cloned());
            if z.net >= 0 && (z.net as usize) < nn {
                zones_of[z.net as usize].push(polys.len());
            }
            polys.push(Poly::new(&rings, 1u64 << z.layer, z.net, true, true, true));
        }
        for k in &inp.keepouts {
            let mut rings = if k.poly.len() >= 3 {
                vec![k.poly.clone()]
            } else {
                vec![vec![[k.x0, k.y0], [k.x1, k.y0], [k.x1, k.y1], [k.x0, k.y1]]]
            };
            rings.extend(k.holes.iter().cloned());
            let layers = match k.layer {
                Some(l) if l < nl => 1u64 << l,
                Some(_) => 0,
                None => all,
            };
            polys.push(Poly::new(&rings, layers, -2, false, k.tracks, k.vias));
        }
        let mut partner = vec![None; nn];
        for pr in &inp.pairs {
            partner[pr.p] = Some(pr.n);
            partner[pr.n] = Some(pr.p);
        }
        let bbx = [x0 - 1.0, y0 - 1.0, x1 + 1.0, y1 + 1.0];
        let mut pad_bk = Buckets::new(bbx, 1.0);
        for (i, p) in inp.pads.iter().enumerate() {
            pad_bk.insert([p.x - p.hw, p.y - p.hh, p.x + p.hw, p.y + p.hh], i as u32);
        }
        let mut fseg_bk = Buckets::new(bbx, 1.0);
        for (i, s) in inp.fixed.segments.iter().enumerate() {
            fseg_bk.insert(seg_bb(s.a, s.b, s.width / 2.0), i as u32);
        }
        let mut fvia_bk = Buckets::new(bbx, 1.0);
        for (i, v) in inp.fixed.vias.iter().enumerate() {
            fvia_bk.insert([v.x - v.dia / 2.0, v.y - v.dia / 2.0, v.x + v.dia / 2.0, v.y + v.dia / 2.0], i as u32);
        }
        let maxc = inp.nets.iter().map(|n| n.clearance.max(n.pref_clearance.unwrap_or(0.0))).fold(0.0f64, f64::max);
        let maxw = inp.nets.iter().map(|n| n.width.max(n.via_dia.unwrap_or(0.0))).fold(0.0f64, f64::max)
            .max(inp.via.as_ref().map_or(0.0, |v| v.dia))
            .max(inp.fixed.segments.iter().map(|s| s.width).fold(0.0, f64::max))
            .max(inp.fixed.vias.iter().map(|v| v.dia).fold(0.0, f64::max));
        let reach = maxc.max(inp.hole_clearance).max(inp.hole_copper) + 2.0 * maxw + 0.05;
        let ncell = nx * ny;
        let mut r = Router {
            trouble: vec![0; nn],
            partner,
            bundles: Vec::new(),
            bundle_of: vec![None; nn],
            leader: vec![None; nn],
            broad: TKey::default(),
            broad_hard: false,
            stats: Stats::default(),
            g,
            x0,
            y0,
            nx,
            ny,
            nl,
            marg: 0.5 * g, // grid snapping; the exact end geometry is checked again in conflicts()
            hist: vec![0.0; nx * ny * nl],
            scratch: Vec::new(),
            threads: 1,
            pg: Pages::new(nx, ny, nl),
            dead: vec![None; nn],
            net_pads,
            all_pads,
            fsegs_of,
            fvias_of,
            zones_of,
            polys,
            terms: Vec::new(),
            tkeys: Vec::new(),
            vkeys: Vec::new(),
            clock: 0,
            key_budget: usize::MAX,
            pad_bk,
            fseg_bk,
            fvia_bk,
            reach,
            t0: std::time::Instant::now(),
            gen_seg0: inp.fixed.segments.len(),
            gen_via0: inp.fixed.vias.len(),
            fanout_failed: Vec::new(),
            inp,
        };
        r.fanout();
        r.terms = (0..nn).map(|n| r.build_terms(n)).collect();
        r.build_bundles();
        // memory: A* pages of each thread (at most what one search may touch), history, and one cached obstacle raster
        // per (clearance, preferred clearance, width) key and per via key
        let scratch = (Scratch::cap(r.inp.expand_limit, r.pg.count()) * PAGE_BYTES) as f64 + 0.03 * GB;
        let hist = (ncell * nl * if r.inp.broadside.is_some() { 8 } else { 4 }) as f64;
        let tk = (ncell * nl * 4) as f64;
        let vk = (ncell * 2) as f64;
        let mut keys: Vec<(i64, i64, i64)> = Vec::new();
        let mut vkeys: Vec<(i64, i64, i64)> = Vec::new();
        let q = |v: f64| (v * 1e4).round() as i64;
        for n in 0..nn {
            if !r.inp.nets[n].route || r.terms[n].len() < 2 {
                continue;
            }
            let ns = &r.inp.nets[n];
            let pc = ns.pref_clearance.unwrap_or(ns.clearance);
            for t in &r.terms[n] {
                let k = (q(ns.clearance), q(pc), q(t.width));
                if !keys.contains(&k) {
                    keys.push(k);
                }
            }
            let k = (q(ns.clearance), q(r.vdia(n)), q(r.vdrill(n)));
            if r.inp.via.is_some() && nl > 1 && !vkeys.contains(&k) {
                vkeys.push(k);
            }
        }
        let all_keys = keys.len() as f64 * tk + vkeys.len() as f64 * vk;
        let lim = r.inp.mem_limit * GB;
        // as many threads as there are cores, fewer when their pages and all rasters would not fit the limit
        let cores = std::thread::available_parallelism().map_or(1, |n| n.get());
        r.threads = if r.inp.threads > 0 { r.inp.threads } else { cores }.min(r.inp.batch.max(1));
        if lim > 0.0 {
            let room = ((lim - hist - 0.15 * GB - all_keys) / scratch).floor().max(1.0) as usize;
            r.threads = r.threads.min(room);
        }
        r.stats.threads = r.threads;
        let one = scratch + hist + 0.15 * GB;
        let base = r.threads as f64 * scratch + hist + 0.15 * GB;
        let est = if lim > 0.0 { base + all_keys.min((lim - base).max(tk + vk)) } else { base + all_keys };
        r.stats.mem_estimate_gb = est / GB;
        if r.inp.verbose || r.inp.progress {
            eprintln!(
                "memory estimate {:.2} GB: grid {}x{} x {} layers, {} thread(s) x {:.2} GB A*, history {:.2} GB, {} track raster(s) x {:.0} MB, {} via raster(s) x {:.0} MB{}",
                est / GB, nx, ny, nl, r.threads, scratch / GB, hist / GB, keys.len(), tk / 1048576.0, vkeys.len(), vk / 1048576.0,
                if lim > 0.0 { format!(", limit {:.1} GB", r.inp.mem_limit) } else { String::new() }
            );
        }
        if lim > 0.0 && one + tk + vk > lim {
            eprintln!(
                "sxroute: needs at least {:.2} GB, above mem_limit {:.1} GB. Use a coarser grid, fewer routed layers or a higher --mem-limit.",
                (one + tk + vk) / GB, r.inp.mem_limit
            );
            std::process::exit(3);
        }
        if lim > 0.0 {
            r.key_budget = (lim - base).max(tk + vk) as usize;
        }
        r
    }

    /// extra cost per mm of a piece with direction (dx, dy) on layer l (preferred direction)
    fn dir_pen(&self, l: usize, dx: f64, dy: f64) -> f64 {
        let (ax, ay) = (dx.abs(), dy.abs());
        if ax + ay < 1e-12 {
            return 0.0;
        }
        match self.inp.layer_dir.get(l).map(|s| s.as_str()) {
            Some("h") => self.inp.dir_cost * ay / (ax + ay),
            Some("v") => self.inp.dir_cost * ax / (ax + ay),
            _ => 0.0,
        }
    }
    fn has_dir(&self, l: usize) -> bool {
        matches!(self.inp.layer_dir.get(l).map(|s| s.as_str()), Some("h") | Some("v"))
    }
    /// length weighted by the direction cost
    fn wlen(&self, l: usize, a: [f64; 2], b: [f64; 2]) -> f64 {
        norm(sub(b, a)) * (1.0 + self.dir_pen(l, b[0] - a[0], b[1] - a[1]))
    }

    fn elapsed(&self) -> f64 {
        self.t0.elapsed().as_secs_f64()
    }

    fn all_layers(&self) -> u64 {
        (1u64 << self.nl) - 1
    }
    fn pad_mask(&self, i: usize) -> u64 {
        let p = &self.inp.pads[i];
        if p.layers.is_empty() {
            self.all_layers()
        } else {
            p.layers.iter().filter(|&&l| l < self.nl).fold(0, |m, &l| m | (1u64 << l))
        }
    }
    fn fvia_mask(&self, i: usize) -> u64 {
        let v = &self.inp.fixed.vias[i];
        if v.layers.is_empty() {
            self.all_layers()
        } else {
            v.layers.iter().filter(|&&l| l < self.nl).fold(0, |m, &l| m | (1u64 << l))
        }
    }

    /// 2.4 fan-out: each SMD pad of a pour/plane net gets a via within `max` of its centre on a straight
    /// (octilinear) stub, the shortest legal one; first the net's via size, then the fallback sizes
    fn fanout(&mut self) {
        let fo = match self.inp.fanout.clone() {
            Some(f) => f,
            None => return,
        };
        for &n in &fo.nets {
            if n >= self.inp.nets.len() {
                continue;
            }
            let mut sizes = vec![[self.vdia(n), self.vdrill(n)]];
            sizes.extend(fo.vias.iter().copied());
            for &pi in &self.all_pads[n].clone() {
                let p = self.inp.pads[pi].clone();
                if p.layers.is_empty() || !p.target {
                    continue; // through-hole pads reach the plane already
                }
                let l = match p.layers.iter().copied().find(|&l| l < self.nl) {
                    Some(l) => l,
                    None => continue,
                };
                let w = self.inp.nets[n].width.min(2.0 * p.hw.min(p.hh)).max(0.1);
                let mut done = false;
                'size: for sz in &sizes {
                    let (vd, vdr) = (sz[0], sz[1]);
                    // candidates along the 8 directions, from just outside the pad to `max`, shortest first
                    let mut cands: Vec<(f64, usize, [f64; 2])> = Vec::new();
                    for (k, &(di, dj)) in DIRS.iter().enumerate() {
                        let u = unit([di as f64, dj as f64]);
                        let mut t = self.g;
                        while t <= fo.max + 1e-9 {
                            let v = add([p.x, p.y], mul(u, t));
                            if p.dist(v[0], v[1]) >= vd / 2.0 + 0.05 {
                                cands.push((t, (k + 1) % 2, v)); // diagonals first on equal length (dog-bone)
                            }
                            t += self.g;
                        }
                    }
                    cands.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.cmp(&b.1)));
                    for (_, _, v) in cands {
                        let stub = Seg { l, w, a: [p.x, p.y], b: v };
                        if self.via_bad_sz(n, v, vd, vdr, false, 1e-6) || self.seg_bad(n, &stub, false, 1e-6) {
                            continue;
                        }
                        let si = self.inp.fixed.segments.len();
                        self.inp.fixed.segments.push(FixedSeg { net: n as i64, layer: l, width: w, a: stub.a, b: v });
                        self.fseg_bk.insert(seg_bb(stub.a, v, w / 2.0), si as u32);
                        self.fsegs_of[n].push(si);
                        let vi = self.inp.fixed.vias.len();
                        self.inp.fixed.vias.push(FixedVia { net: n as i64, x: v[0], y: v[1], dia: vd, drill: vdr, layers: Vec::new() });
                        self.fvia_bk.insert([v[0] - vd / 2.0, v[1] - vd / 2.0, v[0] + vd / 2.0, v[1] + vd / 2.0], vi as u32);
                        self.fvias_of[n].push(vi);
                        self.stats.fanout_vias += 1;
                        done = true;
                        break 'size;
                    }
                }
                if !done {
                    self.fanout_failed.push((n, pi));
                }
            }
        }
        if self.inp.verbose || self.inp.progress {
            eprintln!("fan-out: {} vias, {} pads without", self.stats.fanout_vias, self.fanout_failed.len());
        }
    }

    /// terminals of net n: pads, fixed copper and kept zones of the net joined by geometric contact (union-find),
    /// and pads that share a `join` id. A group counts as a terminal when it holds a target pad or fixed copper.
    fn build_terms(&self, n: usize) -> Vec<Terminal> {
        let mut items: Vec<Item> = Vec::new();
        items.extend(self.all_pads[n].iter().map(|&i| Item::Pad(i)));
        items.extend(self.fsegs_of[n].iter().map(|&i| Item::FSeg(i)));
        items.extend(self.fvias_of[n].iter().map(|&i| Item::FVia(i)));
        items.extend(self.zones_of[n].iter().map(|&i| Item::Poly(i)));
        let k = items.len();
        let mut par: Vec<usize> = (0..k).collect();
        fn find(par: &mut [usize], mut i: usize) -> usize {
            while par[i] != i {
                par[i] = par[par[i]];
                i = par[i];
            }
            i
        }
        let bbm = |it: Item| -> ([f64; 4], u64) {
            match it {
                Item::Pad(i) => {
                    let p = &self.inp.pads[i];
                    ([p.x - p.hw, p.y - p.hh, p.x + p.hw, p.y + p.hh], self.pad_mask(i))
                }
                Item::FSeg(i) => {
                    let s = &self.inp.fixed.segments[i];
                    (seg_bb(s.a, s.b, s.width / 2.0), if s.layer < self.nl { 1u64 << s.layer } else { 0 })
                }
                Item::FVia(i) => {
                    let v = &self.inp.fixed.vias[i];
                    ([v.x - v.dia / 2.0, v.y - v.dia / 2.0, v.x + v.dia / 2.0, v.y + v.dia / 2.0], self.fvia_mask(i))
                }
                Item::Poly(i) => (self.polys[i].bb, self.polys[i].layers),
            }
        };
        let e = 1e-4;
        let touch = |a: Item, b: Item| -> bool {
            let ((ba, ma), (bb, mb)) = (bbm(a), bbm(b));
            if ma & mb == 0 || ba[0] > bb[2] + e || bb[0] > ba[2] + e || ba[1] > bb[3] + e || bb[1] > ba[3] + e {
                return false;
            }
            match (a, b) {
                (Item::Pad(i), Item::Pad(j)) => {
                    let (p, q) = (&self.inp.pads[i], &self.inp.pads[j]);
                    p.join.is_some() && p.join == q.join
                }
                (Item::Pad(i), Item::FSeg(j)) | (Item::FSeg(j), Item::Pad(i)) => {
                    let s = &self.inp.fixed.segments[j];
                    self.inp.pads[i].seg_dist(s.a, s.b) <= s.width / 2.0 + e
                }
                (Item::Pad(i), Item::FVia(j)) | (Item::FVia(j), Item::Pad(i)) => {
                    let v = &self.inp.fixed.vias[j];
                    self.inp.pads[i].dist(v.x, v.y) <= v.dia / 2.0 + e
                }
                (Item::Pad(i), Item::Poly(z)) | (Item::Poly(z), Item::Pad(i)) => {
                    let (p, pz) = (&self.inp.pads[i], &self.polys[z]);
                    pz.inside([p.x, p.y])
                        || pz.edges_near([p.x - p.hw, p.y - p.hh, p.x + p.hw, p.y + p.hh], e).iter().any(|&k| {
                            let (u, v) = pz.edges[k as usize];
                            p.seg_dist(u, v) <= e
                        })
                }
                (Item::FSeg(i), Item::FSeg(j)) => {
                    let (s, t) = (&self.inp.fixed.segments[i], &self.inp.fixed.segments[j]);
                    seg_seg(s.a, s.b, t.a, t.b) <= (s.width + t.width) / 2.0 + e
                }
                (Item::FSeg(i), Item::FVia(j)) | (Item::FVia(j), Item::FSeg(i)) => {
                    let (s, v) = (&self.inp.fixed.segments[i], &self.inp.fixed.vias[j]);
                    dist_pt_seg(v.x, v.y, s.a[0], s.a[1], s.b[0], s.b[1]) <= (s.width + v.dia) / 2.0 + e
                }
                (Item::FSeg(i), Item::Poly(z)) | (Item::Poly(z), Item::FSeg(i)) => {
                    let s = &self.inp.fixed.segments[i];
                    self.polys[z].seg_closer(s.a, s.b, s.width / 2.0 + e)
                }
                (Item::FVia(i), Item::FVia(j)) => {
                    let (v, u) = (&self.inp.fixed.vias[i], &self.inp.fixed.vias[j]);
                    norm(sub([v.x, v.y], [u.x, u.y])) <= (v.dia + u.dia) / 2.0 + e
                }
                (Item::FVia(i), Item::Poly(z)) | (Item::Poly(z), Item::FVia(i)) => {
                    let v = &self.inp.fixed.vias[i];
                    self.polys[z].pt_closer([v.x, v.y], v.dia / 2.0 + e)
                }
                (Item::Poly(_), Item::Poly(_)) => false,
            }
        };
        // pads with a join id: joined directly (they need not overlap)
        let mut by_join: FxMap<i64, usize> = FxMap::default();
        for (ii, it) in items.iter().enumerate() {
            if let Item::Pad(i) = it {
                if let Some(j) = self.inp.pads[*i].join {
                    match by_join.get(&j) {
                        Some(&f) => {
                            let (a, b) = (find(&mut par, ii), find(&mut par, f));
                            par[a] = b;
                        }
                        None => {
                            by_join.insert(j, ii);
                        }
                    }
                }
            }
        }
        for i in 0..k {
            for j in (i + 1)..k {
                if let (Item::Pad(_), Item::Pad(_)) = (items[i], items[j]) {
                    continue;
                }
                if touch(items[i], items[j]) {
                    let (a, b) = (find(&mut par, i), find(&mut par, j));
                    if a != b {
                        par[a] = b;
                    }
                }
            }
        }
        let wn = self.inp.nets[n].width;
        let mut groups: FxMap<usize, Terminal> = FxMap::default();
        let mut order: Vec<usize> = Vec::new();
        for i in 0..k {
            let rt = find(&mut par, i);
            if !groups.contains_key(&rt) {
                order.push(rt);
            }
            let t = groups.entry(rt).or_default();
            match items[i] {
                Item::Pad(p) => {
                    t.pads.push(p);
                    if self.inp.pads[p].target {
                        t.targets.push(p);
                    }
                }
                Item::FSeg(s) => t.fsegs.push(s),
                Item::FVia(v) => t.fvias.push(v),
                Item::Poly(z) => t.zones.push(z),
            }
        }
        let mut out = Vec::new();
        for rt in order {
            let mut t = groups.remove(&rt).unwrap();
            if t.targets.is_empty() && t.fsegs.is_empty() && t.fvias.is_empty() {
                continue;
            }
            t.width = t.targets.iter().map(|&p| self.inp.pads[p].width.unwrap_or(wn).min(wn)).fold(wn, f64::min);
            out.push(t);
        }
        out
    }

    /// a point that stands for a terminal (reports, area rip-up)
    fn term_pos(&self, n: usize, t: usize) -> [f64; 2] {
        let tm = &self.terms[n][t];
        if let Some(&p) = tm.targets.first().or(tm.pads.first()) {
            return [self.inp.pads[p].x, self.inp.pads[p].y];
        }
        if let Some(&s) = tm.fsegs.first() {
            return self.inp.fixed.segments[s].a;
        }
        if let Some(&v) = tm.fvias.first() {
            return [self.inp.fixed.vias[v].x, self.inp.fixed.vias[v].y];
        }
        [0.0, 0.0]
    }

    fn xy(&self, c: usize) -> (f64, f64) {
        (self.x0 + (c % self.nx) as f64 * self.g, self.y0 + (c / self.nx) as f64 * self.g)
    }
    fn cell(&self, x: f64, y: f64) -> Option<usize> {
        let i = ((x - self.x0) / self.g).round();
        let j = ((y - self.y0) / self.g).round();
        if i < 0.0 || j < 0.0 || i as usize >= self.nx || j as usize >= self.ny {
            return None;
        }
        Some(j as usize * self.nx + i as usize)
    }

    /// visit the cells whose centre lies within r of the shape given by dist()
    fn stamp_area<F: Fn(f64, f64) -> f64, G: FnMut(usize)>(&self, bb: [f64; 4], r: f64, dist: F, mut set: G) {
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
    fn poly_cells(&self, p: &Poly, r: f64, f: &mut dyn FnMut(usize)) {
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
        let mut bits = vec![0u64; (wi * wj + 63) / 64];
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
                self.stamp_area(seg_bb(a, b, 0.0), r, |x, y| dist_pt_seg(x, y, a[0], a[1], b[0], b[1]), |c| {
                    let (i, j) = (c % self.nx, c / self.nx);
                    if i >= i0 && i <= i1 && j >= j0 && j <= j1 {
                        let k = (j - j0) * wi + (i - i0);
                        bits[k >> 6] |= 1u64 << (k & 63);
                    }
                });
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

    fn pclr(&self, a: usize, b: i64) -> f64 {
        self.pcls(a as i64).max(self.pcls(b))
    }
    /// own clearance of a net (0 for no net)
    fn cls(&self, m: i64) -> f64 {
        if m < 0 || m as usize >= self.inp.nets.len() {
            0.0
        } else {
            self.inp.nets[m as usize].clearance
        }
    }
    fn pcls(&self, m: i64) -> f64 {
        if m < 0 || m as usize >= self.inp.nets.len() {
            0.0
        } else {
            let n = &self.inp.nets[m as usize];
            n.pref_clearance.unwrap_or(n.clearance)
        }
    }

    fn vdia(&self, n: usize) -> f64 {
        self.inp.nets[n].via_dia.or(self.inp.via.as_ref().map(|v| v.dia)).unwrap_or(0.0)
    }
    fn vdrill(&self, n: usize) -> f64 {
        self.inp.nets[n].via_drill.or(self.inp.via.as_ref().map(|v| v.drill)).unwrap_or(0.0)
    }

    /// least centre distance of a via of net a to a via of net b: copper clearance or hole-to-hole, the larger
    fn via_via(&self, a: usize, b: usize) -> f64 {
        (self.clr(a, b as i64) + self.vdia(a) / 2.0 + self.vdia(b) / 2.0).max(self.inp.hole_clearance + self.vdrill(a) / 2.0 + self.vdrill(b) / 2.0)
    }

    /// least distance from the centre of a via of net v to the copper edge of net t: copper clearance from the
    /// via pad, or hole clearance from the drill, the larger
    fn via_cu(&self, v: usize, t: usize) -> f64 {
        (self.clr(v, t as i64) + self.vdia(v) / 2.0).max(self.inp.hole_copper + self.vdrill(v) / 2.0)
    }

    fn clr(&self, a: usize, b: i64) -> f64 {
        self.cls(a as i64).max(self.cls(b))
    }

    // -------------------------------------------------------------- obstacle raster cache

    fn static_items(&self) -> Vec<Item> {
        let mut v: Vec<Item> = (0..self.inp.pads.len()).map(Item::Pad).collect();
        v.extend((0..self.inp.fixed.segments.len()).map(Item::FSeg));
        v.extend((0..self.inp.fixed.vias.len()).map(Item::FVia));
        v.extend((0..self.polys.len()).map(Item::Poly));
        v
    }
    fn own_items(&self, n: usize) -> Vec<Item> {
        let mut v: Vec<Item> = self.all_pads[n].iter().map(|&i| Item::Pad(i)).collect();
        v.extend(self.fsegs_of[n].iter().map(|&i| Item::FSeg(i)));
        v.extend(self.fvias_of[n].iter().map(|&i| Item::FVia(i)));
        v.extend(self.zones_of[n].iter().map(|&i| Item::Poly(i)));
        v
    }

    fn stamp_static_t<F: FnMut(usize, usize, usize)>(&self, k: [f64; 3], it: Item, f_: &mut F) {
        let ([c, pc, w], mg) = (k, self.marg);
        match it {
            Item::Pad(i) => {
                let p = &self.inp.pads[i];
                let (rh, rp) = (c.max(self.cls(p.net)) + w / 2.0 + mg, pc.max(self.pcls(p.net)) + w / 2.0 + mg);
                let bb = [p.x - p.hw, p.y - p.hh, p.x + p.hw, p.y + p.hh];
                for l in 0..self.nl {
                    if p.on(l) {
                        self.stamp_area(bb, rh, |x, y| p.dist(x, y), |cc| f_(l, cc, HARD));
                        self.stamp_area(bb, rp, |x, y| p.dist(x, y), |cc| f_(l, cc, NEAR));
                    }
                }
            }
            Item::FSeg(i) => {
                let f = &self.inp.fixed.segments[i];
                if f.layer >= self.nl {
                    return;
                }
                let l = f.layer;
                let rh = c.max(self.cls(f.net)) + w / 2.0 + f.width / 2.0 + self.inp.fixed_margin * self.g - 1e-4;
                let rp = pc.max(self.pcls(f.net)) + w / 2.0 + f.width / 2.0 + mg;
                let bb = seg_bb(f.a, f.b, 0.0);
                let d = |x: f64, y: f64| dist_pt_seg(x, y, f.a[0], f.a[1], f.b[0], f.b[1]);
                self.stamp_area(bb, rh, d, |cc| f_(l, cc, HARD));
                self.stamp_area(bb, rp, d, |cc| f_(l, cc, NEAR));
            }
            Item::FVia(i) => {
                let v = &self.inp.fixed.vias[i];
                let m = self.fvia_mask(i);
                let rh = (c.max(self.cls(v.net)) + v.dia / 2.0).max(self.inp.hole_copper + v.drill / 2.0) + w / 2.0 + self.inp.fixed_margin * self.g - 1e-4;
                let rp = pc.max(self.pcls(v.net)) + v.dia / 2.0 + w / 2.0 + mg;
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
                        let (rh, rp) = (c.max(self.cls(p.net)) + w / 2.0 + mg, pc.max(self.pcls(p.net)) + w / 2.0 + mg);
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
    fn stamp_route_t<F: FnMut(usize, usize, usize)>(&self, k: [f64; 3], m: usize, rt: &Route, soft: bool, near: bool, f_: &mut F) {
        let ([c, pc, w], mg) = (k, self.marg);
        for sg in &rt.segs {
            let bb = seg_bb(sg.a, sg.b, 0.0);
            let d = |x: f64, y: f64| dist_pt_seg(x, y, sg.a[0], sg.a[1], sg.b[0], sg.b[1]);
            let l = sg.l;
            if soft {
                let r = c.max(self.cls(m as i64)) + w / 2.0 + sg.w / 2.0 + mg;
                self.stamp_area(bb, r, d, |cc| f_(l, cc, SOFT));
            }
            if near {
                let r = pc.max(self.pcls(m as i64)) + w / 2.0 + sg.w / 2.0 + mg;
                self.stamp_area(bb, r, d, |cc| f_(l, cc, SNEAR));
            }
        }
        if soft && self.inp.via.is_some() {
            let rv = (c.max(self.cls(m as i64)) + self.vdia(m) / 2.0).max(self.inp.hole_copper + self.vdrill(m) / 2.0) + w / 2.0 + mg;
            for p in &rt.vias {
                for l in 0..self.nl {
                    self.stamp_area([p[0], p[1], p[0], p[1]], rv, |x, y| ((x - p[0]).powi(2) + (y - p[1]).powi(2)).sqrt(), |cc| {
                        f_(l, cc, SOFT)
                    });
                }
            }
        }
    }

    fn build_tkey(&self, c: f64, pc: f64, w: f64) -> TKey {
        let n = self.nx * self.ny * self.nl;
        let nc = self.nx * self.ny;
        let mut k = TKey {
            c,
            pc,
            w,
            cells: vec![[0; 4]; n],
            stamped: vec![Route::default(); self.inp.nets.len()],
            used: 0,
            pinned: false,
        };
        let re = self.inp.edge_clearance + w / 2.0 + self.marg;
        self.edge_cells(re, &mut |cc| {
            for l in 0..self.nl {
                bump(&mut k.cells[l * nc + cc][HARD], 1);
            }
        });
        for it in self.static_items() {
            self.stamp_static_t([c, pc, w], it, &mut |l, cc, q| bump(&mut k.cells[l * nc + cc][q], 1));
        }
        k
    }

    /// cells closer than re to the board outline
    fn edge_cells(&self, re: f64, f: &mut dyn FnMut(usize)) {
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

    fn stamp_static_v<F: FnMut(usize)>(&self, k: [f64; 3], it: Item, f_: &mut F) {
        let ([c, vd, vdr], mg) = (k, self.marg);
        match it {
            Item::Pad(i) => {
                let p = &self.inp.pads[i];
                let r = c.max(self.cls(p.net)) + vd / 2.0 + mg;
                self.stamp_area([p.x - p.hw, p.y - p.hh, p.x + p.hw, p.y + p.hh], r, |x, y| p.dist(x, y), |cc| f_(cc));
            }
            Item::FSeg(i) => {
                let f = &self.inp.fixed.segments[i];
                if f.layer >= self.nl {
                    return;
                }
                let r = (c.max(self.cls(f.net)) + vd / 2.0).max(self.inp.hole_copper + vdr / 2.0) + f.width / 2.0 + self.inp.fixed_margin * self.g - 1e-4;
                self.stamp_area(seg_bb(f.a, f.b, 0.0), r, |x, y| dist_pt_seg(x, y, f.a[0], f.a[1], f.b[0], f.b[1]), |cc| f_(cc));
            }
            Item::FVia(i) => {
                let v = &self.inp.fixed.vias[i];
                let r = (c.max(self.cls(v.net)) + vd / 2.0 + v.dia / 2.0).max(self.inp.hole_clearance + vdr / 2.0 + v.drill / 2.0) + self.inp.fixed_margin * self.g - 1e-4;
                self.stamp_area([v.x, v.y, v.x, v.y], r, |x, y| ((x - v.x).powi(2) + (y - v.y).powi(2)).sqrt(), |cc| f_(cc));
            }
            Item::Poly(i) => {
                let p = &self.polys[i];
                if p.layers == 0 {
                    return;
                }
                if p.zone {
                    self.poly_cells(p, c.max(self.cls(p.net)) + vd / 2.0 + mg, &mut |cc| f_(cc));
                } else if p.vias {
                    self.poly_cells(p, vd / 2.0 + mg, &mut |cc| f_(cc));
                }
            }
        }
    }

    fn stamp_route_v<F: FnMut(usize)>(&self, k: [f64; 3], m: usize, rt: &Route, f_: &mut F) {
        let ([c, vd, vdr], mg) = (k, self.marg);
        let cm = c.max(self.cls(m as i64));
        for sg in &rt.segs {
            let r = (cm + vd / 2.0).max(self.inp.hole_copper + vdr / 2.0) + sg.w / 2.0 + mg;
            self.stamp_area(seg_bb(sg.a, sg.b, 0.0), r, |x, y| dist_pt_seg(x, y, sg.a[0], sg.a[1], sg.b[0], sg.b[1]), |cc| f_(cc));
        }
        let r2 = (cm + vd / 2.0 + self.vdia(m) / 2.0).max(self.inp.hole_clearance + vdr / 2.0 + self.vdrill(m) / 2.0) + mg;
        for p in &rt.vias {
            self.stamp_area([p[0], p[1], p[0], p[1]], r2, |x, y| ((x - p[0]).powi(2) + (y - p[1]).powi(2)).sqrt(), |cc| f_(cc));
        }
    }

    fn build_vkey(&self, c: f64, vd: f64, vdr: f64) -> VKey {
        let nc = self.nx * self.ny;
        let mut k = VKey { c, vd, vdr, cells: vec![[0; 2]; nc], stamped: vec![Route::default(); self.inp.nets.len()], used: 0, pinned: false };
        self.edge_cells(self.inp.edge_clearance + vd / 2.0 + self.marg, &mut |cc| bump(&mut k.cells[cc][VHARD], 1));
        for it in self.static_items() {
            self.stamp_static_v([c, vd, vdr], it, &mut |cc| bump(&mut k.cells[cc][VHARD], 1));
        }
        k
    }

    fn key_bytes(&self) -> usize {
        self.tkeys.iter().filter(|k| !k.cells.is_empty()).count() * self.nx * self.ny * self.nl * 4
            + self.vkeys.iter().filter(|k| !k.cells.is_empty()).count() * self.nx * self.ny * 2
    }

    /// drop least recently used rasters (not in use) until `need` more bytes fit the budget
    fn evict(&mut self, need: usize) {
        while self.key_bytes() + need > self.key_budget {
            let t = self.tkeys.iter().enumerate().filter(|(_, k)| !k.pinned && !k.cells.is_empty()).min_by_key(|(_, k)| k.used).map(|(i, k)| (i, k.used));
            let v = self.vkeys.iter().enumerate().filter(|(_, k)| !k.pinned && !k.cells.is_empty()).min_by_key(|(_, k)| k.used).map(|(i, k)| (i, k.used));
            match (t, v) {
                (Some((i, ut)), Some((_, uv))) if ut <= uv => self.tkeys[i] = TKey { c: self.tkeys[i].c, pc: self.tkeys[i].pc, w: self.tkeys[i].w, ..Default::default() },
                (Some((i, _)), None) => self.tkeys[i] = TKey { c: self.tkeys[i].c, pc: self.tkeys[i].pc, w: self.tkeys[i].w, ..Default::default() },
                (_, Some((j, _))) => self.vkeys[j] = VKey { c: self.vkeys[j].c, vd: self.vkeys[j].vd, vdr: self.vkeys[j].vdr, ..Default::default() },
                (None, None) => break,
            }
        }
    }

    fn get_tkey(&mut self, c: f64, pc: f64, w: f64) -> usize {
        self.clock += 1;
        let eq = |a: f64, b: f64| (a - b).abs() < 1e-9;
        let i = match self.tkeys.iter().position(|k| eq(k.c, c) && eq(k.pc, pc) && eq(k.w, w)) {
            Some(i) => i,
            None => {
                self.tkeys.push(TKey { c, pc, w, ..Default::default() });
                self.tkeys.len() - 1
            }
        };
        if self.tkeys[i].cells.is_empty() {
            self.evict(self.nx * self.ny * self.nl * 4);
            self.tkeys[i] = self.build_tkey(c, pc, w);
            self.stats.rasters_built += 1;
        }
        self.tkeys[i].used = self.clock;
        i
    }

    fn get_vkey(&mut self, c: f64, vd: f64, vdr: f64) -> usize {
        self.clock += 1;
        let eq = |a: f64, b: f64| (a - b).abs() < 1e-9;
        let i = match self.vkeys.iter().position(|k| eq(k.c, c) && eq(k.vd, vd) && eq(k.vdr, vdr)) {
            Some(i) => i,
            None => {
                self.vkeys.push(VKey { c, vd, vdr, ..Default::default() });
                self.vkeys.len() - 1
            }
        };
        if self.vkeys[i].cells.is_empty() {
            self.evict(self.nx * self.ny * 2);
            self.vkeys[i] = self.build_vkey(c, vd, vdr);
            self.stats.rasters_built += 1;
        }
        self.vkeys[i].used = self.clock;
        i
    }

    /// bring the routed copper in a key up to date with `routes`
    fn sync_t(&mut self, ki: usize, routes: &[Route]) {
        let mut k = std::mem::take(&mut self.tkeys[ki]);
        let nc = self.nx * self.ny;
        let key = [k.c, k.pc, k.w];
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
    fn sync_v(&mut self, vi: usize, routes: &[Route]) {
        let mut k = std::mem::take(&mut self.vkeys[vi]);
        let key = [k.c, k.vd, k.vdr];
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
    fn patch_t(&self, ki: usize, n: usize, p: &mut Patch<4>) {
        let k = &self.tkeys[ki];
        let nc = self.nx * self.ny;
        let key = [k.c, k.pc, k.w];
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
    fn mates(&self, n: usize) -> Vec<usize> {
        self.bundle_of[n].map_or(Vec::new(), |b| self.bundles[b].iter().copied().filter(|&m| m != n).collect())
    }
    fn mate_cells(&self, n: usize, routes: &[Route]) -> FxSet<u32> {
        let mut v: FxSet<u32> = FxSet::default();
        for m in self.mates(n) {
            for s in &routes[m].segs {
                self.stamp_area(seg_bb(s.a, s.b, 0.0), 0.75 * self.g, |x, y| dist_pt_seg(x, y, s.a[0], s.a[1], s.b[0], s.b[1]), |c| {
                    v.insert(c as u32);
                });
            }
        }
        v
    }

    fn dir4(a: [f64; 2], b: [f64; 2]) -> usize {
        (((b[1] - a[1]).atan2(b[0] - a[0]) / std::f64::consts::FRAC_PI_4).round() as i64).rem_euclid(4) as usize
    }
    fn stamp_dir<F: FnMut(usize, usize, usize)>(&self, l: usize, w: f64, a: [f64; 2], b: [f64; 2], f: &mut F) {
        if !same(a, b) {
            let d = Self::dir4(a, b);
            self.stamp_area(seg_bb(a, b, 0.0), w / 2.0 + self.marg, |x, y| dist_pt_seg(x, y, a[0], a[1], b[0], b[1]), |c| f(l, c, d));
        }
    }
    fn sync_b(&mut self, routes: &[Route]) {
        let mut k = std::mem::take(&mut self.broad);
        let nc = self.nx * self.ny;
        if k.cells.is_empty() {
            k.cells = vec![[0; 4]; nc * self.nl];
            k.stamped = vec![Route::default(); routes.len()];
            for f in self.inp.fixed.segments.iter().filter(|f| f.layer < self.nl) {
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
    fn patch_b(&self, n: usize, p: &mut Patch<4>) {
        let nc = self.nx * self.ny;
        p.reset(self.pg.count());
        let mut f = |l: usize, c: usize, q: usize| bump(&mut p.at(&self.pg, &self.broad.cells, nc, l, c)[q], -1);
        for &i in &self.fsegs_of[n] {
            let g = &self.inp.fixed.segments[i];
            if g.layer < self.nl {
                self.stamp_dir(g.layer, g.width, g.a, g.b, &mut f);
            }
        }
        for g in &self.broad.stamped[n].segs {
            self.stamp_dir(g.l, g.w, g.a, g.b, &mut f);
        }
    }

    /// Runs of two nets on top of each other on facing layers: (net, net, longest connected run in mm, segment pairs of
    /// it as in conflicts()). Fixed copper takes part with its net, or -1; `only`: runs with this net.
    #[allow(clippy::type_complexity)]
    fn broad_runs(&self, routes: &[Route], only: Option<usize>) -> Vec<(i64, i64, f64, Vec<(usize, usize, usize, usize)>)> {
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
            if only.map_or(false, |o| s.0 != o as i64) {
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
                    if d(p) <= d(q) { x1 = q } else { x0 = p }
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
                        if d(c) <= need { i = c } else { o = c }
                    }
                    i
                };
                let (lo, hi) = (edge(0.0), edge(ls));
                if hi - lo < 1e-3 {
                    continue;
                }
                let (a, b) = if s.0 <= t.0 { (s, t) } else { (t, s) };
                let cf = if a.1 == fixed { (b.0 as usize, b.1, b.0 as usize, fixed) } else if b.1 == fixed { (a.0 as usize, a.1, a.0 as usize, fixed) } else { (a.0 as usize, a.1, b.0 as usize, b.1) };
                per.entry((a.0, b.0)).or_default().push((k, lo, hi, cf));
            }
        }
        // pieces that meet (around a common bend) are one run
        per.into_iter().map(|((a, b), mut raw)| {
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
            let mut par: Vec<usize> = (0..ps.len()).collect();
            fn find(par: &mut [usize], mut i: usize) -> usize {
                while par[i] != i {
                    par[i] = par[par[i]];
                    i = par[i];
                }
                i
            }
            for i in 0..ps.len() {
                for j in 0..i {
                    let (p, q) = (&ps[i], &ps[j]);
                    if seg_seg(p.0, p.1, q.0, q.1) < p.2.max(q.2) {
                        let (x, y) = (find(&mut par, i), find(&mut par, j));
                        par[x] = y;
                    }
                }
            }
            let mut len = vec![0.0; ps.len()];
            for i in 0..ps.len() {
                len[find(&mut par, i)] += norm(sub(ps[i].1, ps[i].0));
            }
            let top = (0..ps.len()).max_by(|&x, &y| len[x].partial_cmp(&len[y]).unwrap()).unwrap();
            let cf = (0..ps.len()).filter(|&i| find(&mut par, i) == top).flat_map(|i| ps[i].3.clone()).collect();
            (a, b, len[top], cf)
        }).collect()
    }

    /// the bundles in routing order, and who follows whom
    fn build_bundles(&mut self) {
        for b in self.inp.bundles.clone() {
            let mut m: Vec<usize> = Vec::new();
            for &n in &b.nets {
                if n < self.inp.nets.len() && self.inp.nets[n].route && self.terms[n].len() > 1 && self.partner[n].is_none() && self.bundle_of[n].is_none() && !m.contains(&n) {
                    m.push(n);
                }
            }
            if m.len() < 2 {
                continue;
            }
            if b.order == "auto" {
                // the part that most members have a pad on; its pins along the longer side of their box
                let mut cnt: std::collections::BTreeMap<&str, usize> = std::collections::BTreeMap::new();
                for &n in &m {
                    let mut parts: Vec<&str> = self.all_pads[n].iter().map(|&p| self.inp.pads[p].part.as_str()).filter(|p| !p.is_empty()).collect();
                    parts.sort_unstable();
                    parts.dedup();
                    parts.into_iter().for_each(|p| *cnt.entry(p).or_default() += 1);
                }
                let src = cnt.iter().max_by(|a, b| a.1.cmp(b.1).then(b.0.cmp(a.0))).map(|(p, _)| p.to_string()).unwrap_or_default();
                let at = |n: usize| -> [f64; 2] {
                    let ps = &self.all_pads[n];
                    let p = ps.iter().find(|&&p| !src.is_empty() && self.inp.pads[p].part == src).or(ps.first());
                    p.map_or([0.0, 0.0], |&p| [self.inp.pads[p].x, self.inp.pads[p].y])
                };
                let sp = |k: usize| m.iter().map(|&n| at(n)[k]).fold(f64::MIN, f64::max) - m.iter().map(|&n| at(n)[k]).fold(f64::MAX, f64::min);
                let ax = if sp(0) >= sp(1) { 0 } else { 1 };
                let mut key: Vec<(f64, f64, usize)> = m.iter().map(|&n| (at(n)[ax], at(n)[1 - ax], n)).collect();
                key.sort_by(|a, b| a.partial_cmp(b).unwrap());
                m = key.into_iter().map(|k| k.2).collect();
            }
            for (k, &n) in m.iter().enumerate() {
                self.bundle_of[n] = Some(self.bundles.len());
                if k > 0 {
                    self.leader[n] = Some((m[k - 1], b.gap));
                }
            }
            self.bundles.push(m);
        }
    }

    /// crossings between members of a bundle: seen from above, and on the same layer
    fn bundle_crossings(&self, b: &[usize], routes: &[Route]) -> (usize, usize) {
        let x = self.crossing_segs(b, routes);
        (x.len(), x.iter().filter(|c| routes[c.0].segs[c.1].l == routes[c.2].segs[c.3].l).count())
    }
    fn crossing_segs(&self, b: &[usize], routes: &[Route]) -> Vec<(usize, usize, usize, usize)> {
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
    fn patch_v(&self, vi: usize, n: usize, p: &mut Patch<2>) {
        let k = &self.vkeys[vi];
        let nc = self.nx * self.ny;
        let key = [k.c, k.vd, k.vdr];
        p.reset(self.pg.npx * self.pg.npy);
        for it in self.own_items(n) {
            self.stamp_static_v(key, it, &mut |cc| bump(&mut p.at(&self.pg, &k.cells, nc, 0, cc)[VHARD], -1));
        }
        self.stamp_route_v(key, n, &k.stamped[n], &mut |cc| bump(&mut p.at(&self.pg, &k.cells, nc, 0, cc)[VSOFT], -1));
        // no via inside a pad of this net either (via-in-pad), SMD pads only
        for &i in &self.all_pads[n] {
            let q = &self.inp.pads[i];
            if !q.layers.is_empty() {
                self.stamp_area([q.x - q.hw, q.y - q.hh, q.x + q.hw, q.y + q.hh], k.vd / 2.0 + 0.05, |x, y| q.dist(x, y), |cc| {
                    bump(&mut p.at(&self.pg, &k.cells, nc, 0, cc)[VHARD], 1)
                });
            }
        }
    }

    /// build and sync every raster the nets `ns` need (kept in memory until the next call)
    fn prep(&mut self, ns: &[usize], routes: &[Route]) {
        self.tkeys.iter_mut().for_each(|k| k.pinned = false);
        self.vkeys.iter_mut().for_each(|k| k.pinned = false);
        let (mut ts, mut vs): (Vec<usize>, Vec<usize>) = (Vec::new(), Vec::new());
        for &n in ns {
            if self.terms[n].len() < 2 {
                continue;
            }
            let (c, pc) = (self.inp.nets[n].clearance, self.pcls(n as i64));
            for w in self.widths(n) {
                let k = self.get_tkey(c, pc, w);
                self.tkeys[k].pinned = true;
                if !ts.contains(&k) {
                    ts.push(k);
                }
            }
            if self.inp.via.is_some() && self.nl > 1 {
                let k = self.get_vkey(c, self.vdia(n), self.vdrill(n));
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

    /// the track widths net n is routed with
    fn widths(&self, n: usize) -> Vec<f64> {
        let mut v: Vec<f64> = Vec::new();
        for t in &self.terms[n] {
            if !v.iter().any(|w| (w - t.width).abs() < 1e-9) {
                v.push(t.width);
            }
        }
        v
    }
    fn find_tkey(&self, c: f64, pc: f64, w: f64) -> usize {
        let eq = |a: f64, b: f64| (a - b).abs() < 1e-9;
        self.tkeys.iter().position(|k| eq(k.c, c) && eq(k.pc, pc) && eq(k.w, w)).expect("raster not prepared")
    }
    fn find_vkey(&self, c: f64, vd: f64, vdr: f64) -> usize {
        let eq = |a: f64, b: f64| (a - b).abs() < 1e-9;
        self.vkeys.iter().position(|k| eq(k.c, c) && eq(k.vd, vd) && eq(k.vdr, vdr)).expect("raster not prepared")
    }

    /// route one net
    fn route_one(&mut self, n: usize, routes: &[Route], pf: f32, strict: bool) -> Route {
        self.route_batch(&[n], routes, pf, strict).pop().unwrap()
    }

    /// route several nets at the same time, each against the same `routes` (they do not see each other's new
    /// copper). The result depends on the batch, never on the number of threads.
    fn route_batch(&mut self, ns: &[usize], routes: &[Route], pf: f32, strict: bool) -> Vec<Route> {
        self.prep(ns, routes);
        let nth = self.threads.min(ns.len()).max(1);
        let mut scr = std::mem::take(&mut self.scratch);
        while scr.len() < nth {
            scr.push(Scratch::default());
        }
        let mut res: Vec<Option<(Route, Vec<bool>)>> = vec![None; ns.len()];
        if nth == 1 {
            for (k, &n) in ns.iter().enumerate() {
                res[k] = Some(self.route_net(&mut scr[0], n, routes, pf, strict));
            }
        } else {
            let next = std::sync::atomic::AtomicUsize::new(0);
            let out = std::sync::Mutex::new(&mut res);
            let me = &*self;
            std::thread::scope(|sp| {
                for sc in scr.iter_mut().take(nth) {
                    let (next, out) = (&next, &out);
                    sp.spawn(move || loop {
                        let k = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                        if k >= ns.len() {
                            break;
                        }
                        let r = me.route_net(sc, ns[k], routes, pf, strict);
                        out.lock().unwrap()[k] = Some(r);
                    });
                }
            });
        }
        for sc in &mut scr {
            self.stats.expanded += std::mem::take(&mut sc.expanded);
            self.stats.searches += std::mem::take(&mut sc.searches);
            self.stats.widened += std::mem::take(&mut sc.widened);
            self.stats.limit_hits += std::mem::take(&mut sc.limit_hits);
            self.stats.corridors += std::mem::take(&mut sc.corridors);
        }
        self.scratch = scr;
        res.into_iter().zip(ns).map(|(r, &n)| {
            let (rt, dead) = r.unwrap();
            self.dead[n] = Some(dead);
            rt
        }).collect()
    }

    /// Terminals closed in by fixed things (pads, fixed copper, kept zones, rule areas, edge): a flood from the
    /// terminal over every cell a track or via of this net may use ends before it meets another terminal. No order
    /// of the nets changes that, so they are found once and never searched for again.
    fn closed_in(&self, n: usize, views: &[(f64, View)]) -> Vec<bool> {
        let terms = &self.terms[n];
        let nc = self.nx * self.ny;
        let cells: Vec<Vec<u32>> = terms.iter().map(|t| self.term_cells(t, t.width).iter().map(|&(c, l, _)| (l * nc + c) as u32).collect()).collect();
        let mut owner: FxMap<u32, usize> = FxMap::default();
        for (t, cs) in cells.iter().enumerate() {
            for &k in cs {
                owner.entry(k).or_insert(t);
            }
        }
        (0..terms.len()).map(|t| {
            let v = &views.iter().find(|(w, _)| (w - terms[t].width).abs() < 1e-9).unwrap().1;
            self.pocket(v, &cells[t], false, |k| owner.get(&k).map_or(false, |&o| o != t))
        }).collect()
    }

    /// Flood from `start` over the cells a track or via of this net may use (`strict`: other nets' copper blocks too).
    /// True when it ends, after at most 60 000 cells, without meeting a cell that is `met`.
    fn pocket<F: Fn(u32) -> bool>(&self, v: &View, start: &[u32], strict: bool, met: F) -> bool {
        const LIMIT: usize = 60_000;
        let nc = self.nx * self.ny;
        let shut = |c: [u8; 4]| c[HARD] > 0 || (strict && c[SOFT] > 0);
        let mut seen: FxSet<u32> = start.iter().copied().collect();
        let mut todo: Vec<u32> = seen.iter().copied().collect();
        todo.sort_unstable();
        while let Some(k) = todo.pop() {
            if seen.len() > LIMIT {
                return false;
            }
            let (l, c) = (k as usize / nc, k as usize % nc);
            let (i, j) = (c % self.nx, c / self.nx);
            for (di, dj) in DIRS {
                let (ni, nj) = (i as i64 + di as i64, j as i64 + dj as i64);
                if ni < 0 || nj < 0 || ni >= self.nx as i64 || nj >= self.ny as i64 || shut(v.cell_ij(l, ni as usize, nj as usize)) {
                    continue;
                }
                let k2 = (l * nc + nj as usize * self.nx + ni as usize) as u32;
                if met(k2) {
                    return false;
                }
                if seen.insert(k2) {
                    todo.push(k2);
                }
            }
            let vc = if self.nl > 1 { v.via_ij(i, j) } else { [1, 1] };
            if vc[VHARD] == 0 && !(strict && vc[VSOFT] > 0) {
                for l2 in 0..self.nl {
                    let k2 = (l2 * nc + c) as u32;
                    if l2 != l && !shut(v.cell_ij(l2, i, j)) {
                        if met(k2) {
                            return false;
                        }
                        if seen.insert(k2) {
                            todo.push(k2);
                        }
                    }
                }
            }
        }
        true
    }

    /// cells where net n starts from or ends on a terminal: pad centres, fixed copper (with its direction, for the
    /// 45-degree branch rule), and a band just inside each kept zone of the net
    fn term_cells(&self, t: &Terminal, w: f64) -> Vec<(usize, usize, usize)> {
        let mut v = Vec::new();
        for &pi in &t.pads {
            let p = &self.inp.pads[pi];
            if let Some(c) = self.cell(p.x, p.y) {
                for l in 0..self.nl {
                    if p.on(l) {
                        v.push((c, l, NONE));
                    }
                }
            }
        }
        for &si in &t.fsegs {
            let s = &self.inp.fixed.segments[si];
            if s.layer >= self.nl {
                continue;
            }
            let (a, b) = (s.a, s.b);
            let d = (((b[1] - a[1]).atan2(b[0] - a[0]) / std::f64::consts::FRAC_PI_4).round() as i64).rem_euclid(8) as usize;
            let k = (norm(sub(b, a)) / self.g).ceil().max(1.0) as usize;
            for q in 0..=k {
                let f = q as f64 / k as f64;
                if let Some(c) = self.cell(a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])) {
                    v.push((c, s.layer, d % 4));
                }
            }
        }
        for &vi in &t.fvias {
            let fv = &self.inp.fixed.vias[vi];
            let m = self.fvia_mask(vi);
            if let Some(c) = self.cell(fv.x, fv.y) {
                for l in 0..self.nl {
                    if m & (1u64 << l) != 0 {
                        v.push((c, l, NONE));
                    }
                }
            }
        }
        for &z in &t.zones {
            let p = &self.polys[z];
            let (lo, hi) = (w / 2.0 + 0.5 * self.g, w / 2.0 + 2.0 * self.g);
            let mut cand: FxSet<usize> = FxSet::default();
            for &(a, b) in &p.edges {
                self.stamp_area(seg_bb(a, b, 0.0), hi, |x, y| dist_pt_seg(x, y, a[0], a[1], b[0], b[1]), |c| {
                    cand.insert(c);
                });
            }
            let mut cs: Vec<usize> = cand.into_iter().collect();
            cs.sort_unstable();
            for c in cs {
                let (x, y) = self.xy(c);
                if p.inside([x, y]) && !p.pt_closer([x, y], lo) {
                    for l in 0..self.nl {
                        if p.on(l) {
                            v.push((c, l, NONE));
                        }
                    }
                }
            }
        }
        v
    }

    /// boxes (with layers) of a terminal's copper, for the A* estimate
    fn term_rects(&self, t: &Terminal) -> Vec<([f64; 4], u64)> {
        let mut v = Vec::new();
        for &pi in &t.pads {
            let p = &self.inp.pads[pi];
            v.push(([p.x - p.hw, p.y - p.hh, p.x + p.hw, p.y + p.hh], self.pad_mask(pi)));
        }
        for &si in &t.fsegs {
            let s = &self.inp.fixed.segments[si];
            v.push((seg_bb(s.a, s.b, 0.0), 1u64 << s.layer.min(63)));
        }
        for &vi in &t.fvias {
            let f = &self.inp.fixed.vias[vi];
            v.push(([f.x, f.y, f.x, f.y], self.fvia_mask(vi)));
        }
        for &z in &t.zones {
            v.push((self.polys[z].bb, self.polys[z].layers));
        }
        v
    }

    /// A* from the tree (sources) to any goal cell, inside the window [i0, j0, i1, j1] (cells). Returns the path
    /// as (cell, layer) from source to goal.
    #[allow(clippy::too_many_arguments)]
    fn astar(
        &self,
        sc: &mut Scratch,
        rs: &View,
        sources: &[(usize, usize, usize)], // (cell, layer, track direction class or NONE)
        goal: &FxSet<u32>,
        rects: &[([f64; 4], u64)],
        pf: f32,
        strict: bool,
        win: [usize; 4],
        limit: usize,
        corr: &[bool],
    ) -> Option<Vec<(usize, usize)>> {
        let ncell = self.nx * self.ny;
        let hw = self.inp.h_weight.max(1.0);
        let ntx = self.nx.div_ceil(TILE);
        // broadside: the facing layers of each layer, and the price (rising with the overlap price)
        let (faces, bcost): (Vec<Vec<usize>>, f32) = match &self.inp.broadside {
            Some(b) => ((0..self.nl).map(|l| b.layers.iter().filter_map(|p| if p[0] == l { Some(p[1]) } else if p[1] == l { Some(p[0]) } else { None }).filter(|&x| x < self.nl).collect()).collect(),
                b.cost as f32 * (pf / 4.0).max(1.0)),
            None => (vec![Vec::new(); self.nl], 0.0),
        };
        let mate_c = self.inp.bundle_cross as f32 * (pf / 2.0).max(1.0);
        let max_pages = Scratch::cap(self.inp.expand_limit, self.pg.count());
        sc.begin(self.pg.count());
        sc.limit_hit = false;
        let g = self.g as f32;
        let b45 = self.inp.bend45 as f32;
        let b90 = self.inp.bend90 as f32;
        let (x0, y0, gg, nx) = (self.x0, self.y0, self.g, self.nx);
        let via_c = self.inp.via.as_ref().map_or(0.0, |v| v.cost);
        let lcost: Vec<f32> = (0..self.nl).map(|l| self.inp.layer_cost.get(l).copied().unwrap_or(1.0).max(1.0) as f32).collect();
        let pairw = self.inp.pair_weight as f32;
        let near_c = self.inp.near_cost as f32;
        let dpen: Vec<f32> = (0..self.nl * 8).map(|k| {
            let (di, dj) = DIRS[k % 8];
            self.dir_pen(k / 8, di as f64, dj as f64) as f32
        }).collect();
        // many goal boxes: their common bounding box (still a lower bound)
        let merged: Vec<([f64; 4], u64)>;
        let rects = if rects.len() > 48 {
            let bb = rects.iter().fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |b, (r, _)| [b[0].min(r[0]), b[1].min(r[1]), b[2].max(r[2]), b[3].max(r[3])]);
            merged = vec![(bb, u64::MAX)];
            &merged[..]
        } else {
            rects
        };
        // octile distance to the nearest goal box, plus a via where that box is not on this layer (consistent:
        // reaching a goal on another layer costs at least one via)
        let h = |i: usize, j: usize, l: usize| -> f32 {
            let (x, y) = (x0 + i as f64 * gg, y0 + j as f64 * gg);
            let mut best = f64::MAX;
            for (r, m) in rects {
                let dx = (r[0] - x).max(x - r[2]).max(0.0);
                let dy = (r[1] - y).max(y - r[3]).max(0.0);
                let mut o = dx.max(dy) + (SQ2 - 1.0) * dx.min(dy);
                if m & (1u64 << l) == 0 {
                    o += via_c;
                }
                if o < best {
                    best = o;
                }
            }
            (best * hw) as f32
        };
        // states are numbered slot << 14 | cell in page << 4 | direction
        let pg = self.pg;
        let mut buckets = std::mem::take(&mut sc.buckets);
        // bucket queue: f in steps of a fifth of a grid step. The estimate is consistent, so f never falls by more
        // than one step; the newest entry of a bucket goes first (depth first among equals)
        let inv = 5.0 / g;
        let mut base = f32::MAX;
        for &(c, l, _) in sources {
            base = base.min(h(c % nx, c / nx, l));
        }
        let (mut cur, mut top, mut pushed) = (0usize, 0usize, 0usize);
        macro_rules! push {
            ($f:expr, $g:expr, $s:expr) => {{
                let k = ((($f - base) * inv) as usize).clamp(cur, 1 << 21);
                if k >= buckets.len() {
                    buckets.resize_with(k + 1 + k / 4, Vec::new);
                }
                top = top.max(k);
                buckets[k].push(($g, $s as u32));
                pushed += 1;
            }};
        }
        // track direction at source cells: leaving along the track costs 0, at 45 deg 0, at 90 deg (a T) bend90
        let mut src_dir: FxMap<u32, usize> = FxMap::default();
        for &(c, l, td) in sources {
            let (i, j) = (c % nx, c / nx);
            let sl = sc.slot(pg.page(l, i, j));
            let q = Pages::local(i, j);
            let p = &mut sc.pages[sl];
            if p.g[q][NONE] > 0.0 {
                p.g[q][NONE] = 0.0;
                p.par[q][NONE] = 255;
                push!(h(i, j, l), 0.0f32, sl << 14 | q << 4 | NONE);
            }
            if td != NONE {
                src_dir.insert((l * ncell + c) as u32, td);
            }
        }
        let via = self.inp.via.clone();
        let mut expanded = 0usize;
        let [wi0, wj0, wi1, wj1] = win;
        let mut found = None;
        'search: while cur <= top {
            let (gc, s) = match buckets.get_mut(cur).and_then(|b| b.pop()) {
                Some(e) => e,
                None => {
                    cur += 1;
                    continue;
                }
            };
            let (slot, q, d) = (s as usize >> 14, (s as usize >> 4) & (PC - 1), s as usize & 15);
            if gc > sc.pages[slot].g[q][d] {
                continue;
            }
            let p0 = sc.org[slot] as usize;
            let (l, pj, pi) = (p0 / (pg.npx * pg.npy), (p0 / pg.npx) % pg.npy, p0 % pg.npx);
            let (ci, cj) = ((pi << PB) + (q & (PS - 1)), (pj << PB) + (q >> PB));
            let lc = l * ncell + cj * nx + ci;
            if sc.pages[slot].par[q][d] != 255 && goal.contains(&(lc as u32)) {
                // reconstruct
                let mut path = vec![(cj * nx + ci, l)];
                let (mut kl, mut ki, mut kj, mut kd) = (l, ci, cj, d);
                loop {
                    let sl = sc.pt[pg.page(kl, ki, kj)] as usize - 1;
                    let p = sc.pages[sl].par[Pages::local(ki, kj)][kd];
                    if p == 255 {
                        break;
                    }
                    if kd < 8 {
                        ki = (ki as i32 - DIRS[kd].0) as usize;
                        kj = (kj as i32 - DIRS[kd].1) as usize;
                        kd = p as usize;
                    } else {
                        kl = (p / 8) as usize;
                        kd = (p % 8) as usize;
                    }
                    path.push((kj * nx + ki, kl));
                }
                path.reverse();
                found = Some(path);
                break 'search;
            }
            // directions this cell was already left in without a bend by a cheaper arrival: a later arrival cannot be
            // better there. (Counting 45-degree bends as well was faster, but the small losses added up along a way:
            // branches left the trunk too early, up to 10 % more track on small blocks.)
            let done = sc.pages[slot].left[q];
            expanded += 1;
            if expanded > limit || sc.npages > max_pages {
                sc.limit_hit = true;
                break 'search;
            }
            let mut mark = 0u8;
            for nd in 0..8 {
                if done & (1 << nd) != 0 {
                    continue;
                }
                let mut extra = 0.0f32;
                if d != NONE {
                    match turn(d, nd) {
                        0 => mark |= 1 << nd,
                        1 => extra += b45,
                        2 => extra += b90,
                        _ => continue, // acute or reverse
                    }
                } else {
                    mark |= 1 << nd;
                    if let Some(&td) = src_dir.get(&(lc as u32)) {
                        // branching off an existing track of this net: td is the track's direction (undirected)
                        let t = turn(td, nd).min(turn((td + 4) % 8, nd));
                        if t == 2 {
                            extra += b90;
                        }
                    }
                }
                let (di, dj) = DIRS[nd];
                let (ni, nj) = (ci as i32 + di, cj as i32 + dj);
                if ni < wi0 as i32 || nj < wj0 as i32 || ni > wi1 as i32 || nj > wj1 as i32 {
                    continue;
                }
                let (ni, nj) = (ni as usize, nj as usize);
                if !corr.is_empty() && !corr[nj / TILE * ntx + ni / TILE] {
                    continue;
                }
                let cell = rs.cell_ij(l, ni, nj);
                if cell[HARD] > 0 {
                    continue;
                }
                let occ = cell[SOFT];
                if strict && occ > 0 {
                    continue;
                }
                let k2 = l * ncell + nj * nx + ni;
                let mut broad = 0.0;
                if !faces[l].is_empty() && faces[l].iter().any(|&lp| rs.broad_at(lp, ni, nj, nd)) {
                    if self.broad_hard {
                        continue;
                    }
                    broad = bcost;
                }
                // charged on entering a bundle mate's track, not for every cell of it
                let mate = if !rs.mates.is_empty() && rs.mates.contains(&((nj * nx + ni) as u32)) && !rs.mates.contains(&((cj * nx + ci) as u32)) { mate_c } else { 0.0 };
                let step = if nd % 2 == 1 { g * SQ2 as f32 } else { g };
                let nearc = if cell[NEAR] > 0 || cell[SNEAR] > 0 { near_c } else { 0.0 };
                let gf = if !rs.guide.is_empty() && rs.guide.contains(&(k2 as u32)) { 1.0 / (1.0 + pairw) } else { 1.0 };
                // the coupling discount applies to the length only, never to overlap, history or near-clearance costs
                let cost = step * lcost[l] * (gf + dpen[l * 8 + nd] + nearc + if occ > 0 { pf } else { 0.0 } + 0.5 * self.hist[k2] + broad) + extra + mate;
                let ng = gc + cost;
                let sl2 = sc.slot(pg.page(l, ni, nj));
                let q2 = Pages::local(ni, nj);
                let p2 = &mut sc.pages[sl2];
                if ng < p2.g[q2][nd] {
                    p2.g[q2][nd] = ng;
                    p2.par[q2][nd] = d as u8;
                    push!(ng + h(ni, nj, l), ng, sl2 << 14 | q2 << 4 | nd);
                }
            }
            sc.pages[slot].left[q] |= mark;
            // via: change layer here (the first arrival is the cheapest)
            if let Some(v) = &via {
                if self.nl > 1 && d != NONE && !sc.pages[slot].via[q] {
                    sc.pages[slot].via[q] = true;
                    let vc = rs.via_ij(ci, cj);
                    if vc[VHARD] == 0 && !(strict && vc[VSOFT] > 0) {
                        let ng = gc + v.cost as f32 + if vc[VSOFT] > 0 { pf * v.dia as f32 } else { 0.0 };
                        for l2 in 0..self.nl {
                            if l2 == l || rs.cell_ij(l2, ci, cj)[HARD] > 0 {
                                continue;
                            }
                            let sl2 = sc.slot(pg.page(l2, ci, cj));
                            let p2 = &mut sc.pages[sl2];
                            if ng < p2.g[q][NONE] {
                                p2.g[q][NONE] = ng;
                                p2.par[q][NONE] = (l * 8 + d) as u8;
                                push!(ng + h(ci, cj, l2), ng, sl2 << 14 | q << 4 | NONE);
                            }
                        }
                    }
                }
            }
        }
        sc.expanded += expanded as u64;
        if pushed > 4_000_000 {
            buckets = Vec::new(); // do not hold on to the memory of a very large search
        } else {
            for b in buckets.iter_mut().take(top + 1).skip(cur) {
                b.clear();
            }
        }
        sc.buckets = buckets;
        found
    }

    /// The way from the tree to the nearest goal on tiles of 8 x 8 cells: a tile costs the mean of its free cells
    /// (length, preferred clearance, overlap, history), a tile without a free cell is closed. Only a guess where
    /// the fine search should look, never copper.
    fn coarse(&self, rs: &View, sources: &[(usize, usize, usize)], goal: &FxSet<u32>, rects: &[([f64; 4], u64)], pf: f32, strict: bool) -> Option<Vec<usize>> {
        use std::cmp::Reverse;
        let (tx, ty) = (self.nx.div_ceil(TILE), self.ny.div_ceil(TILE));
        let nt = tx * ty;
        let nc = self.nx * self.ny;
        let tile_of = |c: usize| (c / self.nx) / TILE * tx + (c % self.nx) / TILE;
        let near_c = self.inp.near_cost as f32;
        let via_c = self.inp.via.as_ref().map_or(0.0, |v| v.cost) as f32;
        let mut cost = vec![0.0f32; nt * self.nl]; // 0: not computed yet, MAX: closed
        let mut vias = vec![0u8; nt]; // 0: not computed yet, 1: none, 2: possible
        let mut g = vec![f32::MAX; nt * self.nl];
        let mut par = vec![u32::MAX; nt * self.nl];
        let goals: FxSet<u32> = goal.iter().map(|&k| ((k as usize / nc) * nt + tile_of(k as usize % nc)) as u32).collect();
        let starts: FxSet<u32> = sources.iter().map(|s| (s.1 * nt + tile_of(s.0)) as u32).collect();
        let tl = TILE as f64 * self.g;
        // one box around all goals: a lower bound is enough here
        let bb = rects.iter().fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |b, (r, _)| [b[0].min(r[0]), b[1].min(r[1]), b[2].max(r[2]), b[3].max(r[3])]);
        let h = |t: usize| -> f32 {
            let (x, y) = (self.x0 + ((t % tx) as f64 + 0.5) * tl, self.y0 + ((t / tx) as f64 + 0.5) * tl);
            let dx = (bb[0] - x).max(x - bb[2]).max(0.0);
            let dy = (bb[1] - y).max(y - bb[3]).max(0.0);
            (dx.max(dy) + (SQ2 - 1.0) * dx.min(dy)) as f32
        };
        let mut eval = |l: usize, t: usize| -> f32 {
            let k = l * nt + t;
            if cost[k] == 0.0 {
                let (i0, j0) = (t % tx * TILE, t / tx * TILE);
                let (mut sum, mut free) = (0.0f32, 0usize);
                for j in j0..(j0 + TILE).min(self.ny) {
                    for i in i0..(i0 + TILE).min(self.nx) {
                        let c = rs.cell_ij(l, i, j);
                        if c[HARD] > 0 || (strict && c[SOFT] > 0) {
                            continue;
                        }
                        free += 1;
                        sum += 1.0 + if c[NEAR] > 0 || c[SNEAR] > 0 { near_c } else { 0.0 } + if c[SOFT] > 0 { pf } else { 0.0 }
                            + 0.5 * self.hist[l * nc + j * self.nx + i];
                    }
                }
                cost[k] = if free == 0 { f32::MAX } else { sum / free as f32 };
            }
            cost[k]
        };
        let mut pq = std::collections::BinaryHeap::new();
        let mut st: Vec<u32> = starts.into_iter().collect();
        st.sort_unstable();
        for k in st {
            g[k as usize] = 0.0;
            pq.push(Reverse((h(k as usize % nt).to_bits(), k)));
        }
        while let Some(Reverse((fb, k))) = pq.pop() {
            let k = k as usize;
            let (l, t) = (k / nt, k % nt);
            if f32::from_bits(fb) > g[k] + h(t) + 1e-4 {
                continue;
            }
            if goals.contains(&(k as u32)) {
                let mut way = vec![t];
                let mut q = k;
                while par[q] != u32::MAX {
                    q = par[q] as usize;
                    way.push(q % nt);
                }
                return Some(way);
            }
            let (ti, tj) = ((t % tx) as i32, (t / tx) as i32);
            let here = match eval(l, t) {
                f32::MAX => 1.0, // the start tile may be closed around a pad
                c => c,
            };
            for (d, (di, dj)) in DIRS.iter().enumerate() {
                let (ni, nj) = (ti + di, tj + dj);
                if ni < 0 || nj < 0 || ni >= tx as i32 || nj >= ty as i32 {
                    continue;
                }
                let t2 = nj as usize * tx + ni as usize;
                let k2 = l * nt + t2;
                let c2 = match eval(l, t2) {
                    f32::MAX if goals.contains(&(k2 as u32)) => 1.0,
                    f32::MAX => continue,
                    c => c,
                };
                let len = (tl * if d % 2 == 1 { SQ2 } else { 1.0 }) as f32;
                let ng = g[k] + len * 0.5 * (here + c2);
                if ng < g[k2] {
                    g[k2] = ng;
                    par[k2] = k as u32;
                    pq.push(Reverse(((ng + h(t2)).to_bits(), k2 as u32)));
                }
            }
            if vias[t] == 0 {
                let (i0, j0) = (t % tx * TILE, t / tx * TILE);
                let any = (j0..(j0 + TILE).min(self.ny)).any(|j| (i0..(i0 + TILE).min(self.nx)).any(|i| {
                    let v = rs.via_ij(i, j);
                    v[VHARD] == 0 && !(strict && v[VSOFT] > 0)
                }));
                vias[t] = 1 + any as u8;
            }
            if vias[t] == 2 {
                for l2 in 0..self.nl {
                    let k2 = l2 * nt + t;
                    if l2 != l && g[k] + via_c < g[k2] && eval(l2, t) < f32::MAX {
                        g[k2] = g[k] + via_c;
                        par[k2] = k as u32;
                        pq.push(Reverse(((g[k2] + h(t)).to_bits(), k2 as u32)));
                    }
                }
            }
        }
        None
    }

    /// the tiles within `wide` tiles of a coarse way
    fn corridor(&self, way: &[usize], wide: usize) -> Vec<bool> {
        let (tx, ty) = (self.nx.div_ceil(TILE), self.ny.div_ceil(TILE));
        let mut v = vec![false; tx * ty];
        for &t in way {
            let (i, j) = (t % tx, t / tx);
            for jj in j.saturating_sub(wide)..(j + wide + 1).min(ty) {
                v[jj * tx + i.saturating_sub(wide)..jj * tx + (i + wide + 1).min(tx)].fill(true);
            }
        }
        v
    }

    /// straight check for pull-tight: hard-free, and (when clean) free of other nets' copper
    fn seg_free(&self, rs: &View, l: usize, a: (f64, f64), b: (f64, f64), near_ok: bool) -> bool {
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

    fn octi(a: (i64, i64), b: (i64, i64)) -> bool {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        dx == 0 || dy == 0 || dx.abs() == dy.abs()
    }

    fn dir_of(a: (i64, i64), b: (i64, i64)) -> usize {
        let (dx, dy) = ((b.0 - a.0).signum() as i32, (b.1 - a.1).signum() as i32);
        DIRS.iter().position(|&d| d == (dx, dy)).unwrap_or(0)
    }

    /// corner points of a single-layer grid path
    fn corners(&self, run: &[usize]) -> Vec<(i64, i64)> {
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
    fn on_top(&self, rs: &View, l: usize, c: usize, dir: usize) -> bool {
        match (&self.inp.broadside, &rs.b) {
            (Some(b), Some(_)) => b.layers.iter().any(|p| {
                let lp = if p[0] == l { p[1] } else if p[1] == l { p[0] } else { return false };
                lp < self.nl && rs.broad_at(lp, c % self.nx, c / self.nx, dir)
            }),
            _ => false,
        }
    }

    /// pull-tight: replace runs of corners by one octilinear segment or two (one knee) where the copper stays free
    fn pull_tight(&self, rs: &View, l: usize, pts: &[(i64, i64)]) -> Vec<(i64, i64)> {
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
                self.cell(pa.0 + f * (pb.0 - pa.0), pa.1 + f * (pb.1 - pa.1)).map_or(false, |c| rs.near(l, c))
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
                        if ok_turn(prev_dir, d1) && turn(d1, d2) <= 1 && !worse(i, j, &[a, knee, b])
                            && self.seg_free(rs, l, mm(a), mm(knee), near_used(i, j)) && self.seg_free(rs, l, mm(knee), mm(b), near_used(i, j))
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
    fn snap_run(&self, n: usize, l: usize, pts: &mut Vec<[f64; 2]>, snap_start: bool, snap_end: bool) {
        let m = pts.len();
        if m < 2 {
            return;
        }
        let centre = |p: [f64; 2]| -> Option<[f64; 2]> {
            self.net_pads[n].iter().map(|&i| &self.inp.pads[i])
                .filter(|q| q.on(l) && ((q.x - p[0]).abs() <= self.g && (q.y - p[1]).abs() <= self.g))
                .map(|q| [q.x, q.y]).next()
        };
        let cs = if snap_start { centre(pts[0]) } else { None };
        let ce = if snap_end { centre(pts[m - 1]) } else { None };
        // intersection of the line through p with direction u and the line through q with direction v
        let meet = |p: [f64; 2], u: [f64; 2], q: [f64; 2], v: [f64; 2]| -> Option<[f64; 2]> {
            let det = u[0] * (-v[1]) - u[1] * (-v[0]);
            if det.abs() < 1e-12 {
                return None;
            }
            let (bx, by) = (q[0] - p[0], q[1] - p[1]);
            let t = (bx * (-v[1]) - by * (-v[0])) / det;
            Some([p[0] + t * u[0], p[1] + t * u[1]])
        };
        let dir = |a: [f64; 2], b: [f64; 2]| [b[0] - a[0], b[1] - a[1]];
        let lim = 2.0 * self.g;
        let close = |a: [f64; 2], b: [f64; 2]| ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt() <= lim;
        if m == 2 {
            // one straight piece: both ends on the centres (pads on one axis stay exact; otherwise a few hundredths off)
            if let Some(c) = cs { pts[0] = c; }
            if let Some(c) = ce { pts[1] = c; }
            return;
        }
        let u0 = dir(pts[0], pts[1]);
        let ul = dir(pts[m - 2], pts[m - 1]);
        if m == 3 {
            let s = cs.unwrap_or(pts[0]);
            let e = ce.unwrap_or(pts[2]);
            if let Some(x) = meet(s, u0, e, ul) {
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
            if let Some(x) = meet(c, u0, pts[2], u1) {
                if close(x, pts[1]) {
                    pts[1] = x;
                }
            }
            pts[0] = c;
        }
        if let Some(c) = ce {
            let u2 = dir(pts[m - 3], pts[m - 2]);
            if let Some(x) = meet(c, ul, pts[m - 3], u2) {
                if close(x, pts[m - 2]) {
                    pts[m - 2] = x;
                }
            }
            pts[m - 1] = c;
        }
    }

    /// a piece shorter than `short` between two longer ones is removed: its neighbours are extended to where
    /// their lines meet (if that point is within `lim` of the piece); interior pieces only, ends stay on pad centres
    fn drop_micro_jogs(pts: &mut Vec<[f64; 2]>, short: f64, lim: f64) {
        let mut k = 1;
        while pts.len() >= 4 && k + 2 < pts.len() {
            let len = ((pts[k + 1][0] - pts[k][0]).powi(2) + (pts[k + 1][1] - pts[k][1]).powi(2)).sqrt();
            if len < short {
                let (p, q) = (pts[k - 1], pts[k + 2]);
                let u = [pts[k][0] - p[0], pts[k][1] - p[1]];
                let v = [q[0] - pts[k + 1][0], q[1] - pts[k + 1][1]];
                let det = u[0] * (-v[1]) - u[1] * (-v[0]);
                if det.abs() > 1e-12 {
                    let (bx, by) = (q[0] - p[0], q[1] - p[1]);
                    let t = (bx * (-v[1]) - by * (-v[0])) / det;
                    let x = [p[0] + t * u[0], p[1] + t * u[1]];
                    let d1 = ((x[0] - pts[k][0]).powi(2) + (x[1] - pts[k][1]).powi(2)).sqrt();
                    let d2 = ((x[0] - pts[k + 1][0]).powi(2) + (x[1] - pts[k + 1][1]).powi(2)).sqrt();
                    // the new corner must lie ahead on both lines (no reversal) and near the old piece
                    let ahead = t > 0.0 && {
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
                } else {
                    // parallel neighbours (a small offset): leave it
                }
            }
            k += 1;
        }
    }

    /// guide band for the second member of a pair: one grid step wide, at the pair gap from the partner's copper
    /// (only the second member follows; both following each other chase without end)
    fn guide_cells(&self, n: usize, w: f64, routes: &[Route]) -> FxSet<u32> {
        let mut guide: FxSet<u32> = FxSet::default();
        let lead = self.inp.pairs.iter().find(|p| p.n == n).map(|p| (p.p, self.pair_gap(n))).or(self.leader[n]);
        if let Some((pm, gap)) = lead {
            let gap = gap.max(self.clr(n, pm as i64) + self.marg);
            let nc = self.nx * self.ny;
            let g = self.g;
            for s in &routes[pm].segs {
                let pitch = w / 2.0 + s.w / 2.0 + gap;
                self.stamp_area(seg_bb(s.a, s.b, 0.0), pitch + g, |x, y| {
                    let d = dist_pt_seg(x, y, s.a[0], s.a[1], s.b[0], s.b[1]);
                    if d >= pitch - 1e-9 && d <= pitch + g { 0.0 } else { f64::MAX }
                }, |c| {
                    guide.insert((s.l * nc + c) as u32);
                });
            }
        }
        guide
    }

    /// the terminal the tree grows from: the one with the most fixed copper, else the largest pad
    fn term_weight(&self, t: &Terminal) -> f64 {
        let pad = t.pads.iter().map(|&p| self.inp.pads[p].hw * self.inp.pads[p].hh).fold(0.0, f64::max);
        (t.fsegs.len() + t.fvias.len() + 50 * t.zones.len()) as f64 * 1e3 + pad
    }

    /// Route net n against `routes` (its own entry there is ignored). Also returns which terminals are closed in by
    /// fixed things and cannot be reached in any order.
    fn route_net(&self, sc: &mut Scratch, n: usize, routes: &[Route], pf: f32, strict: bool) -> (Route, Vec<bool>) {
        let wn = self.inp.nets[n].width;
        let terms = self.terms[n].clone();
        let mut rt = Route::default();
        if terms.len() < 2 {
            return (rt, vec![false; terms.len()]);
        }
        let ncell = self.nx * self.ny;
        let (c_n, pc_n) = (self.inp.nets[n].clearance, self.pcls(n as i64));
        // this net's view of the shared rasters
        let widths = self.widths(n);
        let mut tp = std::mem::take(&mut sc.tp);
        let mut vp = std::mem::take(&mut sc.vp);
        let mut bp = std::mem::take(&mut sc.bp);
        if self.inp.broadside.is_some() {
            self.patch_b(n, &mut bp);
        }
        let mates = self.mate_cells(n, routes);
        while tp.len() < widths.len() {
            tp.push(Patch::default());
        }
        let tks: Vec<usize> = widths.iter().map(|&w| self.find_tkey(c_n, pc_n, w)).collect();
        for (k, &ki) in tks.iter().enumerate() {
            self.patch_t(ki, n, &mut tp[k]);
        }
        let vi = if self.inp.via.is_some() && self.nl > 1 {
            let vi = self.find_vkey(c_n, self.vdia(n), self.vdrill(n));
            self.patch_v(vi, n, &mut vp);
            Some(vi)
        } else {
            None
        };
        let no_guide: FxSet<u32> = FxSet::default();
        let mut dead = match &self.dead[n] {
            Some(d) => d.clone(),
            None => {
                let views: Vec<(f64, View)> = widths.iter().enumerate().map(|(k, &w)| {
                    (w, View { pg: self.pg, t: &self.tkeys[tks[k]], tp: &tp[k], v: vi.map(|v| (&self.vkeys[v], &vp)), guide: &no_guide, mates: &no_guide, b: None, ncell })
                }).collect();
                self.closed_in(n, &views)
            }
        };
        let alive: Vec<usize> = (0..terms.len()).filter(|&t| !dead[t]).collect();
        let pick = |v: &[usize]| v.iter().copied().max_by(|&a, &b| self.term_weight(&terms[a]).partial_cmp(&self.term_weight(&terms[b])).unwrap());
        let root = match self.inp.nets[n].root.and_then(|r| terms.iter().position(|t| t.pads.contains(&r))) {
            Some(t) if !dead[t] || alive.is_empty() => t,
            _ => pick(&alive).unwrap_or_else(|| pick(&(0..terms.len()).collect::<Vec<_>>()).unwrap()),
        };
        rt.unrouted.extend((0..terms.len()).filter(|&t| dead[t] && t != root));
        // every cell of the root terminal's copper is a source
        let mut sources = self.term_cells(&terms[root], wn);
        // power copper only: the sources the power pads may connect to
        let mut power_sources = sources.clone();
        let mut left: Vec<usize> = alive.iter().copied().filter(|&t| t != root).collect();
        loop {
            if left.is_empty() {
                break;
            }
            // power pads first, then the signal taps (narrower), each group to its own sources
            let wmax = left.iter().map(|&t| terms[t].width).fold(0.0f64, f64::max);
            let group: Vec<usize> = left.iter().copied().filter(|&t| (terms[t].width - wmax).abs() < 1e-9).collect();
            let is_power = (wmax - wn).abs() < 1e-9;
            let w = wmax;
            let wk = widths.iter().position(|x| (x - w).abs() < 1e-9).unwrap();
            let mut goal: FxSet<u32> = FxSet::default();
            let mut owner: FxMap<u32, usize> = FxMap::default();
            let mut rects = Vec::new();
            for &t in &group {
                for (c, l, _) in self.term_cells(&terms[t], w) {
                    let k = (l * ncell + c) as u32;
                    goal.insert(k);
                    owner.entry(k).or_insert(t);
                }
                rects.extend(self.term_rects(&terms[t]));
            }
            let guide = self.guide_cells(n, w, routes);
            let view = View { pg: self.pg, t: &self.tkeys[tks[wk]], tp: &tp[wk], v: vi.map(|v| (&self.vkeys[v], &vp)), guide: &guide, mates: &mates,
                b: self.inp.broadside.as_ref().map(|_| (&self.broad, &bp, (w / 2.0 / self.g).round() as i32, (w / 2.0 / self.g / SQ2).round() as i32)), ncell };
            let srcs = if is_power { &power_sources } else { &sources };
            // search window: the bounding box of sources and goals plus a margin, widened when the search fails
            let (mut i0, mut j0, mut i1, mut j1) = (usize::MAX, usize::MAX, 0usize, 0usize);
            for c in srcs.iter().map(|s| s.0).chain(goal.iter().map(|&k| k as usize % ncell)) {
                let (i, j) = (c % self.nx, c / self.nx);
                i0 = i0.min(i);
                j0 = j0.min(j);
                i1 = i1.max(i);
                j1 = j1.max(j);
            }
            // other nets' copper as walls: a goal or the tree already walled in is found by a short flood, not by
            // searching the whole board
            if strict {
                let src: FxSet<u32> = srcs.iter().map(|s| (s.1 * ncell + s.0) as u32).collect();
                let mut shut: Vec<usize> = group.iter().copied().filter(|&t| {
                    let cs: Vec<u32> = self.term_cells(&terms[t], w).iter().map(|&(c, l, _)| (l * ncell + c) as u32).collect();
                    self.pocket(&view, &cs, true, |k| src.contains(&k) || (goal.contains(&k) && owner[&k] != t))
                }).collect();
                if shut.is_empty() && src.len() < 20_000 {
                    let cs: Vec<u32> = src.iter().copied().collect();
                    if self.pocket(&view, &cs, true, |k| goal.contains(&k)) {
                        shut = group.clone();
                    }
                }
                if !shut.is_empty() {
                    rt.unrouted.extend(shut.iter().copied());
                    left.retain(|p| !shut.contains(p));
                    continue;
                }
            }
            let mut path = None;
            if !goal.is_empty() && !srcs.is_empty() {
                let span = (i1 - i0).max(j1 - j0) as f64 * self.g;
                let m0 = self.inp.window_margin.max(0.25 * span);
                let mults: &[f64] = if self.inp.window_widen { &[1.0, 4.0, 1e9] } else { &[1.0] };
                let whole = [0, 0, self.nx - 1, self.ny - 1];
                for &mult in mults {
                    let m = ((m0 * mult / self.g).ceil()).min(1e7) as usize;
                    let win = [i0.saturating_sub(m), j0.saturating_sub(m), (i1 + m).min(self.nx - 1), (j1 + m).min(self.ny - 1)];
                    sc.searches += 1;
                    let ca = self.inp.corridor_after;
                    let first = if ca == 0 { self.inp.expand_limit } else { self.inp.expand_limit.min(ca) };
                    path = self.astar(sc, &view, srcs, &goal, &rects, pf, strict, win, first, &[]);
                    if sc.limit_hit && ca > 0 {
                        // too many states: find the way on coarse tiles first, then search only along it
                        sc.corridors += 1;
                        let way = self.coarse(&view, srcs, &goal, &rects, pf, strict);
                        for wide in [4, 12] {
                            if let (None, Some(way)) = (&path, &way) {
                                let corr = self.corridor(way, wide);
                                path = self.astar(sc, &view, srcs, &goal, &rects, pf, strict, whole, self.inp.expand_limit, &corr);
                            }
                        }
                        if path.is_none() && !strict && self.inp.expand_limit > first {
                            path = self.astar(sc, &view, srcs, &goal, &rects, pf, strict, whole, self.inp.expand_limit, &[]);
                        }
                        sc.limit_hits += path.is_none() as usize;
                        // all of this looked at the whole board: a wider window would only repeat it
                        break;
                    }
                    sc.limit_hits += sc.limit_hit as usize;
                    // widen only when the window itself was exhausted, not when the search ran into its limit
                    if path.is_some() || sc.limit_hit || win == [0, 0, self.nx - 1, self.ny - 1] {
                        if path.is_none() && !sc.limit_hit && !strict && win == [0, 0, self.nx - 1, self.ny - 1] {
                            // the whole board was searched with only fixed things in the way: hopeless for good
                            group.iter().for_each(|&t| dead[t] = true);
                        }
                        break;
                    }
                    sc.widened += 1;
                }
            }
            let path = match path {
                Some(p) => p,
                None => {
                    rt.unrouted.extend(group.iter().copied());
                    left.retain(|p| !group.contains(p));
                    continue;
                }
            };
            let (gc, gl) = *path.last().unwrap();
            let reached = owner[&((gl * ncell + gc) as u32)];
            // split into layer runs; vias at changes
            let mut runs: Vec<(usize, Vec<usize>)> = Vec::new();
            for &(c, l) in &path {
                match runs.last_mut() {
                    Some((rl, v)) if *rl == l => v.push(c),
                    _ => {
                        if let Some((_, v)) = runs.last() {
                            let (x, y) = self.xy(*v.last().unwrap());
                            rt.vias.push([x, y]);
                        }
                        runs.push((l, vec![c]));
                    }
                }
            }
            let nruns = runs.len();
            for (ri_, (l, run)) in runs.into_iter().enumerate() {
                if run.len() < 2 {
                    continue;
                }
                let pts = self.corners(&run);
                let pts = if self.inp.pulltight { self.pull_tight(&view, l, &pts) } else { pts };
                let mut mm: Vec<[f64; 2]> = pts.iter().map(|p| [self.x0 + p.0 as f64 * self.g, self.y0 + p.1 as f64 * self.g]).collect();
                self.snap_run(n, l, &mut mm, ri_ == 0, ri_ + 1 == nruns);
                Self::drop_micro_jogs(&mut mm, 3.0 * self.g, 2.0 * self.g);
                for w2 in mm.windows(2) {
                    let (a, b) = (w2[0], w2[1]);
                    rt.segs.push(Seg { l, w, a, b });
                    // the new copper becomes part of the tree
                    // nearest of the 8 directions (the snapped end piece may be a few degrees off)
                    let d = (((b[1] - a[1]).atan2(b[0] - a[0]) / std::f64::consts::FRAC_PI_4).round() as i64).rem_euclid(8) as usize;
                    let len = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
                    let k = (len / self.g).round().max(1.0) as usize;
                    for t in 0..=k {
                        let f = t as f64 / k as f64;
                        if let Some(c) = self.cell(a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])) {
                            sources.push((c, l, d % 4));
                            if is_power {
                                power_sources.push((c, l, d % 4));
                            }
                        }
                    }
                }
            }
            for (c, l, d) in self.term_cells(&terms[reached], wn) {
                sources.push((c, l, d));
                if is_power {
                    power_sources.push((c, l, d));
                }
            }
            left.retain(|&p| p != reached);
        }
        sc.tp = tp;
        sc.vp = vp;
        sc.bp = bp;
        (rt, dead)
    }

    /// exact check of one new track piece of net n against everything that is not routed copper: board edge,
    /// foreign pads, foreign fixed copper, foreign kept zones, rule areas. `pref`: preferred clearance.
    fn seg_bad(&self, n: usize, s: &Seg, pref: bool, tol: f64) -> bool {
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
    fn via_bad(&self, n: usize, v: [f64; 2], pref: bool, tol: f64) -> bool {
        self.via_bad_sz(n, v, self.vdia(n), self.vdrill(n), pref, tol)
    }
    fn via_bad_sz(&self, n: usize, v: [f64; 2], vd: f64, vdr: f64, pref: bool, tol: f64) -> bool {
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
        }
        self.fseg_bk.query(qb, &mut cand);
        for &fi in &cand {
            let f = &self.inp.fixed.segments[fi as usize];
            if f.net == n as i64 || f.layer >= self.nl {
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

    fn conflicts(&self, routes: &[Route]) -> Vec<(usize, usize, usize, usize)> {
        // (net a, seg a, net b, seg b) pairs closer than allowed; seg index usize::MAX = via;
        // copper against something fixed (pad, fixed copper, kept zone, rule area, edge) is (net, seg, net, usize::MAX - 1)
        let mut out = Vec::new();
        for (a, rt) in routes.iter().enumerate() {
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
        for (ia, &(a, i, va)) in items.iter().enumerate() {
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
                if ib as usize <= ia || b == a {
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

    fn bump_history(&mut self, routes: &[Route], cf: &[(usize, usize, usize, usize)]) {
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

    fn pair_gap(&self, n: usize) -> f64 {
        self.inp.pairs.iter().find(|p| p.p == n || p.n == n).map_or(0.0, |p| p.gap)
    }

    /// exact legality of new copper of net n against everything else (pads, keep-outs, edge, other nets).
    /// `pref`: use the preferred clearance (pull-tight keeps generous air) instead of the minimum.
    fn copper_ok(&self, n: usize, segs: &[Seg], vias: &[[f64; 2]], routes: &[Route], pref: bool) -> bool {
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
                    if t.a[0].min(t.b[0]) > sx1 + r || t.a[0].max(t.b[0]) < sx0 - r || t.a[1].min(t.b[1]) > sy1 + r || t.a[1].max(t.b[1]) < sy0 - r {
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
    fn on_own_fixed(&self, n: usize, l: usize, p: [f64; 2], slack: f64) -> bool {
        self.fsegs_of[n].iter().any(|&k| {
            let f = &self.inp.fixed.segments[k];
            f.layer == l && dist_pt_seg(p[0], p[1], f.a[0], f.a[1], f.b[0], f.b[1]) <= f.width / 2.0 + slack
        }) || self.fvias_of[n].iter().any(|&k| {
            let v = &self.inp.fixed.vias[k];
            self.fvia_mask(k) & (1u64 << l) != 0 && norm(sub(p, [v.x, v.y])) <= v.dia / 2.0 + slack
        }) || self.zones_of[n].iter().any(|&z| self.polys[z].on(l) && self.polys[z].inside(p))
    }

    /// a point of net n's copper on layer l that must not move: a via, or inside one of the net's pads
    fn fixed_point(&self, n: usize, rt: &Route, l: usize, p: [f64; 2]) -> bool {
        rt.vias.iter().any(|v| same(*v, p))
            || self.all_pads[n].iter().any(|&pi| {
                let pd = &self.inp.pads[pi];
                pd.on(l) && pd.dist(p[0], p[1]) <= 1e-6
            })
            || self.on_own_fixed(n, l, p, 0.0)
    }

    /// true when something of net n that touched one of the segments `old` (a branch that ends in the middle of it, a
    /// via, a pad centre, fixed copper) would touch none of the segments `new` that replace them
    fn taps_lost(&self, n: usize, rt: &Route, old: &[usize], new: &[Seg]) -> bool {
        let on = |s: &Seg, p: [f64; 2]| dist_pt_seg(p[0], p[1], s.a[0], s.a[1], s.b[0], s.b[1]) <= s.w / 2.0 + 1e-6;
        let lost = |l: usize, p: [f64; 2]| old.iter().any(|&k| rt.segs[k].l == l && on(&rt.segs[k], p)) && !new.iter().any(|s| s.l == l && on(s, p));
        old.iter().map(|&k| rt.segs[k].l).any(|l| {
            rt.segs.iter().enumerate().any(|(k, t)| !old.contains(&k) && t.l == l && (lost(l, t.a) || lost(l, t.b)))
                || rt.vias.iter().any(|&v| lost(l, v))
                || self.all_pads[n].iter().any(|&p| self.inp.pads[p].on(l) && lost(l, [self.inp.pads[p].x, self.inp.pads[p].y]))
                || self.fsegs_of[n].iter().any(|&k| {
                    let f = &self.inp.fixed.segments[k];
                    f.layer == l && (lost(l, f.a) || lost(l, f.b))
                })
                || self.fvias_of[n].iter().any(|&k| self.fvia_mask(k) & (1u64 << l) != 0 && lost(l, [self.inp.fixed.vias[k].x, self.inp.fixed.vias[k].y]))
        })
    }

    /// terminals of net n that the finished copper does not join to the largest piece, and that are not reported open
    fn split_terms(&self, n: usize, rt: &Route) -> Vec<usize> {
        let (nt, ns) = (self.terms[n].len(), rt.segs.len());
        let mut par: Vec<usize> = (0..nt + ns + rt.vias.len()).collect();
        fn find(par: &mut [usize], mut i: usize) -> usize {
            while par[i] != i {
                par[i] = par[par[i]];
                i = par[i];
            }
            i
        }
        let mut join = |a: usize, b: usize| {
            let (x, y) = (find(&mut par, a), find(&mut par, b));
            par[x] = y;
        };
        let rv = self.vdia(n) / 2.0;
        for (i, s) in rt.segs.iter().enumerate() {
            for (j, t) in rt.segs.iter().enumerate().skip(i + 1) {
                if s.l == t.l && seg_seg(s.a, s.b, t.a, t.b) <= (s.w + t.w) / 2.0 {
                    join(nt + i, nt + j);
                }
            }
            for (j, v) in rt.vias.iter().enumerate() {
                if dist_pt_seg(v[0], v[1], s.a[0], s.a[1], s.b[0], s.b[1]) <= rv + s.w / 2.0 {
                    join(nt + i, nt + ns + j);
                }
            }
        }
        for (k, tm) in self.terms[n].iter().enumerate() {
            let pt = |l: usize, p: [f64; 2]| tm.pads.iter().any(|&i| self.inp.pads[i].on(l) && self.inp.pads[i].dist(p[0], p[1]) <= 1e-4)
                || tm.zones.iter().any(|&z| self.polys[z].on(l) && self.polys[z].inside(p));
            for (i, s) in rt.segs.iter().enumerate() {
                if pt(s.l, s.a) || pt(s.l, s.b)
                    || tm.pads.iter().any(|&i| self.inp.pads[i].on(s.l) && dist_pt_seg(self.inp.pads[i].x, self.inp.pads[i].y, s.a[0], s.a[1], s.b[0], s.b[1]) <= s.w / 2.0)
                    || tm.fsegs.iter().any(|&f| {
                        let f = &self.inp.fixed.segments[f];
                        f.layer == s.l && seg_seg(s.a, s.b, f.a, f.b) <= (s.w + f.width) / 2.0
                    })
                    || tm.fvias.iter().any(|&f| {
                        let v = &self.inp.fixed.vias[f];
                        self.fvia_mask(f) & (1u64 << s.l) != 0 && dist_pt_seg(v.x, v.y, s.a[0], s.a[1], s.b[0], s.b[1]) <= (s.w + v.dia) / 2.0
                    })
                {
                    join(k, nt + i);
                }
            }
            for (j, v) in rt.vias.iter().enumerate() {
                if (0..self.inp.layers.len()).any(|l| pt(l, *v) || self.on_fixed_of(tm, l, *v, rv)) {
                    join(k, nt + ns + j);
                }
            }
        }
        let roots: Vec<usize> = (0..nt).map(|k| find(&mut par, k)).collect();
        let main = (0..nt).filter(|k| !rt.unrouted.contains(k)).map(|k| roots[k]).max_by_key(|r| (roots.iter().filter(|x| *x == r).count(), std::cmp::Reverse(*r)));
        (0..nt).filter(|k| !rt.unrouted.contains(k) && Some(roots[*k]) != main).collect()
    }

    fn on_fixed_of(&self, tm: &Terminal, l: usize, p: [f64; 2], r: f64) -> bool {
        tm.fsegs.iter().any(|&k| {
            let f = &self.inp.fixed.segments[k];
            f.layer == l && dist_pt_seg(p[0], p[1], f.a[0], f.a[1], f.b[0], f.b[1]) <= f.width / 2.0 + r
        }) || tm.fvias.iter().any(|&k| {
            let v = &self.inp.fixed.vias[k];
            self.fvia_mask(k) & (1u64 << l) != 0 && norm(sub(p, [v.x, v.y])) <= v.dia / 2.0 + r
        })
    }

    /// Safety net at the end: whatever step it was, copper that does not hold together is reported as open
    fn report_split(&mut self, routes: &mut [Route]) {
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

    /// segments of rt on layer l with an end at p (except `skip`)
    fn ends_at(rt: &Route, l: usize, p: [f64; 2], skip: usize) -> Vec<usize> {
        rt.segs.iter().enumerate().filter(|(k, t)| *k != skip && t.l == l && (same(t.a, p) || same(t.b, p))).map(|(k, _)| k).collect()
    }

    /// Push-and-shove: move segment j of net b sideways, on its own layer, its two neighbours
    /// keep their directions (their shared corners slide along them), until it is legal and clear of the copper
    /// `away` (net f). A segment of a third net in the way is shoved along, at most `depth` 2.
    fn shove_seg(&self, routes: &[Route], b: usize, j: usize, away: &[Seg], f: usize, depth: usize) -> Option<Vec<Route>> {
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
            k != j && t.l == s.l && [t.a, t.b].iter().any(|e| !same(*e, s.a) && !same(*e, s.b) && dist_pt_seg(e[0], e[1], s.a[0], s.a[1], s.b[0], s.b[1]) < 1e-6)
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
            for step in 1..=self.inp.shove_steps {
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
                        r2.segs.iter().enumerate().find(|(_, t)| {
                            cand.iter().any(|c| c.l == t.l && seg_seg(c.a, c.b, t.a, t.b) - c.w / 2.0 - t.w / 2.0 < self.clr(b, m as i64) - 1e-6)
                        }).map(|(k, _)| (m, k))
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

    /// remove dangling copper: a segment with an end that touches nothing of its net
    fn remove_stubs(&self, routes: &mut [Route], only: Option<usize>) -> usize {
        let mut removed = 0;
        for n in 0..routes.len() {
            if only.map_or(false, |o| o != n) {
                continue;
            }
            let mut keep: Vec<Seg> = Vec::new(); // loose at one end, but the net needs them
            loop {
                let rt = &routes[n];
                let conn = |i: usize, e: [f64; 2], l: usize| -> bool {
                    self.on_own_fixed(n, l, e, 1e-4) || self.all_pads[n].iter().any(|&pi| {
                        let p = &self.inp.pads[pi];
                        p.on(l) && p.dist(e[0], e[1]) <= 1e-4
                    }) || rt.vias.iter().any(|v| norm(sub(*v, e)) <= self.vdia(n) / 2.0)
                        || rt.segs.iter().enumerate().any(|(k, t)| k != i && t.l == l && dist_pt_seg(e[0], e[1], t.a[0], t.a[1], t.b[0], t.b[1]) <= t.w / 2.0)
                };
                let bad = rt.segs.iter().enumerate().position(|(i, s)| {
                    !keep.iter().any(|k| k.l == s.l && k.a == s.a && k.b == s.b) && (seg_len(s) < 1e-6 || !conn(i, s.a, s.l) || !conn(i, s.b, s.l))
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

    /// Area rip-up, the fallback when the targeted repair fails (typically two nets that must cross at
    /// interleaved pins, e.g. the D+/D- contacts of a USB-C receptacle): every net with copper near the failed
    /// net's open pads is ripped up, then the failed net, its pair partner and the rest are routed again in
    /// several orders (failed net first, partner first) and radii. The first legal result with fewer open pads is
    /// kept; otherwise nothing changes.
    fn area_ripup(&mut self, f: usize, order: &[usize], routes: &mut Vec<Route>, pf: f32) {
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
                    eprintln!("area rip-up r={rad} mm around {} ({} nets, {} first): unrouted pads {before} -> {after} ({})",
                        self.inp.nets[f].name, hood.len() + 1, self.inp.nets[first[0]].name, if ok { "kept" } else { "undone" });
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

    /// Pull-tight on the finished, legal copper: a corner b between a-b and b-c goes when a->c
    /// (straight, or with one 45-degree knee) is legal with the preferred clearance and shorter. Pair members keep
    /// their coupled run.
    fn pull_tight_final(&self, routes: &mut [Route], only: Option<usize>) -> f64 {
        let mut gain = 0.0;
        let dbg = std::env::var("SXDEBUG").is_ok();
        let mut why = [0usize; 6]; // corners: fixed, not 2 segs, width/branch, no shorter candidate, acute, illegal
        for n in 0..routes.len() {
            if self.partner[n].is_some() || self.bundle_of[n].is_some() || only.map_or(false, |o| o != n) {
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
                            why[0] += 1;
                            continue;
                        }
                        let at_b = Self::ends_at(&rt, s1.l, b, i);
                        if at_b.len() != 1 {
                            why[1] += 1;
                            continue;
                        }
                        let k = at_b[0];
                        let s2 = &rt.segs[k];
                        if (s2.w - s1.w).abs() > 1e-9
                            || rt.segs.iter().enumerate().any(|(q, t)| q != i && q != k && t.l == s1.l && dist_pt_seg(b[0], b[1], t.a[0], t.a[1], t.b[0], t.b[1]) < 1e-6)
                        {
                            why[2] += 1;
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
                                why[3] += 1;
                                continue;
                            }
                            // corners at a and c: no acute angle against the copper that stays there
                            let ok_end = |p: [f64; 2], d_new: [f64; 2], skip: [usize; 2]| {
                                let others: Vec<&Seg> = rt.segs.iter().enumerate().filter(|(q, t)| !skip.contains(q) && t.l == s1.l && (same(t.a, p) || same(t.b, p))).map(|(_, t)| t).collect();
                                let lim = if others.len() == 1 { 1e-6 } else { 0.7072 };
                                others.iter().all(|t| {
                                    let d_o = unit(if same(t.a, p) { sub(t.b, t.a) } else { sub(t.a, t.b) });
                                    dot(d_o, d_new) <= lim
                                })
                            };
                            let np = pts.len();
                            if !self.fixed_point(n, &rt, s1.l, a) && !ok_end(a, unit(sub(pts[1], pts[0])), [i, k]) {
                                why[4] += 1;
                                continue;
                            }
                            if !self.fixed_point(n, &rt, s1.l, c) && !ok_end(c, unit(sub(pts[np - 2], pts[np - 1])), [i, k]) {
                                why[4] += 1;
                                continue;
                            }
                            if np == 3 && dot(unit(sub(pts[1], pts[0])), unit(sub(pts[2], pts[1]))) < 0.7 {
                                why[4] += 1;
                                continue;
                            }
                            let segs: Vec<Seg> = pts.windows(2).map(|w| Seg { l: s1.l, w: s1.w, a: w[0], b: w[1] }).collect();
                            if self.taps_lost(n, &rt, &[i, k], &segs) {
                                why[2] += 1;
                                continue;
                            }
                            if !self.copper_ok(n, &segs, &[], routes, true) {
                                why[5] += 1;
                                continue;
                            }
                            if let Some(b) = &self.inp.broadside {
                                let mut t = routes.to_vec();
                                t[n].segs.extend(segs.iter().cloned());
                                if self.broad_runs(&t, Some(n)).iter().any(|r| r.2 > b.max_run) {
                                    why[5] += 1;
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
                                why[2] += 1;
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
        if dbg {
            eprintln!("pull-tight corners: fixed {} not-2 {} width/branch {} no-gain {} acute {} illegal {}", why[0], why[1], why[2], why[3], why[4], why[5]);
        }
        gain
    }

    /// routed length of net n between two pads, along its copper (vias join the layers); with the segments used
    fn path_len(&self, n: usize, rt: &Route, ends: [usize; 2]) -> Option<(f64, Vec<usize>)> {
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
        let all_ends: Vec<([f64; 2], usize)> = rt.segs.iter().flat_map(|s| [(s.a, s.l), (s.b, s.l)]).chain(rt.vias.iter().flat_map(|v| (0..self.nl).map(move |l| (*v, l)))).collect();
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
        let _ = n;
        let nn = pts.len();
        let mut adj = vec![Vec::new(); nn];
        for &(a, b, w, i) in &edges {
            adj[a].push((b, w, i));
            adj[b].push((a, w, i));
        }
        let mut dist = vec![f64::MAX; nn];
        let mut prev: Vec<Option<(usize, usize)>> = vec![None; nn];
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
        while let Some((u, i)) = prev[k] {
            if i != usize::MAX {
                used.push(i);
            }
            k = u;
        }
        Some((dist[pad_node[1]], used))
    }

    /// one 45-degree bump (trapezoid) that makes net m up to d longer, on a straight piece of `on_path`, away from
    /// `other` where possible
    fn place_bump(&self, routes: &mut [Route], m: usize, other: Option<usize>, on_path: &[usize], d: f64) -> bool {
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
            let pd = |q: [f64; 2]| other.iter().flat_map(|&o| routes[o].segs.iter()).filter(|t| t.l == s.l).map(|t| dist_pt_seg(q[0], q[1], t.a[0], t.a[1], t.b[0], t.b[1])).fold(f64::MAX, f64::min);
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
    fn match_lengths(&self, routes: &mut [Route]) -> Vec<LengthOut> {
        let nn = routes.len();
        self.inp.lengths.iter().filter(|s| s.net < nn).map(|sp| {
            let refl = match (sp.reference, sp.ref_ends) {
                (Some(r), Some(e)) => self.path_len(r, &routes[r], e).map(|x| x.0),
                _ => None,
            };
            let mut bumps = 0;
            let mut len = -1.0;
            for _ in 0..200 {
                let Some((l, path)) = self.path_len(sp.net, &routes[sp.net], sp.ends) else { break };
                len = l;
                match refl {
                    // aim a little inside the tolerance (the smallest bump adds 0.04 mm)
                    Some(r) if l < r - sp.tol && self.place_bump(routes, sp.net, None, &path, (r - 0.98 * sp.tol - l).max(0.045)) => bumps += 1,
                    _ => break,
                }
            }
            let ok = len >= 0.0 && sp.max_length.map_or(true, |m| len <= m + 1e-6)
                && (sp.reference.is_none() || refl.map_or(false, |r| (len - r).abs() <= sp.tol + 1e-6));
            LengthOut { net: self.inp.nets[sp.net].name.clone(), length: len, max_length: sp.max_length,
                reference: sp.reference.map(|r| self.inp.nets[r].name.clone()), ref_length: refl, tol: sp.tol, bumps, ok }
        }).collect()
    }

    /// for every open net: the nets whose copper lies on the way it would take
    fn blockers(&mut self, routes: &[Route]) -> Vec<(String, Vec<String>)> {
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
    fn congestion(&self) -> Congestion {
        let k = (1.0 / self.g).round().max(1.0) as usize;
        let (cx, cy) = (self.nx.div_ceil(k), self.ny.div_ceil(k));
        let nc = self.nx * self.ny;
        let layers = (0..self.nl).map(|l| {
            let mut v = vec![0.0f32; cx * cy];
            for c in 0..nc {
                v[(c / self.nx) / k * cx + (c % self.nx) / k] += self.hist[l * nc + c];
            }
            v
        }).collect();
        Congestion { size: k as f64 * self.g, x0: self.x0, y0: self.y0, nx: cx, ny: cy, layers }
    }

    /// New places for the nets inside each swap group, by the least total distance from a pad to where the net leaves
    /// the group in this routing (minimum-length matching also removes crossings). Returns the moves
    /// (from pad, to pad), pads without a net included.
    fn swaps(&self, routes: &[Route], by_route: bool) -> Vec<(usize, usize)> {
        let mut out = Vec::new();
        let paired = |n: usize| self.partner[n].is_some();
        for g in &self.inp.swap_groups {
            let mut lists = vec![g.pads.clone()];
            lists.extend(g.linked.iter().filter(|l| l.len() == g.pads.len()).cloned());
            // places that take part: no pair member and no fixed copper on any pad of them
            let free: Vec<usize> = (0..g.pads.len()).filter(|&k| lists.iter().all(|l| {
                let p = &self.inp.pads[l[k]];
                p.net < 0 || (!paired(p.net as usize) && self.inp.nets[p.net as usize].route && !self.on_own_fixed(p.net as usize, *p.layers.first().unwrap_or(&0), [p.x, p.y], p.hw.min(p.hh)))
            })).collect();
            let m = free.len();
            if m < 2 {
                continue;
            }
            // cost of the content of place i standing on place j
            let mut cost = vec![vec![0.0f64; m]; m];
            for l in &lists {
                let bb = free.iter().map(|&k| &self.inp.pads[l[k]]).fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |b, p| [b[0].min(p.x), b[1].min(p.y), b[2].max(p.x), b[3].max(p.y)]);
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
                    let esc = near(routes[n].segs.iter().flat_map(|s| {
                        let k = (norm(sub(s.b, s.a)) / 0.25).ceil().max(1.0) as usize;
                        (0..=k).map(move |t| add(s.a, mul(sub(s.b, s.a), t as f64 / k as f64)))
                    }).filter(|p| by_route && outside(*p)).collect())
                        .or_else(|| near(self.net_pads[n].iter().filter(|&&q| q != l[ki]).map(|&q| [self.inp.pads[q].x, self.inp.pads[q].y]).collect()));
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
    fn match_pair(&self, routes: &mut [Route], pr: &PairSpec) -> (f64, f64, usize) {
        let mut bumps = 0;
        for _ in 0..12 {
            let (lp, sp) = match self.path_len(pr.p, &routes[pr.p], pr.ends_p) {
                Some(x) => x,
                None => return (-1.0, -1.0, bumps),
            };
            let (ln, sn) = match self.path_len(pr.n, &routes[pr.n], pr.ends_n) {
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
        let lp = self.path_len(pr.p, &routes[pr.p], pr.ends_p).map_or(-1.0, |x| x.0);
        let ln = self.path_len(pr.n, &routes[pr.n], pr.ends_n).map_or(-1.0, |x| x.0);
        (lp, ln, bumps)
    }

    /// open terminals of a route that some order of the nets could still connect (not closed in by fixed things)
    fn open_live(&self, n: usize, rt: &Route) -> usize {
        rt.unrouted.iter().filter(|&&t| !self.dead[n].as_ref().map_or(false, |d| d[t])).count()
    }

    /// what a route costs, in mm: length by layer, vias, and the length closer to foreign copper than preferred
    fn route_cost(&self, n: usize, rt: &Route, routes: &[Route]) -> f64 {
        let via = self.inp.via.as_ref().map_or(0.0, |v| v.cost);
        let mut c = via * rt.vias.len() as f64 + 1000.0 * rt.unrouted.len() as f64;
        for s in &rt.segs {
            c += self.wlen(s.l, s.a, s.b) * self.inp.layer_cost.get(s.l).copied().unwrap_or(1.0);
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
    fn direct_len(&self, d: &DirectSpec, routes: &[Route]) -> Option<f64> {
        let n = self.inp.pads[d.a].net as usize;
        let mut rt = Route { segs: routes[n].segs.clone(), ..Route::default() };
        rt.segs.extend(self.inp.fixed.segments.iter().filter(|f| f.net == n as i64).map(|f| Seg { l: f.layer, w: f.width, a: f.a, b: f.b }));
        self.path_len(n, &rt, [d.a, d.b]).map(|x| x.0)
    }

    /// every `direct` rule that held before still holds
    fn direct_kept(&self, old: &[Route], new: &[Route]) -> bool {
        self.inp.direct.iter().all(|d| match (self.direct_len(d, old), self.direct_len(d, new)) {
            (Some(a), Some(b)) => b <= a.max(d.max) + 1e-6,
            (Some(_), None) => false,
            _ => true,
        })
    }

    /// The last pass (see `refine`). Pairs and bundles keep their coupled run.
    fn refine(&mut self, routes: &mut Vec<Route>) {
        const MIN_GAIN: f64 = 0.3;
        // the negotiation's memory of contested cells would keep nets out of ways that are free now
        let hist = std::mem::replace(&mut self.hist, Vec::new());
        self.hist = vec![0.0; hist.len()];
        let nn = routes.len();
        let free = |r: &Router, n: usize| r.partner[n].is_none() && r.bundle_of[n].is_none();
        for _pass in 0..6 {
            let mut changed = 0;
            let mut cost: Vec<f64> = (0..nn).map(|n| self.route_cost(n, &routes[n], routes)).collect();
            // most expensive nets against their straight distance first
            let mut order: Vec<(f64, usize)> = (0..nn).filter(|&n| self.inp.nets[n].route && self.terms[n].len() > 1 && free(self, n) && !routes[n].segs.is_empty()).map(|n| {
                let ps: Vec<[f64; 2]> = (0..self.terms[n].len()).map(|t| self.term_pos(n, t)).collect();
                let oct = |a: [f64; 2], b: [f64; 2]| { let (x, y) = ((a[0] - b[0]).abs(), (a[1] - b[1]).abs()); x.max(y) + (SQ2 - 1.0) * x.min(y) };
                let mut d = vec![f64::MAX; ps.len()];
                let mut left: Vec<usize> = (1..ps.len()).collect();
                let (mut u, mut mst) = (0usize, 0.0);
                while !left.is_empty() {
                    for &k in &left {
                        d[k] = d[k].min(oct(ps[u], ps[k]));
                    }
                    let i = (0..left.len()).min_by(|&i, &j| d[left[i]].partial_cmp(&d[left[j]]).unwrap()).unwrap();
                    u = left.swap_remove(i);
                    mst += d[u];
                }
                (cost[n] - mst, n)
            }).collect();
            order.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap().then(a.1.cmp(&b.1)));
            for &(_, n) in &order {
                // 1. alone, everything else fixed
                let mut cur = routes.clone();
                cur[n] = Route::default();
                cur[n] = self.route_one(n, &cur, 1.0, true);
                self.tidy(&mut cur, n);
                let c = self.route_cost(n, &cur[n], &cur);
                if c < cost[n] - MIN_GAIN && cur[n].unrouted.len() <= routes[n].unrouted.len() && self.split_terms(n, &cur[n]).is_empty()
                    && self.conflicts(&cur).is_empty() && self.direct_kept(routes, &cur)
                {
                    if self.inp.verbose {
                        eprintln!("refine {}: {:.1} -> {:.1}", self.inp.nets[n].name, cost[n], c);
                    }
                    self.stats.refined += 1;
                    self.stats.refine_gain += cost[n] - c;
                    cost[n] = c;
                    *routes = cur;
                    changed += 1;
                }
                // 2. the nets on its direct way after it
                if !self.inp.refine_rip {
                    continue;
                }
                let wish = self.route_one(n, routes, 1.0, false);
                if !wish.unrouted.is_empty() || self.route_cost(n, &wish, &vec![Route::default(); nn]) > cost[n] - 1.0 {
                    continue;
                }
                let mut tmp = routes.clone();
                tmp[n] = wish;
                let mut foes: Vec<usize> = self.conflicts(&tmp).into_iter().filter(|c| c.3 != usize::MAX - 1)
                    .filter_map(|(a, _, b, _)| if a == n { Some(b) } else if b == n { Some(a) } else { None }).collect();
                foes.sort_unstable();
                foes.dedup();
                if foes.is_empty() || foes.len() > self.inp.ripup_k || foes.iter().any(|&f| !free(self, f)) {
                    continue;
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
                if after < before - MIN_GAIN && all.iter().all(|&m| cur[m].unrouted.len() <= routes[m].unrouted.len() && self.split_terms(m, &cur[m]).is_empty())
                    && self.conflicts(&cur).is_empty() && self.direct_kept(routes, &cur)
                {
                    if self.inp.verbose {
                        eprintln!("refine {} with {:?}: {before:.1} -> {after:.1}", self.inp.nets[n].name, foes.iter().map(|&f| &self.inp.nets[f].name).collect::<Vec<_>>());
                    }
                    self.stats.refined += all.len();
                    self.stats.refine_gain += before - after;
                    *routes = cur;
                    for &m in &all {
                        cost[m] = self.route_cost(m, &routes[m], routes);
                    }
                    changed += 1;
                }
            }
            if self.inp.progress {
                eprintln!("[{:7.1} s] last pass {}: {changed} change(s), {:.1} mm saved so far", self.elapsed(), _pass + 1, self.stats.refine_gain);
            }
            if changed == 0 {
                break;
            }
        }
        self.hist = hist;
    }

    fn tidy(&self, routes: &mut [Route], n: usize) {
        self.remove_stubs(routes, Some(n));
        if self.inp.pulltight {
            self.pull_tight_final(routes, Some(n));
            self.remove_stubs(routes, Some(n));
        }
    }

    fn run(&mut self) -> (Vec<Route>, usize, usize) {
        let nn = self.inp.nets.len();
        if let Some(st) = self.inp.start.clone() {
            let mut routes = vec![Route::default(); nn];
            for g in &st.segments {
                routes[g.net as usize].segs.push(Seg { l: g.layer, w: g.width, a: g.a, b: g.b });
            }
            for v in &st.vias {
                routes[v.net as usize].vias.push([v.x, v.y]);
            }
            self.report_split(&mut routes);
            if self.inp.refine {
                self.refine(&mut routes);
            }
            let cf = self.conflicts(&routes).len();
            return (routes, cf, 0);
        }
        let mut order: Vec<usize> = (0..nn).filter(|&n| self.inp.nets[n].route && self.terms[n].len() > 1).collect();
        // priority first, then small nets first; a seed shuffles equal priorities
        let mut rng = self.inp.seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        let mut key: Vec<(f64, f64, u64, usize)> = order.iter().map(|&n| {
            let ps: Vec<[f64; 2]> = (0..self.terms[n].len()).map(|t| self.term_pos(n, t)).collect();
            let bx = ps.iter().map(|p| p[0]).fold(f64::MIN, f64::max) - ps.iter().map(|p| p[0]).fold(f64::MAX, f64::min);
            let by = ps.iter().map(|p| p[1]).fold(f64::MIN, f64::max) - ps.iter().map(|p| p[1]).fold(f64::MAX, f64::min);
            rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (-self.inp.nets[n].priority, bx + by, if self.inp.seed == 0 { 0 } else { rng >> 33 }, n)
        }).collect();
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
        for pr in self.inp.pairs.clone() {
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
        let mut routes = vec![Route::default(); nn];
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
        let boxes: Vec<[f64; 4]> = (0..nn).map(|n| {
            (0..self.terms[n].len()).map(|t| self.term_pos(n, t)).fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |b, p| {
                [b[0].min(p[0] - 1.0), b[1].min(p[1] - 1.0), b[2].max(p[0] + 1.0), b[3].max(p[1] + 1.0)]
            })
        }).collect();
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
            let meet = |a: usize, b: usize| boxes[a][0] < boxes[b][2] && boxes[b][0] < boxes[a][2] && boxes[a][1] < boxes[b][3] && boxes[b][1] < boxes[a][3];
            while !todo.is_empty() {
                let mut batch = vec![todo[0]];
                let mut waits: Vec<usize> = Vec::new();
                for &n in todo.iter().skip(1).take(6 * size) {
                    if batch.len() >= size {
                        break;
                    }
                    // a follower waits for the member it follows
                    if self.leader[n].map_or(false, |(m, _)| batch.contains(&m) || waits.contains(&m)) {
                        waits.push(n);
                        continue;
                    }
                    if batch.iter().filter(|&&b| meet(b, n)).count() <= crowd && batch.iter().all(|&b| self.partner[n] != Some(b) && !foes.contains(&(b.min(n), b.max(n)))) {
                        batch.push(n);
                    } else {
                        waits.push(n);
                    }
                }
                todo.retain(|n| !batch.contains(n));
                let rs = self.route_batch(&batch, &routes, pf, false);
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
            let mut cf = self.conflicts(&routes);
            last_cf = cf.len();
            // members of a bundle that cross are negotiated like a conflict for some rounds (dearer cells, both moved);
            // the best legal state on the way is kept
            let cross: Vec<(usize, usize, usize, usize)> = self.bundles.iter().flat_map(|b| self.crossing_segs(b, &routes)).collect();
            if !cross.is_empty() || best_legal.is_some() {
                let key = (routes.iter().map(|r| r.unrouted.len()).sum::<usize>(), cross.len());
                if cf.is_empty() && best_legal.as_ref().map_or(true, |b| key < b.0) {
                    best_legal = Some((key, routes.clone()));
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
            let fol: Vec<usize> = (0..nn).filter(|&n| match (self.bundle_of[n], self.leader[n]) {
                (Some(b), _) if it <= 6 => self.bundles[b].iter().any(|m| d.contains(m)),
                (_, Some((m, _))) => d.contains(&m),
                _ => false,
            }).collect();
            d.extend(fol);
            d.sort();
            d.dedup();
            for &n in &d {
                self.trouble[n] += 1;
            }
            if self.inp.verbose || self.inp.progress {
                let unr: usize = routes.iter().map(|r| r.unrouted.len()).sum();
                eprintln!("[{:7.1} s] round {it}: conflicts {} unrouted {unr} vias {} re-routed {} next {}", self.elapsed(), cf.len(),
                    routes.iter().map(|r| r.vias.len()).sum::<usize>(), dirty.len(), d.len());
            }
            if self.inp.verbose {
                if cf.len() <= 6 {
                    for &(a, i, b, j) in &cf {
                        let at = |n: usize, k: usize| if k < routes[n].segs.len() { format!("{:?}", routes[n].segs[k].a) } else { "via/pad".into() };
                        eprintln!("   {} {} <-> {} {}", self.inp.nets[a].name, at(a, i), self.inp.nets[b].name, at(b, j));
                    }
                }
            }
            if cf.is_empty() {
                break;
            }
            // the round with the fewest nets in trouble is where the strict phase starts from
            if best_round.as_ref().map_or(true, |b| d.len() < b.0) {
                best_round = Some((d.len(), routes.clone(), d.clone()));
            }
            self.bump_history(&routes, &cf);
            // the overlap price is capped: beyond it A* only searches the whole board for nothing
            pf = (pf * 1.6).min(self.inp.pf_cap as f32);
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
                let mut spots: Vec<[f64; 2]> = Vec::new();
                for &(a, i, b, j) in &cf {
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
                let mut hood: Vec<usize> = (0..nn).filter(|&n| {
                    !d.contains(&n) && routes[n].segs.iter().any(|sg| spots.iter().any(|p| dist_pt_seg(p[0], p[1], sg.a[0], sg.a[1], sg.b[0], sg.b[1]) < r))
                }).collect();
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
            let now: usize = self.bundles.iter().map(|b| self.crossing_segs(b, &routes).len()).sum();
            if last_cf > 0 || key < (routes.iter().map(|r| r.unrouted.len()).sum(), now) {
                routes = r;
                last_cf = 0;
            }
        }
        self.stats.t_negotiate = self.elapsed();
        if last_cf > 0 {
            // no clean solution: route conflicting nets again with other copper as a hard obstacle. One net of each
            // conflict is enough: the ones in most conflicts go, the others keep their copper
            if let (Some((k, r, d)), true) = (best_round.take(), maxit > 0) {
                if k < dirty.len() {
                    routes = r;
                    dirty = d;
                }
            }
            let bad: Vec<usize> = if maxit == 0 {
                order.clone()
            } else {
                let mut foes: Vec<FxSet<usize>> = vec![FxSet::default(); nn];
                let mut out: Vec<usize> = (0..nn).filter(|&n| dirty.contains(&n) && !routes[n].unrouted.is_empty()).collect();
                for (a, _, b, j) in self.conflicts(&routes) {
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
            for &n in &order {
                if bad.contains(&n) {
                    let r = self.route_one(n, &routes, pf, true);
                    routes[n] = r;
                }
            }
            last_cf = self.conflicts(&routes).len();
        }
        // repair: a net with pads left finds its wish path (other copper only a cost);
        // the nets in its way (at most k) are shoved sideways (critical nets, or when rip-up is off) or ripped up
        // (shove failed, or ordinary nets). The failed net is routed first, then the ripped ones. Kept only if
        // fewer pads stay unconnected and the copper is legal.
        if self.inp.ripup || self.inp.shove {
            for _pass in 0..2 {
                let failed: Vec<usize> = order.iter().copied().filter(|&n| self.open_live(n, &routes[n]) > 0).collect();
                if failed.is_empty() {
                    break;
                }
                for f in failed {
                    let before: usize = routes.iter().map(|r| r.unrouted.len()).sum();
                    let wish = self.route_one(f, &routes, 1.0, false);
                    if !wish.unrouted.is_empty() && wish.unrouted.len() >= routes[f].unrouted.len() {
                        if self.inp.verbose {
                            eprintln!("net {}: blocked by fixed copper (pads, keep-outs, edge), no rip-up or shove helps", self.inp.nets[f].name);
                        }
                        continue;
                    }
                    let mut tmp = routes.clone();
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
                    blockers.truncate(self.inp.ripup_k);
                    if blockers.is_empty() {
                        continue;
                    }
                    let saved = routes.clone();
                    let (mut ripped, mut shoved): (Vec<usize>, Vec<usize>) = (Vec::new(), Vec::new());
                    for (b, segs) in &blockers {
                        let b = *b;
                        let shove_first = self.inp.shove && self.inp.nets[b].shovable && (self.inp.nets[b].critical || !self.inp.ripup);
                        let mut done = false;
                        if shove_first {
                            let mut js = segs.clone();
                            js.sort();
                            js.dedup();
                            let mut cur = routes.clone();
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
                                routes = cur;
                                shoved.push(b);
                                done = true;
                            }
                        }
                        if !done && self.inp.ripup {
                            routes[b] = Route::default();
                            ripped.push(b);
                            for pm in self.partner[b].into_iter().chain((0..nn).filter(|&m| self.leader[m].map_or(false, |l| l.0 == b))) {
                                if !ripped.contains(&pm) && pm != f {
                                    routes[pm] = Route::default();
                                    ripped.push(pm);
                                }
                            }
                        }
                    }
                    routes[f] = Route::default();
                    let r = self.route_one(f, &routes, pf, true);
                    routes[f] = r;
                    for &n in &order {
                        if ripped.contains(&n) {
                            let r = self.route_one(n, &routes, pf, true);
                            routes[n] = r;
                        }
                    }
                    let after: usize = routes.iter().map(|r| r.unrouted.len()).sum();
                    let ok = after < before && self.conflicts(&routes).is_empty();
                    if self.inp.verbose {
                        let nm = |v: &Vec<usize>| v.iter().map(|&b| self.inp.nets[b].name.clone()).collect::<Vec<_>>();
                        eprintln!("ripped {:?} shoved {:?} to free net {}: unrouted pads {} -> {} ({})", nm(&ripped), nm(&shoved), self.inp.nets[f].name, before, after,
                            if ok { "kept" } else { "undone" });
                    }
                    if ok {
                        self.stats.ripups_kept += ripped.len();
                        self.stats.shoves += shoved.len();
                    } else {
                        self.stats.ripups_undone += ripped.len();
                        routes = saved;
                        if self.inp.ripup {
                            self.area_ripup(f, &order, &mut routes, pf);
                        }
                    }
                }
            }
            last_cf = self.conflicts(&routes).len();
        }
        // bundles that still cross: route the whole bundle once more against the finished rest, forwards and
        // backwards; kept only when it crosses less, leaves nothing more open and is legal
        for bi in 0..self.bundles.len() {
            let b = self.bundles[bi].clone();
            let (x0, _) = self.bundle_crossings(&b, &routes);
            if x0 == 0 {
                continue;
            }
            let open = |r: &[Route]| r.iter().map(|x| x.unrouted.len()).sum::<usize>();
            let gap = b.iter().find_map(|&n| self.leader[n]).map_or(0.0, |l| l.1);
            let keep = self.leader.clone();
            let mut best = (x0, routes.clone());
            for rev in [false, true] {
                let seq: Vec<usize> = if rev { b.iter().rev().copied().collect() } else { b.clone() };
                let mut cur = routes.clone();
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
                if x < best.0 && open(&cur) <= open(&routes) && self.conflicts(&cur).len() <= last_cf {
                    best = (x, cur);
                }
            }
            self.leader = keep;
            if self.inp.verbose {
                eprintln!("bundle of {} from {}: crossings {x0} -> {}", self.inp.nets[b[0]].name, b.len(), best.0);
            }
            routes = best.1;
        }
        // broadside, last resort: a net still running on top of another for more than max_run is routed again with
        // every such cell closed; where that fails it stays open and is reported
        if let Some(b) = self.inp.broadside.clone() {
            for _ in 0..nn {
                let Some(bad) = self.broad_runs(&routes, None).into_iter().find(|r| r.2 > b.max_run) else { break };
                let len = |n: usize| routes[n].segs.iter().map(seg_len).sum::<f64>();
                let mut who: Vec<usize> = bad.3.iter().flat_map(|c| [c.0, c.2]).collect();
                who.sort_unstable();
                who.dedup();
                let n = who.into_iter().min_by(|&x, &y| len(x).partial_cmp(&len(y)).unwrap()).unwrap();
                self.broad_hard = true;
                let r = self.route_one(n, &routes, pf, true);
                self.broad_hard = false;
                routes[n] = r;
            }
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
        if self.inp.refine {
            self.refine(&mut routes);
        }
        last_cf = last_cf.max(self.conflicts(&routes).len());
        self.report_split(&mut routes);
        self.stats.closed_in = self.dead.iter().flatten().map(|d| d.iter().filter(|&&x| x).count()).sum();
        self.stats.t_finish = self.elapsed() - self.stats.t_negotiate - self.stats.t_repair;
        (routes, last_cf, it)
    }
}

/// minimum-cost assignment (Hungarian method, O(n^3)): row i goes to column result[i]
fn hungarian(cost: &[Vec<f64>]) -> Vec<usize> {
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

fn main() {
    let t0 = std::time::Instant::now();
    let mut s = String::new();
    std::io::stdin().read_to_string(&mut s).expect("stdin");
    let inp: Input = serde_json::from_str(&s).expect("input JSON");
    let mut r = Router::new(inp);
    let (mut routes, mut conflicts, mut iterations) = r.run();
    // pin swapping: new places from this first routing, then everything once more; the better of the two stays
    let mut swaps = Vec::new();
    if !r.inp.swap_groups.is_empty() {
        let via = r.inp.via.as_ref().map_or(0.0, |v| v.cost);
        let score = |rs: &[Route], c: usize| (rs.iter().map(|x| x.unrouted.len()).sum::<usize>() + c,
            rs.iter().map(|x| x.segs.iter().map(seg_len).sum::<f64>() + via * x.vias.len() as f64).sum::<f64>());
        // which pad's net stands on each pad now
        let mut from: Vec<usize> = (0..r.inp.pads.len()).collect();
        let org: Vec<i64> = r.inp.pads.iter().map(|p| p.net).collect();
        // by the routed ways out of the group, by the straight distance to the other pads, and by the ways once more
        for by_route in [true, false, true] {
            let sw = r.swaps(&routes, by_route);
            if sw.is_empty() {
                continue;
            }
            let mut from2 = from.clone();
            for &(a, b) in &sw {
                from2[b] = from[a];
            }
            let mut inp2: Input = serde_json::from_str(&s).expect("input JSON");
            for (p, q) in inp2.pads.iter_mut().zip(&from2) {
                p.net = org[*q];
            }
            // one router at a time in memory
            r.scratch = Vec::new();
            r.tkeys = Vec::new();
            r.vkeys = Vec::new();
            let mut r2 = Router::new(inp2);
            let (routes2, conflicts2, it2) = r2.run();
            let (a, b) = (score(&routes, conflicts), score(&routes2, conflicts2));
            if r.inp.verbose {
                eprintln!("pin swap: {} pins changed, open + conflicts {} -> {}, length + vias {:.1} -> {:.1} ({})", sw.len(), a.0, b.0, a.1, b.1, if b < a { "kept" } else { "undone" });
            }
            if b < a {
                (r, routes, conflicts, iterations, from) = (r2, routes2, conflicts2, it2, from2);
            }
        }
        swaps = from.iter().enumerate().filter(|(p, &q)| *p != q && org[q] >= 0).map(|(p, &q)| (org[q] as usize, q, p)).collect();
    }
    let mut pairs = Vec::new();
    for pr in r.inp.pairs.clone() {
        let (lp, ln, bumps) = r.match_pair(&mut routes, &pr);
        pairs.push(PairOut { p: r.inp.nets[pr.p].name.clone(), n: r.inp.nets[pr.n].name.clone(), len_p: lp, len_n: ln, skew: (lp - ln).abs(), bumps });
    }
    let lengths = r.match_lengths(&mut routes);
    r.report_split(&mut routes);
    if !r.inp.pairs.is_empty() || !lengths.is_empty() {
        conflicts = conflicts.max(r.conflicts(&routes).len());
    }
    if r.inp.verbose {
        for p in &pairs {
            eprintln!("pair {} / {}: {:.3} / {:.3} mm, skew {:.3} mm, {} bump(s)", p.p, p.n, p.len_p, p.len_n, p.skew, p.bumps);
        }
        eprintln!("stats: {}", serde_json::to_string(&r.stats).unwrap());
    }
    let mut tr = r.trouble.clone();
    for (n, rt) in routes.iter().enumerate() {
        tr[n] += 10 * rt.unrouted.len();
    }
    let trouble = tr.iter().enumerate().filter(|(_, &t)| t > 0).map(|(n, &t)| (r.inp.nets[n].name.clone(), t)).collect();
    let mut layer_dir_share = Vec::new();
    for l in 0..r.nl {
        if !r.has_dir(l) {
            continue;
        }
        let h = r.inp.layer_dir[l] == "h";
        let (mut tot, mut good) = (0.0, 0.0);
        for rt in &routes {
            for sg in rt.segs.iter().filter(|s| s.l == l) {
                let (dx, dy) = ((sg.b[0] - sg.a[0]).abs(), (sg.b[1] - sg.a[1]).abs());
                tot += norm(sub(sg.b, sg.a));
                if (h && dy < 1e-6) || (!h && dx < 1e-6) {
                    good += norm(sub(sg.b, sg.a));
                }
            }
        }
        layer_dir_share.push((r.inp.layers[l].clone(), r.inp.layer_dir[l].clone(), if tot > 0.0 { good / tot } else { 1.0 }));
    }
    let mut out = Output { segments: vec![], vias: vec![], unrouted: vec![], unrouted_copper: vec![], conflicts, length: 0.0, iterations, millis: 0, pairs, stats: r.stats.clone(), trouble, layer_dir_share, fanout_failed: vec![], broadside: vec![], bundles: vec![], lengths: vec![], blocked_by: vec![], congestion: None, swaps: vec![] };
    for (n, rt) in routes.iter().enumerate() {
        let ns = &r.inp.nets[n];
        for sg in &rt.segs {
            out.length += ((sg.b[0] - sg.a[0]).powi(2) + (sg.b[1] - sg.a[1]).powi(2)).sqrt();
            out.segments.push(SegOut { net: ns.name.clone(), layer: r.inp.layers[sg.l].clone(), width: sg.w, a: sg.a, b: sg.b });
        }
        for p in &rt.vias {
            out.vias.push(ViaOut { net: ns.name.clone(), x: p[0], y: p[1], dia: r.vdia(n), drill: r.vdrill(n) });
        }
        for &t in &rt.unrouted {
            let tm = &r.terms[n][t];
            match tm.targets.first().or(tm.pads.first()) {
                Some(&p) => out.unrouted.push((ns.name.clone(), p)),
                None => out.unrouted_copper.push((ns.name.clone(), r.term_pos(n, t))),
            }
        }
    }
    // fan-out stubs and vias made here are new copper too
    for f in &r.inp.fixed.segments[r.gen_seg0..] {
        out.length += norm(sub(f.b, f.a));
        out.segments.push(SegOut { net: r.inp.nets[f.net as usize].name.clone(), layer: r.inp.layers[f.layer].clone(), width: f.width, a: f.a, b: f.b });
    }
    for v in &r.inp.fixed.vias[r.gen_via0..] {
        out.vias.push(ViaOut { net: r.inp.nets[v.net as usize].name.clone(), x: v.x, y: v.y, dia: v.dia, drill: v.drill });
    }
    out.fanout_failed = r.fanout_failed.iter().map(|&(n, p)| (r.inp.nets[n].name.clone(), p)).collect();
    out.broadside = r.broad_runs(&routes, None).into_iter().filter(|x| x.2 >= 1.0).map(|(a, b, run, _)| {
        let nm = |n: i64| r.inp.nets.get(n as usize).map_or("-".to_string(), |x| x.name.clone());
        (nm(a), nm(b), (run * 1000.0).round() / 1000.0)
    }).collect();
    out.broadside.sort_by(|a, b| b.2.partial_cmp(&a.2).unwrap().then_with(|| (&a.0, &a.1).cmp(&(&b.0, &b.1))));
    for b in &r.bundles {
        let (crossings, same_layer) = r.bundle_crossings(b, &routes);
        out.bundles.push(BundleOut { nets: b.iter().map(|&n| r.inp.nets[n].name.clone()).collect(), crossings, same_layer });
    }
    out.lengths = lengths;
    out.swaps = swaps.iter().map(|&(n, a, b)| (r.inp.nets[n].name.clone(), a, b)).collect();
    if r.inp.diagnostics {
        out.blocked_by = r.blockers(&routes);
        out.congestion = Some(r.congestion());
    }
    out.millis = t0.elapsed().as_millis();
    println!("{}", serde_json::to_string(&out).unwrap());
}
