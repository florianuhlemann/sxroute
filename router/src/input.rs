//! JSON input and output of the router, and the check of the input.

use serde::{Deserialize, Serialize};

#[derive(Deserialize)]
pub(crate) struct Input {
    pub(crate) grid: f64,
    pub(crate) outline: [f64; 4],
    #[serde(default = "d_edge")]
    pub(crate) edge_clearance: f64,
    pub(crate) layers: Vec<String>,
    #[serde(default)]
    pub(crate) via: Option<ViaSpec>,
    #[serde(default = "d_b45")]
    pub(crate) bend45: f64,
    #[serde(default = "d_b90")]
    pub(crate) bend90: f64,
    pub(crate) nets: Vec<NetSpec>,
    pub(crate) pads: Vec<PadSpec>,
    #[serde(default)]
    pub(crate) keepouts: Vec<Keepout>,
    #[serde(default = "d_iter")]
    pub(crate) iterations: usize,
    #[serde(default)]
    pub(crate) seed: u64,
    #[serde(default = "d_limit")]
    pub(crate) expand_limit: usize,
    #[serde(default = "d_near")]
    pub(crate) near_cost: f64,
    #[serde(default)]
    pub(crate) verbose: bool,
    /// feature flags (PathFinder, rip-up, shove, ...): each step can be switched off
    #[serde(default = "d_true")]
    pub(crate) pathfinder: bool,
    #[serde(default = "d_true")]
    pub(crate) ripup: bool,
    #[serde(default = "d_true")]
    pub(crate) pulltight: bool,
    /// push-and-shove: a blocking segment is moved sideways instead of ripping its net up
    #[serde(default = "d_true")]
    pub(crate) shove: bool,
    /// differential pairs: routed coupled (the second member follows the first at the pair gap), then matched
    #[serde(default)]
    pub(crate) pairs: Vec<PairSpec>,
    /// cost factor per layer (>= 1), e.g. a dearer bottom layer that is the ground plane
    #[serde(default)]
    pub(crate) layer_cost: Vec<f64>,
    /// coupling: a pair member's step inside the band at the gap from its partner costs 1 / (1 + pair_weight)
    #[serde(default = "d_pairw")]
    pub(crate) pair_weight: f64,
    /// drill edge to drill edge between vias of different nets (DRU hole-to-hole)
    #[serde(default)]
    pub(crate) hole_clearance: f64,
    /// drill edge to copper of another net (board setup "min hole clearance")
    #[serde(default)]
    pub(crate) hole_copper: f64,
    /// routing order (net indices) for round 1, e.g. from a guided order search; missing nets follow in the default order
    #[serde(default)]
    pub(crate) order: Vec<usize>,
    /// copper that already exists and stays (locked tracks and vias): an obstacle for other nets, part of its own
    /// net's tree; never ripped up, shoved or written out again
    #[serde(default)]
    pub(crate) fixed: FixedIn,
    /// filled copper zones on routed layers (one entry per filled polygon)
    #[serde(default)]
    pub(crate) zones: Vec<ZoneSpec>,
    /// memory limit in GB: the router stops before routing when its estimate is above it, and keeps its cache of
    /// obstacle rasters below it (0: no limit)
    #[serde(default = "d_mem")]
    pub(crate) mem_limit: f64,
    /// widen the search window when the search fails (false only for tests)
    #[serde(default = "d_true")]
    pub(crate) window_widen: bool,
    /// progress lines on stderr (round, nets left, conflicts, elapsed time), also without `verbose`
    #[serde(default = "d_true")]
    pub(crate) progress: bool,
    /// a search that takes more states than this is stopped and repeated inside a corridor: a coarse search on 8 x 8
    /// cell tiles finds the way, the fine search stays within 4 (then 12) tiles of it. 0: never
    #[serde(default = "d_corr")]
    pub(crate) corridor_after: usize,
    /// preferred direction per routed layer: "any" (default), "h" or "v". A step against it costs `dir_cost`
    /// per mm extra, a 45-degree step half of that
    #[serde(default)]
    pub(crate) layer_dir: Vec<String>,
    #[serde(default = "d_dirc")]
    pub(crate) dir_cost: f64,
    /// fan-out vias for pour and plane nets: every SMD pad of these nets gets a via on a short stub before signal
    /// routing; the stub and via then count as fixed copper (and are written out as new copper)
    #[serde(default)]
    pub(crate) fanout: Option<FanoutSpec>,
    /// worker threads (0: one per core, fewer when their memory would not fit mem_limit). The result does not depend
    /// on it
    #[serde(default)]
    pub(crate) threads: usize,
    /// at most this many nets are routed at the same time, without seeing each other's new copper (1: strictly one
    /// after the other). Changes the result, not only the speed
    #[serde(default = "d_batch")]
    pub(crate) batch: usize,
    /// broadside coupling: tracks on facing signal layers must not run on top of each other for long
    #[serde(default)]
    pub(crate) broadside: Option<BroadSpec>,
    /// buses routed as a unit: each member next to the one before it, in the order of the source part's pins
    #[serde(default)]
    pub(crate) bundles: Vec<BundleSpec>,
    /// cost (mm) of crossing another member of the same bundle, on any layer
    #[serde(default = "d_bcross")]
    pub(crate) bundle_cross: f64,
    /// lengths outside pairs: a maximum, or a match to a reference net
    #[serde(default)]
    pub(crate) lengths: Vec<LengthSpec>,
    /// also write who holds the way of each open net, and the congestion per layer and square
    #[serde(default)]
    pub(crate) diagnostics: bool,
    /// pins whose nets may trade places
    #[serde(default)]
    pub(crate) swap_groups: Vec<SwapSpec>,
    /// last pass: every net is taken out alone and routed again with everything else fixed, kept only when cheaper.
    /// The negotiation re-routes only nets in a conflict, so a net that once made way for another keeps its detour
    #[serde(default = "d_true")]
    pub(crate) refine: bool,
    /// second step of that pass: a net whose direct way is taken goes first, the (at most RIPUP_K) nets in its way
    /// after it; kept only when all of them together are cheaper. Off by default: 3 x the time for 0.1 % less length on an 86 x 60 mm board
    #[serde(default)]
    pub(crate) refine_rip: bool,
    /// a finished routing to start from (net indices as in `fixed`): no negotiation, only the last pass
    #[serde(default)]
    pub(crate) start: Option<FixedIn>,
    /// pads that must stay joined by track without a via (supply pin to its capacitor, high-current links)
    #[serde(default)]
    pub(crate) direct: Vec<DirectSpec>,
    /// fields the router does not know (a typo, or an input for another version)
    #[serde(flatten)]
    pub(crate) unknown: std::collections::BTreeMap<String, serde::de::IgnoredAny>,
}

impl Input {
    /// Everything the router takes for granted later on: indices in range, sizes that make sense
    pub(crate) fn check(&self) -> Result<(), String> {
        let (nn, np, nl) = (self.nets.len(), self.pads.len(), self.layers.len());
        let [x0, y0, x1, y1] = self.outline;
        if !(1..=31).contains(&nl) {
            return Err(format!("{nl} layers, possible are 1 to 31"));
        }
        if self.grid.is_nan() || self.grid <= 0.0 {
            return Err(format!("grid {} must be above 0", self.grid));
        }
        if x1 <= x0 || y1 <= y0 {
            return Err("outline must be [x0, y0, x1, y1] with x1 > x0 and y1 > y0".into());
        }
        let cells = ((x1 - x0) / self.grid + 2.0) * ((y1 - y0) / self.grid + 2.0) * nl as f64;
        if cells >= u32::MAX as f64 {
            return Err(format!("{cells:.1e} grid cells are too many, use a coarser grid"));
        }
        let net = |i: i64, what: &str| if i < nn as i64 { Ok(()) } else { Err(format!("{what}: no net {i}")) };
        let own = |i: usize, what: &str| if i < nn { Ok(()) } else { Err(format!("{what}: no net {i}")) };
        let pad = |i: usize, what: &str| if i < np { Ok(()) } else { Err(format!("{what}: no pad {i}")) };
        let lay = |i: usize, what: &str| if i < nl { Ok(()) } else { Err(format!("{what}: no layer {i}")) };
        for n in &self.nets {
            if n.width.is_nan() || n.width <= 0.0 || n.clearance < 0.0 {
                return Err(format!("net {}: width must be above 0 and clearance not negative", n.name));
            }
        }
        for (i, p) in self.pads.iter().enumerate() {
            net(p.net, &format!("pad {i}"))?;
            p.layers.iter().try_for_each(|&l| lay(l, &format!("pad {i}")))?;
            if !matches!(p.shape.as_str(), "" | "rect" | "circle") {
                return Err(format!("pad {i}: shape {:?}, possible are rect and circle", p.shape));
            }
        }
        for (c, what) in [(Some(&self.fixed), "fixed"), (self.start.as_ref(), "start")] {
            let Some(c) = c else { continue };
            for s in &c.segments {
                net(s.net, what)?;
                lay(s.layer, what)?;
            }
            for v in &c.vias {
                net(v.net, what)?;
                v.layers.iter().try_for_each(|&l| lay(l, what))?;
            }
        }
        if self.start.as_ref().is_some_and(|c| c.segments.iter().map(|s| s.net).chain(c.vias.iter().map(|v| v.net)).any(|n| n < 0)) {
            return Err("start: copper without a net".into());
        }
        for z in &self.zones {
            net(z.net, "zones")?;
            lay(z.layer, "zones")?;
            if !matches!(z.policy.as_str(), "keep" | "yield") {
                return Err(format!("zones: policy {:?}, possible are keep and yield", z.policy));
            }
        }
        self.keepouts.iter().filter_map(|k| k.layer).try_for_each(|l| lay(l, "keepouts"))?;
        for p in &self.pairs {
            own(p.p, "pairs")?;
            own(p.n, "pairs")?;
            p.ends_p.iter().chain(&p.ends_n).try_for_each(|&i| pad(i, "pairs"))?;
        }
        for l in &self.lengths {
            own(l.net, "lengths")?;
            own(l.reference.unwrap_or(l.net), "lengths")?;
            l.ends.iter().chain(l.ref_ends.iter().flatten()).try_for_each(|&i| pad(i, "lengths"))?;
        }
        for g in &self.swap_groups {
            g.pads.iter().chain(g.linked.iter().flatten()).try_for_each(|&i| pad(i, "swap_groups"))?;
        }
        for d in &self.direct {
            pad(d.a, "direct")?;
            pad(d.b, "direct")?;
            if self.pads[d.a].net < 0 || self.pads[d.a].net != self.pads[d.b].net {
                return Err(format!("direct: pads {} and {} are not on one net", d.a, d.b));
            }
        }
        self.bundles.iter().flat_map(|b| &b.nets).try_for_each(|&n| own(n, "bundles"))?;
        self.fanout.iter().flat_map(|f| &f.nets).try_for_each(|&n| own(n, "fanout"))?;
        self.broadside.iter().flat_map(|b| b.layers.iter().flatten()).try_for_each(|&l| lay(l, "broadside"))?;
        match self.layer_dir.iter().find(|d| !matches!(d.as_str(), "any" | "h" | "v")) {
            Some(d) => Err(format!("layer_dir {d:?}, possible are any, h and v")),
            None => Ok(()),
        }
    }
}

#[derive(Deserialize, Clone)]
pub(crate) struct DirectSpec {
    pub(crate) a: usize,
    pub(crate) b: usize,
    pub(crate) max: f64,
}

#[derive(Deserialize, Clone)]
pub(crate) struct LengthSpec {
    pub(crate) net: usize,
    /// measured between these two pads (indices)
    pub(crate) ends: [usize; 2],
    #[serde(default)]
    pub(crate) max_length: Option<f64>,
    /// match: at least the length of net `reference` (between `ref_ends`) minus `tol`, at most plus `tol`; a net that
    /// is too short gets 45-degree bumps
    #[serde(default)]
    pub(crate) reference: Option<usize>,
    #[serde(default)]
    pub(crate) ref_ends: Option<[usize; 2]>,
    #[serde(default)]
    pub(crate) tol: f64,
}

#[derive(Deserialize, Clone)]
pub(crate) struct SwapSpec {
    /// pad indices whose nets may be exchanged; a pad without a net is a free place
    pub(crate) pads: Vec<usize>,
    /// further pad lists of the same length that are exchanged in the same way (the other side of a switch)
    #[serde(default)]
    pub(crate) linked: Vec<Vec<usize>>,
}
pub(crate) fn d_bcross() -> f64 {
    3.0
}

#[derive(Deserialize, Clone)]
pub(crate) struct BroadSpec {
    /// facing layer pairs (indices)
    pub(crate) layers: Vec<[usize; 2]>,
    /// longest run (mm) of two nets on top of each other; a longer one is a conflict, and a net that cannot avoid it
    /// is left open
    #[serde(default = "d_maxrun")]
    pub(crate) max_run: f64,
    /// extra cost per mm on top of a foreign track running the same way
    #[serde(default = "d_bcost")]
    pub(crate) cost: f64,
}
pub(crate) fn d_maxrun() -> f64 {
    10.0
}
pub(crate) fn d_bcost() -> f64 {
    2.0
}

#[derive(Deserialize, Clone)]
pub(crate) struct BundleSpec {
    pub(crate) nets: Vec<usize>,
    /// "auto": by the members' pads along the edge of the part most of them start from; "fixed": as listed
    #[serde(default = "d_auto")]
    pub(crate) order: String,
    /// copper to copper distance between neighbours (mm)
    pub(crate) gap: f64,
}
pub(crate) fn d_auto() -> String {
    "auto".into()
}
pub(crate) fn d_corr() -> usize {
    2_000_000
}
pub(crate) fn d_dirc() -> f64 {
    1.0
}
pub(crate) fn d_mem() -> f64 {
    8.0
}
pub(crate) fn d_batch() -> usize {
    4
}

#[derive(Deserialize, Clone)]
pub(crate) struct FanoutSpec {
    pub(crate) nets: Vec<usize>,
    /// longest stub, pad centre to via centre (mm)
    #[serde(default = "d_fanmax")]
    pub(crate) max: f64,
    /// via sizes to try, [diameter, drill], first the net's own via, then these (e.g. one smaller size)
    #[serde(default)]
    pub(crate) vias: Vec<[f64; 2]>,
}
pub(crate) fn d_fanmax() -> f64 {
    1.5
}

#[derive(Deserialize, Default, Clone)]
pub(crate) struct FixedIn {
    #[serde(default)]
    pub(crate) segments: Vec<FixedSeg>,
    #[serde(default)]
    pub(crate) vias: Vec<FixedVia>,
}

#[derive(Deserialize, Clone)]
pub(crate) struct FixedSeg {
    pub(crate) net: i64,
    pub(crate) layer: usize,
    pub(crate) width: f64,
    pub(crate) a: [f64; 2],
    pub(crate) b: [f64; 2],
}

#[derive(Deserialize, Clone)]
pub(crate) struct FixedVia {
    pub(crate) net: i64,
    pub(crate) x: f64,
    pub(crate) y: f64,
    pub(crate) dia: f64,
    pub(crate) drill: f64,
    /// layer indices the via spans; empty = all (through via)
    #[serde(default)]
    pub(crate) layers: Vec<usize>,
}

#[derive(Deserialize, Clone)]
pub(crate) struct ZoneSpec {
    pub(crate) net: i64,
    pub(crate) layer: usize,
    pub(crate) outline: Vec<[f64; 2]>,
    #[serde(default)]
    pub(crate) holes: Vec<Vec<[f64; 2]>>,
    /// "keep" (default): the pour stays whole, foreign copper keeps its clearance from it, pads of its net inside it
    /// count as connected; "yield": ignored by the router (cut and refilled afterwards)
    #[serde(default = "d_keep")]
    pub(crate) policy: String,
}
pub(crate) fn d_keep() -> String {
    "keep".into()
}
pub(crate) fn d_pairw() -> f64 {
    1.5
}
pub(crate) fn d_skew() -> f64 {
    0.15
}

#[derive(Deserialize, Clone)]
pub(crate) struct PairSpec {
    pub(crate) p: usize,
    pub(crate) n: usize,
    /// edge-to-edge gap of the coupled run
    pub(crate) gap: f64,
    /// largest allowed length difference
    #[serde(default = "d_skew")]
    pub(crate) max_skew: f64,
    /// the two pads between which each member's length is measured and matched
    pub(crate) ends_p: [usize; 2],
    pub(crate) ends_n: [usize; 2],
}
pub(crate) fn d_near() -> f64 {
    2.0
}
pub(crate) fn d_edge() -> f64 {
    0.3
}
pub(crate) fn d_b45() -> f64 {
    0.15
}
pub(crate) fn d_b90() -> f64 {
    0.6
}
pub(crate) fn d_iter() -> usize {
    40
}
pub(crate) fn d_limit() -> usize {
    3_000_000
}

#[derive(Deserialize, Clone)]
pub(crate) struct ViaSpec {
    pub(crate) dia: f64,
    pub(crate) drill: f64,
    pub(crate) cost: f64,
}

#[derive(Deserialize, Clone)]
pub(crate) struct NetSpec {
    pub(crate) name: String,
    pub(crate) width: f64,
    pub(crate) clearance: f64,
    /// preferred clearance; copper closer than this but not closer than `clearance`
    /// is allowed at a cost per mm (`near_cost`)
    #[serde(default)]
    pub(crate) pref_clearance: Option<f64>,
    #[serde(default)]
    pub(crate) priority: f64,
    #[serde(default = "d_true")]
    pub(crate) route: bool,
    /// via of this net's class (default: the global via)
    #[serde(default)]
    pub(crate) via_dia: Option<f64>,
    #[serde(default)]
    pub(crate) via_drill: Option<f64>,
    /// may be shoved sideways (false: differential pairs, already matched nets)
    #[serde(default = "d_true")]
    pub(crate) shovable: bool,
    /// critical net (power, clock): when it blocks, it is shoved rather than ripped up
    #[serde(default)]
    pub(crate) critical: bool,
}
pub(crate) fn d_true() -> bool {
    true
}

#[derive(Deserialize, Clone)]
pub(crate) struct PadSpec {
    pub(crate) net: i64,
    pub(crate) x: f64,
    pub(crate) y: f64,
    pub(crate) hw: f64,
    pub(crate) hh: f64,
    #[serde(default)]
    pub(crate) shape: String,
    /// layer indices; empty = all layers (through-hole)
    #[serde(default)]
    pub(crate) layers: Vec<usize>,
    /// diameter of a round hole at (x, y), 0: none. Vias keep `hole_clearance` from it, also in the pad's own net;
    /// copper of other nets keeps `hole_copper` (matters where the hole has little or no copper around it)
    #[serde(default)]
    pub(crate) drill: f64,
    /// width of the connection to this pad when it is a signal tap of a power net (default: the net's width).
    /// Pads at the net width (the power pads) are connected first and only to each other.
    #[serde(default)]
    pub(crate) width: Option<f64>,
    /// false: fixed copper (a pre-routed block's track or via, or a pad already joined by it): an obstacle for
    /// other nets, never a target of its own net
    #[serde(default = "d_true")]
    pub(crate) target: bool,
    /// pads and fixed-copper pieces already joined by locked copper share an id: the router treats the group
    /// as one terminal and may start from or end on any of its pieces (otherwise it would
    /// run a second track along the locked one)
    #[serde(default)]
    pub(crate) join: Option<i64>,
    /// part reference (bundle order)
    #[serde(default, rename = "ref")]
    pub(crate) part: String,
    /// a rectangle at another angle than 0 / 90 degrees: [half length, half width, ux, uy], u = unit vector of its
    /// long axis. hw / hh stay its bounding box
    #[serde(default)]
    pub(crate) axis: Option<[f64; 4]>,
}

#[derive(Deserialize, Clone)]
pub(crate) struct Keepout {
    #[serde(default)]
    pub(crate) layer: Option<usize>,
    /// what the area forbids (KiCad rule area: "do not allow tracks" / "do not allow vias")
    #[serde(default = "d_true")]
    pub(crate) tracks: bool,
    #[serde(default = "d_true")]
    pub(crate) vias: bool,
    /// bounding box (used when no polygon is given)
    #[serde(default)]
    pub(crate) x0: f64,
    #[serde(default)]
    pub(crate) y0: f64,
    #[serde(default)]
    pub(crate) x1: f64,
    #[serde(default)]
    pub(crate) y1: f64,
    /// the area's outline as a polygon, with holes; rasterised by point-in-polygon
    #[serde(default)]
    pub(crate) poly: Vec<[f64; 2]>,
    #[serde(default)]
    pub(crate) holes: Vec<Vec<[f64; 2]>>,
}

#[derive(Serialize)]
pub(crate) struct SegOut {
    pub(crate) net: String,
    pub(crate) layer: String,
    pub(crate) width: f64,
    pub(crate) a: [f64; 2],
    pub(crate) b: [f64; 2],
}

#[derive(Serialize)]
pub(crate) struct ViaOut {
    pub(crate) net: String,
    pub(crate) x: f64,
    pub(crate) y: f64,
    pub(crate) dia: f64,
    pub(crate) drill: f64,
}

#[derive(Serialize)]
pub(crate) struct Output {
    pub(crate) segments: Vec<SegOut>,
    pub(crate) vias: Vec<ViaOut>,
    /// (net name, pad index) of pads that could not be connected
    pub(crate) unrouted: Vec<(String, usize)>,
    /// (net name, point) of fixed-copper groups without a pad that could not be joined to the rest of their net
    pub(crate) unrouted_copper: Vec<(String, [f64; 2])>,
    pub(crate) conflicts: usize,
    pub(crate) length: f64,
    pub(crate) iterations: usize,
    pub(crate) millis: u128,
    pub(crate) pairs: Vec<PairOut>,
    pub(crate) stats: Stats,
    /// per net: rounds in a conflict or with pads left (negotiation trouble), +10 if still open at the end
    pub(crate) trouble: Vec<(String, usize)>,
    /// per layer with a preferred direction: (layer, direction, share of its track length running that way)
    pub(crate) layer_dir_share: Vec<(String, String, f64)>,
    /// (net, pad index) of pour/plane pads that got no fan-out via
    pub(crate) fanout_failed: Vec<(String, usize)>,
    /// longest run of two nets on top of each other on facing layers (net, net, mm), longest first
    pub(crate) broadside: Vec<(String, String, f64)>,
    pub(crate) bundles: Vec<BundleOut>,
    pub(crate) lengths: Vec<LengthOut>,
    /// per open net: the nets whose copper lies on its best way (empty: fixed things alone close it in)
    pub(crate) blocked_by: Vec<(String, Vec<String>)>,
    pub(crate) congestion: Option<Congestion>,
    /// net, pad it was on, pad it is on now (swap_groups)
    pub(crate) swaps: Vec<(String, usize, usize)>,
}

#[derive(Serialize)]
pub(crate) struct LengthOut {
    pub(crate) net: String,
    pub(crate) length: f64,
    pub(crate) max_length: Option<f64>,
    pub(crate) reference: Option<String>,
    pub(crate) ref_length: Option<f64>,
    pub(crate) tol: f64,
    pub(crate) bumps: usize,
    pub(crate) ok: bool,
}

/// how contested each square of the board was during the negotiation
#[derive(Serialize)]
pub(crate) struct Congestion {
    /// side of a square, mm; first square at (x0, y0)
    pub(crate) size: f64,
    pub(crate) x0: f64,
    pub(crate) y0: f64,
    pub(crate) nx: usize,
    pub(crate) ny: usize,
    /// per routed layer, row by row
    pub(crate) layers: Vec<Vec<f32>>,
}

#[derive(Serialize)]
pub(crate) struct BundleOut {
    /// members in routing order
    pub(crate) nets: Vec<String>,
    /// places where two members cross, seen from above, and on the same layer
    pub(crate) crossings: usize,
    pub(crate) same_layer: usize,
}

#[derive(Serialize)]
pub(crate) struct PairOut {
    pub(crate) p: String,
    pub(crate) n: String,
    pub(crate) len_p: f64,
    pub(crate) len_n: f64,
    /// null while a member is open
    pub(crate) skew: Option<f64>,
    pub(crate) bumps: usize,
}

#[derive(Serialize, Default, Clone)]
pub(crate) struct Stats {
    pub(crate) ripups_kept: usize,
    pub(crate) ripups_undone: usize,
    /// pads found cut off at the end and reported as open (should stay 0)
    pub(crate) split_found: usize,
    pub(crate) shoves: usize,
    pub(crate) pulltight_gain: f64,
    pub(crate) stubs_removed: usize,
    /// last pass: nets given a more direct way, and the cost (mm equivalent) saved
    pub(crate) refined: usize,
    pub(crate) refine_gain: f64,
    /// A* searches, and how many had to widen their window
    pub(crate) searches: usize,
    pub(crate) widened: usize,
    /// obstacle rasters built (one per clearance / width key; rebuilt after eviction)
    pub(crate) rasters_built: usize,
    /// memory estimate at start, GB
    pub(crate) mem_estimate_gb: f64,
    pub(crate) threads: usize,
    /// terminals closed in by fixed things (no order of the nets can connect them)
    pub(crate) closed_in: usize,
    /// open pads that no seed or order can connect (closed in by fixed things)
    pub(crate) hopeless: usize,
    pub(crate) fanout_vias: usize,
    /// A* states expanded in all searches; searches stopped at expand_limit
    pub(crate) expanded: u64,
    pub(crate) limit_hits: usize,
    /// searches repeated inside a corridor
    pub(crate) corridors: usize,
    /// seconds in: negotiation, strict re-route + repair, finishing (stubs, pull-tight, matching)
    pub(crate) t_negotiate: f64,
    pub(crate) t_repair: f64,
    pub(crate) t_finish: f64,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(change: &str) -> Input {
        let s = format!(
            r#"{{"grid": 0.1, "outline": [0, 0, 10, 10], "layers": ["F.Cu"], "nets": [{{"name": "A", "width": 0.2, "clearance": 0.2}}], "pads": []{change}}}"#
        );
        serde_json::from_str(&s).unwrap()
    }

    #[test]
    fn good_input_passes_and_unknown_fields_are_kept_by_name() {
        let i = parse(r#", "itterations": 3"#);
        assert_eq!(i.check(), Ok(()));
        assert_eq!(i.unknown.keys().collect::<Vec<_>>(), ["itterations"]);
    }

    #[test]
    fn too_many_cells_for_the_state_numbers() {
        let mut i = parse("");
        i.grid = 0.0001;
        assert!(i.check().unwrap_err().contains("cells"));
    }
}
