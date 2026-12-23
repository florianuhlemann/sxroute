//! Plane geometry: points, segments, pads, polygons with holes.

use crate::board::*;
use crate::input::*;

pub(crate) const DIRS: [(i32, i32); 8] = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)];
pub(crate) const NONE: usize = 8;
pub(crate) const SQ2: f64 = std::f64::consts::SQRT_2;

pub(crate) fn turn(a: usize, b: usize) -> usize {
    let d = (a + 8 - b) % 8;
    d.min(8 - d)
}

pub(crate) fn dist_pt_seg(px: f64, py: f64, ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    let (dx, dy) = (bx - ax, by - ay);
    let l2 = dx * dx + dy * dy;
    let t = if l2 < 1e-12 { 0.0 } else { (((px - ax) * dx + (py - ay) * dy) / l2).clamp(0.0, 1.0) };
    ((px - ax - t * dx).powi(2) + (py - ay - t * dy).powi(2)).sqrt()
}

pub(crate) fn seg_seg(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> f64 {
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

pub(crate) fn seg_rect_dist(a: [f64; 2], b: [f64; 2], r: [f64; 4]) -> f64 {
    let inside = |p: [f64; 2]| p[0] >= r[0] && p[0] <= r[2] && p[1] >= r[1] && p[1] <= r[3];
    if inside(a) || inside(b) {
        return 0.0;
    }
    let c = [[r[0], r[1]], [r[2], r[1]], [r[2], r[3]], [r[0], r[3]]];
    (0..4).map(|i| seg_seg(a, b, c[i], c[(i + 1) % 4])).fold(f64::MAX, f64::min)
}

pub(crate) fn sub(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] - b[0], a[1] - b[1]]
}
pub(crate) fn add(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] + b[0], a[1] + b[1]]
}
pub(crate) fn mul(a: [f64; 2], k: f64) -> [f64; 2] {
    [a[0] * k, a[1] * k]
}
pub(crate) fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
pub(crate) fn norm(a: [f64; 2]) -> f64 {
    dot(a, a).sqrt()
}
pub(crate) fn unit(a: [f64; 2]) -> [f64; 2] {
    let l = norm(a).max(1e-12);
    [a[0] / l, a[1] / l]
}
pub(crate) fn same(a: [f64; 2], b: [f64; 2]) -> bool {
    (a[0] - b[0]).abs() < 1e-6 && (a[1] - b[1]).abs() < 1e-6
}
/// p + t*d meets q + s*e
pub(crate) fn intersect(p: [f64; 2], d: [f64; 2], q: [f64; 2], e: [f64; 2]) -> Option<[f64; 2]> {
    let cr = d[0] * e[1] - d[1] * e[0];
    if cr.abs() < 1e-9 {
        return None;
    }
    let w = sub(q, p);
    let t = (w[0] * e[1] - w[1] * e[0]) / cr;
    Some(add(p, mul(d, t)))
}
pub(crate) fn octi_f(a: [f64; 2], b: [f64; 2]) -> bool {
    let (dx, dy) = ((b[0] - a[0]).abs(), (b[1] - a[1]).abs());
    dx < 1e-6 || dy < 1e-6 || (dx - dy).abs() < 1e-6
}
/// length of the shortest octilinear way
pub(crate) fn octile(a: [f64; 2], b: [f64; 2]) -> f64 {
    let (x, y) = ((a[0] - b[0]).abs(), (a[1] - b[1]).abs());
    x.max(y) + (SQ2 - 1.0) * x.min(y)
}
pub(crate) fn seg_len(s: &Seg) -> f64 {
    norm(sub(s.b, s.a))
}

impl PadSpec {
    /// a point in the pad's own axes
    pub(crate) fn own(&self, q: [f64; 4], p: [f64; 2]) -> [f64; 2] {
        let d = [p[0] - self.x, p[1] - self.y];
        [d[0] * q[2] + d[1] * q[3], d[1] * q[2] - d[0] * q[3]]
    }
    pub(crate) fn seg_dist(&self, a: [f64; 2], b: [f64; 2]) -> f64 {
        if let Some(q) = self.axis {
            return seg_rect_dist(self.own(q, a), self.own(q, b), [-q[0], -q[1], q[0], q[1]]);
        }
        if self.shape == "circle" {
            dist_pt_seg(self.x, self.y, a[0], a[1], b[0], b[1]) - self.hw
        } else {
            seg_rect_dist(a, b, [self.x - self.hw, self.y - self.hh, self.x + self.hw, self.y + self.hh])
        }
    }
    pub(crate) fn dist(&self, px: f64, py: f64) -> f64 {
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
    pub(crate) fn on(&self, l: usize) -> bool {
        self.layers.is_empty() || self.layers.contains(&l)
    }
}

/// a polygon with holes (even-odd), its edges bucketed by rows for point-in-polygon and distance queries
pub(crate) struct Poly {
    pub(crate) edges: Vec<([f64; 2], [f64; 2])>,
    pub(crate) rows: Vec<Vec<u32>>,
    pub(crate) rh: f64,
    pub(crate) bb: [f64; 4],
    pub(crate) layers: u64,
    /// zone: its net; rule area: -2
    pub(crate) net: i64,
    pub(crate) zone: bool,
    pub(crate) tracks: bool,
    pub(crate) vias: bool,
}

impl Poly {
    pub(crate) fn new(rings: &[Vec<[f64; 2]>], layers: u64, net: i64, zone: bool, tracks: bool, vias: bool) -> Poly {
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
    pub(crate) fn on(&self, l: usize) -> bool {
        self.layers & (1u64 << l) != 0
    }
    pub(crate) fn row(&self, y: f64) -> Option<usize> {
        if y < self.bb[1] || y > self.bb[3] {
            return None;
        }
        Some((((y - self.bb[1]) / self.rh).floor() as usize).min(self.rows.len() - 1))
    }
    /// x of the crossings of the horizontal line y with the edges (half-open rule, each edge once)
    pub(crate) fn crossings(&self, y: f64, out: &mut Vec<f64>) {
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
    pub(crate) fn inside(&self, p: [f64; 2]) -> bool {
        if p[0] < self.bb[0] || p[0] > self.bb[2] {
            return false;
        }
        let mut xs = Vec::new();
        self.crossings(p[1], &mut xs);
        xs.iter().filter(|&&x| x > p[0]).count() % 2 == 1
    }
    /// edges whose bounding box comes within r of the box bb
    pub(crate) fn edges_near(&self, bb: [f64; 4], r: f64) -> Vec<u32> {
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
    pub(crate) fn seg_closer(&self, a: [f64; 2], b: [f64; 2], need: f64) -> bool {
        if self.inside(a) || self.inside(b) {
            return true;
        }
        let bb = [a[0].min(b[0]), a[1].min(b[1]), a[0].max(b[0]), a[1].max(b[1])];
        self.edges_near(bb, need.max(0.0)).iter().any(|&i| {
            let (p, q) = self.edges[i as usize];
            seg_seg(a, b, p, q) < need
        })
    }
    pub(crate) fn pt_closer(&self, p: [f64; 2], need: f64) -> bool {
        self.seg_closer(p, p, need)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distances() {
        assert_eq!(dist_pt_seg(5.0, 3.0, 0.0, 0.0, 10.0, 0.0), 3.0);
        assert_eq!(dist_pt_seg(13.0, 4.0, 0.0, 0.0, 10.0, 0.0), 5.0); // beyond the end
        assert_eq!(seg_seg([0.0, 0.0], [4.0, 4.0], [0.0, 4.0], [4.0, 0.0]), 0.0); // crossing
        assert_eq!(seg_seg([0.0, 0.0], [4.0, 0.0], [0.0, 2.0], [4.0, 2.0]), 2.0);
        assert!((octile([0.0, 0.0], [3.0, 1.0]) - (2.0 + SQ2)).abs() < 1e-12);
    }

    #[test]
    fn lines_meet() {
        assert_eq!(intersect([0.0, 0.0], [1.0, 0.0], [3.0, 5.0], [0.0, 1.0]), Some([3.0, 0.0]));
        assert_eq!(intersect([0.0, 0.0], [1.0, 0.0], [3.0, 5.0], [2.0, 0.0]), None);
        // parallel
    }

    #[test]
    fn polygon_with_hole() {
        let sq = |a: f64, b: f64| vec![[a, a], [b, a], [b, b], [a, b]];
        let p = Poly::new(&[sq(0.0, 10.0), sq(4.0, 6.0)], 1, -1, false, true, true);
        assert!(p.inside([2.0, 2.0]) && !p.inside([5.0, 5.0]) && !p.inside([11.0, 5.0]));
        assert!(p.pt_closer([11.0, 5.0], 1.5) && !p.pt_closer([11.0, 5.0], 0.5));
        assert!(p.seg_closer([-1.0, 5.0], [11.0, 5.0], 0.1)); // straight through
    }
}
