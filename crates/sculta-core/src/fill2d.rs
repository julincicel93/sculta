//! Exact 2D nonzero-winding fill resolution for closed contours (font outlines, sketches).
//!
//! Input: any set of closed polylines, in any orientation, that may overlap, touch, nest or
//! self-intersect. Output: simple, non-crossing regions (CCW outer ring + CW hole rings) that
//! cover exactly the points with a nonzero winding number. The result feeds the ear-clipping
//! extruder (`curves::make_extrude_2d_with_holes`), which needs simple rings.
//!
//! All decisions are made on an integer lattice (`grid`) with exact `i128` predicates:
//! 1. clean each contour (snap, drop duplicate / collinear vertices and degenerate contours);
//! 2. find contours that touch or cross (themselves or each other) and group them;
//! 3. untouched contours are kept or dropped whole from the winding number just outside them;
//! 4. each touching group is split into a planar arrangement; every arrangement edge is kept
//!    iff exactly one of its two sides has a nonzero winding number (evaluated exactly with a
//!    symbolic half-open perturbation), and the kept edges are linked into rings;
//! 5. rings are classified by orientation and holes are assigned to their smallest outer.

use std::collections::BTreeMap;

/// One filled region: CCW outer boundary and CW holes, in input coordinates.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Region2d {
    pub outer: Vec<(f64, f64)>,
    pub holes: Vec<Vec<(f64, f64)>>,
}

type P = (i64, i64);

/// Largest lattice coordinate magnitude accepted (keeps every product inside `i128`).
const MAX_LATTICE: f64 = (1u64 << 50) as f64;

#[inline]
fn orient(a: P, b: P, c: P) -> i128 {
    i128::from(b.0 - a.0) * i128::from(c.1 - a.1) - i128::from(b.1 - a.1) * i128::from(c.0 - a.0)
}

fn area2(ring: &[P]) -> i128 {
    let n = ring.len();
    let mut a: i128 = 0;
    for i in 0..n {
        let p = ring[i];
        let q = ring[(i + 1) % n];
        a += i128::from(p.0) * i128::from(q.1) - i128::from(q.0) * i128::from(p.1);
    }
    a
}

/// Signed crossing contribution of edge `a -> b` (scaled by `s`) at the point `p` (already in
/// scaled coordinates), using the half-open rule. This is the exact winding number at
/// `p + (delta, eps)` with `0 < eps << delta << 1`, so points lying on edges are well defined.
#[inline]
fn wind_contrib(a: P, b: P, s: i64, p: P) -> i64 {
    let (a, b) = ((a.0 * s, a.1 * s), (b.0 * s, b.1 * s));
    if a.1 <= p.1 {
        if b.1 > p.1 && orient(a, b, p) > 0 {
            return 1;
        }
    } else if b.1 <= p.1 && orient(a, b, p) < 0 {
        return -1;
    }
    0
}

/// Winding number of a closed ring around `p` (both in the same, unscaled lattice).
fn winding_ring(ring: &[P], p: P) -> i64 {
    let n = ring.len();
    let mut w = 0;
    for i in 0..n {
        w += wind_contrib(ring[i], ring[(i + 1) % n], 1, p);
    }
    w
}

/// Winding number of a closed polygon around `p` (half-open crossing rule, f64 input).
pub fn winding_number_2d(poly: &[(f64, f64)], p: (f64, f64)) -> i32 {
    let n = poly.len();
    let mut w = 0;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let side = (b.0 - a.0) * (p.1 - a.1) - (b.1 - a.1) * (p.0 - a.0);
        if a.1 <= p.1 {
            if b.1 > p.1 && side > 0.0 {
                w += 1;
            }
        } else if b.1 <= p.1 && side < 0.0 {
            w -= 1;
        }
    }
    w
}

/// Remove consecutive duplicates (incl. the closing one) and collinear vertices (incl. spikes).
/// Rings whose points are all collinear collapse below 3 vertices and are dropped.
fn clean_ring(pts: &[P]) -> Vec<P> {
    let mut v: Vec<P> = Vec::with_capacity(pts.len());
    for &p in pts {
        if v.last() != Some(&p) {
            v.push(p);
        }
    }
    loop {
        while v.len() > 1 && v.first() == v.last() {
            v.pop();
        }
        let n = v.len();
        if n < 3 {
            return Vec::new();
        }
        let mut out: Vec<P> = Vec::with_capacity(n);
        for i in 0..n {
            let a = v[(i + n - 1) % n];
            let b = v[i];
            let c = v[(i + 1) % n];
            if orient(a, b, c) != 0 && out.last() != Some(&b) {
                out.push(b);
            }
        }
        if out.len() == n {
            // A zero *net* area is legitimate here (a figure-eight); only collinear junk goes.
            return out;
        }
        v = out;
    }
}

#[derive(Clone, Copy)]
struct Bbox {
    x0: i64,
    y0: i64,
    x1: i64,
    y1: i64,
}

impl Bbox {
    fn of(pts: &[P]) -> Self {
        let mut b = Bbox {
            x0: i64::MAX,
            y0: i64::MAX,
            x1: i64::MIN,
            y1: i64::MIN,
        };
        for &(x, y) in pts {
            b.x0 = b.x0.min(x);
            b.y0 = b.y0.min(y);
            b.x1 = b.x1.max(x);
            b.y1 = b.y1.max(y);
        }
        b
    }
    fn seg(a: P, b: P) -> Self {
        Bbox {
            x0: a.0.min(b.0),
            y0: a.1.min(b.1),
            x1: a.0.max(b.0),
            y1: a.1.max(b.1),
        }
    }
    fn overlaps(&self, o: &Bbox) -> bool {
        self.x0 <= o.x1 && o.x0 <= self.x1 && self.y0 <= o.y1 && o.y0 <= self.y1
    }
    /// Could `p` (scaled by `s`) be inside? Half-open in y, open to the right in x.
    fn may_wind(&self, s: i64, p: P) -> bool {
        p.1 >= self.y0 * s && p.1 < self.y1 * s && p.0 < self.x1 * s
    }
}

fn sgn(v: i128) -> i8 {
    v.signum() as i8
}

/// Contact points (snapped) between segments `ab` and `cd`, or `None` if they do not touch.
fn contact_points(a: P, b: P, c: P, d: P) -> Option<Vec<P>> {
    let o1 = orient(a, b, c);
    let o2 = orient(a, b, d);
    let o3 = orient(c, d, a);
    let o4 = orient(c, d, b);
    if o1 == 0 && o2 == 0 {
        // Collinear: compare along the dominant axis.
        let key = |p: P| if a.0 != b.0 { p.0 } else { p.1 };
        let (lo1, hi1) = (key(a).min(key(b)), key(a).max(key(b)));
        let (lo2, hi2) = (key(c).min(key(d)), key(c).max(key(d)));
        if lo1.max(lo2) > hi1.min(hi2) {
            return None;
        }
        let mut pts = Vec::new();
        for p in [c, d] {
            if (lo1..=hi1).contains(&key(p)) {
                pts.push(p);
            }
        }
        for p in [a, b] {
            if (lo2..=hi2).contains(&key(p)) {
                pts.push(p);
            }
        }
        return Some(pts);
    }
    if sgn(o1) * sgn(o2) > 0 || sgn(o3) * sgn(o4) > 0 {
        return None;
    }
    if o1 == 0 {
        return Some(vec![c]);
    }
    if o2 == 0 {
        return Some(vec![d]);
    }
    if o3 == 0 {
        return Some(vec![a]);
    }
    if o4 == 0 {
        return Some(vec![b]);
    }
    // Proper crossing: a + t (b - a), t = o3 / (o3 - o4), rounded exactly to the lattice.
    let den = o3 - o4;
    let round_div = |num: i128, den: i128| -> i64 {
        let (num, den) = if den < 0 { (-num, -den) } else { (num, den) };
        let q = num.div_euclid(den);
        let r = num.rem_euclid(den);
        (if 2 * r >= den { q + 1 } else { q }) as i64
    };
    let x = a.0 + round_div(o3 * i128::from(b.0 - a.0), den);
    let y = a.1 + round_div(o3 * i128::from(b.1 - a.1), den);
    Some(vec![(x, y)])
}

fn uf_find(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    i
}

/// Horizontal-band index of weighted directed edges for fast exact winding queries.
struct BandIndex {
    edges: Vec<(P, P, i64)>,
    y0: i64,
    band_h: i64,
    bands: Vec<Vec<u32>>,
}

impl BandIndex {
    fn new(edges: Vec<(P, P, i64)>) -> Self {
        let edges: Vec<(P, P, i64)> = edges
            .into_iter()
            .filter(|e| e.0 .1 != e.1 .1 && e.2 != 0)
            .collect();
        if edges.is_empty() {
            return BandIndex {
                edges,
                y0: 0,
                band_h: 1,
                bands: vec![Vec::new()],
            };
        }
        let y0 = edges.iter().map(|e| e.0 .1.min(e.1 .1)).min().unwrap_or(0);
        let y1 = edges.iter().map(|e| e.0 .1.max(e.1 .1)).max().unwrap_or(0);
        let nb = ((edges.len() as f64).sqrt() as usize).clamp(1, 4096);
        let band_h = ((y1 - y0) / nb as i64).max(1) + 1;
        let nb = ((y1 - y0) / band_h + 1) as usize;
        let mut bands = vec![Vec::new(); nb];
        for (i, e) in edges.iter().enumerate() {
            let lo = ((e.0 .1.min(e.1 .1) - y0) / band_h) as usize;
            let hi = ((e.0 .1.max(e.1 .1) - y0) / band_h) as usize;
            for band in bands.iter_mut().take(hi.min(nb - 1) + 1).skip(lo) {
                band.push(i as u32);
            }
        }
        BandIndex {
            edges,
            y0,
            band_h,
            bands,
        }
    }

    /// Winding at `p` given in coordinates scaled by `s` (1 or 2).
    fn winding(&self, s: i64, p: P) -> i64 {
        let y = p.1.div_euclid(s);
        if y < self.y0 {
            return 0;
        }
        let bi = ((y - self.y0) / self.band_h) as usize;
        let Some(band) = self.bands.get(bi) else {
            return 0;
        };
        band.iter()
            .map(|&i| {
                let (a, b, m) = self.edges[i as usize];
                m * wind_contrib(a, b, s, p)
            })
            .sum()
    }
}

/// Lattice distance within which a segment is routed through a hot pixel.
const SNAP_RADIUS: f64 = 2.0;

/// Uniform grid over the hot pixels of one cluster.
struct HotGrid<'a> {
    pts: &'a [P],
    cell: i64,
    cells: std::collections::HashMap<(i64, i64), Vec<u32>>,
}

impl<'a> HotGrid<'a> {
    fn new(pts: &'a [P]) -> Self {
        let bb = Bbox::of(pts);
        let span = (bb.x1 - bb.x0).max(bb.y1 - bb.y0).max(1) as f64;
        let cell = ((span / (pts.len().max(1) as f64).sqrt()) as i64).max(16);
        let mut cells: std::collections::HashMap<(i64, i64), Vec<u32>> =
            std::collections::HashMap::new();
        for (i, p) in pts.iter().enumerate() {
            cells
                .entry((p.0.div_euclid(cell), p.1.div_euclid(cell)))
                .or_default()
                .push(i as u32);
        }
        HotGrid { pts, cell, cells }
    }

    /// Append every hot pixel within `SNAP_RADIUS` of the open segment `a-b`.
    fn near_segment(&self, a: P, b: P, out: &mut Vec<P>) {
        let r = SNAP_RADIUS.ceil() as i64;
        let bb = Bbox::seg(a, b);
        let (cx0, cx1) = (
            (bb.x0 - r).div_euclid(self.cell),
            (bb.x1 + r).div_euclid(self.cell),
        );
        let (cy0, cy1) = (
            (bb.y0 - r).div_euclid(self.cell),
            (bb.y1 + r).div_euclid(self.cell),
        );
        if (cx1 - cx0 + 1).saturating_mul(cy1 - cy0 + 1) > 4 * self.cells.len() as i64 + 64 {
            // Long segment over a sparse grid: scan the occupied cells instead.
            for (&(cx, cy), ids) in &self.cells {
                if (cx0..=cx1).contains(&cx) && (cy0..=cy1).contains(&cy) {
                    self.test(ids, a, b, out);
                }
            }
            return;
        }
        for cx in cx0..=cx1 {
            for cy in cy0..=cy1 {
                if let Some(ids) = self.cells.get(&(cx, cy)) {
                    self.test(ids, a, b, out);
                }
            }
        }
    }

    fn test(&self, ids: &[u32], a: P, b: P, out: &mut Vec<P>) {
        let (dx, dy) = ((b.0 - a.0) as f64, (b.1 - a.1) as f64);
        let len2 = dx * dx + dy * dy;
        for &i in ids {
            let p = self.pts[i as usize];
            if p == a || p == b {
                continue;
            }
            let (px, py) = ((p.0 - a.0) as f64, (p.1 - a.1) as f64);
            let dot = px * dx + py * dy;
            let cross = px * dy - py * dx;
            if dot > 0.0 && dot < len2 && cross * cross <= SNAP_RADIUS * SNAP_RADIUS * len2 {
                out.push(p);
            }
        }
    }
}

/// Clockwise angle (radians, in `(0, 2pi]`) from direction `from` to direction `to`.
fn cw_angle(from: P, to: P) -> f64 {
    let af = (from.1 as f64).atan2(from.0 as f64);
    let at = (to.1 as f64).atan2(to.0 as f64);
    let mut d = af - at;
    while d <= 0.0 {
        d += std::f64::consts::TAU;
    }
    while d > std::f64::consts::TAU {
        d -= std::f64::consts::TAU;
    }
    d
}

const RESOLVE_ERR: &str = "could not resolve overlapping outlines";

/// Resolve arbitrary closed contours under the NONZERO fill rule into simple regions.
///
/// `grid` is the snapping lattice in input units (e.g. 1e-3 of the flattening tolerance).
pub fn resolve_nonzero_2d(
    contours: &[Vec<(f64, f64)>],
    grid: f64,
) -> Result<Vec<Region2d>, String> {
    if !grid.is_finite() || grid <= 0.0 {
        return Err("fill grid must be positive".into());
    }
    // Step A: snap and clean.
    let mut rings: Vec<Vec<P>> = Vec::with_capacity(contours.len());
    for c in contours {
        let mut snapped = Vec::with_capacity(c.len());
        for &(x, y) in c {
            let (sx, sy) = ((x / grid).round(), (y / grid).round());
            if !sx.is_finite()
                || !sy.is_finite()
                || sx.abs() > MAX_LATTICE
                || sy.abs() > MAX_LATTICE
            {
                return Err("outline coordinates are not finite or too large".into());
            }
            snapped.push((sx as i64, sy as i64));
        }
        let r = clean_ring(&snapped);
        if !r.is_empty() {
            rings.push(r);
        }
    }
    let nr = rings.len();
    if nr == 0 {
        return Ok(Vec::new());
    }

    // Step B: every segment, swept by min-x, tested against overlapping bboxes.
    struct Seg {
        ring: usize,
        idx: usize,
        a: P,
        b: P,
        bb: Bbox,
    }
    let mut segs: Vec<Seg> = Vec::new();
    for (ri, r) in rings.iter().enumerate() {
        let n = r.len();
        for i in 0..n {
            let (a, b) = (r[i], r[(i + 1) % n]);
            segs.push(Seg {
                ring: ri,
                idx: i,
                a,
                b,
                bb: Bbox::seg(a, b),
            });
        }
    }
    let mut order: Vec<usize> = (0..segs.len()).collect();
    order.sort_by_key(|&i| (segs[i].bb.x0, i));
    let mut parent: Vec<usize> = (0..nr).collect();
    let mut touching = vec![false; nr];
    // Split points per global segment id (only for segments of touching rings).
    let mut splits: BTreeMap<usize, Vec<P>> = BTreeMap::new();
    for (oi, &i) in order.iter().enumerate() {
        let si = &segs[i];
        for &j in &order[oi + 1..] {
            let sj = &segs[j];
            if sj.bb.x0 > si.bb.x1 {
                break;
            }
            if !si.bb.overlaps(&sj.bb) {
                continue;
            }
            if si.ring == sj.ring {
                let n = rings[si.ring].len();
                let (x, y) = (si.idx.min(sj.idx), si.idx.max(sj.idx));
                if y == x + 1 || (x == 0 && y == n - 1) {
                    continue; // adjacent segments share exactly their common vertex
                }
            }
            if let Some(pts) = contact_points(si.a, si.b, sj.a, sj.b) {
                touching[si.ring] = true;
                touching[sj.ring] = true;
                let (ra, rb) = (uf_find(&mut parent, si.ring), uf_find(&mut parent, sj.ring));
                parent[ra] = rb;
                splits.entry(i).or_default().extend_from_slice(&pts);
                splits.entry(j).or_default().extend_from_slice(&pts);
            }
        }
    }

    // Global winding index over every cleaned contour edge (weight +1).
    let all_edges: Vec<(P, P, i64)> = segs.iter().map(|s| (s.a, s.b, 1)).collect();
    let global = BandIndex::new(all_edges);
    let ring_bb: Vec<Bbox> = rings.iter().map(|r| Bbox::of(r)).collect();

    let mut out_rings: Vec<Vec<P>> = Vec::new();

    // Step C: untouched contours are kept or dropped whole.
    for ri in 0..nr {
        if touching[ri] {
            continue;
        }
        let p = rings[ri][0];
        let mut w_out = 0i64;
        for (rj, r) in rings.iter().enumerate() {
            if rj != ri && ring_bb[rj].may_wind(1, p) {
                w_out += winding_ring(r, p);
            }
        }
        let dir: i64 = if area2(&rings[ri]) > 0 { 1 } else { -1 };
        let w_in = w_out + dir;
        if (w_out == 0) != (w_in == 0) {
            let mut r = rings[ri].clone();
            let want_ccw = w_out == 0;
            if (dir > 0) != want_ccw {
                r.reverse();
            }
            out_rings.push(r);
        }
    }

    // Step D: arrangement of each touching cluster.
    let mut clusters: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (ri, &t) in touching.iter().enumerate() {
        if t {
            let root = uf_find(&mut parent, ri);
            clusters.entry(root).or_default().push(ri);
        }
    }
    let mut ring_first_seg = vec![0usize; nr + 1];
    for ri in 0..nr {
        ring_first_seg[ri + 1] = ring_first_seg[ri] + rings[ri].len();
    }
    for members in clusters.values() {
        // Hot pixels: every vertex and rounded contact point of the cluster. Each segment is also
        // split at the hot pixels it passes within SNAP_RADIUS of (snap rounding), so a rounded
        // crossing that lands on or next to a third segment joins it instead of touching it.
        let member_segs: Vec<usize> = members
            .iter()
            .flat_map(|&ri| ring_first_seg[ri]..ring_first_seg[ri + 1])
            .collect();
        let mut hot: Vec<P> = Vec::new();
        for &si in &member_segs {
            hot.push(segs[si].a);
            if let Some(extra) = splits.get(&si) {
                hot.extend_from_slice(extra);
            }
        }
        hot.sort_unstable();
        hot.dedup();
        let hot_grid = HotGrid::new(&hot);
        // Split every member segment at its contact points and nearby hot pixels.
        let mut net: BTreeMap<(P, P), i64> = BTreeMap::new();
        let mut cancel: Vec<(P, P, i64)> = Vec::new();
        for &si in &member_segs {
            {
                let (a, b) = (segs[si].a, segs[si].b);
                cancel.push((a, b, -1));
                let d = (i128::from(b.0 - a.0), i128::from(b.1 - a.1));
                let mut pts: Vec<P> = vec![a, b];
                if let Some(extra) = splits.get(&si) {
                    pts.extend_from_slice(extra);
                }
                hot_grid.near_segment(a, b, &mut pts);
                pts.sort_by_key(|p| {
                    (
                        i128::from(p.0 - a.0) * d.0 + i128::from(p.1 - a.1) * d.1,
                        *p,
                    )
                });
                pts.dedup();
                for w in pts.windows(2) {
                    let (u, v) = (w[0], w[1]);
                    if u == v {
                        continue;
                    }
                    if u < v {
                        *net.entry((u, v)).or_insert(0) += 1;
                    } else {
                        *net.entry((v, u)).or_insert(0) -= 1;
                    }
                }
            }
        }
        let arr: Vec<(P, P, i64)> = net
            .into_iter()
            .filter(|&(_, m)| m != 0)
            .map(|((u, v), m)| if m > 0 { (u, v, m) } else { (v, u, -m) })
            .collect();
        // Local index: arrangement edges, minus the cluster's own original edges (which the
        // global index counts), so `global + local` is the true winding of the arrangement.
        let mut local_edges = arr.clone();
        local_edges.extend(cancel);
        let local = BandIndex::new(local_edges);

        let mut kept: Vec<(P, P)> = Vec::new();
        for &(u, v, m) in &arr {
            let p2 = (u.0 + v.0, u.1 + v.1);
            let w_probe = global.winding(2, p2) + local.winding(2, p2);
            let (dx, dy) = (v.0 - u.0, v.1 - u.1);
            // The probe sits at +x (and an infinitesimal +y) from the midpoint.
            let probe_left = if dy != 0 { dy < 0 } else { dx > 0 };
            let (w_l, w_r) = if probe_left {
                (w_probe, w_probe - m)
            } else {
                (w_probe + m, w_probe)
            };
            if (w_l != 0) != (w_r != 0) {
                kept.push(if w_l != 0 { (u, v) } else { (v, u) });
            }
        }
        if kept.is_empty() {
            continue;
        }
        // Link kept edges into rings, taking the tightest clockwise turn at shared vertices.
        let mut outgoing: BTreeMap<P, Vec<usize>> = BTreeMap::new();
        for (ei, e) in kept.iter().enumerate() {
            outgoing.entry(e.0).or_default().push(ei);
        }
        let mut used = vec![false; kept.len()];
        for start in 0..kept.len() {
            if used[start] {
                continue;
            }
            let mut ring: Vec<P> = Vec::new();
            let mut cur = start;
            let mut steps = 0usize;
            loop {
                used[cur] = true;
                ring.push(kept[cur].0);
                steps += 1;
                if steps > kept.len() {
                    return Err(RESOLVE_ERR.into());
                }
                let (u, v) = kept[cur];
                let back = (u.0 - v.0, u.1 - v.1);
                let cands = outgoing.get(&v).ok_or(RESOLVE_ERR)?;
                let mut best: Option<(f64, usize)> = None;
                for &ci in cands {
                    let w = kept[ci].1;
                    let ang = cw_angle(back, (w.0 - v.0, w.1 - v.1));
                    if best.is_none_or(|(ba, _)| ang < ba) {
                        best = Some((ang, ci));
                    }
                }
                let (_, next) = best.ok_or(RESOLVE_ERR)?;
                if next == start {
                    break;
                }
                if used[next] {
                    return Err(RESOLVE_ERR.into());
                }
                cur = next;
            }
            // Cleaned only after pinch separation: a ring may pass straight through a vertex
            // that another visit (of this or another ring) turns at.
            out_rings.push(ring);
        }
    }

    // Step E: separate pinch points, classify and assemble.
    separate_pinches(&mut out_rings);
    let mut outers: Vec<(Vec<P>, i128, Bbox)> = Vec::new();
    let mut holes: Vec<Vec<P>> = Vec::new();
    for r in out_rings
        .iter()
        .map(|r| clean_ring(r))
        .filter(|r| !r.is_empty())
    {
        let a = area2(&r);
        if a > 0 {
            let bb = Bbox::of(&r);
            outers.push((r, a, bb));
        } else if a < 0 {
            holes.push(r);
        }
    }
    validate_simple(outers.iter().map(|o| &o.0).chain(holes.iter()))?;
    let mut region_holes: Vec<Vec<Vec<P>>> = vec![Vec::new(); outers.len()];
    for h in holes {
        let ha = -area2(&h);
        let p = h[0];
        let mut best: Option<(i128, usize)> = None;
        for (oi, (o, oa, bb)) in outers.iter().enumerate() {
            if *oa < ha || !bb.may_wind(1, p) || winding_ring(o, p) == 0 {
                continue;
            }
            if best.is_none_or(|(ba, _)| *oa < ba) {
                best = Some((*oa, oi));
            }
        }
        let (_, oi) = best.ok_or(RESOLVE_ERR)?;
        region_holes[oi].push(h);
    }
    let to_f = |r: &[P]| -> Vec<(f64, f64)> {
        r.iter()
            .map(|&(x, y)| (x as f64 * grid, y as f64 * grid))
            .collect()
    };
    Ok(outers
        .iter()
        .zip(region_holes)
        .map(|((o, _, _), hs)| Region2d {
            outer: to_f(o),
            holes: hs.iter().map(|h| to_f(h)).collect(),
        })
        .collect())
}

/// Lattice distance by which a pinch vertex is pulled into its own ring's filled side.
///
/// Rings that touch at a single point (glyphs meeting corner to corner, a figure-eight) would
/// become solids sharing an edge line, which strict mode rejects as overlapping shells. With
/// `grid` = 1e-3 of the flattening tolerance this is 0.1 tolerance: far below visibility.
const PINCH_NUDGE: f64 = 100.0;

fn separate_pinches(rings: &mut [Vec<P>]) {
    let mut count: BTreeMap<P, u32> = BTreeMap::new();
    for r in rings.iter() {
        for &p in r {
            *count.entry(p).or_insert(0) += 1;
        }
    }
    if count.values().all(|&c| c < 2) {
        return;
    }
    let unit = |d: (f64, f64)| -> (f64, f64) {
        let l = d.0.hypot(d.1);
        if l > 0.0 {
            (d.0 / l, d.1 / l)
        } else {
            (0.0, 0.0)
        }
    };
    for r in rings.iter_mut() {
        let orig = r.clone();
        let n = orig.len();
        for i in 0..n {
            let v = orig[i];
            if count.get(&v).copied().unwrap_or(0) < 2 {
                continue;
            }
            let (a, b) = (orig[(i + n - 1) % n], orig[(i + 1) % n]);
            let e1 = unit(((v.0 - a.0) as f64, (v.1 - a.1) as f64));
            let e2 = unit(((b.0 - v.0) as f64, (b.1 - v.1) as f64));
            // Left normals point into the filled side of every resolved ring.
            let mut d = unit((-e1.1 - e2.1, e1.0 + e2.0));
            if d == (0.0, 0.0) {
                d = (-e1.1, e1.0);
            }
            r[i] = (
                v.0 + (d.0 * PINCH_NUDGE).round() as i64,
                v.1 + (d.1 * PINCH_NUDGE).round() as i64,
            );
        }
    }
}

/// Reject any contact between the final ring segments other than the shared vertex of two
/// consecutive segments of one ring: the extruder needs disjoint, simple rings.
fn validate_simple<'a>(rings: impl Iterator<Item = &'a Vec<P>>) -> Result<(), String> {
    // (a, b, bbox, ring id, index in ring, ring length)
    let mut segs: Vec<(P, P, Bbox, usize, usize, usize)> = Vec::new();
    for (ri, r) in rings.enumerate() {
        let n = r.len();
        for i in 0..n {
            let (a, b) = (r[i], r[(i + 1) % n]);
            segs.push((a, b, Bbox::seg(a, b), ri, i, n));
        }
    }
    segs.sort_by_key(|s| s.2.x0);
    for i in 0..segs.len() {
        let (a, b, bb, ra, ia, n) = segs[i];
        for &(c, d, bb2, rb, ib, _) in &segs[i + 1..] {
            if bb2.x0 > bb.x1 {
                break;
            }
            if !bb.overlaps(&bb2) {
                continue;
            }
            if ra == rb {
                let (x, y) = (ia.min(ib), ia.max(ib));
                if y == x + 1 || (x == 0 && y == n - 1) {
                    continue;
                }
            }
            if contact_points(a, b, c, d).is_some() {
                return Err(RESOLVE_ERR.into());
            }
        }
    }
    Ok(())
}
