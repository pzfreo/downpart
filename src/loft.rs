//! Plans a part built from stacked planar-sided ruled lofts between parallel convex polygons
//! along a principal axis, with optional side cuts, bosses, and drilled holes.

use crate::block::{Block, Checker, claim_steps, drilled, side_openings};
use crate::emit::round10;
use crate::flat::dist;
use crate::plan::Axis;
use crate::profile::{JOIN, P2};
use crate::recognised::{Recognised, V3};
use crate::solid::{SQUARE, Solid, Stance, across, flatten, lift};
use quiddity::kernel::geom::{Surface, cross, dot, norm, scale, sub};
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};

/// One planar-sided ruled loft frustum along `axis` from `lo` to `hi`.
///
/// `bottom` (at `lo`) and `top` (at `hi`) are CCW convex polygons in the transverse `(u, v)`
/// coordinates (`across(axis)`) with equal vertex counts and parallel corresponding edges,
/// so every side face `(bottom[k], bottom[k+1], top[k+1], top[k])` is planar.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Loft {
    pub axis: Axis,
    pub lo: f64,
    pub hi: f64,
    pub bottom: Vec<P2>,
    pub top: Vec<P2>,
}

impl Loft {
    /// Whether `p` lies inside (or on the boundary of) this loft frustum.
    pub fn holds(&self, p: V3) -> bool {
        let w = self.axis.index();
        let t = p[w];
        if !(self.lo..=self.hi).contains(&t) {
            return false;
        }
        let span = self.hi - self.lo;
        let n = self.bottom.len();
        if !span.is_finite() || span <= 1e-12 || n < 3 || self.top.len() != n {
            return false;
        }
        let frac = ((t - self.lo) / span).clamp(0., 1.);
        let uv = flatten(self.axis, p);
        let at = |k: usize| -> P2 {
            let a = self.bottom[k];
            let b = self.top[k];
            [a[0] + frac * (b[0] - a[0]), a[1] + frac * (b[1] - a[1])]
        };
        for k in 0..n {
            let a = at(k);
            let b = at((k + 1) % n);
            let edge_cross = (b[0] - a[0]) * (uv[1] - a[1]) - (b[1] - a[1]) * (uv[0] - a[0]);
            if edge_cross.is_nan() || edge_cross < 0. {
                return false;
            }
        }
        true
    }

    /// Whether the top section differs from the bottom section (not a straight vertical prism).
    pub fn is_tapered(&self) -> bool {
        self.bottom
            .iter()
            .zip(&self.top)
            .any(|(a, b)| dist(*a, *b) > JOIN)
    }

    /// Number of side facets (used in `Block::cost`).
    pub fn parts(&self) -> usize {
        self.bottom.len()
    }

    /// Points on either side of the loft's side facets and end caps, for `Checker::check`.
    pub fn points(&self, step: f64) -> Vec<V3> {
        let mut out = Vec::new();
        let n = self.bottom.len();
        let span = self.hi - self.lo;
        if n < 3 || self.top.len() != n || !span.is_finite() || span <= 1e-12 {
            return out;
        }
        let centre_uv = poly_centroid(&self.bottom);
        let centre_top = poly_centroid(&self.top);
        let centre = lift(
            self.axis,
            [
                0.5 * (centre_uv[0] + centre_top[0]),
                0.5 * (centre_uv[1] + centre_top[1]),
            ],
            0.5 * (self.lo + self.hi),
        );
        for k in 0..n {
            let k1 = (k + 1) % n;
            let a0 = lift(self.axis, self.bottom[k], self.lo);
            let b0 = lift(self.axis, self.bottom[k1], self.lo);
            let a1 = lift(self.axis, self.top[k], self.hi);
            let b1 = lift(self.axis, self.top[k1], self.hi);
            let e_rise = sub(a1, a0);
            let mut raw_n = cross(sub(b0, a0), e_rise);
            let mut nl = norm(raw_n);
            if nl <= 1e-12 {
                raw_n = cross(sub(b1, a1), e_rise);
                nl = norm(raw_n);
            }
            if nl <= 1e-12 {
                continue;
            }
            // Orient outward: away from the frustum centroid.
            let mid = [
                0.25 * (a0[0] + b0[0] + a1[0] + b1[0]),
                0.25 * (a0[1] + b0[1] + a1[1] + b1[1]),
                0.25 * (a0[2] + b0[2] + a1[2] + b1[2]),
            ];
            let sign = if dot(raw_n, sub(mid, centre)) < 0. {
                -1.
            } else {
                1.
            };
            let n3 = scale(raw_n, sign / nl);
            for s in [0.15, 0.5, 0.85] {
                for t in [0.15, 0.5, 0.85] {
                    let lo_pt = [
                        a0[0] + s * (b0[0] - a0[0]),
                        a0[1] + s * (b0[1] - a0[1]),
                        a0[2] + s * (b0[2] - a0[2]),
                    ];
                    let hi_pt = [
                        a1[0] + s * (b1[0] - a1[0]),
                        a1[1] + s * (b1[1] - a1[1]),
                        a1[2] + s * (b1[2] - a1[2]),
                    ];
                    let p = [
                        lo_pt[0] + t * (hi_pt[0] - lo_pt[0]),
                        lo_pt[1] + t * (hi_pt[1] - lo_pt[1]),
                        lo_pt[2] + t * (hi_pt[2] - lo_pt[2]),
                    ];
                    for side in [step, -step] {
                        out.push([
                            p[0] + n3[0] * side,
                            p[1] + n3[1] * side,
                            p[2] + n3[2] * side,
                        ]);
                    }
                }
            }
        }
        for (poly, z) in [(&self.bottom, self.lo), (&self.top, self.hi)] {
            let c = poly_centroid(poly);
            for side in [step, -step] {
                out.push(lift(self.axis, c, z + side));
            }
            for &v in poly {
                for w in [0.5, 0.9] {
                    let m = [(1. - w) * c[0] + w * v[0], (1. - w) * c[1] + w * v[1]];
                    for side in [step, -step] {
                        out.push(lift(self.axis, m, z + side));
                    }
                }
            }
        }
        out
    }
}

fn poly_centroid(poly: &[P2]) -> P2 {
    if poly.is_empty() {
        return [0., 0.];
    }
    let inv = 1. / poly.len() as f64;
    let sum = poly
        .iter()
        .fold([0., 0.], |acc, p| [acc[0] + p[0], acc[1] + p[1]]);
    [sum[0] * inv, sum[1] * inv]
}

fn poly_area(poly: &[P2]) -> f64 {
    let n = poly.len();
    if n < 3 {
        return 0.;
    }
    let mut sum = 0.;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        sum += a[0] * b[1] - b[0] * a[1];
    }
    0.5 * sum
}

/// One merged coplanar planar wall (either tilted or vertical relative to `axis`).
struct WallPlane {
    point: V3,
    normal: V3,
    /// Unit 2D projection of `normal` onto `across(axis)`.
    n2_unit: P2,
    /// Length of the 2D projection of `normal` onto `across(axis)`.
    n2_len: f64,
    /// Axial component `normal[axis]`.
    nw: f64,
    /// Signed offset `dot(point, normal)`.
    d: f64,
    z_lo: f64,
    z_hi: f64,
    tilted: bool,
    faces: Vec<usize>,
    /// Representative 3D vertices from the merged faces' boundary edges.
    pts: Vec<V3>,
}

impl WallPlane {
    /// 2D half-plane `(p2, n2_unit)` at height `z`: `dot(q - p2, n2_unit) <= 0`.
    fn half_plane_at(&self, z: f64) -> (P2, P2) {
        let rhs = (self.d - self.nw * z) / self.n2_len;
        ([self.n2_unit[0] * rhs, self.n2_unit[1] * rhs], self.n2_unit)
    }
}

/// Edge-tagged vertex of a 2D convex polygon: `edge_id` identifies the half-plane
/// that owns the edge from `self.pt` to the next vertex (`None` = outer sentinel box).
#[derive(Clone, Copy)]
struct TaggedVert {
    pt: P2,
    edge_id: Option<usize>,
}

/// Clip a CCW tagged convex polygon by half-plane `(p, n)` tagged with `id`.
fn clip_tagged(poly: &[TaggedVert], p: P2, n: P2, id: usize) -> Vec<TaggedVert> {
    if poly.is_empty() {
        return Vec::new();
    }
    let scale = poly
        .iter()
        .flat_map(|v| [v.pt[0].abs(), v.pt[1].abs()])
        .fold(1.0_f64, f64::max);
    let eps = (scale * 1e-11).max(1e-9);
    let eval = |q: P2| (q[0] - p[0]) * n[0] + (q[1] - p[1]) * n[1];
    let len = poly.len();
    let mut out = Vec::with_capacity(len + 1);
    for i in 0..len {
        let a = poly[i];
        let b = poly[(i + 1) % len];
        let da = eval(a.pt);
        let db = eval(b.pt);
        let a_in = da <= eps;
        let b_in = db <= eps;
        if a_in && b_in {
            out.push(a);
        } else if a_in && !b_in {
            out.push(a);
            let denom = da - db;
            let t = if denom.abs() > 1e-15 {
                (da / denom).clamp(0., 1.)
            } else {
                0.
            };
            let hit = [
                a.pt[0] + t * (b.pt[0] - a.pt[0]),
                a.pt[1] + t * (b.pt[1] - a.pt[1]),
            ];
            // From `hit` onward we walk along the clipping half-plane `id`.
            out.push(TaggedVert {
                pt: hit,
                edge_id: Some(id),
            });
        } else if !a_in && b_in {
            let denom = da - db;
            let t = if denom.abs() > 1e-15 {
                (da / denom).clamp(0., 1.)
            } else {
                1.
            };
            let hit = [
                a.pt[0] + t * (b.pt[0] - a.pt[0]),
                a.pt[1] + t * (b.pt[1] - a.pt[1]),
            ];
            // From `hit` to `b` we resume walking along `a.edge_id`.
            out.push(TaggedVert {
                pt: hit,
                edge_id: a.edge_id,
            });
        }
    }
    // Remove zero-length edges: when vertex `i` and vertex `i+1` coincide, drop `i` so
    // `i+1`'s outgoing edge label is preserved (edge `i -> i+1` was degenerate).
    let mut clean: Vec<TaggedVert> = Vec::with_capacity(out.len());
    for v in out {
        if let Some(last) = clean.last_mut()
            && dist(last.pt, v.pt) <= JOIN
        {
            *last = v;
            continue;
        }
        clean.push(v);
    }
    while clean.len() > 1 && dist(clean[0].pt, clean.last().unwrap().pt) <= JOIN {
        // The closing edge (last -> first) is degenerate, so drop `last`.
        clean.pop();
    }
    // Merge adjacent edges from the exact same plane id.
    let mut merged: Vec<TaggedVert> = Vec::with_capacity(clean.len());
    for v in clean {
        if let Some(last) = merged.last()
            && last.edge_id.is_some()
            && last.edge_id == v.edge_id
        {
            continue;
        }
        merged.push(v);
    }
    while merged.len() > 1
        && merged[0].edge_id.is_some()
        && merged[0].edge_id == merged.last().unwrap().edge_id
    {
        merged[0] = merged.pop().unwrap();
    }
    if merged.len() < 3 {
        return Vec::new();
    }
    merged
}

/// Check that a set of unit 2D outward normals positively span ℝ² (enclose a bounded polygon).
fn normals_enclose(normals: &[P2]) -> bool {
    if normals.len() < 3 {
        return false;
    }
    let mut angles: Vec<f64> = normals.iter().map(|n| n[1].atan2(n[0])).collect();
    angles.sort_by(f64::total_cmp);
    let mut max_gap = 0.0_f64;
    for i in 0..angles.len() {
        let a = angles[i];
        let b = if i + 1 < angles.len() {
            angles[i + 1]
        } else {
            angles[0] + std::f64::consts::TAU
        };
        max_gap = max_gap.max(b - a);
    }
    max_gap < std::f64::consts::PI - 1e-4
}

/// Evaluate a set of `WallPlane`s at height `z`, returning `(ccw_vertices, active_plane_ids)`
/// rotated to start at the minimum `plane_id`. Returns `None` if unbounded or degenerate.
fn section_at(
    planes: &[(usize, &WallPlane)],
    z: f64,
    centre: P2,
    pad: f64,
    uv_lo: P2,
    uv_hi: P2,
    max_reach: f64,
) -> Option<(Vec<P2>, Vec<usize>)> {
    let mut poly = vec![
        TaggedVert {
            pt: [centre[0] - pad, centre[1] - pad],
            edge_id: None,
        },
        TaggedVert {
            pt: [centre[0] + pad, centre[1] - pad],
            edge_id: None,
        },
        TaggedVert {
            pt: [centre[0] + pad, centre[1] + pad],
            edge_id: None,
        },
        TaggedVert {
            pt: [centre[0] - pad, centre[1] + pad],
            edge_id: None,
        },
    ];
    for &(id, plane) in planes {
        let (p2, n2) = plane.half_plane_at(z);
        poly = clip_tagged(&poly, p2, n2, id);
        if poly.is_empty() {
            return None;
        }
    }
    if poly.iter().any(|v| v.edge_id.is_none()) {
        return None;
    }
    let min_pos = poly
        .iter()
        .enumerate()
        .min_by_key(|(_, v)| v.edge_id.unwrap())
        .map(|(i, _)| i)?;
    poly.rotate_left(min_pos);
    let pts: Vec<P2> = poly.iter().map(|v| v.pt).collect();
    let ids: Vec<usize> = poly.iter().map(|v| v.edge_id.unwrap()).collect();
    if poly_area(&pts) <= JOIN * JOIN {
        return None;
    }
    if pts.iter().any(|p| {
        p[0] < uv_lo[0] - max_reach
            || p[0] > uv_hi[0] + max_reach
            || p[1] < uv_lo[1] - max_reach
            || p[1] > uv_hi[1] + max_reach
    }) {
        return None;
    }
    Some((pts, ids))
}

/// The convex, flat-sided cuts whose sides lean, each with its faces. Two or more leaning faces
/// that meet in inward corners bound one, and it widens towards its open end.
pub(crate) fn cuts(solid: &Solid) -> Vec<(Loft, BTreeSet<usize>)> {
    let leans: BTreeMap<usize, (V3, V3)> = (0..solid.part.faces.len())
        .filter(|f| matches!(solid.part.faces[*f].surface, Surface::Plane { .. }))
        .filter_map(|f| Some((f, solid.outward(f)?)))
        .filter(|(_, (_, n))| n.iter().filter(|c| c.abs() > SQUARE).count() > 1)
        .collect();
    let corners = |f: usize| -> Vec<V3> {
        let edges = solid.part.faces[f].loops.iter().flat_map(|l| &l.edges);
        edges
            .map(|(e, _)| &solid.part.edges[*e])
            .flat_map(|e| [e.start, e.end])
            .collect()
    };
    // Each lies in front of the other, so what they bound between them is open.
    let facing = |a: usize, b: usize| {
        let front = |(at, n): (V3, V3), of: usize| {
            let far = corners(of).into_iter().map(|p| dot(sub(p, at), n));
            let (lo, hi) = far.fold((0_f64, 0_f64), |(l, h), d| (l.min(d), h.max(d)));
            lo > -JOIN && hi > JOIN
        };
        front(leans[&a], b) && front(leans[&b], a)
    };
    // A side may leave the part well before the cut's open end, so it may need to go far out.
    let reach = norm(sub(solid.hi, solid.lo));
    let mut left: BTreeSet<usize> = leans.keys().copied().collect();
    let mut out = Vec::new();
    while let Some(first) = left.pop_first() {
        let mut group = BTreeSet::from([first]);
        let mut next = vec![first];
        while let Some(f) = next.pop() {
            for n in solid.neighbours(f) {
                if left.contains(&n) && facing(f, n) {
                    left.remove(&n);
                    group.insert(n);
                    next.push(n);
                }
            }
        }
        if group.len() > 1
            && let Some(cut) = [1., reach]
                .into_iter()
                .flat_map(|clear| [Axis::Z, Axis::Y, Axis::X].map(|axis| (axis, clear)))
                .find_map(|(axis, clear)| cut_along(solid, axis, &group, &leans, clear))
        {
            out.push((cut, group));
        }
    }
    out
}

/// The cut that some leaning faces bound, as a loft along `axis` that ends `clear` of the part.
fn cut_along(
    solid: &Solid,
    axis: Axis,
    group: &BTreeSet<usize>,
    leans: &BTreeMap<usize, (V3, V3)>,
    clear: f64,
) -> Option<Loft> {
    let w = axis.index();
    let up = leans[group.first()?].1[w] > 0.;
    // All lean the same way, so that it only widens.
    if !group
        .iter()
        .all(|f| leans[f].1[w].abs() > SQUARE && (leans[f].1[w] > 0.) == up)
    {
        return None;
    }
    let spans = group.iter().map(|f| solid.span(*f, axis));
    let (mut lo, mut hi) = spans.reduce(|a, b| (a.0.min(b.0), a.1.max(b.1)))?;
    let (box_lo, box_hi) = (flatten(axis, solid.lo), flatten(axis, solid.hi));
    let section = |t: f64| -> Vec<TaggedVert> {
        let (l, h) = (box_lo.map(|v| v - clear), box_hi.map(|v| v + clear));
        let mut poly: Vec<TaggedVert> = [l, [h[0], l[1]], h, [l[0], h[1]]]
            .into_iter()
            .map(|pt| TaggedVert { pt, edge_id: None })
            .collect();
        for f in group {
            let (at, n) = leans[f];
            let flat = flatten(axis, n);
            let long = dist(flat, [0., 0.]);
            let out = flat.map(|v| -v / long);
            let d = (dot(at, n) - n[w] * t) / long;
            poly = clip_tagged(&poly, [-out[0] * d, -out[1] * d], out, *f);
        }
        poly
    };
    let ids = |s: &[TaggedVert]| -> Vec<Option<usize>> { s.iter().map(|v| v.edge_id).collect() };
    // Beyond the part, if it opens there. Stopping flush with a ridge or a flat would leave a film,
    // as the two are written to different numbers of decimals.
    let (end, past) = if up {
        (hi, solid.hi[w] - hi)
    } else {
        (lo, lo - solid.lo[w])
    };
    if past < JOIN {
        // A side that is nearly level spreads far on the way.
        let same = |by: &f64| ids(&section(end + by)) == ids(&section(end));
        let by = [1., 0.1, 0.01].map(|by| if up { by } else { -by });
        let by = by.into_iter().find(same)?;
        *(if up { &mut hi } else { &mut lo }) = end + by;
    }
    let (bottom, top) = (section(lo), section(hi));
    let faces: BTreeSet<usize> = ids(&bottom).into_iter().flatten().collect();
    if ids(&bottom) != ids(&top) || faces != *group {
        return None;
    }
    let points = |s: Vec<TaggedVert>| s.into_iter().map(|v| v.pt.map(round10)).collect();
    Some(Loft {
        axis,
        lo: round10(lo),
        hi: round10(hi),
        bottom: points(bottom),
        top: points(top),
    })
}

/// Collect representative 3D points and axial extent `[f_lo, f_hi]` of face `f` along `axis`.
fn face_span_and_pts(solid: &Solid, f: usize, axis: Axis) -> Option<(f64, f64, Vec<V3>)> {
    let w = axis.index();
    let mut f_lo = f64::INFINITY;
    let mut f_hi = f64::NEG_INFINITY;
    let mut pts = Vec::new();
    for &(e, _) in solid.part.faces[f].loops.iter().flat_map(|l| &l.edges) {
        let edge = &solid.part.edges[e];
        for p in [edge.start, edge.end] {
            f_lo = f_lo.min(p[w]);
            f_hi = f_hi.max(p[w]);
            pts.push(p);
        }
        for &p in &edge.samples {
            f_lo = f_lo.min(p[w]);
            f_hi = f_hi.max(p[w]);
        }
    }
    if let Some(Some(mesh)) = solid.meshes.get(f) {
        for &p in &mesh.points {
            f_lo = f_lo.min(p[w]);
            f_hi = f_hi.max(p[w]);
        }
    }
    if !f_lo.is_finite() || f_hi - f_lo <= JOIN {
        return None;
    }
    Some((f_lo, f_hi, pts))
}

/// Cluster scalar heights within `tol`, returning `(representative_height, vote_count)`.
fn cluster_heights(mut values: Vec<f64>, tol: f64) -> Vec<(f64, usize)> {
    values.sort_by(f64::total_cmp);
    let mut clusters: Vec<(f64, usize)> = Vec::new();
    for v in values {
        if let Some((sum, count)) = clusters.last_mut()
            && (v - *sum / *count as f64).abs() < tol
        {
            *sum += v;
            *count += 1;
            continue;
        }
        clusters.push((v, 1));
    }
    clusters
        .into_iter()
        .map(|(sum, count)| (round10(sum / count as f64), count))
        .collect()
}

/// Whether `uv` lies inside (or within `tol` of) a CCW convex polygon.
fn point_in_ccw_poly(poly: &[P2], uv: P2, tol: f64) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    for k in 0..n {
        let a = poly[k];
        let b = poly[(k + 1) % n];
        let len = dist(a, b);
        if len <= 1e-12 {
            continue;
        }
        let signed = ((b[0] - a[0]) * (uv[1] - a[1]) - (b[1] - a[1]) * (uv[0] - a[0])) / len;
        if signed.is_nan() || signed < -tol {
            return false;
        }
    }
    true
}

pub fn plan(found: &Recognised, solid: &Solid, checker: &Checker) -> Result<Block, String> {
    let mut base_claimed = BTreeSet::new();
    let mut holes = Vec::new();
    for h in &found.holes {
        if let Some(d) = drilled(h, solid) {
            base_claimed.extend(h.faces.iter().copied());
            holes.push(d);
        }
    }
    claim_steps(solid, &mut base_claimed);

    let mut best: Option<Block> = None;
    let mut last_err = String::from("it isn't a stacked planar loft");
    for axis in [Axis::Z, Axis::Y, Axis::X] {
        match along_axis(found, solid, axis, &base_claimed, &holes, checker) {
            Ok(b) if checker.will_do(&b) => {
                if best.as_ref().is_none_or(|cur| b.cost() < cur.cost()) {
                    best = Some(b);
                }
            }
            Ok(_) => {}
            Err(e) => last_err = e,
        }
    }
    best.ok_or(last_err)
}

fn along_axis(
    found: &Recognised,
    solid: &Solid,
    axis: Axis,
    base_claimed: &BTreeSet<usize>,
    holes: &[crate::block::Holes],
    checker: &Checker,
) -> Result<Block, String> {
    let (lo, hi) = (solid.lo, solid.hi);
    let w = axis.index();
    let [u, v] = across(axis);
    let size = (0..3).map(|i| hi[i] - lo[i]).fold(0.0_f64, f64::max);
    let plane_tol = (size * 1e-6).max(JOIN);

    let mut planes: Vec<WallPlane> = Vec::new();
    for f in (0..solid.part.faces.len()).filter(|f| !base_claimed.contains(f)) {
        let Surface::Plane { frame } = &solid.part.faces[f].surface else {
            continue;
        };
        let Some((_, out)) = solid.outward(f) else {
            return Err("one of its faces couldn't be read".into());
        };
        let z_len = norm(frame.z);
        if z_len <= 1e-12 {
            continue;
        }
        let sign = if dot(frame.z, out) < 0. { -1. } else { 1. };
        let exact_out = scale(frame.z, sign / z_len);
        let nw = exact_out[w];
        let n2_raw = [exact_out[u], exact_out[v]];
        let n2_len = n2_raw[0].hypot(n2_raw[1]);
        if n2_len <= 1e-5 {
            continue;
        }
        let Some((f_lo, f_hi, pts)) = face_span_and_pts(solid, f, axis) else {
            continue;
        };
        let n2_unit = [n2_raw[0] / n2_len, n2_raw[1] / n2_len];
        let tilted = nw.abs() > 1e-5;
        let d = dot(frame.origin, exact_out);
        if let Some(existing) = planes.iter_mut().find(|p| {
            p.tilted == tilted
                && dot(p.normal, exact_out) > 1. - 1e-7
                && dot(sub(frame.origin, p.point), p.normal).abs() < plane_tol
                && dot(sub(p.point, frame.origin), exact_out).abs() < plane_tol
        }) {
            existing.z_lo = existing.z_lo.min(f_lo);
            existing.z_hi = existing.z_hi.max(f_hi);
            existing.faces.push(f);
            existing.pts.extend(pts);
        } else {
            planes.push(WallPlane {
                point: frame.origin,
                normal: exact_out,
                n2_unit,
                n2_len,
                nw,
                d,
                z_lo: f_lo,
                z_hi: f_hi,
                tilted,
                faces: vec![f],
                pts,
            });
        }
    }

    let tilted_indices: Vec<usize> = (0..planes.len()).filter(|&i| planes[i].tilted).collect();
    if tilted_indices.is_empty() {
        return Err("it has no tilted planar walls".into());
    }

    // Collect candidate station heights from tilted planes' endpoints.
    let mut raw_heights = Vec::with_capacity(tilted_indices.len() * 2);
    for &i in &tilted_indices {
        raw_heights.push(planes[i].z_lo);
        raw_heights.push(planes[i].z_hi);
    }
    let clustered = cluster_heights(raw_heights, plane_tol);
    let mut stations: Vec<f64> = clustered
        .iter()
        .filter(|&&(z, count)| {
            if count < 3 {
                return false;
            }
            let crossing = tilted_indices
                .iter()
                .filter(|&&i| planes[i].z_lo < z - plane_tol && planes[i].z_hi > z + plane_tol)
                .count();
            count > crossing
        })
        .map(|&(z, _)| z)
        .collect();
    // Ensure a single-band drafted prism (even with only 1-2 drafted sides and 2+ vertical sides)
    // still gets `[solid.lo[w], solid.hi[w]]` when tilted faces touch both ends.
    for end_z in [round10(lo[w]), round10(hi[w])] {
        let touched = tilted_indices.iter().any(|&i| {
            (planes[i].z_lo - end_z).abs() < plane_tol || (planes[i].z_hi - end_z).abs() < plane_tol
        });
        if touched && stations.iter().all(|s| (s - end_z).abs() >= plane_tol) {
            stations.push(end_z);
        }
    }
    stations.sort_by(f64::total_cmp);
    stations.dedup_by(|a, b| (*a - *b).abs() < plane_tol);
    if stations.len() < 2 {
        return Err("it has fewer than two loft stations".into());
    }

    let uv_lo = [lo[u], lo[v]];
    let uv_hi = [hi[u], hi[v]];
    let centre = [0.5 * (uv_lo[0] + uv_hi[0]), 0.5 * (uv_lo[1] + uv_hi[1])];
    let pad = (size * 4.0).max(100.0);
    let max_reach = (size * 2.0).max(10.0);

    let mut lofts: Vec<Loft> = Vec::with_capacity(stations.len() - 1);
    let mut explained: BTreeSet<usize> = BTreeSet::new();

    for band in stations.windows(2) {
        let (z_a, z_b) = (band[0], band[1]);
        if z_b - z_a <= JOIN {
            continue;
        }
        // Tilted planes belonging to this band either stay inside [z_a, z_b] touching at least
        // one end, or continuously span all the way across [z_a, z_b].
        let band_tilted: Vec<usize> = tilted_indices
            .iter()
            .copied()
            .filter(|&i| {
                let p = &planes[i];
                let contained = p.z_lo >= z_a - plane_tol
                    && p.z_hi <= z_b + plane_tol
                    && (p.z_lo <= z_a + plane_tol || p.z_hi >= z_b - plane_tol)
                    && p.z_hi - p.z_lo > JOIN;
                let spans = p.z_lo <= z_a + plane_tol && p.z_hi >= z_b - plane_tol;
                contained || spans
            })
            .collect();
        if band_tilted.is_empty() {
            return Err("one loft band has no tilted faces".into());
        }
        // Prefer planes spanning both ends of the band as the convex-hull reference set,
        // restricted to vertices within [z_a, z_b].
        let full_span: Vec<usize> = band_tilted
            .iter()
            .copied()
            .filter(|&i| planes[i].z_lo <= z_a + plane_tol && planes[i].z_hi >= z_b - plane_tol)
            .collect();
        let ref_set = if full_span.len() >= 3 {
            &full_span
        } else {
            &band_tilted
        };
        let in_band = |q: &V3| q[w] >= z_a - plane_tol && q[w] <= z_b + plane_tol;
        let mut ref_pts: Vec<V3> = ref_set
            .iter()
            .flat_map(|&i| planes[i].pts.iter().copied())
            .filter(in_band)
            .collect();
        // When fewer than 3 tilted faces span the band (e.g. a 1-2-sided drafted prism), include
        // all unclaimed face vertices within the band so internal pocket/slot walls cannot pass
        // `encloses_ref` and replace outer vertical walls.
        if full_span.len() < 3 {
            for f in (0..solid.part.faces.len()).filter(|f| !base_claimed.contains(f)) {
                for &(e, _) in solid.part.faces[f].loops.iter().flat_map(|l| &l.edges) {
                    let edge = &solid.part.edges[e];
                    for pt in [edge.start, edge.end] {
                        if in_band(&pt) {
                            ref_pts.push(pt);
                        }
                    }
                }
            }
        }

        let encloses_ref = |p: &WallPlane| {
            ref_pts
                .iter()
                .all(|&q| dot(sub(q, p.point), p.normal) <= plane_tol)
        };

        let mut active: Vec<usize> = band_tilted
            .iter()
            .copied()
            .filter(|&i| encloses_ref(&planes[i]))
            .collect();
        // Also include vertical planar walls spanning [z_a, z_b] on the outer convex hull.
        for (i, p) in planes.iter().enumerate() {
            if !p.tilted
                && p.z_lo <= z_a + plane_tol
                && p.z_hi >= z_b - plane_tol
                && encloses_ref(p)
            {
                active.push(i);
            }
        }
        let mut band_planes: Vec<(usize, WallPlane)> = active
            .iter()
            .map(|&i| {
                let p = &planes[i];
                (
                    i,
                    WallPlane {
                        point: p.point,
                        normal: p.normal,
                        n2_unit: p.n2_unit,
                        n2_len: p.n2_len,
                        nw: p.nw,
                        d: p.d,
                        z_lo: p.z_lo,
                        z_hi: p.z_hi,
                        tilted: p.tilted,
                        faces: Vec::new(),
                        pts: Vec::new(),
                    },
                )
            })
            .collect();
        let normals: Vec<P2> = band_planes.iter().map(|(_, p)| p.n2_unit).collect();
        if !normals_enclose(&normals) {
            // A side cut may have completely removed one side of a band; cap any open side
            // at the solid's bounding box so the side cut in `rest` can trim it back cleanly.
            if active.len() < 3 {
                return Err("one loft band is not bounded by planar faces".into());
            }
            let bbox_walls: [(P2, f64); 4] = [
                ([-1., 0.], -uv_lo[0]),
                ([1., 0.], uv_hi[0]),
                ([0., -1.], -uv_lo[1]),
                ([0., 1.], uv_hi[1]),
            ];
            for (bi, (n2, d_val)) in bbox_walls.into_iter().enumerate() {
                // Only add a bbox wall when no existing band plane already faces within 45 deg
                // of it (guarantees at least one cardinal wall for any angular gap > 180 deg).
                if band_planes.iter().any(|(_, p)| {
                    p.n2_unit[0] * n2[0] + p.n2_unit[1] * n2[1] > std::f64::consts::FRAC_1_SQRT_2
                }) {
                    continue;
                }
                let mut n3 = [0.; 3];
                n3[u] = n2[0];
                n3[v] = n2[1];
                let pt = lift(axis, [n2[0] * d_val, n2[1] * d_val], z_a);
                band_planes.push((
                    planes.len() + bi,
                    WallPlane {
                        point: pt,
                        normal: n3,
                        n2_unit: n2,
                        n2_len: 1.,
                        nw: 0.,
                        d: d_val,
                        z_lo: z_a,
                        z_hi: z_b,
                        tilted: false,
                        faces: Vec::new(),
                        pts: Vec::new(),
                    },
                ));
            }
            let normals2: Vec<P2> = band_planes.iter().map(|(_, p)| p.n2_unit).collect();
            if !normals_enclose(&normals2) {
                return Err("one loft band is not bounded by planar faces".into());
            }
        }
        band_planes.sort_by(|(_, a), (_, b)| {
            let aa = a.n2_unit[1].atan2(a.n2_unit[0]);
            let ab = b.n2_unit[1].atan2(b.n2_unit[0]);
            aa.total_cmp(&ab)
        });
        let band_refs: Vec<(usize, &WallPlane)> =
            band_planes.iter().map(|(id, p)| (*id, p)).collect();

        let (mut bottom, bottom_ids) =
            section_at(&band_refs, z_a, centre, pad, uv_lo, uv_hi, max_reach)
                .ok_or("a loft's bottom section couldn't be built")?;
        let (mut top, top_ids) = section_at(&band_refs, z_b, centre, pad, uv_lo, uv_hi, max_reach)
            .ok_or("a loft's top section couldn't be built")?;
        if bottom_ids != top_ids {
            return Err("a loft band's top and bottom edges don't match".into());
        }
        // Rotate `bottom` and `top` by the same cyclic shift so vertex order is geometric
        // (independent of STEP face IDs) and matches the previous band's top section when flush.
        let n = bottom.len();
        let shift = lofts
            .last()
            .filter(|prev| (prev.hi - z_a).abs() < plane_tol && prev.top.len() == n)
            .and_then(|prev| {
                (0..n).find(|&s| (0..n).all(|k| dist(bottom[(k + s) % n], prev.top[k]) < JOIN))
            })
            .or_else(|| {
                bottom
                    .iter()
                    .enumerate()
                    .min_by(|(_, a), (_, b)| a[1].total_cmp(&b[1]).then(a[0].total_cmp(&b[0])))
                    .map(|(i, _)| i)
            })
            .unwrap_or(0);
        bottom.rotate_left(shift);
        top.rotate_left(shift);
        for &id in &bottom_ids {
            if let Some(p) = planes.get(id) {
                explained.extend(p.faces.iter().copied());
            }
        }
        lofts.push(Loft {
            axis,
            lo: z_a,
            hi: z_b,
            bottom,
            top,
        });
    }

    if lofts.is_empty() || !lofts.iter().any(Loft::is_tapered) {
        return Err("no tapered loft band was found".into());
    }

    let loft_lo = lofts.first().unwrap().lo;
    let loft_hi = lofts.last().unwrap().hi;
    // End caps of the loft stack — and any horizontal step ledge between differing stacked bands —
    // belong to the loft stock.
    for f in (0..solid.part.faces.len()).filter(|f| !base_claimed.contains(f)) {
        if let Stance::Cap { height, up } = solid.stance(f, axis) {
            if (!up && (height - loft_lo).abs() < plane_tol)
                || (up && (height - loft_hi).abs() < plane_tol)
            {
                explained.insert(f);
                continue;
            }
            let on_step_ledge = lofts.windows(2).any(|pair| {
                let (below, above) = (&pair[0], &pair[1]);
                if (below.hi - above.lo).abs() >= plane_tol
                    || (height - below.hi).abs() >= plane_tol
                {
                    return false;
                }
                let Some((pt, _)) = solid.outward(f) else {
                    return false;
                };
                let uv = flatten(axis, pt);
                if up {
                    point_in_ccw_poly(&below.top, uv, plane_tol)
                        && !point_in_ccw_poly(&above.bottom, uv, -plane_tol)
                } else {
                    point_in_ccw_poly(&above.bottom, uv, plane_tol)
                        && !point_in_ccw_poly(&below.top, uv, -plane_tol)
                }
            });
            if on_step_ledge {
                explained.insert(f);
            }
        }
    }

    let rest: BTreeSet<usize> = (0..solid.part.faces.len())
        .filter(|f| !base_claimed.contains(f) && !explained.contains(f))
        .collect();

    let mut block = Block {
        solids: Vec::new(),
        lofts,
        tubes: Vec::new(),
        mouldings: Vec::new(),
        tapered: Vec::new(),
        drafted: Vec::new(),
        slants: Vec::new(),
        skews: Vec::new(),
        rounded: None,
        flush: false,
        trims: Vec::new(),
        crowns: Vec::new(),
        edges: Vec::new(),
        cuts: Vec::new(),
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo,
        hi,
    };
    side_openings(
        found,
        solid,
        None,
        &rest,
        base_claimed,
        (lo, hi),
        holes,
        checker,
        &mut block,
    )?;
    Ok(block)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn loft_holds_and_points_on_square_frustum() {
        let loft = Loft {
            axis: Axis::Z,
            lo: 0.,
            hi: 15.,
            bottom: vec![[-10., -10.], [10., -10.], [10., 10.], [-10., 10.]],
            top: vec![[-5., -5.], [5., -5.], [5., 5.], [-5., 5.]],
        };
        assert!(loft.is_tapered());
        assert_eq!(loft.parts(), 4);
        // At z = 7.5, half-width is 7.5.
        assert!(loft.holds([0., 0., 7.5]));
        assert!(loft.holds([7.4, 7.4, 7.5]));
        assert!(!loft.holds([7.6, 0., 7.5]));
        assert!(!loft.holds([0., 0., -0.1]));
        assert!(!loft.holds([0., 0., 15.1]));

        let pts = loft.points(0.05);
        assert!(!pts.is_empty());
        assert!(pts.iter().any(|p| loft.holds(*p)));
        assert!(pts.iter().any(|p| !loft.holds(*p)));

        // Also check Y-axis and X-axis frusta.
        let loft_y = Loft {
            axis: Axis::Y,
            ..loft.clone()
        };
        assert!(loft_y.holds([0., 7.5, 0.]));
        assert!(loft_y.holds([7.4, 7.5, 7.4]));
        assert!(!loft_y.holds([7.6, 7.5, 0.]));

        let loft_x = Loft {
            axis: Axis::X,
            ..loft
        };
        assert!(loft_x.holds([7.5, 0., 0.]));
        assert!(!loft_x.holds([7.5, 7.6, 0.]));
        assert!(!loft_x.holds([f64::NAN, 0., 0.]));
        assert!(!loft_x.holds([7.5, f64::NAN, 0.]));

        let flat = Loft {
            lo: 5.,
            hi: 5.,
            ..loft_x
        };
        assert!(!flat.holds([5., 0., 0.]));
        assert!(flat.points(0.05).is_empty());
    }

    #[test]
    fn cluster_heights_respects_tol_and_point_in_ccw_poly() {
        // Large-part scale tolerance merges values 5e-4 apart without splitting.
        let c = cluster_heights(vec![50000.0, 50000.0004, 50000.0008], 1e-3);
        assert_eq!(c.len(), 1);
        assert_eq!(c[0].1, 3);

        let sq = vec![[0., 0.], [10., 0.], [10., 10.], [0., 10.]];
        assert!(point_in_ccw_poly(&sq, [5., 5.], 1e-4));
        assert!(point_in_ccw_poly(&sq, [0., 5.], 1e-4));
        assert!(!point_in_ccw_poly(&sq, [-0.1, 5.], 1e-4));
        assert!(!point_in_ccw_poly(&sq, [f64::NAN, 5.], 1e-4));
    }

    #[test]
    fn loft_plan_recovers_drafted_prism_and_crossing_tilted_wall() {
        use quiddity::Part;
        use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Solid as BrepSolid};
        use quiddity::kernel::geom::{Curve, Frame, Surface};
        use std::collections::HashMap;

        let make_part = |verts: &[V3], face_rings: &[&[usize]]| -> Part {
            let mut edges = Vec::new();
            let mut edge_map = HashMap::<(usize, usize), usize>::new();
            let mut get_edge = |a: usize, b: usize| -> (usize, bool) {
                if let Some(&id) = edge_map.get(&(a, b)) {
                    return (id, true);
                }
                if let Some(&id) = edge_map.get(&(b, a)) {
                    return (id, false);
                }
                let id = edges.len();
                let d = sub(verts[b], verts[a]);
                let l = norm(d);
                edges.push(Edge::new(
                    Curve::Line {
                        origin: verts[a],
                        dir: scale(d, 1. / l),
                    },
                    verts[a],
                    verts[b],
                    (a, b),
                    true,
                    vec![verts[a], verts[b]],
                ));
                edge_map.insert((a, b), id);
                (id, true)
            };
            let mut faces = Vec::new();
            for ring in face_rings {
                let p0 = verts[ring[0]];
                let e1 = sub(verts[ring[1]], p0);
                let e2 = sub(verts[ring[2]], p0);
                let raw_z = cross(e1, e2);
                let z = scale(raw_z, 1. / norm(raw_z));
                let x = scale(e1, 1. / norm(e1));
                let y = cross(z, x);
                let loop_edges = (0..ring.len())
                    .map(|k| get_edge(ring[k], ring[(k + 1) % ring.len()]))
                    .collect();
                faces.push(Face::new(
                    Surface::Plane {
                        frame: Frame::new(p0, x, y, z),
                    },
                    vec![BrepLoop::new(loop_edges)],
                ));
            }
            let n = faces.len();
            Part::new(faces, edges, vec![BrepSolid::new((0..n).collect())])
        };

        // 1. Single-band 1-sided drafted prism: 3 vertical sides + 1 drafted +X side.
        let v1 = [
            [0., 0., 0.],
            [20., 0., 0.],
            [20., 10., 0.],
            [0., 10., 0.],
            [0., 0., 15.],
            [14., 0., 15.],
            [14., 10., 15.],
            [0., 10., 15.],
        ];
        let f1: &[&[usize]] = &[
            &[0, 3, 2, 1],
            &[4, 5, 6, 7],
            &[0, 1, 5, 4],
            &[1, 2, 6, 5],
            &[2, 3, 7, 6],
            &[3, 0, 4, 7],
        ];
        let p1 = make_part(&v1, f1);
        let s1 = Solid::new(p1);
        let found1 = Recognised {
            name: "draft1".into(),
            sha256: String::new(),
            quiddity: String::new(),
            turned: Err("not turned".into()),
            holes: Vec::new(),
            flat_faces: BTreeSet::new(),
            chamfer_faces: std::collections::BTreeMap::new(),
            fillet_faces: std::collections::BTreeMap::new(),
        };
        let c1 = Checker::new(&s1);
        let b1 = plan(&found1, &s1, &c1).expect("1-sided drafted prism should plan as loft");
        assert_eq!(b1.lofts.len(), 1);
        assert!(c1.check(&b1).is_ok());

        // 2. Two-band stacked loft where -X stays on ONE continuous tilted plane across z=0..20
        //    (x = -10 + 0.2 * z) while +X, -Y, +Y flare outward at z=10 and back in at z=20.
        let v2 = [
            // z = 0 (verts 0..4): x in [-10, 10], y in [-10, 10]
            [-10., -10., 0.],
            [10., -10., 0.],
            [10., 10., 0.],
            [-10., 10., 0.],
            // z = 10 (verts 4..8): x in [-8, 14], y in [-14, 14]
            [-8., -14., 10.],
            [14., -14., 10.],
            [14., 14., 10.],
            [-8., 14., 10.],
            // z = 20 (verts 8..12): x in [-6, 8], y in [-8, 8]
            [-6., -8., 20.],
            [8., -8., 20.],
            [8., 8., 20.],
            [-6., 8., 20.],
        ];
        let f2: &[&[usize]] = &[
            &[0, 3, 2, 1],   // bottom cap z=0
            &[8, 9, 10, 11], // top cap z=20
            // Lower band [0, 10] sides (+Y, +X, -Y)
            &[0, 1, 5, 4],
            &[1, 2, 6, 5],
            &[2, 3, 7, 6],
            // Upper band [10, 20] sides (+Y, +X, -Y)
            &[4, 5, 9, 8],
            &[5, 6, 10, 9],
            &[6, 7, 11, 10],
            // Single continuous -X tilted wall spanning z=0..20 (all 6 vertices coplanar!)
            &[3, 0, 4, 8, 11, 7],
        ];
        let p2 = make_part(&v2, f2);
        let s2 = Solid::new(p2);
        let c2 = Checker::new(&s2);
        let b2 = plan(&found1, &s2, &c2)
            .expect("2-band loft with continuous crossing tilted wall should plan");
        assert_eq!(b2.lofts.len(), 2);
        // Canonical rotation guarantees the shared interior section at z=10 matches vertex-for-vertex.
        assert_eq!(b2.lofts[0].top.len(), b2.lofts[1].bottom.len());
        assert!(
            b2.lofts[0]
                .top
                .iter()
                .zip(&b2.lofts[1].bottom)
                .all(|(a, b)| dist(*a, *b) < JOIN)
        );
        assert!(c2.check(&b2).is_ok());
    }

    #[test]
    fn clip_tagged_tracks_plane_ids_and_normals_enclose() {
        assert!(!normals_enclose(&[[1., 0.], [0., 1.]]));
        assert!(!normals_enclose(&[[1., 0.], [0., 1.], [-1., 0.]]));
        assert!(normals_enclose(&[[1., 0.], [0., 1.], [-1., 0.], [0., -1.]]));

        // Clip to a frustum with 4 slanted planes.
        let mk = |pt: V3, n: V3| -> WallPlane {
            let nl = norm(n);
            let normal = scale(n, 1. / nl);
            let n2_len = normal[0].hypot(normal[1]);
            WallPlane {
                point: pt,
                normal,
                n2_unit: [normal[0] / n2_len, normal[1] / n2_len],
                n2_len,
                nw: normal[2],
                d: dot(pt, normal),
                z_lo: 0.,
                z_hi: 10.,
                tilted: true,
                faces: vec![],
                pts: vec![],
            }
        };
        // Bottom 20x20 at z=0, top 10x10 at z=10 -> outward normals proportional to (±2, 0, 1) and (0, ±2, 1).
        let planes = [
            mk([10., 0., 0.], [2., 0., 1.]),
            mk([0., 10., 0.], [0., 2., 1.]),
            mk([-10., 0., 0.], [-2., 0., 1.]),
            mk([0., -10., 0.], [0., -2., 1.]),
        ];
        let indexed: Vec<(usize, &WallPlane)> = planes.iter().enumerate().collect();
        let (bot, bot_ids) =
            section_at(&indexed, 0., [0., 0.], 100., [-10., -10.], [10., 10.], 40.).unwrap();
        let (top, top_ids) =
            section_at(&indexed, 10., [0., 0.], 100., [-10., -10.], [10., 10.], 40.).unwrap();
        assert_eq!(bot_ids, top_ids);
        assert_eq!(bot.len(), 4);
        assert!((poly_area(&bot) - 400.).abs() < 1e-6);
        assert!((poly_area(&top) - 100.).abs() < 1e-6);
    }
}
