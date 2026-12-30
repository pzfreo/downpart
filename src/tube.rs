//! Plans a bent rod or hollow tube (`tube(along: [...], d: ..., bend: ..., wall: ...)`) from
//! connected cylindrical runs and toroidal bends between two flat end caps.

use crate::block::{Block, Checker, claim_steps, drilled, side_openings};
use crate::emit::round10;
use crate::flat::dist;
use crate::plan::{Axis, tidy};
use crate::profile::{JOIN, P2};
use crate::recognised::{Recognised, V3};
use crate::solid::{Solid, along, flatten};
use crate::turned::{Turned, revolved_stock};
use quiddity::kernel::classify::{Classifier, State};
use quiddity::kernel::geom::{Surface, add, cross, dot, norm, scale, sub, unit};
use serde::Serialize;
use std::collections::BTreeSet;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::OnceLock;

/// A bent rod or hollow tube swept along a 3D polyline with a uniform bend radius.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Tube {
    pub along: Vec<V3>,
    pub diameter: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub wall: Option<f64>,
    pub bend: f64,
    #[serde(skip)]
    pieces: OnceLock<Vec<CenterPiece>>,
}

/// One smooth piece of the reconstructed centerline skeleton.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum CenterPiece {
    Straight {
        a: V3,
        dir: V3,
        len: f64,
    },
    Arc {
        center: V3,
        normal: V3,
        ex: V3,
        ey: V3,
        radius: f64,
        sweep: f64,
    },
}

impl Tube {
    /// Construct a `Tube` with lazy centerline cache.
    pub fn new(along: Vec<V3>, diameter: f64, wall: Option<f64>, bend: f64) -> Self {
        Self {
            along,
            diameter,
            wall,
            bend,
            pieces: OnceLock::new(),
        }
    }

    pub(crate) fn pieces(&self) -> &[CenterPiece] {
        self.cached_pieces()
    }

    fn cached_pieces(&self) -> &[CenterPiece] {
        self.pieces
            .get_or_init(|| self.centerline().unwrap_or_default())
    }

    /// Whether `p` lies inside the solid volume of this bent tube.
    pub fn holds(&self, p: V3) -> bool {
        self.holds_pieces(self.cached_pieces(), p)
    }

    /// Whether `p` lies inside the hollow bore of this tube (always `false` for solid rods).
    pub fn in_bore(&self, p: V3) -> bool {
        let Some(w) = self.wall else {
            return false;
        };
        let inner_r = self.diameter / 2. - w;
        if inner_r <= 0. {
            return false;
        }
        self.cached_pieces()
            .iter()
            .any(|piece| piece_distance(piece, p).is_some_and(|r| r < inner_r))
    }

    /// Boundary probe points on both sides of this bent tube's walls and caps.
    pub fn points(&self, step: f64) -> Vec<V3> {
        self.own_points(self.cached_pieces(), step)
    }

    /// Rebuild the exact smooth centerline pieces from `(along, bend)`, matching Partdown's
    /// `tube(along: ..., bend: ...)` semantics.
    fn centerline(&self) -> Result<Vec<CenterPiece>, String> {
        let n = self.along.len();
        if !(2..=256).contains(&n) {
            return Err("a tube path needs 2 to 256 stations".into());
        }
        let mut dirs = Vec::with_capacity(n - 1);
        let mut lens = Vec::with_capacity(n - 1);
        for w in self.along.windows(2) {
            let d = sub(w[1], w[0]);
            let l = norm(d);
            if l <= JOIN {
                return Err("two tube stations coincide".into());
            }
            dirs.push(scale(d, 1. / l));
            lens.push(l);
        }
        let mut setbacks = vec![0.; n];
        let mut turns = vec![0.; n];
        for j in 1..n - 1 {
            let c = dot(dirs[j - 1], dirs[j]).clamp(-1., 1.);
            let theta = c.acos();
            if theta < 1e-6 {
                continue;
            }
            if theta > PI - 1e-4 {
                return Err("a tube path doubles back on itself".into());
            }
            turns[j] = theta;
            setbacks[j] = self.bend * (theta / 2.).tan();
        }
        let mut out = Vec::new();
        for i in 0..n - 1 {
            let rem = lens[i] - setbacks[i] - setbacks[i + 1];
            if rem < -1e-3 {
                return Err("a tube bend doesn't fit on its straight run".into());
            }
            if rem > 1e-9 {
                out.push(CenterPiece::Straight {
                    a: along(self.along[i], dirs[i], setbacks[i]),
                    dir: dirs[i],
                    len: rem,
                });
            }
            let j = i + 1;
            if j < n - 1 && turns[j] > 0. {
                let nvec =
                    unit(cross(dirs[j - 1], dirs[j])).ok_or("a tube bend plane is degenerate")?;
                let inward = cross(nvec, dirs[j - 1]);
                let t_in = along(self.along[j], dirs[j - 1], -setbacks[j]);
                let center = along(t_in, inward, self.bend);
                let ex = scale(inward, -1.);
                let ey = dirs[j - 1];
                out.push(CenterPiece::Arc {
                    center,
                    normal: nvec,
                    ex,
                    ey,
                    radius: self.bend,
                    sweep: turns[j],
                });
            }
        }
        if out.is_empty() {
            return Err("the tube has no length".into());
        }
        Ok(out)
    }

    fn holds_pieces(&self, pieces: &[CenterPiece], p: V3) -> bool {
        let outer_r = self.diameter / 2.;
        let inner_r = self.wall.map(|w| outer_r - w);
        pieces.iter().any(|piece| {
            piece_distance(piece, p).is_some_and(|r| r < outer_r && inner_r.is_none_or(|ir| r > ir))
        })
    }

    fn own_points(&self, pieces: &[CenterPiece], step: f64) -> Vec<V3> {
        let mut out = Vec::new();
        let outer_r = self.diameter / 2.;
        let mut radii = vec![outer_r];
        if let Some(w) = self.wall {
            radii.push(outer_r - w);
        }
        for piece in pieces {
            match *piece {
                CenterPiece::Straight { a, dir, len } => {
                    let (x, y) = crate::block::square_to(dir);
                    for frac in [0.1, 0.5, 0.9] {
                        let c = along(a, dir, frac * len);
                        for &r0 in &radii {
                            for side in [step, -step] {
                                let r = (r0 + side).max(0.);
                                for k in 0..6 {
                                    let (s, co) = (f64::from(k) * TAU / 6.).sin_cos();
                                    out.push(add(c, add(scale(x, r * co), scale(y, r * s))));
                                }
                            }
                        }
                    }
                }
                CenterPiece::Arc {
                    center,
                    normal,
                    ex,
                    ey,
                    radius,
                    sweep,
                } => {
                    for frac in [0.2, 0.5, 0.8] {
                        let ang = frac * sweep;
                        let (sa, ca) = ang.sin_cos();
                        let radial = add(scale(ex, ca), scale(ey, sa));
                        let c = along(center, radial, radius);
                        for &r0 in &radii {
                            for side in [step, -step] {
                                let r = (r0 + side).max(0.);
                                for k in 0..6 {
                                    let (s, co) = (f64::from(k) * TAU / 6.).sin_cos();
                                    out.push(add(
                                        c,
                                        add(scale(radial, r * co), scale(normal, r * s)),
                                    ));
                                }
                            }
                        }
                    }
                }
            }
        }
        // Sample both flat end caps on both sides.
        let cap_r = match self.wall {
            Some(w) => outer_r - w / 2.,
            None => outer_r / 2.,
        };
        if let Some(first) = pieces.first() {
            let (pt, dir) = piece_end(first, false);
            let (x, y) = crate::block::square_to(dir);
            for side in [step, -step] {
                let c = along(pt, dir, side);
                for k in 0..4 {
                    let (s, co) = (f64::from(k) * FRAC_PI_2).sin_cos();
                    out.push(add(c, add(scale(x, cap_r * co), scale(y, cap_r * s))));
                }
            }
        }
        if let Some(last) = pieces.last() {
            let (pt, dir) = piece_end(last, true);
            let (x, y) = crate::block::square_to(dir);
            for side in [step, -step] {
                let c = along(pt, dir, side);
                for k in 0..4 {
                    let (s, co) = (f64::from(k) * FRAC_PI_2).sin_cos();
                    out.push(add(c, add(scale(x, cap_r * co), scale(y, cap_r * s))));
                }
            }
        }
        out
    }
}

fn piece_end(piece: &CenterPiece, at_end: bool) -> (V3, V3) {
    match *piece {
        CenterPiece::Straight { a, dir, len } => {
            if at_end {
                (along(a, dir, len), dir)
            } else {
                (a, dir)
            }
        }
        CenterPiece::Arc {
            center,
            ex,
            ey,
            radius,
            sweep,
            ..
        } => {
            let ang = if at_end { sweep } else { 0. };
            let (sa, ca) = ang.sin_cos();
            let radial = add(scale(ex, ca), scale(ey, sa));
            let tan = add(scale(ex, -sa), scale(ey, ca));
            (along(center, radial, radius), tan)
        }
    }
}

#[derive(Clone, Debug)]
struct ChainSeg {
    faces: BTreeSet<usize>,
    a: V3,
    b: V3,
    tan_a: V3,
    tan_b: V3,
    arc: Option<ArcMeta>,
}

#[derive(Clone, Debug)]
struct ArcMeta {
    center: V3,
    ex: V3,
    ey: V3,
    radius: f64,
    theta_a: f64,
    sweep: f64,
}

impl ChainSeg {
    fn flipped(mut self) -> Self {
        std::mem::swap(&mut self.a, &mut self.b);
        let (ta, tb) = (scale(self.tan_b, -1.), scale(self.tan_a, -1.));
        self.tan_a = ta;
        self.tan_b = tb;
        if let Some(arc) = &mut self.arc {
            arc.theta_a += arc.sweep;
            arc.sweep = -arc.sweep;
        }
        self
    }
}

fn dist3(a: V3, b: V3) -> f64 {
    norm(sub(a, b))
}

fn clean_coord(v: f64) -> f64 {
    let t = tidy(v);
    if (v - t).abs() < 1e-9 { t } else { round10(v) }
}

/// Plan a single-solid bent rod or hollow tube, returning the plan and verified point count.
pub fn plan(solid: &Solid) -> Result<(Tube, usize), String> {
    if solid.part.solids.len() != 1 {
        return Err("it isn't one solid".into());
    }
    let mut caps = Vec::new();
    let mut cyls = Vec::new();
    let mut tori = Vec::new();
    let mut radii: Vec<f64> = Vec::new();
    let mut bend: Option<f64> = None;

    for (f, face) in solid.part.faces.iter().enumerate() {
        match &face.surface {
            Surface::Plane { .. } => caps.push(f),
            Surface::Cylinder { radius, .. } => {
                cyls.push((f, *radius));
                if !radii.iter().any(|r| (*r - *radius).abs() < JOIN) {
                    radii.push(*radius);
                }
            }
            Surface::Torus { major, minor, .. } => {
                tori.push((f, *major, *minor));
                if !radii.iter().any(|r| (*r - *minor).abs() < JOIN) {
                    radii.push(*minor);
                }
                match bend {
                    None => bend = Some(*major),
                    Some(b) if (b - *major).abs() < JOIN => {}
                    Some(_) => return Err("it has more than one bend radius".into()),
                }
            }
            _ => return Err("it isn't a bent tube".into()),
        }
    }
    let Some(bend_r) = bend else {
        return Err("it has no bends".into());
    };
    let cap_groups = group_caps(solid, &caps);
    if cap_groups.len() != 2 {
        return Err("a bent tube must have two flat ends".into());
    }
    radii.sort_by(f64::total_cmp);
    let (inner_r, outer_r) = match radii[..] {
        [r] => (None, r),
        [a, b] if b - a > JOIN => (Some(a), b),
        _ => return Err("it doesn't have a constant tube cross-section".into()),
    };
    let bend_tidy = tidy(bend_r);
    if bend_tidy <= outer_r + JOIN {
        return Err("its bend radius isn't larger than its tube radius".into());
    }
    // Check that unsplit caps have the right loop count (1 for solid, 2 for hollow).
    let want_loops = if inner_r.is_some() { 2 } else { 1 };
    if cap_groups.iter().any(|g| {
        g.len() == 1
            && g.first()
                .is_some_and(|&c| solid.part.faces[c].loops.len() != want_loops)
    }) {
        return Err("its end caps don't match the tube section".into());
    }

    let outer_cyls: Vec<usize> = cyls
        .iter()
        .filter(|(_, r)| (*r - outer_r).abs() < JOIN)
        .map(|(f, _)| *f)
        .collect();
    let outer_tori: Vec<usize> = tori
        .iter()
        .filter(|(_, _, minor)| (*minor - outer_r).abs() < JOIN)
        .map(|(f, _, _)| *f)
        .collect();
    if outer_tori.is_empty() {
        return Err("it has no outer bends".into());
    }

    // Group congruent connected outer cylinders and tori into segments (handles seam-split faces).
    let mut segs = Vec::new();
    for group in group_cylinders(solid, &outer_cyls) {
        segs.push(extract_cylinder_seg(solid, group)?);
    }
    for group in group_tori(solid, &outer_tori) {
        segs.push(extract_torus_seg(solid, group, bend_tidy)?);
    }

    // Match an end cap against a specific segment endpoint using their shared outer rim edge(s),
    // so a 180° bend whose two endpoints are coplanar with a cap still picks the true cap end.
    let cap_hits_end = |cap_group: &BTreeSet<usize>, seg: &ChainSeg, pt: V3, tan: V3| -> bool {
        let Some(&seed) = cap_group.first() else {
            return false;
        };
        let Surface::Plane { frame } = &solid.part.faces[seed].surface else {
            return false;
        };
        if dot(frame.z, tan).abs() <= 1. - 1e-4 || dot(sub(pt, frame.origin), frame.z).abs() >= JOIN
        {
            return false;
        }
        cap_group.iter().any(|&c| {
            seg.faces.iter().any(|&f| {
                solid.shared_edges(c, f).into_iter().any(|e| {
                    let edge = &solid.part.edges[e];
                    dot(sub(edge.start, pt), tan).abs() < JOIN
                        && (dist3(edge.start, pt) - outer_r).abs() < 1e-2
                })
            })
        })
    };
    let cap_match = |cap_group: &BTreeSet<usize>, seg: &ChainSeg| -> Option<bool> {
        if cap_hits_end(cap_group, seg, seg.a, seg.tan_a) {
            Some(false)
        } else if cap_hits_end(cap_group, seg, seg.b, seg.tan_b) {
            Some(true)
        } else {
            None
        }
    };

    let mut remaining: Vec<ChainSeg> = segs;
    let start_pos = remaining
        .iter()
        .enumerate()
        .find_map(|(idx, s)| cap_match(&cap_groups[0], s).map(|flip| (idx, flip)))
        .ok_or("could not match the tube's start cap")?;
    let mut first = remaining.swap_remove(start_pos.0);
    if start_pos.1 {
        first = first.flipped();
    }
    let mut ordered = vec![first];

    while !remaining.is_empty() {
        let prev = ordered.last().unwrap();
        let next = remaining.iter().enumerate().find_map(|(idx, s)| {
            if dist3(prev.b, s.a) < 1e-2 && dot(prev.tan_b, s.tan_a) > 1. - 1e-3 {
                Some((idx, false))
            } else if dist3(prev.b, s.b) < 1e-2 && dot(prev.tan_b, scale(s.tan_b, -1.)) > 1. - 1e-3
            {
                Some((idx, true))
            } else {
                None
            }
        });
        let Some((idx, flip)) = next else {
            return Err("the tube segments don't form one smooth chain".into());
        };
        let mut seg = remaining.swap_remove(idx);
        if flip {
            seg = seg.flipped();
        }
        ordered.push(seg);
    }

    // Verify the final segment ends cleanly on the second cap.
    let last = ordered.last().unwrap();
    if !cap_hits_end(&cap_groups[1], last, last.b, last.tan_b) {
        return Err("the tube chain doesn't terminate on its end cap".into());
    }

    // Reconstruct polyline stations from the smooth chain of straights and arcs.
    let stations = stations_from_chain(&ordered)?;
    let tube = Tube::new(
        stations,
        tidy(2. * outer_r),
        inner_r.map(|ir| tidy(outer_r - ir)),
        bend_tidy,
    );
    let pieces = tube.centerline()?;
    let points = verify(solid, &tube, &pieces)?;
    Ok((tube, points))
}

fn stations_from_chain(ordered: &[ChainSeg]) -> Result<Vec<V3>, String> {
    if ordered.is_empty() {
        return Err("empty tube chain".into());
    }
    let mut stations = Vec::new();
    stations.push(ordered[0].a.map(clean_coord));
    for seg in ordered {
        let Some(arc) = &seg.arc else {
            continue;
        };
        let sweep_abs = arc.sweep.abs();
        if sweep_abs < 5. * PI / 6. {
            let setback = arc.radius * (sweep_abs / 2.).tan();
            let v = along(seg.a, seg.tan_a, setback);
            let v_check = along(seg.b, seg.tan_b, -setback);
            if dist3(v, v_check) > 5e-2 {
                return Err("a bend's tangents don't meet cleanly".into());
            }
            stations.push(v.map(clean_coord));
        } else {
            // Split >= 150° bends into equal <= 90° corners so tangents stay well-conditioned
            // and adjacent bend arcs meet cleanly.
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let splits = ((sweep_abs / FRAC_PI_2).ceil() as usize).max(2);
            let sub_sweep = arc.sweep / splits as f64;
            let sign = arc.sweep.signum();
            let setback = arc.radius * (sub_sweep.abs() / 2.).tan();
            for j in 0..splits {
                let th = arc.theta_a + j as f64 * sub_sweep;
                let (s, c) = th.sin_cos();
                let radial = add(scale(arc.ex, c), scale(arc.ey, s));
                let tan = scale(add(scale(arc.ex, -s), scale(arc.ey, c)), sign);
                let pt = along(arc.center, radial, arc.radius);
                stations.push(along(pt, tan, setback).map(clean_coord));
            }
        }
    }
    let end_pt = ordered.last().unwrap().b.map(clean_coord);
    if stations.last().is_none_or(|p| dist3(*p, end_pt) > JOIN) {
        stations.push(end_pt);
    }
    Ok(stations)
}

fn piece_distance(piece: &CenterPiece, p: V3) -> Option<f64> {
    match *piece {
        CenterPiece::Straight { a, dir, len } => {
            let rel = sub(p, a);
            let s = dot(rel, dir);
            if s < -1e-9 || s > len + 1e-9 {
                return None;
            }
            Some(norm(sub(rel, scale(dir, s))))
        }
        CenterPiece::Arc {
            center,
            normal,
            ex,
            ey,
            radius,
            sweep,
        } => {
            let rel = sub(p, center);
            let u = dot(rel, ex);
            let v = dot(rel, ey);
            let z = dot(rel, normal);
            let ang = v.atan2(u).rem_euclid(TAU);
            if ang > sweep + 1e-9 && ang < TAU - 1e-9 {
                return None;
            }
            Some((u.hypot(v) - radius).hypot(z))
        }
    }
}

fn largest_triangle_vertices_and_normal(solid: &Solid, f: usize) -> Option<([V3; 3], V3)> {
    let m = solid.meshes[f].as_ref()?;
    let big = (0..m.triangles.len())
        .max_by(|a, b| m.triangle_area(*a).total_cmp(&m.triangle_area(*b)))?;
    let verts = m.triangles[big].map(|i| m.points[i]);
    let n = unit(cross(sub(verts[1], verts[0]), sub(verts[2], verts[0])))?;
    Some((verts, n))
}

fn is_torus_outward(solid: &Solid, f: usize) -> Option<bool> {
    let Surface::Torus { frame, major, .. } = &solid.part.faces[f].surface else {
        return None;
    };
    // Evaluate radial vector at the exact triangle vertices (zero chordal sag) so slender
    // high-bend-radius tori never fall inside the major circle and flip sign.
    let (verts, n) = largest_triangle_vertices_and_normal(solid, f)?;
    let mut sum = 0.;
    let mut count = 0usize;
    for p in verts {
        let rel = sub(p, frame.origin);
        let u = dot(rel, frame.x);
        let v = dot(rel, frame.y);
        let len = u.hypot(v);
        if len <= JOIN {
            continue;
        }
        let spine = add(
            frame.origin,
            add(
                scale(frame.x, major * u / len),
                scale(frame.y, major * v / len),
            ),
        );
        sum += dot(sub(p, spine), n);
        count += 1;
    }
    (count > 0 && sum.abs() > 1e-12).then_some(sum > 0.)
}

fn is_cyl_outward(solid: &Solid, f: usize) -> Option<bool> {
    let Surface::Cylinder { frame, .. } = &solid.part.faces[f].surface else {
        return None;
    };
    let (verts, n) = largest_triangle_vertices_and_normal(solid, f)?;
    let mut sum = 0.;
    let mut count = 0usize;
    for p in verts {
        let rel = sub(p, frame.origin);
        let radial = sub(rel, scale(frame.z, dot(rel, frame.z)));
        if norm(radial) <= JOIN {
            continue;
        }
        sum += dot(radial, n);
        count += 1;
    }
    (count > 0 && sum.abs() > 1e-12).then_some(sum > 0.)
}

/// Plans a part built from one or more bent tubes (`tube(...)`) combined with axis-aligned
/// collars, caps, unions, valves, cuts, or drilled holes. Pure standalone single tubes are
/// left to `tube::plan` so they keep `Body::Tube`.
pub fn plan_block(
    found: &Recognised,
    solid: &Solid,
    checker: &Checker,
) -> Result<(Block, usize), String> {
    let mut outward_tori: Vec<(usize, f64, f64)> = Vec::new();
    let mut inward_tori: Vec<(usize, f64, f64)> = Vec::new();
    let mut outward_cyls: Vec<(usize, f64)> = Vec::new();
    let mut inward_cyls: Vec<(usize, f64)> = Vec::new();

    for (f, face) in solid.part.faces.iter().enumerate() {
        match &face.surface {
            Surface::Torus { major, minor, .. } if *major > *minor + JOIN => {
                match is_torus_outward(solid, f) {
                    Some(true) => outward_tori.push((f, *major, *minor)),
                    Some(false) => inward_tori.push((f, *major, *minor)),
                    None => {}
                }
            }
            Surface::Cylinder { radius, .. } => match is_cyl_outward(solid, f) {
                Some(true) => outward_cyls.push((f, *radius)),
                Some(false) => inward_cyls.push((f, *radius)),
                None => {}
            },
            _ => {}
        }
    }
    if outward_tori.is_empty() {
        return Err("it has no bent tubes".into());
    }

    // Distinct `(outer_r, bend_r)` tube families among outward bends.
    let mut families: Vec<(f64, f64)> = Vec::new();
    for &(_, major, minor) in &outward_tori {
        if !families
            .iter()
            .any(|&(r, b)| (r - minor).abs() < JOIN && (b - major).abs() < JOIN)
        {
            families.push((minor, major));
        }
    }

    // Pre-extract torus bend segments for every `(outer_r, bend_r)` family so cross-family
    // bend endpoints are known when checking coaxial straight gaps.
    let mut family_bends: Vec<(f64, f64, Vec<ChainSeg>)> = Vec::new();
    let mut all_bend_ends: Vec<(f64, V3, V3)> = Vec::new();
    for (outer_r, bend_r) in families {
        let bend_tidy = tidy(bend_r);
        if bend_tidy <= outer_r + JOIN {
            continue;
        }
        let fam_tori: Vec<usize> = outward_tori
            .iter()
            .filter(|&&(_, maj, min)| (min - outer_r).abs() < JOIN && (maj - bend_r).abs() < JOIN)
            .map(|&(f, _, _)| f)
            .collect();
        // Group congruent tori geometrically first (unifying seam-split or collar-split bends),
        // falling back to connected topological components when two separate bends share a circle.
        let mut torus_segs: Vec<ChainSeg> = Vec::new();
        for geom_group in group_tori_geom(solid, &fam_tori) {
            if let Ok(seg) = extract_torus_seg(solid, geom_group.clone(), bend_tidy) {
                torus_segs.push(seg);
            } else {
                let geom_vec: Vec<usize> = geom_group.iter().copied().collect();
                for topo_group in group_tori(solid, &geom_vec) {
                    if let Ok(seg) = extract_torus_seg(solid, topo_group, bend_tidy) {
                        torus_segs.push(seg);
                    }
                }
            }
        }
        if torus_segs.is_empty() {
            continue;
        }
        for ts in &torus_segs {
            all_bend_ends.push((outer_r, ts.a, scale(ts.tan_a, -1.)));
            all_bend_ends.push((outer_r, ts.b, ts.tan_b));
        }
        family_bends.push((outer_r, bend_tidy, torus_segs));
    }

    let mut tubes: Vec<Tube> = Vec::new();
    let mut explained: BTreeSet<usize> = BTreeSet::new();

    for (outer_r, bend_tidy, torus_segs) in family_bends {
        let fam_cyls: Vec<usize> = outward_cyls
            .iter()
            .filter(|&&(f, r)| !explained.contains(&f) && (r - outer_r).abs() < JOIN)
            .map(|&(f, _)| f)
            .collect();
        let bend_ends: Vec<(V3, V3)> = all_bend_ends
            .iter()
            .filter(|&&(r, _, _)| (r - outer_r).abs() < JOIN)
            .map(|&(_, pt, tan)| (pt, tan))
            .collect();

        // Extract coaxial cylinder runs: bridge across collars/cuffs ONLY when neither facing
        // endpoint meets a torus bend AND solid material actually occupies the gap.
        let probe_r = (outer_r - (outer_r * 0.05).min(0.05)).max(outer_r * 0.5);
        let gap_is_solid = |origin: V3, dir: V3, gap_lo: f64, gap_hi: f64| -> bool {
            let mid = along(origin, dir, 0.5 * (gap_lo + gap_hi));
            let (u, v) = crate::block::square_to(dir);
            let probes = [
                along(mid, u, probe_r),
                along(mid, u, -probe_r),
                along(mid, v, probe_r),
                along(mid, v, -probe_r),
            ];
            probes
                .into_iter()
                .filter(|&p| checker.at(p) == Some(true))
                .count()
                >= 3
        };
        let cyl_segs = extract_coaxial_cyl_runs(solid, &fam_cyls, &bend_ends, gap_is_solid);

        // Chain each torus bend (and any smoothly tangent straight runs / adjacent bends)
        // into open smooth polylines.
        let mut all_segs: Vec<ChainSeg> = Vec::with_capacity(torus_segs.len() + cyl_segs.len());
        all_segs.extend(torus_segs);
        all_segs.extend(cyl_segs);
        let chains = chain_tube_segments(all_segs);

        for ordered in chains {
            if !ordered.iter().any(|s| s.arc.is_some()) {
                continue;
            }
            // Partdown's `tube(along: ...)` builds an open swept tube; skip closed loops so we
            // never emit degenerate coincident start/end caps or claim an internal seam.
            if dist3(ordered[0].a, ordered.last().unwrap().b) < 2e-2
                && dot(ordered[0].tan_a, ordered.last().unwrap().tan_b) > 1. - 1e-3
            {
                continue;
            }
            let Ok(stations) = stations_from_chain(&ordered) else {
                continue;
            };
            // Detect whether this chain is hollow by checking for concentric inward tori
            // overlapping every bend in `ordered`.
            let inner_r = detect_inner_radius(solid, &ordered, &inward_tori, outer_r);
            let tube = Tube::new(
                stations.into_iter().map(|p| p.map(tidy)).collect(),
                tidy(2. * outer_r),
                inner_r.map(|ir| tidy(outer_r - ir)),
                bend_tidy,
            );
            let Ok(pieces) = tube.centerline() else {
                continue;
            };
            let _ = tube.pieces.set(pieces);
            let pieces = tube.cached_pieces();
            let mut tube_walls = BTreeSet::new();
            for seg in &ordered {
                tube_walls.extend(seg.faces.iter().copied());
                explained.extend(seg.faces.iter().copied());
            }
            if let Some(ir) = inner_r {
                claim_inner_tube_faces(
                    solid,
                    pieces,
                    ir,
                    &inward_cyls,
                    &inward_tori,
                    &mut tube_walls,
                    &mut explained,
                );
            }
            claim_bare_tube_caps(solid, pieces, outer_r, inner_r, &tube_walls, &mut explained);
            tubes.push(tube);
        }
    }

    if tubes.is_empty() {
        return Err("no bent tube chains could be reconstructed".into());
    }

    let turned = turned_on_tubes(solid, &tubes, &mut explained);

    let mut base_claimed = BTreeSet::new();
    let mut holes = Vec::new();
    for h in &found.holes {
        if h.faces.iter().any(|f| explained.contains(f)) {
            continue;
        }
        if let Some(d) = drilled(h, solid) {
            base_claimed.extend(h.faces.iter().copied());
            holes.push(d);
        }
    }
    claim_steps(solid, &mut base_claimed);
    let rest: BTreeSet<usize> = (0..solid.part.faces.len())
        .filter(|f| !explained.contains(f) && !base_claimed.contains(f))
        .collect();

    // Leave pure standalone single tubes to `tube::plan` so they keep `Body::Tube`.
    if rest.is_empty() && holes.is_empty() && tubes.len() == 1 && turned.is_empty() {
        return Err("pure standalone tube belongs to tube::plan".into());
    }

    let mut block = Block {
        solids: Vec::new(),
        lofts: Vec::new(),
        tubes,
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
        turned,
        holes: Vec::new(),
        lo: solid.lo,
        hi: solid.hi,
    };
    side_openings(
        found,
        solid,
        None,
        &rest,
        &base_claimed,
        (solid.lo, solid.hi),
        &holes,
        checker,
        &mut block,
    )?;
    checker.finish(block)
}

/// The turned shapes that the tubes run into or carry, as the moulded body between
/// the leads of a resistor or the rounded tip of a pin, whose faces are added to `explained`.
fn turned_on_tubes(solid: &Solid, tubes: &[Tube], explained: &mut BTreeSet<usize>) -> Vec<Turned> {
    // Every axis that a tube lies along, and how thick the tubes are that come in along it.
    let mut axes: Vec<(Axis, P2, Vec<f64>)> = Vec::new();
    for tube in tubes {
        // One may run straight through a body, and be bent on either side of it.
        let straight = tube.cached_pieces().iter().filter_map(|p| match p {
            CenterPiece::Straight { a, dir, .. } => Some((*a, *dir)),
            CenterPiece::Arc { .. } => None,
        });
        let last = tube.cached_pieces().last().map(|p| piece_end(p, true));
        let first = tube.cached_pieces().first().map(|p| piece_end(p, false));
        for (at, dir) in first.into_iter().chain(straight).chain(last) {
            let Some(axis) = [Axis::X, Axis::Y, Axis::Z]
                .into_iter()
                .find(|a| dir[a.index()].abs() > 1. - 1e-9)
            else {
                continue;
            };
            let (centre, r) = (flatten(axis, at), tube.diameter / 2.);
            match axes
                .iter_mut()
                .find(|(a, c, _)| *a == axis && dist(*c, centre) < JOIN)
            {
                Some((_, _, leads)) => leads.push(r),
                None => axes.push((axis, centre, vec![r])),
            }
        }
    }
    let mut out = Vec::new();
    for (axis, centre, leads) in axes {
        if let Some((turned, faces)) = revolved_stock(solid, axis, centre, explained, &leads) {
            explained.extend(faces);
            out.extend(turned);
        }
    }
    out
}

fn extract_coaxial_cyl_runs(
    solid: &Solid,
    faces: &[usize],
    bend_ends: &[(V3, V3)],
    gap_is_solid: impl Fn(V3, V3, f64, f64) -> bool,
) -> Vec<ChainSeg> {
    let at_bend = |pt: V3, dir: V3| -> bool {
        bend_ends
            .iter()
            .any(|&(bp, btan)| dist3(pt, bp) < 2e-2 && dot(dir, btan).abs() > 1. - 1e-3)
    };
    let mut out = Vec::new();
    for geom_group in group_cylinders_geom(solid, faces) {
        let geom_vec: Vec<usize> = geom_group.iter().copied().collect();
        let topo_groups = group_cylinders(solid, &geom_vec);
        let Some(&seed) = geom_group.first() else {
            continue;
        };
        let Surface::Cylinder { frame, .. } = &solid.part.faces[seed].surface else {
            continue;
        };
        let (origin, dir) = (frame.origin, frame.z);
        let mut pieces: Vec<(f64, f64, BTreeSet<usize>)> = Vec::new();
        for tg in topo_groups {
            let (mut s_min, mut s_max) = (f64::INFINITY, f64::NEG_INFINITY);
            for &f in &tg {
                for &(e, _) in solid.part.faces[f].loops.iter().flat_map(|l| &l.edges) {
                    let edge = &solid.part.edges[e];
                    for p in std::iter::once(&edge.start)
                        .chain(std::iter::once(&edge.end))
                        .chain(&edge.samples)
                    {
                        let s = dot(sub(*p, origin), dir);
                        s_min = s_min.min(s);
                        s_max = s_max.max(s);
                    }
                }
            }
            if s_min.is_finite() && s_max.is_finite() && s_max - s_min > JOIN {
                pieces.push((s_min, s_max, tg));
            }
        }
        pieces.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut merged: Vec<(f64, f64, BTreeSet<usize>)> = Vec::new();
        for (lo, hi, fs) in pieces {
            if let Some(last) = merged.last_mut() {
                let touching = lo <= last.1 + 2e-2;
                let blocked_by_bend = at_bend(along(origin, dir, last.1), dir)
                    || at_bend(along(origin, dir, lo), dir);
                if touching || (!blocked_by_bend && gap_is_solid(origin, dir, last.1, lo)) {
                    last.1 = last.1.max(hi);
                    last.2.extend(fs);
                    continue;
                }
            }
            merged.push((lo, hi, fs));
        }
        for (s_min, s_max, fs) in merged {
            if s_max - s_min > JOIN {
                out.push(ChainSeg {
                    faces: fs,
                    a: along(origin, dir, s_min),
                    b: along(origin, dir, s_max),
                    tan_a: dir,
                    tan_b: dir,
                    arc: None,
                });
            }
        }
    }
    out
}

fn group_cylinders_geom(solid: &Solid, faces: &[usize]) -> Vec<BTreeSet<usize>> {
    let mut groups: Vec<(V3, V3, BTreeSet<usize>)> = Vec::new();
    for &f in faces {
        let Surface::Cylinder { frame, .. } = &solid.part.faces[f].surface else {
            continue;
        };
        if let Some(g) = groups.iter_mut().find(|(org, z, _)| {
            dot(*z, frame.z).abs() > 1. - 1e-6 && {
                let d = sub(frame.origin, *org);
                norm(sub(d, scale(*z, dot(d, *z)))) < JOIN
            }
        }) {
            g.2.insert(f);
        } else {
            groups.push((frame.origin, frame.z, BTreeSet::from([f])));
        }
    }
    groups.into_iter().map(|(_, _, fs)| fs).collect()
}

fn group_tori_geom(solid: &Solid, faces: &[usize]) -> Vec<BTreeSet<usize>> {
    let mut groups: Vec<(V3, V3, BTreeSet<usize>)> = Vec::new();
    for &f in faces {
        let Surface::Torus { frame, .. } = &solid.part.faces[f].surface else {
            continue;
        };
        if let Some(g) = groups.iter_mut().find(|(org, z, _)| {
            dist3(*org, frame.origin) < JOIN && dot(*z, frame.z).abs() > 1. - 1e-6
        }) {
            g.2.insert(f);
        } else {
            groups.push((frame.origin, frame.z, BTreeSet::from([f])));
        }
    }
    groups.into_iter().map(|(_, _, fs)| fs).collect()
}

fn chain_tube_segments(segs: Vec<ChainSeg>) -> Vec<Vec<ChainSeg>> {
    let connects = |p: V3, tan_p: V3, q: V3, tan_q: V3| -> bool {
        dist3(p, q) < 2e-2 && dot(tan_p, tan_q) > 1. - 1e-3
    };
    let mut used = vec![false; segs.len()];
    let mut chains = Vec::new();
    for seed in 0..segs.len() {
        if used[seed] || segs[seed].arc.is_none() {
            continue;
        }
        used[seed] = true;
        let mut chain = vec![segs[seed].clone()];
        // Extend forward from the tail (`chain.last().b`).
        loop {
            let tail = chain.last().unwrap();
            let next = (0..segs.len()).find_map(|k| {
                if used[k] {
                    return None;
                }
                let s = &segs[k];
                if connects(tail.b, tail.tan_b, s.a, s.tan_a) {
                    Some((k, false))
                } else if connects(tail.b, tail.tan_b, s.b, scale(s.tan_b, -1.)) {
                    Some((k, true))
                } else {
                    None
                }
            });
            let Some((k, flip)) = next else {
                break;
            };
            used[k] = true;
            let s = if flip {
                segs[k].clone().flipped()
            } else {
                segs[k].clone()
            };
            chain.push(s);
        }
        // Extend backward from the head (`chain[0].a`).
        loop {
            let head = &chain[0];
            let prev = (0..segs.len()).find_map(|k| {
                if used[k] {
                    return None;
                }
                let s = &segs[k];
                if connects(s.b, s.tan_b, head.a, head.tan_a) {
                    Some((k, false))
                } else if connects(s.a, scale(s.tan_a, -1.), head.a, head.tan_a) {
                    Some((k, true))
                } else {
                    None
                }
            });
            let Some((k, flip)) = prev else {
                break;
            };
            used[k] = true;
            let s = if flip {
                segs[k].clone().flipped()
            } else {
                segs[k].clone()
            };
            chain.insert(0, s);
        }
        chains.push(chain);
    }
    chains
}

/// Whether a torus face's vertices/samples overlap (`require_all == false`) or lie wholly
/// within (`require_all == true`) the positive sweep `[0, sweep]` measured CCW from `ex` to `ey`.
fn torus_face_in_arc(
    solid: &Solid,
    f: usize,
    frame: (V3, V3, V3),
    radius: f64,
    sweep: f64,
    require_all: bool,
) -> bool {
    let (center, ex, ey) = frame;
    let tol = (2e-2 / radius.max(JOIN)).max(1e-2);
    let mut saw_any = false;
    let mut any_inside = false;
    let check_pt = |p: V3| -> Option<bool> {
        let rel = sub(p, center);
        let u = dot(rel, ex);
        let v = dot(rel, ey);
        if u.hypot(v) <= JOIN {
            return None;
        }
        let ang = v.atan2(u).rem_euclid(TAU);
        let inside = if require_all {
            ang <= sweep + tol || ang >= TAU - tol
        } else {
            ang > tol && ang < sweep - tol
        };
        Some(inside)
    };
    if let Some(mesh) = &solid.meshes[f] {
        for &p in &mesh.points {
            if let Some(in_arc) = check_pt(p) {
                saw_any = true;
                if in_arc {
                    any_inside = true;
                } else if require_all {
                    return false;
                }
            }
        }
    }
    for &(e, _) in solid.part.faces[f].loops.iter().flat_map(|l| &l.edges) {
        let edge = &solid.part.edges[e];
        for &p in std::iter::once(&edge.start)
            .chain(std::iter::once(&edge.end))
            .chain(&edge.samples)
        {
            if let Some(in_arc) = check_pt(p) {
                saw_any = true;
                if in_arc {
                    any_inside = true;
                } else if require_all {
                    return false;
                }
            }
        }
    }
    saw_any && any_inside
}

fn detect_inner_radius(
    solid: &Solid,
    ordered: &[ChainSeg],
    inward_tori: &[(usize, f64, f64)],
    outer_r: f64,
) -> Option<f64> {
    let mut found_inner: Option<f64> = None;
    for seg in ordered {
        let Some(arc) = &seg.arc else {
            continue;
        };
        let (sa, ca) = arc.theta_a.sin_cos();
        let start_ex = add(scale(arc.ex, ca), scale(arc.ey, sa));
        let sweep_ey = scale(
            add(scale(arc.ex, -sa), scale(arc.ey, ca)),
            arc.sweep.signum(),
        );
        let sweep_abs = arc.sweep.abs();
        let n = cross(arc.ex, arc.ey);
        let matching = inward_tori.iter().find_map(|&(f, maj, min)| {
            let Surface::Torus { frame, .. } = &solid.part.faces[f].surface else {
                return None;
            };
            (min < outer_r - JOIN
                && (maj - arc.radius).abs() < JOIN
                && dist3(frame.origin, arc.center) < JOIN
                && dot(frame.z, n).abs() > 1. - 1e-6
                && torus_face_in_arc(
                    solid,
                    f,
                    (arc.center, start_ex, sweep_ey),
                    arc.radius,
                    sweep_abs,
                    false,
                ))
            .then_some(min)
        })?;
        match found_inner {
            None => found_inner = Some(matching),
            Some(prev) if (prev - matching).abs() < JOIN => {}
            Some(_) => return None,
        }
    }
    found_inner
}

fn claim_inner_tube_faces(
    solid: &Solid,
    pieces: &[CenterPiece],
    inner_r: f64,
    inward_cyls: &[(usize, f64)],
    inward_tori: &[(usize, f64, f64)],
    tube_walls: &mut BTreeSet<usize>,
    explained: &mut BTreeSet<usize>,
) {
    for &(f, r) in inward_cyls {
        if (r - inner_r).abs() >= JOIN {
            continue;
        }
        let Surface::Cylinder { frame, .. } = &solid.part.faces[f].surface else {
            continue;
        };
        let matches_piece = pieces.iter().any(|p| match *p {
            CenterPiece::Straight { a, dir, len } => {
                if dot(frame.z, dir).abs() <= 1. - 1e-6 {
                    return false;
                }
                let d = sub(frame.origin, a);
                if norm(sub(d, scale(dir, dot(d, dir)))) >= JOIN {
                    return false;
                }
                let (mut s_lo, mut s_hi) = (f64::INFINITY, f64::NEG_INFINITY);
                for &(e, _) in solid.part.faces[f].loops.iter().flat_map(|l| &l.edges) {
                    let edge = &solid.part.edges[e];
                    for pt in std::iter::once(&edge.start)
                        .chain(std::iter::once(&edge.end))
                        .chain(&edge.samples)
                    {
                        let s = dot(sub(*pt, a), dir);
                        s_lo = s_lo.min(s);
                        s_hi = s_hi.max(s);
                    }
                }
                s_lo.is_finite() && s_lo >= -2e-2 && s_hi <= len + 2e-2
            }
            _ => false,
        });
        if matches_piece {
            tube_walls.insert(f);
            explained.insert(f);
        }
    }
    for &(f, maj, min) in inward_tori {
        if (min - inner_r).abs() >= JOIN {
            continue;
        }
        let Surface::Torus { frame, .. } = &solid.part.faces[f].surface else {
            continue;
        };
        let matches_piece = pieces.iter().any(|p| match *p {
            CenterPiece::Arc {
                center,
                normal,
                ex,
                ey,
                radius,
                sweep,
            } => {
                (maj - radius).abs() < JOIN
                    && dist3(frame.origin, center) < JOIN
                    && dot(frame.z, normal).abs() > 1. - 1e-6
                    && torus_face_in_arc(solid, f, (center, ex, ey), radius, sweep, true)
            }
            _ => false,
        });
        if matches_piece {
            tube_walls.insert(f);
            explained.insert(f);
        }
    }
}

fn claim_bare_tube_caps(
    solid: &Solid,
    pieces: &[CenterPiece],
    outer_r: f64,
    inner_r: Option<f64>,
    tube_walls: &BTreeSet<usize>,
    explained: &mut BTreeSet<usize>,
) {
    let mut ends = Vec::new();
    if let Some(first) = pieces.first() {
        let (pt, tan) = piece_end(first, false);
        ends.push((pt, scale(tan, -1.)));
    }
    if let Some(last) = pieces.last() {
        let (pt, tan) = piece_end(last, true);
        ends.push((pt, tan));
    }
    for (f, face) in solid.part.faces.iter().enumerate() {
        let Surface::Plane { frame } = &face.surface else {
            continue;
        };
        let Some((_, fn_out)) = solid.outward(f) else {
            continue;
        };
        let touches_wall = solid.neighbours(f).iter().any(|n| tube_walls.contains(n));
        if !touches_wall {
            continue;
        }
        let is_bare_cap = ends.iter().any(|&(pt, out_dir)| {
            if dot(fn_out, out_dir) <= 1. - 1e-3
                || dot(sub(pt, frame.origin), frame.z).abs() >= JOIN
            {
                return false;
            }
            let (mut r_min, mut r_max) = (f64::INFINITY, 0.0_f64);
            for &(e, _) in face.loops.iter().flat_map(|l| &l.edges) {
                let edge = &solid.part.edges[e];
                for p in std::iter::once(&edge.start)
                    .chain(std::iter::once(&edge.end))
                    .chain(&edge.samples)
                {
                    let r = dist3(*p, pt);
                    r_min = r_min.min(r);
                    r_max = r_max.max(r);
                }
            }
            if !r_min.is_finite() || r_max > outer_r + 5e-3 {
                return false;
            }
            if let Some(ir) = inner_r {
                // Reject solid end plugs covering the bore (`r_min < ir`) or outer-only rings
                // lacking an inner bore boundary (`r_min > ir + 1e-2`).
                if r_min < ir - 5e-3 || r_min > ir + 1e-2 {
                    return false;
                }
            }
            true
        });
        if is_bare_cap {
            explained.insert(f);
        }
    }
}

fn group_caps(solid: &Solid, faces: &[usize]) -> Vec<BTreeSet<usize>> {
    let mut left: BTreeSet<usize> = faces.iter().copied().collect();
    let mut out = Vec::new();
    while let Some(seed) = left.pop_first() {
        let Surface::Plane { frame: f0 } = &solid.part.faces[seed].surface else {
            continue;
        };
        let mut group = BTreeSet::from([seed]);
        let mut todo = vec![seed];
        while let Some(f) = todo.pop() {
            for n in solid.neighbours(f) {
                if !left.contains(&n) {
                    continue;
                }
                let Surface::Plane { frame: fn_ } = &solid.part.faces[n].surface else {
                    continue;
                };
                if dot(f0.z, fn_.z).abs() > 1. - 1e-6
                    && dot(sub(fn_.origin, f0.origin), f0.z).abs() < JOIN
                {
                    left.remove(&n);
                    group.insert(n);
                    todo.push(n);
                }
            }
        }
        out.push(group);
    }
    out
}

fn group_cylinders(solid: &Solid, faces: &[usize]) -> Vec<BTreeSet<usize>> {
    let mut left: BTreeSet<usize> = faces.iter().copied().collect();
    let mut out = Vec::new();
    while let Some(seed) = left.pop_first() {
        let Surface::Cylinder { frame: f0, .. } = &solid.part.faces[seed].surface else {
            continue;
        };
        let mut group = BTreeSet::from([seed]);
        let mut todo = vec![seed];
        while let Some(f) = todo.pop() {
            for n in solid.neighbours(f) {
                if !left.contains(&n) {
                    continue;
                }
                let Surface::Cylinder { frame: fn_, .. } = &solid.part.faces[n].surface else {
                    continue;
                };
                let parallel = dot(f0.z, fn_.z).abs() > 1. - 1e-6;
                let d = sub(fn_.origin, f0.origin);
                let coaxial = norm(sub(d, scale(f0.z, dot(d, f0.z)))) < JOIN;
                if parallel && coaxial {
                    left.remove(&n);
                    group.insert(n);
                    todo.push(n);
                }
            }
        }
        out.push(group);
    }
    out
}

fn group_tori(solid: &Solid, faces: &[usize]) -> Vec<BTreeSet<usize>> {
    let mut left: BTreeSet<usize> = faces.iter().copied().collect();
    let mut out = Vec::new();
    while let Some(seed) = left.pop_first() {
        let Surface::Torus { frame: f0, .. } = &solid.part.faces[seed].surface else {
            continue;
        };
        let mut group = BTreeSet::from([seed]);
        let mut todo = vec![seed];
        while let Some(f) = todo.pop() {
            for n in solid.neighbours(f) {
                if !left.contains(&n) {
                    continue;
                }
                let Surface::Torus { frame: fn_, .. } = &solid.part.faces[n].surface else {
                    continue;
                };
                if dist3(f0.origin, fn_.origin) < JOIN && dot(f0.z, fn_.z).abs() > 1. - 1e-6 {
                    left.remove(&n);
                    group.insert(n);
                    todo.push(n);
                }
            }
        }
        out.push(group);
    }
    out
}

fn extract_cylinder_seg(solid: &Solid, faces: BTreeSet<usize>) -> Result<ChainSeg, String> {
    let seed = *faces.first().ok_or("empty cylinder group")?;
    let Surface::Cylinder { frame, .. } = &solid.part.faces[seed].surface else {
        return Err("expected cylinder".into());
    };
    let (origin, dir) = (frame.origin, frame.z);
    let mut ends: Vec<f64> = Vec::new();
    for &f in &faces {
        for &(e, _) in solid.part.faces[f].loops.iter().flat_map(|l| &l.edges) {
            let shared_outside = solid.edge_faces(e).iter().any(|o| !faces.contains(o));
            if !shared_outside {
                continue;
            }
            let edge = &solid.part.edges[e];
            let s0 = dot(sub(edge.start, origin), dir);
            let ring = std::iter::once(edge.end)
                .chain(edge.samples.iter().copied())
                .all(|p| (dot(sub(p, origin), dir) - s0).abs() < JOIN);
            if ring && !ends.iter().any(|s| (*s - s0).abs() < JOIN) {
                ends.push(s0);
            }
        }
    }
    ends.sort_by(f64::total_cmp);
    let [s_min, s_max] = ends[..] else {
        return Err("a cylinder run doesn't have two flat ends".into());
    };
    if s_max - s_min <= JOIN {
        return Err("a cylinder run has zero length".into());
    }
    Ok(ChainSeg {
        faces,
        a: along(origin, dir, s_min),
        b: along(origin, dir, s_max),
        tan_a: dir,
        tan_b: dir,
        arc: None,
    })
}

/// Whether a torus group covers more than a half-circle around its minor cross-section,
/// distinguishing real bent tubes (typically 360°) from partial toroidal edge fillets (90°–180°).
fn is_full_minor_torus(solid: &Solid, faces: &BTreeSet<usize>) -> bool {
    let Some(&seed) = faces.first() else {
        return false;
    };
    let Surface::Torus { frame, major, .. } = &solid.part.faces[seed].surface else {
        return false;
    };
    let mut phis: Vec<f64> = Vec::new();
    let mut push_pt = |p: V3| {
        let rel = sub(p, frame.origin);
        let u = dot(rel, frame.x);
        let v = dot(rel, frame.y);
        let z = dot(rel, frame.z);
        let dr = u.hypot(v) - major;
        if dr.hypot(z) > JOIN {
            phis.push(z.atan2(dr).rem_euclid(TAU));
        }
    };
    for &f in faces {
        if let Some(mesh) = &solid.meshes[f] {
            for &p in &mesh.points {
                push_pt(p);
            }
        }
        for &(e, _) in solid.part.faces[f].loops.iter().flat_map(|l| &l.edges) {
            let edge = &solid.part.edges[e];
            push_pt(edge.start);
            push_pt(edge.end);
            for &p in &edge.samples {
                push_pt(p);
            }
        }
    }
    if phis.len() < 3 {
        return false;
    }
    phis.sort_by(f64::total_cmp);
    let mut max_gap = TAU - phis[phis.len() - 1] + phis[0];
    for w in phis.windows(2) {
        max_gap = max_gap.max(w[1] - w[0]);
    }
    TAU - max_gap > PI + 0.1
}

fn extract_torus_seg(
    solid: &Solid,
    faces: BTreeSet<usize>,
    bend_r: f64,
) -> Result<ChainSeg, String> {
    if !is_full_minor_torus(solid, &faces) {
        return Err("torus face does not wrap a tube cross-section".into());
    }
    let seed = *faces.first().ok_or("empty torus group")?;
    let Surface::Torus { frame, .. } = &solid.part.faces[seed].surface else {
        return Err("expected torus".into());
    };
    let (center, ex, ey) = (frame.origin, frame.x, frame.y);
    let angle_of = |p: V3| -> Option<f64> {
        let rel = sub(p, center);
        let u = dot(rel, ex);
        let v = dot(rel, ey);
        (u.hypot(v) > JOIN).then(|| v.atan2(u).rem_euclid(TAU))
    };
    let angle_close = |a: f64, b: f64| {
        let d = (a - b).rem_euclid(TAU);
        d.min(TAU - d) < 1e-3
    };

    let mut end_angles: Vec<f64> = Vec::new();
    for &f in &faces {
        for &(e, _) in solid.part.faces[f].loops.iter().flat_map(|l| &l.edges) {
            let shared_outside = solid.edge_faces(e).iter().any(|o| !faces.contains(o));
            if !shared_outside {
                continue;
            }
            let edge = &solid.part.edges[e];
            let Some(a0) = angle_of(edge.start) else {
                continue;
            };
            let ring = std::iter::once(edge.end)
                .chain(edge.samples.iter().copied())
                .all(|p| angle_of(p).is_some_and(|a| angle_close(a, a0)));
            if ring && !end_angles.iter().any(|&a| angle_close(a, a0)) {
                end_angles.push(a0);
            }
        }
    }
    let [th_a, th_b] = end_angles[..] else {
        return Err("a torus bend doesn't have two clean cross-section ends".into());
    };
    let ccw_span = (th_b - th_a).rem_euclid(TAU);
    if ccw_span < 1e-3 || ccw_span > TAU - 1e-3 {
        return Err("a torus bend sweep is degenerate".into());
    }

    // Decide whether the torus sweeps CCW (th_a -> th_b) or CW (th_a -> th_b) from its mesh.
    let (mut in_ccw, mut in_cw) = (0usize, 0usize);
    for &f in &faces {
        let Some(mesh) = &solid.meshes[f] else {
            continue;
        };
        for tri in &mesh.triangles {
            let [p0, p1, p2] = tri.map(|i| mesh.points[i]);
            let mid: V3 = std::array::from_fn(|k| (p0[k] + p1[k] + p2[k]) / 3.);
            let Some(ang) = angle_of(mid) else {
                continue;
            };
            let d = (ang - th_a).rem_euclid(TAU);
            if d < 1e-3 || d > TAU - 1e-3 || (d - ccw_span).abs() < 1e-3 {
                continue;
            }
            if d < ccw_span {
                in_ccw += 1;
            } else {
                in_cw += 1;
            }
        }
    }
    let sweep = if in_ccw > 0 && in_cw == 0 {
        ccw_span
    } else if in_cw > 0 && in_ccw == 0 {
        ccw_span - TAU
    } else {
        return Err("a torus bend sweep direction is ambiguous".into());
    };

    let sign = sweep.signum();
    let pt_and_tan = |th: f64| {
        let (s, c) = th.sin_cos();
        let radial = add(scale(ex, c), scale(ey, s));
        let tan = scale(add(scale(ex, -s), scale(ey, c)), sign);
        (along(center, radial, bend_r), tan)
    };
    let (a, tan_a) = pt_and_tan(th_a);
    let (b, tan_b) = pt_and_tan(th_a + sweep);
    Ok(ChainSeg {
        faces,
        a,
        b,
        tan_a,
        tan_b,
        arc: Some(ArcMeta {
            center,
            ex,
            ey,
            radius: bend_r,
            theta_a: th_a,
            sweep,
        }),
    })
}

/// Verify the reconstructed tube against the original B-rep solid at sampled surface, interior,
/// and plan-boundary points.
fn verify(solid: &Solid, tube: &Tube, pieces: &[CenterPiece]) -> Result<usize, String> {
    solid.checkable()?;
    let classifier = Classifier::new(&solid.part);
    let size = norm(sub(solid.hi, solid.lo));
    let step = (size * 1e-4).clamp(2e-3, 0.05);
    let hair = (size * 1e-5).clamp(1e-5, 1e-3);
    let mut points = Vec::new();
    for m in solid.meshes.iter().flatten() {
        let n = m.triangles.len();
        for t in (0..n).step_by((n / 12).max(1)) {
            let [a, b, c] = m.triangles[t].map(|i| m.points[i]);
            let normal = cross(sub(b, a), sub(c, a));
            let l = norm(normal);
            if l < 1e-12 {
                continue;
            }
            let centre: V3 = std::array::from_fn(|i| (a[i] + b[i] + c[i]) / 3.);
            for d in [step, -step, 10. * step, -10. * step] {
                points.push(along(centre, scale(normal, 1. / l), d));
            }
        }
    }
    for i in 1..=4000u32 {
        let at = |a: f64| (0.5 + f64::from(i) * a).fract();
        let s = [
            at(0.819_172_513_396_164_4),
            at(0.671_043_606_703_789_3),
            at(0.549_700_477_901_970_3),
        ];
        points.push(std::array::from_fn(|k| {
            solid.lo[k] + s[k] * (solid.hi[k] - solid.lo[k])
        }));
    }
    points.extend(tube.own_points(pieces, step));

    let classify = |p: V3| -> Option<bool> {
        match classifier.classify(p) {
            State::In => Some(true),
            State::Out => Some(false),
            _ => None,
        }
    };

    let mut count = 0usize;
    let mut wrong = Vec::new();
    for p in points {
        let Some(inside) = classify(p) else {
            continue;
        };
        count += 1;
        if tube.holds_pieces(pieces, p) != inside {
            let near_face = (0..6).any(|k| {
                let mut q = p;
                q[k / 2] += if k % 2 == 0 { hair } else { -hair };
                classify(q).is_none_or(|orig| tube.holds_pieces(pieces, q) == orig)
            });
            if !near_face {
                wrong.push(p);
            }
        }
    }
    if count == 0 {
        return Err("could not classify any sample points on the tube".into());
    }
    match wrong.first() {
        None => Ok(count),
        Some(p) => Err(format!(
            "the tube plan is wrong at {} of {count} points, such as [{:.3}, {:.3}, {:.3}]",
            wrong.len(),
            p[0],
            p[1],
            p[2]
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tube_centerline_and_holds_for_90_degree_elbow_and_hollow_pipe() {
        let elbow = Tube::new(
            vec![[0., 0., 0.], [12., 0., 0.], [12., 10., 0.]],
            2.,
            None,
            3.,
        );
        let pieces = elbow.centerline().unwrap();
        assert_eq!(pieces.len(), 3);
        // Inside first straight run, inside 90° bend midpoint, inside second straight run.
        assert!(elbow.holds([5., 0., 0.]));
        let bend_mid = [9. + 3. * (PI / 4.).cos(), 3. - 3. * (PI / 4.).sin(), 0.];
        assert!(elbow.holds(bend_mid));
        assert!(elbow.holds([12., 7., 0.]));
        // Outside past flat start/end caps and at the sharp unbent corner [12, 0, 0].
        assert!(!elbow.holds([-0.1, 0., 0.]));
        assert!(!elbow.holds([12., 10.1, 0.]));
        assert!(!elbow.holds([12., 0., 0.]));

        // Hollow bent tube: bore center is empty, annular wall is solid.
        let hollow = Tube::new(
            vec![[0., 0., 0.], [20., 0., 0.], [20., 20., 0.]],
            8.,
            Some(1.5),
            6.,
        );
        assert!(!hollow.holds([5., 0., 0.])); // in bore (r=0 < 2.5)
        assert!(hollow.holds([5., 3.2, 0.])); // in wall (2.5 < r=3.2 < 4.0)
        assert!(!hollow.holds([5., 4.2, 0.])); // outside (r=4.2 > 4.0)
    }

    #[test]
    fn tube_handles_180_degree_u_bend_with_zero_middle_straight() {
        let u_bend = Tube::new(
            vec![[0., 0., 0.], [20., 0., 0.], [20., 20., 0.], [0., 20., 0.]],
            4.,
            None,
            10.,
        );
        let pieces = u_bend.centerline().unwrap();
        // Two straight runs + two tangent 90° arcs (zero-length middle segment omitted).
        assert_eq!(pieces.len(), 4);
        assert!(u_bend.holds([5., 0., 0.]));
        assert!(u_bend.holds([20., 10., 0.]));
        assert!(u_bend.holds([5., 20., 0.]));
        assert!(!u_bend.holds([10., 10., 0.]));
    }

    #[test]
    fn tube_centerline_rejects_invalid_paths_and_emits_clean_partdown() {
        let too_short = Tube::new(vec![[0., 0., 0.]], 2., None, 3.);
        assert!(too_short.centerline().is_err());

        let coincident = Tube::new(
            vec![[0., 0., 0.], [0., 0., 0.], [10., 0., 0.]],
            2.,
            None,
            3.,
        );
        assert!(coincident.centerline().is_err());

        let foldback = Tube::new(
            vec![[0., 0., 0.], [10., 0., 0.], [0., 0., 0.]],
            2.,
            None,
            3.,
        );
        assert!(foldback.centerline().is_err());

        let bend_too_big = Tube::new(
            vec![[0., 0., 0.], [4., 0., 0.], [4., 10., 0.]],
            2.,
            None,
            5.,
        );
        assert!(bend_too_big.centerline().is_err());

        let plan = crate::plan::Plan {
            name: "hollow_elbow".into(),
            source_sha256: String::new(),
            quiddity: "0.7.4".into(),
            body: crate::plan::Body::Tube(Tube::new(
                vec![[0., 0., 0.], [20., 0., 0.], [20., 15., 0.]],
                8.,
                Some(1.5),
                6.,
            )),
            threads: Vec::new(),
            check: crate::plan::Check::Points(100),
            outline_because: None,
        };
        let src = crate::emit::part(&plan);
        assert!(src.contains("param tube_d: length = 8"));
        assert!(src.contains("param tube_wall: length = 1.5"));
        assert!(src.contains("param tube_bend: length = 6"));
        assert!(src.contains(
            "body = tube(along: [[0, 0, 0], [20, 0, 0], [20, 15, 0]], d: tube_d, bend: tube_bend, wall: tube_wall)"
        ));

        // clean_coord snaps noise within 1e-9 to 6 decimals, preserving 10-decimal irrationals.
        assert_eq!(clean_coord(12.000_000_000_4), 12.0);
        let sq2 = 2.0_f64.sqrt();
        assert!((clean_coord(sq2) - sq2).abs() < 1e-10);
    }

    #[test]
    fn chain_tube_segments_chains_flipped_runs_and_skips_unattached_cylinders() {
        let bend_center = [10., 10., 0.];
        let bend = ChainSeg {
            faces: BTreeSet::from([1]),
            a: [10., 0., 0.],
            b: [20., 10., 0.],
            tan_a: [1., 0., 0.],
            tan_b: [0., 1., 0.],
            arc: Some(ArcMeta {
                center: bend_center,
                ex: [0., -1., 0.],
                ey: [1., 0., 0.],
                radius: 10.,
                theta_a: 0.,
                sweep: FRAC_PI_2,
            }),
        };
        // First straight run is supplied reversed (`[10,0,0] -> [0,0,0]`).
        let run1_rev = ChainSeg {
            faces: BTreeSet::from([0]),
            a: [10., 0., 0.],
            b: [0., 0., 0.],
            tan_a: [-1., 0., 0.],
            tan_b: [-1., 0., 0.],
            arc: None,
        };
        let run2 = ChainSeg {
            faces: BTreeSet::from([2]),
            a: [20., 10., 0.],
            b: [20., 30., 0.],
            tan_a: [0., 1., 0.],
            tan_b: [0., 1., 0.],
            arc: None,
        };
        // Unrelated floating cylinder must not seed a tube chain.
        let stray = ChainSeg {
            faces: BTreeSet::from([9]),
            a: [100., 0., 0.],
            b: [100., 50., 0.],
            tan_a: [0., 1., 0.],
            tan_b: [0., 1., 0.],
            arc: None,
        };
        let chains = chain_tube_segments(vec![run1_rev, bend, run2, stray]);
        assert_eq!(chains.len(), 1);
        assert_eq!(chains[0].len(), 3);
        let stations = stations_from_chain(&chains[0]).unwrap();
        assert_eq!(stations, vec![[0., 0., 0.], [20., 0., 0.], [20., 30., 0.]]);
        let tube = Tube::new(stations, 4., None, 10.);
        assert!(tube.holds([5., 0., 0.]));
        assert!(tube.holds([20., 20., 0.]));
        assert!(!tube.in_bore([5., 0., 0.]));
        assert!(!tube.points(0.1).is_empty());

        let hollow = Tube::new(
            vec![[0., 0., 0.], [20., 0., 0.], [20., 30., 0.]],
            10.,
            Some(2.),
            10.,
        );
        // Centerline (r = 0 < inner_r = 3) is in the bore, not in the wall.
        assert!(hollow.in_bore([5., 0., 0.]));
        assert!(!hollow.holds([5., 0., 0.]));
        // Tube wall (r = 4, between 3 and 5) is in the solid, not in the bore.
        assert!(hollow.holds([5., 4., 0.]));
        assert!(!hollow.in_bore([5., 4., 0.]));
        // Bend bore at 45° along the elbow (`center = [10, 10, 0]`, `R = 10`).
        let k = 10. * 0.5_f64.sqrt();
        assert!(hollow.in_bore([10. + k, 10. - k, 0.]));
        assert!(!hollow.holds([10. + k, 10. - k, 0.]));
        // Outside axial span is neither in bore nor held.
        assert!(!hollow.in_bore([-2., 0., 0.]));
    }

    #[test]
    fn is_full_minor_torus_and_slender_outward_check() {
        use quiddity::Part;
        use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Solid as BrepSolid};
        use quiddity::kernel::geom::{Curve, Frame, Surface};

        // Helper building a single torus patch over major `[0, pi/2]` and minor `[phi_lo, phi_hi]`.
        let make_torus_solid = |major: f64, minor: f64, phi_lo: f64, phi_hi: f64| -> Solid {
            let pt = |th: f64, phi: f64| -> V3 {
                let r = major + minor * phi.cos();
                [r * th.cos(), r * th.sin(), minor * phi.sin()]
            };
            let samples_major = |phi: f64, th0: f64, th1: f64| -> Vec<V3> {
                (0..=4)
                    .map(|i| pt(th0 + (th1 - th0) * f64::from(i) / 4., phi))
                    .collect()
            };
            let samples_minor = |th: f64, p0: f64, p1: f64| -> Vec<V3> {
                (0..=8)
                    .map(|i| pt(th, p0 + (p1 - p0) * f64::from(i) / 8.))
                    .collect()
            };
            let frame = Frame::new([0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
            let p00 = pt(0., phi_lo);
            let p10 = pt(FRAC_PI_2, phi_lo);
            let p11 = pt(FRAC_PI_2, phi_hi);
            let p01 = pt(0., phi_hi);
            let e0 = Edge::new(
                Curve::Line {
                    origin: p00,
                    dir: [0., 1., 0.],
                },
                p00,
                p10,
                (0, 1),
                true,
                samples_major(phi_lo, 0., FRAC_PI_2),
            );
            let e1 = Edge::new(
                Curve::Line {
                    origin: p10,
                    dir: [0., 0., 1.],
                },
                p10,
                p11,
                (1, 2),
                true,
                samples_minor(FRAC_PI_2, phi_lo, phi_hi),
            );
            let e2 = Edge::new(
                Curve::Line {
                    origin: p11,
                    dir: [0., -1., 0.],
                },
                p11,
                p01,
                (2, 3),
                true,
                samples_major(phi_hi, FRAC_PI_2, 0.),
            );
            let e3 = Edge::new(
                Curve::Line {
                    origin: p01,
                    dir: [0., 0., -1.],
                },
                p01,
                p00,
                (3, 0),
                true,
                samples_minor(0., phi_hi, phi_lo),
            );
            let face = Face::new(
                Surface::Torus {
                    frame,
                    major,
                    minor,
                },
                vec![BrepLoop::new(vec![
                    (0, true),
                    (1, true),
                    (2, true),
                    (3, true),
                ])],
            );
            Solid::new(Part::new(
                vec![face],
                vec![e0, e1, e2, e3],
                vec![BrepSolid::new(vec![0])],
            ))
        };

        // 90° toroidal edge fillet (`phi in [0, pi/2]`) must NOT pass `is_full_minor_torus`.
        let fillet = make_torus_solid(13., 2., 0., FRAC_PI_2);
        assert!(!is_full_minor_torus(&fillet, &BTreeSet::from([0])));

        // 270° tube bend patch (`phi in [0, 1.5*pi]`) MUST pass `is_full_minor_torus`.
        let tube_patch = make_torus_solid(13., 2., 0., 1.5 * PI);
        assert!(is_full_minor_torus(&tube_patch, &BTreeSet::from([0])));

        // Slender high-bend-radius torus (`d = 4 -> minor = 2, major = 120`) with a coarse
        // 22.5° outer-crest triangle whose centroid sags inside `major`: vertex-based check
        // must still classify it as outward (`Some(true)`).
        let slender = make_torus_solid(120., 2., -0.2, 0.2);
        assert_eq!(is_torus_outward(&slender, 0), Some(true));
    }

    #[test]
    fn coaxial_gap_and_inner_cap_guards_reject_air_stray_bores_and_plugs() {
        use quiddity::Part;
        use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Solid as BrepSolid};
        use quiddity::kernel::geom::{Curve, Frame, Surface};

        let make_cyl_face = |z0: f64, z1: f64, r: f64, edges: &mut Vec<Edge>| -> Face {
            let p0 = [r, 0., z0];
            let p1 = [-r, 0., z0];
            let p2 = [-r, 0., z1];
            let p3 = [r, 0., z1];
            let base = edges.len();
            edges.push(Edge::new(
                Curve::Circle {
                    frame: Frame::new([0., 0., z0], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]),
                    radius: r,
                },
                p0,
                p1,
                (base, base + 1),
                true,
                vec![p0, [0., r, z0], p1],
            ));
            edges.push(Edge::new(
                Curve::Line {
                    origin: p1,
                    dir: [0., 0., 1.],
                },
                p1,
                p2,
                (base + 1, base + 2),
                true,
                vec![p1, [-r, 0., 0.5 * (z0 + z1)], p2],
            ));
            edges.push(Edge::new(
                Curve::Circle {
                    frame: Frame::new([0., 0., z1], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]),
                    radius: r,
                },
                p2,
                p3,
                (base + 2, base + 3),
                true,
                vec![p2, [0., r, z1], p3],
            ));
            edges.push(Edge::new(
                Curve::Line {
                    origin: p3,
                    dir: [0., 0., -1.],
                },
                p3,
                p0,
                (base + 3, base),
                true,
                vec![p3, [r, 0., 0.5 * (z0 + z1)], p0],
            ));
            Face::new(
                Surface::Cylinder {
                    frame: Frame::new([0., 0., z0], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]),
                    radius: r,
                },
                vec![BrepLoop::new(vec![
                    (base, true),
                    (base + 1, true),
                    (base + 2, true),
                    (base + 3, true),
                ])],
            )
        };

        // Two coaxial cylinders `[0, 10]` and `[20, 30]` separated by a gap `(10, 20)`:
        // - `gap_is_solid = false` (air) keeps them separate (2 segments).
        // - `gap_is_solid = true` (collar) bridges them into 1 segment `[0, 30]`.
        let mut edges = Vec::new();
        let f0 = make_cyl_face(0., 10., 5., &mut edges);
        let f1 = make_cyl_face(20., 30., 5., &mut edges);
        // Inner bore `[0, 10]` (inside tube) and distant coaxial bore `[50, 60]` (outside tube).
        let f_bore_in = make_cyl_face(0., 10., 3., &mut edges);
        let f_bore_far = make_cyl_face(50., 60., 3., &mut edges);
        // Solid disc plug at `z = 0` (`r = 5`, no inner bore loop) touching `f0`.
        let plug_edge = edges.len();
        edges.push(Edge::new(
            Curve::Circle {
                frame: Frame::new([0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]),
                radius: 5.,
            },
            [5., 0., 0.],
            [-5., 0., 0.],
            (plug_edge, plug_edge + 1),
            true,
            vec![[5., 0., 0.], [0., -5., 0.], [-5., 0., 0.]],
        ));
        // Share edge `0` with `f0` so the plug is adjacent to the tube wall, oriented outward `-Z`.
        let f_plug = Face::new(
            Surface::Plane {
                frame: Frame::new([0., 0., 0.], [1., 0., 0.], [0., -1., 0.], [0., 0., -1.]),
            },
            vec![BrepLoop::new(vec![(0, false), (plug_edge, true)])],
        );
        // Same disc oriented inward (`+Z`): must be rejected even on a solid tube.
        let f_plug_inward = Face::new(
            Surface::Plane {
                frame: Frame::new([0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]),
            },
            vec![BrepLoop::new(vec![(0, true), (plug_edge, false)])],
        );
        let solid = Solid::new(Part::new(
            vec![f0, f1, f_bore_in, f_bore_far, f_plug, f_plug_inward],
            edges,
            vec![BrepSolid::new(vec![0, 1, 2, 3, 4, 5])],
        ));

        let air = extract_coaxial_cyl_runs(&solid, &[0, 1], &[], |_, _, _, _| false);
        assert_eq!(air.len(), 2);
        let collar = extract_coaxial_cyl_runs(&solid, &[0, 1], &[], |_, _, _, _| true);
        assert_eq!(collar.len(), 1);
        assert!((collar[0].a[2] - 0.).abs() < JOIN && (collar[0].b[2] - 30.).abs() < JOIN);

        // `claim_inner_tube_faces` claims `f_bore_in` (`[0, 10]`) but NOT `f_bore_far` (`[50, 60]`).
        let pieces = vec![CenterPiece::Straight {
            a: [0., 0., 0.],
            dir: [0., 0., 1.],
            len: 10.,
        }];
        let mut tube_walls = BTreeSet::from([0]);
        let mut explained = BTreeSet::from([0]);
        claim_inner_tube_faces(
            &solid,
            &pieces,
            3.,
            &[(2, 3.), (3, 3.)],
            &[],
            &mut tube_walls,
            &mut explained,
        );
        assert!(explained.contains(&2));
        assert!(!explained.contains(&3));

        // On a hollow tube (`inner_r = Some(3.0)`), a full solid disc plug (`r_min = 5.0 > 3.0`)
        // must NOT be claimed as a bare annular tube cap; on a solid tube (`inner_r = None`),
        // the outward-facing cap (`4`) is claimed while the inward-facing face (`5`) is rejected.
        let mut exp_hollow = explained.clone();
        claim_bare_tube_caps(&solid, &pieces, 5., Some(3.), &tube_walls, &mut exp_hollow);
        assert!(!exp_hollow.contains(&4));
        assert!(!exp_hollow.contains(&5));

        let mut exp_solid = explained;
        claim_bare_tube_caps(&solid, &pieces, 5., None, &tube_walls, &mut exp_solid);
        assert!(exp_solid.contains(&4));
        assert!(!exp_solid.contains(&5));
    }
}
