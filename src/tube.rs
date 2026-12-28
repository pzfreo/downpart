//! Plans a bent rod or hollow tube (`tube(along: [...], d: ..., bend: ..., wall: ...)`) from
//! connected cylindrical runs and toroidal bends between two flat end caps.

use crate::emit::round10;
use crate::plan::tidy;
use crate::profile::JOIN;
use crate::recognised::V3;
use crate::solid::{Solid, along};
use quiddity::kernel::classify::{Classifier, State};
use quiddity::kernel::geom::{Surface, add, cross, dot, norm, scale, sub, unit};
use serde::Serialize;
use std::collections::BTreeSet;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// A bent rod or hollow tube swept along a 3D polyline with a uniform bend radius.
#[derive(Clone, Debug, Serialize)]
pub struct Tube {
    pub along: Vec<V3>,
    pub diameter: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub wall: Option<f64>,
    pub bend: f64,
}

/// One smooth piece of the reconstructed centerline skeleton.
#[derive(Clone, Debug)]
enum CenterPiece {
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
        for piece in pieces {
            let r = match *piece {
                CenterPiece::Straight { a, dir, len } => {
                    let rel = sub(p, a);
                    let s = dot(rel, dir);
                    if s < -1e-9 || s > len + 1e-9 {
                        continue;
                    }
                    norm(sub(rel, scale(dir, s)))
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
                        continue;
                    }
                    (u.hypot(v) - radius).hypot(z)
                }
            };
            if r < outer_r && inner_r.is_none_or(|ir| r > ir) {
                return true;
            }
        }
        false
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
                solid.part.shared_edges(c, f).into_iter().any(|e| {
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
    let mut stations = Vec::new();
    stations.push(ordered[0].a.map(clean_coord));
    for seg in &ordered {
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

    let tube = Tube {
        along: stations,
        diameter: tidy(2. * outer_r),
        wall: inner_r.map(|ir| tidy(outer_r - ir)),
        bend: bend_tidy,
    };
    let pieces = tube.centerline()?;
    let points = verify(solid, &tube, &pieces)?;
    Ok((tube, points))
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

fn extract_torus_seg(
    solid: &Solid,
    faces: BTreeSet<usize>,
    bend_r: f64,
) -> Result<ChainSeg, String> {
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
        let elbow = Tube {
            along: vec![[0., 0., 0.], [12., 0., 0.], [12., 10., 0.]],
            diameter: 2.,
            wall: None,
            bend: 3.,
        };
        let pieces = elbow.centerline().unwrap();
        assert_eq!(pieces.len(), 3);
        // Inside first straight run, inside 90° bend midpoint, inside second straight run.
        assert!(elbow.holds_pieces(&pieces, [5., 0., 0.]));
        let bend_mid = [9. + 3. * (PI / 4.).cos(), 3. - 3. * (PI / 4.).sin(), 0.];
        assert!(elbow.holds_pieces(&pieces, bend_mid));
        assert!(elbow.holds_pieces(&pieces, [12., 7., 0.]));
        // Outside past flat start/end caps and at the sharp unbent corner [12, 0, 0].
        assert!(!elbow.holds_pieces(&pieces, [-0.1, 0., 0.]));
        assert!(!elbow.holds_pieces(&pieces, [12., 10.1, 0.]));
        assert!(!elbow.holds_pieces(&pieces, [12., 0., 0.]));

        // Hollow bent tube: bore center is empty, annular wall is solid.
        let hollow = Tube {
            along: vec![[0., 0., 0.], [20., 0., 0.], [20., 20., 0.]],
            diameter: 8.,
            wall: Some(1.5),
            bend: 6.,
        };
        let hp = hollow.centerline().unwrap();
        assert!(!hollow.holds_pieces(&hp, [5., 0., 0.])); // in bore (r=0 < 2.5)
        assert!(hollow.holds_pieces(&hp, [5., 3.2, 0.])); // in wall (2.5 < r=3.2 < 4.0)
        assert!(!hollow.holds_pieces(&hp, [5., 4.2, 0.])); // outside (r=4.2 > 4.0)
    }

    #[test]
    fn tube_handles_180_degree_u_bend_with_zero_middle_straight() {
        let u_bend = Tube {
            along: vec![[0., 0., 0.], [20., 0., 0.], [20., 20., 0.], [0., 20., 0.]],
            diameter: 4.,
            wall: None,
            bend: 10.,
        };
        let pieces = u_bend.centerline().unwrap();
        // Two straight runs + two tangent 90° arcs (zero-length middle segment omitted).
        assert_eq!(pieces.len(), 4);
        assert!(u_bend.holds_pieces(&pieces, [5., 0., 0.]));
        assert!(u_bend.holds_pieces(&pieces, [20., 10., 0.]));
        assert!(u_bend.holds_pieces(&pieces, [5., 20., 0.]));
        assert!(!u_bend.holds_pieces(&pieces, [10., 10., 0.]));
    }

    #[test]
    fn tube_centerline_rejects_invalid_paths_and_emits_clean_partdown() {
        let too_short = Tube {
            along: vec![[0., 0., 0.]],
            diameter: 2.,
            wall: None,
            bend: 3.,
        };
        assert!(too_short.centerline().is_err());

        let coincident = Tube {
            along: vec![[0., 0., 0.], [0., 0., 0.], [10., 0., 0.]],
            diameter: 2.,
            wall: None,
            bend: 3.,
        };
        assert!(coincident.centerline().is_err());

        let foldback = Tube {
            along: vec![[0., 0., 0.], [10., 0., 0.], [0., 0., 0.]],
            diameter: 2.,
            wall: None,
            bend: 3.,
        };
        assert!(foldback.centerline().is_err());

        let bend_too_big = Tube {
            along: vec![[0., 0., 0.], [4., 0., 0.], [4., 10., 0.]],
            diameter: 2.,
            wall: None,
            bend: 5.,
        };
        assert!(bend_too_big.centerline().is_err());

        let plan = crate::plan::Plan {
            name: "hollow_elbow".into(),
            source_sha256: String::new(),
            quiddity: "0.7.4".into(),
            body: crate::plan::Body::Tube(Tube {
                along: vec![[0., 0., 0.], [20., 0., 0.], [20., 15., 0.]],
                diameter: 8.,
                wall: Some(1.5),
                bend: 6.,
            }),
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
}
