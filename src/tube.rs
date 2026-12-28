//! Plans a bent rod or hollow tube (`tube(along: [...], d: ..., bend: ..., wall: ...)`) from
//! connected cylindrical runs and toroidal bends between two flat end caps.

use crate::block::{Block, Checker, claim_steps, drilled, side_openings};
use crate::emit::round10;
use crate::plan::tidy;
use crate::profile::JOIN;
use crate::recognised::{Recognised, V3};
use crate::solid::{Solid, along};
use quiddity::kernel::classify::{Classifier, State};
use quiddity::kernel::geom::{Surface, add, cross, dot, norm, scale, sub, unit};
use serde::Serialize;
use std::cell::OnceCell;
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
    #[serde(skip)]
    pieces: OnceCell<Vec<CenterPiece>>,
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
    /// Construct a `Tube` with lazy centerline cache.
    pub fn new(along: Vec<V3>, diameter: f64, wall: Option<f64>, bend: f64) -> Self {
        Self {
            along,
            diameter,
            wall,
            bend,
            pieces: OnceCell::new(),
        }
    }

    fn cached_pieces(&self) -> &[CenterPiece] {
        self.pieces
            .get_or_init(|| self.centerline().unwrap_or_default())
    }

    /// Whether `p` lies inside the solid volume of this bent tube.
    pub fn holds(&self, p: V3) -> bool {
        self.holds_pieces(self.cached_pieces(), p)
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

fn is_torus_outward(solid: &Solid, f: usize) -> Option<bool> {
    let Surface::Torus { frame, major, .. } = &solid.part.faces[f].surface else {
        return None;
    };
    let (p, n) = solid.outward(f)?;
    let rel = sub(p, frame.origin);
    let u = dot(rel, frame.x);
    let v = dot(rel, frame.y);
    let len = u.hypot(v);
    if len <= JOIN {
        return None;
    }
    let spine = add(
        frame.origin,
        add(
            scale(frame.x, major * u / len),
            scale(frame.y, major * v / len),
        ),
    );
    Some(dot(sub(p, spine), n) > 0.)
}

fn is_cyl_outward(solid: &Solid, f: usize) -> Option<bool> {
    let Surface::Cylinder { frame, .. } = &solid.part.faces[f].surface else {
        return None;
    };
    let (p, n) = solid.outward(f)?;
    let rel = sub(p, frame.origin);
    let radial = sub(rel, scale(frame.z, dot(rel, frame.z)));
    Some(dot(radial, n) > 0.)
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

    let mut tubes: Vec<Tube> = Vec::new();
    let mut explained: BTreeSet<usize> = BTreeSet::new();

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
        let fam_cyls: Vec<usize> = outward_cyls
            .iter()
            .filter(|&&(_, r)| (r - outer_r).abs() < JOIN)
            .map(|&(f, _)| f)
            .collect();

        // Extract torus bend segments (grouping congruent tori geometrically so seam-split
        // or boss-split bends stay unified).
        let mut torus_segs: Vec<ChainSeg> = Vec::new();
        for group in group_tori_geom(solid, &fam_tori) {
            if let Ok(seg) = extract_torus_seg(solid, group, bend_tidy) {
                torus_segs.push(seg);
            }
        }
        if torus_segs.is_empty() {
            continue;
        }

        // Extract coaxial cylinder runs: first group topologically connected coaxial faces
        // (seam splits), then bridge across collars/cuffs ONLY when neither facing endpoint
        // already meets a torus bend (so two separate collinear runs on an S-bend or coil
        // never merge across empty space).
        let mut bend_ends: Vec<(V3, V3)> = Vec::with_capacity(torus_segs.len() * 2);
        for ts in &torus_segs {
            bend_ends.push((ts.a, scale(ts.tan_a, -1.)));
            bend_ends.push((ts.b, ts.tan_b));
        }
        let cyl_segs = extract_coaxial_cyl_runs(solid, &fam_cyls, &bend_ends);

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
            let Ok(stations) = stations_from_chain(&ordered) else {
                continue;
            };
            // Detect whether this chain is hollow by checking for concentric inward tori
            // matching every bend in `ordered`.
            let inner_r = detect_inner_radius(solid, &ordered, &inward_tori, outer_r);
            let tube = Tube::new(
                stations,
                tidy(2. * outer_r),
                inner_r.map(|ir| tidy(outer_r - ir)),
                bend_tidy,
            );
            let Ok(pieces) = tube.centerline() else {
                continue;
            };
            for seg in &ordered {
                explained.extend(seg.faces.iter().copied());
            }
            if let Some(ir) = inner_r {
                claim_inner_tube_faces(
                    solid,
                    &pieces,
                    ir,
                    &inward_cyls,
                    &inward_tori,
                    &mut explained,
                );
            }
            claim_bare_tube_caps(solid, &pieces, outer_r, &mut explained);
            tubes.push(tube);
        }
    }

    if tubes.is_empty() {
        return Err("no bent tube chains could be reconstructed".into());
    }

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
    if rest.is_empty() && holes.is_empty() && tubes.len() == 1 {
        return Err("pure standalone tube belongs to tube::plan".into());
    }

    let mut block = Block {
        solids: Vec::new(),
        lofts: Vec::new(),
        tubes,
        slants: Vec::new(),
        rounded: None,
        trims: Vec::new(),
        crowns: Vec::new(),
        edges: Vec::new(),
        cuts: Vec::new(),
        cut_edges: Vec::new(),
        turned: Vec::new(),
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

fn extract_coaxial_cyl_runs(
    solid: &Solid,
    faces: &[usize],
    bend_ends: &[(V3, V3)],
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
                if touching || !blocked_by_bend {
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
        let matching = inward_tori.iter().find_map(|&(f, maj, min)| {
            let Surface::Torus { frame, .. } = &solid.part.faces[f].surface else {
                return None;
            };
            let n = cross(arc.ex, arc.ey);
            (min < outer_r - JOIN
                && (maj - arc.radius).abs() < JOIN
                && dist3(frame.origin, arc.center) < JOIN
                && dot(frame.z, n).abs() > 1. - 1e-6)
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
            CenterPiece::Straight { a, dir, .. } => {
                dot(frame.z, dir).abs() > 1. - 1e-6 && {
                    let d = sub(frame.origin, a);
                    norm(sub(d, scale(dir, dot(d, dir)))) < JOIN
                }
            }
            _ => false,
        });
        if matches_piece {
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
                radius,
                ..
            } => {
                (maj - radius).abs() < JOIN
                    && dist3(frame.origin, center) < JOIN
                    && dot(frame.z, normal).abs() > 1. - 1e-6
            }
            _ => false,
        });
        if matches_piece {
            explained.insert(f);
        }
    }
}

fn claim_bare_tube_caps(
    solid: &Solid,
    pieces: &[CenterPiece],
    outer_r: f64,
    explained: &mut BTreeSet<usize>,
) {
    let mut ends = Vec::new();
    if let Some(first) = pieces.first() {
        ends.push(piece_end(first, false));
    }
    if let Some(last) = pieces.last() {
        ends.push(piece_end(last, true));
    }
    for (f, face) in solid.part.faces.iter().enumerate() {
        let Surface::Plane { frame } = &face.surface else {
            continue;
        };
        let is_bare_cap = ends.iter().any(|&(pt, tan)| {
            if dot(frame.z, tan).abs() <= 1. - 1e-4
                || dot(sub(pt, frame.origin), frame.z).abs() >= JOIN
            {
                return false;
            }
            let mut has_verts = false;
            for &(e, _) in face.loops.iter().flat_map(|l| &l.edges) {
                let edge = &solid.part.edges[e];
                for p in std::iter::once(&edge.start)
                    .chain(std::iter::once(&edge.end))
                    .chain(&edge.samples)
                {
                    has_verts = true;
                    if dist3(*p, pt) > outer_r + 5e-3 {
                        return false;
                    }
                }
            }
            has_verts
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
        assert!(!tube.points(0.1).is_empty());
    }
}
