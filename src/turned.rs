//! Knobs and hollows turned about an axis, such as a round pocket with a ball end, which no
//! drill or straight cut makes.

use crate::block::{Block, Checker, claim_steps, drilled, side_openings};
use crate::flat::{Bow, Loop, Piece, dist, near};
use crate::plan::{Axis, tidy};
use crate::profile::{JOIN, P2};
use crate::recognised::{Recognised, V3};
use crate::solid::{Solid, across, flatten, lift};
use quiddity::kernel::geom::{Curve, Surface, dot, norm, sub};
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

/// How far from round a ring may be, since some files hold them as fitted curves.
const ROUGH: f64 = 5e-3;

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Turned {
    /// A knob, rather than a hollow.
    pub adds: bool,
    pub axis: Axis,
    /// Where the axis is, across it.
    pub centre: P2,
    /// Half of its section, as (distance from the axis, height).
    pub outline: Loop,
    /// Cavities inside the half-section, left empty when revolved.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub voids: Vec<Loop>,
}

impl Turned {
    pub fn holds(&self, p: V3) -> bool {
        let r = dist(flatten(self.axis, p), self.centre);
        let rt = [r, p[self.axis.index()]];
        self.outline.contains(rt) && !self.voids.iter().any(|v| v.contains(rt))
    }

    /// Points on either side of its surface.
    pub fn points(&self, step: f64) -> Vec<V3> {
        let mut out = Vec::new();
        for q in self
            .outline
            .pieces
            .iter()
            .chain(self.voids.iter().flat_map(|v| &v.pieces))
        {
            for share in [0.1, 0.3, 0.5, 0.7, 0.9] {
                let (a, b, m) = (q.at(share - 0.01), q.at(share + 0.01), q.at(share));
                let l = dist(a, b).max(1e-12);
                for side in [step, -step] {
                    let r = m[0] - (b[1] - a[1]) / l * side;
                    let t = m[1] + (b[0] - a[0]) / l * side;
                    for k in 0..5 {
                        let (s, c) = (f64::from(k) * 1.3 + 0.2).sin_cos();
                        let at = [self.centre[0] + r * c, self.centre[1] + r * s];
                        out.push(lift(self.axis, at, t));
                    }
                }
            }
        }
        out
    }
}

/// Every knob and hollow with a ball in it or a taper, and the faces of each. Those of
/// `holes` are drilled, so any of them that open into one are passed over.
pub fn turned(solid: &Solid, holes: &BTreeSet<usize>) -> Vec<(Turned, BTreeSet<usize>)> {
    let mut out: Vec<(Turned, BTreeSet<usize>)> = Vec::new();
    let axes = [Axis::X, Axis::Y, Axis::Z];
    for f in 0..solid.part.faces.len() {
        if holes.contains(&f) && matches!(solid.shape(f), Surface::Cone { .. })
            || out.iter().any(|(_, faces)| faces.contains(&f))
        {
            continue;
        }
        let Some((p, n)) = solid.outward(f) else {
            continue;
        };
        let (frame, ways, seed_adds) = match solid.shape(f) {
            Surface::Sphere { frame, .. } => {
                (frame, axes.to_vec(), dot(n, sub(frame.origin, p)) < 0.)
            }
            Surface::Cone { frame, .. } => {
                let Some(axis) = axes
                    .into_iter()
                    .find(|a| frame.z[a.index()].abs() > 1. - 1e-9)
                else {
                    continue;
                };
                // A chamfer belongs to the edge that it's on.
                if solid.rim(f, axis).is_some() {
                    continue;
                }
                let from = sub(flatten3(axis, p), flatten3(axis, frame.origin));
                (frame, vec![axis], dot(from, n) > 0.)
            }
            // One that reaches its axis is a point or a shallow dome, as a ball is.
            s @ Surface::Torus { frame, .. } if crate::pointed::crosses(s) => {
                let Some(axis) = axes
                    .into_iter()
                    .find(|a| frame.z[a.index()].abs() > 1. - 1e-9)
                else {
                    continue;
                };
                let from = sub(flatten3(axis, p), flatten3(axis, frame.origin));
                (frame, vec![axis], dot(from, n) > 0.)
            }
            _ => continue,
        };
        for axis in ways {
            let centre = flatten(axis, frame.origin);
            let is_cone = matches!(solid.shape(f), Surface::Cone { .. });
            let found = about(solid, f, axis, centre, seed_adds, holes, &out, true).or_else(|| {
                is_cone
                    .then(|| about(solid, f, axis, centre, seed_adds, holes, &out, false))
                    .flatten()
            });
            if let Some(found) = found {
                out.push(found);
                break;
            }
        }
    }
    out
}

/// Tapered hollows that break out through a side of the part, so that only one end is a whole
/// ring. A chamfer has two, and a pocket's corner none. Those of `holes` are drilled.
pub fn tapers(solid: &Solid, holes: &BTreeSet<usize>) -> Vec<(Turned, usize)> {
    let mut out = Vec::new();
    for (f, face) in solid.part.faces.iter().enumerate() {
        let Surface::Cone {
            frame,
            radius,
            semi_angle,
        } = &face.surface
        else {
            continue;
        };
        let axes = [Axis::X, Axis::Y, Axis::Z];
        let square = |a: &Axis| frame.z[a.index()].abs() > 1. - 1e-9;
        let (Some(axis), Some((p, n))) = (axes.into_iter().find(square), solid.outward(f)) else {
            continue;
        };
        let from = sub(flatten3(axis, p), flatten3(axis, frame.origin));
        if holes.contains(&f) || dot(from, n) > 0. {
            continue;
        }
        let i = axis.index();
        let wide = |t: f64| radius + (t - frame.origin[i]) * frame.z[i] * semi_angle.tan();
        let (lo, hi) = solid.span(f, axis);
        let whole = |t: f64| {
            let edges = face.loops.iter().flat_map(|l| &l.edges);
            let level = |p: &V3| (p[i] - t).abs() < JOIN;
            let round: f64 = edges
                .map(|(e, _)| &solid.part.edges[*e].samples)
                .filter(|s| s.iter().all(level))
                .flat_map(|s| s.windows(2).map(|w| norm(sub(w[1], w[0]))))
                .sum();
            round > 0.98 * TAU * wide(t)
        };
        if wide(lo).min(wide(hi)) < JOIN || whole(lo) == whole(hi) {
            continue;
        }
        let corners = [[0., lo], [wide(lo), lo], [wide(hi), hi], [0., hi]].map(|q| q.map(tidy));
        let next = corners.iter().cycle().skip(1);
        let sides = corners.iter().zip(next).map(|(a, b)| Piece::line(*a, *b));
        let taper = Turned {
            adds: false,
            axis,
            centre: flatten(axis, frame.origin).map(tidy),
            outline: Loop {
                pieces: sides.collect(),
            },
            voids: Vec::new(),
        };
        out.push((taper, f));
    }
    out
}

/// The knob or hollow that a face belongs to, if everything round it is turned about this axis.
#[allow(clippy::too_many_arguments)]
fn about(
    solid: &Solid,
    seed: usize,
    axis: Axis,
    centre: P2,
    seed_adds: bool,
    holes: &BTreeSet<usize>,
    already: &[(Turned, BTreeSet<usize>)],
    include_hole_cyls: bool,
) -> Option<(Turned, BTreeSet<usize>)> {
    let i = axis.index();
    let mut d = [0.; 3];
    d[i] = 1.;
    let section = |p: &V3| [dist(flatten(axis, *p), centre), p[i]];
    let ring = |e: &usize| {
        let edge = &solid.part.edges[*e];
        if matches!(edge.curve, Curve::Line { .. }) || edge.samples.is_empty() {
            return false;
        }
        let at = section(&edge.start);
        dist(section(&edge.end), at) < ROUGH
            && edge.samples.iter().all(|p| dist(section(p), at) < ROUGH)
    };
    let tapers = matches!(solid.shape(seed), Surface::Cone { .. });
    let coaxial = |f: usize| match solid.shape(f) {
        Surface::Sphere { frame, .. } => near(flatten(axis, frame.origin), centre),
        Surface::Cylinder { frame, .. }
        | Surface::Cone { frame, .. }
        | Surface::Torus { frame, .. } => {
            dot(frame.z, d).abs() > 1. - 1e-9 && near(flatten(axis, frame.origin), centre)
        }
        _ => false,
    };
    let cyl_outward_sign = |f: usize| -> Option<bool> {
        let (p, n) = solid.outward(f)?;
        let rv = sub(flatten3(axis, p), lift(axis, centre, 0.));
        Some(dot(rv, n) > 0.)
    };
    // Edges of a cylinder that aren't coaxial rings must be seams on the same cylinder,
    // cross-holes, or an inner loop of an additive boss standing on the outside of an outer
    // cylinder (returning `Some(has_boss)`).
    let cyl_boss_edge = |f: usize, r_cyl: f64, e: &usize| {
        // Only outer-facing cylinders can have additive bosses standing outside them.
        if cyl_outward_sign(f) != Some(true) {
            return false;
        }
        let beside: Vec<usize> = solid
            .edge_faces(*e)
            .iter()
            .copied()
            .filter(|n_f| *n_f != f)
            .collect();
        !beside.is_empty()
            && beside.iter().all(|b| {
                let Some((bp, _)) = solid.outward(*b) else {
                    return false;
                };
                dist(flatten(axis, bp), centre) > r_cyl + JOIN
            })
    };
    let cone_boss_edge = |f: usize,
                          frame: &quiddity::kernel::geom::Frame,
                          radius: f64,
                          semi_angle: f64,
                          e: &usize| {
        // Only outer-facing cones can have additive bosses (e.g. impeller blades) standing outside.
        if cyl_outward_sign(f) != Some(true) {
            return false;
        }
        let beside: Vec<usize> = solid
            .edge_faces(*e)
            .iter()
            .copied()
            .filter(|n_f| *n_f != f)
            .collect();
        let slope = frame.z[i].signum() * semi_angle.tan();
        !beside.is_empty()
            && beside.iter().all(|b| {
                let Some((bp, _)) = solid.outward(*b) else {
                    return false;
                };
                let r_cone = (radius + (bp[i] - frame.origin[i]) * slope).max(0.);
                dist(flatten(axis, bp), centre) > r_cone + JOIN
            })
    };
    let cyl_ok = |f: usize| -> Option<bool> {
        let Surface::Cylinder { radius, .. } = *solid.shape(f) else {
            return None;
        };
        let mut has_boss = false;
        for l in &solid.part.faces[f].loops {
            for (e, _) in &l.edges {
                if ring(e) {
                    continue;
                }
                let beside: Vec<usize> = solid
                    .edge_faces(*e)
                    .iter()
                    .copied()
                    .filter(|n| *n != f)
                    .collect();
                if beside.is_empty()
                    || beside
                        .iter()
                        .all(|n| same_surface(solid, axis, f, *n) || (tapers && holes.contains(n)))
                {
                    continue;
                }
                if !cyl_boss_edge(f, radius, e) {
                    return None;
                }
                has_boss = true;
            }
        }
        Some(has_boss)
    };
    let pure_cyl = |f: usize| cyl_ok(f) == Some(false);
    // An inner loop on a flat cap of a turned feature may be a coaxial ring, a drilled hole,
    // or an additive boss standing on the outward (air) side of that cap.
    let plane_boss_edge = |f: usize, e: &usize| {
        let Some((p, n)) = solid.outward(f) else {
            return false;
        };
        let beside: Vec<usize> = solid
            .edge_faces(*e)
            .iter()
            .copied()
            .filter(|n_f| *n_f != f)
            .collect();
        !beside.is_empty()
            && beside.iter().all(|b| {
                let Some((bp, _)) = solid.outward(*b) else {
                    return false;
                };
                dot(sub(bp, p), n) > JOIN
            })
    };
    let drilled_edge = |f: usize, e: &usize| {
        let beside: Vec<usize> = solid
            .edge_faces(*e)
            .iter()
            .copied()
            .filter(|n| *n != f)
            .collect();
        !beside.is_empty() && beside.iter().all(|n| holes.contains(n))
    };
    let plane_ok = |f: usize| -> Option<bool> {
        let Surface::Plane { frame } = solid.shape(f) else {
            return None;
        };
        if !tapers || dot(frame.z, d).abs() <= 1. - 1e-9 {
            return None;
        }
        let outer = solid.part.outer_loop(f).unwrap_or(0);
        let mut has_boss = false;
        for (k, l) in solid.part.faces[f].loops.iter().enumerate() {
            if k == outer {
                if !l.edges.iter().all(|(e, _)| ring(e)) {
                    return None;
                }
            } else if l.edges.iter().all(|(e, _)| ring(e) || drilled_edge(f, e)) {
                continue;
            } else if l.edges.iter().all(|(e, _)| plane_boss_edge(f, e)) {
                has_boss = true;
            } else {
                return None;
            }
        }
        Some(has_boss)
    };

    // Don't absorb a cylinder band that belongs to the same cylindrical surface (with the
    // same radial orientation) as another axial band where either band isn't a pure ring
    // cylinder (e.g. a pipe body interrupted by a raised bead), or whose seam-split sibling
    // fails `cyl_ok`.
    let body_cyl = |f: usize| {
        let f_sign = cyl_outward_sign(f);
        let (f_lo, f_hi) = solid.span(f, axis);
        let f_pure = pure_cyl(f);
        (0..solid.part.faces.len()).any(|m| {
            if m == f
                || !matches!(solid.shape(m), Surface::Cylinder { .. })
                || !same_surface(solid, axis, f, m)
                || cyl_outward_sign(m) != f_sign
            {
                return false;
            }
            let (m_lo, m_hi) = solid.span(m, axis);
            let same_band = f_hi > m_lo + JOIN && m_hi > f_lo + JOIN;
            if same_band {
                cyl_ok(m).is_none()
            } else {
                !f_pure || !pure_cyl(m)
            }
        })
    };
    // Which side of plane `plane_f` another face `other` lies on: > 0 is the outward (air)
    // side, < 0 is the solid side.
    let plane_side = |plane_f: usize, other: usize| -> Option<f64> {
        let (p, n) = solid.outward(plane_f)?;
        let (op, _) = solid.outward(other)?;
        Some(dot(sub(op, p), n))
    };

    let mut faces = BTreeSet::from([seed]);
    let mut todo = vec![seed];
    let mut has_surface_bosses = false;
    // Track which side of an accepted plane we entered from, so we don't bridge across a
    // base plane from an external protrusion into an internal hole cylinder.
    let mut plane_entry_side: BTreeMap<usize, f64> = BTreeMap::new();
    while let Some(f) = todo.pop() {
        let from_plane = matches!(solid.shape(f), Surface::Plane { .. });
        let from_hole_cyl =
            holes.contains(&f) && matches!(solid.shape(f), Surface::Cylinder { .. });
        for n in solid.neighbours(f) {
            if faces.contains(&n) || already.iter().any(|(_, prev)| prev.contains(&n)) {
                continue;
            }
            if tapers && holes.contains(&n) {
                let allow_hole = match solid.shape(n) {
                    // A cone chained onto another non-hole cone isn't a standalone drill point.
                    Surface::Cone { .. } => !from_plane && coaxial(n),
                    // A coaxial cylinder hanging off a turned cap may close a hollow ring/moat,
                    // provided it lies on the same side of that cap as the face we entered from.
                    Surface::Cylinder { .. } => {
                        include_hole_cyls
                            && from_plane
                            && coaxial(n)
                            && pure_cyl(n)
                            && plane_entry_side.get(&f).is_none_or(|&entry| {
                                plane_side(f, n).is_some_and(|s| s * entry > 0.)
                            })
                    }
                    _ => false,
                };
                if !allow_hole {
                    continue;
                }
                faces.insert(n);
                todo.push(n);
                continue;
            }
            let accept = match solid.shape(n) {
                Surface::Cylinder { .. } if tapers => {
                    if coaxial(n) && !body_cyl(n) {
                        if let Some(boss) = cyl_ok(n) {
                            has_surface_bosses |= boss;
                            true
                        } else {
                            false
                        }
                    } else {
                        false
                    }
                }
                Surface::Plane { .. } => {
                    // Don't leave a hole cylinder onto a mounting base plane on whose air side
                    // that cylinder stands (e.g. a collar inner wall meeting the flange below).
                    let side = plane_side(n, f);
                    if from_hole_cyl && side.is_some_and(|s| s > JOIN) {
                        false
                    } else if let Some(boss) = plane_ok(n) {
                        // Also don't step onto a mounting plane beneath an additive feature when
                        // a hole cylinder lies on its solid side (e.g. a collar on a bored cap).
                        let bridges_into_solid_hole = seed_adds
                            && side.is_some_and(|s| s > JOIN)
                            && solid.neighbours(n).into_iter().any(|m| {
                                m != f
                                    && holes.contains(&m)
                                    && matches!(solid.shape(m), Surface::Cylinder { .. })
                                    && coaxial(m)
                                    && plane_side(n, m).is_some_and(|ms| ms < -JOIN)
                            });
                        if bridges_into_solid_hole {
                            false
                        } else {
                            if let Some(s) = side {
                                plane_entry_side.insert(n, s);
                            }
                            has_surface_bosses |= boss;
                            true
                        }
                    } else {
                        false
                    }
                }
                _ => coaxial(n),
            };
            if accept && faces.insert(n) {
                todo.push(n);
            }
        }
    }

    // Collect every face's own coaxial boundary rings, and whether each ring opens onto
    // faces outside the turned feature (`mouth`).
    let mut rings: Vec<(P2, bool)> = Vec::new();
    let mut per_face_rings: Vec<(usize, Vec<P2>)> = Vec::new();
    let mut hole_cyl_mouths = false;
    for &f in &faces {
        let is_plane = matches!(solid.shape(f), Surface::Plane { .. });
        let outer = if is_plane {
            solid.part.outer_loop(f).unwrap_or(0)
        } else {
            0
        };
        let cyl_span = matches!(
            solid.shape(f),
            Surface::Cylinder { .. } | Surface::Cone { .. }
        )
        .then(|| solid.span(f, axis));
        let mut f_rings: Vec<P2> = Vec::new();
        for (k, l) in solid.part.faces[f].loops.iter().enumerate() {
            let is_plane_boss_loop = tapers
                && is_plane
                && k != outer
                && !l
                    .edges
                    .iter()
                    .all(|(oe, _)| ring(oe) || drilled_edge(f, oe))
                && l.edges.iter().all(|(oe, _)| plane_boss_edge(f, oe));
            if is_plane_boss_loop {
                continue;
            }
            for (e, _) in &l.edges {
                let at = section(&solid.part.edges[*e].start);
                let beyond: Vec<usize> = solid
                    .edge_faces(*e)
                    .iter()
                    .copied()
                    .filter(|n| *n != f && !faces.contains(n))
                    .collect();
                let is_ring = ring(e);
                if tapers && !beyond.is_empty() {
                    let all_holes = beyond.iter().all(|n| holes.contains(n));
                    let surface_boss = match (solid.shape(f), cyl_span) {
                        (Surface::Cylinder { radius, .. }, Some((c_lo, c_hi))) => {
                            let interior_arc =
                                is_ring && at[1] > c_lo + ROUGH && at[1] < c_hi - ROUGH;
                            (!is_ring || interior_arc) && cyl_boss_edge(f, *radius, e)
                        }
                        (
                            Surface::Cone {
                                frame,
                                radius,
                                semi_angle,
                            },
                            Some((c_lo, c_hi)),
                        ) => {
                            let interior_arc =
                                is_ring && at[1] > c_lo + ROUGH && at[1] < c_hi - ROUGH;
                            (!is_ring || interior_arc)
                                && cone_boss_edge(f, frame, *radius, *semi_angle, e)
                        }
                        _ => false,
                    };
                    if surface_boss {
                        has_surface_bosses = true;
                    }
                    // Off-axis cross-holes, inner-loop drilled holes in a flat cap, and boss
                    // bases standing on an outer cylinder or cone don't terminate the profile.
                    if (all_holes && (!is_ring || (is_plane && k != outer))) || surface_boss {
                        continue;
                    }
                }
                if !is_ring || at[0] < JOIN {
                    if !beyond.is_empty() {
                        return None;
                    }
                    continue;
                }
                if !beyond.is_empty()
                    && holes.contains(&f)
                    && matches!(solid.shape(f), Surface::Cylinder { .. })
                {
                    hole_cyl_mouths = true;
                }
                if !f_rings.iter().any(|r| near(*r, at)) {
                    f_rings.push(at);
                }
                match rings.iter_mut().find(|r| near(r.0, at)) {
                    Some(r) => r.1 |= !beyond.is_empty(),
                    None => rings.push((at, !beyond.is_empty())),
                }
            }
        }
        per_face_rings.push((f, f_rings));
    }
    let mouths: Vec<P2> = rings.iter().filter(|r| r.1).map(|r| r.0).collect();
    if mouths.len() > if tapers { 2 } else { 1 } {
        return None;
    }
    // If we pulled in a cylinder that quiddity flagged as a hole and it ended at a mouth,
    // only keep it when the two mouths share a plane or cylinder (closing a hollow ring),
    // not a through-hole extending past the feature.
    if hole_cyl_mouths {
        if mouths.len() != 2 {
            return None;
        }
        let same_r = (mouths[0][0] - mouths[1][0]).abs() < JOIN;
        let same_t = (mouths[0][1] - mouths[1][1]).abs() < JOIN;
        if !same_r && !same_t {
            return None;
        }
    }

    let middle = |f: usize| solid.outward(f).map(|o| section(&o.0));
    let touches_section_pt = |f: usize, target: P2| {
        solid.part.faces[f]
            .loops
            .iter()
            .flat_map(|l| &l.edges)
            .flat_map(|(e, _)| {
                let edge = &solid.part.edges[*e];
                std::iter::once(&edge.start)
                    .chain(std::iter::once(&edge.end))
                    .chain(edge.samples.iter())
            })
            .any(|p| dist(section(p), target) < ROUGH)
            || solid.meshes[f]
                .as_ref()
                .is_some_and(|m| m.points.iter().any(|p| dist(section(p), target) < ROUGH))
    };
    // Where a face genuinely meets the axis, if it does.
    let real_pole = |f: usize| -> Option<P2> {
        match solid.shape(f) {
            s @ Surface::Torus {
                frame,
                major,
                minor,
            } if crate::pointed::crosses(s) => {
                let half = minor * crate::pointed::pole(*major, *minor).sin();
                let ends = [half, -half].map(|h| [0., frame.origin[i] + h]);
                match ends.map(|e| touches_section_pt(f, e)) {
                    [true, false] => Some(ends[0]),
                    [false, true] => Some(ends[1]),
                    _ => None,
                }
            }
            Surface::Sphere { frame, radius } => {
                let c = frame.origin[i];
                let hi = [0., c + radius];
                let lo = [0., c - radius];
                match (touches_section_pt(f, hi), touches_section_pt(f, lo)) {
                    (true, false) => Some(hi),
                    (false, true) => Some(lo),
                    _ => {
                        let up = if middle(f)?[1] > c { 1. } else { -1. };
                        Some([0., c + up * radius])
                    }
                }
            }
            Surface::Plane { frame } => Some([0., frame.origin[i]]),
            Surface::Cone {
                frame,
                radius,
                semi_angle,
            } => {
                let apex_t = frame.origin[i] - radius / semi_angle.tan() * frame.z[i];
                touches_section_pt(f, [0., apex_t]).then_some([0., apex_t])
            }
            _ => None,
        }
    };

    // Build deduplicated 2-endpoint segments for each face in the section.
    let mut left: Vec<(usize, P2, P2)> = Vec::new();
    for (f, f_rings) in per_face_rings {
        let (a, b) = match f_rings.as_slice() {
            [a, b] => (*a, *b),
            [a] => (*a, real_pole(f)?),
            [] => match solid.shape(f) {
                Surface::Sphere { frame, radius } => (
                    [0., frame.origin[i] - radius],
                    [0., frame.origin[i] + radius],
                ),
                s @ Surface::Torus {
                    frame,
                    major,
                    minor,
                } if crate::pointed::crosses(s) => {
                    let half = minor * crate::pointed::pole(*major, *minor).sin();
                    let ends = [-half, half].map(|h| [0., frame.origin[i] + h]);
                    (ends[0], ends[1])
                }
                _ => return None,
            },
            _ => return None,
        };
        let is_curved = matches!(
            solid.shape(f),
            Surface::Sphere { .. } | Surface::Torus { .. }
        );
        let dup = left.iter().any(|&(g, ga, gb)| {
            if !same_surface(solid, axis, f, g)
                || !((near(a, ga) && near(b, gb)) || (near(a, gb) && near(b, ga)))
            {
                return false;
            }
            if is_curved {
                // Inner and outer halves of a split torus share both endpoints; keep both.
                match (middle(f), middle(g)) {
                    (Some(mf), Some(mg)) => dist(mf, mg) < ROUGH,
                    _ => false,
                }
            } else {
                true
            }
        });
        if !dup {
            left.push((f, a, b));
        }
    }
    if left.is_empty() {
        return None;
    }

    // Start from a mouth, or from a pole on the axis, or from any vertex of a closed ring.
    let start = if let Some(&m) = mouths.first() {
        m
    } else if let Some(&(_, a, b)) = left.iter().find(|(_, a, b)| a[0] < JOIN || b[0] < JOIN) {
        if a[0] < JOIN { a } else { b }
    } else {
        left[0].1
    };

    let mut at = start;
    let mut pieces = Vec::new();
    let mut walked = Vec::new();
    while !left.is_empty() {
        let k = left
            .iter()
            .position(|&(_, a, b)| near(a, at) || near(b, at))?;
        let (f, a, b) = left.swap_remove(k);
        let end = if near(a, at) { b } else { a };
        let arc_centre = match solid.shape(f) {
            Surface::Sphere { frame, .. } => Some([0., frame.origin[i]]),
            Surface::Torus { frame, major, .. } => Some([*major, frame.origin[i]]),
            _ => None,
        };
        let m = middle(f)?;
        let bow = arc_centre.map(|c| {
            let ang = |p: P2| (p[1] - c[1]).atan2(p[0] - c[0]);
            let sweep_m = (ang(m) - ang(at)).rem_euclid(TAU);
            let sweep_end = (ang(end) - ang(at)).rem_euclid(TAU);
            // The way round that passes the face's own middle (handles arcs > 180 deg).
            let ccw = sweep_m < sweep_end;
            Bow { centre: c, ccw }
        });
        let piece = Piece {
            curve: 0,
            start: at,
            end,
            bow,
        };
        walked.push((f, piece));
        pieces.push(piece);
        at = end;
    }

    // Whether both mouths lie on a cylindrical wall outside `faces` (e.g. a raised bead,
    // groove, or bell mouth intersecting a cylinder), where direct-chord closure avoids
    // plugging the cylinder's interior.
    let mouths_on_cyl = mouths.len() == 2
        && (mouths[0][0] - mouths[1][0]).abs() < JOIN
        && mouths.iter().all(|&m| {
            faces.iter().any(|&f| {
                solid.part.faces[f]
                    .loops
                    .iter()
                    .flat_map(|l| &l.edges)
                    .any(|(e, _)| {
                        ring(e)
                            && near(section(&solid.part.edges[*e].start), m)
                            && solid.edge_faces(*e).iter().any(|n| {
                                !faces.contains(n)
                                    && matches!(solid.shape(*n), Surface::Cylinder { .. })
                            })
                    })
            })
        });

    let (outline, adds) = close_and_classify(
        solid,
        axis,
        centre,
        start,
        at,
        &pieces,
        &walked,
        seed_adds,
        mouths_on_cyl,
    )?;
    if has_surface_bosses && !adds {
        return None;
    }
    let centre = centre.map(tidy);
    Some((
        Turned {
            adds,
            axis,
            centre,
            outline,
            voids: Vec::new(),
        },
        faces,
    ))
}

/// Closes a walked section chain (via the axis or directly between two mouths for a hollow
/// ring) and checks that every walked face's outward normal agrees on whether the loop adds
/// material or removes it.
#[allow(clippy::too_many_arguments)]
fn close_and_classify(
    solid: &Solid,
    axis: Axis,
    centre: P2,
    start: P2,
    at: P2,
    pieces: &[Piece],
    walked: &[(usize, Piece)],
    seed_adds: bool,
    prefer_direct: bool,
) -> Option<(Loop, bool)> {
    let build = |closing: &[P2]| -> Option<Loop> {
        let mut all = pieces.to_vec();
        for w in closing.windows(2) {
            if dist(w[0], w[1]) > JOIN {
                all.push(Piece::line(w[0], w[1]));
            }
        }
        if all.len() < 2 {
            return None;
        }
        let outline = Loop { pieces: all };
        let area = outline.area();
        if area.abs() < 1e-6 {
            return None;
        }
        let outline = if area < 0. {
            Loop {
                pieces: outline.pieces.iter().rev().map(|p| p.reversed()).collect(),
            }
        } else {
            outline
        };
        if has_self_intersection(&outline) {
            return None;
        }
        Some(outline)
    };

    let classify = |outline: &Loop| -> Option<bool> {
        let mut agreed: Option<bool> = None;
        for (f, piece) in walked {
            let n2 = face_normal_2d(solid, axis, centre, *f, piece)?;
            let q = piece.at(0.5);
            let span = piece.length();
            // Step down the probe distance if a larger step crosses a thin opposite wall.
            let mut face_adds = None;
            for scale in [0.05, 0.005, 0.0005] {
                let eps = (span * scale).clamp(1e-5, 0.05);
                let in_minus = outline.contains([q[0] - eps * n2[0], q[1] - eps * n2[1]]);
                let in_plus = outline.contains([q[0] + eps * n2[0], q[1] + eps * n2[1]]);
                if in_minus != in_plus {
                    face_adds = Some(in_minus);
                    break;
                }
            }
            let face_adds = face_adds?;
            if let Some(prev) = agreed {
                if prev != face_adds {
                    return None;
                }
            } else {
                agreed = Some(face_adds);
            }
        }
        Some(agreed.unwrap_or(seed_adds))
    };

    let mut candidates: Vec<Loop> = Vec::new();
    if dist(at, start) <= JOIN {
        if let Some(l) = build(&[]) {
            candidates.push(l);
        }
    } else if start[0] < JOIN || at[0] < JOIN {
        if let Some(l) = build(&[at, [0., at[1]], [0., start[1]], start]) {
            candidates.push(l);
        }
    } else {
        let direct = (pieces.len() >= 2
            && ((at[0] - start[0]).abs() < JOIN || (at[1] - start[1]).abs() < JOIN))
            .then(|| build(&[at, start]))
            .flatten();
        let via_axis = ((at[1] - start[1]).abs() > JOIN)
            .then(|| build(&[at, [0., at[1]], [0., start[1]], start]))
            .flatten();
        if prefer_direct {
            candidates.extend(direct);
            candidates.extend(via_axis);
        } else {
            candidates.extend(via_axis);
            candidates.extend(direct);
        }
    }

    for cand in candidates {
        if let Some(adds) = classify(&cand) {
            return Some((cand, adds));
        }
    }
    None
}

/// Outward unit normal of `face` in the 2D `(r, t)` section plane at the midpoint of `piece`.
fn face_normal_2d(solid: &Solid, axis: Axis, centre: P2, face: usize, piece: &Piece) -> Option<P2> {
    let i = axis.index();
    let (p, n) = solid.outward(face)?;
    let f2 = flatten(axis, p);
    let r_vec = [f2[0] - centre[0], f2[1] - centre[1]];
    let r = r_vec[0].hypot(r_vec[1]);
    let [u, v] = crate::solid::across(axis);
    let nr = if r > JOIN {
        (r_vec[0] * n[u] + r_vec[1] * n[v]) / r
    } else {
        0.
    };
    let n2_p = [nr, n[i]];
    let len_p = n2_p[0].hypot(n2_p[1]);
    if len_p < 1e-9 {
        return None;
    }
    let n2_p = [n2_p[0] / len_p, n2_p[1] / len_p];
    // For curved surfaces (sphere/torus), orient the analytical normal at piece.at(0.5)
    // using the sign of the face's outward normal at `p`.
    let curved_centre = match solid.shape(face) {
        Surface::Sphere { frame, .. } => Some([0., frame.origin[i]]),
        Surface::Torus { frame, major, .. } => Some([*major, frame.origin[i]]),
        _ => None,
    };
    if let Some(c) = curved_centre {
        let q = piece.at(0.5);
        let p_sec = [r, p[i]];
        let dir_p = [p_sec[0] - c[0], p_sec[1] - c[1]];
        let sign = if dir_p[0] * n2_p[0] + dir_p[1] * n2_p[1] >= 0. {
            1.
        } else {
            -1.
        };
        let dir_q = [q[0] - c[0], q[1] - c[1]];
        let lq = dir_q[0].hypot(dir_q[1]);
        (lq > 1e-9).then(|| [sign * dir_q[0] / lq, sign * dir_q[1] / lq])
    } else {
        Some(n2_p)
    }
}

/// Checks whether any two non-adjacent pieces cross, touch, or collinearly overlap, or any
/// two adjacent straight pieces fold directly back over each other.
fn has_self_intersection(outline: &Loop) -> bool {
    let n = outline.pieces.len();
    for (a, pa) in outline.pieces.iter().enumerate() {
        let pb_next = &outline.pieces[(a + 1) % n];
        // Reject a 180-degree fold-back between two adjacent straight edges.
        if pa.bow.is_none() && pb_next.bow.is_none() {
            let va = [pa.end[0] - pa.start[0], pa.end[1] - pa.start[1]];
            let vb = [
                pb_next.end[0] - pb_next.start[0],
                pb_next.end[1] - pb_next.start[1],
            ];
            let la = va[0].hypot(va[1]);
            let lb = vb[0].hypot(vb[1]);
            if la > 1e-9 && lb > 1e-9 && (va[0] * vb[0] + va[1] * vb[1]) / (la * lb) < -1. + 1e-9 {
                return true;
            }
        }
    }
    // Discretize arcs into short chords so crossings between straight closing edges and
    // curved sphere/torus segments are caught uniformly.
    let mut segs: Vec<(usize, P2, P2)> = Vec::new();
    for (idx, p) in outline.pieces.iter().enumerate() {
        if p.bow.is_none() {
            segs.push((idx, p.start, p.end));
        } else {
            const STEPS: usize = 8;
            let mut prev = p.start;
            for s in 1..=STEPS {
                let next = if s == STEPS {
                    p.end
                } else {
                    p.at(s as f64 / STEPS as f64)
                };
                segs.push((idx, prev, next));
                prev = next;
            }
        }
    }
    let cross2 =
        |a: P2, b: P2, c: P2| (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    let on_seg = |a: P2, b: P2, p: P2, tol_len: f64| {
        p[0] >= a[0].min(b[0]) - tol_len
            && p[0] <= a[0].max(b[0]) + tol_len
            && p[1] >= a[1].min(b[1]) - tol_len
            && p[1] <= a[1].max(b[1]) + tol_len
    };
    for (i, &(ia, p1, p2)) in segs.iter().enumerate() {
        let la = (p2[0] - p1[0]).hypot(p2[1] - p1[1]);
        if la < 1e-9 {
            continue;
        }
        for &(ib, p3, p4) in &segs[(i + 1)..] {
            // Skip segments belonging to the same or adjacent original pieces.
            if ia == ib || (ia + 1) % n == ib || (ib + 1) % n == ia {
                continue;
            }
            let lb = (p4[0] - p3[0]).hypot(p4[1] - p3[1]);
            if lb < 1e-9 {
                continue;
            }
            let tol = 1e-9 * la * lb;
            let tol_len = 1e-7 * la.max(lb);
            let d1 = cross2(p1, p2, p3);
            let d2 = cross2(p1, p2, p4);
            let d3 = cross2(p3, p4, p1);
            let d4 = cross2(p3, p4, p2);
            if ((d1 > tol && d2 < -tol) || (d1 < -tol && d2 > tol))
                && ((d3 > tol && d4 < -tol) || (d3 < -tol && d4 > tol))
            {
                return true;
            }
            // Catch collinear overlaps and T-junction vertex touches on non-adjacent edges.
            if (d1.abs() <= tol && on_seg(p1, p2, p3, tol_len))
                || (d2.abs() <= tol && on_seg(p1, p2, p4, tol_len))
                || (d3.abs() <= tol && on_seg(p3, p4, p1, tol_len))
                || (d4.abs() <= tol && on_seg(p3, p4, p2, tol_len))
            {
                return true;
            }
        }
    }
    false
}

fn same_surface(solid: &Solid, axis: Axis, a: usize, b: usize) -> bool {
    let close = |a: f64, b: f64| (a - b).abs() < JOIN;
    let at = |a: V3, b: V3| (0..3).all(|i| close(a[i], b[i]));
    match (solid.shape(a), solid.shape(b)) {
        (
            Surface::Sphere {
                frame: f,
                radius: r,
            },
            Surface::Sphere {
                frame: g,
                radius: s,
            },
        ) => at(f.origin, g.origin) && close(*r, *s),
        (
            Surface::Torus {
                frame: f,
                major: m,
                minor: r,
            },
            Surface::Torus {
                frame: g,
                major: n,
                minor: s,
            },
        ) => {
            dot(f.z, g.z).abs() > 1. - 1e-9
                && at(f.origin, g.origin)
                && close(*m, *n)
                && close(*r, *s)
        }
        (
            Surface::Cylinder {
                frame: f,
                radius: r,
            },
            Surface::Cylinder {
                frame: g,
                radius: s,
            },
        ) => {
            dot(f.z, g.z).abs() > 1. - 1e-9
                && near(flatten(axis, f.origin), flatten(axis, g.origin))
                && close(*r, *s)
        }
        (Surface::Plane { frame: f }, Surface::Plane { frame: g }) => {
            dot(f.z, g.z).abs() > 1. - 1e-9 && dot(sub(f.origin, g.origin), f.z).abs() < JOIN
        }
        (
            Surface::Cone {
                frame: f,
                radius: r,
                semi_angle: a,
            },
            Surface::Cone {
                frame: g,
                radius: s,
                semi_angle: b,
            },
        ) => {
            let align = dot(f.z, g.z);
            if align.abs() <= 1. - 1e-9 || !near(flatten(axis, f.origin), flatten(axis, g.origin)) {
                return false;
            }
            if (a.tan() - align.signum() * b.tan()).abs() >= 1e-6 {
                return false;
            }
            let t = dot(sub(f.origin, g.origin), g.z);
            ((s + t * b.tan()) - r).abs() < JOIN
        }
        _ => false,
    }
}

/// The curve in which a trimmed end's faces meet a plane through the axis, going outward.
struct Slope {
    inner: P2,
    outer: P2,
    bow: Option<Bow>,
    face: usize,
}

/// What an outline's ends are trimmed to, as the corners of a hexagonal nut or the tips of a
/// sprocket's teeth are: the shape that stays, and the faces that it leaves.
pub fn crowns(solid: &Solid, axis: Axis, rest: &BTreeSet<usize>) -> Vec<(Turned, BTreeSet<usize>)> {
    let i = axis.index();
    let mut d = [0.; 3];
    d[i] = 1.;
    let mut groups: Vec<(P2, BTreeSet<usize>, [Option<Slope>; 2])> = Vec::new();
    for f in rest.iter().copied() {
        let (frame, round) = match solid.shape(f) {
            Surface::Cone { frame, .. } => (frame, None),
            Surface::Torus { frame, major, .. } => (frame, Some([*major, frame.origin[i]])),
            _ => continue,
        };
        let centre = flatten(axis, frame.origin);
        let Some((p, n)) = solid.outward(f) else {
            continue;
        };
        let from = sub(flatten3(axis, p), flatten3(axis, frame.origin));
        if dot(frame.z, d).abs() < 1. - 1e-9 || dot(from, n) <= 0. || n[i].abs() < 1e-9 {
            continue;
        }
        let up = usize::from(n[i] > 0.);
        let k = groups
            .iter()
            .position(|g| near(g.0, centre))
            .unwrap_or_else(|| {
                groups.push((centre, BTreeSet::new(), [None, None]));
                groups.len() - 1
            });
        let section = |p: &V3| [dist(flatten(axis, *p), centre), p[i]];
        let edges = solid.part.faces[f].loops.iter().flat_map(|l| &l.edges);
        let points: Vec<P2> = edges
            .flat_map(|(e, _)| solid.part.edges[*e].samples.iter().map(section))
            .collect();
        let by = |a: &&P2, b: &&P2| a[0].total_cmp(&b[0]);
        let (Some(a), Some(b)) = (points.iter().min_by(by), points.iter().max_by(by)) else {
            continue;
        };
        let g = &mut groups[k];
        match &mut g.2[up] {
            Some(s) if same_surface(solid, axis, s.face, f) => {
                if a[0] < s.inner[0] {
                    s.inner = *a;
                }
                if b[0] > s.outer[0] {
                    s.outer = *b;
                }
            }
            // Two slopes on one end need more than one curve, which this doesn't do.
            Some(_) => continue,
            none => {
                let bow = round.map(|c| {
                    let m = section(&p);
                    let turn = (a[0] - c[0]) * (m[1] - c[1]) - (a[1] - c[1]) * (m[0] - c[0]);
                    Bow {
                        centre: c,
                        ccw: turn > 0.,
                    }
                });
                *none = Some(Slope {
                    inner: *a,
                    outer: *b,
                    bow,
                    face: f,
                });
            }
        }
        g.1.insert(f);
    }
    groups
        .into_iter()
        .map(|(centre, faces, [down, up])| {
            let reach = [&down, &up]
                .into_iter()
                .flatten()
                .map(|s| s.outer[0])
                .fold(0., f64::max);
            let (far, lo, hi) = (
                tidy(reach + 1.),
                tidy(solid.lo[i] - 1.),
                tidy(solid.hi[i] + 1.),
            );
            let mut pieces: Vec<Piece> = Vec::new();
            let mut at = [0., lo];
            let mut go = |to: P2, bow: Option<Bow>| {
                pieces.push(Piece {
                    curve: 0,
                    start: at,
                    end: to,
                    bow,
                });
                at = to;
            };
            // Up the outside, and round each trimmed end.
            if let Some(s) = down {
                let (inner, outer) = (s.inner, s.outer);
                go([inner[0], lo], None);
                go(inner, None);
                go(outer, s.bow);
                go([far, outer[1]], None);
            } else {
                go([far, lo], None);
            }
            if let Some(s) = up {
                let (inner, outer) = (s.inner, s.outer);
                go([far, outer[1]], None);
                go(outer, None);
                go(inner, s.bow.map(|b| Bow { ccw: !b.ccw, ..b }));
                go([inner[0], hi], None);
            } else {
                go([far, hi], None);
            }
            go([0., hi], None);
            go([0., lo], None);
            let round = Turned {
                adds: true,
                axis,
                centre: centre.map(tidy),
                outline: Loop { pieces },
                voids: Vec::new(),
            };
            (round, faces)
        })
        .collect()
}

/// A point with its place along the axis left out.
fn flatten3(axis: Axis, mut p: V3) -> V3 {
    p[axis.index()] = 0.;
    p
}

/// One directed `(r, t)` boundary piece of a revolved section, oriented with material on its left.
struct RevolvedSeg {
    piece: Piece,
    faces: Vec<usize>,
    has_non_cyl: bool,
    /// Representative face and outward flag for straight coaxial surfaces (`Cylinder`/`Cone`),
    /// used to bridge gaps cut across a single surface by a side slot or intersecting plate.
    surface_key: Option<(usize, bool)>,
}

/// Plans a part whose primary stock is revolved about a principal axis (even when sliced by
/// windows, wedges, slots, or augmented with axial/side extrudes and holes).
pub fn plan(
    found: &Recognised,
    solid: &Solid,
    checker: &Checker,
) -> Result<(Block, usize), String> {
    let drills: BTreeSet<usize> = found.holes.iter().flat_map(|h| h.faces.clone()).collect();
    let mut candidates: Vec<(Axis, P2)> = Vec::new();
    for axis in [Axis::Z, Axis::Y, Axis::X] {
        let i = axis.index();
        let mut rim_cone_centres: Vec<P2> = Vec::new();
        for f in 0..solid.part.faces.len() {
            if drills.contains(&f) && matches!(solid.shape(f), Surface::Cone { .. }) {
                continue;
            }
            let (centre, is_rim) = match solid.shape(f) {
                Surface::Cone { frame, .. } if frame.z[i].abs() > 1. - 1e-9 => {
                    (flatten(axis, frame.origin), solid.rim(f, axis).is_some())
                }
                Surface::Torus { frame, .. }
                    if frame.z[i].abs() > 1. - 1e-9 && solid.rim(f, axis).is_none() =>
                {
                    (flatten(axis, frame.origin), false)
                }
                Surface::Sphere { frame, .. } if solid.rim(f, axis).is_none() => {
                    (flatten(axis, frame.origin), false)
                }
                _ => continue,
            };
            if is_rim {
                if !rim_cone_centres.iter().any(|c| near(*c, centre)) {
                    rim_cone_centres.push(centre);
                }
            } else if !candidates
                .iter()
                .any(|(a, c)| *a == axis && near(*c, centre))
            {
                candidates.push((axis, centre));
            }
        }
        // Large bevelled vessels (whose only cones are corner bevels between cylinders and
        // caps) have `rim(f, axis).is_some()` on every cone; still try them when at least 3
        // coaxial curved faces share that axis.
        for centre in rim_cone_centres {
            if candidates
                .iter()
                .any(|(a, c)| *a == axis && near(*c, centre))
            {
                continue;
            }
            let curved_count = (0..solid.part.faces.len())
                .filter(|&f| match solid.shape(f) {
                    Surface::Cylinder { frame, .. }
                    | Surface::Cone { frame, .. }
                    | Surface::Torus { frame, .. } => {
                        frame.z[i].abs() > 1. - 1e-9 && near(flatten(axis, frame.origin), centre)
                    }
                    Surface::Sphere { frame, .. } => near(flatten(axis, frame.origin), centre),
                    _ => false,
                })
                .count();
            if curved_count >= 3 {
                candidates.push((axis, centre));
            }
        }
    }
    if candidates.is_empty() {
        return Err("it has no revolved stock".into());
    }

    let mut best: Option<(Block, usize)> = None;
    let mut last_err = String::from("it isn't a revolved stock");
    for (axis, centre) in candidates {
        match plan_about(found, solid, axis, centre, checker).and_then(|b| checker.finish(b)) {
            Ok(done) => {
                if best.as_ref().is_none_or(|cur| done.0.cost() < cur.0.cost()) {
                    best = Some(done);
                }
            }
            Err(e) => last_err = e,
        }
    }
    best.ok_or(last_err)
}

fn plan_about(
    found: &Recognised,
    solid: &Solid,
    axis: Axis,
    centre: P2,
    checker: &Checker,
) -> Result<Block, String> {
    let (turned_items, explained) = revolved_stock(solid, axis, centre, &BTreeSet::new(), &[])
        .ok_or_else(|| "couldn't reconstruct a closed revolved stock".to_string())?;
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
    let mut block = Block {
        solids: Vec::new(),
        lofts: Vec::new(),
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
        turned: turned_items,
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
    Ok(block)
}

/// Reconstructs closed revolved stock loops (and internal cavities) about `(axis, centre)`,
/// returning `(turned_items, explained_faces)`. Faces in `leave` belong to something else, such
/// as a bent lead, and `leads` are the radii at which one comes in along the axis: the stock is
/// closed across the end of it.
pub fn revolved_stock(
    solid: &Solid,
    axis: Axis,
    centre: P2,
    leave: &BTreeSet<usize>,
    leads: &[f64],
) -> Option<(Vec<Turned>, BTreeSet<usize>)> {
    let segs = build_revolved_segs(solid, axis, centre, leave, leads);
    if !segs.iter().any(|s| s.has_non_cyl) {
        return None;
    }

    // Chain directed pieces into closed loops.
    let closed = chain_revolved_loops(segs);
    if closed.is_empty() {
        return None;
    }

    let mut outers: Vec<(Turned, BTreeSet<usize>)> = Vec::new();
    let mut cavities: Vec<(Loop, BTreeSet<usize>)> = Vec::new();
    for (outline, area, faces, has_non_cyl) in closed {
        if area > 0. {
            if !has_non_cyl {
                continue;
            }
            outers.push((
                Turned {
                    adds: true,
                    axis,
                    centre: centre.map(tidy),
                    outline,
                    voids: Vec::new(),
                },
                faces,
            ));
        } else {
            cavities.push((outline, faces));
        }
    }
    if outers.is_empty() {
        return None;
    }

    // Fold any internal CW cavity strictly inside an additive revolved loop into the
    // smallest containing outer's `voids`.
    for (cav, cav_faces) in cavities {
        let Some(probe) = cav.pieces.first().map(|p| p.at(0.5)) else {
            continue;
        };
        if let Some((outer, outer_faces)) = outers
            .iter_mut()
            .filter(|(t, _)| {
                t.outline.contains(probe)
                    && cav.pieces.iter().all(|p| t.outline.contains(p.at(0.5)))
            })
            .min_by(|(a, _), (b, _)| a.outline.area().total_cmp(&b.outline.area()))
        {
            outer.voids.push(cav);
            outer_faces.extend(cav_faces);
        }
    }

    let mut explained = BTreeSet::new();
    let mut turned_items = Vec::with_capacity(outers.len());
    for (t, fs) in outers {
        explained.extend(fs);
        turned_items.push(t);
    }
    Some((turned_items, explained))
}

fn build_revolved_segs(
    solid: &Solid,
    axis: Axis,
    centre: P2,
    leave: &BTreeSet<usize>,
    leads: &[f64],
) -> Vec<RevolvedSeg> {
    let i = axis.index();
    let [u, v] = across(axis);
    let section = |p: &V3| [dist(flatten(axis, *p), centre), p[i]];
    let is_ring = |e: usize| {
        let edge = &solid.part.edges[e];
        if matches!(edge.curve, Curve::Line { .. }) || edge.samples.is_empty() {
            return false;
        }
        let at = section(&edge.start);
        dist(section(&edge.end), at) < ROUGH
            && edge.samples.iter().all(|p| dist(section(p), at) < ROUGH)
    };
    let outward_2d = |f: usize| -> Option<(V3, P2)> {
        let (p, n) = solid.outward(f)?;
        let f2 = flatten(axis, p);
        let rv = [f2[0] - centre[0], f2[1] - centre[1]];
        let r = rv[0].hypot(rv[1]);
        let nr = if r > JOIN {
            (rv[0] * n[u] + rv[1] * n[v]) / r
        } else {
            0.
        };
        let n2 = [nr, n[i]];
        let len = n2[0].hypot(n2[1]);
        (len > 1e-9).then_some((p, [n2[0] / len, n2[1] / len]))
    };

    // Group 1D-parameterized coaxial surfaces by `(representative_face, outward_flag)`.
    let mut cyl_groups: Vec<SpanGroupEntry> = Vec::new();
    let mut cone_groups: Vec<SpanGroupEntry> = Vec::new();
    let mut sphere_groups: Vec<SpanGroupEntry> = Vec::new();
    let mut torus_groups: Vec<SpanGroupEntry> = Vec::new();
    let mut plane_groups: Vec<SpanGroupEntry> = Vec::new();
    let mut rejected_planes: Vec<(f64, bool)> = Vec::new();
    let mut rejected_plane_ts: Vec<f64> = Vec::new();

    for f in (0..solid.part.faces.len()).filter(|f| !leave.contains(f)) {
        match solid.shape(f) {
            Surface::Cylinder { frame, .. } => {
                if frame.z[i].abs() <= 1. - 1e-9 || !near(flatten(axis, frame.origin), centre) {
                    continue;
                }
                let Some((_, n2)) = outward_2d(f) else {
                    continue;
                };
                let (t_lo, t_hi) = solid.span(f, axis);
                if t_hi - t_lo <= JOIN {
                    continue;
                }
                let out_r = n2[0] > 0.;
                push_span_group(&mut cyl_groups, solid, axis, f, out_r, t_lo, t_hi);
            }
            Surface::Cone { frame, .. } => {
                if frame.z[i].abs() <= 1. - 1e-9 || !near(flatten(axis, frame.origin), centre) {
                    continue;
                }
                let Some((_, n2)) = outward_2d(f) else {
                    continue;
                };
                let (t_lo, t_hi) = solid.span(f, axis);
                if t_hi - t_lo <= JOIN {
                    continue;
                }
                let out_r = n2[0] > 0.;
                push_span_group(&mut cone_groups, solid, axis, f, out_r, t_lo, t_hi);
            }
            Surface::Sphere { frame, radius } => {
                if !near(flatten(axis, frame.origin), centre) {
                    continue;
                }
                let Some((p, n2)) = outward_2d(f) else {
                    continue;
                };
                let c_t = frame.origin[i];
                let p_sec = section(&p);
                let out_rad = p_sec[0] * n2[0] + (p_sec[1] - c_t) * n2[1] > 0.;
                let (mut t_lo, mut t_hi) = face_t_span_with_mesh(solid, f, axis);
                // Snap sphere poles that lack an explicit pole vertex in edge bounds, while
                // preserving any genuine coaxial bore ring (`r > ROUGH`).
                let ring_ts: Vec<P2> = face_ring_pts(solid, f, &section, &is_ring);
                if t_lo - (c_t - radius) < 0.05 * radius
                    && !ring_ts
                        .iter()
                        .any(|&[r, t]| (t - t_lo).abs() < 0.05 * radius && r > ROUGH)
                {
                    t_lo = c_t - radius;
                }
                if (c_t + radius) - t_hi < 0.05 * radius
                    && !ring_ts
                        .iter()
                        .any(|&[r, t]| (t - t_hi).abs() < 0.05 * radius && r > ROUGH)
                {
                    t_hi = c_t + radius;
                }
                if t_hi - t_lo <= JOIN {
                    continue;
                }
                push_span_group(&mut sphere_groups, solid, axis, f, out_rad, t_lo, t_hi);
            }
            Surface::Torus {
                frame,
                major,
                minor,
            } => {
                if frame.z[i].abs() <= 1. - 1e-9 || !near(flatten(axis, frame.origin), centre) {
                    continue;
                }
                let Some((p, n2)) = outward_2d(f) else {
                    continue;
                };
                let c = [*major, frame.origin[i]];
                let p_sec = section(&p);
                let out_rad = (p_sec[0] - c[0]) * n2[0] + (p_sec[1] - c[1]) * n2[1] > 0.;
                let crossing = crate::pointed::crosses(solid.shape(f));
                let pole = crossing.then(|| crate::pointed::pole(*major, *minor));
                let Some((a_lo, a_hi)) =
                    torus_angle_span(solid, f, &section, &is_ring, c, p_sec, pole)
                else {
                    continue;
                };
                if (a_hi - a_lo) * minor <= JOIN {
                    continue;
                }
                push_span_group(&mut torus_groups, solid, axis, f, out_rad, a_lo, a_hi);
            }
            Surface::Plane { frame } => {
                if frame.z[i].abs() <= 1. - 1e-9 {
                    continue;
                }
                let Some((_, n2)) = outward_2d(f) else {
                    continue;
                };
                let t = frame.origin[i];
                let up = n2[1] > 0.;
                let ring_rs = plane_ring_radii(solid, f, &section, &is_ring);
                let Some(&max_ring_r) = ring_rs.last() else {
                    rejected_plane_ts.push(t);
                    continue;
                };
                let max_all_r = face_max_r(solid, f, &section);
                if max_all_r > max_ring_r + ROUGH {
                    rejected_planes.push((t, up));
                    rejected_plane_ts.push(t);
                    continue;
                }
                let mut added_any = false;
                let mut prev_r = 0.;
                for &r_hi in &ring_rs {
                    if r_hi - prev_r > JOIN
                        && plane_face_covers_ring(solid, f, axis, centre, 0.5 * (prev_r + r_hi))
                    {
                        push_span_group(&mut plane_groups, solid, axis, f, up, prev_r, r_hi);
                        added_any = true;
                    }
                    prev_r = r_hi;
                }
                if !added_any {
                    rejected_plane_ts.push(t);
                }
            }
            _ => {}
        }
    }

    let mut segs: Vec<RevolvedSeg> = Vec::new();

    for g in cyl_groups {
        let Surface::Cylinder { radius, .. } = *solid.shape(g.rep) else {
            continue;
        };
        for (t_lo, t_hi, faces) in merge_intervals(g.intervals, ROUGH) {
            let (start, end) = if g.outward {
                ([radius, t_lo], [radius, t_hi])
            } else {
                ([radius, t_hi], [radius, t_lo])
            };
            segs.push(RevolvedSeg {
                piece: Piece::line(start, end),
                faces,
                has_non_cyl: false,
                surface_key: Some((g.rep, g.outward)),
            });
        }
    }

    for g in cone_groups {
        let Surface::Cone {
            frame,
            radius,
            semi_angle,
        } = solid.shape(g.rep)
        else {
            continue;
        };
        let slope = frame.z[i].signum() * semi_angle.tan();
        let r_at = |t: f64| (radius + (t - frame.origin[i]) * slope).max(0.);
        for (t_lo, t_hi, faces) in merge_intervals(g.intervals, ROUGH) {
            let p_lo = [r_at(t_lo), t_lo];
            let p_hi = [r_at(t_hi), t_hi];
            let (start, end) = if g.outward {
                (p_lo, p_hi)
            } else {
                (p_hi, p_lo)
            };
            if dist(start, end) > JOIN {
                segs.push(RevolvedSeg {
                    piece: Piece::line(start, end),
                    faces,
                    has_non_cyl: true,
                    surface_key: Some((g.rep, g.outward)),
                });
            }
        }
    }

    for g in sphere_groups {
        let Surface::Sphere { frame, radius } = solid.shape(g.rep) else {
            continue;
        };
        let c = [0., frame.origin[i]];
        let r_at = |t: f64| (radius * radius - (t - c[1]).powi(2)).max(0.).sqrt();
        for (t_lo, t_hi, faces) in merge_intervals(g.intervals, ROUGH) {
            let p_lo = [r_at(t_lo), t_lo];
            let p_hi = [r_at(t_hi), t_hi];
            let (start, end, ccw) = if g.outward {
                (p_lo, p_hi, true)
            } else {
                (p_hi, p_lo, false)
            };
            if dist(start, end) > JOIN {
                segs.push(RevolvedSeg {
                    piece: Piece {
                        curve: 0,
                        start,
                        end,
                        bow: Some(Bow { centre: c, ccw }),
                    },
                    faces,
                    has_non_cyl: true,
                    surface_key: None,
                });
            }
        }
    }

    for g in torus_groups {
        let Surface::Torus {
            frame,
            major,
            minor,
        } = solid.shape(g.rep)
        else {
            continue;
        };
        let c = [*major, frame.origin[i]];
        let pt_at = |ang: f64| {
            let (s, co) = ang.sin_cos();
            [c[0] + minor * co, c[1] + minor * s]
        };
        let ang_tol = (ROUGH / minor.max(1e-3)).max(1e-4);
        for (a_lo, a_hi, faces) in merge_circle_intervals(g.intervals, ang_tol) {
            let sweep = a_hi - a_lo;
            if sweep >= TAU - 1e-3 {
                // Split full 360-deg circle into two semicircles so start != end.
                let mid = a_lo + std::f64::consts::PI;
                let (p0, p1) = (pt_at(a_lo), pt_at(mid));
                let ccw = g.outward;
                let (a, b) = if ccw { (p0, p1) } else { (p1, p0) };
                segs.push(RevolvedSeg {
                    piece: Piece {
                        curve: 0,
                        start: a,
                        end: b,
                        bow: Some(Bow { centre: c, ccw }),
                    },
                    faces: faces.clone(),
                    has_non_cyl: true,
                    surface_key: None,
                });
                segs.push(RevolvedSeg {
                    piece: Piece {
                        curve: 0,
                        start: b,
                        end: a,
                        bow: Some(Bow { centre: c, ccw }),
                    },
                    faces,
                    has_non_cyl: true,
                    surface_key: None,
                });
            } else {
                let (start, end, ccw) = if g.outward {
                    (pt_at(a_lo), pt_at(a_hi), true)
                } else {
                    (pt_at(a_hi), pt_at(a_lo), false)
                };
                if dist(start, end) > JOIN {
                    segs.push(RevolvedSeg {
                        piece: Piece {
                            curve: 0,
                            start,
                            end,
                            bow: Some(Bow { centre: c, ccw }),
                        },
                        faces,
                        has_non_cyl: true,
                        surface_key: None,
                    });
                }
            }
        }
    }

    // Snapshot the non-plane wall segments so we can reject cut-floor/ceiling planes
    // (such as cutaway windows or side-slot walls) whose rings land strictly in the
    // axial interior of a coaxial cylinder/cone/sphere/torus wall.
    let wall_pieces: Vec<Piece> = segs.iter().map(|s| s.piece).collect();
    let hits_wall_interior = |pt: P2| {
        pt[0] > ROUGH
            && wall_pieces.iter().any(|w| {
                dist(pt, w.start) > ROUGH && dist(pt, w.end) > ROUGH && w.distance(pt).0 < ROUGH
            })
    };

    for g in plane_groups {
        let Surface::Plane { frame } = solid.shape(g.rep) else {
            continue;
        };
        let t = frame.origin[i];
        // Don't absorb an inner island of a rejected non-circular plane (e.g. a square base
        // plate's top face split by a circular skirt).
        if rejected_planes
            .iter()
            .any(|&(rt, rup)| rup == g.outward && (rt - t).abs() < ROUGH)
        {
            continue;
        }
        for (r_lo, r_hi, faces) in merge_intervals(g.intervals, ROUGH) {
            if hits_wall_interior([r_lo, t]) || hits_wall_interior([r_hi, t]) {
                continue;
            }
            // For nt = +1 (top cap), material is below so tangent is (-1, 0): r_hi -> r_lo.
            // For nt = -1 (bottom cap), material is above so tangent is (+1, 0): r_lo -> r_hi.
            let (start, end) = if g.outward {
                ([r_hi, t], [r_lo, t])
            } else {
                ([r_lo, t], [r_hi, t])
            };
            if dist(start, end) > JOIN {
                segs.push(RevolvedSeg {
                    piece: Piece::line(start, end),
                    faces,
                    has_non_cyl: false,
                    surface_key: None,
                });
            }
        }
    }

    if !segs.iter().any(|s| s.has_non_cyl) {
        return Vec::new();
    }

    close_across_leads(&mut segs, leads);

    // Bridge gaps on a single coaxial cylinder/cone surface interrupted by a transverse
    // slot or intersecting plate, prune uncloseable dead-end branches, close axis/plane
    // gaps, and resolve buried straight-wall corners.
    bridge_same_surface_gaps(&mut segs, solid, axis);
    prune_dead_ends(&mut segs, &rejected_plane_ts, (solid.lo[i], solid.hi[i]));
    close_axis_and_plane_gaps(&mut segs, &rejected_plane_ts);
    bridge_buried_corners(&mut segs, (solid.lo[i], solid.hi[i]));
    segs
}

struct SpanGroupEntry {
    rep: usize,
    outward: bool,
    intervals: Vec<(f64, f64, usize)>,
}

fn push_span_group(
    groups: &mut Vec<SpanGroupEntry>,
    solid: &Solid,
    axis: Axis,
    face: usize,
    outward: bool,
    lo: f64,
    hi: f64,
) {
    if let Some(g) = groups
        .iter_mut()
        .find(|g| g.outward == outward && same_surface(solid, axis, g.rep, face))
    {
        g.intervals.push((lo, hi, face));
    } else {
        groups.push(SpanGroupEntry {
            rep: face,
            outward,
            intervals: vec![(lo, hi, face)],
        });
    }
}

fn merge_intervals(mut raw: Vec<(f64, f64, usize)>, tol: f64) -> Vec<(f64, f64, Vec<usize>)> {
    raw.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    let mut out: Vec<(f64, f64, Vec<usize>)> = Vec::new();
    for (lo, hi, f) in raw {
        if let Some(last) = out.last_mut()
            && lo <= last.1 + tol
        {
            last.1 = last.1.max(hi);
            if !last.2.contains(&f) {
                last.2.push(f);
            }
        } else {
            out.push((lo, hi, vec![f]));
        }
    }
    out
}

fn merge_circle_intervals(raw: Vec<(f64, f64, usize)>, tol: f64) -> Vec<(f64, f64, Vec<usize>)> {
    // Normalize each arc to start in [0, TAU) with a_hi >= a_lo.
    let norm: Vec<(f64, f64, usize)> = raw
        .into_iter()
        .map(|(a, b, f)| {
            let s = a.rem_euclid(TAU);
            let sweep = (b - a).clamp(0., TAU);
            (s, s + sweep, f)
        })
        .collect();
    let mut merged = merge_intervals(norm, tol);
    // Keep the wrapping interval at the back so it continues swallowing every low-angle
    // interval it overlaps across the 0 / TAU seam.
    while merged.len() >= 2 {
        let last_hi = merged.last().unwrap().1;
        if last_hi - TAU + tol >= merged[0].0 {
            let (l_lo, l_hi, l_faces) = merged.pop().unwrap();
            let (_, f_hi, mut f_faces) = merged.remove(0);
            for f in l_faces {
                if !f_faces.contains(&f) {
                    f_faces.push(f);
                }
            }
            let new_hi = l_hi.max(f_hi + TAU).min(l_lo + TAU);
            merged.push((l_lo, new_hi, f_faces));
        } else {
            break;
        }
    }
    merged
}

fn face_t_span_with_mesh(solid: &Solid, f: usize, axis: Axis) -> (f64, f64) {
    let i = axis.index();
    let (mut lo, mut hi) = solid.span(f, axis);
    if let Some(m) = &solid.meshes[f] {
        for p in &m.points {
            lo = lo.min(p[i]);
            hi = hi.max(p[i]);
        }
    }
    (lo, hi)
}

fn face_ring_pts(
    solid: &Solid,
    f: usize,
    section: &impl Fn(&V3) -> P2,
    is_ring: &impl Fn(usize) -> bool,
) -> Vec<P2> {
    let mut out = Vec::new();
    for l in &solid.part.faces[f].loops {
        for &(e, _) in &l.edges {
            if is_ring(e) {
                let pt = section(&solid.part.edges[e].start);
                if !out.iter().any(|o| near(*o, pt)) {
                    out.push(pt);
                }
            }
        }
    }
    out
}

fn torus_angle_span(
    solid: &Solid,
    f: usize,
    section: &impl Fn(&V3) -> P2,
    is_ring: &impl Fn(usize) -> bool,
    centre: P2,
    mid_sec: P2,
    pole: Option<f64>,
) -> Option<(f64, f64)> {
    // Prefer exact coaxial ring boundary angles + face midpoint to handle both near-360°
    // arcs and coarsely tessellated full tori accurately.
    let mut ring_angs: Vec<f64> = Vec::new();
    for pt in face_ring_pts(solid, f, section, is_ring) {
        let a = (pt[1] - centre[1]).atan2(pt[0] - centre[0]).rem_euclid(TAU);
        if !ring_angs.iter().any(|&prev| {
            let d = (a - prev).abs();
            d.min(TAU - d) < 1e-3
        }) {
            ring_angs.push(a);
        }
    }
    // One that crosses the axis ends there where no ring ends it.
    if let Some(pole) = pole {
        let turn = |a: f64| (a + std::f64::consts::PI).rem_euclid(TAU) - std::f64::consts::PI;
        let m = turn((mid_sec[1] - centre[1]).atan2(mid_sec[0] - centre[0]));
        let mut ends: Vec<f64> = ring_angs.iter().map(|a| turn(*a)).collect();
        ends.extend([-pole, pole]);
        let below = ends
            .iter()
            .copied()
            .filter(|a| *a < m)
            .fold(-pole, f64::max);
        let above = ends.iter().copied().filter(|a| *a > m).fold(pole, f64::min);
        return Some((below, above));
    }
    if ring_angs.len() == 2 {
        let m_ang = (mid_sec[1] - centre[1])
            .atan2(mid_sec[0] - centre[0])
            .rem_euclid(TAU);
        let (a0, a1) = (ring_angs[0], ring_angs[1]);
        let sweep_01 = (a1 - a0).rem_euclid(TAU);
        let sweep_m = (m_ang - a0).rem_euclid(TAU);
        return if sweep_m < sweep_01 {
            Some((a0, a0 + sweep_01))
        } else {
            let sweep_10 = (a0 - a1).rem_euclid(TAU);
            Some((a1, a1 + sweep_10))
        };
    }
    let has_non_ring = solid.part.faces[f]
        .loops
        .iter()
        .flat_map(|l| &l.edges)
        .any(|&(e, _)| {
            !is_ring(e)
                && solid
                    .edge_faces(e)
                    .iter()
                    .any(|&n| n != f && !matches!(solid.shape(n), Surface::Torus { .. }))
        });
    if ring_angs.is_empty() && !has_non_ring {
        return Some((0., TAU));
    }

    // Fallback for a torus sliced by an off-axis cutout: measure the angular span from all
    // boundary and mesh samples.
    let mut angs: Vec<f64> = Vec::new();
    let mut add_pt = |p: &V3| {
        let s = section(p);
        let a = (s[1] - centre[1]).atan2(s[0] - centre[0]).rem_euclid(TAU);
        angs.push(a);
    };
    for l in &solid.part.faces[f].loops {
        for &(e, _) in &l.edges {
            let edge = &solid.part.edges[e];
            add_pt(&edge.start);
            add_pt(&edge.end);
            for p in &edge.samples {
                add_pt(p);
            }
        }
    }
    if let Some(m) = &solid.meshes[f] {
        for p in &m.points {
            add_pt(p);
        }
    }
    if angs.len() < 2 {
        return None;
    }
    angs.sort_by(f64::total_cmp);
    let mut best_gap = -1.0_f64;
    let mut best_idx = 0;
    for k in 0..angs.len() {
        let next = if k + 1 < angs.len() {
            angs[k + 1]
        } else {
            angs[0] + TAU
        };
        let gap = next - angs[k];
        if gap > best_gap {
            best_gap = gap;
            best_idx = k;
        }
    }
    if best_gap < 0.35 {
        return Some((0., TAU));
    }
    let start = angs[(best_idx + 1) % angs.len()];
    let end = angs[best_idx];
    let sweep = (end - start).rem_euclid(TAU);
    Some((start, start + sweep))
}

fn plane_ring_radii(
    solid: &Solid,
    f: usize,
    section: &impl Fn(&V3) -> P2,
    is_ring: &impl Fn(usize) -> bool,
) -> Vec<f64> {
    let mut rs: Vec<f64> = Vec::new();
    for l in &solid.part.faces[f].loops {
        for &(e, _) in &l.edges {
            if is_ring(e) {
                let r = section(&solid.part.edges[e].start)[0];
                if r > ROUGH && !rs.iter().any(|&prev| (prev - r).abs() < ROUGH) {
                    rs.push(r);
                }
            }
        }
    }
    rs.sort_by(f64::total_cmp);
    rs
}

fn face_max_r(solid: &Solid, f: usize, section: &impl Fn(&V3) -> P2) -> f64 {
    let mut max_r = 0.0_f64;
    for l in &solid.part.faces[f].loops {
        for &(e, _) in &l.edges {
            let edge = &solid.part.edges[e];
            max_r = max_r
                .max(section(&edge.start)[0])
                .max(section(&edge.end)[0]);
            for p in &edge.samples {
                max_r = max_r.max(section(p)[0]);
            }
        }
    }
    max_r
}

/// Tests whether an axis-normal planar face `f` contains any point on the circle of radius `r`
/// around `centre`, using `solid.meshes[f]` (exact 2D triangle test) with a loop-winding fallback.
fn plane_face_covers_ring(solid: &Solid, f: usize, axis: Axis, centre: P2, r: f64) -> bool {
    const N_SAMPLES: usize = 24;
    let probes: Vec<P2> = (0..N_SAMPLES)
        .map(|k| {
            let ang = (k as f64 + 0.37) * TAU / N_SAMPLES as f64;
            let (s, c) = ang.sin_cos();
            [centre[0] + r * c, centre[1] + r * s]
        })
        .collect();
    if let Some(m) = &solid.meshes[f] {
        let pts: Vec<P2> = m.points.iter().map(|p| flatten(axis, *p)).collect();
        for q in &probes {
            for tri in &m.triangles {
                if point_in_tri_2d(*q, pts[tri[0]], pts[tri[1]], pts[tri[2]]) {
                    return true;
                }
            }
        }
        return false;
    }
    // Fallback when face mesh is absent (e.g. synthetic unit tests).
    let polys: Vec<Vec<P2>> = solid.part.faces[f]
        .loops
        .iter()
        .map(|l| {
            let mut poly = Vec::new();
            for &(e, forward) in &l.edges {
                let edge = &solid.part.edges[e];
                if forward {
                    poly.push(flatten(axis, edge.start));
                    poly.extend(edge.samples.iter().map(|p| flatten(axis, *p)));
                } else {
                    poly.push(flatten(axis, edge.end));
                    poly.extend(edge.samples.iter().rev().map(|p| flatten(axis, *p)));
                }
            }
            poly
        })
        .collect();
    probes.iter().any(|&q| {
        let mut inside = false;
        for poly in &polys {
            if poly_even_odd(poly, q) {
                inside = !inside;
            }
        }
        inside
    })
}

fn point_in_tri_2d(p: P2, a: P2, b: P2, c: P2) -> bool {
    let cross = |u: P2, v: P2, w: P2| (v[0] - u[0]) * (w[1] - u[1]) - (v[1] - u[1]) * (w[0] - u[0]);
    let area = cross(a, b, c).abs();
    if area <= 1e-12 {
        return false;
    }
    let d1 = cross(a, b, p);
    let d2 = cross(b, c, p);
    let d3 = cross(c, a, p);
    let eps = 1e-9 * area.max(1.);
    let has_neg = d1 < -eps || d2 < -eps || d3 < -eps;
    let has_pos = d1 > eps || d2 > eps || d3 > eps;
    !(has_neg && has_pos)
}

fn poly_even_odd(poly: &[P2], q: P2) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let a = poly[i];
        let b = poly[j];
        if (a[1] > q[1]) != (b[1] > q[1]) {
            let x_cross = a[0] + (q[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
            if q[0] < x_cross {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

fn match_endpoints(segs: &[RevolvedSeg]) -> (Vec<bool>, Vec<bool>) {
    let n = segs.len();
    let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
    for a in 0..n {
        for b in 0..n {
            let d = dist(segs[a].piece.end, segs[b].piece.start);
            if d < ROUGH {
                pairs.push((d, a, b));
            }
        }
    }
    pairs.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)).then(x.2.cmp(&y.2)));
    let mut start_matched = vec![false; n];
    let mut end_matched = vec![false; n];
    for (_, a, b) in pairs {
        if !end_matched[a] && !start_matched[b] {
            end_matched[a] = true;
            start_matched[b] = true;
        }
    }
    (start_matched, end_matched)
}

/// Bridges two unmatched facing endpoints that lie on the exact same coaxial cylinder or cone
/// surface (e.g. a central bore cut in half by a transverse slot, or a cone interrupted by an
/// intersecting internal plate).
fn bridge_same_surface_gaps(segs: &mut Vec<RevolvedSeg>, solid: &Solid, axis: Axis) {
    loop {
        let (start_matched, end_matched) = match_endpoints(segs);
        let mut best: Option<(usize, usize, f64)> = None;
        for a in 0..segs.len() {
            if end_matched[a] || segs[a].piece.bow.is_some() {
                continue;
            }
            let Some((fa, out_a)) = segs[a].surface_key else {
                continue;
            };
            let da = [
                segs[a].piece.end[0] - segs[a].piece.start[0],
                segs[a].piece.end[1] - segs[a].piece.start[1],
            ];
            let la = da[0].hypot(da[1]);
            if la <= 1e-9 {
                continue;
            }
            let dir = [da[0] / la, da[1] / la];
            for b in 0..segs.len() {
                if b == a || start_matched[b] || segs[b].piece.bow.is_some() {
                    continue;
                }
                let Some((fb, out_b)) = segs[b].surface_key else {
                    continue;
                };
                if out_a != out_b || !same_surface(solid, axis, fa, fb) {
                    continue;
                }
                let gap = [
                    segs[b].piece.start[0] - segs[a].piece.end[0],
                    segs[b].piece.start[1] - segs[a].piece.end[1],
                ];
                let along = gap[0] * dir[0] + gap[1] * dir[1];
                let perp = (gap[0] * dir[1] - gap[1] * dir[0]).abs();
                if along > JOIN && perp < ROUGH && best.is_none_or(|(_, _, d)| along < d) {
                    best = Some((a, b, along));
                }
            }
        }
        let Some((a, b, _)) = best else {
            break;
        };
        let (keep, drop) = if a < b { (a, b) } else { (b, a) };
        let new_start = segs[a].piece.start;
        let new_end = segs[b].piece.end;
        let mut merged_faces = segs[a].faces.clone();
        for f in &segs[b].faces {
            if !merged_faces.contains(f) {
                merged_faces.push(*f);
            }
        }
        let has_non_cyl = segs[a].has_non_cyl || segs[b].has_non_cyl;
        let surface_key = segs[a].surface_key;
        segs[keep] = RevolvedSeg {
            piece: Piece::line(new_start, new_end),
            faces: merged_faces,
            has_non_cyl,
            surface_key,
        };
        segs.remove(drop);
    }
}

/// Removes dangling non-conical branches whose free endpoint cannot close on `r = 0`, on a
/// rejected axis-normal plane with a matching partner, or via a buried straight-ray corner
/// intersection with another unmatched segment (e.g. a rectangular base plate's bore, or a
/// deck's inner bore cylinder meeting a revolved ring).
fn prune_dead_ends(segs: &mut Vec<RevolvedSeg>, rejected_plane_ts: &[f64], t_bounds: (f64, f64)) {
    let max_reach = 0.25 * (t_bounds.1 - t_bounds.0).abs().max(1.);
    loop {
        let (start_matched, end_matched) = match_endpoints(segs);
        let mut drop_idx = None;
        for idx in 0..segs.len() {
            if segs[idx].has_non_cyl {
                continue;
            }
            let can_ray_meet = |is_start: bool| -> bool {
                if segs[idx].piece.bow.is_some() {
                    return false;
                }
                (0..segs.len()).any(|other| {
                    if other == idx || segs[other].piece.bow.is_some() {
                        return false;
                    }
                    // Allow meeting a non-cyl segment even if that non-cyl segment currently
                    // touches a dead-end deck bore (like `outdoor_fan_ring` f20 + f10).
                    let pair = if is_start {
                        (!end_matched[other] || segs[other].has_non_cyl).then_some((other, idx))
                    } else {
                        (!start_matched[other] || segs[other].has_non_cyl).then_some((idx, other))
                    };
                    let Some((a, b)) = pair else {
                        return false;
                    };
                    ray_corner_hit(&segs[a].piece, &segs[b].piece, max_reach, t_bounds).is_some()
                })
            };
            let check_dead = |pt: P2, is_start: bool| -> bool {
                if pt[0] < ROUGH {
                    return false;
                }
                if rejected_plane_ts.iter().any(|&t| (pt[1] - t).abs() < ROUGH) {
                    let has_partner = (0..segs.len()).any(|other| {
                        other != idx
                            && if is_start {
                                !end_matched[other]
                                    && (segs[other].piece.end[1] - pt[1]).abs() < ROUGH
                            } else {
                                !start_matched[other]
                                    && (segs[other].piece.start[1] - pt[1]).abs() < ROUGH
                            }
                    });
                    return !has_partner && !can_ray_meet(is_start);
                }
                let has_other_free = (0..segs.len()).any(|other| {
                    other != idx
                        && if is_start {
                            !end_matched[other]
                        } else {
                            !start_matched[other]
                        }
                });
                !has_other_free
            };
            let dead = (!start_matched[idx] && check_dead(segs[idx].piece.start, true))
                || (!end_matched[idx] && check_dead(segs[idx].piece.end, false));
            if dead {
                drop_idx = Some(idx);
                break;
            }
        }
        if let Some(idx) = drop_idx {
            segs.remove(idx);
        } else {
            break;
        }
    }
}

/// Forward ray of `a` (`a.end + s * dir_a`, `s > 0`) intersected with backward ray of `b`
/// (`b.start - t * dir_b`, `t > 0`), returning `(hit, s + t)` if within `max_reach` and `t_bounds`.
fn ray_corner_hit(a: &Piece, b: &Piece, max_reach: f64, t_bounds: (f64, f64)) -> Option<(P2, f64)> {
    let p1 = a.end;
    let d1 = [a.end[0] - a.start[0], a.end[1] - a.start[1]];
    let l1 = d1[0].hypot(d1[1]);
    let p2 = b.start;
    let d2 = [b.end[0] - b.start[0], b.end[1] - b.start[1]];
    let l2 = d2[0].hypot(d2[1]);
    if l1 <= 1e-9 || l2 <= 1e-9 {
        return None;
    }
    let u1 = [d1[0] / l1, d1[1] / l1];
    let u2 = [d2[0] / l2, d2[1] / l2];
    let det = u1[0] * u2[1] - u1[1] * u2[0];
    if det.is_nan() || det.abs() < 1e-3 {
        return None;
    }
    let rhs = [p2[0] - p1[0], p2[1] - p1[1]];
    let s = (rhs[0] * u2[1] - rhs[1] * u2[0]) / det;
    let t = (u1[0] * rhs[1] - u1[1] * rhs[0]) / det;
    if s.is_nan() || t.is_nan() || s <= JOIN || t <= JOIN || s > max_reach || t > max_reach {
        return None;
    }
    let hit = [p1[0] + s * u1[0], p1[1] + s * u1[1]];
    if hit[0] < -ROUGH || hit[1] < t_bounds.0 - ROUGH || hit[1] > t_bounds.1 + ROUGH {
        return None;
    }
    Some(([hit[0].max(0.), hit[1]], s + t))
}

/// Resolves unmatched straight segments whose shared corner vertex was buried inside an
/// intersecting plate or deck (e.g. two adjacent cones or a cone and cylinder meeting inside
/// an extruded deck/plate) by extending their forward/backward rays to their intersection.
fn bridge_buried_corners(segs: &mut [RevolvedSeg], t_bounds: (f64, f64)) {
    let span = (t_bounds.1 - t_bounds.0).abs().max(1.);
    let max_reach = 0.25 * span;
    for _ in 0..segs.len() {
        let (start_matched, end_matched) = match_endpoints(segs);
        let mut best: Option<(usize, usize, P2, f64)> = None;
        for a in 0..segs.len() {
            if end_matched[a] || segs[a].piece.bow.is_some() {
                continue;
            }
            for b in 0..segs.len() {
                if b == a || start_matched[b] || segs[b].piece.bow.is_some() {
                    continue;
                }
                if let Some((hit, cost)) =
                    ray_corner_hit(&segs[a].piece, &segs[b].piece, max_reach, t_bounds)
                    && best.is_none_or(|(_, _, _, c)| cost < c)
                {
                    best = Some((a, b, hit, cost));
                }
            }
        }
        let Some((a, b, hit, _)) = best else {
            break;
        };
        segs[a].piece.end = hit;
        segs[b].piece.start = hit;
    }
}

/// Closes the section to the axis wherever it stops at the wall of a lead that comes in there.
fn close_across_leads(segs: &mut Vec<RevolvedSeg>, leads: &[f64]) {
    let (start_matched, end_matched) = match_endpoints(segs);
    let at_lead = |p: P2| leads.iter().any(|r| (p[0] - r).abs() < JOIN);
    let mut across = Vec::new();
    for (idx, seg) in segs.iter_mut().enumerate() {
        let (start, end) = (seg.piece.start, seg.piece.end);
        // The flat that the lead comes out of goes on under it.
        let flat = seg.piece.bow.is_none() && (start[1] - end[1]).abs() < JOIN;
        if !start_matched[idx] && at_lead(start) {
            if flat {
                seg.piece = Piece::line([0., start[1]], end);
            } else {
                across.push(Piece::line([0., start[1]], start));
            }
        }
        if !end_matched[idx] && at_lead(end) {
            if flat {
                seg.piece = Piece::line(start, [0., end[1]]);
            } else {
                across.push(Piece::line(end, [0., end[1]]));
            }
        }
    }
    segs.extend(across.into_iter().map(|piece| RevolvedSeg {
        piece,
        faces: Vec::new(),
        has_non_cyl: false,
        surface_key: None,
    }));
}

fn close_axis_and_plane_gaps(segs: &mut Vec<RevolvedSeg>, rejected_plane_ts: &[f64]) {
    let n = segs.len();
    let (mut start_matched, mut end_matched) = match_endpoints(segs);

    // 1. Pair unmatched endpoints on the revolution axis `r = 0` in ascending `t` order:
    //    solid intervals along `r = 0` strictly alternate `(OUT at t_lo, IN at t_hi)`.
    let mut axis_pts: Vec<(f64, bool, P2, usize)> = Vec::new();
    for idx in 0..n {
        if !start_matched[idx] && segs[idx].piece.start[0] < ROUGH {
            let p = segs[idx].piece.start;
            axis_pts.push((p[1], true, p, idx));
        }
        if !end_matched[idx] && segs[idx].piece.end[0] < ROUGH {
            let p = segs[idx].piece.end;
            axis_pts.push((p[1], false, p, idx));
        }
    }
    axis_pts.sort_by(|a, b| a.0.total_cmp(&b.0));
    if axis_pts.len() >= 2 && axis_pts.len().is_multiple_of(2) {
        let (pairs, _) = axis_pts.as_chunks::<2>();
        let alternating = pairs
            .iter()
            .all(|pair| pair[0].1 && !pair[1].1 && pair[1].0 > pair[0].0 + JOIN);
        if alternating {
            for pair in pairs {
                start_matched[pair[0].3] = true;
                end_matched[pair[1].3] = true;
                segs.push(RevolvedSeg {
                    piece: Piece::line([0., pair[1].2[1]], [0., pair[0].2[1]]),
                    faces: Vec::new(),
                    has_non_cyl: false,
                    surface_key: None,
                });
            }
        }
    }

    // 2. Pair unmatched endpoints that both lie on the same rejected axis-normal plane
    //    (e.g. a revolved skirt or bellmouth standing flush on a square deck or base).
    let mut unique_ts: Vec<f64> = Vec::new();
    for &t in rejected_plane_ts {
        if !unique_ts.iter().any(|&u| (u - t).abs() < ROUGH) {
            unique_ts.push(t);
        }
    }
    for t in unique_ts {
        let mut pts: Vec<(f64, bool, P2, usize)> = Vec::new();
        for idx in 0..n {
            if !start_matched[idx] && (segs[idx].piece.start[1] - t).abs() < ROUGH {
                let p = segs[idx].piece.start;
                pts.push((p[0], true, p, idx));
            }
            if !end_matched[idx] && (segs[idx].piece.end[1] - t).abs() < ROUGH {
                let p = segs[idx].piece.end;
                pts.push((p[0], false, p, idx));
            }
        }
        pts.sort_by(|a, b| a.0.total_cmp(&b.0));
        if pts.len() >= 2 && pts.len().is_multiple_of(2) {
            let (pairs, _) = pts.as_chunks::<2>();
            let valid = pairs
                .iter()
                .all(|pair| pair[0].1 != pair[1].1 && pair[1].0 > pair[0].0 + JOIN);
            if valid {
                for pair in pairs {
                    let (from, to) = if !pair[0].1 {
                        // pair[0] is an `end`, pair[1] is a `start`: bridge end -> start.
                        end_matched[pair[0].3] = true;
                        start_matched[pair[1].3] = true;
                        (pair[0].2, pair[1].2)
                    } else {
                        // pair[1] is an `end`, pair[0] is a `start`: bridge end -> start.
                        end_matched[pair[1].3] = true;
                        start_matched[pair[0].3] = true;
                        (pair[1].2, pair[0].2)
                    };
                    segs.push(RevolvedSeg {
                        piece: Piece::line(from, to),
                        faces: Vec::new(),
                        has_non_cyl: false,
                        surface_key: None,
                    });
                }
            }
        }
    }
}

fn chain_revolved_loops(segs: Vec<RevolvedSeg>) -> Vec<(Loop, f64, BTreeSet<usize>, bool)> {
    let n = segs.len();
    let mut used = vec![false; n];
    let mut out = Vec::new();
    for seed in 0..n {
        if used[seed] {
            continue;
        }
        let mut order = vec![seed];
        let mut in_chain = vec![false; n];
        in_chain[seed] = true;
        let first_start = segs[seed].piece.start;
        let mut cur_end = segs[seed].piece.end;
        while dist(cur_end, first_start) >= ROUGH {
            let next = (0..n)
                .filter(|&k| !used[k] && !in_chain[k] && dist(cur_end, segs[k].piece.start) < ROUGH)
                .min_by(|&a, &b| {
                    dist(cur_end, segs[a].piece.start)
                        .total_cmp(&dist(cur_end, segs[b].piece.start))
                });
            let Some(k) = next else {
                break;
            };
            in_chain[k] = true;
            cur_end = segs[k].piece.end;
            order.push(k);
        }
        if order.len() < 2 || dist(cur_end, first_start) >= ROUGH {
            continue;
        }
        let mut pieces: Vec<Piece> = Vec::with_capacity(order.len());
        let mut faces = BTreeSet::new();
        let mut has_non_cyl = false;
        for &idx in &order {
            pieces.push(segs[idx].piece);
            faces.extend(segs[idx].faces.iter().copied());
            has_non_cyl |= segs[idx].has_non_cyl;
        }
        let outline = Loop { pieces };
        let area = outline.area();
        if area.abs() > 1e-4 && !has_self_intersection(&outline) {
            for &idx in &order {
                used[idx] = true;
            }
            out.push((outline, area, faces, has_non_cyl));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use quiddity::Part;
    use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop};
    use quiddity::kernel::geom::{Curve, Frame, Surface};

    fn dummy_face(surface: Surface) -> Face {
        Face::new(surface, vec![])
    }

    fn part_with_faces(faces: Vec<Face>, edges: Vec<Edge>) -> Solid {
        Solid::new(Part::new(faces, edges, vec![]))
    }

    #[test]
    fn same_surface_distinguishes_offset_mirrored_cones_and_opposite_planes() {
        let f_pos = Frame::new([0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
        let f_neg = Frame::new([0., 0., 0.], [1., 0., 0.], [0., -1., 0.], [0., 0., -1.]);
        let f_shift = Frame::new([0., 0., 10.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
        let f_neg_shift = Frame::new([0., 0., -10.], [1., 0., 0.], [0., -1., 0.], [0., 0., -1.]);

        let angle = std::f64::consts::FRAC_PI_4;
        let f_pos_minus10 = Frame::new([0., 0., -10.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
        let solid = part_with_faces(
            vec![
                // 0: cone expanding +Z from r=10 at z=0 (apex z=-10)
                dummy_face(Surface::Cone {
                    frame: f_pos,
                    radius: 10.,
                    semi_angle: angle,
                }),
                // 1: same cone parameterized at z=10, r=20
                dummy_face(Surface::Cone {
                    frame: f_shift,
                    radius: 20.,
                    semi_angle: angle,
                }),
                // 2: parallel offset cone (r=15 at z=0, same semi_angle)
                dummy_face(Surface::Cone {
                    frame: f_pos,
                    radius: 15.,
                    semi_angle: angle,
                }),
                // 3: mirrored cone expanding -Z (same semi_angle, opposite frame.z)
                dummy_face(Surface::Cone {
                    frame: f_neg,
                    radius: 10.,
                    semi_angle: angle,
                }),
                // 4: plane at z=+10, normal +Z
                dummy_face(Surface::Plane { frame: f_shift }),
                // 5: plane at z=-10, normal -Z (same dot(origin, z) = 10, different plane!)
                dummy_face(Surface::Plane { frame: f_neg_shift }),
                // 6: plane at z=+10, normal -Z (coplanar with 4)
                dummy_face(Surface::Plane {
                    frame: Frame::new([0., 0., 10.], [1., 0., 0.], [0., -1., 0.], [0., 0., -1.]),
                }),
                // 7: cone at z=-10, r=10, +Z, 45 deg (apex z=-20) vs
                // 8: cone at z=+10, r=10, +Z, 45 deg (apex z=0) — mirrored across apex!
                dummy_face(Surface::Cone {
                    frame: f_pos_minus10,
                    radius: 10.,
                    semi_angle: angle,
                }),
                dummy_face(Surface::Cone {
                    frame: f_shift,
                    radius: 10.,
                    semi_angle: angle,
                }),
            ],
            vec![],
        );

        assert!(same_surface(&solid, Axis::Z, 0, 1));
        assert!(same_surface(&solid, Axis::Z, 1, 0));
        assert!(!same_surface(&solid, Axis::Z, 0, 2));
        assert!(!same_surface(&solid, Axis::Z, 0, 3));
        assert!(!same_surface(&solid, Axis::Z, 4, 5));
        assert!(same_surface(&solid, Axis::Z, 4, 6));
        // Double-nappe reflection across apex must be rejected symmetrically.
        assert!(!same_surface(&solid, Axis::Z, 7, 8));
        assert!(!same_surface(&solid, Axis::Z, 8, 7));
    }

    #[test]
    fn has_self_intersection_catches_crossings_foldbacks_collinear_and_arcs() {
        // Clean hollow collar rectangle
        let collar = Loop {
            pieces: vec![
                Piece::line([290., 214.], [296., 214.]),
                Piece::line([296., 214.], [300., 244.]),
                Piece::line([300., 244.], [290., 244.]),
                Piece::line([290., 244.], [290., 214.]),
            ],
        };
        assert!(!has_self_intersection(&collar));

        // Crossing bowtie
        let bowtie = Loop {
            pieces: vec![
                Piece::line([0., 0.], [10., 10.]),
                Piece::line([10., 10.], [10., 0.]),
                Piece::line([10., 0.], [0., 10.]),
                Piece::line([0., 10.], [0., 0.]),
            ],
        };
        assert!(has_self_intersection(&bowtie));

        // 180-degree spike fold-back to the axis and back
        let spike = Loop {
            pieces: vec![
                Piece::line([296., 214.], [300., 244.]),
                Piece::line([300., 244.], [290., 244.]),
                Piece::line([290., 244.], [290., 214.]),
                Piece::line([290., 214.], [0., 214.]),
                Piece::line([0., 214.], [296., 214.]),
            ],
        };
        assert!(has_self_intersection(&spike));

        // Non-adjacent collinear overlapping horizontal segments on z = 0
        let collinear = Loop {
            pieces: vec![
                Piece::line([0., 0.], [10., 0.]),
                Piece::line([10., 0.], [10., 5.]),
                Piece::line([10., 5.], [6., 5.]),
                Piece::line([6., 5.], [6., 0.]),
                Piece::line([6., 0.], [3., 0.]),
                Piece::line([3., 0.], [3., 2.]),
                Piece::line([3., 2.], [0., 2.]),
                Piece::line([0., 2.], [0., 0.]),
            ],
        };
        assert!(has_self_intersection(&collinear));

        // Straight segment slicing through an inward-bulging arc
        let arc_cross = Loop {
            pieces: vec![
                Piece {
                    curve: 0,
                    start: [10., 0.],
                    end: [10., 10.],
                    bow: Some(Bow {
                        centre: [10., 5.],
                        ccw: false,
                    }),
                },
                Piece::line([10., 10.], [2., 10.]),
                Piece::line([2., 10.], [8., 0.]),
                Piece::line([8., 0.], [10., 0.]),
            ],
        };
        assert!(has_self_intersection(&arc_cross));
    }

    #[test]
    fn cone_on_centered_square_does_not_treat_square_edges_as_rings() {
        // `cone_on_block.step` has a coaxial frustum cone sitting on a 20x20 centered square
        // plane whose 4 straight Line edges all have endpoints at equal radius 10*sqrt(2).
        // `turned()` must recognise only the cone and its circular top cap, never absorbing
        // the square block face.
        let bytes = std::fs::read("tests/fixtures/cone_on_block.step").unwrap();
        let solid = Solid::new(quiddity::read_step(&bytes).unwrap());
        let got = turned(&solid, &BTreeSet::new());
        assert_eq!(got.len(), 1);
        let (t, faces) = &got[0];
        assert!(t.adds);
        assert_eq!(t.axis, Axis::Z);
        assert_eq!(faces.len(), 2);
        // The square block's top face (with 4 straight Line outer edges) must remain outside.
        assert!(faces.iter().all(|&f| {
            !solid.part.faces[f].loops.iter().any(|l| {
                l.edges.len() == 4
                    && l.edges
                        .iter()
                        .all(|(e, _)| matches!(solid.part.edges[*e].curve, Curve::Line { .. }))
            })
        }));
    }

    #[test]
    fn empty_sample_edge_is_not_treated_as_ring() {
        let frame = Frame::new([0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
        let bad_edge = Edge::new(
            Curve::Circle { frame, radius: 10. },
            [10., 0., 0.],
            [10., 0., 0.],
            (0, 0),
            true,
            vec![],
        );
        let cone = Face::new(
            Surface::Cone {
                frame,
                radius: 10.,
                semi_angle: std::f64::consts::FRAC_PI_4,
            },
            vec![BrepLoop::new(vec![(0, true)])],
        );
        let solid = part_with_faces(vec![cone], vec![bad_edge]);
        assert!(turned(&solid, &BTreeSet::new()).is_empty());
    }

    #[test]
    fn turned_voids_holds_and_points_leave_cavity_empty() {
        let rect = |r0: f64, t0: f64, r1: f64, t1: f64| Loop {
            pieces: vec![
                Piece::line([r0, t0], [r1, t0]),
                Piece::line([r1, t0], [r1, t1]),
                Piece::line([r1, t1], [r0, t1]),
                Piece::line([r0, t1], [r0, t0]),
            ],
        };
        let shell = Turned {
            adds: true,
            axis: Axis::Z,
            centre: [0., 0.],
            outline: rect(10., 0., 30., 40.),
            voids: vec![rect(15., 10., 25., 30.)],
        };
        // Solid wall holds, internal cavity and axis hole do not.
        assert!(shell.holds([12., 0., 20.]));
        assert!(shell.holds([28., 0., 20.]));
        assert!(shell.holds([20., 0., 5.]));
        assert!(!shell.holds([20., 0., 20.]));
        assert!(!shell.holds([5., 0., 20.]));
        // `points()` must sample both the outer loop and the void boundary.
        let pts = shell.points(0.1);
        assert!(pts.iter().any(|p| {
            let r = p[0].hypot(p[1]);
            (r - 15.).abs() < 0.2 && p[2] > 10. && p[2] < 30.
        }));
    }

    #[test]
    fn merge_intervals_and_buried_corner_bridge_reconstruct_split_revolved_profile() {
        // Two co-surface segments separated by a gap (e.g. a bore cut by a slot) merge cleanly.
        let merged = merge_intervals(vec![(10., 20., 1), (0., 10.001, 0), (30., 40., 2)], ROUGH);
        assert_eq!(merged.len(), 2);
        assert!((merged[0].0 - 0.).abs() < 1e-9 && (merged[0].1 - 20.).abs() < 1e-9);
        assert_eq!(merged[0].2, vec![0, 1]);
        assert!((merged[1].0 - 30.).abs() < 1e-9 && (merged[1].1 - 40.).abs() < 1e-9);

        // Buried corner intersection recovers [372, -2] from cone [357,-4]->[358,-3.8667]
        // and vertical cylinder [372, 0]->[372, 6].
        let cone = Piece::line([357., -4.], [358., -4. + 2. / 15.]);
        let cyl = Piece::line([372., 0.], [372., 6.]);
        let (hit, _) = ray_corner_hit(&cone, &cyl, 40., (-150., 10.)).unwrap();
        assert!((hit[0] - 372.).abs() < 1e-6 && (hit[1] + 2.).abs() < 1e-6);

        // Two segments forming a hollow C-wall reaching `r = 0` close along the axis
        // strictly alternating (OUT -> IN).
        let mut segs = vec![
            RevolvedSeg {
                piece: Piece::line([0., 0.], [10., 0.]),
                faces: vec![0],
                has_non_cyl: false,
                surface_key: None,
            },
            RevolvedSeg {
                piece: Piece::line([10., 0.], [20., 20.]),
                faces: vec![1],
                has_non_cyl: true,
                surface_key: None,
            },
            RevolvedSeg {
                piece: Piece::line([20., 20.], [0., 20.]),
                faces: vec![2],
                has_non_cyl: false,
                surface_key: None,
            },
            RevolvedSeg {
                piece: Piece::line([0., 15.], [12., 15.]),
                faces: vec![3],
                has_non_cyl: false,
                surface_key: None,
            },
            RevolvedSeg {
                piece: Piece::line([12., 15.], [8., 5.]),
                faces: vec![4],
                has_non_cyl: true,
                surface_key: None,
            },
            RevolvedSeg {
                piece: Piece::line([8., 5.], [0., 5.]),
                faces: vec![5],
                has_non_cyl: false,
                surface_key: None,
            },
        ];
        close_axis_and_plane_gaps(&mut segs, &[]);
        let loops = chain_revolved_loops(segs);
        assert_eq!(loops.len(), 1);
        assert!(loops[0].1 > 0.);
        assert!(loops[0].3);
        // Solid at top/bottom walls (r=1, t=2 and t=18), empty in central cavity (r=1, t=10).
        assert!(loops[0].0.contains([1., 2.]));
        assert!(loops[0].0.contains([1., 18.]));
        assert!(!loops[0].0.contains([1., 10.]));
    }

    #[test]
    fn circle_wrap_merge_and_loop_chaining_resist_edge_cases() {
        // Wrapping torus interval overlapping TWO low-angle intervals must merge all three.
        let merged =
            merge_circle_intervals(vec![(0.1, 0.4, 0), (0.6, 1.1, 1), (5.0, 7.2, 2)], 1e-3);
        assert_eq!(merged.len(), 1);
        assert!((merged[0].0 - 5.0).abs() < 1e-9);
        assert!((merged[0].1 - (1.1 + TAU)).abs() < 1e-9);
        assert_eq!(merged[0].2.len(), 3);

        // An open tail segment ending on a valid closed loop must NOT poison the closed loop.
        let mk = |a: P2, b: P2, nc: bool| RevolvedSeg {
            piece: Piece::line(a, b),
            faces: vec![0],
            has_non_cyl: nc,
            surface_key: None,
        };
        let segs = vec![
            mk([5., 0.], [10., 0.], true), // open tail feeding into vertex [10, 0]
            mk([10., 0.], [20., 0.], false),
            mk([20., 0.], [20., 10.], true),
            mk([20., 10.], [10., 10.], false),
            mk([10., 10.], [10., 0.], false),
        ];
        let loops = chain_revolved_loops(segs);
        assert_eq!(loops.len(), 1);
        assert!((loops[0].1 - 100.).abs() < 1e-6);

        // Degenerate zero-area triangle must not falsely cover arbitrary probe points.
        assert!(!point_in_tri_2d([5., 5.], [0., 0.], [10., 0.], [20., 0.]));
        assert!(point_in_tri_2d([2., 2.], [0., 0.], [10., 0.], [0., 10.]));
    }
}
