//! Knobs and hollows turned about an axis, such as a round pocket with a ball end, which no
//! drill or straight cut makes.

use crate::flat::{Bow, Loop, Piece, dist, near};
use crate::plan::{Axis, tidy};
use crate::profile::{JOIN, P2};
use crate::recognised::V3;
use crate::solid::{Solid, flatten, lift};
use quiddity::kernel::geom::{Curve, Surface, dot, sub};
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

/// How far from round a ring may be, since some files hold them as fitted curves.
const ROUGH: f64 = 5e-3;

#[derive(Clone, Debug, Serialize)]
pub struct Turned {
    /// A knob, rather than a hollow.
    pub adds: bool,
    pub axis: Axis,
    /// Where the axis is, across it.
    pub centre: P2,
    /// Half of its section, as (distance from the axis, height).
    pub outline: Loop,
}

impl Turned {
    pub fn holds(&self, p: V3) -> bool {
        let r = dist(flatten(self.axis, p), self.centre);
        self.outline.contains([r, p[self.axis.index()]])
    }

    /// Points on either side of its surface.
    pub fn points(&self, step: f64) -> Vec<V3> {
        let mut out = Vec::new();
        for q in &self.outline.pieces {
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
        if holes.contains(&f) && matches!(solid.part.faces[f].surface, Surface::Cone { .. })
            || out.iter().any(|(_, faces)| faces.contains(&f))
        {
            continue;
        }
        let Some((p, n)) = solid.outward(f) else {
            continue;
        };
        let (frame, ways, seed_adds) = match &solid.part.faces[f].surface {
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
            _ => continue,
        };
        for axis in ways {
            let centre = flatten(axis, frame.origin);
            let is_cone = matches!(solid.part.faces[f].surface, Surface::Cone { .. });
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
    let tapers = matches!(solid.part.faces[seed].surface, Surface::Cone { .. });
    let coaxial = |f: usize| match &solid.part.faces[f].surface {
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
    let cyl_ok = |f: usize| -> Option<bool> {
        let Surface::Cylinder { radius, .. } = solid.part.faces[f].surface else {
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
        let Surface::Plane { frame } = &solid.part.faces[f].surface else {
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
                || !matches!(solid.part.faces[m].surface, Surface::Cylinder { .. })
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
        let from_plane = matches!(solid.part.faces[f].surface, Surface::Plane { .. });
        let from_hole_cyl =
            holes.contains(&f) && matches!(solid.part.faces[f].surface, Surface::Cylinder { .. });
        for n in solid.neighbours(f) {
            if faces.contains(&n) || already.iter().any(|(_, prev)| prev.contains(&n)) {
                continue;
            }
            if tapers && holes.contains(&n) {
                let allow_hole = match &solid.part.faces[n].surface {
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
            let accept = match &solid.part.faces[n].surface {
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
                                    && matches!(
                                        solid.part.faces[m].surface,
                                        Surface::Cylinder { .. }
                                    )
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
        let is_plane = matches!(solid.part.faces[f].surface, Surface::Plane { .. });
        let outer = if is_plane {
            solid.part.outer_loop(f).unwrap_or(0)
        } else {
            0
        };
        let cyl_span = matches!(solid.part.faces[f].surface, Surface::Cylinder { .. })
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
                    let cyl_boss = match (solid.part.faces[f].surface.clone(), cyl_span) {
                        (Surface::Cylinder { radius, .. }, Some((c_lo, c_hi))) => {
                            let interior_arc =
                                is_ring && at[1] > c_lo + ROUGH && at[1] < c_hi - ROUGH;
                            (!is_ring || interior_arc) && cyl_boss_edge(f, radius, e)
                        }
                        _ => false,
                    };
                    // Off-axis cross-holes, inner-loop drilled holes in a flat cap, and boss
                    // bases standing on an outer cylinder don't terminate the revolved profile.
                    if (all_holes && (!is_ring || (is_plane && k != outer))) || cyl_boss {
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
                    && matches!(solid.part.faces[f].surface, Surface::Cylinder { .. })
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
        match &solid.part.faces[f].surface {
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
            [] => match &solid.part.faces[f].surface {
                Surface::Sphere { frame, radius } => (
                    [0., frame.origin[i] - radius],
                    [0., frame.origin[i] + radius],
                ),
                _ => return None,
            },
            _ => return None,
        };
        let is_curved = matches!(
            solid.part.faces[f].surface,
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
        let arc_centre = match &solid.part.faces[f].surface {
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
                                    && matches!(
                                        solid.part.faces[*n].surface,
                                        Surface::Cylinder { .. }
                                    )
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
    let curved_centre = match &solid.part.faces[face].surface {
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
    match (&solid.part.faces[a].surface, &solid.part.faces[b].surface) {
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
        let (frame, round) = match &solid.part.faces[f].surface {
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
}
