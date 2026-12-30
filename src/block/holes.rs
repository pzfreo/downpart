//! Drilled holes: which are whole, where they open, and which are alike.

use super::*;

/// Holes as they were found, but with any cone at the mouth as a countersink, and without
/// those that are only the round end of a longer opening, such as a keyhole. A slot that
/// runs into a hole looks the same, so `broken` ones may be kept.
pub(super) fn whole_holes(found: &Recognised, solid: &Solid, broken: bool) -> Vec<FoundHole> {
    let mut out = Vec::new();
    for h in &found.holes {
        let axis = h.hole.axis;
        let runs_on = |f: &usize| {
            solid.neighbours(*f).into_iter().any(|n| {
                !h.faces.contains(&n)
                    && matches!(&solid.part.faces[n].surface, Surface::Plane { frame }
                        if dot(frame.z, axis).abs() < 1e-6)
                    && solid.shared_edges(*f, n).iter().any(|e| {
                        let e = &solid.part.edges[*e];
                        let d = sub(e.end, e.start);
                        norm(d) > JOIN && dot(d, axis).abs() > (1. - 1e-9) * norm(d)
                    })
            })
        };
        if !broken && h.faces.iter().any(runs_on) {
            continue;
        }
        let mut h = h.clone();
        let plain = h.hole.csink.is_none()
            && h.hole.cbore.is_none()
            && h.hole.spotface.is_none()
            && h.hole.mouth_chamfers.is_empty();
        if plain {
            h.hole.csink = sink(&h, solid);
            h.faces
                .extend(h.hole.csink.iter().flat_map(|c| &c.faces).copied());
        }
        out.push(h);
    }
    out
}

/// Whether a hole has a round at its mouth or on one of its steps. No drill leaves that, but a
/// round cut can have it.
pub(super) fn rounded(h: &FoundHole, solid: &Solid) -> bool {
    let (axis, at) = (h.hole.axis, h.hole.location);
    let beside = h.faces.iter().flat_map(|f| solid.neighbours(*f));
    beside.filter(|n| !h.faces.contains(n)).any(|n| {
        let Surface::Torus { frame, .. } = &solid.part.faces[n].surface else {
            return false;
        };
        let d = sub(frame.origin, at);
        dot(frame.z, axis).abs() > 1. - 1e-9 && norm(sub(d, scale(axis, dot(d, axis)))) < JOIN
    })
}

/// The cone that a plain hole's mouth opens into, if there is one all the way round.
fn sink(h: &FoundHole, solid: &Solid) -> Option<Countersink> {
    let (axis, at) = (h.hole.axis, h.hole.location);
    let deep = |p: V3| dot(sub(p, at), axis);
    let off = |p: V3| {
        let d = sub(p, at);
        norm(sub(d, scale(axis, dot(d, axis))))
    };
    let mut faces = BTreeSet::new();
    let mut angle = 0.;
    for n in h.faces.iter().flat_map(|f| solid.neighbours(*f)) {
        if let Surface::Cone {
            frame, semi_angle, ..
        } = &solid.part.faces[n].surface
            && dot(frame.z, axis).abs() > 1. - 1e-9
            && off(frame.origin) < JOIN
            && deep(solid.part.face_bounds(n).centre()) < 0.
        {
            faces.insert(n);
            angle = semi_angle.abs();
        }
    }
    let edges = || {
        faces
            .iter()
            .flat_map(|f| &solid.part.faces[*f].loops)
            .flat_map(|l| &l.edges)
            .flat_map(|(e, _)| &solid.part.edges[*e].samples)
            .copied()
    };
    let far = edges().map(deep).fold(0., f64::min);
    let rim: Vec<V3> = edges().filter(|p| (deep(*p) - far).abs() < JOIN).collect();
    let wide = rim.iter().map(|p| off(*p)).fold(0., f64::max);
    // A mouth that isn't flat has no one diameter.
    if faces.is_empty() || far > -JOIN || rim.iter().any(|p| (off(*p) - wide).abs() > JOIN) {
        return None;
    }
    Some(Countersink {
        major_diameter: 2. * wide,
        included_angle: 2. * angle.to_degrees(),
        location: along(at, axis, far),
        faces: faces.into_iter().collect(),
    })
}

/// A depth as the hole's own edges have it. Quiddity gives depths to 0.01 mm, which can leave a
/// skin across a hole that goes right through.
fn exact_depth(found: &FoundHole, solid: &Solid, (at, into): (V3, V3), claimed: f64) -> f64 {
    /// Two depths may be added, each rounded.
    const ROUGH: f64 = 0.01 + JOIN;
    let part = &solid.part;
    let levels: Vec<f64> = found
        .faces
        .iter()
        .flat_map(|f| &part.faces[*f].loops)
        .flat_map(|l| &l.edges)
        .flat_map(|(e, _)| &part.edges[*e].samples)
        .map(|p| dot(sub(*p, at), into))
        .filter(|d| *d > JOIN)
        .collect();
    let off = |d: &f64| (d - claimed).abs();
    // The end of a hole that leaves by a slope is as far as it goes.
    let end = levels.iter().copied().fold(0., f64::max);
    let nearest = levels
        .iter()
        .copied()
        .min_by(|a, b| off(a).total_cmp(&off(b)));
    [Some(end), nearest]
        .into_iter()
        .flatten()
        .find(|d| off(d) <= ROUGH)
        .unwrap_or(claimed)
}

/// A cone's angle as its own face has it. Quiddity gives angles to 0.01 degrees, which can leave
/// a deep countersink 0.001 mm too wide.
fn exact_angle(found: &FoundHole, solid: &Solid, claimed: f64) -> f64 {
    let faces = found.faces.iter().map(|f| &solid.part.faces[*f].surface);
    let angles = faces.filter_map(|s| match s {
        Surface::Cone { semi_angle, .. } => Some(2. * semi_angle.abs().to_degrees()),
        _ => None,
    });
    let off = |a: &f64| (a - claimed).abs();
    let nearest = angles.min_by(|a, b| off(a).total_cmp(&off(b)));
    tidy(nearest.filter(|a| off(a) <= 0.01).unwrap_or(claimed))
}

/// A hole that a drill could make, with its mouth still to find.
pub fn drilled(found: &FoundHole, solid: &Solid) -> Option<Holes> {
    let h = &found.hole;
    if found.odd || h.bottom == "unknown" {
        return None;
    }
    let mut at = h.location;
    let mut into = h.axis;
    let mut depth = h.depth;
    let mut countersink = None;
    let mut counterbore = h
        .cbore
        .as_ref()
        .or(h.spotface.as_ref())
        .map(|c| [c.diameter, c.depth]);
    if h.cbore.is_some() && h.spotface.is_some() {
        return None;
    }
    if let Some([_, d]) = counterbore {
        depth += d;
    }
    if let Some(c) = &h.csink {
        if counterbore.is_some() {
            return None;
        }
        let ahead = dot(sub(c.location, at), into);
        if ahead > JOIN {
            // It's sunk where the hole comes out, so it's drilled from there.
            if h.bottom != "through" || !h.mouth_chamfers.is_empty() {
                return None;
            }
            into = scale(into, -1.);
            depth = ahead;
        } else {
            depth += dist3(at, c.location);
        }
        at = c.location;
        countersink = Some([
            tidy(c.major_diameter),
            exact_angle(found, solid, c.included_angle),
        ]);
    }
    for m in &h.mouth_chamfers {
        // At the drill's own end, a chamfer is a small countersink. At the far one it's an edge.
        let ahead = dot(sub(at, m.location), h.axis);
        if ahead < -JOIN || countersink.is_some() || counterbore.is_some() {
            return None;
        }
        depth += ahead;
        at = m.location;
        let wide = h.diameter + 2. * m.size;
        countersink = Some([
            tidy(wide),
            tidy(2. * (m.size / m.depth).atan().to_degrees()),
        ]);
    }
    let point = found
        .faces
        .iter()
        .find_map(|f| match &solid.part.faces[*f].surface {
            Surface::Cone { semi_angle, .. } if h.bottom != "through" => {
                let far = solid.part.face_bounds(*f).centre();
                (dot(sub(far, at), h.axis) > depth - JOIN)
                    .then(|| tidy(2. * semi_angle.abs().to_degrees()))
            }
            _ => None,
        });
    let exact = |claimed: f64| exact_depth(found, solid, (at, into), claimed);
    let depth = exact(depth);
    if let Some([wide, deep]) = &mut counterbore {
        (*wide, *deep) = (tidy(*wide), tidy(exact(*deep)));
    }
    Some(Holes {
        mouth: Mouth::Open,
        into,
        at: vec![at.map(tidy)],
        diameter: tidy(h.diameter),
        // A cavity whose wall slopes may be taken for the point of a drill.
        depth: (h.bottom != "through" && (h.bottom != "drill_point" || point.is_some()))
            .then_some(tidy(depth)),
        counterbore,
        countersink,
        point,
    })
    .map(|mut d| {
        // Kept for `settle`, which decides whether a through hole may run on.
        if d.depth.is_none() {
            d.depth = Some(-tidy(depth));
        }
        d
    })
}

fn dist3(a: V3, b: V3) -> f64 {
    norm(sub(a, b))
}

/// Find what a hole starts from, and whether a through hole can leave out its depth.
pub fn settle(h: &mut Holes, block: &Block) {
    settle_by(h, block, &Ends::default());
}

/// The same, for many holes in one plan.
pub(super) fn settle_by(h: &mut Holes, block: &Block, ends: &Ends) {
    let r = h.diameter / 2.;
    let wide = h.counterbore.or(h.countersink).map_or(r, |c| c[0] / 2.);
    let at = h.at[0];
    let back = scale(h.into, -1.);
    let overhang = block.meets_by(at, back, wide, ends);
    if let Some(d) = h.depth
        && d < 0.
    {
        let exit = along(at, h.into, -d);
        // One that comes out in a cavity goes on until it's clear of the cavity's wall.
        let on = (0..=40)
            .map(|k| f64::from(k) * r / 20.)
            .find(|on| block.clear_by(along(exit, h.into, *on), h.into, r, ends));
        let cavity = |p: V3| {
            block.turned.iter().any(|t| !t.adds && t.holds(p))
                || block.tubes.iter().any(|t| t.in_bore(p))
        };
        let into_cavity = disc(along(exit, h.into, r / 50.), h.into, r).any(cavity);
        let on = on.filter(|_| into_cavity).map_or(0., |on| {
            // The disc's rim was looked at in places, so leave some room where there is any.
            let far = on + r / 2.;
            if block.clear_by(along(exit, h.into, far), h.into, r, ends) {
                far
            } else {
                on + r / 20.
            }
        });
        // Keep an explicit depth whenever overhanging material stands behind the mouth and
        // countersink/point geometry prevents emitting a `Mouth::Covered` cut, so a through
        // hole on `Mouth::End` never drills backward through the overhang.
        let keep_depth = block.meets_by(exit, h.into, r, ends)
            || (overhang && (h.countersink.is_some() || h.point.is_some()));
        h.depth = keep_depth.then_some(tidy(on - d));
    }
    if overhang && h.countersink.is_none() && h.point.is_none() {
        h.mouth = Mouth::Covered;
        if h.depth.is_none() {
            h.depth = Some(norm(sub(block.hi, block.lo)));
        }
        return;
    }
    let up = [Axis::X, Axis::Y, Axis::Z].into_iter().find_map(|a| {
        let c = h.into[a.index()];
        (c.abs() > 1. - 1e-12).then_some((a, c < 0.))
    });
    if let Some((axis, up)) = up {
        let (q, t) = (flatten(axis, at), at[axis.index()]);
        let fits = |s: &Prism| s.contains_uv(q) && s.boundary_distance(q) > wide - JOIN;
        for (i, s) in block
            .solids
            .iter()
            .chain(&block.cuts)
            .enumerate()
            .filter(|(_, s)| s.axis == axis)
        {
            let end = if up == s.adds { s.hi } else { s.lo };
            if (end - t).abs() > JOIN || !fits(s) {
                continue;
            }
            // A later step may have covered this face or cut it away.
            let above = along(at, h.into, -1e-3);
            let below = along(at, h.into, 1e-3);
            if block.body_by(below, ends) && !block.body_by(above, ends) {
                h.mouth = if s.adds {
                    Mouth::End { of: i, up }
                } else {
                    Mouth::Floor { of: i }
                };
                return;
            }
        }
    }
}

/// Room for the rounding of the places and the diameter that holes are written with.
const ROUNDED: f64 = 1e-5;

pub(super) fn collect_holes(holes: Vec<Holes>) -> Vec<Holes> {
    let mut out: Vec<Holes> = Vec::new();
    for h in holes {
        let level = |a: V3| dot(a, h.into);
        // Holes that overlap can't be drilled as one pattern, nor any that only touch, once
        // their places are rounded.
        let wide = h.counterbore.or(h.countersink).map_or(h.diameter, |c| c[0]) + ROUNDED;
        let meets = |o: &Holes| o.at.iter().any(|a| dist3(*a, h.at[0]) < wide);
        let twin = out.iter_mut().find(|o| {
            o.mouth == h.mouth
                && o.mouth != Mouth::Covered
                && dist3(o.into, h.into) < 1e-9
                && (level(o.at[0]) - level(h.at[0])).abs() < JOIN
                && o.diameter == h.diameter
                && o.depth == h.depth
                && o.counterbore == h.counterbore
                && o.countersink == h.countersink
                && o.point == h.point
                && !meets(o)
        });
        match twin {
            Some(o) => o.at.extend(h.at),
            None => out.push(h),
        }
    }
    for h in &mut out {
        h.at.sort_by(|a, b| {
            a[2].total_cmp(&b[2])
                .then(a[1].total_cmp(&b[1]))
                .then(a[0].total_cmp(&b[0]))
        });
    }
    out
}
