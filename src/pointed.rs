//! Shapes that come to a point: a torus whose ring is smaller than its tube, as the side of an
//! ogive, a lens or a crowned end is. It crosses its own axis, and a part has only the sheet of
//! it that is outside.
//!
//! Quiddity 0.7.4 counts a ray's hits on the sheet that such a face isn't on, and misses some on
//! the one that it is. A rational spline holds that sheet exactly and has no other, so the part
//! that a plan is checked against has the spline, and the planner still sees the torus.

use crate::profile::JOIN;
use crate::recognised::V3;
use quiddity::Part;
use quiddity::kernel::geom::{Frame, Surface, add, scale};
use quiddity::kernel::nurbs::NurbsSurface;
use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, TAU};

/// The least gap between a face's two sides that isn't the gap between two samples of an edge.
const WIDE: f64 = 0.5;

/// Whether a torus crosses its own axis. The ring's radius is below 0 where the centre of the
/// arc is on the other side of the axis from the arc.
pub fn crosses(surface: &Surface) -> bool {
    matches!(surface, Surface::Torus { major, minor, .. } if *minor > major.abs())
}

/// How far round the tube from its outermost place the sheet reaches the axis, each way.
pub fn pole(major: f64, minor: f64) -> f64 {
    (-major / minor).clamp(-1., 1.).acos()
}

/// An arc round (0, 0) as a rational quadratic: its control points and weights, and its knots,
/// which are angles.
fn arc(from: f64, to: f64) -> (Vec<([f64; 2], f64)>, Vec<f64>) {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n = ((to - from) / FRAC_PI_2 - 1e-9).ceil().max(1.) as u32;
    let step = (to - from) / f64::from(n);
    let half = (step / 2.).cos();
    let on = |a: f64| [a.cos(), a.sin()];
    let mut points = vec![(on(from), 1.)];
    let mut knots = vec![from; 3];
    for k in 0..n {
        let a = from + f64::from(k) * step;
        // The last ones are to be the end itself, not what it rounds to.
        let next = if k + 1 == n { to } else { a + step };
        points.push((on(a + step / 2.).map(|c| c / half), half));
        points.push((on(next), 1.));
        knots.extend([next; 2]);
    }
    knots.push(to);
    (points, knots)
}

/// The sheet of such a torus that a part can have, from pole to pole and once round.
fn sheet(frame: &Frame, major: f64, minor: f64) -> Option<NurbsSurface> {
    let reach = pole(major, minor);
    let (round, knots_u) = arc(0., TAU);
    let (up, knots_v) = arc(-reach, reach);
    let place = |([x, y], _): &([f64; 2], f64), ([r, h], _): &([f64; 2], f64)| -> V3 {
        let out = (major + minor * r).max(0.);
        let across = add(scale(frame.x, x * out), scale(frame.y, y * out));
        add(frame.origin, add(across, scale(frame.z, minor * h)))
    };
    let points = round.iter().map(|u| up.iter().map(|v| place(u, v)));
    let weights = round.iter().map(|u| up.iter().map(|v| u.1 * v.1));
    NurbsSurface::new(
        2,
        2,
        points.map(Iterator::collect).collect(),
        weights.map(Iterator::collect).collect(),
        knots_u,
        knots_v,
    )
}

/// Whether a point on such a torus is on its outer sheet. Those of the inner one are as far from
/// the arc's centre on the other side of the axis.
fn on_outer(frame: &Frame, major: f64, minor: f64, p: V3) -> bool {
    let [x, y, z] = frame.to_local(p);
    ((x.hypot(y) - major).hypot(z) - minor).abs() < JOIN
}

/// The frame turned about its axis so that a face with these edges is clear of where the sheet
/// closes on itself, unless the face goes all the way round.
fn opened(frame: &Frame, edges: impl Iterator<Item = V3>) -> Frame {
    let mut at: Vec<f64> = edges
        .map(|p| frame.to_local(p))
        // On the axis is no way round it.
        .filter(|p| p[0].hypot(p[1]) > JOIN)
        .map(|p| p[1].atan2(p[0]).rem_euclid(TAU))
        .collect();
    at.sort_by(f64::total_cmp);
    let next = at
        .iter()
        .skip(1)
        .copied()
        .chain(at.first().map(|a| a + TAU));
    let gaps = at.iter().copied().zip(next);
    let widest = gaps.max_by(|a, b| (a.1 - a.0).total_cmp(&(b.1 - b.0)));
    match widest {
        Some((a, b)) if b - a > WIDE => {
            // Off the middle, or the edges of half a turn would run along the spline's knots.
            let (s, c) = (a + 0.37 * (b - a)).sin_cos();
            let x = add(scale(frame.x, c), scale(frame.y, s));
            let y = add(scale(frame.y, c), scale(frame.x, -s));
            Frame::new(frame.origin, x, y, frame.z)
        }
        _ => *frame,
    }
}

/// The part with a spline for each such torus, and the torus that each of those faces is.
pub fn unfolded(part: Part) -> (Part, BTreeMap<usize, Surface>) {
    let mut faces = part.faces.clone();
    let mut were = BTreeMap::new();
    for (f, face) in faces.iter_mut().enumerate() {
        let Surface::Torus {
            frame,
            major,
            minor,
        } = &face.surface
        else {
            continue;
        };
        if !crosses(&face.surface) {
            continue;
        }
        let edges = face.loops.iter().flat_map(|l| &l.edges);
        let around = edges.flat_map(|(e, _)| &part.edges[*e].samples);
        if !around.clone().all(|p| on_outer(frame, *major, *minor, *p)) {
            continue;
        }
        let frame = opened(frame, around.copied());
        if let Some(sheet) = sheet(&frame, *major, *minor) {
            let spline = Surface::Freeform {
                kind: "BSPLINE",
                surface: Box::new(sheet),
            };
            were.insert(f, std::mem::replace(&mut face.surface, spline));
            // They were in the torus's own parameters.
            face.pcurves.clear();
        }
    }
    if were.is_empty() {
        return (part, were);
    }
    (
        Part::new(faces, part.edges.clone(), part.solids.clone()),
        were,
    )
}

/// The part as it was before that, if it isn't the same.
pub fn folded(part: &Part, were: &BTreeMap<usize, Surface>) -> Option<Part> {
    if were.is_empty() {
        return None;
    }
    let mut faces = part.faces.clone();
    for (f, torus) in were {
        faces[*f].surface = torus.clone();
        faces[*f].pcurves.clear();
    }
    Some(Part::new(faces, part.edges.clone(), part.solids.clone()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use quiddity::kernel::geom::{norm, sub};

    #[test]
    fn the_spline_is_the_outer_sheet() {
        let frame = Frame::new([1., 2., 3.], [0., 1., 0.], [0., 0., 1.], [1., 0., 0.]);
        for (major, minor) in [(-20., 22.), (-0.3, 9.), (0.3, 9.), (6., 6.5)] {
            let torus = Surface::Torus {
                frame,
                major,
                minor,
            };
            assert!(crosses(&torus));
            let end = pole(major, minor);
            let sheet = sheet(&frame, major, minor).unwrap();
            for i in 0..=40 {
                for j in 0..=40 {
                    let (u, v) = (f64::from(i) / 40. * TAU, end * (f64::from(j) / 20. - 1.));
                    let [x, y, z] = frame.to_local(sheet.value(u, v));
                    let out = x.hypot(y);
                    let off = (out - major).hypot(z) - minor;
                    assert!(off.abs() < 1e-9, "{major} {u} {v}: {off}");
                }
            }
            for v in [-end, end] {
                let [x, y, _] = frame.to_local(sheet.value(1., v));
                assert!(x.hypot(y) < 1e-6);
            }
            let there = torus.value(0., 0.);
            assert!(norm(sub(there, sheet.value(0., 0.))) < 1e-9);
        }
    }

    #[test]
    fn a_point_of_the_inner_sheet_is_told_from_the_outer() {
        let frame = Frame::new([1., 2., 3.], [0., 1., 0.], [0., 0., 1.], [1., 0., 0.]);
        for (major, minor) in [(-20., 22.), (0.3, 9.), (6., 6.5)] {
            let torus = Surface::Torus {
                frame,
                major,
                minor,
            };
            let end = pole(major, minor);
            for k in 1..20 {
                let v = end * (f64::from(k) / 10. - 1.);
                assert!(on_outer(&frame, major, minor, torus.value(0.7, v)));
                let past = end + (TAU - 2. * end) * f64::from(k) / 20.;
                assert!(!on_outer(&frame, major, minor, torus.value(0.7, past)));
            }
        }
    }

    #[test]
    fn a_ring_is_left_alone() {
        let frame = Frame::new([0.; 3], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
        let ring = |major: f64, minor: f64| Surface::Torus {
            frame,
            major,
            minor,
        };
        assert!(!crosses(&ring(5., 2.)));
        assert!(!crosses(&ring(5., 5.)));
        assert!(crosses(&ring(5., 5.1)) && crosses(&ring(-5., 5.1)));
    }
}
