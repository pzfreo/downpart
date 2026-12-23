//! Knobs and hollows turned about an axis, such as a round pocket with a ball end, which no
//! drill or straight cut makes.

use crate::flat::{Bow, Loop, Piece, dist, near};
use crate::plan::{Axis, tidy};
use crate::profile::{JOIN, P2};
use crate::recognised::V3;
use crate::solid::{Solid, flatten, lift};
use quiddity::kernel::geom::{Surface, dot, sub};
use serde::Serialize;
use std::collections::BTreeSet;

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
        let (frame, ways, adds) = match &solid.part.faces[f].surface {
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
            if let Some(found) = about(solid, f, axis, centre, adds, holes) {
                out.push(found);
                break;
            }
        }
    }
    out
}

/// The knob or hollow that a face belongs to, if everything round it is turned about this axis.
fn about(
    solid: &Solid,
    seed: usize,
    axis: Axis,
    centre: P2,
    adds: bool,
    holes: &BTreeSet<usize>,
) -> Option<(Turned, BTreeSet<usize>)> {
    let i = axis.index();
    let mut d = [0.; 3];
    d[i] = 1.;
    let section = |p: &V3| [dist(flatten(axis, *p), centre), p[i]];
    let ring = |e: &usize| {
        let edge = &solid.part.edges[*e];
        let at = section(&edge.start);
        edge.samples.iter().all(|p| dist(section(p), at) < ROUGH)
    };
    let tapers = matches!(solid.part.faces[seed].surface, Surface::Cone { .. });
    let round = |f: usize| match &solid.part.faces[f].surface {
        Surface::Sphere { frame, .. } => near(flatten(axis, frame.origin), centre),
        // A taper ends where the straight part of a boss begins, which is drawn by itself.
        Surface::Cylinder { .. } if tapers => false,
        Surface::Cylinder { frame, .. }
        | Surface::Cone { frame, .. }
        | Surface::Torus { frame, .. } => {
            dot(frame.z, d).abs() > 1. - 1e-9 && near(flatten(axis, frame.origin), centre)
        }
        // A flat end, whatever is drilled in it.
        Surface::Plane { frame } if tapers && dot(frame.z, d).abs() > 1. - 1e-9 => {
            let outer = solid.part.outer_loop(f).unwrap_or(0);
            let drilled = |e: &usize| {
                let beside = solid.neighbours(f).into_iter();
                beside
                    .filter(|n| solid.part.shared_edges(f, *n).contains(e))
                    .all(|n| holes.contains(&n))
            };
            let loops = solid.part.faces[f].loops.iter().enumerate();
            loops.clone().all(|(k, l)| {
                l.edges
                    .iter()
                    .all(|(e, _)| if k == outer { ring(e) } else { drilled(e) })
            })
        }
        _ => false,
    };
    let mut faces = BTreeSet::from([seed]);
    let mut todo = vec![seed];
    while let Some(f) = todo.pop() {
        for n in solid.neighbours(f) {
            if !(tapers && holes.contains(&n)) && round(n) && faces.insert(n) {
                todo.push(n);
            }
        }
    }

    // Each edge must be a ring about the axis, but for seams between its own faces and the
    // mouths of holes.
    let mut rings: Vec<(P2, bool)> = Vec::new();
    for f in &faces {
        for (e, _) in solid.part.faces[*f].loops.iter().flat_map(|l| &l.edges) {
            let at = section(&solid.part.edges[*e].start);
            let beyond: Vec<usize> = solid
                .neighbours(*f)
                .into_iter()
                .filter(|n| !faces.contains(n) && solid.part.shared_edges(*f, *n).contains(e))
                .collect();
            if tapers && !beyond.is_empty() && beyond.iter().all(|n| holes.contains(n)) {
                continue;
            }
            if !ring(e) || at[0] < JOIN {
                if !beyond.is_empty() {
                    return None;
                }
                continue;
            }
            match rings.iter_mut().find(|r| near(r.0, at)) {
                Some(r) => r.1 |= !beyond.is_empty(),
                None => rings.push((at, !beyond.is_empty())),
            }
        }
    }
    let mouths: Vec<P2> = rings.iter().filter(|r| r.1).map(|r| r.0).collect();
    if mouths.len() > if tapers { 2 } else { 1 } {
        return None;
    }

    // Follow the section from a mouth, or else from the axis, to the other end.
    let mut left: Vec<usize> = Vec::new();
    for f in &faces {
        let same = |g: &usize| same_surface(solid, *f, *g);
        if !left.iter().any(same) {
            left.push(*f);
        }
    }
    let on = |f: usize, p: P2| away(solid, f, i, p) < JOIN;
    let middle = |f: usize| solid.outward(f).map(|o| section(&o.0));
    // Where a face meets the axis, if it does.
    let pole = |f: usize| match &solid.part.faces[f].surface {
        Surface::Sphere { frame, radius } => {
            let c = frame.origin[i];
            let up = if middle(f)?[1] > c { 1. } else { -1. };
            Some([0., c + up * radius])
        }
        Surface::Plane { frame } => Some([0., frame.origin[i]]),
        Surface::Cone {
            frame,
            radius,
            semi_angle,
        } => Some([0., frame.origin[i] - radius / semi_angle.tan() * frame.z[i]]),
        _ => None,
    };
    let start = if let Some(m) = mouths.first() {
        *m
    } else if let ([f], Surface::Sphere { frame, radius }) =
        (&left[..], &solid.part.faces[seed].surface)
    {
        // A whole ball starts at one pole and ends at the other.
        let _ = f;
        [0., frame.origin[i] - radius]
    } else {
        let ends = |f: &&usize| rings.iter().filter(|r| on(**f, r.0)).count() == 1;
        pole(*left.iter().find(ends)?)?
    };
    let mut at = start;
    let mut pieces = Vec::new();
    while !left.is_empty() {
        let k = left.iter().position(|f| on(*f, at))?;
        let f = left.swap_remove(k);
        let next = rings.iter().find(|r| {
            !near(r.0, at)
                && on(f, r.0)
                && (left.iter().any(|g| on(*g, r.0)) || r.1 && !near(r.0, start))
        });
        let end = match next {
            Some(r) => r.0,
            None => pole(f)?,
        };
        let centre = match &solid.part.faces[f].surface {
            Surface::Sphere { frame, .. } => Some([0., frame.origin[i]]),
            Surface::Torus { frame, major, .. } => Some([*major, frame.origin[i]]),
            _ => None,
        };
        let end = match (&solid.part.faces[f].surface, pieces.is_empty()) {
            // The other pole of a whole ball.
            (Surface::Sphere { frame, radius }, true) if start[0] < JOIN && next.is_none() => {
                [0., frame.origin[i] + radius]
            }
            _ => end,
        };
        let m = middle(f)?;
        let bow = centre.map(|c| {
            let turn = |a: P2, b: P2| (a[0] - c[0]) * (b[1] - c[1]) - (a[1] - c[1]) * (b[0] - c[0]);
            // The way round that passes the face's own middle.
            let ccw = if turn(at, m).abs() > 1e-9 {
                turn(at, m) > 0.
            } else {
                turn(m, end) > 0.
            };
            Bow {
                centre: c.map(tidy),
                ccw,
            }
        });
        pieces.push(Piece {
            curve: 0,
            start: at.map(tidy),
            end: end.map(tidy),
            bow,
        });
        at = end;
    }
    // Back along the axis.
    let round_by = [at, [0., at[1]], [0., start[1]], start];
    for w in round_by.windows(2) {
        if dist(w[0], w[1]) > JOIN {
            pieces.push(Piece::line(w[0].map(tidy), w[1].map(tidy)));
        }
    }
    let outline = Loop { pieces };
    let outline = if outline.area() < 0. {
        Loop {
            pieces: outline.pieces.iter().rev().map(|p| p.reversed()).collect(),
        }
    } else {
        outline
    };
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

fn same_surface(solid: &Solid, a: usize, b: usize) -> bool {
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
        ) => at(f.origin, g.origin) && close(*m, *n) && close(*r, *s),
        (Surface::Cylinder { radius: r, .. }, Surface::Cylinder { radius: s, .. }) => close(*r, *s),
        (Surface::Plane { frame: f }, Surface::Plane { frame: g }) => {
            close(dot(f.origin, f.z), dot(g.origin, f.z))
        }
        (Surface::Cone { semi_angle: a, .. }, Surface::Cone { semi_angle: b, .. }) => {
            (a.abs() - b.abs()).abs() < 1e-9
        }
        _ => false,
    }
}

/// How far a point of the section is from a turned surface.
fn away(solid: &Solid, f: usize, i: usize, p: P2) -> f64 {
    match &solid.part.faces[f].surface {
        Surface::Sphere { frame, radius } => (dist(p, [0., frame.origin[i]]) - radius).abs(),
        Surface::Torus {
            frame,
            major,
            minor,
        } => (dist(p, [*major, frame.origin[i]]) - minor).abs(),
        Surface::Cylinder { radius, .. } => (p[0] - radius).abs(),
        Surface::Cone {
            frame,
            radius,
            semi_angle,
        } => {
            let t = (p[1] - frame.origin[i]) * frame.z[i];
            ((radius + t * semi_angle.tan()).abs() - p[0]).abs()
        }
        Surface::Plane { frame } => (p[1] - frame.origin[i]).abs(),
        _ => f64::INFINITY,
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
            Some(s) if same_surface(solid, s.face, f) => {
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
                        centre: c.map(tidy),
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
                let (inner, outer) = (s.inner.map(tidy), s.outer.map(tidy));
                go([inner[0], lo], None);
                go(inner, None);
                go(outer, s.bow);
                go([far, outer[1]], None);
            } else {
                go([far, lo], None);
            }
            if let Some(s) = up {
                let (inner, outer) = (s.inner.map(tidy), s.outer.map(tidy));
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
