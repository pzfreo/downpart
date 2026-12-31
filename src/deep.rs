//! Parts with a round as deep as the part is thick, such as a shallow lid. No wall is left above
//! the round for a plan to read an outline from, so the part is planned with its flat face
//! raised, which gives it walls, and the plan is then lowered again.

use crate::Decompiled;
use crate::block::{Block, Checker};
use crate::lean::{read_back, with_plan};
use crate::plan::{Axis, Style, tidy};
use crate::profile::JOIN;
use crate::recognised::V3;
use crate::solid::{Solid, along};
use quiddity::Part;
use quiddity::kernel::brep::{Edge, Face, Loop};
use quiddity::kernel::geom::{Curve, Frame, Surface, cross, dot, norm, scale, sub, unit};
use std::collections::BTreeMap;

/// A part with its one flat side raised.
struct Raised {
    bytes: Vec<u8>,
    part: Part,
    axis: Axis,
    up: bool,
    /// Where the flat is, and where it was raised to.
    from: f64,
    to: f64,
}

/// The part planned with walls above its rounds, if it can be.
pub fn raised(name: &str, solid: &Solid, style: Style) -> Option<Decompiled> {
    let read = solid.as_read();
    let part = read.as_ref().unwrap_or(&solid.part);
    if style == Style::Outline || part.solids.len() != 1 {
        return None;
    }
    let all: Vec<Raised> = (0..part.faces.len())
        .filter_map(|f| lift_face(part, f))
        .collect();
    if all.is_empty() {
        return None;
    }
    let checker = Checker::new(solid);
    for r in all {
        let (axis, up, from, to) = (r.axis, r.up, r.from, r.to);
        let lower = |b: &mut Block| lowered(b, axis, up, from, to);
        if let Some(done) = with_plan(name, r.bytes, r.part, style, &checker, lower) {
            return Some(done);
        }
    }
    None
}

/// Takes what was added off a plan: whatever ends at the raised face ends at the real one.
fn lowered(b: &mut Block, axis: Axis, up: bool, from: f64, to: f64) {
    let there = |v: f64| (v - to).abs() < JOIN;
    for s in b.solids.iter_mut().filter(|s| s.axis == axis) {
        let end = if up { &mut s.hi } else { &mut s.lo };
        if there(*end) {
            *end = tidy(from);
        }
    }
    let i = axis.index();
    for h in &mut b.holes {
        let into = h.into[i] * if up { 1. } else { -1. };
        if into > -1. + 1e-9 {
            continue;
        }
        let mut shallower = false;
        for at in h.at.iter_mut().filter(|at| there(at[i])) {
            at[i] = tidy(from);
            shallower = true;
        }
        if shallower {
            h.depth = h.depth.map(|d| tidy(d - (to - from).abs()));
        }
    }
    let end = if up { &mut b.hi } else { &mut b.lo };
    end[i] = tidy(from);
}

/// The part with one flat raised, if rounds that end level with it are all that is beside it,
/// apart from openings that go straight down.
fn lift_face(part: &Part, f: usize) -> Option<Raised> {
    let Surface::Plane { frame } = &part.faces[f].surface else {
        return None;
    };
    let axis = [Axis::X, Axis::Y, Axis::Z]
        .into_iter()
        .find(|a| frame.z[a.index()].abs() > 1. - 1e-12)?;
    let i = axis.index();
    let from = frame.origin[i];
    let b = part.bounds();
    let up = if (b.max[i] - from).abs() < 1e-6 {
        true
    } else if (b.min[i] - from).abs() < 1e-6 {
        false
    } else {
        return None;
    };
    let mut way = [0.; 3];
    way[i] = if up { 1. } else { -1. };
    let beside = |e: usize| part.edge_faces()[e].iter().copied().find(|n| *n != f);
    // How deep a round is that ends upright at the flat.
    let round = |e: usize| {
        let level = |origin: V3| (origin[i] - from).abs() < 1e-6;
        match &part.faces[beside(e)?].surface {
            Surface::Cylinder { frame, radius }
                if frame.z[i].abs() < 1e-9 && level(frame.origin) =>
            {
                Some(*radius)
            }
            Surface::Sphere { frame, radius } if level(frame.origin) => Some(*radius),
            Surface::Torus { frame, minor, .. }
                if frame.z[i].abs() > 1. - 1e-12 && level(frame.origin) =>
            {
                Some(*minor)
            }
            _ => None,
        }
    };
    let loops: Vec<Vec<(usize, bool)>> = part.faces[f]
        .loops
        .iter()
        .map(|l| l.edges.clone())
        .collect();
    let rounds: Vec<Option<f64>> = loops
        .iter()
        .map(|l| {
            let all: Option<Vec<f64>> = l.iter().map(|(e, _)| round(*e)).collect();
            all.map(|r| r.into_iter().fold(0., f64::max))
        })
        .collect();
    let [outer] = (0..loops.len())
        .filter(|k| rounds[*k].is_some())
        .collect::<Vec<_>>()[..]
    else {
        return None;
    };
    let high = rounds[outer]?;
    if high < JOIN {
        return None;
    }
    let raise = |p: V3| along(p, way, high);
    let mut edges = part.edges.clone();
    let mut faces: Vec<Face> = part.faces.clone();
    let mut next = 1 + edges
        .iter()
        .map(|e| e.vertices.0.max(e.vertices.1))
        .max()
        .unwrap_or(0);
    // Openings run on up to the raised flat.
    for (k, l) in loops.iter().enumerate() {
        if k == outer {
            continue;
        }
        let own: Vec<usize> = l.iter().map(|(e, _)| *e).collect();
        let mut corners: Vec<usize> = own
            .iter()
            .flat_map(|e| [part.edges[*e].vertices.0, part.edges[*e].vertices.1])
            .collect();
        corners.sort_unstable();
        corners.dedup();
        for (e, edge) in edges.iter_mut().enumerate() {
            let ends = [
                corners.contains(&edge.vertices.0),
                corners.contains(&edge.vertices.1),
            ];
            if own.contains(&e) {
                *edge = shifted(edge, scale(way, high))?;
            } else if ends == [true, true] {
                return None;
            } else if ends != [false, false] {
                // It has to go down from there.
                let Curve::Line { .. } = edge.curve else {
                    return None;
                };
                let (top, foot) = if ends[0] {
                    (&mut edge.start, edge.end)
                } else {
                    (&mut edge.end, edge.start)
                };
                let d = sub(*top, foot);
                if dot(d, way) < (1. - 1e-12) * norm(d) {
                    return None;
                }
                *top = raise(*top);
                edge.samples = vec![edge.start, edge.end];
            }
        }
        for e in &own {
            let n = beside(*e)?;
            let straight = match &part.faces[n].surface {
                Surface::Plane { frame } => frame.z[i].abs() < 1e-9,
                Surface::Cylinder { frame, .. } => frame.z[i].abs() > 1. - 1e-12,
                _ => false,
            };
            if !straight {
                return None;
            }
            faces[n].pcurves.clear();
        }
    }
    // Upright edges from the corners of the outline, and a wall over each of its edges.
    let mut posts: BTreeMap<usize, (usize, usize)> = BTreeMap::new();
    let mut rim = Vec::new();
    for (e, forward) in &loops[outer] {
        let edge = part.edges[*e].clone();
        for (v, p) in [(edge.vertices.0, edge.start), (edge.vertices.1, edge.end)] {
            posts.entry(v).or_insert_with(|| {
                let line = Curve::Line {
                    origin: p,
                    dir: way,
                };
                let top = raise(p);
                edges.push(Edge::new(line, p, top, (v, next), true, vec![p, top]));
                next += 1;
                (edges.len() - 1, next - 1)
            });
        }
        let (a, b) = (posts[&edge.vertices.0], posts[&edge.vertices.1]);
        let mut top = shifted(&edge, scale(way, high))?;
        top.vertices = (a.1, b.1);
        edges.push(top);
        let top = edges.len() - 1;
        rim.push((top, *forward));
        let surface = match &edge.curve {
            Curve::Line { dir, .. } => {
                let x = unit(*dir)?;
                let z = cross(x, way);
                Surface::Plane {
                    frame: Frame::new(edge.start, x, cross(z, x), z),
                }
            }
            Curve::Circle { frame, radius } => Surface::Cylinder {
                frame: Frame::new(frame.origin, frame.x, cross(way, frame.x), way),
                radius: *radius,
            },
            _ => return None,
        };
        // The flat went round its outline with its material below. The wall takes over the
        // edge from it, and is as the flat was to the round beside it.
        let mut path = vec![(*e, true), (b.0, true), (top, false), (a.0, false)];
        if !forward {
            path = path.into_iter().rev().map(|(e, f)| (e, !f)).collect();
        }
        let mut wall = Face::new(surface, vec![Loop::new(path)]);
        // Going round the flat keeps it on the left, seen from outside, so the way out of the
        // wall is on the right.
        let middle = edge.midpoint();
        let tangent = edge.curve.derivative(edge.curve.parameter(middle));
        let along_flat = edge.same_sense == *forward;
        let outside = scale(cross(tangent, way), if along_flat { 1. } else { -1. });
        let normal = match &wall.surface {
            Surface::Plane { frame } => frame.z,
            _ => match &edge.curve {
                Curve::Circle { frame, .. } => sub(middle, frame.origin),
                _ => return None,
            },
        };
        wall.reversed = dot(normal, outside) < 0.;
        wall.solid = part.faces[f].solid;
        faces.push(wall);
    }
    let mut origin = frame.origin;
    origin = raise(origin);
    let flat = Frame::new(origin, frame.x, frame.y, frame.z);
    faces[f].surface = Surface::Plane { frame: flat };
    faces[f].loops[outer] = Loop::new(rim);
    faces[f].pcurves.clear();
    let (bytes, whole) = read_back(part, faces, edges)?;
    Some(Raised {
        bytes,
        part: whole,
        axis,
        up,
        from,
        to: from + way[i] * high,
    })
}

/// An edge moved as a whole.
pub(crate) fn shifted(edge: &Edge, by: V3) -> Option<Edge> {
    let put = |p: V3| along(p, by, 1.);
    let curve = match &edge.curve {
        Curve::Line { origin, dir } => Curve::Line {
            origin: put(*origin),
            dir: *dir,
        },
        Curve::Circle { frame, radius } => Curve::Circle {
            frame: Frame::new(put(frame.origin), frame.x, frame.y, frame.z),
            radius: *radius,
        },
        Curve::Ellipse {
            frame,
            major,
            minor,
        } => Curve::Ellipse {
            frame: Frame::new(put(frame.origin), frame.x, frame.y, frame.z),
            major: *major,
            minor: *minor,
        },
        _ => return None,
    };
    let samples = edge.samples.iter().map(|p| put(*p)).collect();
    Some(Edge::new(
        curve,
        put(edge.start),
        put(edge.end),
        edge.vertices,
        edge.same_sense,
        samples,
    ))
}
