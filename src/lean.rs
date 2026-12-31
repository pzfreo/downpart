//! Parts that a flat takes a whole side off at an angle, such as a housing that leans and stands
//! on a level foot. Whatever the flat cut through has lost its wall there, so the part is filled
//! out to where that wall was. The filled part is planned like any other, and the flat then
//! trims it.
//!
//! The flat only ever trims what lies wholly behind it, so it can't take anything else away.

use crate::Decompiled;
use crate::block::{Block, Checker};
use crate::boxed::Trim;
use crate::emit;
use crate::plan::{Body, Check, Style};
use crate::profile::JOIN;
use crate::recognised::V3;
use crate::solid::{self, Solid, lift};
use quiddity::Part;
use quiddity::kernel::brep::{self, Edge, Face, Loop};
use quiddity::kernel::geom::{Curve, Frame, Surface, add, cross, dot, norm, scale, sub, unit};
use std::f64::consts::TAU;

/// How near to each other two places are that are one.
const SAME: f64 = 1e-6;

/// A part without one of its flats.
struct Filled {
    bytes: Vec<u8>,
    part: Part,
    /// How far along the way out of the material the flat is.
    level: f64,
    out: V3,
}

/// The part as another one that a flat trims, if it can be planned so.
pub fn trimmed(name: &str, solid: &Solid, style: Style) -> Option<Decompiled> {
    if style == Style::Outline {
        return None;
    }
    let read = solid.as_read();
    let wholes = filled(read.as_ref().unwrap_or(&solid.part));
    if wholes.is_empty() {
        return None;
    }
    let checker = Checker::new(solid);
    for whole in wholes {
        let flat = flat(&whole);
        let trim = |b: &mut Block| b.trims.push(flat);
        let done = with_plan(name, whole.bytes, whole.part, style, &checker, trim);
        if done.is_some() {
            return done;
        }
    }
    None
}

/// The plan of a part that was made from another one, changed so that it's the other's.
pub fn with_plan(
    name: &str,
    bytes: Vec<u8>,
    part: Part,
    style: Style,
    checker: &Checker,
    change: impl FnOnce(&mut Block),
) -> Option<Decompiled> {
    let room = part.bounds();
    let mut done = crate::as_it_lies(name, bytes, Solid::new(part), style).ok()?;
    // The check below knows nothing of threads.
    if !done.plan.threads.is_empty() {
        return None;
    }
    let Body::Block(block) = &mut done.plan.body else {
        return None;
    };
    if !within(block, room.min, room.max) {
        return None;
    }
    change(block);
    // It's held against the part as it is, and not only as it was made.
    done.plan.check = Check::Points(checker.proved(block).ok()?);
    done.source = emit::part(&done.plan);
    Some(done)
}

/// Whether all that a plan adds is known to stay in the box round the part it's a plan of.
/// Otherwise its cuts would have to take the rest off, and points alone don't show that they do.
fn within(block: &Block, min: V3, max: V3) -> bool {
    let shaped = block.lofts.len()
        + block.tubes.len()
        + block.slants.len()
        + block.mouldings.len()
        + block.drafted.len();
    shaped == 0
        && block.turned.iter().all(|t| !t.adds)
        && block.solids.iter().chain(&block.cuts).all(|s| {
            let (lo, hi) = s.outline.bounds();
            let (lo, hi) = (lift(s.axis, lo, s.lo), lift(s.axis, hi, s.hi));
            !s.adds || (0..3).all(|i| lo[i] > min[i] - JOIN && hi[i] < max[i] + JOIN)
        })
}

/// The flat as a cut that takes off all of a filled part that is beyond it.
fn flat(whole: &Filled) -> Trim {
    const CLEAR: f64 = 1.;
    let out = whole.out;
    let b = whole.part.bounds();
    let steepest = (0..3)
        .max_by(|i, j| out[*i].abs().total_cmp(&out[*j].abs()))
        .unwrap_or(0);
    let mut origin = scale(add(b.min, b.max), 0.5).map(f64::round);
    origin[steepest] = 0.;
    origin[steepest] = (whole.level - dot(origin, out)) / out[steepest];
    // Along an axis if the flat runs along one.
    let along = (0..3).find(|i| out[*i].abs() < 1e-9);
    let mut x = [0.; 3];
    x[along.unwrap_or((steepest + 1) % 3)] = 1.;
    let x = sub(x, scale(out, dot(x, out)));
    let x = scale(x, 1. / norm(x));
    let y = cross(out, x);
    let corners = (0..8).map(|k| {
        let corner = [0, 1, 2].map(|i| if k >> i & 1 == 0 { b.min[i] } else { b.max[i] });
        sub(corner, origin)
    });
    let corners: Vec<V3> = corners.collect();
    let reach = |d: V3| {
        let far = corners.iter().map(|p| dot(*p, d).abs()).fold(0., f64::max);
        far.ceil() + CLEAR
    };
    let deep = corners.iter().map(|p| dot(*p, out)).fold(0., f64::max);
    Trim::Flat {
        origin,
        out,
        x,
        half: [reach(x), reach(y)],
        depth: deep.ceil() + CLEAR,
    }
}

/// The ways to fill a part out, for each flat that is square to no axis and has all of the part
/// behind it.
fn filled(part: &Part) -> Vec<Filled> {
    // Splines take far longer to measure than the rest, which mostly settle it.
    let is_spline = |f: &usize| matches!(part.faces[*f].surface, Surface::Freeform { .. });
    let (splines, plain): (Vec<usize>, Vec<usize>) = (0..part.faces.len()).partition(is_spline);
    let mut done = Vec::new();
    if part.solids.len() != 1 {
        return done;
    }
    for f in 0..part.faces.len() {
        let Surface::Plane { frame } = &part.faces[f].surface else {
            continue;
        };
        if frame.z.iter().any(|v| v.abs() > 1. - 1e-9) {
            continue;
        }
        let level = dot(frame.origin, frame.z);
        let (mut lo, mut hi) = part.extent_along(&plain, frame.z);
        for s in &splines {
            if hi >= level + SAME && lo <= level - SAME {
                break;
            }
            let (a, b) = part.extent_along(&[*s], frame.z);
            (lo, hi) = (lo.min(a), hi.max(b));
        }
        let out = if hi < level + SAME {
            frame.z
        } else if lo > level - SAME {
            scale(frame.z, -1.)
        } else {
            continue;
        };
        for (way, to) in walls(part, f, out) {
            if let Some((bytes, part)) = moved(part, f, way, to) {
                done.push(Filled {
                    bytes,
                    part,
                    level: dot(frame.origin, out),
                    out,
                });
            }
        }
    }
    done
}

/// The flats that a flat may stand in for, each square to an axis and just touching the rounded
/// corners that the flat cuts through. The nearest way comes first.
fn walls(part: &Part, f: usize, out: V3) -> Vec<(V3, f64)> {
    let mut ways: Vec<V3> = (0..3)
        .filter(|i| out[*i].abs() > 1e-3)
        .map(|i| {
            let mut way = [0.; 3];
            way[i] = out[i].signum();
            way
        })
        .collect();
    ways.sort_by(|a, b| dot(*b, out).total_cmp(&dot(*a, out)));
    let mut found = Vec::new();
    for way in ways {
        let (_, far) = part.extent_along(&[f], way);
        let mut levels: Vec<f64> = part
            .neighbours(f)
            .into_iter()
            .filter_map(|n| match &part.faces[n].surface {
                Surface::Cylinder { frame, radius } if dot(frame.z, way).abs() < 1e-9 => {
                    Some(dot(frame.origin, way) + radius)
                }
                Surface::Sphere { frame, radius } => Some(dot(frame.origin, way) + radius),
                _ => None,
            })
            .filter(|l| *l > far + SAME)
            .collect();
        levels.sort_by(f64::total_cmp);
        levels.dedup_by(|a, b| (*a - *b).abs() < SAME);
        found.extend(levels.into_iter().map(|l| (way, l)));
    }
    found
}

/// An edge that ended at the flat, on its way to the wall.
#[derive(Clone)]
struct Ray {
    /// The edge in the part, or in what is added to it.
    edge: usize,
    curve: Curve,
    from: V3,
    /// Along the curve's own sense, or against it.
    forward: bool,
}

impl Ray {
    /// How far on along the curve a point on it is.
    fn travel(&self, p: V3) -> f64 {
        let d = self.curve.parameter(p) - self.curve.parameter(self.from);
        let d = if self.forward { d } else { -d };
        match self.curve.period() {
            // A turn less a hair is no turn at all.
            Some(turn) => {
                let d = d.rem_euclid(turn);
                if d > turn - 1e-7 { 0. } else { d }
            }
            None => d,
        }
    }

    fn holds(&self, p: V3) -> bool {
        norm(sub(self.curve.value(self.curve.parameter(p)), p)) < SAME
    }

    /// Where it first comes to a plane.
    fn meets(&self, normal: V3, level: f64) -> Option<V3> {
        match &self.curve {
            Curve::Line { dir, .. } => {
                let rate = dot(*dir, normal);
                if rate.abs() < 1e-9 * norm(*dir) {
                    return None;
                }
                let p = add(
                    self.from,
                    scale(*dir, (level - dot(self.from, normal)) / rate),
                );
                (self.travel(p) > -SAME).then_some(p)
            }
            Curve::Circle { frame, radius } => {
                let (a, b) = (radius * dot(frame.x, normal), radius * dot(frame.y, normal));
                let reach = a.hypot(b);
                let up = level - dot(frame.origin, normal);
                if reach < SAME || up.abs() > reach + SAME {
                    return None;
                }
                let top = b.atan2(a);
                // A circle that only just touches the plane does so in one place.
                let half = if reach - up.abs() < SAME {
                    if up > 0. { 0. } else { TAU / 2. }
                } else {
                    (up / reach).acos()
                };
                [top - half, top + half]
                    .map(|t| self.curve.value(t))
                    .into_iter()
                    .min_by(|p, q| self.travel(*p).total_cmp(&self.travel(*q)))
            }
            _ => None,
        }
    }
}

/// One side of the flat, and the edges that stand in for it on the face there.
struct Side {
    face: usize,
    edge: usize,
    /// Edges that start at its first end, and at its last, on their way to the wall.
    left: Vec<usize>,
    right: Vec<usize>,
}

/// The curve in which a flat meets another face, through a point that is on both.
fn meeting(a: &Surface, b: &Surface, p: V3) -> Option<Curve> {
    let (Surface::Plane { frame: flat }, other) = (a, b) else {
        return if matches!(b, Surface::Plane { .. }) {
            meeting(b, a, p)
        } else {
            None
        };
    };
    let round = |frame: &Frame| {
        let centre = add(
            frame.origin,
            scale(frame.z, dot(sub(p, frame.origin), frame.z)),
        );
        let x = unit(sub(p, centre))?;
        Some(Curve::Circle {
            frame: Frame::new(centre, x, cross(frame.z, x), frame.z),
            radius: norm(sub(p, centre)),
        })
    };
    match other {
        Surface::Plane { frame } => {
            let dir = cross(flat.z, frame.z);
            (norm(dir) > 1e-6).then_some(())?;
            Some(Curve::Line {
                origin: p,
                dir: unit(dir)?,
            })
        }
        Surface::Cylinder { frame, .. } if dot(frame.z, flat.z).abs() < 1e-9 => Some(Curve::Line {
            origin: p,
            dir: frame.z,
        }),
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. }
            if norm(cross(frame.z, flat.z)) < 1e-9 =>
        {
            round(frame)
        }
        _ => None,
    }
}

/// The part with a flat moved out to stand square to `way` at a level, and the faces beside it
/// carried on to there. Faces that come to an end before that let those beside them meet.
fn moved(part: &Part, f: usize, way: V3, to: f64) -> Option<(Vec<u8>, Part)> {
    let mut faces = part.faces.clone();
    let mut edges = part.edges.clone();
    let [around] = &faces[f].loops[..] else {
        return None;
    };
    let around = around.edges.clone();
    let mut next = 1 + edges
        .iter()
        .map(|e| e.vertices.0.max(e.vertices.1))
        .max()
        .unwrap_or(0);
    let mut sides = Vec::new();
    for (e, _) in &around {
        let beside: Vec<usize> = part.edge_faces()[*e]
            .iter()
            .copied()
            .filter(|n| *n != f)
            .collect();
        let [face] = beside[..] else {
            return None;
        };
        sides.push(Side {
            face,
            edge: *e,
            left: Vec::new(),
            right: Vec::new(),
        });
    }
    // The edge that ends at each corner of the flat runs on.
    let count = sides.len();
    let mut rays: Vec<(usize, Ray)> = Vec::new();
    for k in 0..count {
        let (e, forward) = around[k];
        let ends = edges[e].vertices;
        let corner = if forward { ends.0 } else { ends.1 };
        let at = |v: &Edge| v.vertices.0 == corner || v.vertices.1 == corner;
        let there: Vec<usize> = (0..edges.len()).filter(|i| at(&edges[*i])).collect();
        let before = around[(k + count - 1) % count].0;
        let [ray] = there
            .iter()
            .copied()
            .filter(|i| *i != e && *i != before)
            .collect::<Vec<_>>()[..]
        else {
            return None;
        };
        let joins = &part.edge_faces()[ray];
        let last = sides[(k + count - 1) % count].face;
        if there.len() != 3 || !joins.contains(&last) || !joins.contains(&sides[k].face) {
            return None;
        }
        let edge = &edges[ray];
        if edge.is_closed() {
            return None;
        }
        let ends_here = edge.vertices.1 == corner;
        rays.push((
            k,
            Ray {
                edge: ray,
                curve: edge.curve.clone(),
                from: if ends_here { edge.end } else { edge.start },
                forward: edge.same_sense == ends_here,
            },
        ));
    }
    let end_at = |edges: &mut Vec<Edge>, ray: &Ray, p: V3, id: usize| {
        let edge = &mut edges[ray.edge];
        // Its start stays, unless that is where it met the flat.
        if edge.same_sense == ray.forward {
            (edge.end, edge.vertices.1) = (p, id);
        } else {
            (edge.start, edge.vertices.0) = (p, id);
        }
        edge.samples = vec![edge.start, edge.end];
    };
    // Between each ray and the next is one face. Where the two meet, that face is done.
    loop {
        let n = rays.len();
        if n < 3 {
            return None;
        }
        let mut first: Option<(f64, usize, V3)> = None;
        for i in 0..n {
            let (a, b) = (&rays[i].1, &rays[(i + 1) % n].1);
            let before = &faces[sides[rays[(i + n - 1) % n].0].face].surface;
            let after = &faces[sides[rays[(i + 1) % n].0].face].surface;
            let hit = match (before, after) {
                (Surface::Plane { frame }, _) => b.meets(frame.z, dot(frame.origin, frame.z)),
                (_, Surface::Plane { frame }) => a.meets(frame.z, dot(frame.origin, frame.z)),
                _ => None,
            };
            let Some(p) = hit.filter(|p| a.holds(*p) && b.holds(*p)) else {
                continue;
            };
            let level = dot(p, way);
            // Each has to come to the other before it comes to the wall.
            let ahead = |r: &Ray| {
                r.meets(way, to)
                    .is_none_or(|w| r.travel(p) < r.travel(w) - SAME)
            };
            if level < to - SAME
                && ahead(a)
                && ahead(b)
                && first.is_none_or(|(l, _, _)| level < l - SAME)
            {
                first = Some((level, i, p));
            }
        }
        let Some((_, i, p)) = first else {
            break;
        };
        let j = (i + 1) % n;
        let last = rays[(i + n - 1) % n].0;
        let after = rays[j].0;
        let curve = meeting(
            &faces[sides[last].face].surface,
            &faces[sides[after].face].surface,
            p,
        )?;
        let rise = dot(curve.derivative(curve.parameter(p)), way);
        if rise.abs() < 1e-6 {
            return None;
        }
        let id = next;
        next += 1;
        end_at(&mut edges, &rays[i].1, p, id);
        end_at(&mut edges, &rays[j].1, p, id);
        let edge = edges.len();
        edges.push(Edge::new(
            curve.clone(),
            p,
            p,
            (id, id),
            rise > 0.,
            vec![p, p],
        ));
        sides[last].right.push(edge);
        sides[after].left.push(edge);
        rays[i] = (
            after,
            Ray {
                edge,
                curve,
                from: p,
                forward: rise > 0.,
            },
        );
        rays.remove(j);
    }
    // The rest come to the wall, some of them at one place.
    let n = rays.len();
    let mut corners: Vec<(V3, usize)> = Vec::new();
    for (_, r) in &rays {
        let p = r.meets(way, to)?;
        let known = corners.iter().find(|(q, _)| norm(sub(*q, p)) < 10. * SAME);
        let corner = known.copied().unwrap_or_else(|| {
            next += 1;
            (p, next - 1)
        });
        end_at(&mut edges, r, corner.0, corner.1);
        corners.push(corner);
    }
    let Surface::Plane { frame } = &faces[f].surface else {
        return None;
    };
    let z = if dot(frame.z, way) > 0. {
        way
    } else {
        scale(way, -1.)
    };
    let x = [z[1].abs(), z[2].abs(), z[0].abs()];
    let wall = Surface::Plane {
        frame: Frame::new(scale(way, to), x, cross(z, x), z),
    };
    let mut rim = Vec::new();
    for i in 0..n {
        let k = rays[i].0;
        let ((a, from), (b, id)) = (corners[i], corners[(i + 1) % n]);
        let mut path: Vec<(usize, bool)> = sides[k].left.iter().map(|e| (*e, true)).collect();
        if from != id {
            let curve = meeting(&wall, &faces[sides[k].face].surface, a)?;
            let Curve::Line { dir, .. } = curve else {
                return None;
            };
            let along = sub(b, a);
            if norm(cross(along, dir)) > SAME * norm(dir) {
                return None;
            }
            let edge = edges.len();
            edges.push(Edge::new(
                curve,
                a,
                b,
                (from, id),
                dot(along, dir) > 0.,
                vec![a, b],
            ));
            path.push((edge, true));
            rim.push((edge, true));
        }
        path.extend(sides[k].right.iter().rev().map(|e| (*e, false)));
        put(&mut faces, &sides[k], &path)?;
    }
    for (k, side) in sides.iter().enumerate() {
        if rays.iter().all(|r| r.0 != k) {
            let mut path: Vec<(usize, bool)> = side.left.iter().map(|e| (*e, true)).collect();
            path.extend(side.right.iter().rev().map(|e| (*e, false)));
            put(&mut faces, side, &path)?;
        }
    }
    faces[f].surface = wall;
    faces[f].loops = vec![Loop::new(rim)];
    for face in &mut faces {
        let changed = |e: usize| {
            edges
                .get(e)
                .zip(part.edges.get(e))
                .is_none_or(|(a, b)| a.vertices != b.vertices)
        };
        face.pcurves.retain(|p| !changed(p.0));
    }
    faces[f].pcurves.clear();
    read_back(part, faces, edges)
}

/// Puts a path in place of an edge of the flat, on the face beside it. That face goes along it
/// the other way than the flat does.
fn put(faces: &mut [Face], side: &Side, path: &[(usize, bool)]) -> Option<()> {
    let of = faces[side.face]
        .loops
        .iter_mut()
        .find(|l| l.edges.iter().any(|(e, _)| *e == side.edge))?;
    let at = of.edges.iter().position(|(e, _)| *e == side.edge)?;
    let back = path.iter().rev().map(|(e, forward)| (*e, !forward));
    of.edges.splice(at..=at, back);
    Some(())
}

/// A changed part written as a file and read back, if it is a sound solid whose volume moved
/// in the expected direction (`grow`: larger, `!grow`: smaller).
pub(crate) fn read_back_checked(
    part: &Part,
    faces: Vec<Face>,
    edges: Vec<Edge>,
    grow: bool,
) -> Option<(Vec<u8>, Part)> {
    let whole = brep::Solid::new((0..faces.len()).collect());
    let bytes = solid::extract(&Part::new(faces, edges, vec![whole]), 0).ok()?;
    let after = quiddity::read_step(&bytes).ok()?;
    let volume = |p: &Part| p.solid_mass(0).map(|m| m.0);
    let (v_after, v_before) = (volume(&after)?, volume(part)?);
    let vol_ok = if grow {
        v_after > v_before
    } else {
        v_after < v_before
    };
    (after.solids.len() == 1 && after.solid_is_geometrically_valid(0) && vol_ok)
        .then_some((bytes, after))
}

/// A changed part written as a file and read back, if it is a sound solid larger than it was.
pub fn read_back(part: &Part, faces: Vec<Face>, edges: Vec<Edge>) -> Option<(Vec<u8>, Part)> {
    read_back_checked(part, faces, edges, true)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn part(name: &str) -> Part {
        let path = format!("{}/tests/fixtures/{name}.step", env!("CARGO_MANIFEST_DIR"));
        quiddity::read_step(&std::fs::read(path).unwrap()).unwrap()
    }

    #[test]
    fn a_side_is_filled_out_to_where_its_corners_were_round() {
        let part = part("leaning_tray");
        let all = filled(&part);
        let b = all[0].part.bounds();
        // The plate is 90 by 70 by 14, about the origin.
        for (is, was) in b
            .min
            .iter()
            .chain(&b.max)
            .zip([-45., -35., 0., 45., 35., 14.])
        {
            assert!((is - was).abs() < 1e-6, "{b:?}");
        }
    }

    #[test]
    fn a_flat_with_some_of_the_part_beyond_it_is_left_alone() {
        // Its slopes run into a hub or a wall that stands out past them.
        for name in ["ribbed", "tapered_post", "plate"] {
            assert!(filled(&part(name)).is_empty(), "{name}");
        }
    }
}
