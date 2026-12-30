//! The STEP solid's faces, read along one direction: which are walls, which are caps, and
//! what the solid's cross section is at a height.

use crate::block::Asked;
use crate::curve::Curve;
use crate::flat::{Bow, Loop, Piece};
use crate::plan::Axis;
use crate::profile::{JOIN, P2};
use crate::recognised::V3;
use quiddity::Part;
use quiddity::kernel::geom::{Surface, dot, norm, scale, sub, unit};
use quiddity::kernel::mesh::FaceMesh;
use std::borrow::Cow;
use std::cell::OnceCell;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

/// Sine of the largest angle still called parallel.
pub(crate) const SQUARE: f64 = 1e-5;

pub struct Solid {
    pub part: Part,
    pub meshes: Vec<Option<FaceMesh>>,
    /// The faces that each edge joins.
    joins: Vec<Vec<usize>>,
    pub lo: V3,
    pub hi: V3,
    /// What each free-form face follows, if it's one curve carried along an axis.
    curves: Vec<[Option<Arc<Curve>>; 3]>,
    outward: Vec<OnceCell<Option<(V3, V3)>>>,
    rims: Vec<[OnceCell<Option<Rim>>; 3]>,
    /// What checkers have asked it.
    pub(crate) asked: Asked,
    /// The tori that cross their own axis, which `part` has splines for.
    pointed: BTreeMap<usize, Surface>,
}

/// The two coordinates across an axis, as Partdown's planes have them.
pub fn across(axis: Axis) -> [usize; 2] {
    match axis {
        Axis::X => [1, 2],
        Axis::Y => [0, 2],
        Axis::Z => [0, 1],
    }
}

pub fn flatten(axis: Axis, p: V3) -> P2 {
    across(axis).map(|i| p[i])
}

pub fn lift(axis: Axis, p: P2, height: f64) -> V3 {
    let mut out = [0.; 3];
    let [u, v] = across(axis);
    (out[u], out[v], out[axis.index()]) = (p[0], p[1], height);
    out
}

/// How a face stands to an axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Stance {
    /// Square to the axis, at a height, facing up it or down.
    Cap {
        height: f64,
        up: bool,
    },
    /// Along the axis.
    Wall,
    Other,
}

/// What the part is taken to have been before anything was cut from its sides.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Stock {
    /// Its own outlines, with notches filled as far as their edges say.
    Profile,
    /// Round bar, so each cylinder goes the whole way round.
    Bar,
    /// One thickness throughout, so each notched wall is as high as the plate.
    Plate { lo: f64, hi: f64 },
    /// Its own outlines, with walls that corners were cut from carried on as far as those cuts go.
    Squared,
    /// A plate that round-cornered channels were cut across, on the end that faces up or
    /// down, so each wall that they notch runs on to that end.
    Channelled { up: bool, end: f64 },
}

/// A chamfer or round where a wall meets a cap.
#[derive(Clone, Copy, Debug)]
pub struct Rim {
    pub height: f64,
    /// The cap faces up the axis.
    pub up: bool,
    /// Cut from the material, rather than added in a corner.
    pub convex: bool,
    pub round: bool,
    /// Sizes along the wall and across the cap.
    pub along: f64,
    pub across: f64,
    pub wall: usize,
}

impl Solid {
    pub fn new(part: Part) -> Self {
        let (part, pointed) = crate::pointed::unfolded(part);
        let bounds = part.bounds();
        let size = norm(sub(bounds.max, bounds.min));
        let meshes = part
            .mesh(size * 1e-3, 0.3)
            .into_iter()
            .map(Result::ok)
            .collect();
        let curves = part.faces.iter().enumerate().map(|(f, face)| {
            let Surface::Freeform { surface, .. } = &face.surface else {
                return [None, None, None];
            };
            [Axis::X, Axis::Y, Axis::Z].map(|a| {
                let id = u32::try_from(f + 1).unwrap_or(u32::MAX);
                Curve::of(
                    surface,
                    id,
                    direction(a),
                    across(a),
                    crate::curve::sag(size),
                )
                .map(Arc::new)
            })
        });
        let curves = curves.collect();
        let mut joins = vec![Vec::new(); part.edges.len()];
        for (f, face) in part.faces.iter().enumerate() {
            for (e, _) in face.loops.iter().flat_map(|l| &l.edges) {
                joins[*e].push(f);
            }
        }
        Solid {
            outward: vec![OnceCell::new(); part.faces.len()],
            rims: vec![Default::default(); part.faces.len()],
            asked: Asked::default(),
            curves,
            pointed,
            meshes,
            joins,
            lo: bounds.min,
            hi: bounds.max,
            part,
        }
    }

    /// What a face is, where `part` may have a spline for it that can be checked against.
    pub fn shape(&self, face: usize) -> &Surface {
        let kept = self.pointed.get(&face);
        kept.unwrap_or(&self.part.faces[face].surface)
    }

    /// The part as it was read, if `part` has splines that it hadn't.
    pub fn as_read(&self) -> Option<Part> {
        crate::pointed::folded(&self.part, &self.pointed)
    }

    pub fn into_part(self) -> Part {
        self.as_read().unwrap_or(self.part)
    }

    /// A point on the face, and the way out of the solid there.
    pub fn outward(&self, face: usize) -> Option<(V3, V3)> {
        *self.outward[face].get_or_init(|| self.find_outward(face))
    }

    fn find_outward(&self, face: usize) -> Option<(V3, V3)> {
        let m = self.meshes[face].as_ref()?;
        let big = (0..m.triangles.len())
            .max_by(|a, b| m.triangle_area(*a).total_cmp(&m.triangle_area(*b)))?;
        let [a, b, c] = m.triangles[big].map(|i| m.points[i]);
        let n = quiddity::kernel::geom::cross(sub(b, a), sub(c, a));
        Some((std::array::from_fn(|i| (a[i] + b[i] + c[i]) / 3.), unit(n)?))
    }

    pub fn neighbours(&self, face: usize) -> BTreeSet<usize> {
        self.part.faces[face]
            .loops
            .iter()
            .flat_map(|l| &l.edges)
            .flat_map(|(e, _)| &self.joins[*e])
            .copied()
            .filter(|f| *f != face)
            .collect()
    }

    /// The faces on the other side of some of a face's own edges.
    pub(crate) fn across_edges(&self, face: usize, edges: &[(usize, bool)]) -> BTreeSet<usize> {
        let faces = edges.iter().flat_map(|(e, _)| &self.joins[*e]);
        faces.copied().filter(|f| *f != face).collect()
    }

    /// The edges that two faces share, in the first one's order. Quiddity's own answer takes a time
    /// that grows with the square of a face's edges, and some faces have thousands.
    pub fn shared_edges(&self, a: usize, b: usize) -> Vec<usize> {
        let mut out = Vec::new();
        for (e, _) in self.part.faces[a].loops.iter().flat_map(|l| &l.edges) {
            let seam = a == b || self.joins[*e].contains(&b);
            if seam && !out.contains(e) {
                out.push(*e);
            }
        }
        out
    }

    pub(crate) fn edge_faces(&self, edge: usize) -> &[usize] {
        &self.joins[edge]
    }

    /// The face's lowest and highest place along the axis.
    pub fn span(&self, face: usize, axis: Axis) -> (f64, f64) {
        let b = self.part.face_bounds(face);
        (b.min[axis.index()], b.max[axis.index()])
    }

    pub fn stance(&self, face: usize, axis: Axis) -> Stance {
        let mut d = [0.; 3];
        d[axis.index()] = 1.;
        match &self.part.faces[face].surface {
            Surface::Plane { frame } => {
                let along = dot(frame.z, d).abs();
                if along > 1. - SQUARE * SQUARE {
                    let up = self
                        .outward(face)
                        .is_some_and(|(_, n)| n[axis.index()] > 0.);
                    Stance::Cap {
                        height: frame.origin[axis.index()],
                        up,
                    }
                } else if along < SQUARE {
                    Stance::Wall
                } else {
                    Stance::Other
                }
            }
            Surface::Cylinder { frame, .. } if dot(frame.z, d).abs() > 1. - SQUARE * SQUARE => {
                Stance::Wall
            }
            Surface::Freeform { .. } if self.curves[face][axis.index()].is_some() => Stance::Wall,
            _ => Stance::Other,
        }
    }

    /// The chamfer or round that a face is, if it lies between one wall and one cap.
    pub fn rim(&self, face: usize, axis: Axis) -> Option<Rim> {
        *self.rims[face][axis.index()].get_or_init(|| self.find_rim(face, axis))
    }

    fn find_rim(&self, face: usize, axis: Axis) -> Option<Rim> {
        let i = axis.index();
        let (lo, hi) = self.span(face, axis);
        let beside: Vec<(usize, Stance)> = self
            .neighbours(face)
            .into_iter()
            .map(|f| (f, self.stance(f, axis)))
            .collect();
        let (height, up) = beside.iter().find_map(|(_, s)| match s {
            Stance::Cap { height, up }
                if (height - lo).abs() < JOIN || (height - hi).abs() < JOIN =>
            {
                Some((*height, *up))
            }
            _ => None,
        })?;
        let at_top = (height - hi).abs() < JOIN;
        let other = if at_top { lo } else { hi };
        let along = hi - lo;
        let mut d = [0.; 3];
        d[i] = 1.;
        let (round, across) = match self.shape(face) {
            Surface::Plane { frame } => {
                let tilt = dot(frame.z, d).abs();
                (false, along * tilt / (1. - tilt * tilt).sqrt())
            }
            Surface::Cone {
                frame, semi_angle, ..
            } if dot(frame.z, d).abs() > 1. - SQUARE => (false, along * semi_angle.abs().tan()),
            Surface::Cylinder { frame, radius } if dot(frame.z, d).abs() < SQUARE => {
                (true, *radius)
            }
            Surface::Torus { frame, minor, .. } if dot(frame.z, d).abs() > 1. - SQUARE => {
                (true, *minor)
            }
            Surface::Freeform { .. } => self.free_rim(face, axis, height, other)?,
            _ => return None,
        };
        if along < JOIN || (round && (across - along).abs() > JOIN) {
            return None;
        }
        // The wall must meet the rim's other end along its whole length, not at a corner.
        let wall = beside
            .iter()
            .filter(|(_, s)| *s == Stance::Wall)
            .map(|(f, _)| *f)
            .find(|f| {
                self.shared_edges(face, *f).iter().any(|e| {
                    let edge = &self.part.edges[*e];
                    edge.samples.iter().all(|p| (p[i] - other).abs() < JOIN)
                })
            })?;
        Some(Rim {
            height,
            up,
            convex: up == at_top,
            round,
            along,
            across,
            wall,
        })
    }

    /// Whether a free-form face between a wall and a cap is a round, and how far it reaches
    /// over the cap: a round or a chamfer whose edge isn't straight has such a face.
    fn free_rim(&self, face: usize, axis: Axis, height: f64, other: f64) -> Option<(bool, f64)> {
        let i = axis.index();
        let mut wall: Vec<Piece> = Vec::new();
        let none = BTreeSet::new();
        for w in self.neighbours(face) {
            if self.stance(w, axis) != Stance::Wall {
                continue;
            }
            let level = self.shared_edges(face, w).iter().any(|e| {
                let samples = &self.part.edges[*e].samples;
                samples.iter().all(|p| (p[i] - other).abs() < JOIN)
            });
            if let (true, Some(c)) = (level, &self.curves[w][i]) {
                // All of it, whatever is cut in the wall.
                let lines = c.points.windows(2).map(|w| Piece::line(w[0], w[1]));
                wall.extend(lines);
            } else if level {
                let w = self.unroll(w, axis, &none, Stock::Profile)?;
                // Just inside the wall, however low it is.
                let near = (1e-3_f64).min((w.hi - w.lo) / 4.);
                wall.extend(w.cross(other.clamp(w.lo + near, w.hi - near))?);
            }
        }
        if wall.is_empty() {
            return None;
        }
        let reach = |p: V3| {
            let q = flatten(axis, p);
            wall.iter()
                .map(|w| w.distance(q).0)
                .fold(f64::INFINITY, f64::min)
        };
        let mesh = self.meshes[face].as_ref()?;
        let on_cap = |p: &&V3| (p[i] - height).abs() < JOIN;
        let across = mesh.points.iter().filter(on_cap).map(|p| reach(*p));
        let (least, most) = across.fold((f64::INFINITY, 0.), |(a, b): (f64, f64), v| {
            (a.min(v), b.max(v))
        });
        // The same all along, to what the lines that stand for the wall allow.
        if !least.is_finite() || most - least > 5e-3 || least < JOIN {
            return None;
        }
        let across = (least + most) / 2.;
        let along = (height - other).abs();
        let off = |round: bool| {
            mesh.points
                .iter()
                .map(|p| {
                    let up = (p[i] - other).abs() / along;
                    let want = if round {
                        1. - (1. - up * up).max(0.).sqrt()
                    } else {
                        up
                    };
                    (reach(*p) / across - want).abs()
                })
                .fold(0., f64::max)
        };
        // Near its top a round is so flat that a tiny change in height is a large one across.
        if off(false) < 5e-3 {
            // The lines lie inside the curve, so what is measured from them varies. Where that
            // takes in the height, the chamfer goes as far across as along.
            let even = least - JOIN < along && along < most + JOIN;
            let across = if even { along } else { across };
            Some((false, crate::plan::tidy(across)))
        } else if (across - along).abs() < 5e-3 && off(true) < 5e-2 {
            Some((true, along))
        } else {
            None
        }
    }

    /// Whether any of its walls is free-form.
    pub fn curved(&self) -> bool {
        self.curves.iter().any(|c| c.iter().any(Option::is_some))
    }

    /// Refuses a torus that crosses its own axis and has no spline to be checked against, since
    /// the check takes material beside one for air.
    pub fn checkable(&self) -> Result<(), String> {
        if self
            .part
            .faces
            .iter()
            .any(|f| crate::pointed::crosses(&f.surface))
        {
            return Err(
                "it has a torus that crosses its own axis, which a plan can't be checked against"
                    .into(),
            );
        }
        Ok(())
    }

    /// A small ball, blend patch, or chamfer miter facet where two rims meet.
    pub fn is_rim_corner(&self, face: usize, axis: Axis, rims: &BTreeMap<usize, Rim>) -> bool {
        let adj_rims: Vec<&Rim> = self
            .neighbours(face)
            .into_iter()
            .filter_map(|f| rims.get(&f))
            .collect();
        if adj_rims.len() < 2 {
            return false;
        }
        match self.part.faces[face].surface {
            Surface::Sphere { .. } | Surface::Torus { .. } | Surface::Freeform { .. } => true,
            Surface::Plane { .. } => {
                if self.stance(face, axis) != Stance::Other || !adj_rims.iter().all(|r| !r.round) {
                    return false;
                }
                let r0 = adj_rims[0];
                let same_band = adj_rims[1..].iter().all(|r| {
                    r.up == r0.up
                        && r.convex == r0.convex
                        && (r.height - r0.height).abs() < JOIN
                        && (r.along - r0.along).abs() < JOIN
                });
                if !same_band {
                    return false;
                }
                if self
                    .outward(face)
                    .is_some_and(|(_, n)| (n[axis.index()] > 0.) != r0.up)
                {
                    return false;
                }
                let (flo, fhi) = self.span(face, axis);
                let (blo, bhi) = if r0.up == r0.convex {
                    (r0.height - r0.along, r0.height)
                } else {
                    (r0.height, r0.height + r0.along)
                };
                flo >= blo - JOIN && fhi <= bhi + JOIN
            }
            _ => false,
        }
    }

    /// How far along the axis the faces that are left out reach, with those that touch them.
    fn reach(
        &self,
        from: impl Iterator<Item = usize>,
        axis: Axis,
        skip: &BTreeSet<usize>,
    ) -> (f64, f64) {
        let mut todo: Vec<usize> = from.filter(|f| skip.contains(f)).collect();
        let mut seen: BTreeSet<usize> = todo.iter().copied().collect();
        let mut out = (f64::INFINITY, f64::NEG_INFINITY);
        while let Some(f) = todo.pop() {
            let (lo, hi) = self.span(f, axis);
            out = (out.0.min(lo), out.1.max(hi));
            for n in self.neighbours(f) {
                if skip.contains(&n) && seen.insert(n) {
                    todo.push(n);
                }
            }
        }
        out
    }

    /// A wall unrolled flat. Openings that `skip` faces make inside it are left out, and
    /// notches that they make in its rim are filled, since those are drawn as features.
    pub fn unroll(
        &self,
        face: usize,
        axis: Axis,
        skip: &BTreeSet<usize>,
        stock: Stock,
    ) -> Option<Wall> {
        let i = axis.index();
        let (point, out) = self.outward(face)?;
        let mut curve = None;
        let (origin, radius) = match &self.part.faces[face].surface {
            Surface::Plane { frame } => (flatten(axis, frame.origin), None),
            Surface::Cylinder { frame, radius } => (flatten(axis, frame.origin), Some(*radius)),
            Surface::Freeform { .. } => {
                let c = self.curves[face][i].clone()?;
                let start = c.points[0];
                if c.line().is_none() {
                    curve = Some(c);
                }
                (start, None)
            }
            _ => return None,
        };
        let n = flatten(axis, out);
        let size = n[0].hypot(n[1]);
        let n = n.map(|v| v / size);
        let dir = [-n[1], n[0]];
        let p = flatten(axis, point);
        // Outward from the axis means the material is inside the cylinder.
        let mut ccw = (p[0] - origin[0]) * n[0] + (p[1] - origin[1]) * n[1] > 0.;
        if let Some(c) = &curve {
            // Going along the curve, the way out should be on the right.
            let s = c.place(p);
            let (a, b) = (c.at(s - 0.01), c.at(s + 0.01));
            ccw = (b[1] - a[1]) * n[0] - (b[0] - a[0]) * n[1] > 0.;
        }
        let turns = radius.is_some() || curve.as_ref().is_some_and(|c| c.closed);

        if stock == Stock::Bar && radius.is_some() {
            let (lo, hi) = self.span(face, axis);
            let round = |h: f64| vec![[0., h], [TAU, h]];
            return Some(Wall {
                origin,
                radius,
                curve,
                dir,
                ccw,
                loops: vec![round(lo), round(hi)],
                lo,
                hi,
            });
        }
        let mut loops = Vec::new();
        let mut notched = false;
        for l in &self.part.faces[face].loops {
            let skipped = |e: usize| self.joins[e].iter().any(|f| *f != face && skip.contains(f));
            if !l.edges.is_empty() && l.edges.iter().all(|(e, _)| skipped(*e)) {
                if self.part.faces[face].loops.len() == 1 {
                    return None;
                }
                continue;
            }
            let mut sides: Vec<(Vec<P2>, bool)> = Vec::new();
            let mut last: Option<f64> = None;
            for (e, forward) in &l.edges {
                let edge = &self.part.edges[*e];
                let mut points = edge.samples.clone();
                if points.is_empty() {
                    points = vec![edge.start, edge.end];
                }
                if !forward {
                    points.reverse();
                }
                let side = points
                    .into_iter()
                    .map(|q| {
                        let f = flatten(axis, q);
                        let s = match (&curve, radius) {
                            (Some(c), _) => {
                                let raw = c.place(f) * c.scale();
                                if c.closed {
                                    last.map_or(raw, |l| raw + ((l - raw) / TAU).round() * TAU)
                                } else {
                                    raw
                                }
                            }
                            (None, None) => {
                                (f[0] - origin[0]) * dir[0] + (f[1] - origin[1]) * dir[1]
                            }
                            (None, Some(_)) => {
                                let raw = (f[1] - origin[1]).atan2(f[0] - origin[0]);
                                last.map_or(raw, |l| raw + ((l - raw) / TAU).round() * TAU)
                            }
                        };
                        last = Some(s);
                        [s, q[i]]
                    })
                    .collect();
                sides.push((side, skipped(*e)));
            }
            notched |= sides.iter().any(|s| s.1);
            let ends = if let Stock::Squared = stock {
                let gone = l.edges.iter().flat_map(|(e, _)| &self.joins[*e]);
                Some(self.reach(gone.copied().filter(|f| *f != face), axis, skip))
            } else {
                None
            };
            let healed = healed(sides, turns, ends);
            if healed.is_empty() {
                return None; // nothing is left of this outline, so the wall can't be told
            }
            loops.push(healed);
        }
        if let Stock::Plate { lo, hi } = stock
            && notched
        {
            let across = || loops.iter().flatten().map(|p| p[0]);
            let a = across().fold(f64::INFINITY, f64::min);
            let b = across().fold(f64::NEG_INFINITY, f64::max);
            loops = vec![vec![[a, lo], [b, lo], [b, hi], [a, hi]]];
        }
        if let Stock::Channelled { up, end } = stock
            && notched
        {
            let all = || loops.iter().flatten();
            let far = |p: &P2| if up { -p[1] } else { p[1] };
            let kept = all().map(far).fold(f64::NEG_INFINITY, f64::max);
            // It's as wide as it is at the end that no channel reached, since beside a
            // channel it may also be a side of what is left.
            let across = || all().filter(|p| (far(p) - kept).abs() < JOIN).map(|p| p[0]);
            let a = across().fold(f64::INFINITY, f64::min);
            let b = across().fold(f64::NEG_INFINITY, f64::max);
            let kept = if up { -kept } else { kept };
            let (lo, hi) = (end.min(kept), end.max(kept));
            loops = vec![vec![[a, lo], [b, lo], [b, hi], [a, hi]]];
        }
        if loops.is_empty() {
            return None;
        }
        let heights = || loops.iter().flatten().map(|p| p[1]);
        let lo = heights().fold(f64::INFINITY, f64::min);
        let hi = heights().fold(f64::NEG_INFINITY, f64::max);
        Some(Wall {
            origin,
            radius,
            curve,
            dir,
            ccw,
            loops,
            lo,
            hi,
        })
    }
}

use std::f64::consts::TAU;

/// One closed path from a face's sides, with each run of skipped ones replaced by carrying
/// on the sides before and after it until they meet. If both run along the axis, they are
/// carried on to that end, where it's given.
fn healed(mut sides: Vec<(Vec<P2>, bool)>, turns: bool, ends: Option<(f64, f64)>) -> Vec<P2> {
    let Some(kept) = sides.iter().position(|s| !s.1) else {
        return sides.into_iter().flat_map(|s| s.0).collect();
    };
    if sides.iter().all(|s| !s.1) {
        return sides.into_iter().flat_map(|s| s.0).collect();
    }
    // Turning round a cylinder, the path's end is a whole turn on from its start.
    let turn = {
        let (a, b) = (
            sides[0].0[0][0],
            sides[sides.len() - 1].0.last().map_or(0., |p| p[0]),
        );
        if turns {
            ((b - a) / TAU).round() * TAU
        } else {
            0.
        }
    };
    for s in sides.iter_mut().take(kept) {
        for p in &mut s.0 {
            p[0] += turn;
        }
    }
    sides.rotate_left(kept);
    let mut out: Vec<P2> = Vec::new();
    for i in 0..sides.len() {
        if !sides[i].1 {
            out.extend(&sides[i].0);
            continue;
        }
        if i > 0 && sides[i - 1].1 {
            continue;
        }
        let before = &sides[i - 1].0;
        let next = (i + 1..sides.len()).find(|j| !sides[*j].1);
        let mut after = sides[next.unwrap_or(0)].0.clone();
        if next.is_none() {
            for p in &mut after {
                p[0] += turn;
            }
        }
        let (p, q) = (before[before.len() - 1], after[0]);
        let d = [
            p[0] - before[before.len() - 2][0],
            p[1] - before[before.len() - 2][1],
        ];
        let e = [q[0] - after[1][0], q[1] - after[1][1]];
        let cross = d[0] * e[1] - d[1] * e[0];
        let size = (d[0].hypot(d[1])) * (e[0].hypot(e[1]));
        if cross.abs() > 1e-6 * size {
            let w = [q[0] - p[0], q[1] - p[1]];
            let t = (w[0] * e[1] - w[1] * e[0]) / cross;
            out.push([p[0] + d[0] * t, p[1] + d[1] * t]);
        } else if let Some((lo, hi)) = ends
            && d[0].abs() < SQUARE * d[1].abs()
            && d[1] * e[1] > 0.
        {
            let end = if d[1] > 0. { hi } else { lo };
            out.extend([[p[0], end], [q[0], end]]);
        }
    }
    out
}

/// A face along an axis, with its outline as (place across, height).
pub struct Wall {
    origin: P2,
    radius: Option<f64>,
    curve: Option<Arc<Curve>>,
    dir: P2,
    ccw: bool,
    loops: Vec<Vec<P2>>,
    pub lo: f64,
    pub hi: f64,
}

impl Wall {
    /// Whether going along it leads back to where it starts.
    fn turns(&self) -> bool {
        self.radius.is_some() || self.curve.as_ref().is_some_and(|c| c.closed)
    }

    /// The part between two places, with the material on the left.
    fn stretch(&self, a: f64, b: f64) -> Vec<Piece> {
        let Some(c) = &self.curve else {
            let piece = Piece {
                curve: 0,
                start: self.place(a),
                end: self.place(b),
                bow: self.radius.map(|_| Bow {
                    centre: self.origin,
                    ccw: true,
                }),
            };
            let back = self.radius.is_some() && !self.ccw;
            return vec![if back { piece.reversed() } else { piece }];
        };
        // The curve's own points between the ends.
        let scale = c.scale();
        let mut at = vec![self.place(a)];
        let mut s = (a / scale + 1e-6).floor() + 1.;
        while s < b / scale - 1e-6 {
            at.push(self.place(s * scale));
            s += 1.;
        }
        at.push(self.place(b));
        at.dedup_by(|p, q| crate::flat::near(*p, *q));
        let lines = at.windows(2).map(|w| Piece {
            curve: c.id,
            ..Piece::line(w[0], w[1])
        });
        if self.ccw {
            lines.collect()
        } else {
            lines.rev().map(Piece::reversed).collect()
        }
    }

    fn place(&self, s: f64) -> P2 {
        if let Some(c) = &self.curve {
            return c.at(s / c.scale());
        }
        match self.radius {
            None => [
                self.origin[0] + s * self.dir[0],
                self.origin[1] + s * self.dir[1],
            ],
            Some(r) => [self.origin[0] + r * s.cos(), self.origin[1] + r * s.sin()],
        }
    }

    /// Whether a wall that goes all the way round is there at a place, by how many times its
    /// outline passes above it.
    fn covers(&self, s: f64, height: f64) -> bool {
        let mut above = 0;
        for l in &self.loops {
            let round = (l[0][0] - l[l.len() - 1][0]).abs() > 1.;
            let n = if round { l.len() - 1 } else { l.len() };
            for k in 0..n {
                let (p, q) = (l[k], l[(k + 1) % l.len()]);
                let (a, b) = (p[0].min(q[0]), p[0].max(q[0]));
                let turn = ((a - s) / TAU).ceil() * TAU;
                let mut at = s + turn;
                while at < b {
                    let t = p[1] + (at - p[0]) / (q[0] - p[0]) * (q[1] - p[1]);
                    above += usize::from(t > height);
                    at += TAU;
                }
            }
        }
        above % 2 == 1
    }

    /// The heights at which its outline runs level.
    fn levels(&self) -> Vec<f64> {
        let mut out = Vec::new();
        for l in &self.loops {
            for (k, p) in l.iter().enumerate() {
                let q = l[(k + 1) % l.len()];
                if (p[1] - q[1]).abs() < JOIN && (p[0] - q[0]).abs() > JOIN {
                    out.push(p[1]);
                }
            }
        }
        out
    }

    /// The wall's entire 2D footprint across all heights, with material on the left.
    /// Used when a single floorless side cut pierces a curved surface so no single height
    /// intersects all of its walls simultaneously.
    pub(crate) fn full_stretch(&self) -> Option<Vec<Piece>> {
        let width = |l: &[P2]| {
            let s = |f: fn(f64, f64) -> f64, z| l.iter().map(|p| p[0]).fold(z, f);
            (s(f64::min, f64::INFINITY), s(f64::max, f64::NEG_INFINITY))
        };
        let full_turn = || {
            if self.curve.is_some() {
                return Some(self.stretch(0., TAU));
            }
            let start = self.place(0.);
            let bow = Some(Bow {
                centre: self.origin,
                ccw: self.ccw,
            });
            Some(vec![Piece {
                curve: 0,
                start,
                end: start,
                bow,
            }])
        };
        let winds = self
            .loops
            .iter()
            .any(|l| self.turns() && l.len() >= 2 && (l[0][0] - l[l.len() - 1][0]).abs() > 1.);
        if winds {
            return full_turn();
        }
        let (a, b) = self
            .loops
            .iter()
            .map(|l| width(l))
            .max_by(|x, y| (x.1 - x.0).total_cmp(&(y.1 - y.0)))?;
        if !a.is_finite() || !b.is_finite() {
            return None;
        }
        let span = b - a;
        if let Some(r) = self.radius {
            // Cylindrical `s` is in radians: check arc length against mm `JOIN` so tiny slivers
            // never collapse into `near(start, end)` full 360° circles, while seamed 360°
            // cylinders (`span ≈ TAU`) emit cleanly as full circles.
            if r * span <= JOIN {
                return None;
            }
            let full_tol = (JOIN / r.max(JOIN)).max(1e-6);
            if TAU - span <= full_tol && span <= TAU + 1e-3 {
                return full_turn();
            }
            if span > TAU + 1e-3 {
                return None;
            }
        } else if self.turns() {
            if span <= JOIN {
                return None;
            }
            if (span - TAU).abs() < 1e-5 {
                return full_turn();
            }
            if span >= TAU - 1e-5 {
                return None;
            }
        } else if span <= JOIN {
            return None;
        }
        Some(self.stretch(a, b))
    }

    /// Where the wall crosses a height, with the material on the left.
    pub fn cross(&self, height: f64) -> Option<Vec<Piece>> {
        // The loop that spans the most is the outer one, and says where a turn starts.
        let width = |l: &[P2]| {
            let s = |f: fn(f64, f64) -> f64, z| l.iter().map(|p| p[0]).fold(z, f);
            (s(f64::min, f64::INFINITY), s(f64::max, f64::NEG_INFINITY))
        };
        let widest = self
            .loops
            .iter()
            .map(|l| width(l))
            .max_by(|a, b| (a.1 - a.0).total_cmp(&(b.1 - b.0)))?;
        let mut crossings = Vec::new();
        let mut winds = false;
        for l in &self.loops {
            let (a, b) = (l[0], l[l.len() - 1]);
            // A rim that goes all the way round has no start, and so no crossing at one.
            let round = self.turns() && (a[0] - b[0]).abs() > 1.;
            winds |= round;
            let (mine, _) = width(l);
            let shift = if self.turns() && !round {
                ((widest.0 - mine) / TAU - 1e-9).ceil() * TAU
            } else {
                0.
            };
            let n = if round { l.len() - 1 } else { l.len() };
            for k in 0..n {
                let (p, q) = (l[k], l[(k + 1) % l.len()]);
                if (p[1] <= height) != (q[1] <= height) {
                    crossings.push(p[0] + (height - p[1]) / (q[1] - p[1]) * (q[0] - p[0]) + shift);
                }
            }
        }
        if winds && crossings.is_empty() {
            if self.curve.is_some() {
                return Some(self.stretch(0., TAU));
            }
            let start = self.place(0.);
            let bow = Some(Bow {
                centre: self.origin,
                ccw: self.ccw,
            });
            return Some(vec![Piece {
                curve: 0,
                start,
                end: start,
                bow,
            }]);
        }
        crossings.sort_by(f64::total_cmp);
        if crossings.len() % 2 != 0 {
            return None;
        }
        if winds {
            for c in &mut crossings {
                *c = c.rem_euclid(TAU);
            }
            crossings.sort_by(f64::total_cmp);
            // The wall is on every other stretch between the crossings.
            if !self.covers((crossings[0] + crossings[1]) / 2., height) {
                let first = crossings.remove(0);
                crossings.push(first + TAU);
            }
        }
        Some(
            crossings
                .chunks(2)
                .filter(|c| c[1] - c[0] > 1e-9)
                .flat_map(|c| self.stretch(c[0], c[1]))
                .collect(),
        )
    }
}

/// Stretches of the axis over which the cross section stays the same.
pub struct Slab {
    pub lo: f64,
    pub hi: f64,
    pub loops: Vec<Loop>,
}

/// What closes an outline that has gaps.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Close {
    /// Nothing may.
    Never,
    /// A cut may have no wall on its outer side, so it's closed outside this box.
    Outside(V3, V3),
    /// A bump has none where it stands on the body, so it's closed this far in there.
    Inside(f64),
}

/// Slice what a set of walls and caps bounds.
pub fn slabs(
    solid: &Solid,
    axis: Axis,
    faces: &BTreeSet<usize>,
    rims: &BTreeMap<usize, Rim>,
    skip: &BTreeSet<usize>,
    stock: Stock,
    close: Close,
) -> Result<Vec<Slab>, String> {
    let open = matches!(close, Close::Outside(..));
    let mut walls: BTreeMap<usize, Wall> = BTreeMap::new();
    let mut heights = Vec::new();
    for f in faces {
        match solid.stance(*f, axis) {
            Stance::Cap { height, .. } => heights.push(height),
            Stance::Wall => {
                // A wall beside a sloping edge, such as a rib's, goes on as if it weren't there.
                let mut skip = Cow::Borrowed(skip);
                if matches!(stock, Stock::Squared) {
                    let i = axis.index();
                    skip.to_mut().extend(rims.keys().filter(|r| {
                        let shared = solid.shared_edges(*f, **r);
                        !shared.is_empty()
                            && shared.iter().all(|e| {
                                let e = &solid.part.edges[*e];
                                (e.start[i] - e.end[i]).abs() > JOIN
                            })
                    }));
                }
                if let Some(w) = solid.unroll(*f, axis, &skip, stock) {
                    walls.insert(*f, w);
                }
            }
            Stance::Other => {}
        }
    }
    // A rimmed wall is drawn to the cap, and the rim is cut from it afterwards.
    let mut spans: BTreeMap<usize, (f64, f64)> =
        walls.iter().map(|(f, w)| (*f, (w.lo, w.hi))).collect();
    // Two coaxial segments of the same cylindrical wall interrupted only by skipped faces
    // (such as a revolved bell mouth or raised bead on a pipe) bridge across that band.
    if !open && !skip.is_empty() {
        let i = axis.index();
        let edge_at_height = |e: usize, height: f64| {
            let edge = &solid.part.edges[e];
            (edge.start[i] - height).abs() < JOIN
                && (edge.end[i] - height).abs() < JOIN
                && edge.samples.iter().all(|p| (p[i] - height).abs() < JOIN)
        };
        let skip_neighbours_at = |f: usize, height: f64| -> BTreeSet<usize> {
            solid.part.faces[f]
                .loops
                .iter()
                .flat_map(|l| &l.edges)
                .filter(|(e, _)| edge_at_height(*e, height))
                .flat_map(|(e, _)| solid.joins[*e].iter().copied())
                .filter(|n| *n != f && skip.contains(n))
                .collect()
        };
        let borders_cap_or_rim_at = |f: usize, height: f64| {
            solid.part.faces[f]
                .loops
                .iter()
                .flat_map(|l| &l.edges)
                .filter(|(e, _)| edge_at_height(*e, height))
                .any(|(e, _)| {
                    solid.joins[*e].iter().any(|n| {
                        *n != f
                            && (rims.contains_key(n)
                                || (faces.contains(n)
                                    && matches!(solid.stance(*n, axis), Stance::Cap { .. })))
                    })
                })
        };
        let is_full_circle = |w: &Wall| {
            let mid = (w.lo + w.hi) / 2.;
            w.cross(mid)
                .is_some_and(|ps| ps.len() == 1 && crate::flat::near(ps[0].start, ps[0].end))
        };
        let skip_connected = |start: &BTreeSet<usize>, goal: &BTreeSet<usize>| {
            if start.is_empty() || goal.is_empty() {
                return false;
            }
            let mut seen = start.clone();
            let mut todo: Vec<usize> = start.iter().copied().collect();
            while let Some(cur) = todo.pop() {
                if goal.contains(&cur) {
                    return true;
                }
                for n in solid.neighbours(cur) {
                    if skip.contains(&n) && seen.insert(n) {
                        todo.push(n);
                    }
                }
            }
            false
        };
        let mut cyl_walls: Vec<usize> = walls
            .iter()
            .filter_map(|(&f, w)| (w.radius.is_some() && is_full_circle(w)).then_some(f))
            .collect();
        cyl_walls.sort_by(|a, b| walls[a].lo.total_cmp(&walls[b].lo));
        let mut bridges: Vec<(usize, f64)> = Vec::new();
        for (idx, &a) in cyl_walls.iter().enumerate() {
            let wa = &walls[&a];
            let Some(ra) = wa.radius else { continue };
            if borders_cap_or_rim_at(a, wa.hi) {
                continue;
            }
            let skip_a = skip_neighbours_at(a, wa.hi);
            if skip_a.is_empty() {
                continue;
            }
            let next = cyl_walls[idx + 1..].iter().copied().find(|&b| {
                let wb = &walls[&b];
                wb.lo > wa.hi + JOIN
                    && wb.ccw == wa.ccw
                    && wb.radius.is_some_and(|rb| (rb - ra).abs() < JOIN)
                    && crate::flat::near(wb.origin, wa.origin)
            });
            if let Some(b) = next {
                let wb = &walls[&b];
                if borders_cap_or_rim_at(b, wb.lo) {
                    continue;
                }
                let skip_b = skip_neighbours_at(b, wb.lo);
                let intervening = walls.iter().any(|(&other, wo)| {
                    other != a
                        && other != b
                        && wo.ccw == wa.ccw
                        && wo.radius.is_some()
                        && crate::flat::near(wo.origin, wa.origin)
                        && wo.hi > wa.hi + JOIN
                        && wo.lo < wb.lo - JOIN
                });
                if !intervening && skip_connected(&skip_a, &skip_b) {
                    bridges.push((a, wb.lo));
                }
            }
        }
        for (a, to) in bridges {
            if let Some(s) = spans.get_mut(&a) {
                s.1 = s.1.max(to);
            }
        }
    }
    let i = axis.index();
    let has_cap_at = |w: usize, height: f64| {
        solid.part.faces[w]
            .loops
            .iter()
            .flat_map(|l| &l.edges)
            .filter(|(e, _)| {
                let edge = &solid.part.edges[*e];
                (edge.start[i] - height).abs() < JOIN
                    && (edge.end[i] - height).abs() < JOIN
                    && edge.samples.iter().all(|p| (p[i] - height).abs() < JOIN)
            })
            .any(|(e, _)| {
                solid.joins[*e].iter().any(|n| {
                    *n != w
                        && faces.contains(n)
                        && matches!(solid.stance(*n, axis), Stance::Cap { .. })
                })
            })
    };
    for (f, r) in rims {
        // Any other wall that runs up to the rim ends on it too, such as a flat on a bar —
        // unless that wall already terminates on its own horizontal cap in `faces` (e.g. a
        // boss whose side wall pierces a chamfer obliquely before ending at its own top cap).
        let ends_on = |w: usize| {
            solid.shared_edges(*f, w).iter().any(|e| {
                let edge = &solid.part.edges[*e];
                flatten(axis, edge.start) != flatten(axis, edge.end)
                    && !crate::flat::near(flatten(axis, edge.start), flatten(axis, edge.end))
                    || (edge.start[i] - edge.end[i]).abs() < JOIN
            })
        };
        let beside = solid.neighbours(*f).into_iter().filter(|w| ends_on(*w));
        for w in beside {
            if let (Some(wall), Some(s)) = (walls.get(&w), spans.get_mut(&w)) {
                if r.height < wall.lo - JOIN && !has_cap_at(w, wall.lo) {
                    s.0 = s.0.min(r.height);
                }
                if r.height > wall.hi + JOIN && !has_cap_at(w, wall.hi) {
                    s.1 = s.1.max(r.height);
                }
            }
        }
        if let Some(s) = spans.get_mut(&r.wall) {
            s.0 = s.0.min(r.height);
            s.1 = s.1.max(r.height);
        }
    }
    if open {
        // A cut's walls end where the part does, which may be anywhere on a curved side.
        let ends = spans.values().flat_map(|s| [s.0, s.1]);
        let (lo, hi) = ends.fold((f64::INFINITY, f64::NEG_INFINITY), |a, v| {
            (a.0.min(v), a.1.max(v))
        });
        heights.extend([lo, hi]);
    } else {
        heights.extend(spans.values().flat_map(|s| [s.0, s.1]));
    }
    if matches!(close, Close::Inside(_)) {
        // One face may stand out further along some of its length than along the rest.
        heights.extend(walls.values().flat_map(Wall::levels));
    }
    heights.sort_by(f64::total_cmp);
    heights.dedup_by(|a, b| (*a - *b).abs() < JOIN);

    let mut out: Vec<Slab> = Vec::new();
    for w in heights.windows(2) {
        let (lo, hi) = (w[0], w[1]);
        let mut middle = (lo + hi) / 2.;
        if open {
            // Look where the most walls are.
            let mut stops: Vec<f64> = spans
                .values()
                .flat_map(|s| [s.0, s.1])
                .map(|v| v.clamp(lo, hi))
                .collect();
            stops.extend([lo, hi]);
            stops.sort_by(f64::total_cmp);
            let count = |t: f64| spans.values().filter(|s| s.0 < t && t < s.1).count();
            let mut best = (0, 0.);
            for g in stops.windows(2).filter(|g| g[1] - g[0] > JOIN) {
                let t = (g[0] + g[1]) / 2.;
                if count(t) > best.0 || (count(t) == best.0 && g[1] - g[0] > best.1) {
                    best = (count(t), g[1] - g[0]);
                    middle = t;
                }
            }
        }
        let mut pieces = Vec::new();
        let mut all_walls_active = true;
        for (f, s) in &spans {
            if s.0 > middle || s.1 < middle {
                all_walls_active = false;
                continue;
            }
            let wall = &walls[f];
            // Past its own end (or right on it), a wall goes on as it was in its last stretch.
            let at = if middle > wall.hi - JOIN {
                let last = heights.iter().rev().find(|h| **h < wall.hi - JOIN);
                (wall.hi + last.map_or(wall.lo, |h| h.max(wall.lo))) / 2.
            } else if middle < wall.lo + JOIN {
                let last = heights.iter().find(|h| **h > wall.lo + JOIN);
                (wall.lo + last.map_or(wall.hi, |h| h.min(wall.hi))) / 2.
            } else {
                middle
            };
            let found = wall.cross(at).ok_or("a wall's outline couldn't be read")?;
            // The faces of one interrupted cylinder all give the same circle, and walls
            // split by a `skip` feature can both heal across the gap with the same directed piece
            // (including full 360° cylinders whose seam angles differ).
            let full_circle = |p: &Piece| p.bow.is_some() && crate::flat::near(p.start, p.end);
            let same_dir = |q: &Piece, p: &Piece| {
                q.same(p)
                    && q.bow.map(|b| b.ccw) == p.bow.map(|b| b.ccw)
                    && ((full_circle(q) && full_circle(p))
                        || (crate::flat::near(q.start, p.start) && crate::flat::near(q.end, p.end)))
            };
            for p in found {
                let dup = if stock == Stock::Bar {
                    pieces.iter().any(|q: &Piece| q.same(&p))
                } else if !skip.is_empty() {
                    pieces.iter().any(|q: &Piece| same_dir(q, &p))
                } else {
                    false
                };
                if !dup {
                    pieces.push(p);
                }
            }
        }
        // For a single floorless side cut piercing a curved body (e.g. a window or slot cut
        // radially into a pipe or arch), individual walls can sit at disjoint or sloping axial
        // spans so no single `middle` intersects them all cleanly. When `middle` doesn't yield a
        // closed loop on its own, try projecting every wall's deduplicated full 2D footprint.
        let (closed_across_curve, open_full_arc) = if open
            && heights.len() == 2
            && (!all_walls_active || Loop::chain(pieces.clone()).is_none())
        {
            let mut all_pieces: Vec<Piece> = Vec::new();
            let mut ok = true;
            for wall in walls.values() {
                if let Some(found) = wall.full_stretch() {
                    for p in found {
                        if !all_pieces.iter().any(|q| q.same(&p)) {
                            all_pieces.push(p);
                        }
                    }
                } else {
                    ok = false;
                    break;
                }
            }
            if ok {
                let single_cyl_wall = (walls.len() == 1)
                    .then(|| walls.values().next())
                    .flatten()
                    .filter(|w| w.radius.is_some());
                // A single-wall exterior cylindrical boss (`ccw == true`) in `Close::Outside`
                // must not be turned into a full 360° additive circle (dropping its partial-arc
                // exterior corner cut); a notched 360° cylindrical bore (`ccw == false`) still
                // recovers its closed circle via `closed_across_curve`.
                let closed = if single_cyl_wall.is_some_and(|w| w.ccw) {
                    None
                } else {
                    Loop::chain(all_pieces.clone())
                };
                let full_arc = (closed.is_none()
                    && pieces.len() == 1
                    && single_cyl_wall.is_some_and(|w| w.loops.len() == 1)
                    && all_pieces.len() == 1
                    && !crate::flat::near(all_pieces[0].start, all_pieces[0].end))
                .then_some(all_pieces);
                (closed, full_arc)
            } else {
                (None, None)
            }
        } else {
            (None, None)
        };
        let loops = match close {
            Close::Outside(lo, hi) => {
                let (lo2, hi2) = (flatten(axis, lo), flatten(axis, hi));
                closed_across_curve
                    .or_else(|| open_full_arc.and_then(|ap| Loop::chain_open(ap, lo2, hi2)))
                    .or_else(|| Loop::chain_open(pieces, lo2, hi2))
            }
            Close::Inside(deep) => Loop::chain_in(pieces, deep),
            Close::Never => {
                if skip.is_empty() {
                    Loop::chain(pieces)
                } else {
                    Loop::chain(pieces.clone())
                        .or_else(|| heal_skip_gaps(pieces).and_then(Loop::chain))
                }
            }
        }
        .ok_or_else(|| {
            format!(
                "its section across {} at {middle:.3} doesn't close",
                ["x", "y", "z"][axis.index()]
            )
        })?;
        match out.last_mut() {
            Some(last)
                if last.loops.len() == loops.len()
                    && loops.iter().all(|l| last.loops.iter().any(|m| m.same(l))) =>
            {
                last.hi = hi;
            }
            _ => out.push(Slab { lo, hi, loops }),
        }
    }
    Ok(out)
}

/// Bridge open gaps in a cross-section caused by `skip` features splitting a cylinder or
/// planar wall into separate faces along the same circle or oriented line. Returns `None`
/// if no valid bridge can be added.
fn heal_skip_gaps(mut pieces: Vec<Piece>) -> Option<Vec<Piece>> {
    let n = pieces.len();
    let is_full_circle = |p: &Piece| p.bow.is_some() && crate::flat::near(p.start, p.end);
    let mut open_end = vec![false; n];
    let mut open_start = vec![false; n];
    for (i, p) in pieces.iter().enumerate() {
        if is_full_circle(p) {
            continue;
        }
        open_end[i] = !pieces
            .iter()
            .enumerate()
            .any(|(j, q)| j != i && !is_full_circle(q) && crate::flat::near(p.end, q.start));
        open_start[i] = !pieces
            .iter()
            .enumerate()
            .any(|(j, q)| j != i && !is_full_circle(q) && crate::flat::near(q.end, p.start));
    }

    let mut bridges = Vec::new();
    let mut used_end = vec![false; n];
    let mut used_start = vec![false; n];

    // 1. Collect all valid open-arc bridge candidates on the same (centre, radius, ccw)
    //    circle, sort by ascending angular span so matching is independent of face order,
    //    and reject bridges that jump over an intervening piece on the same circle or
    //    self-bridge a partial arc <= 180 deg (e.g. a 90 deg fillet).
    let mut arc_cands: Vec<(f64, usize, usize, Bow)> = Vec::new();
    for (i, pa) in pieces.iter().enumerate() {
        if !open_end[i] {
            continue;
        }
        let (Some(ba), Some(ra)) = (pa.bow, pa.radius()) else {
            continue;
        };
        let ang = |p: P2| (p[1] - ba.centre[1]).atan2(p[0] - ba.centre[0]);
        let a_end = ang(pa.end);
        for (j, pb) in pieces.iter().enumerate() {
            if !open_start[j] {
                continue;
            }
            let (Some(bb), Some(rb)) = (pb.bow, pb.radius()) else {
                continue;
            };
            if bb.ccw != ba.ccw
                || !crate::flat::near(ba.centre, bb.centre)
                || (ra - rb).abs() >= JOIN
            {
                continue;
            }
            if j == i && pa.sweep().abs() <= std::f64::consts::PI + 1e-6 {
                continue;
            }
            let raw = (ang(pb.start) - a_end).rem_euclid(TAU);
            let turn = if ba.ccw {
                raw
            } else {
                (TAU - raw).rem_euclid(TAU)
            };
            if turn <= 0. || turn >= TAU - 1e-9 {
                continue;
            }
            // Reject if any other piece on the same circle lies strictly inside the gap.
            let blocked = pieces.iter().enumerate().any(|(k, pk)| {
                if k == i || k == j {
                    return false;
                }
                let (Some(bk), Some(rk)) = (pk.bow, pk.radius()) else {
                    return false;
                };
                if !crate::flat::near(ba.centre, bk.centre) || (ra - rk).abs() >= JOIN {
                    return false;
                }
                [pk.start, pk.at(0.5), pk.end].into_iter().any(|pt| {
                    let r = (ang(pt) - a_end).rem_euclid(TAU);
                    let t = if ba.ccw { r } else { (TAU - r).rem_euclid(TAU) };
                    t > 1e-6 && t < turn - 1e-6
                })
            });
            if !blocked {
                arc_cands.push((turn, i, j, ba));
            }
        }
    }
    arc_cands.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (_, i, j, ba) in arc_cands {
        if used_end[i] || used_start[j] {
            continue;
        }
        used_end[i] = true;
        used_start[j] = true;
        bridges.push(Piece {
            start: pieces[i].end,
            end: pieces[j].start,
            bow: Some(ba),
            curve: 0,
        });
    }

    // 2. Collect all valid collinear straight-line bridge candidates, verified symmetrically
    //    against both pieces' directions and rejecting bridges that cross any other piece.
    let mut line_cands: Vec<(f64, usize, usize)> = Vec::new();
    for (i, pa) in pieces.iter().enumerate() {
        if !open_end[i] || used_end[i] || pa.bow.is_some() || pa.curve != 0 {
            continue;
        }
        let da = [pa.end[0] - pa.start[0], pa.end[1] - pa.start[1]];
        let la = da[0].hypot(da[1]);
        if la <= JOIN {
            continue;
        }
        let ua = [da[0] / la, da[1] / la];
        for (j, pb) in pieces.iter().enumerate() {
            if j == i || !open_start[j] || used_start[j] || pb.bow.is_some() || pb.curve != 0 {
                continue;
            }
            let db = [pb.end[0] - pb.start[0], pb.end[1] - pb.start[1]];
            let lb = db[0].hypot(db[1]);
            if lb <= JOIN {
                continue;
            }
            let ub = [db[0] / lb, db[1] / lb];
            if ua[0] * ub[0] + ua[1] * ub[1] <= 1. - 1e-6 {
                continue;
            }
            let gap = [pb.start[0] - pa.end[0], pb.start[1] - pa.end[1]];
            let along_a = gap[0] * ua[0] + gap[1] * ua[1];
            let perp_a = (gap[0] * ua[1] - gap[1] * ua[0]).abs();
            let perp_b = (gap[0] * ub[1] - gap[1] * ub[0]).abs();
            if along_a <= JOIN || perp_a >= JOIN || perp_b >= JOIN {
                continue;
            }
            let bridge = Piece::line(pa.end, pb.start);
            let blocked = pieces.iter().enumerate().any(|(k, pk)| {
                if k == i || k == j {
                    return false;
                }
                bridge_hits_piece(&bridge, pk)
            });
            if !blocked {
                line_cands.push((along_a, i, j));
            }
        }
    }
    line_cands.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (_, i, j) in line_cands {
        if used_end[i] || used_start[j] {
            continue;
        }
        used_end[i] = true;
        used_start[j] = true;
        bridges.push(Piece::line(pieces[i].end, pieces[j].start));
    }

    if bridges.is_empty() {
        return None;
    }
    pieces.extend(bridges);
    Some(pieces)
}

/// Whether straight bridge segment `b` touches or crosses another piece `p` in its interior.
fn bridge_hits_piece(b: &Piece, p: &Piece) -> bool {
    for pt in [p.start, p.at(0.5), p.end] {
        if crate::flat::near(pt, b.start) || crate::flat::near(pt, b.end) {
            continue;
        }
        let (d, at_end) = b.distance(pt);
        if !at_end && d < JOIN {
            return true;
        }
    }
    if p.bow.is_some() {
        for k in 1..8 {
            let pt = b.at(f64::from(k) / 8.);
            if !crate::flat::near(pt, b.start)
                && !crate::flat::near(pt, b.end)
                && p.distance(pt).0 < JOIN
            {
                return true;
            }
        }
        return false;
    }
    let (a1, a2, b1, b2) = (b.start, b.end, p.start, p.end);
    let r = [a2[0] - a1[0], a2[1] - a1[1]];
    let s = [b2[0] - b1[0], b2[1] - b1[1]];
    let denom = r[0] * s[1] - r[1] * s[0];
    if denom.abs() < 1e-12 {
        return false;
    }
    let qp = [b1[0] - a1[0], b1[1] - a1[1]];
    let t = (qp[0] * s[1] - qp[1] * s[0]) / denom;
    let u = (qp[0] * r[1] - qp[1] * r[0]) / denom;
    t > 1e-6 && t < 1. - 1e-6 && (-1e-6..=1. + 1e-6).contains(&u)
}

/// One solid of a part as a STEP file of its own, in the same place.
pub fn extract(part: &Part, solid: usize) -> Result<Vec<u8>, String> {
    use quiddity::kernel::brep;
    let mut edges: BTreeMap<usize, usize> = BTreeMap::new();
    let mut faces = Vec::new();
    for f in &part.solids[solid].faces {
        let mut face = part.faces[*f].clone();
        for (e, _) in face.loops.iter_mut().flat_map(|l| &mut l.edges) {
            let next = edges.len();
            *e = *edges.entry(*e).or_insert(next);
        }
        for (e, _) in &mut face.pcurves {
            if let Some(n) = edges.get(e) {
                *e = *n;
            }
        }
        face.solid = Some(0);
        faces.push(face);
    }
    let mut order: Vec<(usize, usize)> = edges.into_iter().map(|(old, new)| (new, old)).collect();
    order.sort_unstable();
    let edges: Vec<brep::Edge> = order
        .into_iter()
        .map(|(_, old)| part.edges[old].clone())
        .collect();
    let all = (0..faces.len()).collect();
    let alone = Part::new(faces, edges, vec![brep::Solid::new(all)]);
    let options = quiddity::kernel::brep_write::WriteOptions::new("solid");
    quiddity::kernel::brep_write::write_step(&alone, &options)
        .map(|w| w.0)
        .map_err(|e| format!("it couldn't be split from the file: {e}"))
}

pub fn direction(axis: Axis) -> V3 {
    let mut d = [0.; 3];
    d[axis.index()] = 1.;
    d
}

pub fn along(p: V3, d: V3, t: f64) -> V3 {
    let s = scale(d, t);
    [p[0] + s[0], p[1] + s[1], p[2] + s[2]]
}

#[cfg(test)]
mod tests {
    use super::*;
    use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop};
    use quiddity::kernel::geom::{Curve as BrepCurve, Frame, Surface};

    fn circle_edge(z: f64, radius: f64, vertex: usize) -> Edge {
        let frame = Frame::new([0., 0., z], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
        let samples: Vec<V3> = (0..=16)
            .map(|k| {
                let a = TAU * k as f64 / 16.;
                [radius * a.cos(), radius * a.sin(), z]
            })
            .collect();
        Edge::new(
            BrepCurve::Circle { frame, radius },
            [radius, 0., z],
            [radius, 0., z],
            (vertex, vertex),
            true,
            samples,
        )
    }

    fn seam_edge(z_lo: f64, z_hi: f64, radius: f64, v_lo: usize, v_hi: usize) -> Edge {
        let a = [radius, 0., z_lo];
        let b = [radius, 0., z_hi];
        Edge::new(
            BrepCurve::Line {
                origin: a,
                dir: [0., 0., 1.],
            },
            a,
            b,
            (v_lo, v_hi),
            false,
            vec![a, b],
        )
    }

    fn cyl_face(z_lo: f64, radius: f64, e_lo: usize, e_hi: usize, e_seam: usize) -> Face {
        let frame = Frame::new([0., 0., z_lo], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
        Face::new(
            Surface::Cylinder { frame, radius },
            vec![BrepLoop::new(vec![
                (e_lo, true),
                (e_seam, true),
                (e_hi, false),
                (e_seam, false),
            ])],
        )
    }

    #[test]
    fn slabs_bridges_full_cylinder_across_connected_skip_and_respects_guards() {
        // Two coaxial r=10 outer cylinder bands [0..10] and [20..30] separated by a skipped
        // band [10..20] (e.g. a revolved bead), plus end caps at z=0 and z=30.
        let edges = vec![
            circle_edge(0., 10., 0),        // 0
            circle_edge(10., 10., 1),       // 1
            circle_edge(20., 10., 2),       // 2
            circle_edge(30., 10., 3),       // 3
            seam_edge(0., 10., 10., 0, 1),  // 4
            seam_edge(20., 30., 10., 2, 3), // 5
            seam_edge(10., 20., 10., 1, 2), // 6
        ];
        let faces = vec![
            // 0: lower cylinder [0..10]
            cyl_face(0., 10., 0, 1, 4),
            // 1: upper cylinder [20..30] (starts at its unskipped top ring z=30)
            Face::new(
                Surface::Cylinder {
                    frame: Frame::new([0., 0., 20.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]),
                    radius: 10.,
                },
                vec![BrepLoop::new(vec![
                    (3, false),
                    (5, false),
                    (2, true),
                    (5, true),
                ])],
            ),
            // 2: skipped bead connecting edges 1 and 2
            cyl_face(10., 12., 1, 2, 6),
            // 3: bottom cap at z=0
            Face::new(
                Surface::Plane {
                    frame: Frame::new([0., 0., 0.], [1., 0., 0.], [0., -1., 0.], [0., 0., -1.]),
                },
                vec![BrepLoop::new(vec![(0, false)])],
            ),
            // 4: top cap at z=30
            Face::new(
                Surface::Plane {
                    frame: Frame::new([0., 0., 30.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]),
                },
                vec![BrepLoop::new(vec![(3, true)])],
            ),
        ];
        let solid = Solid::new(Part::new(faces, edges, vec![]));
        let own = BTreeSet::from([0, 1, 3, 4]);
        let skip = BTreeSet::from([2]);
        let rims = BTreeMap::new();

        // Connected skip face bridges [0..10] and [20..30] into one continuous [0..30] slab.
        let got = slabs(
            &solid,
            Axis::Z,
            &own,
            &rims,
            &skip,
            Stock::Profile,
            Close::Never,
        )
        .unwrap();
        assert_eq!(got.len(), 1);
        assert_eq!(got[0].loops.len(), 1);
        assert!((got[0].lo - 0.).abs() < JOIN && (got[0].hi - 30.).abs() < JOIN);

        // When face 2 is NOT skipped (disconnected / empty skip), bridging must not fire,
        // leaving the middle [10..20] band empty.
        let unbridged = slabs(
            &solid,
            Axis::Z,
            &own,
            &rims,
            &BTreeSet::new(),
            Stock::Profile,
            Close::Never,
        )
        .unwrap();
        assert_eq!(unbridged.len(), 3);
        assert_eq!(unbridged[0].loops.len(), 1);
        assert!(unbridged[1].loops.is_empty());
        assert_eq!(unbridged[2].loops.len(), 1);

        // Adding a cap in `own` at z=10 must block bridging across [10..20].
        let mut faces_with_cap = solid.part.faces.clone();
        faces_with_cap.push(Face::new(
            Surface::Plane {
                frame: Frame::new([0., 0., 10.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]),
            },
            vec![BrepLoop::new(vec![(1, true)])],
        ));
        let solid_cap = Solid::new(Part::new(faces_with_cap, solid.part.edges.clone(), vec![]));
        let own_cap = BTreeSet::from([0, 1, 3, 4, 5]);
        let blocked_by_cap = slabs(
            &solid_cap,
            Axis::Z,
            &own_cap,
            &rims,
            &skip,
            Stock::Profile,
            Close::Never,
        )
        .unwrap();
        assert_eq!(blocked_by_cap.len(), 3);
        assert_eq!(blocked_by_cap[0].loops.len(), 1);
        assert!(blocked_by_cap[1].loops.is_empty());
        assert_eq!(blocked_by_cap[2].loops.len(), 1);

        // An intervening narrower coaxial shaft in `own` over [10..20] must block bridging.
        let mut edges_inter = solid.part.edges.clone();
        edges_inter.push(circle_edge(10., 5., 4)); // 7
        edges_inter.push(circle_edge(20., 5., 5)); // 8
        edges_inter.push(seam_edge(10., 20., 5., 4, 5)); // 9
        let mut faces_inter = solid.part.faces.clone();
        faces_inter.push(cyl_face(10., 5., 7, 8, 9));
        let solid_inter = Solid::new(Part::new(faces_inter, edges_inter, vec![]));
        let own_inter = BTreeSet::from([0, 1, 3, 4, 5]);
        let blocked_by_shaft = slabs(
            &solid_inter,
            Axis::Z,
            &own_inter,
            &rims,
            &skip,
            Stock::Profile,
            Close::Never,
        )
        .unwrap();
        assert_eq!(blocked_by_shaft.len(), 3);
        assert_eq!(blocked_by_shaft[1].loops.len(), 1);
    }

    #[test]
    fn heal_skip_gaps_bridges_split_circles_and_collinear_lines() {
        let bow_ccw = Some(Bow {
            centre: [0., 0.],
            ccw: true,
        });
        // Two 160-degree CCW arcs on radius 10 separated by two 20-degree skip gaps -> 1 circle.
        let deg = |d: f64| {
            let r = d.to_radians();
            [10. * r.cos(), 10. * r.sin()]
        };
        let split_circle = vec![
            Piece {
                start: deg(10.),
                end: deg(170.),
                bow: bow_ccw,
                curve: 0,
            },
            Piece {
                start: deg(190.),
                end: deg(350.),
                bow: bow_ccw,
                curve: 0,
            },
        ];
        assert!(Loop::chain(split_circle.clone()).is_none());
        let healed_circle = Loop::chain(heal_skip_gaps(split_circle).unwrap()).unwrap();
        assert_eq!(healed_circle.len(), 1);
        assert!((healed_circle[0].area() - std::f64::consts::PI * 100.).abs() < 1e-3);

        // Clockwise (ccw: false) split bore arcs also heal cleanly into a negative-area circle.
        let bow_cw = Some(Bow {
            centre: [0., 0.],
            ccw: false,
        });
        let split_cw = vec![
            Piece {
                start: deg(350.),
                end: deg(190.),
                bow: bow_cw,
                curve: 0,
            },
            Piece {
                start: deg(170.),
                end: deg(10.),
                bow: bow_cw,
                curve: 0,
            },
        ];
        let healed_cw = Loop::chain(heal_skip_gaps(split_cw).unwrap()).unwrap();
        assert_eq!(healed_cw.len(), 1);
        assert!((healed_cw[0].area() + std::f64::consts::PI * 100.).abs() < 1e-3);

        // A 90-degree partial arc (e.g. a fillet) must NOT self-bridge into a 360-degree circle.
        let quarter_arc = vec![Piece {
            start: deg(0.),
            end: deg(90.),
            bow: bow_ccw,
            curve: 0,
        }];
        assert!(heal_skip_gaps(quarter_arc).is_none());

        // Split straight edge of a 20x10 rectangle (gap along y=0 between x=8 and x=12) -> closes,
        // even when a tangent full circle touches an open endpoint.
        let split_rect = vec![
            Piece::line([0., 0.], [8., 0.]),
            Piece::line([12., 0.], [20., 0.]),
            Piece::line([20., 0.], [20., 10.]),
            Piece::line([20., 10.], [0., 10.]),
            Piece::line([0., 10.], [0., 0.]),
            Piece {
                start: [8., 0.],
                end: [8., 0.],
                bow: Some(Bow {
                    centre: [8., -2.],
                    ccw: true,
                }),
                curve: 0,
            },
        ];
        assert!(Loop::chain(split_rect.clone()).is_none());
        let healed_rect = Loop::chain(heal_skip_gaps(split_rect).unwrap()).unwrap();
        assert_eq!(healed_rect.len(), 2);

        // Collinear open lines separated by an intervening perpendicular wall must NOT bridge.
        let blocked_rect = vec![
            Piece::line([0., 0.], [8., 0.]),
            Piece::line([12., 0.], [20., 0.]),
            Piece::line([10., -5.], [10., 5.]),
        ];
        assert!(heal_skip_gaps(blocked_rect).is_none());

        // Mismatched radii must NOT be bridged (neither across each other nor self-bridged <=180).
        let mismatched = vec![
            Piece {
                start: deg(10.),
                end: deg(170.),
                bow: bow_ccw,
                curve: 0,
            },
            Piece {
                start: [
                    12. * 190_f64.to_radians().cos(),
                    12. * 190_f64.to_radians().sin(),
                ],
                end: [
                    12. * 350_f64.to_radians().cos(),
                    12. * 350_f64.to_radians().sin(),
                ],
                bow: bow_ccw,
                curve: 0,
            },
        ];
        assert!(heal_skip_gaps(mismatched).is_none());
    }

    #[test]
    fn slabs_open_projects_full_stretch_across_disjoint_curved_cut_spans() {
        use quiddity::Part;
        use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Solid as BrepSolid};
        use quiddity::kernel::geom::{Curve, Frame, Surface, cross};

        // 4 inward-facing planar walls of a rectangular window along Y (`x in [-10, 10]`,
        // `z in [-5, 5]`) whose axial Y spans are disjoint because they pierce a curved pipe:
        // left/right walls at `y in [-20, -16]`, top/bottom walls at `y in [-14, -10]`.
        let mut edges = Vec::new();
        let mut faces = Vec::new();
        let mut add_quad = |pts: [V3; 4], normal: V3| {
            let base = edges.len();
            let mut ring = Vec::new();
            for k in 0..4 {
                let a = pts[k];
                let b = pts[(k + 1) % 4];
                let d = sub(b, a);
                let l = norm(d);
                edges.push(Edge::new(
                    Curve::Line {
                        origin: a,
                        dir: scale(d, 1. / l),
                    },
                    a,
                    b,
                    (base + k, base + (k + 1) % 4),
                    true,
                    vec![
                        a,
                        [
                            0.5 * (a[0] + b[0]),
                            0.5 * (a[1] + b[1]),
                            0.5 * (a[2] + b[2]),
                        ],
                        b,
                    ],
                ));
                ring.push((base + k, true));
            }
            let e1 = unit(sub(pts[1], pts[0])).unwrap();
            let e2 = cross(normal, e1);
            faces.push(Face::new(
                Surface::Plane {
                    frame: Frame::new(pts[0], e1, e2, normal),
                },
                vec![BrepLoop::new(ring)],
            ));
        };
        // Normal points INTO the window (cut walls):
        // x = -10 (normal +X), y in [-20, -16]
        add_quad(
            [
                [-10., -20., -5.],
                [-10., -16., -5.],
                [-10., -16., 5.],
                [-10., -20., 5.],
            ],
            [1., 0., 0.],
        );
        // x = +10 (normal -X), y in [-20, -16]
        add_quad(
            [
                [10., -20., 5.],
                [10., -16., 5.],
                [10., -16., -5.],
                [10., -20., -5.],
            ],
            [-1., 0., 0.],
        );
        // z = -5 (normal +Z), y in [-14, -10]
        add_quad(
            [
                [-10., -14., -5.],
                [10., -14., -5.],
                [10., -10., -5.],
                [-10., -10., -5.],
            ],
            [0., 0., 1.],
        );
        // z = +5 (normal -Z), y in [-14, -10]
        add_quad(
            [
                [10., -14., 5.],
                [-10., -14., 5.],
                [-10., -10., 5.],
                [10., -10., 5.],
            ],
            [0., 0., -1.],
        );
        let solid = Solid::new(Part::new(
            faces,
            edges,
            vec![BrepSolid::new(vec![0, 1, 2, 3])],
        ));
        let group: BTreeSet<usize> = [0, 1, 2, 3].into_iter().collect();
        let layers = slabs(
            &solid,
            Axis::Y,
            &group,
            &BTreeMap::new(),
            &BTreeSet::new(),
            Stock::Profile,
            Close::Outside([-30., -30., -30.], [30., 30., 30.]),
        )
        .unwrap();
        assert_eq!(layers.len(), 1);
        assert_eq!(layers[0].loops.len(), 1);
        assert!((layers[0].lo - (-20.)).abs() < JOIN);
        assert!((layers[0].hi - (-10.)).abs() < JOIN);
        let (lo, hi) = layers[0].loops[0].bounds();
        assert!((lo[0] - (-10.)).abs() < JOIN && (hi[0] - 10.).abs() < JOIN);
        assert!((lo[1] - (-5.)).abs() < JOIN && (hi[1] - 5.).abs() < JOIN);
        // Clockwise (subtractive cut): negative area of -200.
        assert!((layers[0].loops[0].area() + 200.).abs() < 1e-3);

        // `Wall::full_stretch` handles seamed 360° cylinders (`winds == false`, `span == TAU`)
        // and rejects tiny radian slivers whose arc length `r * span <= JOIN`.
        let seamed_cyl = Wall {
            origin: [0., 0.],
            radius: Some(5.),
            curve: None,
            dir: [1., 0.],
            ccw: true,
            loops: vec![vec![[0., 0.], [TAU, 0.], [TAU, 10.], [0., 10.], [0., 0.]]],
            lo: 0.,
            hi: 10.,
        };
        let full = seamed_cyl.full_stretch().unwrap();
        assert_eq!(full.len(), 1);
        assert!(crate::flat::near(full[0].start, full[0].end));

        let sliver_cyl = Wall {
            origin: [0., 0.],
            radius: Some(0.5),
            curve: None,
            dir: [1., 0.],
            ccw: true,
            loops: vec![vec![[0., 0.], [1.5e-4, 0.], [1.5e-4, 10.], [0., 10.]]],
            lo: 0.,
            hi: 10.,
        };
        assert!(sliver_cyl.full_stretch().is_none());
    }

    #[test]
    fn is_rim_corner_accepts_planar_chamfer_miter_and_rejects_outside_band() {
        use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Part, Solid as BrepSolid};
        use quiddity::kernel::geom::{Curve, Frame, Surface, cross, norm, scale, sub, unit};

        let mut edges: Vec<Edge> = Vec::new();
        let mut faces: Vec<Face> = Vec::new();
        let push_edge = |edges: &mut Vec<Edge>, a: V3, b: V3| {
            let id = edges.len();
            let d = sub(b, a);
            let l = norm(d).max(1e-9);
            edges.push(Edge::new(
                Curve::Line {
                    origin: a,
                    dir: scale(d, 1. / l),
                },
                a,
                b,
                (id * 2, id * 2 + 1),
                true,
                vec![a, b],
            ));
            id
        };
        // Three adjacent tilted faces around a top chamfer band z in [5.0, 6.0]:
        // f0 = rim A, f1 = rim B, f2 = small chamfer miter facet on plane z - y = 5.2
        // (y in [0.0, 0.6], z in [5.2, 5.8], strictly inside [5.0, 6.0]),
        // f3 = tall sloped plane on z - y = 5.2 reaching y = -3.2, z = 2.0 (outside [5.0, 6.0]).
        let e02 = push_edge(&mut edges, [0., 0., 5.2], [0., 0.6, 5.8]);
        let e12 = push_edge(&mut edges, [1., 0., 5.2], [1., 0.6, 5.8]);
        let e_top_m = push_edge(&mut edges, [0., 0.6, 5.8], [1., 0.6, 5.8]);
        let e_bot_m = push_edge(&mut edges, [1., 0., 5.2], [0., 0., 5.2]);

        let e03 = push_edge(&mut edges, [0., -3.2, 2.0], [0., 0.6, 5.8]);
        let e13 = push_edge(&mut edges, [1., -3.2, 2.0], [1., 0.6, 5.8]);
        let e_bot_t = push_edge(&mut edges, [1., -3.2, 2.0], [0., -3.2, 2.0]);

        let tilted = |origin: V3, z: [f64; 3]| {
            let u = unit(z).unwrap();
            let raw_x = if u[0].abs() < 0.9 {
                [0., -u[2], u[1]]
            } else {
                [-u[2], 0., u[0]]
            };
            let x = unit(raw_x).unwrap();
            let y = cross(u, x);
            Surface::Plane {
                frame: Frame::new(origin, x, y, u),
            }
        };
        let mut push_face = |es: Vec<(usize, bool)>, surf: Surface| {
            faces.push(Face::new(surf, vec![BrepLoop::new(es)]));
        };
        push_face(
            vec![(e02, true), (e03, true)],
            tilted([0., 0., 5.2], [-1., 0., 1.]),
        ); // f0: rim A
        push_face(
            vec![(e12, true), (e13, true)],
            tilted([1., 0., 5.2], [1., 0., 1.]),
        ); // f1: rim B
        // Properly oriented CCW quad for normal [0, -1, 1]: bot -> up right -> top -> down left.
        push_face(
            vec![
                (e02, false),
                (e_bot_m, false),
                (e12, true),
                (e_top_m, false),
            ],
            tilted([0., 0., 5.2], [0., -1., 1.]),
        ); // f2: miter facet (upward-facing normal matches r.up = true)
        push_face(
            vec![
                (e03, false),
                (e_bot_t, false),
                (e13, true),
                (e_top_m, false),
            ],
            tilted([0., 0., 5.2], [0., -1., 1.]),
        ); // f3: tall slope reaching outside band
        push_face(
            vec![(e02, true), (e_top_m, true), (e12, false), (e_bot_m, true)],
            tilted([0., 0., 5.2], [0., 1., -1.]),
        ); // f4: inverted downward-facing facet inside band

        let solid = Solid::new(Part::new(
            faces,
            edges,
            vec![BrepSolid::new(vec![0, 1, 2, 3, 4])],
        ));
        let chamfer_rim = Rim {
            wall: 99,
            height: 6.0,
            up: true,
            convex: true,
            round: false,
            along: 1.0,
            across: 1.0,
        };
        let mut rims = BTreeMap::new();
        rims.insert(0, chamfer_rim);
        rims.insert(1, chamfer_rim);
        assert!(solid.is_rim_corner(2, Axis::Z, &rims));
        assert!(!solid.is_rim_corner(3, Axis::Z, &rims));
        assert!(!solid.is_rim_corner(4, Axis::Z, &rims));

        // Mismatched `along` sizes on adjacent chamfers must not be accepted arbitrarily.
        let mut uneven_rims = BTreeMap::new();
        uneven_rims.insert(0, chamfer_rim);
        uneven_rims.insert(
            1,
            Rim {
                along: 2.0,
                ..chamfer_rim
            },
        );
        assert!(!solid.is_rim_corner(2, Axis::Z, &uneven_rims));

        // Round (fillet) neighbours must not accept a planar face as a rim corner.
        let mut round_rims = BTreeMap::new();
        round_rims.insert(
            0,
            Rim {
                round: true,
                ..chamfer_rim
            },
        );
        round_rims.insert(
            1,
            Rim {
                round: true,
                ..chamfer_rim
            },
        );
        assert!(!solid.is_rim_corner(2, Axis::Z, &round_rims));
    }

    #[test]
    fn slabs_dedups_split_full_circles_across_skip_with_different_seams() {
        use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Part, Solid as BrepSolid};
        use quiddity::kernel::geom::{Curve, Frame, Surface};

        let r = 10.0;
        let frame_z = Frame::new([0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
        let mut edges: Vec<Edge> = Vec::new();
        let circle_samples = |z: f64, theta0: f64| -> Vec<V3> {
            (0..=16)
                .map(|k| {
                    let a = theta0 + TAU * (k as f64) / 16.0;
                    [r * a.cos(), r * a.sin(), z]
                })
                .collect()
        };
        let push_circle = |edges: &mut Vec<Edge>, z: f64, theta0: f64| {
            let id = edges.len();
            let p = [r * theta0.cos(), r * theta0.sin(), z];
            let cframe = Frame::new([0., 0., z], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
            edges.push(Edge::new(
                Curve::Circle {
                    frame: cframe,
                    radius: r,
                },
                p,
                p,
                (id, id),
                true,
                circle_samples(z, theta0),
            ));
            id
        };
        let push_seam = |edges: &mut Vec<Edge>, theta0: f64, z0: f64, z1: f64| {
            let id = edges.len();
            let a = [r * theta0.cos(), r * theta0.sin(), z0];
            let b = [r * theta0.cos(), r * theta0.sin(), z1];
            edges.push(Edge::new(
                Curve::Line {
                    origin: a,
                    dir: [0., 0., 1.],
                },
                a,
                b,
                (id * 2, id * 2 + 1),
                true,
                vec![a, b],
            ));
            id
        };
        // Two coaxial cylindrical wall faces split by a skipped middle ring (f2, z in [4, 6]):
        // f0 spans z in [0, 4] with seam at theta = 0,
        // f1 spans z in [6, 10] with seam at theta = PI/2.
        let e0_lo = push_circle(&mut edges, 0., 0.);
        let e0_hi = push_circle(&mut edges, 4., 0.);
        let e0_seam = push_seam(&mut edges, 0., 0., 4.);
        let e1_lo = push_circle(&mut edges, 6., std::f64::consts::FRAC_PI_2);
        let e1_hi = push_circle(&mut edges, 10., std::f64::consts::FRAC_PI_2);
        let e1_seam = push_seam(&mut edges, std::f64::consts::FRAC_PI_2, 6., 10.);
        let e2_seam = push_seam(&mut edges, 0., 4., 6.);

        let cyl = Surface::Cylinder {
            frame: frame_z,
            radius: r,
        };
        let f0 = Face::new(
            cyl.clone(),
            vec![BrepLoop::new(vec![
                (e0_lo, true),
                (e0_seam, true),
                (e0_hi, false),
                (e0_seam, false),
            ])],
        );
        let f1 = Face::new(
            cyl.clone(),
            vec![BrepLoop::new(vec![
                (e1_hi, false),
                (e1_seam, false),
                (e1_lo, true),
                (e1_seam, true),
            ])],
        );
        // Skipped band connecting e0_hi and e1_lo so `reach` heals both f0 and f1 across [4, 6].
        let f2 = Face::new(
            cyl,
            vec![BrepLoop::new(vec![
                (e0_hi, true),
                (e2_seam, true),
                (e1_lo, false),
                (e2_seam, false),
            ])],
        );
        let solid = Solid::new(Part::new(
            vec![f0, f1, f2],
            edges,
            vec![BrepSolid::new(vec![0, 1, 2])],
        ));
        let own: BTreeSet<usize> = [0, 1].into_iter().collect();
        let skip: BTreeSet<usize> = [2].into_iter().collect();
        let out = slabs(
            &solid,
            Axis::Z,
            &own,
            &BTreeMap::new(),
            &skip,
            Stock::Squared,
            Close::Never,
        )
        .unwrap();
        assert_eq!(out.len(), 1);
        assert!((out[0].lo - 0.).abs() < JOIN && (out[0].hi - 10.).abs() < JOIN);
        // Must contain exactly ONE circle loop, never two concentric duplicates.
        assert_eq!(out[0].loops.len(), 1);
        assert!(out[0].loops[0].area() > 0.);
    }

    #[test]
    fn slabs_does_not_extend_capped_wall_past_its_cap_onto_rim() {
        use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Part, Solid as BrepSolid};
        use quiddity::kernel::geom::{Curve, Frame, Surface, cross, norm, scale, sub, unit};

        let mut edges: Vec<Edge> = Vec::new();
        let mut faces: Vec<Face> = Vec::new();
        let push_edge = |edges: &mut Vec<Edge>, a: V3, b: V3| {
            let id = edges.len();
            let d = sub(b, a);
            let l = norm(d).max(1e-9);
            edges.push(Edge::new(
                Curve::Line {
                    origin: a,
                    dir: scale(d, 1. / l),
                },
                a,
                b,
                (id * 2, id * 2 + 1),
                true,
                vec![a, b],
            ));
            id
        };
        let add_quad = |edges: &mut Vec<Edge>, faces: &mut Vec<Face>, pts: [V3; 4], normal: V3| {
            let base = edges.len();
            let mut ring = Vec::new();
            for k in 0..4 {
                let a = pts[k];
                let b = pts[(k + 1) % 4];
                let d = sub(b, a);
                let l = norm(d).max(1e-9);
                edges.push(Edge::new(
                    Curve::Line {
                        origin: a,
                        dir: scale(d, 1. / l),
                    },
                    a,
                    b,
                    (base + k, base + (k + 1) % 4),
                    true,
                    vec![a, b],
                ));
                ring.push((base + k, true));
            }
            let e1 = unit(sub(pts[1], pts[0])).unwrap();
            let e2 = cross(normal, e1);
            faces.push(Face::new(
                Surface::Plane {
                    frame: Frame::new(pts[0], e1, e2, normal),
                },
                vec![BrepLoop::new(ring)],
            ));
        };
        // Main box x in [0, 10], y in [0, 10], z in [0, 5], with a top chamfer rim on the
        // front wall (f0, y = 0) up to height = 6.0 (f4). A smaller boss x in [10, 12],
        // y in [0, 2], z in [0, 4] has its own top cap at z = 4 (f8); its front wall (f5)
        // shares a diagonal edge with the rim (f4) even though it ends at cap z = 4.
        // Without `has_cap_at`, f5 would stretch to z = 6 while f6/f7 stop at z = 4,
        // leaving an unclosed section at z = 5.0.
        // Main box walls:
        add_quad(
            &mut edges,
            &mut faces,
            [[0., 0., 0.], [10., 0., 0.], [10., 0., 5.], [0., 0., 5.]],
            [0., -1., 0.],
        ); // f0: front wall (r.wall)
        add_quad(
            &mut edges,
            &mut faces,
            [[10., 0., 0.], [10., 10., 0.], [10., 10., 6.], [10., 0., 6.]],
            [1., 0., 0.],
        ); // f1: right wall
        add_quad(
            &mut edges,
            &mut faces,
            [[10., 10., 0.], [0., 10., 0.], [0., 10., 6.], [10., 10., 6.]],
            [0., 1., 0.],
        ); // f2: back wall
        add_quad(
            &mut edges,
            &mut faces,
            [[0., 10., 0.], [0., 0., 0.], [0., 0., 6.], [0., 10., 6.]],
            [-1., 0., 0.],
        ); // f3: left wall

        // Shared diagonal edge between boss wall f5 (front, z in [0, 4]) and rim f4.
        let e_shared_rim_boss = push_edge(&mut edges, [12., 0., 4.], [12.5, 0., 3.5]);

        // f4: top chamfer rim touching f0 and sharing `e_shared_rim_boss` with f5.
        let e_rim_bot = push_edge(&mut edges, [0., 0., 5.], [10., 0., 5.]);
        let e_rim_top = push_edge(&mut edges, [10., 1., 6.], [0., 1., 6.]);
        let n_rim = unit([0., -1., 1.]).unwrap();
        let x_rim = [1., 0., 0.];
        let y_rim = cross(n_rim, x_rim);
        faces.push(Face::new(
            Surface::Plane {
                frame: Frame::new([0., 0., 5.], x_rim, y_rim, n_rim),
            },
            vec![BrepLoop::new(vec![
                (e_rim_bot, true),
                (e_shared_rim_boss, true),
                (e_rim_top, true),
            ])],
        )); // f4: rim

        // Separate closed boss prism at x in [12, 14], y in [0, 2], z in [0, 4] (disjoint from
        // main box so we only test whether f5 stretches to z = 6).
        let e_b_bot_f = push_edge(&mut edges, [12., 0., 0.], [14., 0., 0.]);
        let e_b_v1 = push_edge(&mut edges, [14., 0., 0.], [14., 0., 4.]);
        let e_b_top_f = push_edge(&mut edges, [14., 0., 4.], [12., 0., 4.]);
        let e_b_v0 = push_edge(&mut edges, [12., 0., 4.], [12., 0., 0.]);
        faces.push(Face::new(
            Surface::Plane {
                frame: Frame::new([12., 0., 0.], [1., 0., 0.], [0., 0., 1.], [0., -1., 0.]),
            },
            vec![BrepLoop::new(vec![
                (e_b_bot_f, true),
                (e_b_v1, true),
                (e_b_top_f, true),
                (e_b_v0, true),
                (e_shared_rim_boss, false),
            ])],
        )); // f5: boss front wall touching both rim f4 and cap f8 at z = 4
        add_quad(
            &mut edges,
            &mut faces,
            [[14., 0., 0.], [14., 2., 0.], [14., 2., 4.], [14., 0., 4.]],
            [1., 0., 0.],
        ); // f6: boss right wall
        add_quad(
            &mut edges,
            &mut faces,
            [[14., 2., 0.], [12., 2., 0.], [12., 2., 4.], [14., 2., 4.]],
            [0., 1., 0.],
        ); // f7: boss back wall
        add_quad(
            &mut edges,
            &mut faces,
            [[12., 2., 0.], [12., 0., 0.], [12., 0., 4.], [12., 2., 4.]],
            [-1., 0., 0.],
        ); // f8: boss left wall
        // f9: boss top cap at z = 4 sharing `e_b_top_f` with f5.
        let e_c1 = push_edge(&mut edges, [12., 0., 4.], [12., 2., 4.]);
        let e_c2 = push_edge(&mut edges, [12., 2., 4.], [14., 2., 4.]);
        let e_c3 = push_edge(&mut edges, [14., 2., 4.], [14., 0., 4.]);
        faces.push(Face::new(
            Surface::Plane {
                frame: Frame::new([12., 0., 4.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]),
            },
            vec![BrepLoop::new(vec![
                (e_b_top_f, false),
                (e_c1, true),
                (e_c2, true),
                (e_c3, true),
            ])],
        )); // f9: boss top cap at z = 4

        let solid = Solid::new(Part::new(
            faces,
            edges,
            vec![BrepSolid::new((0..10).collect())],
        ));
        let own: BTreeSet<usize> = [0, 1, 2, 3, 5, 6, 7, 8, 9].into_iter().collect();
        let mut rims = BTreeMap::new();
        rims.insert(
            4,
            Rim {
                wall: 0,
                height: 6.0,
                up: true,
                convex: true,
                round: false,
                along: 1.0,
                across: 1.0,
            },
        );
        let out = slabs(
            &solid,
            Axis::Z,
            &own,
            &rims,
            &BTreeSet::new(),
            Stock::Squared,
            Close::Never,
        )
        .unwrap();
        // Slab [0, 4] has both main box and boss (2 loops); slab [4, 6] has ONLY main box
        // (1 loop) because `has_cap_at` kept capped wall f5 from stretching to z = 6!
        assert_eq!(out.len(), 2);
        assert_eq!(out[0].loops.len(), 2);
        assert_eq!(out[1].loops.len(), 1);
        assert!((out[1].lo - 4.).abs() < JOIN && (out[1].hi - 6.).abs() < JOIN);
    }

    #[test]
    fn slabs_open_cylinder_uses_full_arc_sweep_for_tapered_cut_and_closes_notched_bore() {
        use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Part, Solid as BrepSolid};
        use quiddity::kernel::geom::{Curve, Frame, Surface};

        // 1. Single cylindrical wall (r = 50, center [0, 0], outward ccw) tapered in angle from
        // ±30° at z = 0 down to ±15° at z = 10: `Close::Outside` must follow the full ±30° arc
        // rather than truncating at the midpoint slice ±22.5°.
        let r = 50.0_f64;
        let pt = |ang: f64, z: f64| [r * ang.cos(), r * ang.sin(), z];
        let a_bot = 30.0_f64.to_radians();
        let a_top = 15.0_f64.to_radians();
        let arc_samples = |a0: f64, a1: f64, z: f64| -> Vec<V3> {
            (0..=16)
                .map(|k| pt(a0 + (a1 - a0) * (k as f64 / 16.), z))
                .collect()
        };
        let side_samples = |a0: f64, z0: f64, a1: f64, z1: f64| -> Vec<V3> {
            (0..=8)
                .map(|k| {
                    let t = k as f64 / 8.;
                    pt(a0 + (a1 - a0) * t, z0 + (z1 - z0) * t)
                })
                .collect()
        };
        let cyl_frame = Frame::new([0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
        let bot_arc = Edge::new(
            Curve::Circle {
                frame: cyl_frame,
                radius: r,
            },
            pt(-a_bot, 0.),
            pt(a_bot, 0.),
            (0, 1),
            true,
            arc_samples(-a_bot, a_bot, 0.),
        );
        let right_side = Edge::new(
            Curve::Line {
                origin: pt(a_bot, 0.),
                dir: [0., 0., 1.],
            },
            pt(a_bot, 0.),
            pt(a_top, 10.),
            (1, 2),
            true,
            side_samples(a_bot, 0., a_top, 10.),
        );
        let top_arc = Edge::new(
            Curve::Circle {
                frame: Frame::new([0., 0., 10.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]),
                radius: r,
            },
            pt(a_top, 10.),
            pt(-a_top, 10.),
            (2, 3),
            true,
            arc_samples(a_top, -a_top, 10.),
        );
        let left_side = Edge::new(
            Curve::Line {
                origin: pt(-a_top, 10.),
                dir: [0., 0., -1.],
            },
            pt(-a_top, 10.),
            pt(-a_bot, 0.),
            (3, 0),
            true,
            side_samples(-a_top, 10., -a_bot, 0.),
        );
        let face = Face::new(
            Surface::Cylinder {
                frame: cyl_frame,
                radius: r,
            },
            vec![BrepLoop::new(vec![
                (0, true),
                (1, true),
                (2, true),
                (3, true),
            ])],
        );
        let solid = Solid::new(Part::new(
            vec![face],
            vec![bot_arc, right_side, top_arc, left_side],
            vec![BrepSolid::new(vec![0])],
        ));
        let out = slabs(
            &solid,
            Axis::Z,
            &BTreeSet::from([0]),
            &BTreeMap::new(),
            &BTreeSet::new(),
            Stock::Profile,
            Close::Outside([0., -30., 0.], [55., 30., 10.]),
        )
        .unwrap();
        assert_eq!(out.len(), 1);
        let arc_piece = out[0].loops[0]
            .pieces
            .iter()
            .find(|p| p.bow.is_some())
            .expect("open cylinder cut must keep circular arc");
        // Arc sweep must cover the full 60° (±30°) span, not the narrowed 45° midpoint slice.
        assert!(
            (arc_piece.sweep().abs() - 2. * a_bot).abs() < 1e-2,
            "expected full 60° sweep, got {}°",
            arc_piece.sweep().abs().to_degrees()
        );
    }
}
