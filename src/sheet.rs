//! Plans folded sheet metal: a flat panel for each pair of faces one thickness apart, and a
//! bend for each pair of curved ones.

use crate::block::Checker;
use crate::block::{Block, Prism, claim_steps, drilled, settle, side_openings};
use crate::flat::{Bow, Loop, Piece, dist, near};
use crate::plan::{Axis, tidy};
use crate::profile::{JOIN, P2};
use crate::recognised::{Recognised, V3};
use crate::solid::{Solid, Stance, direction, flatten};
use quiddity::kernel::brep::Edge;
use quiddity::kernel::geom::{Curve, Surface, add, cross, dot, norm, scale, sub};
use serde::Serialize;
use std::collections::BTreeSet;

/// A panel that isn't square to any axis.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Slant {
    pub origin: V3,
    /// Where the outline's x runs, and where the panel's thickness does.
    pub x: V3,
    pub out: V3,
    pub thickness: f64,
    pub outline: Loop,
}

impl Slant {
    pub fn flat(&self, p: V3) -> P2 {
        let d = sub(p, self.origin);
        [dot(d, self.x), dot(d, cross(self.out, self.x))]
    }

    pub(crate) fn place(&self, q: P2, t: f64) -> V3 {
        let y = cross(self.out, self.x);
        let flat = add(scale(self.x, q[0]), scale(y, q[1]));
        add(self.origin, add(flat, scale(self.out, t)))
    }

    pub fn holds(&self, p: V3) -> bool {
        let t = dot(sub(p, self.origin), self.out);
        0. <= t && t < self.thickness && self.outline.contains(self.flat(p))
    }

    /// Points on either side of its surface.
    pub fn points(&self, step: f64) -> Vec<V3> {
        let deep = self.thickness;
        let mut out = Vec::new();
        for q in &self.outline.pieces {
            for share in [0.1, 0.35, 0.5, 0.65, 0.9] {
                let (a, b, m) = (q.at(share - 0.01), q.at(share + 0.01), q.at(share));
                let l = dist(a, b).max(1e-12);
                for side in [step, -step] {
                    let n = [-(b[1] - a[1]) / l * side, (b[0] - a[0]) / l * side];
                    for t in [-step, step, 0.5 * deep, deep - step, deep + step] {
                        out.push(self.place([m[0] + n[0], m[1] + n[1]], t));
                    }
                }
            }
        }
        out
    }
}

struct Curved {
    face: usize,
    axis: Axis,
    centre: P2,
    radius: f64,
    /// The material is on the inside.
    outer: bool,
    /// Its arc, as the ends and the middle.
    arc: [P2; 3],
    span: (f64, f64),
}

pub fn plan(found: &Recognised, solid: &Solid, checker: &Checker) -> Result<Block, String> {
    let mut claimed = BTreeSet::new();
    let mut holes = Vec::new();
    for h in &found.holes {
        if let Some(d) = drilled(h, solid) {
            claimed.extend(h.faces.iter().copied());
            holes.push(d);
        }
    }
    claim_steps(solid, &mut claimed);

    let curved: Vec<Curved> = (0..solid.part.faces.len())
        .filter(|f| !claimed.contains(f))
        .filter_map(|f| curve(solid, f))
        .collect();
    let mut bends = Vec::new();
    for o in curved.iter().filter(|c| c.outer) {
        let inner = curved
            .iter()
            .filter(|c| {
                !c.outer
                    && c.axis == o.axis
                    && near(c.centre, o.centre)
                    && c.radius < o.radius - JOIN
                    && (c.span.0 - o.span.0).abs() < JOIN
                    && (c.span.1 - o.span.1).abs() < JOIN
            })
            .max_by(|a, b| a.radius.total_cmp(&b.radius));
        if let Some(i) = inner {
            bends.push((o, i));
        }
    }
    let Some(thick) = bends.first().map(|(o, i)| o.radius - i.radius) else {
        return Err("it has no bends".into());
    };
    if bends
        .iter()
        .any(|(o, i)| (o.radius - i.radius - thick).abs() > 1e-3)
    {
        return Err("its bends have several thicknesses".into());
    }

    let mut used: BTreeSet<usize> = claimed.clone();
    let mut solids = Vec::new();
    for (o, i) in &bends {
        used.extend([o.face, i.face]);
        solids.push(bend(o, i)?);
    }
    let mut panels: Vec<(f64, usize, V3)> = Vec::new();
    for f in 0..solid.part.faces.len() {
        if let (Surface::Plane { .. }, Some((_, n))) =
            (&solid.part.faces[f].surface, solid.outward(f))
            && !used.contains(&f)
        {
            let area = area(solid, f);
            // A strip as narrow as the sheet is thick is an edge of it.
            let b = solid.part.face_bounds(f);
            if area > 1.5 * thick * norm(sub(b.max, b.min)) {
                panels.push((area, f, n));
            }
        }
    }
    panels.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut slants = Vec::new();
    let mut rest = BTreeSet::new();
    for (_, f, n) in &panels {
        if used.contains(f) {
            continue;
        }
        let level = |g: usize| solid.outward(g).map(|(p, _)| dot(p, *n));
        let boxes = |g: usize| solid.part.face_bounds(g);
        let back = panels.iter().find(|(_, g, m)| {
            let (a, b) = (boxes(*f), boxes(*g));
            !used.contains(g)
                && dot(*n, *m) < -1. + 1e-7
                && level(*f)
                    .zip(level(*g))
                    .is_some_and(|(a, b)| (a - b - thick).abs() < 1e-3)
                && (0..3)
                    .all(|i| a.min[i] < b.max[i] + 2. * thick && b.min[i] < a.max[i] + 2. * thick)
        });
        let Some((_, back, _)) = back else {
            return Err("one of its faces has none behind it".into());
        };
        used.extend([*f, *back]);
        match panel(solid, *f, *n, thick)? {
            Flat::Square(p) => solids.push(p),
            Flat::Slanted(s) => slants.push(s),
        }
        // Whatever else passes through a panel is an opening in it.
        let outer = solid.part.outer_loop(*f).unwrap_or(0);
        for (_, l) in solid.part.faces[*f]
            .loops
            .iter()
            .enumerate()
            .filter(|(i, _)| *i != outer)
        {
            let edges: BTreeSet<usize> = l.edges.iter().map(|e| e.0).collect();
            rest.extend(solid.neighbours(*f).into_iter().filter(|g| {
                !claimed.contains(g)
                    && solid
                        .part
                        .shared_edges(*f, *g)
                        .iter()
                        .any(|e| edges.contains(e))
            }));
        }
    }
    if solids.is_empty() {
        return Err("it has no panels".into());
    }
    let size = |p: &Prism| p.outline.area().abs() * (p.hi - p.lo);
    solids.sort_by(|a, b| size(b).total_cmp(&size(a)));
    let mut block = Block {
        solids,
        lofts: Vec::new(),
        tubes: Vec::new(),
        mouldings: Vec::new(),
        tapered: Vec::new(),
        drafted: Vec::new(),
        slants,
        skews: Vec::new(),
        rounded: None,
        trims: Vec::new(),
        edges: Vec::new(),
        cuts: Vec::new(),
        cut_edges: Vec::new(),
        crowns: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo: solid.lo,
        hi: solid.hi,
    };
    for h in &mut holes {
        settle(h, &block);
    }
    let around = (solid.lo, solid.hi);
    side_openings(
        found, solid, None, &rest, &claimed, around, &holes, checker, &mut block,
    )?;
    Ok(block)
}

fn area(solid: &Solid, f: usize) -> f64 {
    solid.meshes[f].as_ref().map_or(0., |m| {
        (0..m.triangles.len()).map(|t| m.triangle_area(t)).sum()
    })
}

/// A part of a cylinder along an axis, if it's cut off square.
fn curve(solid: &Solid, f: usize) -> Option<Curved> {
    let Surface::Cylinder { frame, radius } = &solid.part.faces[f].surface else {
        return None;
    };
    let axis = [Axis::X, Axis::Y, Axis::Z]
        .into_iter()
        .find(|a| solid.stance(f, *a) == Stance::Wall)?;
    let i = axis.index();
    let (p, n) = solid.outward(f)?;
    let centre = flatten(axis, frame.origin);
    let edges = solid.part.faces[f].loops.iter().flat_map(|l| &l.edges);
    let arc = edges.map(|(e, _)| &solid.part.edges[*e]).find(|e| {
        matches!(e.curve, Curve::Circle { .. })
            && e.samples.iter().all(|q| (q[i] - e.start[i]).abs() < JOIN)
            && norm(sub(e.start, e.end)) > JOIN
    })?;
    Some(Curved {
        face: f,
        axis,
        centre,
        radius: *radius,
        outer: dot(sub(p, frame.origin), n) > 0.,
        arc: [
            flatten(axis, arc.start),
            flatten(axis, arc.end),
            flatten(axis, middle(arc)),
        ],
        span: solid.span(f, axis),
    })
}

fn middle(e: &Edge) -> V3 {
    e.samples
        .get(e.samples.len() / 2)
        .copied()
        .unwrap_or(e.start)
}

/// An arc between two points round a centre, by way of a third.
pub(crate) fn arc(a: P2, b: P2, by: P2, centre: P2) -> Piece {
    let piece = |ccw| Piece {
        curve: 0,
        start: a,
        end: b,
        bow: Some(Bow { centre, ccw }),
    };
    let off = |p: &Piece| {
        (1..20)
            .map(|k| dist(p.at(f64::from(k) / 20.), by))
            .fold(f64::INFINITY, f64::min)
    };
    let (p, q) = (piece(true), piece(false));
    if off(&p) <= off(&q) { p } else { q }
}

fn bend(o: &Curved, i: &Curved) -> Result<Prism, String> {
    let c = o.centre;
    let way = |p: P2| {
        let l = dist(p, c);
        [(p[0] - c[0]) / l, (p[1] - c[1]) / l]
    };
    let [a, b, by] = o.arc;
    let [mut p, mut q, inner_by] = i.arc;
    if dist(way(a), way(p)) > dist(way(a), way(q)) {
        (p, q) = (q, p);
    }
    if dist(way(a), way(p)) > 1e-5 || dist(way(b), way(q)) > 1e-5 {
        return Err("one of its bends isn't cut off square".into());
    }
    let pieces = vec![
        arc(a, b, by, c),
        Piece::line(b, q),
        arc(q, p, inner_by, c),
        Piece::line(p, a),
    ];
    Ok(Prism {
        adds: true,
        axis: o.axis,
        lo: tidy(o.span.0),
        hi: tidy(o.span.1),
        outline: turned_left(Loop { pieces }),
        voids: Vec::new(),
        named: None,
    })
}

fn turned_left(l: Loop) -> Loop {
    if l.area() < 0. {
        Loop {
            pieces: l.pieces.iter().rev().map(|p| p.reversed()).collect(),
        }
    } else {
        l
    }
}

enum Flat {
    Square(Prism),
    Slanted(Slant),
}

/// The panel in front of which a face is, from that face's own outline.
fn panel(solid: &Solid, f: usize, n: V3, thick: f64) -> Result<Flat, String> {
    let face = &solid.part.faces[f];
    let outer = &face.loops[solid.part.outer_loop(f).unwrap_or(0)];
    let outline = |flat: &dyn Fn(V3) -> P2| -> Result<Loop, String> {
        let mut pieces = Vec::new();
        for (e, forward) in &outer.edges {
            let e = &solid.part.edges[*e];
            let (a, b) = if *forward {
                (e.start, e.end)
            } else {
                (e.end, e.start)
            };
            pieces.push(match &e.curve {
                Curve::Line { .. } => Piece::line(flat(a), flat(b)),
                Curve::Circle { frame, .. } => {
                    arc(flat(a), flat(b), flat(middle(e)), flat(frame.origin))
                }
                _ => return Err("a panel has a free-form edge".into()),
            });
        }
        let pieces = turned_left(Loop { pieces }).pieces;
        Loop::chain(pieces)
            .filter(|l| l.len() == 1)
            .map(|mut l| l.remove(0))
            .ok_or_else(|| "a panel's outline doesn't close".into())
    };
    let axes = [Axis::X, Axis::Y, Axis::Z];
    if let Some(axis) = axes.into_iter().find(|a| n[a.index()].abs() > 1. - 1e-9) {
        let at = outer
            .edges
            .first()
            .map_or(0., |(e, _)| solid.part.edges[*e].start[axis.index()]);
        let under = at - n[axis.index()].signum() * thick;
        let outline = outline(&|p| flatten(axis, p))?;
        let named = outline.named();
        return Ok(Flat::Square(Prism {
            adds: true,
            axis,
            lo: tidy(at.min(under)),
            hi: tidy(at.max(under)),
            outline,
            voids: Vec::new(),
            named,
        }));
    }
    let across = axes.into_iter().find(|a| n[a.index()].abs() < 1e-9);
    let x = direction(across.ok_or("a panel leans two ways")?);
    let y = cross(n, x);
    let start = outer.edges.first().map(|(e, _)| solid.part.edges[*e].start);
    let start = start.ok_or("a panel has no edges")?;
    // Under the face, and level with the part's own origin along the panel.
    let origin = sub(start, add(scale(x, dot(start, x)), scale(n, thick))).map(tidy);
    let flat = |p: V3| {
        let d = sub(p, origin);
        [dot(d, x), dot(d, y)]
    };
    Ok(Flat::Slanted(Slant {
        origin,
        x,
        out: n,
        thickness: tidy(thick),
        outline: outline(&flat)?,
    }))
}
