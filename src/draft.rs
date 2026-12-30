//! Bodies, bosses and pockets with draft: an outline whose walls all lean at one angle, perhaps
//! with a round where they end. Flat walls become leaning planes, and round corners cones.

use crate::block::{Block, Checker, Prism, claim_steps, drilled, side_openings, with_drafted};
use crate::boxed::Trim;
use crate::emit_block::written;
use crate::flat::{Bow, Loop, Named, Piece, dist, near};
use crate::plan::{Axis, tidy};
use crate::profile::{JOIN, P2};
use crate::recognised::{Recognised, V3};
use crate::solid::{SQUARE, Solid, Stance, Stock, across, direction, flatten, lift};
use crate::turned::turned;
use quiddity::kernel::geom::{Curve, Surface, add, cross, dot, norm, scale, sub};
use serde::Serialize;
use std::collections::BTreeSet;
use std::f64::consts::TAU;

/// How much two walls of one feature may differ in how far they lean.
const EVEN: f64 = 1e-7;

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Drafted {
    pub adds: bool,
    pub axis: Axis,
    /// The height of the wide end, where `outline` is.
    pub at: f64,
    /// It narrows up the axis, rather than down.
    pub up: bool,
    /// From the wide end to the narrow one, with its round.
    pub height: f64,
    /// Counterclockwise.
    pub outline: Loop,
    /// How far the walls come in for each mm along the axis.
    pub slope: f64,
    /// The radius of the edge round the narrow end.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub round: Option<f64>,
    /// How far an even chamfer round the narrow end reaches along the wall and along the end.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bevel: Option<f64>,
    /// The radius of the edges between its walls, which is the same all the way up, unlike that of
    /// a round corner in the outline. Then the outline's own corners are sharp.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rolled: Option<f64>,
}

impl Drafted {
    /// How far inside the outline the wall is, at a distance from the wide end.
    pub(crate) fn inset(&self, t: f64) -> f64 {
        if let Some(c) = self.bevel {
            let foot = self.foot();
            let past = (t - foot).max(0.) / (self.height - foot);
            let (from, to) = (self.slope * foot, self.slope * self.height + c);
            return if past > 0. {
                from + (to - from) * past
            } else {
                self.slope * t
            };
        }
        let Some(r) = self.round else {
            return self.slope * t;
        };
        let long = self.slope.hypot(1.);
        // The round is a ball rolled along the wall and the end.
        let middle = self.height - r;
        if t <= self.foot() {
            return self.slope * t;
        }
        self.slope * middle + r * long - (r * r - (t - middle).powi(2)).max(0.).sqrt()
    }

    /// Whether a point is inside the outline moved in by a distance. Straight sides that meet
    /// in an inward corner carry on until they meet again.
    fn within(&self, q: P2, inset: f64) -> bool {
        if !self.outline.contains(q) || self.outline.distance(q) < inset {
            return false;
        }
        let nexts = self.outline.pieces.iter().cycle().skip(1);
        !self.outline.pieces.iter().zip(nexts).any(|(a, b)| {
            let (d, e) = (a.heading(true), b.heading(false));
            if d[0] * e[1] - d[1] * e[0] > -1e-9 {
                return false;
            }
            let v = [q[0] - a.end[0], q[1] - a.end[1]];
            let left = |d: P2| d[0] * v[1] - d[1] * v[0];
            let past = d[0] * v[0] + d[1] * v[1] >= 0. && e[0] * v[0] + e[1] * v[1] <= 0.;
            past && left(d) < inset && left(e) < inset
        })
    }

    /// A place by where it is across the axis and how far from the wide end.
    pub(crate) fn place(&self, q: P2, t: f64) -> V3 {
        lift(self.axis, q, self.at + if self.up { t } else { -t })
    }

    /// How far from the wide end its walls stop, where a round or a chamfer begins.
    pub(crate) fn foot(&self) -> f64 {
        let long = self.slope.hypot(1.);
        match (self.bevel, self.round) {
            (Some(c), _) => self.height - c / long,
            (_, Some(r)) => self.height - r + r * self.slope / long,
            _ => self.height,
        }
    }

    pub(crate) fn along(&self, p: V3) -> f64 {
        let t = p[self.axis.index()] - self.at;
        if self.up { t } else { -t }
    }

    pub fn holds(&self, p: V3) -> bool {
        let t = self.along(p);
        let q = flatten(self.axis, p);
        (0. ..self.height).contains(&t)
            && self.within(q, self.inset(t))
            && !self.rolled.is_some_and(|r| self.beyond_ball(q, t, r))
    }

    /// Whether a place is in a corner between walls that a ball of this size doesn't reach.
    fn beyond_ball(&self, q: P2, t: f64, r: f64) -> bool {
        let long = self.slope.hypot(1.);
        // How far each wall is from the middle of a ball that touches it, and the way out of it.
        let sides = self.outline.pieces.iter().map(|p| {
            let d = p.heading(false);
            let left = d[0] * (q[1] - p.start[1]) - d[1] * (q[0] - p.start[0]);
            let past = r - (left - self.slope * t) / long;
            (past, [d[1], -d[0], self.slope].map(|v| v / long))
        });
        let sides: Vec<(f64, V3)> = sides.collect();
        let nexts = sides.iter().cycle().skip(1);
        sides.iter().zip(nexts).any(|((a, m), (b, n))| {
            // It's past the edge's round if it lies between the two ways out, and too far.
            let even = dot(*m, *n);
            let (i, j) = (a - even * b, b - even * a);
            let far = (a * i + b * j) / (1. - even * even);
            if i > 0. && j > 0. && far > r * r {
                return true;
            }
            // The same for the ball in the corner of the walls and the end.
            let up = [0., 0., 1.];
            let c = r - (self.height - t);
            let ways = [cross(*n, up), cross(up, *m), cross(*m, *n)];
            let whole = dot(*m, ways[0]);
            let away = add(
                add(scale(ways[0], *a), scale(ways[1], *b)),
                scale(ways[2], c),
            );
            let away = scale(away, 1. / whole);
            self.round.is_some()
                && ways.iter().all(|w| dot(away, *w) * whole > 0.)
                && dot(away, away) > r * r
        })
    }

    /// Where the middle of a ball that touches both walls at each corner is, at a distance from
    /// the wide end.
    pub(crate) fn balls(&self, r: f64, t: f64) -> Vec<V3> {
        let inset = self.slope * t + r * self.slope.hypot(1.);
        let sides = self.moved_in(inset);
        sides.iter().map(|p| self.place(p.end, t)).collect()
    }

    /// Whether its narrow end has a round or a chamfer.
    pub fn edged(&self) -> bool {
        self.round.is_some() || self.bevel.is_some()
    }

    pub fn parts(&self) -> usize {
        self.outline.parts() + usize::from(self.edged()) + usize::from(self.rolled.is_some())
    }

    /// Its lowest and highest places along the axis.
    pub fn span(&self) -> (f64, f64) {
        if self.up {
            (self.at, self.at + self.height)
        } else {
            (self.at - self.height, self.at)
        }
    }

    /// Whether a sketch and its draft can make it: no corner may close up on the way, and the only
    /// inward corners are straight sides that meet, or arcs that run on smoothly.
    fn sound(&self) -> bool {
        let end = self.inset(self.height);
        let sides = &self.outline.pieces;
        let nexts = sides.iter().cycle().skip(1);
        self.height > JOIN
            && self
                .round
                .is_none_or(|r| r * (1. + self.slope) < self.height)
            && sides.iter().all(|p| {
                !p.bow.is_some_and(|b| b.ccw) || p.radius().is_some_and(|r| r > end + JOIN)
            })
            && (sides.len() == 1
                || sides.iter().zip(nexts).all(|(a, b)| {
                    let (d, e) = (a.heading(true), b.heading(false));
                    let turn = d[0] * e[1] - d[1] * e[0];
                    let smooth = turn.abs() < 1e-5 && d[0] * e[0] + d[1] * e[1] > 0.;
                    let straight = a.bow.is_none() && b.bow.is_none();
                    smooth || straight && (!self.edged() || turn > 0.)
                }))
            && self.within(self.inner(end), end)
            && self.clear(end)
            && self.rolled.is_none_or(|r| {
                let turns = sides
                    .iter()
                    .zip(sides.iter().cycle().skip(1))
                    .all(|(a, b)| {
                        let (d, e) = (a.heading(true), b.heading(false));
                        a.bow.is_none() && d[0] * e[1] - d[1] * e[0] > 1e-3
                    });
                // The ball fits all the way up, and is the same one that rounds the end.
                sides.len() > 2
                    && turns
                    && self.bevel.is_none()
                    && self.round.is_none_or(|o| (o - r).abs() < 1e-9)
                    && self.clear(self.slope * self.height + r * self.slope.hypot(1.))
            })
    }

    /// The outline moved in by a distance.
    pub(crate) fn moved_in(&self, inset: f64) -> Vec<Piece> {
        let sides = &self.outline.pieces;
        let off = |p: P2, d: P2| [p[0] - d[1] * inset, p[1] + d[0] * inset];
        let nexts = sides.iter().cycle().skip(1);
        let corners: Vec<P2> = sides
            .iter()
            .zip(nexts)
            .map(|(a, b)| {
                let (d, e) = (a.heading(true), b.heading(false));
                let (p, q) = (off(a.end, d), off(a.end, e));
                crossing(p, d, q, e)
                    .filter(|_| dist(p, q) > JOIN)
                    .map_or(p, |(t, _)| [p[0] + d[0] * t, p[1] + d[1] * t])
            })
            .collect();
        let before = corners.iter().cycle().skip(sides.len() - 1);
        let ends = before.zip(&corners);
        let moved = sides.iter().zip(ends).map(|(p, (start, end))| Piece {
            start: *start,
            end: *end,
            ..*p
        });
        moved.collect()
    }

    /// Whether the outline moved in by a distance keeps all its sides and touches itself nowhere.
    fn clear(&self, inset: f64) -> bool {
        let sides = &self.outline.pieces;
        if sides.len() == 1 {
            return true;
        }
        let moved = self.moved_in(inset);
        let kept = sides.iter().zip(&moved).all(|(p, q)| {
            let (d, v) = (p.heading(false), [0, 1].map(|i| q.end[i] - q.start[i]));
            p.bow.is_some() || v[0] * d[0] + v[1] * d[1] > JOIN
        });
        kept && (0..moved.len()).all(|i| {
            // Not the next one, and for the first not the last.
            let last = moved.len() - usize::from(i == 0);
            (i + 2..last).all(|j| !moved[i].meets(&moved[j]))
        })
    }

    /// A point that is inside even where the walls have come in this far.
    fn inner(&self, inset: f64) -> P2 {
        let (lo, hi) = self.outline.bounds();
        let middle = [0, 1].map(|i| (lo[i] + hi[i]) / 2.);
        if self.within(middle, inset) {
            return middle;
        }
        let beside = self.outline.pieces.iter().map(|p| {
            let (m, d) = (p.at(0.5), p.heading_at(0.5));
            let far = 1.01 * inset + 1e-3;
            [m[0] - d[1] * far, m[1] + d[0] * far]
        });
        let mut beside = beside.filter(|q| self.within(*q, inset));
        beside.next().unwrap_or(middle)
    }

    /// Points on either side of its walls, its round and its ends.
    pub fn points(&self, step: f64) -> Vec<V3> {
        let place = |q: P2, t: f64| self.place(q, t);
        let mut heights: Vec<f64> = [0.05, 0.3, 0.5, 0.8, 0.95]
            .map(|s| s * self.height)
            .to_vec();
        heights.extend([step, self.height - step]);
        if let Some(r) = self.round {
            heights.extend([0.9, 0.6, 0.3, 0.1].map(|s| self.height - s * r));
        }
        if let Some(c) = self.bevel {
            heights.extend([1.1, 0.9, 0.5, 0.1].map(|s| self.height - s * c));
        }
        let mut out = Vec::new();
        for p in &self.outline.pieces {
            for share in [0.1, 0.35, 0.5, 0.65, 0.9] {
                let (m, d) = (p.at(share), p.heading_at(share));
                for t in &heights {
                    for side in [step, -step] {
                        let far = self.inset(*t) + side;
                        out.push(place([m[0] - d[1] * far, m[1] + d[0] * far], *t));
                    }
                }
                let far = self.inset(self.height) + step;
                let q = [m[0] - d[1] * far, m[1] + d[0] * far];
                out.extend([-step, self.height + step].map(|t| place(q, t)));
            }
        }
        if let Some(r) = self.rolled {
            // On either side of the corners, and of the balls at the narrow end.
            let top = if self.round.is_some() {
                self.height - r
            } else {
                self.height
            };
            let sides = self.outline.pieces.iter();
            let nexts = self.outline.pieces.iter().cycle().skip(1);
            let ways: Vec<P2> = sides
                .zip(nexts)
                .map(|(a, b)| {
                    let (d, e) = (a.heading(true), b.heading(false));
                    [d[1] + e[1], -d[0] - e[0]]
                })
                .collect();
            let up = sub(place([0.; 2], 1.), place([0.; 2], 0.));
            for share in [0.02, 0.3, 0.6, 0.9, 1.] {
                for (c, way) in self.balls(r, share * top).into_iter().zip(&ways) {
                    let way = sub(place(*way, 0.), place([0.; 2], 0.));
                    let ups = if share == 1. && self.round.is_some() {
                        &[0., 0.4, 1.5][..]
                    } else {
                        &[self.slope]
                    };
                    for more in ups {
                        let n = add(scale(way, 1. / norm(way)), scale(up, *more));
                        let n = scale(n, 1. / norm(n));
                        out.extend([step, -step].map(|s| add(c, scale(n, r + s))));
                    }
                }
            }
        }
        let inner = self.inner(self.inset(self.height));
        for t in [-step, step, self.height - step, self.height + step] {
            out.push(place(inner, t));
        }
        out
    }
}

/// A leaning wall: a piece of the outline with the material on its left.
struct Wall {
    face: usize,
    /// How far the material's side comes in for each mm up the axis.
    slope: f64,
    lo: f64,
    hi: f64,
}

/// The angle of a flat or conical face to the axis, if it leans.
fn wall(solid: &Solid, face: usize, axis: Axis) -> Option<Wall> {
    let i = axis.index();
    let square = |z: V3| z[i].abs() > 1. - SQUARE * SQUARE;
    let (p, n) = solid.outward(face)?;
    let slope = match &solid.part.faces[face].surface {
        Surface::Plane { frame } => {
            let up = if dot(frame.z, n) > 0. {
                frame.z[i]
            } else {
                -frame.z[i]
            };
            if up.abs() < SQUARE || square(frame.z) {
                return None;
            }
            up / (1. - up * up).sqrt()
        }
        Surface::Cone {
            frame, semi_angle, ..
        } if square(frame.z) => {
            let from = flatten(axis, frame.origin);
            let (q, m) = (flatten(axis, p), flatten(axis, n));
            let out = (q[0] - from[0]) * m[0] + (q[1] - from[1]) * m[1];
            -semi_angle.tan() * frame.z[i].signum() * out.signum()
        }
        _ => return None,
    };
    let (lo, hi) = solid.span(face, axis);
    Some(Wall {
        face,
        slope,
        lo,
        hi,
    })
}

/// The edges of a wall at a height, going the way that has material on the left.
fn pieces_at(solid: &Solid, w: &Wall, axis: Axis, height: f64) -> Vec<Piece> {
    let i = axis.index();
    let Some((p, n)) = solid.outward(w.face) else {
        return Vec::new();
    };
    let n = flatten(axis, n);
    let edges = solid.part.faces[w.face].loops.iter().flat_map(|l| &l.edges);
    let level = |p: &V3| (p[i] - height).abs() < JOIN;
    edges
        .map(|(e, _)| &solid.part.edges[*e])
        .filter(|e| level(&e.start) && level(&e.end) && e.samples.iter().all(level))
        // The start of the round between two walls may lie as low, but climbs.
        .filter(|e| (e.start[i] - e.end[i]).abs() < 0.01 * norm(sub(e.start, e.end)) + 1e-9)
        .filter_map(|e| {
            let (a, b) = (flatten(axis, e.start), flatten(axis, e.end));
            // An end that is a hair higher or lower is as much further along a leaning flat.
            let settled = |q: P2| match &solid.part.faces[w.face].surface {
                Surface::Plane { frame } => {
                    let across = flatten(axis, frame.z);
                    let off = dot(sub(lift(axis, q, height), frame.origin), frame.z);
                    let by = off / (across[0] * across[0] + across[1] * across[1]);
                    if off.abs() < 1e-9 {
                        q
                    } else {
                        [q[0] - across[0] * by, q[1] - across[1] * by]
                    }
                }
                _ => q,
            };
            let (a, b) = (settled(a), settled(b));
            match (&solid.part.faces[w.face].surface, &e.curve) {
                (Surface::Plane { .. }, _) => {
                    let ahead = (b[1] - a[1]) * n[0] - (b[0] - a[0]) * n[1] > 0.;
                    let line = Piece::line(a, b);
                    (dist(a, b) > JOIN).then(|| if ahead { line } else { line.reversed() })
                }
                (Surface::Cone { frame, .. }, Curve::Circle { .. }) => {
                    let centre = flatten(axis, frame.origin);
                    let q = flatten(axis, p);
                    let ccw = (q[0] - centre[0]) * n[0] + (q[1] - centre[1]) * n[1] > 0.;
                    let bow = Some(Bow { centre, ccw });
                    let arc = |start, end| Piece {
                        start,
                        end,
                        bow,
                        curve: 0,
                    };
                    let middle = flatten(axis, *e.samples.get(e.samples.len() / 2)?);
                    if near(a, b) {
                        return Some(arc(a, b));
                    }
                    [arc(a, b), arc(b, a)]
                        .into_iter()
                        .find(|p| p.distance(middle).0 < JOIN && !p.distance(middle).1)
                }
                _ => None,
            }
        })
        .collect()
}

/// Where two lines cross, as distances along each.
fn crossing(p: P2, d: P2, q: P2, e: P2) -> Option<(f64, f64)> {
    let turn = d[0] * e[1] - d[1] * e[0];
    if turn.abs() < 1e-6 {
        return None;
    }
    let v = [q[0] - p[0], q[1] - p[1]];
    Some((
        (v[0] * e[1] - v[1] * e[0]) / turn,
        (v[0] * d[1] - v[1] * d[0]) / turn,
    ))
}

/// What carries one side on to the next across a gap that a cut has left: straight on, a corner,
/// round the same arc, or a line that touches two arcs of one size. Corners that turn right and
/// left have rounds of the radii given, or are sharp.
fn bridge(a: &Piece, b: &Piece, corner: [Option<f64>; 2]) -> Option<Vec<Piece>> {
    let (d, e) = (a.heading(true), b.heading(false));
    let from = |p: P2, d: P2, t: f64| [p[0] + d[0] * t, p[1] + d[1] * t];
    match (a.bow, b.bow) {
        (None, None) => {
            let gap = dist(a.end, b.start);
            let (far, off) = {
                let v = [b.start[0] - a.end[0], b.start[1] - a.end[1]];
                (v[0] * d[0] + v[1] * d[1], (v[0] * d[1] - v[1] * d[0]).abs())
            };
            if d[0] * e[0] + d[1] * e[1] > 1. - 1e-9 {
                return (far > 0. && off < JOIN && gap > JOIN)
                    .then(|| vec![Piece::line(a.end, b.start)]);
            }
            let (t, s) = crossing(a.end, d, b.start, e)?;
            if t < -JOIN || s > JOIN {
                return None;
            }
            let tip = from(a.end, d, t);
            let turn = d[0] * e[1] - d[1] * e[0];
            if let Some(r) = corner[usize::from(turn > 0.)] {
                // As far from the tip as a round of this size starts.
                let back = r * (turn.abs() / (1. + d[0] * e[0] + d[1] * e[1]));
                let (p, q) = (from(tip, d, -back), from(tip, e, back));
                let side = turn.signum() * r;
                let arc = Piece {
                    start: p,
                    end: q,
                    bow: Some(Bow {
                        centre: [p[0] - d[1] * side, p[1] + d[0] * side],
                        ccw: turn > 0.,
                    }),
                    curve: 0,
                };
                // It may take the end of a side that was already there with it.
                return (back.is_finite() && a.length() + t > back && b.length() - s > back)
                    .then(|| vec![Piece::line(a.end, p), arc, Piece::line(q, b.start)]);
            }
            Some(vec![Piece::line(a.end, tip), Piece::line(tip, b.start)])
        }
        (Some(m), Some(n)) if m.ccw == n.ccw => {
            let (r, s) = (a.radius()?, b.radius()?);
            if (r - s).abs() > JOIN {
                return None;
            }
            let on = |start: P2, end: P2, bow: Bow| Piece {
                start,
                end,
                bow: Some(bow),
                curve: 0,
            };
            let apart = dist(m.centre, n.centre);
            if apart < JOIN {
                return Some(vec![on(a.end, b.start, m)]);
            }
            let way = [0, 1].map(|i| (n.centre[i] - m.centre[i]) / apart);
            let side = if m.ccw { r } else { -r };
            let touch = |c: P2| [c[0] + way[1] * side, c[1] - way[0] * side];
            let (p, q) = (touch(m.centre), touch(n.centre));
            let arcs = [on(a.end, p, m), on(q, b.start, n)];
            // Going on round must not take either past its own other end.
            let whole = |x: &Piece, y: &Piece| x.sweep().abs() + y.sweep().abs() < TAU - 1e-3;
            (whole(a, &arcs[0]) && whole(b, &arcs[1]))
                .then(|| vec![arcs[0], Piece::line(p, q), arcs[1]])
        }
        _ => None,
    }
}

/// Which side each gap in some outlines is after and before.
type Gaps = Vec<(usize, usize)>;

/// Closed outlines from the sides that are left of them, shortest gaps first, and which side each
/// gap is after and before.
fn outlines(mut sides: Vec<Piece>, corner: [Option<f64>; 2]) -> Option<(Vec<Loop>, Gaps)> {
    let open_end = |i: usize, all: &[Piece]| {
        !near(all[i].start, all[i].end) && !all.iter().any(|q| near(q.start, all[i].end))
    };
    let open_start = |i: usize, all: &[Piece]| {
        !near(all[i].start, all[i].end) && !all.iter().any(|q| near(q.end, all[i].start))
    };
    let ends: Vec<usize> = (0..sides.len()).filter(|i| open_end(*i, &sides)).collect();
    let starts: Vec<usize> = (0..sides.len())
        .filter(|i| open_start(*i, &sides))
        .collect();
    if ends.len() != starts.len() {
        return None;
    }
    let mut ways: Vec<(f64, usize, usize, Vec<Piece>)> = Vec::new();
    for &a in &ends {
        for &b in &starts {
            if let Some(w) = bridge(&sides[a], &sides[b], corner) {
                ways.push((w.iter().map(Piece::length).sum(), a, b, w));
            }
        }
    }
    ways.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (mut left, mut into) = (BTreeSet::new(), BTreeSet::new());
    let mut added = Vec::new();
    for (_, a, b, w) in ways {
        if left.contains(&a) || into.contains(&b) {
            continue;
        }
        left.insert(a);
        into.insert(b);
        added.push((a, b, w));
    }
    if left.len() != ends.len() {
        return None;
    }
    let gaps = added.iter().map(|(a, b, _)| (*a, *b)).collect();
    for (a, b, w) in added {
        // A round corner may start before the side's own end.
        if let [first, arc, last] = &w[..]
            && first.bow.is_none()
        {
            sides[a].end = first.end;
            sides[b].start = last.start;
            sides.push(*arc);
        } else {
            sides.extend(w.into_iter().filter(|p| p.length() > JOIN));
        }
    }
    Some((Loop::chain(sides)?, gaps))
}

/// The drafted features along an axis.
struct Found {
    /// The largest first.
    features: Vec<Drafted>,
    /// The faces that they explain.
    faces: BTreeSet<usize>,
    /// The walls on either side of each gap in them, and the feature.
    gaps: Vec<([usize; 2], Drafted)>,
    /// What the body is trimmed to, where its walls are upright for a while.
    band: Option<Loop>,
}

/// A feature as its walls make it.
struct Made {
    drafted: Drafted,
    faces: BTreeSet<usize>,
    /// The walls on either side of each gap.
    gaps: Vec<[usize; 2]>,
    /// A place on each wall, where the feature is widest.
    places: Vec<P2>,
}

impl Made {
    /// Whether these are walls of another feature, whose wide end a cut has taken here.
    fn again(&self, other: &Drafted) -> bool {
        let d = &self.drafted;
        let t = if d.up {
            d.at - other.at
        } else {
            other.at - d.at
        };
        let on = |q: &P2| (other.outline.distance(*q) - other.inset(t)).abs() < JOIN;
        (other.adds, other.up) == (d.adds, d.up)
            && (other.slope - d.slope).abs() < EVEN
            && t > JOIN
            && t < other.height
            && self.places.iter().all(on)
    }
}

/// The features with each that is only the chamfer of another put into it.
fn bevelled(all: Vec<Made>) -> Vec<Made> {
    // A chamfer that is even leans half way between the wall and the end.
    let half = |slope: f64| (slope.atan() / 2. + std::f64::consts::FRAC_PI_4).tan();
    let on = |b: &Made, a: &Drafted| {
        let end = |d: &Drafted| if d.up { d.span().1 } else { d.span().0 };
        let d = &b.drafted;
        (d.adds, d.up, d.edged()) == (a.adds, a.up, false)
            && !a.edged()
            && (end(a) - d.at).abs() < JOIN
            && (half(a.slope) - d.slope).abs() < EVEN * (1. + d.slope * d.slope)
            && b.places
                .iter()
                .all(|q| (a.outline.distance(*q) - a.inset(a.height)).abs() < JOIN)
            && (a
                .moved_in(a.inset(a.height))
                .iter()
                .map(Piece::length)
                .sum::<f64>()
                - d.outline.pieces.iter().map(Piece::length).sum::<f64>())
            .abs()
                < 10. * JOIN
    };
    let mut out: Vec<Made> = Vec::new();
    let mut taken = BTreeSet::new();
    let foot = |b: &Made| all.iter().position(|a| on(b, &a.drafted));
    let feet: Vec<Option<usize>> = all.iter().map(foot).collect();
    for (i, a) in all.iter().enumerate() {
        let mut tops = (0..all.len()).filter(|j| feet[*j] == Some(i));
        let (Some(top), None) = (tops.next(), tops.next()) else {
            continue;
        };
        let mut d = a.drafted.clone();
        let more = all[top].drafted.height;
        d.height = tidy(d.height + more);
        d.bevel = Some(tidy(more * d.slope.hypot(1.)));
        if d.sound() {
            taken.extend([i, top]);
            out.push(Made {
                drafted: d,
                faces: &a.faces | &all[top].faces,
                gaps: a.gaps.clone(),
                places: a.places.clone(),
            });
        }
    }
    let rest = all.into_iter().enumerate();
    out.extend(rest.filter(|(i, _)| !taken.contains(i)).map(|(_, m)| m));
    out
}

/// Whether some faces that would be a turned feature are walls or rounds that drafted features
/// have. `taken` is all that those have, with their flat ends, which others may stand on.
pub(crate) fn explains(solid: &Solid, taken: &BTreeSet<usize>, faces: &BTreeSet<usize>) -> bool {
    let curved = |f: &usize| !matches!(solid.part.faces[*f].surface, Surface::Plane { .. });
    faces.intersection(taken).any(curved)
}

fn drafted(solid: &Solid, axis: Axis, rounded: bool) -> Option<Found> {
    let mut left: Vec<Wall> = (0..solid.part.faces.len())
        .filter_map(|f| wall(solid, f, axis))
        .collect();
    let mut all = Vec::new();
    while let Some(first) = left.first() {
        let slope = first.slope;
        let alike;
        (alike, left) = left
            .into_iter()
            .partition(|w| (w.slope - slope).abs() < EVEN);
        let flat = |w: &Wall| matches!(solid.part.faces[w.face].surface, Surface::Plane { .. });
        // Cones by themselves are turned.
        if alike.iter().any(flat) {
            all.extend(features(solid, axis, &alike, rounded));
        }
    }
    if all.is_empty() {
        return None;
    }
    let faces = all.iter().flat_map(|m| m.faces.clone()).collect();
    let all = bevelled(all);
    let again = |m: &Made| all.iter().any(|o| m.again(&o.drafted));
    let mut kept: Vec<&Made> = all.iter().filter(|m| !again(m)).collect();
    let bulk = |d: &Drafted| d.outline.area() * d.height;
    kept.sort_by(|a, b| {
        let (a, b) = (&a.drafted, &b.drafted);
        let wider = b.outline.area().total_cmp(&a.outline.area());
        wider
            .then(bulk(b).total_cmp(&bulk(a)))
            .then(a.at.total_cmp(&b.at))
    });
    let gaps = kept
        .iter()
        .flat_map(|m| m.gaps.iter().map(|g| (*g, m.drafted.clone())))
        .collect();
    let mut features: Vec<Drafted> = kept.iter().map(|m| m.drafted.clone()).collect();
    let mut faces: BTreeSet<usize> = faces;
    let band = banded(solid, axis, &mut features).map(|(outline, own)| {
        faces.extend(own);
        outline
    });
    Some(Found {
        features,
        faces,
        gaps,
        band,
    })
}

/// A body whose walls come in from an upright band, up, down or both ways, with one ball rolled
/// round all its corners. The rounds of walls and band meet along slanted lines, not level ones, so
/// the walls are carried on to the middle of the band, or its far end, and all is trimmed to it.
fn banded(solid: &Solid, axis: Axis, features: &mut [Drafted]) -> Option<(Loop, BTreeSet<usize>)> {
    let first = features.first().filter(|d| d.adds)?.clone();
    first.rolled?;
    let side = if first.up { 1. } else { -1. };
    let other = features.iter().skip(1).position(|d| {
        d.adds
            && d.up != first.up
            && d.rolled.is_some()
            && (first.at - d.at) * side > -JOIN
            && d.outline.same(&first.outline)
    });
    let other = other.map(|i| i + 1);
    // The upright walls that carry on from it.
    let upright = (0..solid.part.faces.len()).filter(|f| {
        let (lo, hi) = solid.span(*f, axis);
        let near = if first.up { hi } else { lo };
        let level = matches!(solid.part.faces[*f].surface, Surface::Plane { .. });
        solid.stance(*f, axis) == Stance::Wall
            && (!level || (near - first.at).abs() < JOIN)
            && solid.outward(*f).is_some_and(|(p, n)| {
                let (q, n) = (flatten(axis, p), flatten(axis, n));
                let r = match &solid.part.faces[*f].surface {
                    Surface::Cylinder { frame, radius } => {
                        // Its middle is as far from two sides.
                        let c = flatten(axis, frame.origin);
                        let mut sides = first.outline.pieces.iter();
                        let touched = sides.by_ref().filter(|p| {
                            let d = p.heading(false);
                            let left = d[0] * (c[1] - p.start[1]) - d[1] * (c[0] - p.start[0]);
                            (left - radius).abs() < JOIN
                        });
                        return first.outline.contains(c)
                            && touched.count() == 2
                            && (q[0] - c[0]) * n[0] + (q[1] - c[1]) * n[1] > 0.;
                    }
                    Surface::Plane { .. } => JOIN,
                    _ => return false,
                };
                first.outline.pieces.iter().any(|p| {
                    let d = p.heading(false);
                    p.distance(q).0 < r && d[1] * n[0] - d[0] * n[1] > 1. - 1e-9
                })
            })
    });
    let upright: BTreeSet<usize> = upright.collect();
    let flats = upright
        .iter()
        .filter(|f| matches!(solid.part.faces[**f].surface, Surface::Plane { .. }));
    let deep = flats.map(|f| {
        let (lo, hi) = solid.span(*f, axis);
        hi - lo
    });
    let deep = deep.fold(0., f64::max);
    if deep < JOIN {
        return None;
    }
    let end = tidy(first.at - side * deep);
    if let Some(i) = other
        && (features[i].at - end).abs() > JOIN
    {
        return None;
    }
    let mut round = upright
        .iter()
        .filter_map(|f| match &solid.part.faces[*f].surface {
            Surface::Cylinder { radius, .. } => Some(tidy(*radius)),
            _ => None,
        });
    let corner = round.next();
    if round.any(|r| corner.is_some_and(|c| (c - r).abs() > JOIN)) {
        return None;
    }
    let mut band = first.outline.clone();
    if let Some(r) = corner {
        // Each corner is a gap for a round to close.
        let trimmed = Drafted {
            slope: 0.,
            ..first.clone()
        };
        let middles = trimmed.balls(r, 0.).into_iter().map(|c| flatten(axis, c));
        let middles: Vec<P2> = middles.collect();
        let foot = |p: &Piece, c: P2| {
            let d = p.heading(false);
            let t = d[0] * (c[0] - p.start[0]) + d[1] * (c[1] - p.start[1]);
            [p.start[0] + d[0] * t, p.start[1] + d[1] * t]
        };
        let sides = &first.outline.pieces;
        let n = sides.len();
        band.pieces = (0..n)
            .flat_map(|i| {
                let (p, next) = (&sides[i], &sides[(i + 1) % n]);
                let (before, c) = (middles[(i + n - 1) % n], middles[i]);
                let end = foot(p, c);
                let arc = Piece {
                    start: end,
                    end: foot(next, c),
                    bow: Some(Bow {
                        centre: c,
                        ccw: true,
                    }),
                    curve: 0,
                };
                [Piece::line(foot(p, before), end), arc]
            })
            .collect();
    }
    let middle = if other.is_some() {
        tidy(f64::midpoint(first.at, end))
    } else {
        end
    };
    for i in std::iter::once(0).chain(other) {
        let d = &mut features[i];
        let more = (d.at - middle).abs();
        d.outline = Loop {
            pieces: d.moved_in(-d.slope * more),
        };
        d.height = tidy(d.height + more);
        d.at = middle;
        if !d.sound() {
            return None;
        }
    }
    // Walls that lean alike start from the very same outline.
    if let Some(i) = other
        && (features[i].slope - features[0].slope).abs() < EVEN
    {
        features[i].outline = features[0].outline.clone();
        features[i].slope = features[0].slope;
    }
    Some((band, upright))
}

/// The features whose walls lean alike.
fn features(solid: &Solid, axis: Axis, alike: &[Wall], rounded: bool) -> Vec<Made> {
    let mut out = Vec::new();
    let mut heights: Vec<f64> = alike.iter().flat_map(|w| [w.lo, w.hi]).collect();
    heights.sort_by(f64::total_cmp);
    heights.dedup_by(|a, b| (*a - *b).abs() < JOIN);
    for at in heights {
        for up in [true, false] {
            let here: Vec<&Wall> = alike
                .iter()
                .filter(|w| ((if up { w.lo } else { w.hi }) - at).abs() < JOIN)
                .collect();
            let sides: Vec<(usize, Piece)> = here
                .iter()
                .flat_map(|w| {
                    let own = pieces_at(solid, w, axis, at);
                    own.into_iter().map(|p| (w.face, p))
                })
                .collect();
            // Corners that a cut has taken were probably like those that are left.
            let corner = [false, true].map(|ccw| {
                let bent = |(_, p): &&(usize, Piece)| {
                    p.bow.is_some_and(|b| b.ccw == ccw) && !near(p.start, p.end)
                };
                let mut radii = sides.iter().filter(bent).filter_map(|(_, p)| p.radius());
                let first = radii.next();
                first.filter(|r| rounded && radii.all(|o| (o - r).abs() < JOIN))
            });
            let Some((loops, gaps)) = outlines(sides.iter().map(|s| s.1).collect(), corner) else {
                continue;
            };
            for l in loops {
                let mine: BTreeSet<usize> = sides
                    .iter()
                    .filter(|(_, p)| l.distance(p.at(0.5)) < JOIN && l.distance(p.at(0.2)) < JOIN)
                    .map(|(f, _)| *f)
                    .collect();
                let adds = l.area() > 0.;
                let Some(w) = here.iter().find(|w| mine.contains(&w.face)) else {
                    continue;
                };
                // This must be the wide end.
                if ((w.slope > 0.) == up) != adds {
                    continue;
                }
                let far = here
                    .iter()
                    .filter(|w| mine.contains(&w.face))
                    .map(|w| if up { w.hi - at } else { at - w.lo });
                let mut height = far.fold(0., f64::max);
                let mut used = mine.clone();
                let balls = rounds(solid, axis, &mine, at, up, w.slope.abs());
                let mut round = None;
                if let Some((r, end, faces)) = balls {
                    height = (end - at).abs();
                    round = Some(tidy(r));
                    used.extend(faces);
                }
                // What closes the narrow end.
                let end = if up { at + height } else { at - height };
                for f in used.clone() {
                    for n in solid.neighbours(f) {
                        if let Stance::Cap { height, up: faces } = solid.stance(n, axis)
                            && (height - end).abs() < JOIN
                            && faces == (up == adds)
                            && solid.outward(n).is_some()
                        {
                            used.insert(n);
                        }
                    }
                }
                let outline = if adds {
                    l
                } else {
                    Loop {
                        pieces: l.pieces.iter().rev().map(|p| p.reversed()).collect(),
                    }
                };
                let mut drafted = Drafted {
                    adds,
                    axis,
                    at: tidy(at),
                    up,
                    // Between rounded ends, so that nothing is left between this and what meets it.
                    height: tidy((tidy(end) - tidy(at)).abs()),
                    outline,
                    slope: w.slope.abs(),
                    round,
                    bevel: None,
                    rolled: None,
                };
                let mut rolled = false;
                if let Some((r, faces)) = rolled_corners(solid, &drafted) {
                    drafted.rolled = Some(r);
                    used.extend(faces);
                    rolled = true;
                }
                if drafted.sound() {
                    let ends = gaps.iter().filter(|_| !rolled);
                    let ends = ends.map(|(a, b)| [sides[*a].0, sides[*b].0]);
                    let own = sides.iter().filter(|(f, _)| mine.contains(f));
                    out.push(Made {
                        drafted,
                        faces: used,
                        gaps: ends.filter(|[a, _]| mine.contains(a)).collect(),
                        places: own.map(|(_, p)| p.at(0.5)).collect(),
                    });
                }
            }
        }
    }
    out
}

/// The edges between a feature's walls that a ball of one size has rounded, with those balls that
/// are left at its narrow end: the size, and their faces.
fn rolled_corners(solid: &Solid, d: &Drafted) -> Option<(f64, BTreeSet<usize>)> {
    if d.bevel.is_some() || d.outline.pieces.iter().any(|p| p.bow.is_some()) {
        return None;
    }
    let mut size: Option<f64> = None;
    let mut found = BTreeSet::new();
    let surfaces = solid.part.faces.iter().map(|f| &f.surface).enumerate();
    for (f, s) in surfaces.clone() {
        let Surface::Cylinder { frame, radius } = s else {
            continue;
        };
        if frame.z[d.axis.index()].abs() > 1. - SQUARE * SQUARE
            || size.is_some_and(|r| (r - radius).abs() > JOIN)
        {
            continue;
        }
        let ends = [0., d.height].map(|t| d.balls(*radius, t));
        let on = |p: V3| {
            let v = sub(p, frame.origin);
            norm(sub(v, scale(frame.z, dot(v, frame.z)))) < JOIN
        };
        if !ends[0].iter().zip(&ends[1]).any(|(a, b)| on(*a) && on(*b)) {
            continue;
        }
        let out = solid.outward(f).is_some_and(|(p, n)| {
            let v = sub(p, frame.origin);
            (dot(v, n) - dot(v, frame.z) * dot(n, frame.z) > 0.) == d.adds
        });
        if out {
            size = Some(*radius);
            found.insert(f);
        }
    }
    let r = size?;
    if d.round.is_some() {
        let balls = d.balls(r, d.height - r);
        for (f, s) in surfaces {
            if let Surface::Sphere { frame, radius } = s
                && (radius - r).abs() < JOIN
                && balls.iter().any(|b| norm(sub(*b, frame.origin)) < JOIN)
            {
                found.insert(f);
            }
        }
    }
    Some((tidy(r), found))
}

/// The rounds between some walls and the end that they narrow to: their radius, the height of
/// that end, and their faces.
fn rounds(
    solid: &Solid,
    axis: Axis,
    walls: &BTreeSet<usize>,
    at: f64,
    up: bool,
    slope: f64,
) -> Option<(f64, f64, BTreeSet<usize>)> {
    let i = axis.index();
    let d = direction(axis);
    let ball = |f: usize| match &solid.part.faces[f].surface {
        Surface::Cylinder { frame, radius } if dot(frame.z, d).abs() < SQUARE => {
            Some((*radius, frame.origin[i]))
        }
        Surface::Torus { frame, minor, .. } if dot(frame.z, d).abs() > 1. - SQUARE => {
            Some((*minor, frame.origin[i]))
        }
        _ => None,
    };
    let spans = walls.iter().map(|f| solid.span(*f, axis));
    let reach = spans.map(|(lo, hi)| if up { hi - at } else { at - lo });
    let reach = reach.fold(0., f64::max);
    let mut found: Option<(f64, f64)> = None;
    let mut faces = BTreeSet::new();
    let mut next: Vec<usize> = walls.iter().flat_map(|f| solid.neighbours(*f)).collect();
    while let Some(n) = next.pop() {
        let Some((r, middle)) = ball(n).filter(|_| !faces.contains(&n)) else {
            continue;
        };
        let end = if up { middle + r } else { middle - r };
        let (lo, hi) = solid.span(n, axis);
        let reached = if up { hi } else { lo };
        // The walls stop where the round touches them, or a hole would do for one.
        let touches = (middle - at).abs() + r * slope / slope.hypot(1.);
        if (reached - end).abs() > JOIN
            || (end - at) * (if up { 1. } else { -1. }) < r
            || (touches - reach).abs() > JOIN
        {
            continue;
        }
        match found {
            Some((o, e)) if (o - r).abs() > JOIN || (e - end).abs() > JOIN => return None,
            _ => found = Some((r, end)),
        }
        faces.insert(n);
        // A corner's round may be left where its wall is not.
        next.extend(solid.neighbours(n));
    }
    found.map(|(r, end)| (r, end, faces))
}

/// The simplest plan with drafted features in it.
pub fn plan(found: &Recognised, solid: &Solid, checker: &Checker) -> Option<(Block, usize)> {
    let mut best: Option<(Block, usize)> = None;
    for axis in [Axis::Z, Axis::Y, Axis::X] {
        for rounded in [true, false] {
            let Some(own) = drafted(solid, axis, rounded) else {
                continue;
            };
            let Found {
                features, faces, ..
            } = &own;
            let [u, v] = across(axis);
            let whole = features.iter().any(|d| {
                let (lo, hi) = d.outline.bounds();
                d.adds
                    && lo[0] < solid.lo[u] + JOIN
                    && lo[1] < solid.lo[v] + JOIN
                    && hi[0] > solid.hi[u] - JOIN
                    && hi[1] > solid.hi[v] - JOIN
            });
            // Leads may stand out from a moulded body, which is still what the rest is on.
            let whole = whole || features[0].adds && features[0].rolled.is_some();
            let made = if whole {
                as_stock(found, solid, axis, &own, checker)
            } else {
                with_drafted(found, solid, axis, features, faces, checker)
            };
            let made = made.map(|mut b| {
                for c in &mut b.cuts {
                    *c = from_the_end(c, axis, solid).unwrap_or_else(|| c.clone());
                }
                b
            });
            if let Ok(b) = made.and_then(|b| checker.finish(b))
                && !grazes(&b.0, solid)
                && best.as_ref().is_none_or(|o| b.0.cost() < o.0.cost() - 1e-9)
            {
                best = Some(b);
            }
        }
    }
    best
}

/// One feature at some height: its sides as they are, and as they are when read back.
struct Level {
    real: Vec<Piece>,
    read: Vec<Piece>,
}

/// Whether two features run along each other, but not as they are written. Sizes have six decimals,
/// so sides that ought to be one may cross or leave a gap, and what is built from that isn't a
/// solid.
fn grazes(b: &Block, solid: &Solid) -> bool {
    // Far less than the difference that stops a solid from closing.
    const SAME: f64 = 1e-8;
    let prisms = b.solids.iter().chain(&b.cuts);
    let straight = prisms.map(|s| (s.axis, s.lo, s.hi, &s.outline, None));
    let leaning = b.drafted.iter().map(|d| {
        let read = Drafted {
            outline: Loop {
                pieces: written(d.axis, &d.outline),
            },
            slope: tidy(d.slope.atan().to_degrees()).to_radians().tan(),
            ..d.clone()
        };
        let (lo, hi) = d.span();
        (d.axis, lo, hi, &d.outline, Some((d, read)))
    });
    let all: Vec<_> = straight.chain(leaning).collect();
    let at = |i: usize, t: f64| match &all[i].4 {
        Some((d, read)) => {
            let t = if d.up { t - d.at } else { d.at - t }.clamp(0., d.height);
            Level {
                real: d.moved_in(d.inset(t)),
                read: read.moved_in(read.inset(t)),
            }
        }
        None => Level {
            real: all[i].3.pieces.clone(),
            read: written(all[i].0, all[i].3),
        },
    };
    // A hole's depth may be rougher than that, and leave a step in a floor that it shares.
    let floors = b.holes.iter().any(|h| {
        all.iter().any(|(axis, lo, hi, ..)| {
            let way = h.into[axis.index()];
            let deep = h.depth.into_iter().chain(h.counterbore.map(|c| c[1]));
            way.abs() > 1. - 1e-9
                && deep.into_iter().any(|t| {
                    let end = h.at[0][axis.index()] + way * t;
                    let step = (end - lo).abs().min((end - hi).abs());
                    let faces = 0..solid.part.faces.len();
                    let mut flats = faces.map(|f| solid.stance(f, *axis));
                    let real = flats.any(
                        |s| matches!(s, Stance::Cap { height, .. } if (height - end).abs() < JOIN),
                    );
                    step > JOIN && step < 0.01 + JOIN && !real
                })
        })
    });
    // A piece that is put back into a cut from the side ends on the leaning walls there.
    let leans = |p: &Piece| {
        let d = p.heading(false);
        p.bow.is_some() || d[0].abs().min(d[1].abs()) > 1e-9
    };
    let across = |s: &Prism| b.drafted.iter().any(|d| d.axis != s.axis);
    let room = |s: &Prism| {
        let (from, to) = s.outline.bounds();
        (lift(s.axis, from, s.lo), lift(s.axis, to, s.hi))
    };
    let into = |s: &Prism, c: &Prism| {
        let ((a, z), (d, e)) = (room(s), room(c));
        !c.adds && (0..3).all(|k| a[k] < e[k] + JOIN && d[k] < z[k] + JOIN)
    };
    let wedge = b.cuts.iter().enumerate().any(|(i, s)| {
        let opened =
            b.drafted.iter().all(|d| d.rolled.is_none()) || b.cuts[..i].iter().any(|c| into(s, c));
        s.adds && across(s) && opened && s.outline.pieces.iter().any(leans)
    });
    floors
        || wedge
        || (0..all.len()).any(|i| {
            (0..i).any(|j| {
                let (lo, hi) = (all[i].1.max(all[j].1), all[i].2.min(all[j].2));
                all[i].0 == all[j].0
                    && lo < hi + JOIN
                    && [lo, hi].into_iter().any(|t| {
                        let (a, b) = (at(i, t), at(j, t));
                        a.real.iter().any(|p| {
                            let touching = b.real.iter().filter_map(|q| along(p, q));
                            touching.into_iter().any(|(o, across)| {
                                let off = |l: &Level| off(&l.read, o, across);
                                (off(&a) - off(&b)).abs() > SAME
                            })
                        })
                    })
            })
        })
}

/// How far the nearest of the sides that run along at a place is from it, one way across.
fn off(sides: &[Piece], o: P2, across: P2) -> f64 {
    let even = |p: &&Piece| {
        let d = match p.bow {
            Some(b) => [b.centre[1] - o[1], o[0] - b.centre[0]],
            None => p.heading(false),
        };
        (d[0] * across[0] + d[1] * across[1]).abs() < 1e-3 * d[0].hypot(d[1])
    };
    let near = |a: &&Piece, b: &&Piece| a.distance(o).0.total_cmp(&b.distance(o).0);
    let Some(p) = sides.iter().filter(even).min_by(near) else {
        return f64::INFINITY;
    };
    let foot = match (p.bow, p.radius()) {
        (Some(b), Some(r)) => {
            let v = [o[0] - b.centre[0], o[1] - b.centre[1]];
            let l = v[0].hypot(v[1]).max(1e-12);
            [0, 1].map(|i| b.centre[i] + v[i] / l * r)
        }
        _ => {
            let d = p.heading(false);
            let t = (o[0] - p.start[0]) * d[0] + (o[1] - p.start[1]) * d[1];
            [0, 1].map(|i| p.start[i] + d[i] * t)
        }
    };
    (foot[0] - o[0]) * across[0] + (foot[1] - o[1]) * across[1]
}

/// A plain box that is cut from the side, but opens through an end of the body as well, cut from
/// that end.
fn from_the_end(c: &Prism, axis: Axis, solid: &Solid) -> Option<Prism> {
    let square = matches!(c.outline.named(), Some(Named::Rect { corner, turn, .. })
        if corner < JOIN && turn == 0.);
    if c.adds || c.axis == axis || !c.voids.is_empty() || !square {
        return None;
    }
    let (from, to) = c.outline.bounds();
    let (lo, hi) = (lift(c.axis, from, c.lo), lift(c.axis, to, c.hi));
    let i = axis.index();
    if lo[i] > solid.lo[i] + JOIN && hi[i] < solid.hi[i] - JOIN {
        return None;
    }
    let ([a, b], [d, e]) = (flatten(axis, lo), flatten(axis, hi));
    let corners = [[a, b], [d, b], [d, e], [a, e], [a, b]];
    let outline = Loop {
        pieces: corners
            .windows(2)
            .map(|w| Piece::line(w[0], w[1]))
            .collect(),
    };
    Some(Prism {
        adds: false,
        axis,
        lo: tidy(lo[i].max(solid.lo[i])),
        hi: tidy(hi[i].min(solid.hi[i])),
        voids: Vec::new(),
        named: outline.named(),
        outline,
    })
}

/// Where two sides run along each other, or touch without crossing, and the way across them.
fn along(a: &Piece, b: &Piece) -> Option<(P2, P2)> {
    const NEAR: f64 = 3e-6;
    let places = |p: &Piece, q: &Piece| {
        let mut out = vec![p.start, p.at(0.5), p.end];
        // Where a round side is nearest to a straight one, or to another round one.
        if let (Some(m), Some(r)) = (p.bow, p.radius()) {
            let way = match q.bow {
                Some(n) => [n.centre[0] - m.centre[0], n.centre[1] - m.centre[1]],
                None => {
                    let d = q.heading(false);
                    [-d[1], d[0]]
                }
            };
            let l = way[0].hypot(way[1]);
            if l > JOIN {
                out.extend([r, -r].map(|r| [0, 1].map(|i| m.centre[i] + way[i] / l * r)));
            }
        }
        out
    };
    let level = |p: &Piece, o: P2| {
        let d = match p.bow {
            Some(b) => [b.centre[1] - o[1], o[0] - b.centre[0]],
            None => p.heading(false),
        };
        let l = d[0].hypot(d[1]).max(1e-12);
        d.map(|v| v / l)
    };
    places(a, b).into_iter().chain(places(b, a)).find_map(|o| {
        let (d, e) = (level(a, o), level(b, o));
        let close = a.distance(o).0 < NEAR && b.distance(o).0 < NEAR;
        let even = (d[0] * e[1] - d[1] * e[0]).abs() < 1e-4;
        (close && even).then_some((o, [-d[1], d[0]]))
    })
}

/// A flat face that a drafted wall ends on, along the axis.
struct End {
    face: usize,
    side: Piece,
    lo: f64,
    hi: f64,
}

/// The flat faces on either side of a gap, or the one right across it, which `beside` are the drafted walls before and after.
fn wall_ends(
    solid: &Solid,
    axis: Axis,
    beside: [usize; 2],
    drafted: &BTreeSet<usize>,
    rest: &BTreeSet<usize>,
) -> Option<[End; 2]> {
    let end = |f: usize| {
        let next = solid.neighbours(f);
        let face = next.into_iter().find(|n| {
            rest.contains(n)
                && matches!(solid.part.faces[*n].surface, Surface::Plane { .. })
                && solid.stance(*n, axis) == Stance::Wall
                && solid.neighbours(*n).intersection(drafted).count() > 1
        })?;
        let w = solid.unroll(face, axis, &BTreeSet::new(), Stock::Profile)?;
        let [side] = w.cross((w.lo + w.hi) / 2.)?[..] else {
            return None;
        };
        let (lo, hi) = (w.lo, w.hi);
        Some(End { face, side, lo, hi })
    };
    let (a, b) = (end(beside[0])?, end(beside[1])?);
    ((a.lo - b.lo).abs() < JOIN && (a.hi - b.hi).abs() < JOIN).then_some([a, b])
}

/// What fills a pocket beyond a flat across its corner. It goes into the wall behind, but not
/// through it: `body` is what the pocket is in.
fn filled(pocket: &Drafted, body: &Drafted, flat: &Piece) -> Option<Prism> {
    let ends = [pocket.span().0, pocket.span().1];
    let come_in = ends.map(|t| {
        let t = if body.up { t - body.at } else { body.at - t };
        body.inset(t.clamp(0., body.height))
    });
    let (at, d) = (flat.start, flat.heading(false));
    // The filling is on the left, where the material is.
    let side = |p: P2| d[0] * (p[1] - at[1]) - d[1] * (p[0] - at[0]);
    let behind = pocket.outline.pieces.iter().flat_map(|p| {
        let places = (0..=16).map(|k| p.at(f64::from(k) / 16.));
        places.filter(|q| side(*q) > 0.)
    });
    let wall = behind.map(|q| body.outline.distance(q));
    let wall = wall.fold(f64::INFINITY, f64::min) - come_in[0].max(come_in[1]);
    if !wall.is_finite() || wall < 10. * JOIN {
        return None;
    }
    let out = grown(&pocket.outline, wall / 2.)?;
    // Where the outline crosses the flat, a piece at a time.
    let mut kept = Vec::new();
    for p in &out.pieces {
        const PARTS: u32 = 64;
        let share = |k: u32| f64::from(k) / f64::from(PARTS);
        let mut from = (side(p.at(0.)) > 0.).then_some(0.);
        for k in 0..PARTS {
            let (mut a, mut b) = (share(k), share(k + 1));
            let before = side(p.at(a)) > 0.;
            if before == (side(p.at(b)) > 0.) {
                continue;
            }
            for _ in 0..60 {
                let m = f64::midpoint(a, b);
                if (side(p.at(m)) > 0.) == before {
                    a = m;
                } else {
                    b = m;
                }
            }
            match from.take() {
                Some(f) => kept.push(part_of(p, f, a)),
                None => from = Some(b),
            }
        }
        if let Some(f) = from {
            kept.push(part_of(p, f, 1.));
        }
    }
    kept.retain(|p| p.length() > JOIN);
    let ends: Vec<P2> = {
        let last = |p: &&Piece| !kept.iter().any(|q| near(q.start, p.end));
        let first = |p: &&Piece| !kept.iter().any(|q| near(q.end, p.start));
        let (a, b) = (kept.iter().filter(last), kept.iter().filter(first));
        a.map(|p| p.end).chain(b.map(|p| p.start)).collect()
    };
    let [from, to] = ends[..] else {
        return None;
    };
    kept.push(Piece::line(from, to));
    let [outline] = &Loop::chain(kept)?[..] else {
        return None;
    };
    let (lo, hi) = pocket.span();
    (outline.area() > 0.).then(|| Prism {
        adds: true,
        axis: pocket.axis,
        lo,
        hi,
        voids: Vec::new(),
        named: outline.named(),
        outline: outline.clone(),
    })
}

/// A share of a piece.
fn part_of(p: &Piece, from: f64, to: f64) -> Piece {
    Piece {
        start: p.at(from),
        end: p.at(to),
        ..*p
    }
}

/// An outline moved outwards, if it has no sharp corners.
fn grown(l: &Loop, by: f64) -> Option<Loop> {
    let moved = |p: &Piece| {
        let place = |at_end: bool| {
            let (q, d) = (if at_end { p.end } else { p.start }, p.heading(at_end));
            [q[0] + d[1] * by, q[1] - d[0] * by]
        };
        let hollow = p.bow.is_some_and(|b| !b.ccw);
        (!hollow || p.radius()? > by + JOIN).then(|| Piece {
            start: place(false),
            end: place(true),
            ..*p
        })
    };
    let pieces: Vec<Piece> = l.pieces.iter().map(moved).collect::<Option<_>>()?;
    let nexts = pieces.iter().cycle().skip(1);
    let joined = pieces.iter().zip(nexts).all(|(a, b)| near(a.end, b.start));
    joined.then_some(Loop { pieces })
}

/// The cut that leaves a gap in a wall with a drafted face on each side.
fn gap(solid: &Solid, axis: Axis, ends: &[End; 2]) -> Option<Prism> {
    let (a, b) = (ends[0].side, ends[1].side);
    let (from, to) = (flatten(axis, solid.lo), flatten(axis, solid.hi));
    let (from, to) = (from.map(|v| v - 1.), to.map(|v| v + 1.));
    // One of them goes in and the other out.
    let mut best = None;
    for (into, out) in [(a, b), (b, a)] {
        let (d, e) = (into.heading(true), out.heading(false));
        let tip = crossing(into.end, d, out.start, e)
            .filter(|(t, s)| *t > JOIN && *s < -JOIN)
            .map(|(t, _)| [into.end[0] + d[0] * t, into.end[1] + d[1] * t]);
        let inner = match tip {
            Some(tip) => vec![Piece::line(into.end, tip), Piece::line(tip, out.start)],
            None => vec![Piece::line(into.end, out.start)],
        };
        let run = [vec![into], inner, vec![out]].concat();
        // Where a square corner is taken, all beyond it is.
        let level = |p: &Piece| p.heading(true).iter().any(|v| v.abs() < SQUARE);
        let run = match tip {
            Some(tip) if level(&into) && level(&out) => {
                let ways = [0, 1].map(|i| into.start[i] + out.end[i] - 2. * tip[i]);
                let far = [0, 1].map(|i| if ways[i] > 0. { to[i] } else { from[i] });
                let other = if (into.start[0] - tip[0]).abs() < JOIN {
                    [[tip[0], far[1]], [far[0], tip[1]]]
                } else {
                    [[far[0], tip[1]], [tip[0], far[1]]]
                };
                let corners = [other[0], tip, other[1], far, other[0]];
                corners
                    .windows(2)
                    .map(|w| Piece::line(w[0], w[1]))
                    .collect()
            }
            _ => run,
        };
        if let Some(loops) = Loop::chain_open(run, from, to)
            && let [l] = &loops[..]
            && l.area() < 0.
            && best.as_ref().is_none_or(|o: &Loop| l.area() > o.area())
        {
            best = Some(l.clone());
        }
    }
    let outline = Loop {
        pieces: best?.pieces.iter().rev().map(|p| p.reversed()).collect(),
    };
    Some(Prism {
        adds: false,
        axis,
        lo: tidy(ends[0].lo),
        hi: tidy(ends[0].hi),
        voids: Vec::new(),
        named: outline.named(),
        outline,
    })
}

/// A plan whose body is itself drafted, and the rest is cut from it or stands on it.
fn as_stock(
    found: &Recognised,
    solid: &Solid,
    axis: Axis,
    own: &Found,
    checker: &Checker,
) -> Result<Block, String> {
    let Found {
        features,
        faces,
        gaps,
        band,
    } = own;
    let count = solid.part.faces.len();
    // Whatever is level with an end of a feature is part of that end.
    let ends: Vec<f64> = features
        .iter()
        .flat_map(|d| [d.span().0, d.span().1])
        // Where walls come in both ways from one place, there is no end.
        .filter(|e| {
            let starts = |up| {
                let mut all = features.iter();
                all.any(|d| d.adds && d.up == up && d.rolled.is_some() && (d.at - e).abs() < JOIN)
            };
            !(starts(true) && starts(false))
        })
        .collect();
    let level = |f: &usize| {
        matches!(solid.stance(*f, axis), Stance::Cap { height, .. }
            if ends.iter().any(|e| (e - height).abs() < JOIN))
    };
    let mut claimed = BTreeSet::new();
    let mut holes = Vec::new();
    for h in &found.holes {
        if h.faces.iter().all(|f| !faces.contains(f) || level(f))
            && let Some(d) = drilled(h, solid)
        {
            claimed.extend(h.faces.iter().copied());
            holes.push(d);
        }
    }
    claim_steps(solid, &mut claimed);
    let mut own = faces.clone();
    own.extend((0..count).filter(level));
    let mut round = Vec::new();
    let before = &claimed | &own;
    for (t, faces) in turned(solid, &before) {
        if explains(solid, &before, &faces) {
            continue;
        }
        claimed.extend(faces);
        // Its flat ends are its own, like those of a feature.
        if t.axis == axis {
            let flat = t.outline.pieces.iter().filter(|p| p.bow.is_none());
            let flat = flat.filter(|p| (p.start[1] - p.end[1]).abs() < JOIN);
            for h in flat.map(|p| p.start[1]) {
                own.extend((0..count).filter(|f| {
                    matches!(solid.stance(*f, axis), Stance::Cap { height, .. }
                        if (height - h).abs() < JOIN)
                }));
            }
        }
        round.push(t);
    }
    let mut rest: BTreeSet<usize> = (0..count)
        .filter(|f| !claimed.contains(f) && !own.contains(f))
        .collect();
    let mut block = Block::empty(solid);
    block.drafted.clone_from(features);
    block
        .trims
        .extend(band.clone().map(|outline| Trim::Outline { axis, outline }));
    block.turned = round;
    for (beside, d) in gaps {
        let Some(ends) = wall_ends(solid, axis, *beside, faces, &rest) else {
            continue;
        };
        let across = ends[0].side.heading(true);
        let (a, b) = (ends[0].side.start, ends[1].side.start);
        let level = |p: P2| (across[0] * (p[1] - a[1]) - across[1] * (p[0] - a[0])).abs() < JOIN;
        let made = if level(b) && level(ends[1].side.end) {
            let body = features.iter().find(|o| o.adds);
            body.filter(|_| !d.adds)
                .and_then(|b| filled(d, b, &ends[0].side))
        } else {
            gap(solid, axis, &ends)
        };
        if let Some(made) = made {
            rest = &rest - &ends.map(|e| e.face).into();
            block.cuts.push(made);
        }
    }
    side_openings(
        found,
        solid,
        None,
        &rest,
        &claimed,
        (solid.lo, solid.hi),
        &holes,
        checker,
        &mut block,
    )?;
    Ok(block)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn boss(corners: &[P2], slope: f64, height: f64, round: Option<f64>) -> Drafted {
        let nexts = corners.iter().cycle().skip(1);
        let pieces = corners.iter().zip(nexts).map(|(a, b)| Piece::line(*a, *b));
        Drafted {
            adds: true,
            axis: Axis::Z,
            at: 0.,
            up: true,
            height,
            outline: Loop {
                pieces: pieces.collect(),
            },
            slope,
            round,
            bevel: None,
            rolled: None,
        }
    }

    #[test]
    fn walls_come_in_evenly_and_the_round_meets_them_smoothly() {
        let square = [[0., 0.], [20., 0.], [20., 20.], [0., 20.]];
        let d = boss(&square, 0.1, 10., Some(2.));
        assert!((d.inset(5.) - 0.5).abs() < 1e-12);
        let touch = 8. + 2. * 0.1 / 0.1_f64.hypot(1.);
        assert!((d.inset(touch - 1e-9) - d.inset(touch + 1e-9)).abs() < 1e-8);
        assert!(d.holds([0.6, 10., 5.]) && !d.holds([0.4, 10., 5.]));
        assert!(!d.holds([10., 10., 10.1]) && !d.holds([10., 10., -0.1]));
    }

    #[test]
    fn a_chamfer_is_as_long_on_the_wall_as_on_the_end() {
        let square = [[0., 0.], [20., 0.], [20., 20.], [0., 20.]];
        let mut d = boss(&square, 0.1, 10., None);
        d.bevel = Some(1.5);
        assert!((d.inset(10.) - (1. + 1.5)).abs() < 1e-12);
        let foot = 10. - 1.5 / 0.1_f64.hypot(1.);
        assert!((d.inset(foot) - 0.1 * foot).abs() < 1e-12);
        let along = (10. - foot).hypot(0.1 * (10. - foot));
        assert!((along - 1.5).abs() < 1e-12);
    }

    #[test]
    fn a_shared_side_must_be_one_as_it_is_written() {
        let rect = |x: f64, w: f64| {
            boss(
                &[[x, 0.], [x + w, 0.], [x + w, 5.], [x, 5.]],
                0.05,
                4.,
                None,
            )
        };
        let apart = |w: f64| {
            let (a, b) = (rect(-w, w), rect(0., w));
            let (_, across) = along(&a.outline.pieces[1], &b.outline.pieces[3]).unwrap();
            let read = |d: &Drafted| off(&written(d.axis, &d.outline), [0., 2.5], across);
            (read(&a) - read(&b)).abs()
        };
        assert!(apart(10.818506) < 1e-9);
        assert!(apart(10.8185066) > 1e-7);
    }

    #[test]
    fn an_inward_corner_carries_on_until_its_sides_meet() {
        let ell = [
            [0., 0.],
            [20., 0.],
            [20., 8.],
            [8., 8.],
            [8., 20.],
            [0., 20.],
        ];
        let d = boss(&ell, 0.1, 10., None);
        assert!(d.sound());
        // Beside the corner, further from it than the walls have come in.
        assert!(!d.holds([7.05, 7.05, 10. - 1e-9]));
        assert!(d.holds([6.95, 6.95, 10. - 1e-9]));
    }

    #[test]
    fn a_neck_that_closes_on_the_way_is_refused() {
        let neck = |w: f64| {
            let (a, b) = (10. - w, 10. + w);
            [
                [0., 0.],
                [20., 0.],
                [20., 8.],
                [b, 9.],
                [b, 11.],
                [20., 12.],
                [20., 20.],
                [0., 20.],
                [0., 12.],
                [a, 11.],
                [a, 9.],
                [0., 8.],
            ]
        };
        assert!(boss(&neck(1.5), 0.1, 10., None).sound());
        assert!(!boss(&neck(0.9), 0.1, 10., None).sound());
    }

    #[test]
    fn sides_go_on_round_a_corner_that_a_cut_has_taken() {
        let sides = vec![
            Piece::line([0., 0.], [20., 0.]),
            Piece::line([20., 0.], [20., 6.]),
            Piece::line([14., 20.], [0., 20.]),
            Piece::line([0., 20.], [0., 0.]),
        ];
        let (sharp, gaps) = outlines(sides.clone(), [None, None]).unwrap();
        assert_eq!((sharp.len(), gaps), (1, vec![(1, 2)]));
        assert!((sharp[0].area() - 400.).abs() < 1e-9);
        let (round, _) = outlines(sides, [None, Some(3.)]).unwrap();
        let taken = 9. * (1. - std::f64::consts::FRAC_PI_4);
        assert!((round[0].area() - 400. + taken).abs() < 1e-9);
    }
}
