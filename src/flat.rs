//! Flat outlines of lines and arcs.

use crate::plan::tidy;
use crate::profile::{JOIN, P2};
use serde::Serialize;
use std::collections::BTreeSet;

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Bow {
    pub centre: P2,
    /// Counterclockwise from start to end.
    pub ccw: bool,
}

/// A line, or an arc. An arc that ends where it starts is a whole circle.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Piece {
    pub start: P2,
    pub end: P2,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bow: Option<Bow>,
    /// Which free-form curve this short line stands for a part of, or 0.
    #[serde(skip_serializing_if = "is_none")]
    pub curve: u32,
}

#[allow(clippy::trivially_copy_pass_by_ref)]
fn is_none(curve: &u32) -> bool {
    *curve == 0
}

pub fn dist(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

pub fn near(a: P2, b: P2) -> bool {
    // Most are far apart along one of the axes, which is quicker to see.
    let far = |i: usize| (a[i] - b[i]).abs() > 1.01 * JOIN;
    !far(0) && !far(1) && dist(a, b) < JOIN
}

/// A box that a piece is in, with an arc's whole circle.
fn wide_box(p: &Piece) -> (P2, P2) {
    let mut lo = [0, 1].map(|i| p.start[i].min(p.end[i]));
    let mut hi = [0, 1].map(|i| p.start[i].max(p.end[i]));
    if let (Some(b), Some(r)) = (p.bow, p.radius()) {
        lo = [0, 1].map(|i| lo[i].min(b.centre[i] - r));
        hi = [0, 1].map(|i| hi[i].max(b.centre[i] + r));
    }
    (lo, hi)
}

/// Whether two boxes are further apart than this for sure, however their corners were rounded.
fn boxes_apart(a: &(P2, P2), b: &(P2, P2), by: f64) -> bool {
    let room = |k: usize| {
        let size = a.0[k].abs() + a.1[k].abs() + b.0[k].abs() + b.1[k].abs();
        by + 1e-9 * (1. + size)
    };
    (0..2).any(|k| a.0[k] > b.1[k] + room(k) || b.0[k] > a.1[k] + room(k))
}

fn angle(c: P2, p: P2) -> f64 {
    (p[1] - c[1]).atan2(p[0] - c[0])
}

impl Piece {
    pub fn line(start: P2, end: P2) -> Self {
        Piece {
            start,
            end,
            bow: None,
            curve: 0,
        }
    }

    pub fn radius(&self) -> Option<f64> {
        self.bow.map(|b| dist(b.centre, self.start))
    }

    /// Signed angle from start to end: positive when counterclockwise.
    pub fn sweep(&self) -> f64 {
        let Some(b) = self.bow else { return 0. };
        let full = std::f64::consts::TAU;
        if near(self.start, self.end) {
            return if b.ccw { full } else { -full };
        }
        let turn = (angle(b.centre, self.end) - angle(b.centre, self.start)).rem_euclid(full);
        if b.ccw { turn } else { turn - full }
    }

    pub fn length(&self) -> f64 {
        match self.radius() {
            Some(r) => r * self.sweep().abs(),
            None => dist(self.start, self.end),
        }
    }

    /// The point a share of the way along, from 0 to 1.
    pub fn at(&self, share: f64) -> P2 {
        match (self.bow, self.radius()) {
            (Some(b), Some(r)) => {
                let a = angle(b.centre, self.start) + self.sweep() * share;
                [b.centre[0] + r * a.cos(), b.centre[1] + r * a.sin()]
            }
            _ => [0, 1].map(|i| self.start[i] + (self.end[i] - self.start[i]) * share),
        }
    }

    pub fn reversed(self) -> Self {
        Piece {
            start: self.end,
            end: self.start,
            bow: self.bow.map(|b| Bow { ccw: !b.ccw, ..b }),
            curve: self.curve,
        }
    }

    /// The way that it goes at its start or its end.
    pub(crate) fn heading(&self, at_end: bool) -> P2 {
        self.way(if at_end { self.end } else { self.start })
    }

    /// Whether the two cross, or come close enough together to count as touching.
    pub(crate) fn meets(&self, o: &Piece) -> bool {
        pieces_close_2d(self, o, JOIN)
    }

    /// The way that it goes a share of the way along.
    pub(crate) fn heading_at(&self, share: f64) -> P2 {
        self.way(self.at(share))
    }

    fn way(&self, p: P2) -> P2 {
        let d = match self.bow {
            Some(b) if b.ccw => [b.centre[1] - p[1], p[0] - b.centre[0]],
            Some(b) => [p[1] - b.centre[1], b.centre[0] - p[0]],
            None => [self.end[0] - self.start[0], self.end[1] - self.start[1]],
        };
        let l = d[0].hypot(d[1]);
        d.map(|v| v / l)
    }

    /// Distance to the piece, and whether the nearest point is one of its ends.
    pub fn distance(&self, p: P2) -> (f64, bool) {
        let ends = dist(p, self.start).min(dist(p, self.end));
        match (self.bow, self.radius()) {
            (Some(b), Some(r)) => {
                let sweep = self.sweep();
                let mut turn = (angle(b.centre, p) - angle(b.centre, self.start))
                    .rem_euclid(std::f64::consts::TAU);
                if sweep < 0. {
                    turn = std::f64::consts::TAU - turn;
                }
                if turn <= sweep.abs() {
                    ((dist(b.centre, p) - r).abs(), false)
                } else {
                    (ends, true)
                }
            }
            _ => {
                let d = [self.end[0] - self.start[0], self.end[1] - self.start[1]];
                let l2 = d[0] * d[0] + d[1] * d[1];
                let s = ((p[0] - self.start[0]) * d[0] + (p[1] - self.start[1]) * d[1]) / l2;
                if (0. ..=1.).contains(&s) {
                    (dist(p, self.at(s)), false)
                } else {
                    (ends, true)
                }
            }
        }
    }

    pub fn same(&self, o: &Piece) -> bool {
        let ends = (near(self.start, o.start) && near(self.end, o.end))
            || (near(self.start, o.end) && near(self.end, o.start));
        match (self.bow, o.bow) {
            (None, None) => ends,
            (Some(a), Some(b)) if near(self.start, self.end) && near(o.start, o.end) => {
                near(a.centre, b.centre)
                    && (dist(a.centre, self.start) - dist(b.centre, o.start)).abs() < JOIN
            }
            (Some(_), Some(_)) => ends && near(self.at(0.5), o.at(0.5)),
            _ => false,
        }
    }

    /// Whether this line's successor runs straight back along it. A sliver as thin as `JOIN` can be
    /// real, so the two must lie on each other to rounding.
    fn folds_back(&self, next: &Piece) -> bool {
        const SAME: f64 = 1e-6;
        if self.bow.is_some() || next.bow.is_some() || self.curve != 0 || next.curve != 0 {
            return false;
        }
        let (a, b) = (self.heading(true), next.heading(false));
        let (short, long) = if self.length() < next.length() {
            (self.start, next)
        } else {
            (next.end, self)
        };
        a[0] * b[0] + a[1] * b[1] < 0. && long.distance(short).0 < SAME
    }

    /// Whether the next piece turns right back from this one's end, as two circles do that touch,
    /// but the two also meet a little further on. A line that touches a circle is left alone,
    /// since rounding moves its end onto the circle.
    fn crosses_at_cusp(&self, next: &Piece) -> bool {
        /// PartUp takes places this close for one.
        const SAME: f64 = 1e-7;
        let (a, b) = (self.heading(true), next.heading(false));
        a[0] * b[0] + a[1] * b[1] < -0.999
            && self.bow.is_some()
            && next.bow.is_some()
            && crossings(self, next, SAME)
                .iter()
                .any(|p| dist(*p, self.end) > SAME && dist(*p, next.start) > SAME)
    }

    /// How far along the piece its nearest point to another is, from 0 to 1.
    fn share(&self, p: P2) -> f64 {
        let Some(b) = self.bow else {
            let d = [self.end[0] - self.start[0], self.end[1] - self.start[1]];
            let l2 = (d[0] * d[0] + d[1] * d[1]).max(1e-24);
            let s = ((p[0] - self.start[0]) * d[0] + (p[1] - self.start[1]) * d[1]) / l2;
            return s.clamp(0., 1.);
        };
        let full = std::f64::consts::TAU;
        let sweep = self.sweep();
        let turn = (angle(b.centre, p) - angle(b.centre, self.start)) * sweep.signum();
        let turn = turn.rem_euclid(full);
        if turn <= sweep.abs() {
            turn / sweep.abs()
        } else if turn - sweep.abs() < full - turn {
            1.
        } else {
            0.
        }
    }

    /// Both, as one, when the second carries straight on from the first.
    fn joined(&self, o: &Piece) -> Option<Piece> {
        if self.curve != 0 || o.curve != 0 {
            return None;
        }
        match (self.bow, o.bow) {
            (None, None) => {
                let straight = Piece::line(self.start, o.end);
                let (off, beyond) = straight.distance(self.end);
                (off < JOIN && !beyond && dist(self.start, o.end) > JOIN).then_some(straight)
            }
            (Some(a), Some(b)) => (a.ccw == b.ccw
                && near(a.centre, b.centre)
                && (self.radius()? - o.radius()?).abs() < JOIN)
                .then_some(Piece {
                    end: o.end,
                    ..*self
                }),
            _ => None,
        }
    }
}

/// Places are written to six decimals, so two parts of a sketch closer than this may touch once
/// they are written. Two that are one last decimal apart stay apart.
const ROUNDED: f64 = 9e-7;

/// Every place where two pieces meet or come within `ROUNDED` of each other, but only one of each
/// stretch where they stay close.
fn meetings(a: &Piece, b: &Piece) -> Vec<P2> {
    let on = |p: &P2| a.distance(*p).0 <= ROUNDED && b.distance(*p).0 <= ROUNDED;
    let ends = [a.start, a.end, b.start, b.end];
    let mut out: Vec<P2> = ends.into_iter().filter(on).collect();
    out.extend(crossings(a, b, ROUNDED));
    out
}

/// Where two pieces cross, or where they come closest if that is within a distance.
fn crossings(a: &Piece, b: &Piece, near: f64) -> Vec<P2> {
    let mut out = Vec::new();
    let mut add = |p: P2| {
        if a.distance(p).0 <= near && b.distance(p).0 <= near {
            out.push(p);
        }
    };
    let unit = |d: P2| {
        let l = d[0].hypot(d[1]).max(1e-12);
        [d[0] / l, d[1] / l]
    };
    match (a.bow.zip(a.radius()), b.bow.zip(b.radius())) {
        (None, None) => {
            let (c, d) = (
                cross2(a.start, a.end, b.start),
                cross2(a.start, a.end, b.end),
            );
            if c * d < 0. {
                add(b.at(c / (c - d)));
            }
        }
        (Some((bow, r)), None) | (None, Some((bow, r))) => {
            let line = if a.bow.is_none() { a } else { b };
            let d = unit([line.end[0] - line.start[0], line.end[1] - line.start[1]]);
            let to = [bow.centre[0] - line.start[0], bow.centre[1] - line.start[1]];
            let t = to[0] * d[0] + to[1] * d[1];
            let foot = [line.start[0] + d[0] * t, line.start[1] + d[1] * t];
            let h = dist(foot, bow.centre);
            if h > r {
                // The nearest to the line that the arc comes, if it only touches.
                let n = unit([foot[0] - bow.centre[0], foot[1] - bow.centre[1]]);
                add([bow.centre[0] + n[0] * r, bow.centre[1] + n[1] * r]);
            } else {
                let half = (r * r - h * h).sqrt();
                for s in [half, -half] {
                    add([foot[0] + d[0] * s, foot[1] + d[1] * s]);
                }
            }
        }
        (Some((p, r)), Some((q, s))) => {
            let d = dist(p.centre, q.centre);
            if d > JOIN {
                let u = unit([q.centre[0] - p.centre[0], q.centre[1] - p.centre[1]]);
                let x = (d * d + r * r - s * s) / (2. * d);
                let x = x.clamp(-r, r);
                // Circles this close to touching meet in one place, as PartUp has it. Rounding
                // alone would put two crossings some way apart.
                let touch = (d - r - s).abs().min((d - (r - s).abs()).abs()) < 1e-7;
                let h = if touch {
                    0.
                } else {
                    (r * r - x * x).max(0.).sqrt()
                };
                for h in [h, -h] {
                    add([
                        p.centre[0] + x * u[0] - h * u[1],
                        p.centre[1] + x * u[1] + h * u[0],
                    ]);
                }
            }
        }
    }
    out
}

/// Whether two headings lie along one line, the same way or opposite ways. A post that touches a
/// wall to within rounding `g` meets it at an angle of about `(2g / r).sqrt()`, so this can't be
/// much tighter.
fn in_line(a: P2, b: P2) -> bool {
    (a[0] * b[0] + a[1] * b[1]).abs() > 1. - 1e-6
}

/// Whether outlines only brush past each other at a point where more than one of them passes,
/// as a round post does that touches the inside of a wall, rather than meet at a corner.
fn brush(pieces: &[Piece], at: P2) -> bool {
    let mut ways = pieces.iter().flat_map(|p| {
        let end = near(p.end, at).then(|| p.heading(true));
        let start = near(p.start, at).then(|| p.heading(false));
        end.into_iter().chain(start)
    });
    ways.next().is_some_and(|a| ways.all(|b| in_line(a, b)))
}

/// An outline that leaves a point where others brush past it and comes back there without
/// meeting any more of them. Which way each piece runs at the point can't say which belong
/// together, since a post on a wall and two thin tips that touch look the same there.
fn whole_outline(loose: &[Piece]) -> Option<Vec<usize>> {
    // In order of where they start, so that what starts at a point is quick to find.
    let mut order: Vec<usize> = (0..loose.len()).collect();
    order.sort_by(|a, b| loose[*a].start[0].total_cmp(&loose[*b].start[0]));
    let ways = |at: P2| {
        let from = order.partition_point(|i| loose[*i].start[0] < at[0] - JOIN);
        order[from..]
            .iter()
            .copied()
            .take_while(move |i| loose[*i].start[0] <= at[0] + JOIN)
            .filter(move |i| near(loose[*i].start, at))
    };
    (0..loose.len()).find_map(|first| {
        let from = loose[first].start;
        ways(from).nth(1)?;
        let mut path = vec![first];
        let mut tip = loose[first].end;
        while !near(tip, from) {
            let mut on = ways(tip);
            let next = on.next()?;
            if on.next().is_some() || path.len() == loose.len() {
                return None;
            }
            path.push(next);
            tip = loose[next].end;
        }
        brush(loose, from).then_some(path)
    })
}

/// The way on from a piece where outlines that touch at more than one point brush past each
/// other: straight on, if only this piece arrives that way and only one leaves that way.
fn straight_on(last: &Piece, all: &[Piece], loose: &[Piece]) -> Option<usize> {
    if !brush(all, last.end) {
        return None;
    }
    let from = last.heading(true);
    let along = |to: P2| from[0] * to[0] + from[1] * to[1] > 0.;
    let arrive = |p: &&Piece| near(p.end, last.end) && along(p.heading(true));
    let leave = |p: &Piece| near(p.start, last.end) && along(p.heading(false));
    if all.iter().filter(arrive).count() != 1 || all.iter().filter(|p| leave(p)).count() != 1 {
        return None;
    }
    loose.iter().position(leave)
}

/// Whether each of two lines has its ends on either side of the other, or on it.
fn lines_cross(a: &Piece, b: &Piece) -> bool {
    let c1 = cross2(a.start, a.end, b.start);
    let c2 = cross2(a.start, a.end, b.end);
    let c3 = cross2(b.start, b.end, a.start);
    let c4 = cross2(b.start, b.end, a.end);
    c1 * c2 <= 0. && c3 * c4 <= 0. && (c1.abs() + c2.abs() + c3.abs() + c4.abs() > 0.)
}

fn cross2(a: P2, b: P2, c: P2) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// Whether two 2D boundary pieces intersect or pass within `tol` of each other.
fn pieces_close_2d(a: &Piece, b: &Piece, tol: f64) -> bool {
    pieces_close_in((a, &wide_box(a)), (b, &wide_box(b)), tol)
}

/// The same, given the box of each.
fn pieces_close_in(
    (a, a_box): (&Piece, &(P2, P2)),
    (b, b_box): (&Piece, &(P2, P2)),
    tol: f64,
) -> bool {
    if boxes_apart(a_box, b_box, tol) {
        // Two lines still count if either ends on the other's line to rounding.
        return a.bow.is_none() && b.bow.is_none() && lines_cross(a, b);
    }
    if b.distance(a.start).0 <= tol
        || b.distance(a.end).0 <= tol
        || a.distance(b.start).0 <= tol
        || a.distance(b.end).0 <= tol
    {
        return true;
    }
    match (a.bow, b.bow) {
        (None, None) => lines_cross(a, b),
        (None, Some(bow)) | (Some(bow), None) => {
            let (seg, arc) = if a.bow.is_none() { (a, b) } else { (b, a) };
            let Some(r) = arc.radius() else {
                return false;
            };
            let d = [seg.end[0] - seg.start[0], seg.end[1] - seg.start[1]];
            let l2 = d[0] * d[0] + d[1] * d[1];
            if l2 <= 1e-24 {
                return false;
            }
            let f = [seg.start[0] - bow.centre[0], seg.start[1] - bow.centre[1]];
            let t_proj = -(f[0] * d[0] + f[1] * d[1]) / l2;
            if (0. ..=1.).contains(&t_proj) && arc.distance(seg.at(t_proj)).0 <= tol {
                return true;
            }
            let b_coef = 2. * (f[0] * d[0] + f[1] * d[1]);
            let c_coef = f[0] * f[0] + f[1] * f[1] - r * r;
            let disc = b_coef * b_coef - 4. * l2 * c_coef;
            if disc >= 0. {
                let sq = disc.sqrt();
                for sgn in [-1., 1.] {
                    let t = (-b_coef + sgn * sq) / (2. * l2);
                    if (0. ..=1.).contains(&t) && arc.distance(seg.at(t)).0 <= tol {
                        return true;
                    }
                }
            }
            false
        }
        (Some(ba), Some(bb)) => {
            let (Some(ra), Some(rb)) = (a.radius(), b.radius()) else {
                return false;
            };
            let d = dist(ba.centre, bb.centre);
            if d > ra + rb + tol || d < (ra - rb).abs() - tol {
                return false;
            }
            if d < 1e-12 {
                return (ra - rb).abs() <= tol
                    && (b.distance(a.at(0.5)).0 <= tol || a.distance(b.at(0.5)).0 <= tol);
            }
            let u = [
                (bb.centre[0] - ba.centre[0]) / d,
                (bb.centre[1] - ba.centre[1]) / d,
            ];
            let v = [-u[1], u[0]];
            for sgn in [-1., 1.] {
                let pa = [
                    ba.centre[0] + sgn * ra * u[0],
                    ba.centre[1] + sgn * ra * u[1],
                ];
                if a.distance(pa).0 <= 1e-9 && b.distance(pa).0 <= tol {
                    return true;
                }
                let pb = [
                    bb.centre[0] + sgn * rb * u[0],
                    bb.centre[1] + sgn * rb * u[1],
                ];
                if b.distance(pb).0 <= 1e-9 && a.distance(pb).0 <= tol {
                    return true;
                }
            }
            if d >= (ra - rb).abs() - 1e-12 && d <= ra + rb + 1e-12 {
                let x = (d * d + ra * ra - rb * rb) / (2. * d);
                let h = (ra * ra - x * x).max(0.).sqrt();
                for sgn in [-1., 1.] {
                    let p = [
                        ba.centre[0] + x * u[0] + sgn * h * v[0],
                        ba.centre[1] + x * u[1] + sgn * h * v[1],
                    ];
                    if a.distance(p).0 <= tol && b.distance(p).0 <= tol {
                        return true;
                    }
                }
            }
            false
        }
    }
}

/// A closed outline.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Loop {
    pub pieces: Vec<Piece>,
}

/// What an outline is, where it has a name.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Named {
    Circle {
        centre: P2,
        diameter: f64,
    },
    Rect {
        centre: P2,
        width: f64,
        height: f64,
        corner: f64,
        /// Rotation in degrees in `(-90, 90)`, `0.` when axis-aligned.
        turn: f64,
    },
    Ngon {
        sides: usize,
        across: f64,
        centre: P2,
        /// Rotation in degrees in `[0, 360 / sides)`, `0.` at PartUp's canonical phase.
        turn: f64,
        corner: f64,
    },
    Slot {
        from: P2,
        to: P2,
        width: f64,
    },
    Ellipse {
        centre: P2,
        width: f64,
        height: f64,
        /// Rotation in degrees in `(-90, 90)`, `0.` when axis-aligned.
        turn: f64,
    },
}

impl Loop {
    /// The outline that goes round some corners in straight lines.
    pub fn path(points: &[P2]) -> Loop {
        let n = points.len();
        Loop {
            pieces: (0..n)
                .map(|i| Piece::line(points[i], points[(i + 1) % n]))
                .collect(),
        }
    }

    /// The number of lines, arcs and curves in it.
    pub fn parts(&self) -> usize {
        let same = |i: usize| {
            let before = self.pieces[(i + self.pieces.len() - 1) % self.pieces.len()].curve;
            before == self.pieces[i].curve && before != 0
        };
        (0..self.pieces.len()).filter(|i| !same(*i)).count().max(1)
    }

    /// Join oriented pieces end to end into closed loops, first adding what closes any
    /// open run outside a box. The material is on the left of a run, so it's closed on the right.
    pub fn chain_open(mut loose: Vec<Piece>, lo: P2, hi: P2) -> Option<Vec<Loop>> {
        let starts: Vec<usize> = (0..loose.len())
            .filter(|i| !loose.iter().any(|q| near(q.end, loose[*i].start)))
            .collect();
        let leave = |p: P2, d: P2| {
            let far = (0..2)
                .filter(|k| d[*k].abs() > 1e-9)
                .map(|k| ((if d[k] > 0. { hi[k] + 1. } else { lo[k] - 1. }) - p[k]) / d[k])
                .fold(f64::INFINITY, f64::min)
                .max(1.);
            [p[0] + d[0] * far, p[1] + d[1] * far]
        };
        let heading = |q: &Piece, s: f64| {
            let (a, b) = (q.at(s - 1e-4), q.at(s + 1e-4));
            let l = dist(a, b);
            [(b[0] - a[0]) / l, (b[1] - a[1]) / l]
        };
        let mut chains: Vec<(Vec<Piece>, P2, P2)> = Vec::with_capacity(starts.len());
        for i in starts {
            let mut chain = vec![loose[i]];
            let mut last = loose[i];
            for _ in 0..loose.len() {
                match loose.iter().find(|q| near(q.start, last.end)) {
                    Some(q) => {
                        last = *q;
                        chain.push(last);
                    }
                    None => break,
                }
            }
            let first = chain[0];
            let back = heading(&first, 0.).map(|v| -v);
            let forward = heading(&last, 1.);
            chains.push((chain, back, forward));
        }
        let close_chain = |dst: &mut Vec<Piece>, chain: &[Piece], back: P2, forward: P2| {
            let first = chain[0];
            let last = *chain.last().unwrap();
            // Ends that point at each other have a flat between them that is flush with a face.
            let gap = dist(last.end, first.start);
            let straight = |d: P2, sign: f64| {
                (0..2)
                    .all(|k| (first.start[k] - last.end[k] - sign * d[k] * gap).abs() < 1e-3 * gap)
            };
            if straight(forward, 1.) && straight(back, -1.) {
                dst.push(Piece::line(last.end, first.start));
                return;
            }
            // Straight on, to just outside the box.
            let (a, b) = (leave(first.start, back), leave(last.end, forward));
            let l = dist(a, b);
            let n = if l > JOIN {
                [(b[1] - a[1]) / l, -(b[0] - a[0]) / l]
            } else {
                [0., 0.]
            };
            // Whichever corners of the box are on the open side need going round.
            let out = [
                [lo[0], lo[1]],
                [lo[0], hi[1]],
                [hi[0], lo[1]],
                [hi[0], hi[1]],
            ]
            .iter()
            .map(|c| (c[0] - a[0]) * n[0] + (c[1] - a[1]) * n[1])
            .fold(0., f64::max);
            if out > JOIN {
                // Only shortcut when exiting straight back against `+n` (a zero-area spike).
                // Project directly along `+n` onto the cap line so there is zero lateral drift.
                let forward_back = forward[0] * n[0] + forward[1] * n[1] < -(1. - 1e-6);
                let back_back = back[0] * n[0] + back[1] * n[1] < -(1. - 1e-6);
                let cap = |p: P2| {
                    let h = out + 1. - ((p[0] - a[0]) * n[0] + (p[1] - a[1]) * n[1]);
                    [p[0] + n[0] * h, p[1] + n[1] * h]
                };
                let b2 = if forward_back {
                    cap(last.end)
                } else {
                    [0, 1].map(|k| b[k] + n[k] * (out + 1.))
                };
                let a2 = if back_back {
                    cap(first.start)
                } else {
                    [0, 1].map(|k| a[k] + n[k] * (out + 1.))
                };
                if forward_back {
                    if !near(last.end, b2) {
                        dst.push(Piece::line(last.end, b2));
                    }
                } else {
                    dst.extend([Piece::line(last.end, b), Piece::line(b, b2)]);
                }
                dst.push(Piece::line(b2, a2));
                if back_back {
                    if !near(a2, first.start) {
                        dst.push(Piece::line(a2, first.start));
                    }
                } else {
                    dst.extend([Piece::line(a2, a), Piece::line(a, first.start)]);
                }
            } else {
                dst.extend([
                    Piece::line(last.end, b),
                    Piece::line(b, a),
                    Piece::line(a, first.start),
                ]);
            }
        };
        // Two opposing straight open walls of one through-slot (each facing the other on its
        // cut-interior right side and exiting parallel out opposite ends) close into a single CW
        // slot loop.
        if let [(c0, back0, fwd0), (c1, back1, fwd1)] = chains.as_slice() {
            let dot2 = |u: P2, v: P2| u[0] * v[0] + u[1] * v[1];
            let sub2 = |u: P2, v: P2| [u[0] - v[0], u[1] - v[1]];
            let is_straight = |chain: &[Piece], dir: P2| {
                chain.iter().all(|q| {
                    q.bow.is_none() && {
                        let d = sub2(q.end, q.start);
                        let l = dist(q.start, q.end);
                        l > 1e-12 && dot2([d[0] / l, d[1] / l], dir) > 1. - 1e-5
                    }
                })
            };
            let f0 = c0[0];
            let l0 = *c0.last().unwrap();
            let f1 = c1[0];
            let l1 = *c1.last().unwrap();
            let r_fwd0 = [fwd0[1], -fwd0[0]];
            let r_back0 = [-back0[1], back0[0]];
            let r_fwd1 = [fwd1[1], -fwd1[0]];
            let r_back1 = [-back1[1], back1[0]];
            let all_right = |chain: &[Piece], origin: P2, right_n: P2| {
                chain.iter().all(|q| {
                    dot2(sub2(q.start, origin), right_n) > JOIN
                        && dot2(sub2(q.end, origin), right_n) > JOIN
                })
            };
            if is_straight(c0, *fwd0)
                && is_straight(c1, *fwd1)
                && dot2(*fwd0, *back1) > 1. - 1e-5
                && dot2(*back0, *fwd1) > 1. - 1e-5
                && dot2(sub2(f1.start, l0.end), r_fwd0) > JOIN
                && dot2(sub2(l1.end, f0.start), r_back0) > JOIN
                && dot2(sub2(f0.start, l1.end), r_fwd1) > JOIN
                && dot2(sub2(l0.end, f1.start), r_back1) > JOIN
                && all_right(c1, f0.start, r_fwd0)
                && all_right(c0, f1.start, r_fwd1)
            {
                let align = |p: P2, q: P2, dir: P2| -> (P2, P2) {
                    // Clear all four corners of `[lo - 1, hi + 1]` along `dir` so diagonal
                    // corner-exiting slots never cut back across the interior of `[lo, hi]`.
                    let box_far = (if dir[0] > 0. { hi[0] + 1. } else { lo[0] - 1. }) * dir[0]
                        + (if dir[1] > 0. { hi[1] + 1. } else { lo[1] - 1. }) * dir[1];
                    let far = box_far.max(dot2(p, dir) + 1.).max(dot2(q, dir) + 1.);
                    let dp = far - dot2(p, dir);
                    let dq = far - dot2(q, dir);
                    (
                        [p[0] + dir[0] * dp, p[1] + dir[1] * dp],
                        [q[0] + dir[0] * dq, q[1] + dir[1] * dq],
                    )
                };
                let (b0, a1) = align(l0.end, f1.start, *fwd0);
                let (b1, a0) = align(l1.end, f0.start, *fwd1);
                let mut candidate = loose.clone();
                for (u, v) in [
                    (l0.end, b0),
                    (b0, a1),
                    (a1, f1.start),
                    (l1.end, b1),
                    (b1, a0),
                    (a0, f0.start),
                ] {
                    if !near(u, v) {
                        candidate.push(Piece::line(u, v));
                    }
                }
                if let Some(loops) = Self::chain(candidate)
                    && loops.len() == 1
                    && loops[0].area() < -JOIN * JOIN
                {
                    return Some(loops);
                }
            } else if is_straight(c0, *fwd0) && is_straight(c1, *fwd1) {
                // Two non-parallel straight open walls of one cutaway V-wedge through a hollow
                // ring or shell: the inward wall's forward ray meets the outward wall's backward
                // ray at an interior apex `A`, turning right (`cross < 0`) so the empty wedge
                // lies on the right of both walls.
                let try_wedge = |c_in: &[Piece],
                                 back_in: P2,
                                 fwd_in: P2,
                                 c_out: &[Piece],
                                 fwd_out: P2|
                 -> Option<(Vec<Piece>, P2, P2, P2, P2, P2)> {
                    let cross = fwd_in[0] * fwd_out[1] - fwd_in[1] * fwd_out[0];
                    if cross.is_nan() || cross >= -1e-3 {
                        return None;
                    }
                    let p_in = c_in.last().unwrap().end;
                    let p_out = c_out[0].start;
                    // Solve p_in + s * fwd_in = p_out - t * fwd_out
                    //   => s * fwd_in + t * fwd_out = p_out - p_in.
                    let rhs = sub2(p_out, p_in);
                    let s = (rhs[0] * fwd_out[1] - rhs[1] * fwd_out[0]) / cross;
                    let t = (fwd_in[0] * rhs[1] - fwd_in[1] * rhs[0]) / cross;
                    if s.is_nan() || t.is_nan() || s <= JOIN || t <= JOIN {
                        return None;
                    }
                    let apex = [p_in[0] + s * fwd_in[0], p_in[1] + s * fwd_in[1]];
                    if apex[0] < lo[0] - 1.
                        || apex[0] > hi[0] + 1.
                        || apex[1] < lo[1] - 1.
                        || apex[1] > hi[1] + 1.
                    {
                        return None;
                    }
                    let mut merged = Vec::with_capacity(c_in.len() + c_out.len() + 2);
                    merged.extend_from_slice(c_in);
                    merged.push(Piece::line(p_in, apex));
                    merged.push(Piece::line(apex, p_out));
                    merged.extend_from_slice(c_out);
                    Some((merged, back_in, fwd_out, p_in, apex, p_out))
                };
                if let Some((merged, back_in, fwd_out, in_end, apex, out_start)) =
                    try_wedge(c0, *back0, *fwd0, c1, *fwd1)
                        .or_else(|| try_wedge(c1, *back1, *fwd1, c0, *fwd0))
                {
                    // Test the merged V-chain on a cloned candidate first so any collision with
                    // another loop vertex cleanly falls back to independent chain closure.
                    let mut candidate = loose.clone();
                    candidate.push(Piece::line(in_end, apex));
                    candidate.push(Piece::line(apex, out_start));
                    close_chain(&mut candidate, &merged, back_in, fwd_out);
                    if let Some(loops) = Self::chain(candidate)
                        && loops.iter().any(|lp| lp.area() < -JOIN * JOIN)
                    {
                        return Some(loops);
                    }
                }
            }
        }
        let mut added = Vec::new();
        for (chain, back, forward) in chains {
            close_chain(&mut added, &chain, back, forward);
        }
        loose.extend(added);
        Loop::chain(loose)
    }

    /// Join oriented pieces end to end into closed loops, first closing any open run on the
    /// side where its material is, this far inside the body that it stands on.
    pub fn chain_in(mut loose: Vec<Piece>, deep: f64) -> Option<Vec<Loop>> {
        let mut added = Vec::new();
        for first in &loose {
            if loose.iter().any(|q| near(q.end, first.start)) {
                continue;
            }
            let mut last = *first;
            for _ in 0..loose.len() {
                match loose.iter().find(|q| near(q.start, last.end)) {
                    Some(q) => last = *q,
                    None => break,
                }
            }
            let (a, b) = (first.start, last.end);
            let l = dist(a, b);
            if l < JOIN {
                return None;
            }
            // From the end back to the start, the way in is on the right.
            let n = [(a[1] - b[1]) / l * deep, -(a[0] - b[0]) / l * deep];
            let (c, d) = ([b[0] + n[0], b[1] + n[1]], [a[0] + n[0], a[1] + n[1]]);
            added.extend([Piece::line(b, c), Piece::line(c, d), Piece::line(d, a)]);
        }
        loose.extend(added);
        Loop::chain(loose)
    }

    /// Join oriented pieces end to end into closed loops.
    pub fn chain(mut loose: Vec<Piece>) -> Option<Vec<Loop>> {
        let mut out = Vec::new();
        while let Some(whole) = whole_outline(&loose) {
            out.push(Loop::closed(whole.iter().map(|i| loose[*i]).collect())?);
            let whole: BTreeSet<usize> = whole.into_iter().collect();
            let mut left = 0..;
            loose.retain(|_| left.next().is_some_and(|i| !whole.contains(&i)));
        }
        let all = loose.clone();
        while let Some(first) = loose.pop() {
            let mut pieces = vec![first];
            while !near(pieces[pieces.len() - 1].end, pieces[0].start) {
                let last = pieces[pieces.len() - 1];
                // An outline that would touch itself has been put together wrongly.
                if pieces.iter().any(|p| near(p.start, last.end)) {
                    return None;
                }
                let mut found = (0..loose.len()).filter(|i| near(loose[*i].start, last.end));
                let mut i = found.next()?;
                // Two ways on means two outlines touch at a point. At a corner, they have no
                // one reading.
                if found.next().is_some() {
                    i = straight_on(&last, &all, &loose)?;
                }
                pieces.push(loose.swap_remove(i));
            }
            out.push(Loop::closed(pieces)?);
        }
        // The order must come from the shape, not from the order of the faces in the file.
        out.sort_by(|a, b| {
            b.area()
                .abs()
                .total_cmp(&a.area().abs())
                .then(a.first_cmp(b))
        });
        Some(out)
    }

    /// Join oriented pieces end to end into closed loops, each as small as it can be where
    /// several meet at a point: with the material on the left, it takes the sharpest turn there.
    pub(crate) fn chain_tight(mut loose: Vec<Piece>) -> Option<Vec<Loop>> {
        let shortest = loose
            .iter()
            .map(Piece::length)
            .fold(f64::INFINITY, f64::min);
        // Two that leave a point the same way are told apart a little further on.
        let on = (shortest / 4.).min(1e-2);
        let mut out = Vec::new();
        while let Some(first) = loose.pop() {
            let mut pieces = vec![first];
            while !near(pieces[pieces.len() - 1].end, pieces[0].start) {
                let last = pieces[pieces.len() - 1];
                let at = last.end;
                let way = |p: P2| angle(at, p);
                let back = way(last.at(1. - on / last.length()));
                let turn = |p: &Piece| {
                    let a = (back - way(p.at(on / p.length()))).rem_euclid(std::f64::consts::TAU);
                    if a < 1e-12 { std::f64::consts::TAU } else { a }
                };
                let next = (0..loose.len())
                    .filter(|i| near(loose[*i].start, at))
                    .min_by(|a, b| turn(&loose[*a]).total_cmp(&turn(&loose[*b])))?;
                pieces.push(loose.swap_remove(next));
            }
            out.push(Loop::closed(pieces)?);
        }
        out.sort_by(|a, b| {
            b.area()
                .abs()
                .total_cmp(&a.area().abs())
                .then(a.first_cmp(b))
        });
        Some(out)
    }

    fn closed(pieces: Vec<Piece>) -> Option<Loop> {
        let looped = Loop { pieces }.tidied();
        let flat = looped.pieces.len() < 3 && looped.pieces.iter().all(|p| p.bow.is_none());
        (!flat).then_some(looped)
    }

    fn first_cmp(&self, o: &Loop) -> std::cmp::Ordering {
        let (a, b) = (self.pieces[0].start, o.pieces[0].start);
        a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1]))
    }

    /// Merge pieces that carry on, drop spikes, and start at the lowest, leftmost corner.
    fn tidied(mut self) -> Self {
        let mut i = 0;
        while self.pieces.len() > 1 && i < self.pieces.len() {
            let j = (i + 1) % self.pieces.len();
            let (p, q) = (self.pieces[i], self.pieces[j]);
            let folds = self.pieces.len() > 3 && p.folds_back(&q) && !near(p.start, q.end);
            let spiked = || folds.then(|| Piece::line(p.start, q.end));
            match p.joined(&q).or_else(spiked) {
                Some(both) => {
                    self.pieces[i] = both;
                    self.pieces.remove(j);
                    i = i.saturating_sub(1);
                }
                None => i += 1,
            }
        }
        let low = |p: &Piece| [p.start[1], p.start[0]].map(|v| (v / JOIN).round() as i64);
        if let Some(k) = (0..self.pieces.len()).min_by_key(|i| low(&self.pieces[*i])) {
            self.pieces.rotate_left(k);
        }
        self
    }

    pub fn area(&self) -> f64 {
        let mut twice = 0.;
        for p in &self.pieces {
            twice += p.start[0] * p.end[1] - p.end[0] * p.start[1];
            if let Some(r) = p.radius() {
                let s = p.sweep();
                twice += r * r * (s - s.sin());
            }
        }
        twice / 2.
    }

    pub fn bounds(&self) -> (P2, P2) {
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        for p in &self.pieces {
            let mut add = |q: P2| {
                for i in 0..2 {
                    lo[i] = lo[i].min(q[i]);
                    hi[i] = hi[i].max(q[i]);
                }
            };
            add(p.start);
            add(p.end);
            if let (Some(b), Some(r)) = (p.bow, p.radius()) {
                for d in [[1., 0.], [0., 1.], [-1., 0.], [0., -1.]] {
                    let q = [b.centre[0] + r * d[0], b.centre[1] + r * d[1]];
                    if p.distance(q).0 < JOIN {
                        add(q);
                    }
                }
            }
        }
        (lo, hi)
    }

    /// Whether a point is inside. Exact: a chord's side is corrected by the arc's own bulge.
    pub fn contains(&self, p: P2) -> bool {
        // Asked millions of times, so distances are compared by their squares.
        let square = |a: P2, b: P2| (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2);
        let mut inside = false;
        let Some(first) = self.pieces.first() else {
            return false;
        };
        // Each piece ends exactly where the next starts, or a point level with a join
        // could be counted by both or by neither.
        let nexts = self.pieces[1..].iter().chain([first]);
        for (q, next) in self.pieces.iter().zip(nexts) {
            let (a, b) = (q.start, next.start);
            let crosses = (a[1] > p[1]) != (b[1] > p[1]);
            if q.bow.is_none() && !crosses {
                continue;
            }
            let whole = q.bow.is_some() && near(q.start, q.end);
            if !whole && crosses {
                let x = a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
                if p[0] < x {
                    inside = !inside;
                }
            }
            // Between the chord and the arc, the answer flips.
            if let Some(b) = q.bow
                && square(p, b.centre) < square(q.start, b.centre)
            {
                if whole {
                    inside = !inside;
                    continue;
                }
                let side = |c: P2| {
                    (q.end[0] - q.start[0]) * (c[1] - q.start[1])
                        - (q.end[1] - q.start[1]) * (c[0] - q.start[0])
                };
                let bulge = side(q.at(0.5));
                if side(p) * bulge > 0. {
                    inside = !inside;
                }
            }
        }
        inside
    }

    /// Whether the two cross, or come close enough together to count as touching.
    pub fn touches(&self, o: &Loop) -> bool {
        let boxed = |l: &Loop| l.pieces.iter().map(wide_box).collect::<Vec<_>>();
        let (own, theirs) = (boxed(self), boxed(o));
        self.pieces.iter().zip(&own).any(|p| {
            let mut all = o.pieces.iter().zip(&theirs);
            all.any(|q| pieces_close_in(p, q, JOIN))
        })
    }

    /// Whether the outline crosses itself, runs back over itself or comes round to touch itself,
    /// none of which a sketch can do. Two places that are also next to each other along the
    /// outline aren't a touch, since a step may be as small as it likes.
    pub fn crosses_itself(&self) -> bool {
        let n = self.pieces.len();
        // A mirrored outline has its pieces listed against the way they run.
        if n > 2 && !near(self.pieces[0].end, self.pieces[1].start) {
            let pieces: Vec<Piece> = self.pieces.iter().rev().copied().collect();
            if near(pieces[0].end, pieces[1].start) {
                return Loop { pieces }.crosses_itself();
            }
        }
        let boxes: Vec<(P2, P2)> = self
            .pieces
            .iter()
            .map(|p| Loop { pieces: vec![*p] }.bounds())
            .collect();
        let apart = |i: usize, j: usize| {
            let ((a, b), (c, d)) = (boxes[i], boxes[j]);
            (0..2).any(|k| a[k] > d[k] + ROUNDED || c[k] > b[k] + ROUNDED)
        };
        // How far along the outline each piece starts.
        let mut starts = Vec::with_capacity(n + 1);
        let mut whole = 0.;
        for p in &self.pieces {
            starts.push(whole);
            whole += p.length();
        }
        let along = |i: usize, p: P2| {
            let q = &self.pieces[i];
            starts[i] + q.share(p) * q.length()
        };
        (0..n).any(|i| {
            (i + 1..n).any(|j| {
                if apart(i, j) {
                    return false;
                }
                let (p, q) = (&self.pieces[i], &self.pieces[j]);
                let bad = |p: &Piece, q: &Piece| p.folds_back(q) || p.crosses_at_cusp(q);
                if (j == i + 1 && bad(p, q)) || (i == 0 && j == n - 1 && bad(q, p)) {
                    return true;
                }
                // Two that leave a corner at a small angle, or tangent to each other, stay
                // close for a while.
                let turn = |a: &Piece, b: &Piece| {
                    let (a, b) = (a.heading(true), b.heading(false));
                    let bend = [p, q]
                        .iter()
                        .filter_map(|p| p.radius())
                        .fold(0_f64, f64::max);
                    let sine = (a[0] * b[1] - a[1] * b[0]).abs();
                    let curved = if bend > 0. {
                        4. * (ROUNDED * bend).sqrt()
                    } else {
                        f64::INFINITY
                    };
                    (4. * ROUNDED / sine.max(1e-9)).min(curved)
                };
                let mut room = 20. * ROUNDED;
                if j == i + 1 {
                    room = room.max(turn(p, q));
                }
                if i == 0 && j == n - 1 {
                    room = room.max(turn(q, p));
                }
                meetings(p, q).into_iter().any(|m| {
                    let between = (along(i, m) - along(j, m)).abs();
                    let between = between.min(whole - between);
                    between > room
                })
            })
        })
    }

    /// Distance to the outline.
    pub fn distance(&self, p: P2) -> f64 {
        self.pieces
            .iter()
            .map(|q| q.distance(p).0)
            .fold(f64::INFINITY, f64::min)
    }

    /// Whether a point is further than this from all of the outline.
    pub(crate) fn is_clear_of(&self, p: P2, by: f64) -> bool {
        self.pieces
            .iter()
            .all(|q| boxes_apart(&wide_box(q), &(p, p), by) || q.distance(p).0 > by)
    }

    /// A point just inside, for asking which other outlines hold this one.
    pub fn inner_point(&self) -> P2 {
        for q in &self.pieces {
            for share in [0.5, 0.3, 0.7] {
                let (a, b) = (q.at(share - 1e-4), q.at(share + 1e-4));
                let l = dist(a, b);
                let m = q.at(share);
                for side in [1., -1.] {
                    let step = side * (q.length() * 1e-3).clamp(1e-5, 1e-3) / l;
                    let p = [m[0] - (b[1] - a[1]) * step, m[1] + (b[0] - a[0]) * step];
                    if self.contains(p) {
                        return p;
                    }
                }
            }
        }
        self.pieces[0].start
    }

    pub fn same(&self, o: &Loop) -> bool {
        // Two that are the same mostly start at the same place.
        let (own, theirs) = (&self.pieces, &o.pieces);
        let pairs = || own.iter().zip(theirs);
        own.len() == theirs.len()
            && pairs().all(|(p, q)| p.same(q) || theirs.iter().any(|q| p.same(q)))
            && pairs().all(|(p, q)| p.same(q) || own.iter().any(|p| p.same(q)))
    }

    /// The corners that straight sides would have if each round between two of them, all of one
    /// radius and turning left, were taken away, and that radius.
    pub fn rounded_corners(&self) -> Option<(Vec<P2>, f64)> {
        let n = self.pieces.len();
        let first = self.pieces.iter().position(|p| p.bow.is_some())?;
        let r = self.pieces[first].radius()?;
        if !n.is_multiple_of(2) {
            return None;
        }
        let corner = |i: usize| {
            let (a, arc, b) = (
                &self.pieces[(i + n - 1) % n],
                &self.pieces[i % n],
                &self.pieces[(i + 1) % n],
            );
            let bow = arc.bow.filter(|b| b.ccw)?;
            let even = (arc.radius()? - r).abs() < 1e-9;
            let straight = a.bow.is_none() && b.bow.is_none() && a.curve == 0 && b.curve == 0;
            let (d, e) = (a.heading(true), b.heading(false));
            let turn = d[0] * e[1] - d[1] * e[0];
            let cos = d[0] * e[0] + d[1] * e[1];
            // It must run on from both sides smoothly.
            let square = |p: P2, d: P2| {
                let v = [p[0] - bow.centre[0], p[1] - bow.centre[1]];
                (v[0] * d[0] + v[1] * d[1]).abs() < 1e-6
            };
            let smooth = square(a.end, d) && square(b.start, e);
            (even && straight && smooth && turn > 1e-3 && 1. + cos > 1e-3).then(|| {
                let on = r * turn / (1. + cos);
                [0, 1].map(|k| a.end[k] + d[k] * on)
            })
        };
        let corners = (0..n / 2).map(|i| corner(first + 2 * i));
        Some((corners.collect::<Option<_>>()?, r))
    }

    pub fn named(&self) -> Option<Named> {
        let p = &self.pieces;
        if p.iter().any(|q| q.curve != 0) {
            return fit_ellipse(p, self.area().abs());
        }
        if let [one] = p.as_slice() {
            return Some(Named::Circle {
                centre: one.bow?.centre,
                diameter: 2. * one.radius()?,
            });
        }
        let level = |q: &Piece| {
            q.bow.is_none()
                && ((q.start[0] - q.end[0]).abs() < JOIN || (q.start[1] - q.end[1]).abs() < JOIN)
        };
        let (lo, hi) = self.bounds();
        let centre = [(lo[0] + hi[0]) / 2., (lo[1] + hi[1]) / 2.];
        let (width, height) = (hi[0] - lo[0], hi[1] - lo[1]);
        if p.len() == 4 && p.iter().all(level) {
            return Some(Named::Rect {
                centre,
                width,
                height,
                corner: 0.,
                turn: 0.,
            });
        }
        let signed_area = self.area();
        let area = signed_area.abs();
        let loop_ccw = signed_area > 0.;
        if p.len() == 8 {
            let arcs: Vec<f64> = p.iter().filter_map(Piece::radius).collect();
            let quarter = |q: &Piece| {
                q.bow.is_none() || (q.sweep().abs() - std::f64::consts::FRAC_PI_2).abs() < 1e-3
            };
            let even = arcs.len() == 4 && arcs.iter().all(|r| (r - arcs[0]).abs() < JOIN);
            let outward = p.iter().filter_map(|q| q.bow).all(|b| b.ccw == loop_ccw);
            if even && outward {
                // Corners that bow outward leave no more than they cut from the full rectangle.
                let whole = width * height - (4. - std::f64::consts::PI) * arcs[0].powi(2);
                if p.iter().filter(|q| q.bow.is_none()).all(level)
                    && p.iter().all(quarter)
                    && (area - whole).abs() < 1e-3 * whole
                {
                    return Some(Named::Rect {
                        centre,
                        width,
                        height,
                        corner: arcs[0],
                        turn: 0.,
                    });
                }
            }
        }
        if p.len() == 4 {
            let (arcs, lines): (Vec<&Piece>, Vec<&Piece>) = p.iter().partition(|q| q.bow.is_some());
            if let ([a, b], [l, m]) = (arcs.as_slice(), lines.as_slice()) {
                let (r, s) = (a.radius()?, b.radius()?);
                let (from, to) = (a.bow?.centre, b.bow?.centre);
                let span = dist(from, to);
                let slot_area = std::f64::consts::PI * r * r + 2. * r * span;
                let dir = [to[0] - from[0], to[1] - from[1]];
                let parallel = |seg: &Piece| {
                    let sd = [seg.end[0] - seg.start[0], seg.end[1] - seg.start[1]];
                    (dir[0] * sd[1] - dir[1] * sd[0]).abs() < 1e-3 * span * seg.length()
                };
                if span > JOIN
                    && a.bow?.ccw == loop_ccw
                    && b.bow?.ccw == loop_ccw
                    && (a.sweep().abs() - std::f64::consts::PI).abs() < 1e-3
                    && (b.sweep().abs() - std::f64::consts::PI).abs() < 1e-3
                    && (r - s).abs() < JOIN
                    && (l.length() - span).abs() < JOIN
                    && (m.length() - span).abs() < JOIN
                    && parallel(l)
                    && parallel(m)
                    && (area - slot_area).abs() < 1e-4 * slot_area
                {
                    let (from, to) = if (from[0], from[1]) <= (to[0], to[1]) {
                        (from, to)
                    } else {
                        (to, from)
                    };
                    return Some(Named::Slot {
                        from,
                        to,
                        width: 2. * r,
                    });
                }
            }
        }
        if let Some(rect) = fit_rotated_rect(self, area, loop_ccw) {
            return Some(rect);
        }
        if let Some(ngon) = fit_ngon(self, area, loop_ccw) {
            return Some(ngon);
        }
        None
    }
}

/// Canonical first-vertex angle (radians) for PartUp's `ngon(sides, across: ...)`.
/// Hexagons place a vertex on `+X` (flats at `±Y`); all other `n`-gons place a flat facing `+X`.
pub fn ngon_base_phase(sides: usize) -> f64 {
    if sides == 6 {
        0.
    } else {
        std::f64::consts::PI / sides as f64
    }
}

/// Reconstruct the exact CCW boundary of `rect(width, height, center, turn, corner)`.
pub fn rect_loop(centre: P2, width: f64, height: f64, corner: f64, turn_deg: f64) -> Loop {
    let hx = (width / 2.).max(0.);
    let hy = (height / 2.).max(0.);
    let r = if corner > 0. {
        corner.max(0.).min(hx).min(hy)
    } else {
        0.
    };
    let (s, c) = turn_deg.to_radians().sin_cos();
    let xform = |p: P2| -> P2 {
        [
            centre[0] + p[0] * c - p[1] * s,
            centre[1] + p[0] * s + p[1] * c,
        ]
    };
    let mut pieces = Vec::new();
    let push_line = |pieces: &mut Vec<Piece>, a: P2, b: P2| {
        if dist(a, b) > 1e-12 {
            pieces.push(Piece::line(xform(a), xform(b)));
        }
    };
    let corners = [
        ([-hx + r, -hy], [hx - r, -hy]),
        ([hx, -hy + r], [hx, hy - r]),
        ([hx - r, hy], [-hx + r, hy]),
        ([-hx, hy - r], [-hx, -hy + r]),
    ];
    let arcs = [
        ([hx - r, -hy], [hx, -hy + r], [hx - r, -hy + r]),
        ([hx, hy - r], [hx - r, hy], [hx - r, hy - r]),
        ([-hx + r, hy], [-hx, hy - r], [-hx + r, hy - r]),
        ([-hx, -hy + r], [-hx + r, -hy], [-hx + r, -hy + r]),
    ];
    for i in 0..4 {
        push_line(&mut pieces, corners[i].0, corners[i].1);
        if r > 1e-12 {
            let (st, en, ctr) = arcs[i];
            pieces.push(Piece {
                start: xform(st),
                end: xform(en),
                bow: Some(Bow {
                    centre: xform(ctr),
                    ccw: true,
                }),
                curve: 0,
            });
        }
    }
    Loop { pieces }
}

/// Reconstruct the exact CCW boundary of `ngon(sides, across, center, turn, corner)`.
pub fn ngon_loop(sides: usize, across: f64, centre: P2, turn_deg: f64, corner: f64) -> Loop {
    let a = (across / 2.).max(0.);
    if sides < 3 || a <= 1e-12 {
        return Loop { pieces: Vec::new() };
    }
    let phase = ngon_base_phase(sides) + turn_deg.to_radians();
    let step = std::f64::consts::TAU / sides as f64;
    let half_step = std::f64::consts::PI / sides as f64;
    let r = corner.max(0.).min(a);
    let cos_h = half_step.cos();
    let mut pieces = Vec::with_capacity(if r > 1e-12 { 2 * sides } else { sides });
    if r <= 1e-12 {
        let rad = a / cos_h;
        let verts: Vec<P2> = (0..sides)
            .map(|k| {
                let ang = phase + k as f64 * step;
                [centre[0] + rad * ang.cos(), centre[1] + rad * ang.sin()]
            })
            .collect();
        for k in 0..sides {
            if dist(verts[k], verts[(k + 1) % sides]) > 1e-12 {
                pieces.push(Piece::line(verts[k], verts[(k + 1) % sides]));
            }
        }
    } else {
        let r_ac = ((a - r) / cos_h).max(0.);
        let acs: Vec<P2> = (0..sides)
            .map(|k| {
                let ang = phase + k as f64 * step;
                [centre[0] + r_ac * ang.cos(), centre[1] + r_ac * ang.sin()]
            })
            .collect();
        for k in 0..sides {
            let ang_prev = phase + (k as f64 - 0.5) * step;
            let ang_next = phase + (k as f64 + 0.5) * step;
            let ac = acs[k];
            let next_ac = acs[(k + 1) % sides];
            let arc_start = [ac[0] + r * ang_prev.cos(), ac[1] + r * ang_prev.sin()];
            let arc_end = [ac[0] + r * ang_next.cos(), ac[1] + r * ang_next.sin()];
            let next_arc_start = [
                next_ac[0] + r * ang_next.cos(),
                next_ac[1] + r * ang_next.sin(),
            ];
            pieces.push(Piece {
                start: arc_start,
                end: arc_end,
                bow: Some(Bow {
                    centre: ac,
                    ccw: true,
                }),
                curve: 0,
            });
            if dist(arc_end, next_arc_start) > 1e-12 {
                pieces.push(Piece::line(arc_end, next_arc_start));
            }
        }
    }
    Loop { pieces }
}

/// Normalize `(width, height, turn_deg)` for a rotated rectangle into canonical form.
fn canonical_rect_turn(mut width: f64, mut height: f64, raw_deg: f64) -> (f64, f64, f64) {
    if (width - height).abs() < JOIN {
        let side = 0.5 * (width + height);
        let mut turn = raw_deg.rem_euclid(90.);
        if turn < 1e-6 || (90. - turn).abs() < 1e-6 {
            turn = 0.;
        }
        (side, side, turn)
    } else {
        let mut turn = raw_deg.rem_euclid(180.);
        if turn > 90. {
            turn -= 180.;
        }
        if turn.abs() < 1e-6 {
            turn = 0.;
        } else if (turn.abs() - 90.).abs() < 1e-6 {
            std::mem::swap(&mut width, &mut height);
            turn = 0.;
        }
        (width, height, turn)
    }
}

/// Recognize a rotated sharp (4-piece) or rounded (8-piece) rectangle.
fn fit_rotated_rect(outline: &Loop, loop_area: f64, loop_ccw: bool) -> Option<Named> {
    let p = &outline.pieces;
    if p.iter().any(|q| q.curve != 0) {
        return None;
    }
    if p.len() == 4 && p.iter().all(|q| q.bow.is_none()) {
        let e: Vec<P2> = p
            .iter()
            .map(|q| [q.end[0] - q.start[0], q.end[1] - q.start[1]])
            .collect();
        let len: Vec<f64> = e.iter().map(|v| v[0].hypot(v[1])).collect();
        if len.iter().any(|&l| l <= JOIN)
            || (len[0] - len[2]).abs() >= JOIN
            || (len[1] - len[3]).abs() >= JOIN
        {
            return None;
        }
        for i in 0..4 {
            let j = (i + 1) % 4;
            let dot = (e[i][0] * e[j][0] + e[i][1] * e[j][1]) / (len[i] * len[j]);
            if dot.abs() >= 1e-4 {
                return None;
            }
        }
        let centre = [
            p.iter().map(|q| q.start[0]).sum::<f64>() / 4.,
            p.iter().map(|q| q.start[1]).sum::<f64>() / 4.,
        ];
        let idx = usize::from(len[1] > len[0] + JOIN);
        let w = 0.5 * (len[idx] + len[idx + 2]);
        let h = 0.5 * (len[1 - idx] + len[3 - idx]);
        let raw_deg = e[idx][1].atan2(e[idx][0]).to_degrees();
        let (width, height, turn) = canonical_rect_turn(w, h, raw_deg);
        let recon = rect_loop(centre.map(tidy), tidy(width), tidy(height), 0., tidy(turn));
        if !recon.same(outline) {
            return None;
        }
        return Some(Named::Rect {
            centre,
            width,
            height,
            corner: 0.,
            turn,
        });
    }
    if p.len() == 8 && (0..8).all(|i| p[i].bow.is_some() != p[(i + 1) % 8].bow.is_some()) {
        let lines: Vec<&Piece> = p.iter().filter(|q| q.bow.is_none()).collect();
        let arcs: Vec<&Piece> = p.iter().filter(|q| q.bow.is_some()).collect();
        if lines.len() != 4 || arcs.len() != 4 {
            return None;
        }
        let radii: Vec<f64> = arcs.iter().filter_map(|a| a.radius()).collect();
        if radii.len() != 4 {
            return None;
        }
        let r = radii.iter().sum::<f64>() / 4.;
        if r <= JOIN
            || radii.iter().any(|&ri| (ri - r).abs() >= JOIN)
            || arcs
                .iter()
                .any(|a| (a.sweep().abs() - std::f64::consts::FRAC_PI_2).abs() >= 1e-3)
        {
            return None;
        }
        if arcs.iter().any(|a| a.bow.map(|b| b.ccw) != Some(loop_ccw)) {
            return None;
        }
        let e: Vec<P2> = lines
            .iter()
            .map(|q| [q.end[0] - q.start[0], q.end[1] - q.start[1]])
            .collect();
        let sl: Vec<f64> = e.iter().map(|v| v[0].hypot(v[1])).collect();
        if sl.iter().any(|&l| l <= JOIN)
            || (sl[0] - sl[2]).abs() >= JOIN
            || (sl[1] - sl[3]).abs() >= JOIN
        {
            return None;
        }
        let u: Vec<P2> = (0..4).map(|i| [e[i][0] / sl[i], e[i][1] / sl[i]]).collect();
        for i in 0..4 {
            let j = (i + 1) % 4;
            if (u[i][0] * u[j][0] + u[i][1] * u[j][1]).abs() >= 1e-4 {
                return None;
            }
        }
        if u[0][0] * u[2][0] + u[0][1] * u[2][1] > -1. + 1e-4
            || u[1][0] * u[3][0] + u[1][1] * u[3][1] > -1. + 1e-4
        {
            return None;
        }
        let w0 = 0.5 * (sl[0] + sl[2]) + 2. * r;
        let w1 = 0.5 * (sl[1] + sl[3]) + 2. * r;
        let whole = w0 * w1 - (4. - std::f64::consts::PI) * r * r;
        if whole <= 0. || (loop_area - whole).abs() >= 1e-3 * whole {
            return None;
        }
        let centre = [
            arcs.iter()
                .filter_map(|a| a.bow)
                .map(|b| b.centre[0])
                .sum::<f64>()
                / 4.,
            arcs.iter()
                .filter_map(|a| a.bow)
                .map(|b| b.centre[1])
                .sum::<f64>()
                / 4.,
        ];
        let idx = usize::from(w1 > w0 + JOIN);
        let (w, h) = if idx == 0 { (w0, w1) } else { (w1, w0) };
        let raw_deg = u[idx][1].atan2(u[idx][0]).to_degrees();
        let (width, height, turn) = canonical_rect_turn(w, h, raw_deg);
        let recon = rect_loop(
            centre.map(tidy),
            tidy(width),
            tidy(height),
            tidy(r),
            tidy(turn),
        );
        if !recon.same(outline) {
            return None;
        }
        return Some(Named::Rect {
            centre,
            width,
            height,
            corner: r,
            turn,
        });
    }
    None
}

/// Circular mean phase offset in `[0, 360 / sides)` degrees from PartUp's canonical `ngon` phase.
fn canonical_ngon_turn(sides: usize, centre: P2, pts: &[P2]) -> f64 {
    let base = ngon_base_phase(sides);
    let nf = sides as f64;
    let (mut sin_sum, mut cos_sum) = (0., 0.);
    for &pt in pts {
        let a = angle(centre, pt) - base;
        let (s, c) = (nf * a).sin_cos();
        sin_sum += s;
        cos_sum += c;
    }
    let delta = sin_sum.atan2(cos_sum) / nf;
    let step_deg = 360. / nf;
    let raw = delta.to_degrees().rem_euclid(step_deg);
    if raw < 1e-6 || (step_deg - raw).abs() < 1e-6 {
        0.
    } else {
        raw
    }
}

/// Recognize a regular `n`-gon (`n = 3` or `5..=24`), sharp or uniformly corner-rounded.
fn fit_ngon(outline: &Loop, loop_area: f64, loop_ccw: bool) -> Option<Named> {
    let p = &outline.pieces;
    if p.iter().any(|q| q.curve != 0) {
        return None;
    }
    let valid_n = |n: usize| n == 3 || (5..=24).contains(&n);
    // Sharp regular n-gon.
    if valid_n(p.len()) && p.iter().all(|q| q.bow.is_none()) {
        let n = p.len();
        let nf = n as f64;
        let verts: Vec<P2> = p.iter().map(|q| q.start).collect();
        let centre = [
            verts.iter().map(|v| v[0]).sum::<f64>() / nf,
            verts.iter().map(|v| v[1]).sum::<f64>() / nf,
        ];
        let radii: Vec<f64> = verts.iter().map(|&v| dist(centre, v)).collect();
        let rad = radii.iter().sum::<f64>() / nf;
        if rad <= JOIN || radii.iter().any(|&ri| (ri - rad).abs() >= JOIN) {
            return None;
        }
        let lens: Vec<f64> = p.iter().map(Piece::length).collect();
        let side = lens.iter().sum::<f64>() / nf;
        let exp_side = 2. * rad * (std::f64::consts::PI / nf).sin();
        if side <= JOIN
            || (side - exp_side).abs() >= JOIN
            || lens.iter().any(|&li| (li - side).abs() >= JOIN)
        {
            return None;
        }
        let exp_area = 0.5 * nf * rad * rad * (std::f64::consts::TAU / nf).sin();
        if exp_area <= 0. || (loop_area - exp_area).abs() >= 1e-3 * exp_area {
            return None;
        }
        let across = 2. * rad * (std::f64::consts::PI / nf).cos();
        let turn = canonical_ngon_turn(n, centre, &verts);
        let recon = ngon_loop(n, tidy(across), centre.map(tidy), tidy(turn), 0.);
        if !recon.same(outline) {
            return None;
        }
        return Some(Named::Ngon {
            sides: n,
            across,
            centre,
            turn,
            corner: 0.,
        });
    }
    // Rounded regular n-gon (2n alternating lines and arcs).
    if p.len().is_multiple_of(2)
        && valid_n(p.len() / 2)
        && (0..p.len()).all(|i| p[i].bow.is_some() != p[(i + 1) % p.len()].bow.is_some())
    {
        let n = p.len() / 2;
        let nf = n as f64;
        let lines: Vec<&Piece> = p.iter().filter(|q| q.bow.is_none()).collect();
        let arcs: Vec<&Piece> = p.iter().filter(|q| q.bow.is_some()).collect();
        if lines.len() != n || arcs.len() != n {
            return None;
        }
        let radii: Vec<f64> = arcs.iter().filter_map(|a| a.radius()).collect();
        if radii.len() != n {
            return None;
        }
        let r = radii.iter().sum::<f64>() / nf;
        let exp_sweep = std::f64::consts::TAU / nf;
        if r <= JOIN
            || radii.iter().any(|&ri| (ri - r).abs() >= JOIN)
            || arcs
                .iter()
                .any(|a| (a.sweep().abs() - exp_sweep).abs() >= 1e-3)
        {
            return None;
        }
        if arcs.iter().any(|a| a.bow.map(|b| b.ccw) != Some(loop_ccw)) {
            return None;
        }
        let acs: Vec<P2> = arcs
            .iter()
            .filter_map(|a| a.bow.map(|b| b.centre))
            .collect();
        let centre = [
            acs.iter().map(|v| v[0]).sum::<f64>() / nf,
            acs.iter().map(|v| v[1]).sum::<f64>() / nf,
        ];
        let r_acs: Vec<f64> = acs.iter().map(|&v| dist(centre, v)).collect();
        let r_ac = r_acs.iter().sum::<f64>() / nf;
        if r_ac <= JOIN || r_acs.iter().any(|&ri| (ri - r_ac).abs() >= JOIN) {
            return None;
        }
        let sls: Vec<f64> = lines.iter().map(|l| l.length()).collect();
        let sl = sls.iter().sum::<f64>() / nf;
        let half = std::f64::consts::PI / nf;
        let exp_sl = 2. * r_ac * half.sin();
        if sl <= JOIN
            || (sl - exp_sl).abs() >= JOIN
            || sls.iter().any(|&li| (li - sl).abs() >= JOIN)
        {
            return None;
        }
        let a = r_ac * half.cos() + r;
        let across = 2. * a;
        let tan_h = half.tan();
        let exp_area = nf * a * a * tan_h - (nf * tan_h - std::f64::consts::PI) * r * r;
        if exp_area <= 0. || (loop_area - exp_area).abs() >= 1e-3 * exp_area {
            return None;
        }
        let turn = canonical_ngon_turn(n, centre, &acs);
        let recon = ngon_loop(n, tidy(across), centre.map(tidy), tidy(turn), tidy(r));
        if !recon.same(outline) {
            return None;
        }
        return Some(Named::Ngon {
            sides: n,
            across,
            centre,
            turn,
            corner: r,
        });
    }
    None
}

/// A periodic radial feature arrayed around a base circle (`circle(d: D) ± spin(feature, count: N)`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RadialFeature {
    /// Rectangular fin (`adds = true`) or notch (`adds = false`) centered at `[offset, 0]`.
    Rect { len: f64, width: f64, offset: f64 },
    /// Circular lobe (`adds = true`) or scallop (`adds = false`) centered at `[offset, 0]`.
    Circle { diameter: f64, offset: f64 },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Radial {
    pub centre: P2,
    pub diameter: f64,
    pub adds: bool,
    pub count: usize,
    /// Rotation in degrees in `[0, 360 / count)`, `0.` when aligned to `+X`.
    pub turn: f64,
    pub feature: RadialFeature,
}

impl Radial {
    /// Return a copy whose emitted numeric values are rounded with `tidy`.
    pub fn tidied(&self) -> Self {
        let turn = if self.turn.abs() < 1e-6 {
            0.
        } else {
            tidy(self.turn)
        };
        let feature = match self.feature {
            RadialFeature::Rect { len, width, offset } => RadialFeature::Rect {
                len: tidy(len).max(0.),
                width: tidy(width).max(0.),
                offset: tidy(offset),
            },
            RadialFeature::Circle { diameter, offset } => RadialFeature::Circle {
                diameter: tidy(diameter).max(0.),
                offset: tidy(offset),
            },
        };
        Radial {
            centre: self.centre.map(tidy),
            diameter: tidy(self.diameter).max(0.),
            adds: self.adds,
            count: self.count,
            turn,
            feature,
        }
    }
}

/// Reconstruct the exact CCW boundary of `circle(d: D) ± spin(feature, count: N)`.
/// Returns an empty loop if the parameters do not form a valid non-overlapping radial union/cut.
pub fn radial_loop(rad: &Radial) -> Loop {
    let r = rad.diameter / 2.;
    let k = rad.count;
    if k < 3 || r <= JOIN {
        return Loop { pieces: Vec::new() };
    }
    let step = std::f64::consts::TAU / k as f64;
    let base_ang = rad.turn.to_radians();
    let to_world = |ang: f64, local: P2| -> P2 {
        let (s, c) = ang.sin_cos();
        [
            rad.centre[0] + local[0] * c - local[1] * s,
            rad.centre[1] + local[0] * s + local[1] * c,
        ]
    };
    match rad.feature {
        RadialFeature::Rect { len, width, offset } => {
            let hw = width / 2.;
            if hw <= JOIN || hw >= r - JOIN || len <= JOIN {
                return Loop { pieces: Vec::new() };
            }
            let x_hit = (r * r - hw * hw).sqrt();
            let alpha = hw.atan2(x_hit);
            if 2. * alpha >= step - 1e-4 || 2. * r * ((step - 2. * alpha) / 2.).sin() <= JOIN {
                return Loop { pieces: Vec::new() };
            }
            let x_in = offset - len / 2.;
            let x_out = offset + len / 2.;
            if rad.adds {
                if x_in <= -x_hit + JOIN || x_in >= x_hit - JOIN || x_out <= r + JOIN {
                    return Loop { pieces: Vec::new() };
                }
            } else {
                let min_x_in = hw / (step / 2.).tan();
                if x_in >= x_hit - JOIN || x_in <= min_x_in + JOIN || x_out <= r + JOIN {
                    return Loop { pieces: Vec::new() };
                }
            }
            let x_tip = if rad.adds { x_out } else { x_in };
            let mut pieces = Vec::with_capacity(4 * k);
            for m in 0..k {
                let ang = base_ang + m as f64 * step;
                let next_ang = base_ang + ((m + 1) % k) as f64 * step;
                let p0 = to_world(ang, [x_hit, -hw]);
                let p1 = to_world(ang, [x_tip, -hw]);
                let p2 = to_world(ang, [x_tip, hw]);
                let p3 = to_world(ang, [x_hit, hw]);
                let next_p0 = to_world(next_ang, [x_hit, -hw]);
                pieces.push(Piece::line(p0, p1));
                pieces.push(Piece::line(p1, p2));
                pieces.push(Piece::line(p2, p3));
                pieces.push(Piece {
                    start: p3,
                    end: next_p0,
                    bow: Some(Bow {
                        centre: rad.centre,
                        ccw: true,
                    }),
                    curve: 0,
                });
            }
            Loop { pieces }
        }
        RadialFeature::Circle { diameter, offset } => {
            let r2 = diameter / 2.;
            if r2 <= JOIN || offset <= (r - r2).abs() + JOIN || offset >= r + r2 - JOIN {
                return Loop { pieces: Vec::new() };
            }
            let x_hit = (r * r + offset * offset - r2 * r2) / (2. * offset);
            let y_hit2 = r * r - x_hit * x_hit;
            if y_hit2 <= JOIN * JOIN {
                return Loop { pieces: Vec::new() };
            }
            let y_hit = y_hit2.sqrt();
            let alpha = y_hit.atan2(x_hit);
            if 2. * alpha >= step - 1e-4
                || 2. * r * ((step - 2. * alpha) / 2.).sin() <= JOIN
                || 2. * offset * (step / 2.).sin() <= 2. * r2 + JOIN
            {
                return Loop { pieces: Vec::new() };
            }
            let mut pieces = Vec::with_capacity(2 * k);
            for m in 0..k {
                let ang = base_ang + m as f64 * step;
                let next_ang = base_ang + ((m + 1) % k) as f64 * step;
                let p0 = to_world(ang, [x_hit, -y_hit]);
                let p1 = to_world(ang, [x_hit, y_hit]);
                let fc = to_world(ang, [offset, 0.]);
                let next_p0 = to_world(next_ang, [x_hit, -y_hit]);
                pieces.push(Piece {
                    start: p0,
                    end: p1,
                    bow: Some(Bow {
                        centre: fc,
                        ccw: rad.adds,
                    }),
                    curve: 0,
                });
                pieces.push(Piece {
                    start: p1,
                    end: next_p0,
                    bow: Some(Bow {
                        centre: rad.centre,
                        ccw: true,
                    }),
                    curve: 0,
                });
            }
            Loop { pieces }
        }
    }
}

/// Circular mean phase offset in `[0, 360 / count)` degrees from `+X`.
fn canonical_radial_turn(count: usize, angles: &[f64]) -> f64 {
    let kf = count as f64;
    let (mut sin_sum, mut cos_sum) = (0., 0.);
    for &a in angles {
        let (s, c) = (kf * a).sin_cos();
        sin_sum += s;
        cos_sum += c;
    }
    let delta = sin_sum.atan2(cos_sum) / kf;
    let step_deg = 360. / kf;
    let raw = delta.to_degrees().rem_euclid(step_deg);
    if raw < 1e-6 || (step_deg - raw).abs() < 1e-6 {
        0.
    } else {
        raw
    }
}

impl Loop {
    /// Recognize a circular hub with `k >= 3` evenly spaced radial rectangular fins/notches
    /// or circular lobes/scallops (`circle(d: D) ± spin(feature, count: k)`).
    pub fn radial(&self) -> Option<Radial> {
        let n_pieces = self.pieces.len();
        if n_pieces < 6 || self.pieces.iter().any(|q| q.curve != 0) {
            return None;
        }
        let ccw_pieces: Vec<Piece> = if self.area() < 0. {
            self.pieces.iter().rev().map(|p| p.reversed()).collect()
        } else {
            self.pieces.clone()
        };

        // Case 1: 4*k pieces — k groups of [3 lines (radial fin/notch) + 1 base circle arc].
        if n_pieces.is_multiple_of(4) && n_pieces / 4 >= 3 {
            let k = n_pieces / 4;
            let kf = k as f64;
            for arc_phase in 0..4 {
                let matches_pattern =
                    (0..n_pieces).all(|i| ccw_pieces[i].bow.is_some() == (i % 4 == arc_phase));
                if !matches_pattern {
                    continue;
                }
                let start_off = (arc_phase + 1) % 4;
                let mut centres = Vec::with_capacity(k);
                let mut radii = Vec::with_capacity(k);
                let mut all_ccw = true;
                for m in 0..k {
                    let a = &ccw_pieces[(start_off + 4 * m + 3) % n_pieces];
                    let Some(bow) = a.bow else {
                        all_ccw = false;
                        break;
                    };
                    let Some(rad) = a.radius() else {
                        all_ccw = false;
                        break;
                    };
                    if !bow.ccw {
                        all_ccw = false;
                        break;
                    }
                    centres.push(bow.centre);
                    radii.push(rad);
                }
                if !all_ccw {
                    continue;
                }
                let centre = [
                    centres.iter().map(|c| c[0]).sum::<f64>() / kf,
                    centres.iter().map(|c| c[1]).sum::<f64>() / kf,
                ];
                let r = radii.iter().sum::<f64>() / kf;
                if r <= JOIN
                    || centres.iter().any(|&c| dist(c, centre) >= JOIN)
                    || radii.iter().any(|&ri| (ri - r).abs() >= JOIN)
                {
                    continue;
                }
                let mut widths = Vec::with_capacity(k);
                let mut tips = Vec::with_capacity(k);
                let mut angs = Vec::with_capacity(k);
                let mut ok = true;
                for m in 0..k {
                    let s1 = &ccw_pieces[(start_off + 4 * m + 1) % n_pieces];
                    let mid = s1.at(0.5);
                    let r_tip = dist(centre, mid);
                    if (r_tip - r).abs() <= JOIN {
                        ok = false;
                        break;
                    }
                    widths.push(s1.length());
                    tips.push(r_tip);
                    angs.push(angle(centre, mid));
                }
                if !ok {
                    continue;
                }
                let w = widths.iter().sum::<f64>() / kf;
                let r_tip = tips.iter().sum::<f64>() / kf;
                if w <= JOIN
                    || w / 2. >= r - JOIN
                    || widths.iter().any(|&wi| (wi - w).abs() >= JOIN)
                    || tips.iter().any(|&ti| (ti - r_tip).abs() >= JOIN)
                {
                    continue;
                }
                let adds = r_tip > r;
                let x_hit = (r * r - (w / 2.).powi(2)).sqrt();
                let turn = canonical_radial_turn(k, &angs);
                let margin = (0.15 * r).clamp(0.2, 3.0);
                let (x_in, x_out) = if adds {
                    let x_out = tidy(r_tip);
                    let mut x_in = (x_hit - margin).floor().max(0.);
                    if (x_out - x_out.round()).abs() < 1e-6 {
                        // Match integer parity so both `len` and `offset` are clean integers.
                        let odd_diff = ((x_out.round() as i64) - (x_in as i64)).abs() % 2 != 0;
                        if odd_diff && x_in >= 1. {
                            x_in -= 1.;
                        }
                    }
                    (x_in, x_out)
                } else {
                    let x_in = tidy(r_tip);
                    let mut x_out = (r + margin).ceil();
                    if (x_in - x_in.round()).abs() < 1e-6 {
                        let odd_diff = ((x_out as i64) - (x_in.round() as i64)).abs() % 2 != 0;
                        if odd_diff {
                            x_out += 1.;
                        }
                    }
                    (x_in, x_out)
                };
                let rad = Radial {
                    centre,
                    diameter: 2. * r,
                    adds,
                    count: k,
                    turn,
                    feature: RadialFeature::Rect {
                        len: x_out - x_in,
                        width: w,
                        offset: 0.5 * (x_in + x_out),
                    },
                };
                let recon = radial_loop(&rad.tidied());
                if recon.pieces.len() == n_pieces && recon.same(self) {
                    return Some(rad);
                }
            }
        }

        // Case 2: 2*k pieces — alternating base circle arcs and feature arcs (lobes/scallops).
        if n_pieces.is_multiple_of(2)
            && n_pieces / 2 >= 3
            && ccw_pieces.iter().all(|q| q.bow.is_some())
        {
            let k = n_pieces / 2;
            let kf = k as f64;
            for base_parity in 0..2 {
                let mut base_cs = Vec::with_capacity(k);
                let mut base_rs = Vec::with_capacity(k);
                let mut feat_cs = Vec::with_capacity(k);
                let mut feat_rs = Vec::with_capacity(k);
                let mut feat_ccw = None;
                let mut ok = true;
                for m in 0..k {
                    let ba = &ccw_pieces[2 * m + base_parity];
                    let fa = &ccw_pieces[2 * m + (1 - base_parity)];
                    let (Some(bb), Some(fb), Some(br), Some(fr)) =
                        (ba.bow, fa.bow, ba.radius(), fa.radius())
                    else {
                        ok = false;
                        break;
                    };
                    if !bb.ccw {
                        ok = false;
                        break;
                    }
                    match feat_ccw {
                        None => feat_ccw = Some(fb.ccw),
                        Some(c) if c != fb.ccw => {
                            ok = false;
                            break;
                        }
                        _ => {}
                    }
                    base_cs.push(bb.centre);
                    base_rs.push(br);
                    feat_cs.push(fb.centre);
                    feat_rs.push(fr);
                }
                if !ok {
                    continue;
                }
                let adds = feat_ccw?;
                let centre = [
                    base_cs.iter().map(|c| c[0]).sum::<f64>() / kf,
                    base_cs.iter().map(|c| c[1]).sum::<f64>() / kf,
                ];
                let r = base_rs.iter().sum::<f64>() / kf;
                let r2 = feat_rs.iter().sum::<f64>() / kf;
                if r <= JOIN
                    || r2 <= JOIN
                    || base_cs.iter().any(|&c| dist(c, centre) >= JOIN)
                    || base_rs.iter().any(|&ri| (ri - r).abs() >= JOIN)
                    || feat_rs.iter().any(|&ri| (ri - r2).abs() >= JOIN)
                {
                    continue;
                }
                let offs: Vec<f64> = feat_cs.iter().map(|&fc| dist(centre, fc)).collect();
                let offset = offs.iter().sum::<f64>() / kf;
                if offset <= (r - r2).abs() + JOIN
                    || offset >= r + r2 - JOIN
                    || offs.iter().any(|&oi| (oi - offset).abs() >= JOIN)
                {
                    continue;
                }
                let angs: Vec<f64> = feat_cs.iter().map(|&fc| angle(centre, fc)).collect();
                let turn = canonical_radial_turn(k, &angs);
                let rad = Radial {
                    centre,
                    diameter: 2. * r,
                    adds,
                    count: k,
                    turn,
                    feature: RadialFeature::Circle {
                        diameter: 2. * r2,
                        offset,
                    },
                };
                let recon = radial_loop(&rad.tidied());
                if recon.pieces.len() == n_pieces && recon.same(self) {
                    return Some(rad);
                }
            }
        }
        None
    }
}

/// Recognize a closed free-form curve loop that lies on an exact ellipse (axis-aligned or rotated).
fn fit_ellipse(pieces: &[Piece], loop_area: f64) -> Option<Named> {
    if pieces.len() < 12 || !pieces.iter().all(|q| q.bow.is_none() && q.curve != 0) {
        return None;
    }
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    let (mut sum_w, mut cx0, mut cy0) = (0., 0., 0.);
    for q in pieces {
        for i in 0..2 {
            lo[i] = lo[i].min(q.start[i]);
            hi[i] = hi[i].max(q.start[i]);
        }
        let w = q.length();
        sum_w += w;
        cx0 += w * (q.start[0] + q.end[0]) * 0.5;
        cy0 += w * (q.start[1] + q.end[1]) * 0.5;
    }
    let scale = (hi[0] - lo[0]).max(hi[1] - lo[1]);
    if scale <= JOIN || sum_w <= JOIN {
        return None;
    }
    let c0 = [cx0 / sum_w, cy0 / sum_w];

    // Scale-invariant weighted least-squares conic fit in normalized coordinates:
    // A u^2 + B u v + C v^2 + D u + E v = 1.
    let mut mat = [[0.; 5]; 5];
    let mut rhs = [0.; 5];
    let n = pieces.len();
    for k in 0..n {
        let p = pieces[k].start;
        let w = 0.5 * (pieces[(k + n - 1) % n].length() + pieces[k].length()) / sum_w;
        let u = (p[0] - c0[0]) / scale;
        let v = (p[1] - c0[1]) / scale;
        let f = [u * u, u * v, v * v, u, v];
        for i in 0..5 {
            rhs[i] += w * f[i];
            for j in 0..5 {
                mat[i][j] += w * f[i] * f[j];
            }
        }
    }
    let [a_c, b_c, c_c, d_c, e_c] = solve_5x5(mat, rhs)?;
    let det = 4. * a_c * c_c - b_c * b_c;
    if det <= 1e-9 || a_c <= 0. {
        return None;
    }
    let du = (-2. * c_c * d_c + b_c * e_c) / det;
    let dv = (-2. * a_c * e_c + b_c * d_c) / det;
    let val = 1. + a_c * du * du + b_c * du * dv + c_c * dv * dv;
    if val <= 1e-9 {
        return None;
    }
    let centre = [c0[0] + du * scale, c0[1] + dv * scale];
    let (q11, q12, q22) = (a_c / val, b_c / (2. * val), c_c / val);
    let tr = q11 + q22;
    let disc = (q11 - q22).hypot(2. * q12);
    let lam_min = (tr - disc) * 0.5;
    let lam_max = (tr + disc) * 0.5;
    if lam_min <= 1e-9 || lam_max <= 1e-9 {
        return None;
    }
    let rx_major = scale / lam_min.sqrt();
    let ry_minor = scale / lam_max.sqrt();
    let tol = (scale * 2e-4).clamp(5e-4, 2e-3);
    // Reject circles and near-circles whose major-axis angle would be dominated by noise.
    if ry_minor <= JOIN || (rx_major - ry_minor) < (2. * tol).max(1e-3 * rx_major) {
        return None;
    }
    let mut phi = 0.5 * (-2. * q12).atan2(q22 - q11);
    while phi <= -std::f64::consts::FRAC_PI_2 {
        phi += std::f64::consts::PI;
    }
    while phi > std::f64::consts::FRAC_PI_2 {
        phi -= std::f64::consts::PI;
    }
    let (width, height, turn) = if phi.abs() < 1e-4 {
        (2. * rx_major, 2. * ry_minor, 0.)
    } else if (phi.abs() - std::f64::consts::FRAC_PI_2).abs() < 1e-4 {
        (2. * ry_minor, 2. * rx_major, 0.)
    } else {
        (2. * rx_major, 2. * ry_minor, phi.to_degrees())
    };

    // Strictly verify every vertex lies on the fitted ellipse, every chord midpoint stays
    // within its local-curvature sagitta bound, and the loop winds once across all 360° in
    // eccentric-anomaly space with matching inscribed polygon area.
    let (rx, ry) = (width * 0.5, height * 0.5);
    let (st, ct) = turn.to_radians().sin_cos();
    let to_local = |pt: P2| -> P2 {
        let dx = pt[0] - centre[0];
        let dy = pt[1] - centre[1];
        [dx * ct + dy * st, -dx * st + dy * ct]
    };
    let mut thetas = Vec::with_capacity(n);
    for q in pieces {
        let [lx0, ly0] = to_local(q.start);
        let th0 = (ly0 / ry).atan2(lx0 / rx);
        thetas.push(th0);
        let f0 = (lx0 / rx).powi(2) + (ly0 / ry).powi(2) - 1.;
        let grad0 = 2. * (lx0 / (rx * rx)).hypot(ly0 / (ry * ry));
        if grad0 <= 1e-12 || f0.abs() / grad0 > tol {
            return None;
        }
        let [lxm, lym] = to_local(q.at(0.5));
        let thm = (lym / ry).atan2(lxm / rx);
        let (sm, cm) = thm.sin_cos();
        let r_curv = ((rx * sm).powi(2) + (ry * cm).powi(2)).powf(1.5) / (rx * ry);
        let mid_tol = tol + 0.15 * q.length().powi(2) / r_curv.max(JOIN);
        let fm = (lxm / rx).powi(2) + (lym / ry).powi(2) - 1.;
        let gradm = 2. * (lxm / (rx * rx)).hypot(lym / (ry * ry));
        if gradm <= 1e-12 || fm.abs() / gradm > mid_tol {
            return None;
        }
    }
    // Check monotonic single-turn winding and exact inscribed polygon area in eccentric anomaly.
    let mut total_turn = 0.;
    let mut expected_area = 0.;
    let mut sign = 0.0_f64;
    for k in 0..n {
        let mut dth = thetas[(k + 1) % n] - thetas[k];
        while dth <= -std::f64::consts::PI {
            dth += std::f64::consts::TAU;
        }
        while dth > std::f64::consts::PI {
            dth -= std::f64::consts::TAU;
        }
        if dth.abs() > 1e-6 {
            if sign == 0. {
                sign = dth.signum();
            } else if dth * sign < 0. {
                return None;
            }
        }
        total_turn += dth;
        expected_area += 0.5 * rx * ry * dth.sin().abs();
    }
    if (total_turn.abs() - std::f64::consts::TAU).abs() > 1e-2 {
        return None;
    }
    if expected_area <= JOIN || (loop_area - expected_area).abs() > 2e-3 * expected_area {
        return None;
    }
    thetas.sort_by(f64::total_cmp);
    let max_gap = thetas
        .windows(2)
        .map(|w| w[1] - w[0])
        .chain(std::iter::once(
            thetas[0] + std::f64::consts::TAU - thetas[thetas.len() - 1],
        ))
        .fold(0., f64::max);
    if max_gap > 1.0 {
        return None;
    }
    Some(Named::Ellipse {
        centre,
        width,
        height,
        turn,
    })
}

fn solve_5x5(mut a: [[f64; 5]; 5], mut b: [f64; 5]) -> Option<[f64; 5]> {
    for col in 0..5 {
        let pivot = (col..5).max_by(|&r1, &r2| a[r1][col].abs().total_cmp(&a[r2][col].abs()))?;
        if a[pivot][col].abs() < 1e-12 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        let pivot_row = a[col];
        let pivot_rhs = b[col];
        let div = pivot_row[col];
        for (row, rhs) in a[col + 1..].iter_mut().zip(&mut b[col + 1..]) {
            let factor = row[col] / div;
            for (cell, &pcell) in row[col..].iter_mut().zip(&pivot_row[col..]) {
                *cell -= factor * pcell;
            }
            *rhs -= factor * pivot_rhs;
        }
    }
    let mut x = [0.; 5];
    for row in (0..5).rev() {
        let mut s = b[row];
        for (c, &xv) in a[row][row + 1..].iter().zip(&x[row + 1..]) {
            s -= c * xv;
        }
        x[row] = s / a[row][row];
    }
    x.iter().all(|v| v.is_finite()).then_some(x)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn arc(start: P2, end: P2, centre: P2, ccw: bool) -> Piece {
        Piece {
            start,
            end,
            bow: Some(Bow { centre, ccw }),
            curve: 0,
        }
    }

    #[test]
    fn containment_is_exact_beside_an_arc() {
        // A half disc on top of a square.
        let l = Loop {
            pieces: vec![
                Piece::line([0., 0.], [2., 0.]),
                Piece::line([2., 0.], [2., 2.]),
                arc([2., 2.], [0., 2.], [1., 2.], true),
                Piece::line([0., 2.], [0., 0.]),
            ],
        };
        assert!(l.contains([1., 2.999]) && !l.contains([1., 3.001]));
        assert!(l.contains([0.3, 2.7]) && !l.contains([0.2, 2.7]));
        assert!((l.area() - (4. + std::f64::consts::FRAC_PI_2)).abs() < 1e-12);
    }

    #[test]
    fn containment_level_with_a_join_that_is_slightly_off() {
        let e = 1e-7;
        let l = Loop {
            pieces: vec![
                Piece::line([0., 0.], [2., 0.]),
                Piece::line([2., 0.], [2., 1. - e]),
                Piece::line([2., 1. + e], [2., 2.]),
                Piece::line([2., 2.], [0., 2.]),
                Piece::line([0., 2.], [0., 0.]),
            ],
        };
        assert!(l.contains([1., 1.]) && !l.contains([-1., 1.]) && !l.contains([3., 1.]));
    }

    #[test]
    fn containment_beside_a_hollow_arc_and_in_a_circle() {
        // A square with a half disc bitten out of its top.
        let l = Loop {
            pieces: vec![
                Piece::line([0., 0.], [2., 0.]),
                Piece::line([2., 0.], [2., 2.]),
                arc([2., 2.], [0., 2.], [1., 2.], false),
                Piece::line([0., 2.], [0., 0.]),
            ],
        };
        assert!(!l.contains([1., 1.001]) && l.contains([1., 0.999]) && !l.contains([1., 2.5]));
        let c = Loop {
            pieces: vec![arc([5., 0.], [5., 0.], [3., 0.], true)],
        };
        for (p, want) in [
            ([3., 0.1], true),
            ([3., 1.99], true),
            ([3., -1.99], true),
            ([3., 2.01], false),
            ([4.9, 0.3], true),
        ] {
            assert_eq!(c.contains(p), want, "{p:?}");
        }
    }

    #[test]
    fn names_shapes_and_merges_split_lines() {
        let l = Loop::chain(vec![
            Piece::line([0., 0.], [1., 0.]),
            Piece::line([4., 3.], [0., 3.]),
            Piece::line([1., 0.], [4., 0.]),
            Piece::line([4., 0.], [4., 3.]),
            Piece::line([0., 3.], [0., 0.]),
        ])
        .unwrap();
        assert_eq!(
            l[0].named(),
            Some(Named::Rect {
                centre: [2., 1.5],
                width: 4.,
                height: 3.,
                corner: 0.,
                turn: 0.,
            })
        );
    }

    #[test]
    fn finds_outlines_that_cross_or_touch_themselves() {
        let crossed = Loop::path(&[[0., 0.], [9., 9.], [9., 0.], [0., 9.]]);
        assert!(crossed.crosses_itself());
        // A corner that comes round to the middle of a side.
        let touching = Loop::path(&[[0., 0.], [10., 0.], [10., 5.], [5., 0.], [0., 5.]]);
        assert!(touching.crosses_itself());
        let clear = Loop::path(&[[0., 0.], [10., 0.], [10., 5.], [5., 0.001], [0., 5.]]);
        assert!(!clear.crosses_itself());
        // Two rounds of a waist that meet in the middle, and two that nearly do.
        let waist = |r: f64| Loop {
            pieces: vec![
                Piece::line([-9., -5.], [-r, -5.]),
                arc([-r, -5.], [r, -5.], [0., -5.], false),
                Piece::line([r, -5.], [9., -5.]),
                Piece::line([9., -5.], [9., 5.]),
                Piece::line([9., 5.], [r, 5.]),
                arc([r, 5.], [-r, 5.], [0., 5.], false),
                Piece::line([-r, 5.], [-9., 5.]),
                Piece::line([-9., 5.], [-9., -5.]),
            ],
        };
        assert!(waist(5.).crosses_itself());
        assert!(waist(5.001).crosses_itself());
        assert!(!waist(4.999).crosses_itself());
        let spike = Loop::path(&[[0., 0.], [9., 0.], [9., 9.], [9., 5.], [0., 5.]]);
        assert!(spike.crosses_itself());
        assert_eq!(spike.tidied().pieces.len(), 4);
    }

    #[test]
    fn small_steps_and_sharp_or_tangent_corners_are_not_touches() {
        for step in [1e-3, 2e-4] {
            let l = Loop::path(&[
                [0., 0.],
                [9., 0.],
                [9., 3.],
                [9. + step, 3.],
                [9. + step, 6.],
                [0., 6.],
            ]);
            assert!(!l.crosses_itself(), "{step}");
        }
        // A skin as thin as the last decimal written, over a slot.
        let skin = |thick: f64| {
            Loop::path(&[
                [0., 0.],
                [2., 0.],
                [2., 6. - thick],
                [6., 6. - thick],
                [6., 0.],
                [9., 0.],
                [9., 6.],
                [0., 6.],
            ])
        };
        assert!(!skin(1e-6).crosses_itself());
        assert!(skin(1e-7).crosses_itself());
        // A point 0.001 mm long and 0.0001 mm wide, which tidying keeps.
        let point = Loop::path(&[
            [0., 0.],
            [9., 0.],
            [9., 3.],
            [9.001, 3.00005],
            [9., 3.0001],
            [9., 6.],
            [0., 6.],
        ]);
        assert!(!point.crosses_itself());
        // The same with its pieces listed backwards, as a mirrored outline has them.
        let mirrored = Loop {
            pieces: point.pieces.iter().rev().copied().collect(),
        };
        assert!(!mirrored.crosses_itself());
        assert_eq!(point.tidied().pieces.len(), 7);
        let sharp = Loop::path(&[[0., 0.], [100., 0.], [0., 0.1]]);
        assert!(!sharp.crosses_itself());
        for r in [0.05, 1., 40., 3000.] {
            let l = rect_loop([1., 2.], 4. * r, 3. * r, r, 0.);
            assert!(!l.crosses_itself(), "corner {r}");
        }
        // A crescent whose tip comes to a point where its two circles touch.
        let crescent = Loop {
            pieces: vec![
                arc([10., 0.], [-10., 0.], [0., 0.], true),
                arc([-10., 0.], [10., 0.], [0., 0.], true),
            ],
        };
        assert!(!crescent.crosses_itself());
    }

    /// Every order of up to seven pieces.
    fn orders(pieces: &[Piece]) -> Vec<Vec<Piece>> {
        if pieces.len() < 2 {
            return vec![pieces.to_vec()];
        }
        (0..pieces.len())
            .flat_map(|i| {
                let mut rest = pieces.to_vec();
                let first = rest.remove(i);
                orders(&rest).into_iter().map(move |mut o| {
                    o.push(first);
                    o
                })
            })
            .collect()
    }

    /// Outlines that touch come apart as they went in, whatever order their pieces are in.
    fn comes_apart(name: &str, outlines: &[Vec<Piece>]) {
        let want: Vec<Loop> = outlines
            .iter()
            .flat_map(|o| Loop::chain(o.clone()).unwrap())
            .collect();
        assert_eq!(want.len(), outlines.len());
        for pieces in orders(&outlines.concat()) {
            let got = Loop::chain(pieces).unwrap_or_else(|| panic!("{name}"));
            assert_eq!(got.len(), want.len(), "{name}");
            for w in &want {
                let found = |g: &Loop| g.same(w) && (g.area() - w.area()).abs() < 1e-9;
                assert!(got.iter().any(found), "{name}: {got:?}");
            }
        }
    }

    /// A circle in two halves, from where it crosses the x axis nearest or farthest along it.
    fn halves(from: f64, to: f64, ccw: bool) -> Vec<Piece> {
        let c = [f64::midpoint(from, to), 0.];
        vec![
            arc([from, 0.], [to, 0.], c, ccw),
            arc([to, 0.], [from, 0.], c, ccw),
        ]
    }

    #[test]
    fn a_side_that_runs_back_along_the_last_is_found() {
        let shape = |points: &[P2]| {
            let next = points.iter().cycle().skip(1);
            let pieces = points.iter().zip(next).map(|(a, b)| Piece::line(*a, *b));
            Loop {
                pieces: pieces.collect(),
            }
        };
        assert!(shape(&[[0., 0.], [4., 0.], [1., 0.], [1., 3.]]).crosses_itself());
        // A sharp point isn't one, and neither is a side in two parts.
        assert!(!shape(&[[0., 0.], [4., 0.], [0., 0.001]]).crosses_itself());
        assert!(!shape(&[[0., 0.], [2., 0.], [4., 0.], [4., 3.]]).crosses_itself());
    }

    #[test]
    fn chain_takes_apart_outlines_that_touch_in_any_order() {
        // The inside of a wall, split at the origin.
        let wall = vec![
            Piece::line([0., -30.], [0., 0.]),
            Piece::line([0., 0.], [0., 30.]),
            Piece::line([0., 30.], [60., 0.]),
            Piece::line([60., 0.], [0., -30.]),
        ];
        let whole = vec![arc([0., 0.], [0., 0.], [2., 0.], true)];
        // Half a crescent, whose tip is at the origin, and its mirror image.
        let horn = vec![
            arc([0., 0.], [20., 0.], [10., 0.], true),
            Piece::line([20., 0.], [8., 0.]),
            arc([8., 0.], [0., 0.], [4., 0.], false),
        ];
        let tip = |y: f64| {
            vec![
                arc([0., 0.], [10., -10. * y], [10., 0.], y > 0.),
                Piece::line([10., -10. * y], [4., -4. * y]),
                arc([4., -4. * y], [0., 0.], [4., 0.], y < 0.),
            ]
        };
        let turned = |o: Vec<Piece>| o.into_iter().rev().map(Piece::reversed).collect();
        let upper: Vec<Piece> = turned(tip(-1.));
        assert!(Loop::chain(upper.clone()).unwrap()[0].area() > 0.);
        // A spike along the wall, about 1e-3 radians wide.
        let needle = vec![
            Piece::line([0., 0.], [0.001, -20.]),
            Piece::line([0.001, -20.], [0.021, -20.]),
            Piece::line([0.021, -20.], [0., 0.]),
        ];
        comes_apart("post", &[wall.clone(), whole.clone()]);
        comes_apart("split post", &[wall.clone(), halves(0., 4., true)]);
        comes_apart("horn on a wall", &[wall.clone(), horn.clone()]);
        comes_apart("horn on a circle", &[horn.clone(), halves(-6., 0., true)]);
        comes_apart("circle in a horn", &[horn, halves(0., 3., true)]);
        comes_apart("tip to tip", &[tip(1.), upper]);
        comes_apart("needle on a wall", &[wall.clone(), needle]);
        let bore = vec![arc([0., 0.], [0., 0.], [-5., 0.], false)];
        comes_apart("three at once", &[wall, halves(0., 4., true), bore]);
    }

    #[test]
    fn chain_reads_a_post_that_touches_two_walls() {
        // The post joins the touches both ways, and each outline carries straight on.
        let (a, b) = ([0., 5.], [10., 5.]);
        let room = vec![
            Piece::line([0., 0.], a),
            Piece::line(a, [0., 9.]),
            Piece::line([0., 9.], [10., 9.]),
            Piece::line([10., 9.], b),
            Piece::line(b, [10., 0.]),
            Piece::line([10., 0.], [0., 0.]),
        ];
        let post = vec![arc(a, b, [5., 5.], true), arc(b, a, [5., 5.], true)];
        let want = Loop::chain(room.clone()).unwrap()[0].area();
        let mut all = [room, post].concat();
        for _ in 0..all.len() {
            all.rotate_left(1);
            let got = Loop::chain(all.clone()).unwrap();
            assert_eq!(got.len(), 2);
            assert!((got[0].area() - want).abs() < 1e-9 && got[1].named().is_some());
        }
    }

    #[test]
    fn chain_refuses_outlines_that_meet_at_a_corner() {
        let square = |x: f64, y: f64| {
            let p = [[x, y], [x + 2., y], [x + 2., y + 2.], [x, y + 2.]];
            (0..4).map(move |i| Piece::line(p[i], p[(i + 1) % 4]))
        };
        assert!(Loop::chain(square(0., 0.).chain(square(2., 2.)).collect()).is_none());
        // Nor does a corner against the middle of a wall have a way that runs straight back.
        let mut wall: Vec<Piece> = square(0., 0.).collect();
        wall[1] = Piece::line([2., 0.], [2., 1.]);
        wall.push(Piece::line([2., 1.], [2., 2.]));
        let tip = [[2., 1.], [3., 0.], [4., 1.], [3., 2.]];
        wall.extend((0..4).map(|i| Piece::line(tip[i], tip[(i + 1) % 4])));
        assert!(Loop::chain(wall).is_none());
    }

    #[test]
    fn refuses_degenerate_straight_loops() {
        assert!(
            Loop::chain(vec![
                Piece::line([0., 0.], [5., 0.]),
                Piece::line([5., 0.], [0., 0.])
            ])
            .is_none()
        );
        assert!(Loop::chain(vec![Piece::line([1., 2.], [1., 2.])]).is_none());
    }

    #[test]
    fn chain_open_does_not_backtrack_when_run_exits_away_from_cap() {
        // A top-crown arc run whose tangents at both ends point straight down (-y) while
        // the open cut side is above (+y): closing must go straight up to the cap, never
        // down to y = -1 and back up over itself.
        let crown = vec![
            arc([1.5, 4.6], [0., 6.1], [0., 4.6], true),
            arc([0., 6.1], [-1.5, 4.6], [0., 4.6], true),
        ];
        let loops = Loop::chain_open(crown, [-1.5, 0.], [1.5, 6.1]).unwrap();
        assert_eq!(loops.len(), 1);
        let pieces = &loops[0].pieces;
        // Every vertex stays at y >= 4.6 (no spike down to y = -1).
        for p in pieces {
            assert!(
                p.start[1] >= 4.6 - JOIN && p.end[1] >= 4.6 - JOIN,
                "backtracking spike below crown: {p:?}"
            );
        }
        assert!(loops[0].contains([0., 6.5]));
        assert!(!loops[0].contains([0., 2.0]));

        // Slightly tilted inward exit (~2 degrees) must NOT trigger the anti-parallel shortcut
        // and must still cover the box corner without cutting across the crown arc.
        let tilt = 2.0_f64.to_radians();
        let r = 1.5;
        let cy = 4.6;
        let s = [r * (-tilt).cos(), cy + r * (-tilt).sin()];
        let e = [
            r * (std::f64::consts::PI + tilt).cos(),
            cy + r * (std::f64::consts::PI + tilt).sin(),
        ];
        let wide = vec![
            arc(s, [0., cy + r], [0., cy], true),
            arc([0., cy + r], e, [0., cy], true),
        ];
        let wide_loops = Loop::chain_open(wide, [-1.5, 0.], [1.5, cy + r]).unwrap();
        assert_eq!(wide_loops.len(), 1);
        assert!(wide_loops[0].contains([0., cy + r + 0.5]));
        assert!(!wide_loops[0].contains([0., 2.0]));

        // Asymmetric run where only the end exits straight down (-n) while the start exits right.
        let asym = vec![
            Piece::line([1.5, 5.5], [0., 5.5]),
            arc([0., 5.5], [-1.5, 4.0], [0., 4.0], true),
        ];
        let asym_loops = Loop::chain_open(asym, [-1.5, 0.], [1.5, 5.5]).unwrap();
        assert_eq!(asym_loops.len(), 1);
        assert!(asym_loops[0].contains([-1.0, 6.0]));
        assert!(!asym_loops[0].contains([0., 2.0]));
    }

    #[test]
    fn chain_open_closes_opposing_parallel_slot_walls_into_cw_cut() {
        // Two opposing slanted walls of an 8 mm wide through-slot (empty slot lies to the
        // right of both directed walls): top goes left->right, bottom goes right->left.
        let top = Piece::line([-100., 1419.8], [100., 1433.1]);
        let bot = Piece::line([100., 1425.1], [-100., 1411.8]);
        let loops = Loop::chain_open(vec![top, bot], [-200., 1300.], [200., 1560.]).unwrap();
        assert_eq!(loops.len(), 1);
        let slot = &loops[0];
        // CW winding (negative area => subtractive cut).
        assert!(
            slot.area() < 0.,
            "expected CW cut loop, area={}",
            slot.area()
        );
        assert!(slot.contains([0., 1422.5]));
        assert!(slot.contains([-190., 1410.]));
        assert!(slot.contains([190., 1435.]));
        assert!(!slot.contains([0., 1440.]));
        assert!(!slot.contains([0., 1405.]));

        // Reversed walls (solid on left, open outside on right) must NOT pair into a single cut.
        let rev = Loop::chain_open(
            vec![
                Piece::line([100., 1433.1], [-100., 1419.8]),
                Piece::line([-100., 1411.8], [100., 1425.1]),
            ],
            [-200., 1300.],
            [200., 1560.],
        )
        .unwrap();
        assert_eq!(rev.len(), 2);

        // Diagonal 45-degree through-slot exiting near the (100, 100) corner of [0, 100]^2:
        // the closing cap must clear the entire corner (99.5, 99.5) without cutting inside [lo, hi].
        let diag_top = Piece::line([40., 80.], [60., 100.]);
        let diag_bot = Piece::line([100., 60.], [80., 40.]);
        let diag_loops =
            Loop::chain_open(vec![diag_top, diag_bot], [0., 0.], [100., 100.]).unwrap();
        assert_eq!(diag_loops.len(), 1);
        assert!(diag_loops[0].area() < 0.);
        assert!(diag_loops[0].contains([99.5, 99.5]));
        assert!(diag_loops[0].contains([81., 81.]));
        assert!(!diag_loops[0].contains([20., 90.]));

        // Bent/curved multi-piece chains whose endpoints happen to be parallel must NOT pair.
        let bent0 = vec![
            Piece::line([0., 20.], [10., 20.]),
            Piece::line([10., 20.], [10., 5.]),
            Piece::line([10., 5.], [20., 5.]),
        ];
        let bent1 = vec![
            Piece::line([20., 0.], [10., 0.]),
            Piece::line([10., 0.], [10., 15.]),
            Piece::line([10., 15.], [0., 15.]),
        ];
        let mut bent = bent0;
        bent.extend(bent1);
        let bent_loops = Loop::chain_open(bent, [-50., -50.], [50., 50.]).unwrap();
        assert_eq!(bent_loops.len(), 2);
    }

    #[test]
    fn chain_open_closes_two_wall_cutaway_wedge_into_cw_cut() {
        // Two non-parallel straight open walls of a cutaway V-wedge through a hollow ring:
        // left wall runs inward toward apex (0, -100), right wall runs outward from (0, -100),
        // with empty cut interior on the right of both walls.
        let left = Piece::line([-330., -500.], [-165., -300.]);
        let right = Piece::line([165., -300.], [330., -500.]);
        let loops = Loop::chain_open(vec![left, right], [-400., -400.], [400., 400.]).unwrap();
        assert_eq!(loops.len(), 1);
        let wedge = &loops[0];
        assert!(
            wedge.area() < 0.,
            "expected CW cutaway wedge, area={}",
            wedge.area()
        );
        assert!(wedge.contains([0., -350.]));
        assert!(wedge.contains([0., -200.]));
        assert!(!wedge.contains([0., 0.]));
        assert!(!wedge.contains([350., 0.]));

        // Reversed walls (solid inside the wedge, left turn at apex) must NOT merge into a wedge.
        let rev = Loop::chain_open(
            vec![
                Piece::line([-165., -300.], [-330., -500.]),
                Piece::line([330., -500.], [165., -300.]),
            ],
            [-400., -400.],
            [400., 400.],
        )
        .unwrap();
        assert_eq!(rev.len(), 2);
    }

    #[test]
    fn names_axis_aligned_and_rotated_ellipses_and_rejects_non_ellipses() {
        let sample_ellipse = |c: P2, rx: f64, ry: f64, deg: f64, n: usize| -> Loop {
            let (st, ct) = deg.to_radians().sin_cos();
            let pts: Vec<P2> = (0..n)
                .map(|k| {
                    let th = (k as f64) * std::f64::consts::TAU / (n as f64);
                    let lx = rx * th.cos();
                    let ly = ry * th.sin();
                    [c[0] + lx * ct - ly * st, c[1] + lx * st + ly * ct]
                })
                .collect();
            Loop {
                pieces: (0..n)
                    .map(|k| Piece {
                        curve: 1,
                        ..Piece::line(pts[k], pts[(k + 1) % n])
                    })
                    .collect(),
            }
        };

        // Axis-aligned horizontal ellipse.
        let e1 = sample_ellipse([2., -3.], 10., 6., 0., 64);
        match e1.named() {
            Some(Named::Ellipse {
                centre,
                width,
                height,
                turn,
            }) => {
                assert!((centre[0] - 2.).abs() < 1e-6 && (centre[1] + 3.).abs() < 1e-6);
                assert!((width - 20.).abs() < 1e-5 && (height - 12.).abs() < 1e-5);
                assert_eq!(turn, 0.);
            }
            other => panic!("expected axis-aligned ellipse, got {other:?}"),
        }

        // Axis-aligned vertical ellipse (ry > rx -> still turn == 0, width < height).
        let e2 = sample_ellipse([0., 0.], 4., 9., 0., 64);
        match e2.named() {
            Some(Named::Ellipse {
                width,
                height,
                turn,
                ..
            }) => {
                assert!((width - 8.).abs() < 1e-5 && (height - 18.).abs() < 1e-5);
                assert_eq!(turn, 0.);
            }
            other => panic!("expected vertical ellipse, got {other:?}"),
        }

        // Rotated off-centre ellipse.
        let e3 = sample_ellipse([5., 7.], 8., 4., 30., 64);
        match e3.named() {
            Some(Named::Ellipse {
                centre,
                width,
                height,
                turn,
            }) => {
                assert!((centre[0] - 5.).abs() < 1e-6 && (centre[1] - 7.).abs() < 1e-6);
                assert!((width - 16.).abs() < 1e-5 && (height - 8.).abs() < 1e-5);
                assert!((turn - 30.).abs() < 1e-4, "turn={turn}");
            }
            other => panic!("expected rotated ellipse, got {other:?}"),
        }

        // Circle sampled as curve -> NOT classified as an ellipse.
        assert_eq!(sample_ellipse([0., 0.], 5., 5., 0., 64).named(), None);

        // Noisy near-circle (rx = 50.0003, ry = 50.0) -> rejected (no noise-dominated angle).
        assert_eq!(
            sample_ellipse([0., 0.], 50.0003, 50., 17., 64).named(),
            None
        );

        // Negative rotation (-30°), +45°, -45°, ±90°, CW loop, coarse (n = 32), high-aspect (10:1),
        // and split multi-curve IDs (curve 1 + curve 2).
        for (rx, ry, deg, n) in [
            (10., 5., -30., 64),
            (10., 5., 45., 64),
            (10., 5., -45., 64),
            (10., 5., 90., 64),
            (10., 5., -90., 64),
            (10., 6., 0., 32),
            (20., 2., 15., 32),
        ] {
            let e = sample_ellipse([1., -2.], rx, ry, deg, n);
            match e.named() {
                Some(Named::Ellipse {
                    centre,
                    width,
                    height,
                    turn,
                }) => {
                    assert!((centre[0] - 1.).abs() < 1e-5 && (centre[1] + 2.).abs() < 1e-5);
                    if deg.abs() == 90. {
                        assert_eq!(turn, 0.);
                        assert!((width - 2. * ry).abs() < 1e-4 && (height - 2. * rx).abs() < 1e-4);
                    } else {
                        assert!((turn - deg).abs() < 1e-3, "deg={deg}, turn={turn}");
                        assert!((width - 2. * rx).abs() < 1e-4 && (height - 2. * ry).abs() < 1e-4);
                    }
                }
                other => panic!("failed for ({rx}, {ry}, {deg}, {n}): {other:?}"),
            }
        }

        // CW orientation + split across two curve IDs.
        let mut cw = sample_ellipse([0., 0.], 12., 7., -20., 40);
        cw.pieces = cw.pieces.iter().rev().map(|p| p.reversed()).collect();
        for (idx, p) in cw.pieces.iter_mut().enumerate() {
            p.curve = if idx < 20 { 1 } else { 2 };
        }
        assert!(matches!(
            cw.named(),
            Some(Named::Ellipse { turn, .. }) if (turn + 20.).abs() < 1e-3
        ));

        // Egg-shaped non-ellipse -> rejected.
        let egg_pts: Vec<P2> = (0..64)
            .map(|k| {
                let th = (k as f64) * std::f64::consts::TAU / 64.;
                let r_scale = 1. + 0.15 * th.cos();
                [10. * th.cos(), 6. * th.sin() * r_scale]
            })
            .collect();
        let egg = Loop {
            pieces: (0..64)
                .map(|k| Piece {
                    curve: 1,
                    ..Piece::line(egg_pts[k], egg_pts[(k + 1) % 64])
                })
                .collect(),
        };
        assert_eq!(egg.named(), None);

        // Superellipse (|x/10|^4 + |y/6|^4 = 1) -> rejected.
        let super_pts: Vec<P2> = (0..64)
            .map(|k| {
                let th = (k as f64) * std::f64::consts::TAU / 64.;
                let (s, c) = th.sin_cos();
                [
                    10. * c.signum() * c.abs().sqrt(),
                    6. * s.signum() * s.abs().sqrt(),
                ]
            })
            .collect();
        let super_loop = Loop {
            pieces: (0..64)
                .map(|k| Piece {
                    curve: 1,
                    ..Piece::line(super_pts[k], super_pts[(k + 1) % 64])
                })
                .collect(),
        };
        assert_eq!(super_loop.named(), None);
    }

    #[test]
    fn names_ngons_and_rotated_rects_sharp_and_rounded_and_rejects_irregulars() {
        // 1. Sharp & rounded ngons for n = 3, 5, 6, 8 (CCW and CW, canonical & turned).
        for (sides, across, centre, turn, corner) in [
            (3, 10., [0., 0.], 0., 0.),
            (5, 12., [4., -3.], 18., 0.),
            (6, 10., [20., 5.], 0., 0.),
            (6, 10., [60., 0.], 30., 1.),
            (8, 16., [-5., 2.], 12.5, 1.5),
        ] {
            let l = ngon_loop(sides, across, centre, turn, corner);
            match l.named() {
                Some(Named::Ngon {
                    sides: s,
                    across: a,
                    centre: c,
                    turn: t,
                    corner: cr,
                }) => {
                    assert_eq!(s, sides);
                    assert!((a - across).abs() < JOIN, "{a} vs {across}");
                    assert!(dist(c, centre) < JOIN, "{c:?} vs {centre:?}");
                    assert!((t - turn).abs() < 1e-3, "{t} vs {turn}");
                    assert!((cr - corner).abs() < JOIN, "{cr} vs {corner}");
                }
                other => panic!("expected Ngon for n={sides}: {other:?}"),
            }
            // CW orientation must recognize identically.
            let cw = Loop {
                pieces: l.pieces.iter().rev().map(|p| p.reversed()).collect(),
            };
            assert!(matches!(cw.named(), Some(Named::Ngon { sides: s, .. }) if s == sides));
        }

        // 2. Rotated sharp & rounded rectangles (including negative turn and rotated square).
        for (centre, w, h, corner, turn) in [
            ([10., -5.], 12., 6., 0., 30.),
            ([100., 0.], 12., 6., 1., -30.),
            ([0., 0.], 8., 8., 0., 45.),
            ([3., 4.], 10., 10., 1.5, 22.5),
        ] {
            let l = rect_loop(centre, w, h, corner, turn);
            match l.named() {
                Some(Named::Rect {
                    centre: c,
                    width,
                    height,
                    corner: cr,
                    turn: t,
                }) => {
                    assert!(dist(c, centre) < JOIN);
                    assert!((width - w).abs() < JOIN);
                    assert!((height - h).abs() < JOIN);
                    assert!((cr - corner).abs() < JOIN);
                    assert!((t - turn).abs() < 1e-3, "{t} vs {turn}");
                }
                other => panic!("expected rotated Rect: {other:?}"),
            }
        }

        // 3. Reject irregular polygons (parallelogram, stretched hex, concave rounded rect).
        let parallelogram = Loop {
            pieces: vec![
                Piece::line([0., 0.], [10., 0.]),
                Piece::line([10., 0.], [12., 6.]),
                Piece::line([12., 6.], [2., 6.]),
                Piece::line([2., 6.], [0., 0.]),
            ],
        };
        assert_eq!(parallelogram.named(), None);

        let mut stretched_hex = ngon_loop(6, 10., [0., 0.], 0., 0.);
        for p in &mut stretched_hex.pieces {
            p.start[0] *= 1.1;
            p.end[0] *= 1.1;
        }
        assert_eq!(stretched_hex.named(), None);

        // Concave (inward-bowing) 8-piece cutout square must be rejected as rounded rect.
        let inward = Loop {
            pieces: vec![
                Piece::line([2., 0.], [8., 0.]),
                Piece {
                    start: [8., 0.],
                    end: [10., 2.],
                    bow: Some(Bow {
                        centre: [10., 0.],
                        ccw: false,
                    }),
                    curve: 0,
                },
                Piece::line([10., 2.], [10., 8.]),
                Piece {
                    start: [10., 8.],
                    end: [8., 10.],
                    bow: Some(Bow {
                        centre: [10., 10.],
                        ccw: false,
                    }),
                    curve: 0,
                },
                Piece::line([8., 10.], [2., 10.]),
                Piece {
                    start: [2., 10.],
                    end: [0., 8.],
                    bow: Some(Bow {
                        centre: [0., 10.],
                        ccw: false,
                    }),
                    curve: 0,
                },
                Piece::line([0., 8.], [0., 2.]),
                Piece {
                    start: [0., 2.],
                    end: [2., 0.],
                    bow: Some(Bow {
                        centre: [0., 0.],
                        ccw: false,
                    }),
                    curve: 0,
                },
            ],
        };
        assert_eq!(inward.named(), None);

        // 4. Additional edge cases: sharp octagon (8 lines), rounded triangle (6 pieces),
        // CW rotated rect, arc-first ordering, w < h canonicalization, n = 24 vs n = 25,
        // pentagram {5/2} star rejection, large & tiny concave cutouts, and ngon_loop clamping.
        let oct = ngon_loop(8, 20., [0., 0.], 0., 0.);
        assert!(matches!(
            oct.named(),
            Some(Named::Ngon { sides: 8, corner, turn, .. }) if corner == 0. && turn == 0.
        ));
        let tri_round = ngon_loop(3, 12., [1., -2.], 15., 1.5);
        assert!(matches!(
            tri_round.named(),
            Some(Named::Ngon { sides: 3, corner, turn, .. })
                if (corner - 1.5).abs() < JOIN && (turn - 15.).abs() < 1e-3
        ));
        // Arc-first piece ordering on rounded rotated rect and rounded ngon.
        let mut rrect = rect_loop([5., 5.], 6., 12., 1., 30.);
        rrect.pieces.rotate_left(1); // starts on an arc
        assert!(matches!(
            rrect.named(),
            Some(Named::Rect { width, height, corner, turn, .. })
                if (width - 12.).abs() < JOIN
                    && (height - 6.).abs() < JOIN
                    && (corner - 1.).abs() < JOIN
                    && (turn + 60.).abs() < 1e-3
        ));
        let cw_rrect = Loop {
            pieces: rrect.pieces.iter().rev().map(|p| p.reversed()).collect(),
        };
        assert!(matches!(cw_rrect.named(), Some(Named::Rect { .. })));

        let n24 = ngon_loop(24, 30., [0., 0.], 0., 0.);
        assert!(matches!(n24.named(), Some(Named::Ngon { sides: 24, .. })));
        let n25 = ngon_loop(25, 30., [0., 0.], 0., 0.);
        assert_eq!(n25.named(), None);

        // Pentagram {5/2} star polygon (equal edge lengths & circumradius, wrong area) -> rejected.
        let star_verts: Vec<P2> = (0..5)
            .map(|k| {
                let a = (k * 2) as f64 * std::f64::consts::TAU / 5.;
                [10. * a.cos(), 10. * a.sin()]
            })
            .collect();
        let star = Loop {
            pieces: (0..5)
                .map(|k| Piece::line(star_verts[k], star_verts[(k + 1) % 5]))
                .collect(),
        };
        assert_eq!(star.named(), None);

        // 100x100 axis-aligned square with r=1 inward-bowing concave cutouts -> rejected.
        let big_inward = Loop {
            pieces: vec![
                Piece::line([1., 0.], [99., 0.]),
                Piece {
                    start: [99., 0.],
                    end: [100., 1.],
                    bow: Some(Bow {
                        centre: [100., 0.],
                        ccw: false,
                    }),
                    curve: 0,
                },
                Piece::line([100., 1.], [100., 99.]),
                Piece {
                    start: [100., 99.],
                    end: [99., 100.],
                    bow: Some(Bow {
                        centre: [100., 100.],
                        ccw: false,
                    }),
                    curve: 0,
                },
                Piece::line([99., 100.], [1., 100.]),
                Piece {
                    start: [1., 100.],
                    end: [0., 99.],
                    bow: Some(Bow {
                        centre: [0., 100.],
                        ccw: false,
                    }),
                    curve: 0,
                },
                Piece::line([0., 99.], [0., 1.]),
                Piece {
                    start: [0., 1.],
                    end: [1., 0.],
                    bow: Some(Bow {
                        centre: [0., 0.],
                        ccw: false,
                    }),
                    curve: 0,
                },
            ],
        };
        assert_eq!(big_inward.named(), None);

        // Rotated tiny concave cutout (r = 0.00015) -> rejected by arc-winding check.
        let r_tiny = 0.00015;
        let (s30, c30) = 30.0_f64.to_radians().sin_cos();
        let rot30 = |p: P2| [p[0] * c30 - p[1] * s30, p[0] * s30 + p[1] * c30];
        let tiny_inward = Loop {
            pieces: vec![
                Piece::line(rot30([r_tiny, 0.]), rot30([10. - r_tiny, 0.])),
                Piece {
                    start: rot30([10. - r_tiny, 0.]),
                    end: rot30([10., r_tiny]),
                    bow: Some(Bow {
                        centre: rot30([10., 0.]),
                        ccw: false,
                    }),
                    curve: 0,
                },
                Piece::line(rot30([10., r_tiny]), rot30([10., 10. - r_tiny])),
                Piece {
                    start: rot30([10., 10. - r_tiny]),
                    end: rot30([10. - r_tiny, 10.]),
                    bow: Some(Bow {
                        centre: rot30([10., 10.]),
                        ccw: false,
                    }),
                    curve: 0,
                },
                Piece::line(rot30([10. - r_tiny, 10.]), rot30([r_tiny, 10.])),
                Piece {
                    start: rot30([r_tiny, 10.]),
                    end: rot30([0., 10. - r_tiny]),
                    bow: Some(Bow {
                        centre: rot30([0., 10.]),
                        ccw: false,
                    }),
                    curve: 0,
                },
                Piece::line(rot30([0., 10. - r_tiny]), rot30([0., r_tiny])),
                Piece {
                    start: rot30([0., r_tiny]),
                    end: rot30([r_tiny, 0.]),
                    bow: Some(Bow {
                        centre: rot30([0., 0.]),
                        ccw: false,
                    }),
                    curve: 0,
                },
            ],
        };
        assert_eq!(tiny_inward.named(), None);

        // `ngon_loop` clamps corner > across / 2 and handles across == 0 cleanly.
        let clamped = ngon_loop(6, 10., [0., 0.], 0., 8.);
        let (clo, chi) = clamped.bounds();
        assert!(chi[0] <= 5. + 1e-9 && clo[0] >= -5. - 1e-9);
        assert!(ngon_loop(6, 0., [0., 0.], 0., 0.).pieces.is_empty());
    }

    #[test]
    fn radial_recognizes_fins_notches_lobes_scallops_and_rejects_irregulars() {
        // 1. Rectangular fins (+), notches (-), circular lobes (+), scallops (-),
        // including offset centres, non-zero turns, CW orientation, and rotated piece order.
        let cases = [
            Radial {
                centre: [0., 0.],
                diameter: 150.,
                adds: true,
                count: 24,
                turn: 0.,
                feature: RadialFeature::Rect {
                    len: 16.,
                    width: 4.,
                    offset: 78.,
                },
            },
            Radial {
                centre: [15., -10.],
                diameter: 60.,
                adds: false,
                count: 6,
                turn: 15.,
                feature: RadialFeature::Rect {
                    len: 10.,
                    width: 4.,
                    offset: 29.,
                },
            },
            Radial {
                centre: [5., 2.],
                diameter: 40.,
                adds: true,
                count: 8,
                turn: 22.5,
                feature: RadialFeature::Circle {
                    diameter: 8.,
                    offset: 20.,
                },
            },
            Radial {
                centre: [0., 0.],
                diameter: 30.,
                adds: false,
                count: 8,
                turn: 0.,
                feature: RadialFeature::Circle {
                    diameter: 6.,
                    offset: 15.,
                },
            },
        ];
        for rad in cases {
            let base = radial_loop(&rad);
            assert!(!base.pieces.is_empty());
            let phases = match rad.feature {
                RadialFeature::Rect { .. } => 4,
                RadialFeature::Circle { .. } => 2,
            };
            // Shift piece start index through every phase (0..4 for Rect, 0..2 for Circle).
            for shift in 0..phases {
                let mut l = base.clone();
                l.pieces.rotate_left(shift);
                let got = l
                    .radial()
                    .unwrap_or_else(|| panic!("missed radial (shift {shift}): {rad:?}"));
                assert_eq!(got.adds, rad.adds);
                assert_eq!(got.count, rad.count);
                assert!((got.diameter - rad.diameter).abs() < JOIN);
                assert!(dist(got.centre, rad.centre) < JOIN);
                assert!((got.turn - rad.turn).abs() < 1e-3);
                assert!(radial_loop(&got.tidied()).same(&l));
            }

            // CW orientation must recognize identically.
            let cw = Loop {
                pieces: base.pieces.iter().rev().map(|p| p.reversed()).collect(),
            };
            let got_cw = cw.radial().expect("CW radial");
            assert_eq!(got_cw.adds, rad.adds);
            assert_eq!(got_cw.count, rad.count);
        }

        // 2. Reject uneven fin width and tapered/trapezoidal fins.
        let mut uneven = radial_loop(&cases[0]);
        uneven.pieces[1].end[1] += 0.5;
        uneven.pieces[2].start[1] += 0.5;
        assert_eq!(uneven.radial(), None);

        let mut tapered = radial_loop(&cases[0]);
        for m in 0..cases[0].count {
            let i = 4 * m + 1;
            let mid = tapered.pieces[i].at(0.5);
            tapered.pieces[i].start = [
                0.5 * (tapered.pieces[i].start[0] + mid[0]),
                0.5 * (tapered.pieces[i].start[1] + mid[1]),
            ];
            tapered.pieces[i].end = [
                0.5 * (tapered.pieces[i].end[0] + mid[0]),
                0.5 * (tapered.pieces[i].end[1] + mid[1]),
            ];
            tapered.pieces[4 * m].end = tapered.pieces[i].start;
            tapered.pieces[4 * m + 2].start = tapered.pieces[i].end;
        }
        assert_eq!(tapered.radial(), None);

        // 3. Reject invalid radial_loop parameters:
        // - too few fins (count < 3)
        // - adds=true with x_out <= r (cuts inside base circle)
        // - adds=true with x_in <= -x_hit (pokes out opposite side of base circle)
        // - adds=false with x_in <= min_x_in (notches collide inside circle)
        // - Circle with offset <= |r - r2|, offset >= r + r2, or overlapping adjacent lobes
        // - Tiny base-arc chord length <= JOIN (would degenerate to full 360 deg arc)
        assert!(
            radial_loop(&Radial {
                count: 2,
                ..cases[0]
            })
            .pieces
            .is_empty()
        );
        assert!(
            radial_loop(&Radial {
                centre: [0., 0.],
                diameter: 100.,
                adds: true,
                count: 6,
                turn: 0.,
                feature: RadialFeature::Rect {
                    len: 9.,
                    width: 20.,
                    offset: 45., // x_out = 49.5 <= r = 50
                },
            })
            .pieces
            .is_empty()
        );
        assert!(
            radial_loop(&Radial {
                centre: [0., 0.],
                diameter: 100.,
                adds: true,
                count: 5,
                turn: 0.,
                feature: RadialFeature::Rect {
                    len: 120.,
                    width: 10.,
                    offset: 5., // x_in = -55 <= -x_hit
                },
            })
            .pieces
            .is_empty()
        );
        assert!(
            radial_loop(&Radial {
                centre: [0., 0.],
                diameter: 20.,
                adds: false,
                count: 6,
                turn: 0.,
                feature: RadialFeature::Rect {
                    len: 20.,
                    width: 4.,
                    offset: 10., // x_in = 0 <= min_x_in
                },
            })
            .pieces
            .is_empty()
        );
        assert!(
            radial_loop(&Radial {
                centre: [0., 0.],
                diameter: 40.,
                adds: true,
                count: 8,
                turn: 0.,
                feature: RadialFeature::Circle {
                    diameter: 16.,
                    offset: 20., // 2*offset*sin(pi/8) = 15.31 <= 16 (adjacent lobes overlap)
                },
            })
            .pieces
            .is_empty()
        );
        assert!(
            radial_loop(&Radial {
                centre: [0., 0.],
                diameter: 40.,
                adds: true,
                count: 6,
                turn: 0.,
                feature: RadialFeature::Circle {
                    diameter: 8.,
                    offset: 16., // offset == r - r2 (tangent, no intersection)
                },
            })
            .pieces
            .is_empty()
        );
        let r_tiny = 0.5_f64;
        let step_12 = std::f64::consts::TAU / 12.;
        let half_ang = (step_12 - 1.5e-4) / 2.;
        assert!(
            radial_loop(&Radial {
                centre: [0., 0.],
                diameter: 2. * r_tiny,
                adds: true,
                count: 12,
                turn: 0.,
                feature: RadialFeature::Rect {
                    len: 0.4,
                    width: 2. * r_tiny * half_ang.sin(),
                    offset: 0.6,
                },
            })
            .pieces
            .is_empty()
        );
    }

    #[test]
    fn slot_rejects_coincident_centres_and_mismatched_line_length() {
        // Two concentric arcs with two tiny connecting chords (e.g. a clipped circle) must
        // never emit a degenerate `Named::Slot` with `from == to`.
        let r = 20.0_f64;
        let eps = 0.05_f64;
        let y = (r * r - eps * eps).sqrt();
        let concentric = Loop {
            pieces: vec![
                Piece {
                    start: [eps, -y],
                    end: [eps, y],
                    bow: Some(Bow {
                        centre: [0., 0.],
                        ccw: true,
                    }),
                    curve: 0,
                },
                Piece::line([eps, y], [-eps, y]),
                Piece {
                    start: [-eps, y],
                    end: [-eps, -y],
                    bow: Some(Bow {
                        centre: [0., 0.],
                        ccw: true,
                    }),
                    curve: 0,
                },
                Piece::line([-eps, -y], [eps, -y]),
            ],
        };
        assert!(!matches!(concentric.named(), Some(Named::Slot { .. })));

        // A genuine slot with `dist(from, to) == 20` and matching straight sides still matches.
        let genuine = Loop {
            pieces: vec![
                Piece {
                    start: [10., -5.],
                    end: [10., 5.],
                    bow: Some(Bow {
                        centre: [10., 0.],
                        ccw: true,
                    }),
                    curve: 0,
                },
                Piece::line([10., 5.], [-10., 5.]),
                Piece {
                    start: [-10., 5.],
                    end: [-10., -5.],
                    bow: Some(Bow {
                        centre: [-10., 0.],
                        ccw: true,
                    }),
                    curve: 0,
                },
                Piece::line([-10., -5.], [10., -5.]),
            ],
        };
        assert!(matches!(
            genuine.named(),
            Some(Named::Slot { from, to, width })
                if dist(from, [-10., 0.]) < JOIN
                    && dist(to, [10., 0.]) < JOIN
                    && (width - 10.).abs() < JOIN
        ));

        // Kinked non-semicircular loop (4.6° shifted bottom endpoints) must be rejected too.
        let r2 = 20.0_f64;
        let th = 0.08_f64;
        let dx = r2 * th.sin();
        let dy = r2 * th.cos();
        let kinked = Loop {
            pieces: vec![
                Piece {
                    start: [1. - dx, -dy],
                    end: [1., r2],
                    bow: Some(Bow {
                        centre: [1., 0.],
                        ccw: true,
                    }),
                    curve: 0,
                },
                Piece::line([1., r2], [0., r2]),
                Piece {
                    start: [0., r2],
                    end: [-dx, -dy],
                    bow: Some(Bow {
                        centre: [0., 0.],
                        ccw: true,
                    }),
                    curve: 0,
                },
                Piece::line([-dx, -dy], [1. - dx, -dy]),
            ],
        };
        assert!(!matches!(kinked.named(), Some(Named::Slot { .. })));
    }
}
