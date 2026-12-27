//! Flat outlines of lines and arcs.

use crate::profile::{JOIN, P2};
use serde::Serialize;

#[derive(Clone, Copy, Debug, Serialize)]
pub struct Bow {
    pub centre: P2,
    /// Counterclockwise from start to end.
    pub ccw: bool,
}

/// A line, or an arc. An arc that ends where it starts is a whole circle.
#[derive(Clone, Copy, Debug, Serialize)]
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
    dist(a, b) < JOIN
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

/// A closed outline.
#[derive(Clone, Debug, Serialize)]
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
    },
    Slot {
        from: P2,
        to: P2,
        width: f64,
    },
}

impl Loop {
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
        let mut added = Vec::new();
        for i in starts {
            let first = loose[i];
            let mut last = first;
            for _ in 0..loose.len() {
                match loose.iter().find(|q| near(q.start, last.end)) {
                    Some(q) => last = *q,
                    None => break,
                }
            }
            // Straight on, to just outside the box.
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
            let back = heading(&first, 0.).map(|v| -v);
            let forward = heading(&last, 1.);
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
                        added.push(Piece::line(last.end, b2));
                    }
                } else {
                    added.extend([Piece::line(last.end, b), Piece::line(b, b2)]);
                }
                added.push(Piece::line(b2, a2));
                if back_back {
                    if !near(a2, first.start) {
                        added.push(Piece::line(a2, first.start));
                    }
                } else {
                    added.extend([Piece::line(a2, a), Piece::line(a, first.start)]);
                }
            } else {
                added.extend([
                    Piece::line(last.end, b),
                    Piece::line(b, a),
                    Piece::line(a, first.start),
                ]);
            }
        }
        loose.extend(added);
        Loop::chain(loose)
    }

    /// Join oriented pieces end to end into closed loops, first closing any open run on the
    /// side where its material is, a little inside the body that it stands on.
    pub fn chain_in(mut loose: Vec<Piece>) -> Option<Vec<Loop>> {
        const DEEP: f64 = 1.;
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
            let n = [(a[1] - b[1]) / l * DEEP, -(a[0] - b[0]) / l * DEEP];
            let (c, d) = ([b[0] + n[0], b[1] + n[1]], [a[0] + n[0], a[1] + n[1]]);
            added.extend([Piece::line(b, c), Piece::line(c, d), Piece::line(d, a)]);
        }
        loose.extend(added);
        Loop::chain(loose)
    }

    /// Join oriented pieces end to end into closed loops.
    pub fn chain(mut loose: Vec<Piece>) -> Option<Vec<Loop>> {
        let mut out = Vec::new();
        while let Some(first) = loose.pop() {
            let mut pieces = vec![first];
            while !near(pieces[pieces.len() - 1].end, pieces[0].start) {
                let tip = pieces[pieces.len() - 1].end;
                let mut found = loose.iter().enumerate().filter(|(_, p)| near(p.start, tip));
                let (i, _) = found.next()?;
                // Two ways on means two outlines touch at a point, which has no one reading.
                if found.next().is_some() {
                    return None;
                }
                pieces.push(loose.swap_remove(i));
            }
            let looped = Loop { pieces }.tidied();
            if looped.pieces.len() < 3 && looped.pieces.iter().all(|p| p.bow.is_none()) {
                return None;
            }
            out.push(looped);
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

    fn first_cmp(&self, o: &Loop) -> std::cmp::Ordering {
        let (a, b) = (self.pieces[0].start, o.pieces[0].start);
        a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1]))
    }

    /// Merge pieces that carry on, and start at the lowest, leftmost corner.
    fn tidied(mut self) -> Self {
        let mut i = 0;
        while self.pieces.len() > 1 && i < self.pieces.len() {
            let j = (i + 1) % self.pieces.len();
            match self.pieces[i].joined(&self.pieces[j]) {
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
        let mut inside = false;
        for (i, q) in self.pieces.iter().enumerate() {
            let whole = q.bow.is_some() && near(q.start, q.end);
            // Each piece ends exactly where the next starts, or a point level with a join
            // could be counted by both or by neither.
            let next = self.pieces[(i + 1) % self.pieces.len()].start;
            let (a, b) = (q.start, next);
            if !whole && (a[1] > p[1]) != (b[1] > p[1]) {
                let x = a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
                if p[0] < x {
                    inside = !inside;
                }
            }
            // Between the chord and the arc, the answer flips.
            if let (Some(b), Some(r)) = (q.bow, q.radius())
                && dist(p, b.centre) < r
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

    /// Distance to the outline.
    pub fn distance(&self, p: P2) -> f64 {
        self.pieces
            .iter()
            .map(|q| q.distance(p).0)
            .fold(f64::INFINITY, f64::min)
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
        self.pieces.len() == o.pieces.len()
            && self
                .pieces
                .iter()
                .all(|p| o.pieces.iter().any(|q| p.same(q)))
    }

    pub fn named(&self) -> Option<Named> {
        let p = &self.pieces;
        if p.iter().any(|q| q.curve != 0) {
            return None;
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
            });
        }
        if p.len() == 8 {
            let arcs: Vec<f64> = p.iter().filter_map(Piece::radius).collect();
            let quarter = |q: &Piece| {
                q.bow.is_none() || (q.sweep().abs() - std::f64::consts::FRAC_PI_2).abs() < 1e-3
            };
            let even = arcs.len() == 4 && arcs.iter().all(|r| (r - arcs[0]).abs() < JOIN);
            // Corners that bow outward leave no more than they cut from the full rectangle.
            let whole = width * height - (4. - std::f64::consts::PI) * arcs.first()?.powi(2);
            if even
                && p.iter().filter(|q| q.bow.is_none()).all(level)
                && p.iter().all(quarter)
                && (self.area().abs() - whole).abs() < 1e-3 * whole
            {
                return Some(Named::Rect {
                    centre,
                    width,
                    height,
                    corner: arcs[0],
                });
            }
        }
        if p.len() == 4 {
            let (arcs, lines): (Vec<&Piece>, Vec<&Piece>) = p.iter().partition(|q| q.bow.is_some());
            if let ([a, b], [l, m]) = (arcs.as_slice(), lines.as_slice()) {
                let (r, s) = (a.radius()?, b.radius()?);
                let (from, to) = (a.bow?.centre, b.bow?.centre);
                let area = std::f64::consts::PI * r * r + 2. * r * dist(from, to);
                if (r - s).abs() < JOIN
                    && (l.length() - m.length()).abs() < JOIN
                    && (self.area().abs() - area).abs() < 1e-4 * area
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
        None
    }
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
                corner: 0.
            })
        );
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
}
