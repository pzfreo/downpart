//! Tells quickly which extrudes and cuts a point is in, for a plan that is asked at many points.
//! The answers are those that `Prism::holds` gives, to the last bit: a prism or a side of its
//! outline is only passed over where it could make no difference.

use super::*;
use std::rc::Rc;

/// The extrudes and the cuts of a plan.
#[derive(Clone, Default)]
pub(super) struct Index {
    pub(super) solids: Vec<Rc<Held>>,
    pub(super) cuts: Vec<Rc<Held>>,
    /// Whether any cut adds material.
    pub(super) adds: bool,
}

impl Index {
    pub(super) fn new(block: &Block) -> Self {
        Self::after(block, &Index::default())
    }

    /// The same, for a plan whose first extrudes and cuts are all those of another.
    pub(super) fn after(block: &Block, last: &Index) -> Self {
        let all = |prisms: &[Prism], had: &[Rc<Held>]| {
            let more = prisms[had.len()..].iter().map(|s| Rc::new(Held::new(s)));
            had.iter().cloned().chain(more).collect()
        };
        Index {
            solids: all(&block.solids, &last.solids),
            cuts: all(&block.cuts, &last.cuts),
            adds: block.cuts.iter().any(|c| c.adds),
        }
    }

    /// Those that have any point of a box, which are all that matter for a point in it.
    pub(super) fn within(&self, (lo, hi): (V3, V3)) -> Self {
        let some = |all: &[Rc<Held>]| -> Vec<Rc<Held>> {
            let near = |h: &&Rc<Held>| (0..3).all(|k| h.lo[k] <= hi[k] && lo[k] <= h.hi[k]);
            all.iter().filter(near).cloned().collect()
        };
        let cuts = some(&self.cuts);
        Index {
            solids: some(&self.solids),
            adds: cuts.iter().any(|c| c.adds),
            cuts,
        }
    }
}

/// The same as `drawn`. The last prism that has a point says what is there.
pub(super) fn drawn_quickly(held: &[Rc<Held>], p: V3, before: bool) -> bool {
    let last = held.iter().rfind(|h| h.holds(p));
    last.map_or(before, |h| h.adds)
}

/// An extrude or cut, with the box that it lies in.
pub(super) struct Held {
    adds: bool,
    axis: Axis,
    from: f64,
    to: f64,
    lo: V3,
    hi: V3,
    outline: Rows,
    voids: Vec<Rows>,
}

impl Held {
    fn new(s: &Prism) -> Self {
        let (lo, hi) = prism_box(s);
        Held {
            adds: s.adds,
            axis: s.axis,
            from: s.lo,
            to: s.hi,
            lo,
            hi,
            outline: Rows::new(&s.outline),
            voids: s.voids.iter().map(Rows::new).collect(),
        }
    }

    pub(super) fn holds(&self, p: V3) -> bool {
        if (0..3).any(|k| p[k] < self.lo[k] || p[k] > self.hi[k]) {
            return false;
        }
        let t = p[self.axis.index()];
        let q = flatten(self.axis, p);
        self.from <= t
            && t < self.to
            && self.outline.contains(q)
            && !self.voids.iter().any(|v| v.contains(q))
    }
}

/// A box that all of a prism is in, with room for rounding.
pub(super) fn prism_box(s: &Prism) -> (V3, V3) {
    let (mut a, mut b) = s.outline.bounds();
    for q in &s.outline.pieces {
        let (Some(bow), Some(r)) = (q.bow, q.radius()) else {
            continue;
        };
        // An arc whose ends aren't quite as far from its centre bulges a little further than its
        // own ends, and more so the flatter it is.
        let off = (dist(q.end, bow.centre) - r).abs();
        let room = 4. * off / (q.sweep() / 2.).sin().abs().max(1e-12);
        let room = if room < r { room } else { 2. * r };
        for i in 0..2 {
            let round = (bow.centre[i] - r, bow.centre[i] + r);
            a[i] = a[i].min(round.0.max(q.start[i].min(q.end[i]) - room));
            b[i] = b[i].max(round.1.min(q.start[i].max(q.end[i]) + room));
        }
    }
    let room = 1e-6 + 1e-9 * (0..2).map(|i| a[i].abs() + b[i].abs()).sum::<f64>();
    let (a, b) = (a.map(|v| v - room), b.map(|v| v + room));
    let (from, to) = (s.lo.min(s.hi), s.lo.max(s.hi));
    (lift(s.axis, a, from), lift(s.axis, b, to))
}

/// A side of an outline, with what `Loop::contains` works out from it.
#[derive(Clone, Copy)]
struct Side {
    start: P2,
    end: P2,
    /// Where the next one starts.
    next: P2,
    arc: Option<Arc>,
}

#[derive(Clone, Copy)]
struct Arc {
    centre: P2,
    /// The square of its radius.
    square: f64,
    whole: bool,
    /// Which side of the chord it bulges to.
    bulge: f64,
}

fn square(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)
}

impl Side {
    fn beside(&self, c: P2) -> f64 {
        (self.end[0] - self.start[0]) * (c[1] - self.start[1])
            - (self.end[1] - self.start[1]) * (c[0] - self.start[0])
    }

    /// Whether a point has this side between it and the outside, going one way. It's inside an
    /// outline if that is so for an odd number of sides.
    fn flips(&self, p: P2) -> bool {
        let (a, b) = (self.start, self.next);
        let crossed = || {
            (a[1] > p[1]) != (b[1] > p[1])
                && p[0] < a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0])
        };
        let Some(arc) = &self.arc else {
            return crossed();
        };
        let near = square(p, arc.centre) < arc.square;
        if arc.whole {
            return near;
        }
        crossed() != (near && self.beside(p) * arc.bulge > 0.)
    }
}

/// An outline's sides, by the rows that it's sliced into.
struct Rows {
    lo: f64,
    hi: f64,
    /// Rows to a unit of height.
    scale: f64,
    /// Where each row's sides start, and where the last one's stop.
    starts: Vec<usize>,
    sides: Vec<Side>,
}

impl Rows {
    fn new(l: &Loop) -> Self {
        let n = l.pieces.len();
        let sides: Vec<Side> = (0..n)
            .map(|i| {
                let q = &l.pieces[i];
                let mut side = Side {
                    start: q.start,
                    end: q.end,
                    next: l.pieces[(i + 1) % n].start,
                    arc: None,
                };
                side.arc = q.bow.map(|b| Arc {
                    centre: b.centre,
                    square: square(q.start, b.centre),
                    whole: crate::flat::near(q.start, q.end),
                    bulge: side.beside(q.at(0.5)),
                });
                side
            })
            .collect();
        // A side makes no difference to a point that is over or under all of it.
        let spans: Vec<(f64, f64)> = sides
            .iter()
            .map(|s| {
                let (a, b) = (s.start[1].min(s.next[1]), s.start[1].max(s.next[1]));
                s.arc.map_or((a, b), |c| {
                    let r = c.square.sqrt();
                    let r = r + 1e-9 * (1. + r + c.centre[1].abs());
                    (a.min(c.centre[1] - r), b.max(c.centre[1] + r))
                })
            })
            .collect();
        let lo = spans.iter().map(|s| s.0).fold(f64::INFINITY, f64::min);
        let hi = spans.iter().map(|s| s.1).fold(f64::NEG_INFINITY, f64::max);
        let count = (n / 2).clamp(1, 512);
        let scale = count as f64 / (hi - lo);
        let scale = if scale.is_finite() { scale } else { 0. };
        let mut out = Rows {
            lo,
            hi,
            scale,
            starts: vec![0; count + 1],
            sides: Vec::with_capacity(2 * n),
        };
        let rows: Vec<_> = spans.iter().map(|s| out.row(s.0)..=out.row(s.1)).collect();
        for row in 0..count {
            let here = sides.iter().zip(&rows).filter(|(_, r)| r.contains(&row));
            out.sides.extend(here.map(|(s, _)| *s));
            out.starts[row + 1] = out.sides.len();
        }
        out
    }

    /// The row at a height. A greater height is never in a lower one.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    fn row(&self, y: f64) -> usize {
        (((y - self.lo) * self.scale) as usize).min(self.starts.len() - 2)
    }

    fn contains(&self, p: P2) -> bool {
        if p[1] < self.lo || p[1] > self.hi {
            return false;
        }
        let row = self.row(p[1]);
        let sides = &self.sides[self.starts[row]..self.starts[row + 1]];
        sides.iter().fold(false, |inside, s| inside != s.flips(p))
    }
}

/// Whether a piece is further than this from a point for sure.
pub(super) fn is_beyond(piece: &Piece, q: P2, by: f64) -> bool {
    let round = piece
        .bow
        .map(|b| (b.centre, square(piece.start, b.centre).sqrt()));
    let by = by * (1. + 1e-9) + 1e-6;
    (0..2).any(|i| {
        let (mut lo, mut hi) = (
            piece.start[i].min(piece.end[i]),
            piece.start[i].max(piece.end[i]),
        );
        if let Some((c, r)) = round {
            (lo, hi) = (lo.min(c[i] - r), hi.max(c[i] + r));
        }
        q[i] < lo - by || q[i] > hi + by
    })
}
