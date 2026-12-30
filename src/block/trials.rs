//! What is wrong with a plan, kept while cuts are added to it. A new cut only changes what is at
//! the points in it or near an edge that it has treated, so only those are asked about again.

use super::*;
use std::cell::Cell;

/// A plan and which of the original's own points it gets wrong.
pub(super) struct Marked {
    pub(super) block: Block,
    wrong: Vec<bool>,
    /// Whether each of those is more than a hair wrong, where that is known.
    hard: Vec<Cell<Option<bool>>>,
    index: Index,
}

impl Marked {
    pub(super) fn wrong(&self) -> usize {
        self.wrong.iter().filter(|w| **w).count()
    }
}

/// Where two plans may differ.
#[derive(Default)]
pub(super) struct Grown {
    boxes: Vec<(V3, V3)>,
    /// Points on the axes of holes, the ways of the axes, and how far from them.
    drills: Vec<(V3, V3, f64)>,
}

impl Grown {
    /// Where a plan may differ from the same without some of its cuts, or without parts of them.
    pub(super) fn by(cuts: impl Iterator<Item = Prism>, block: &Block, room: f64) -> Self {
        let mut out = Grown::default();
        out.boxes.extend(cuts.map(|c| wider(prism_box(&c), room)));
        out.add_edges(&block.cut_edges, room);
        out
    }

    /// An edge's treatment depends on what is cut near it, and that far only.
    fn add_edges(&mut self, edges: &[Edges], room: f64) {
        for e in edges {
            let far = REACH * e.across + 1e-3;
            for r in e.runs.iter().filter(|r| !r.pieces.is_empty()) {
                let pieces = r.pieces.clone();
                let (a, b) = Loop { pieces }.bounds();
                let (a, b) = (a.map(|v| v - far), b.map(|v| v + far));
                let tall = e.along + 1e-6;
                let (lo, hi) = (r.height - tall, r.height + tall);
                let all = (lift(r.axis, a, lo), lift(r.axis, b, hi));
                self.boxes.push(wider(all, room));
            }
        }
    }

    /// Whether a prism may have any points this close to it in here.
    pub(super) fn is_near(&self, s: &Prism, by: f64) -> bool {
        let (lo, hi) = wider(prism_box(s), by);
        !self.drills.is_empty()
            || self
                .boxes
                .iter()
                .any(|(a, b)| (0..3).all(|k| a[k] <= hi[k] && lo[k] <= b[k]))
    }

    pub(super) fn has(&self, p: V3) -> bool {
        self.boxes
            .iter()
            .any(|(lo, hi)| (0..3).all(|k| lo[k] <= p[k] && p[k] <= hi[k]))
            || self.drills.iter().any(|(at, way, r)| {
                let d = sub(p, *at);
                norm(sub(d, scale(*way, dot(d, *way)))) <= *r
            })
    }
}

fn wider((lo, hi): (V3, V3), by: f64) -> (V3, V3) {
    (lo.map(|v| v - by), hi.map(|v| v + by))
}

fn widest(h: &Holes) -> f64 {
    [h.counterbore, h.countersink]
        .into_iter()
        .flatten()
        .fold(h.diameter / 2., |r, c| r.max(c[0] / 2.))
}

/// Where a plan may differ from one that had fewer cuts, with some room round it. Nothing if more
/// than that has changed.
fn grown(old: &Block, new: &Block, room: f64) -> Option<Grown> {
    let cuts = new.cuts.get(..old.cuts.len())?;
    let same = old.cuts == cuts
        && old.solids == new.solids
        && old.lofts == new.lofts
        && old.tubes == new.tubes
        && old.mouldings == new.mouldings
        && old.tapered == new.tapered
        && old.drafted == new.drafted
        && old.slants == new.slants
        && old.skews == new.skews
        && old.rounded == new.rounded
        && old.trims == new.trims
        && old.crowns == new.crowns
        && old.edges == new.edges
        && old.turned == new.turned
        && old.holes.len() == new.holes.len()
        && (old.lo, old.hi) == (new.lo, new.hi);
    if !same {
        return None;
    }
    let more = new.cuts[old.cuts.len()..].iter().cloned();
    let mut out = Grown::by(more, new, room);
    out.add_edges(&old.cut_edges, room);
    for (a, b) in old.holes.iter().zip(&new.holes).filter(|(a, b)| a != b) {
        for h in [a, b] {
            let r = widest(h) + room + 1e-6;
            out.drills.extend(h.at.iter().map(|at| (*at, h.into, r)));
        }
    }
    Some(out)
}

/// The holes of a plan with what each starts from found again, if any of the cuts that the plan
/// has and the last one didn't have comes near it.
pub(super) fn settled(raw: &[Holes], block: &Block, last: Option<&Marked>) -> Vec<Holes> {
    let index = last.map(|m| &m.index);
    let last = last
        .map(|m| &m.block)
        .filter(|l| l.holes.len() == raw.len() && l.cuts.len() <= block.cuts.len());
    let more: Vec<_> = last
        .map(|l| block.cuts[l.cuts.len()..].iter().map(prism_box).collect())
        .unwrap_or_default();
    let ends = index
        .filter(|_| last.is_some())
        .map_or_else(Ends::default, |i| Ends::with(Index::after(block, i)));
    let near = |h: &Holes| {
        let r = widest(h) + 0.01;
        more.iter().any(|(lo, hi)| {
            if let Some((axis, _)) = facing(h.into) {
                let [q, lo, hi] = [h.at[0], *lo, *hi].map(|p| flatten(axis, p));
                return (0..2).all(|i| lo[i] - r <= q[i] && q[i] <= hi[i] + r);
            }
            let d = sub(scale(add(*lo, *hi), 0.5), h.at[0]);
            let off = norm(sub(d, scale(h.into, dot(d, h.into))));
            off <= r + norm(sub(*hi, *lo)) / 2.
        })
    };
    raw.iter()
        .enumerate()
        .map(|(i, h)| match last {
            Some(l) if !near(h) => l.holes[i].clone(),
            _ => {
                let mut h = h.clone();
                settle_by(&mut h, block, &ends);
                h
            }
        })
        .collect()
}

impl Checker<'_> {
    /// Which points a plan gets wrong, going by what is known of the plan it was made from.
    pub(super) fn marked(&self, block: Block, from: Option<&Marked>) -> Marked {
        let points = self.own();
        // Being wrong by a hair is asked about a hair away.
        let room = 2. * self.hair;
        let from = from.and_then(|m| Some((m, grown(&m.block, &block, room)?)));
        let index = match &from {
            Some((m, _)) => Index::after(&block, &m.index),
            None => Index::new(&block),
        };
        let ends = Ends::with(index.clone());
        let mut wrong = Vec::with_capacity(points.len());
        let mut hard = Vec::with_capacity(points.len());
        for (i, (p, inside)) in points.iter().enumerate() {
            match &from {
                Some((m, grown)) if !grown.has(*p) => {
                    wrong.push(m.wrong[i]);
                    hard.push(m.hard[i].clone());
                }
                _ => {
                    wrong.push(block.is(*p, !*inside, &ends));
                    hard.push(Cell::new(None));
                }
            }
        }
        Marked {
            block,
            wrong,
            hard,
            index,
        }
    }

    /// Exact error count (with `by_a_hair`) across the original points plus the surface points
    /// of `prisms`, bailing early once `bad > limit`.
    pub(super) fn wrong_opening(&self, marked: &Marked, prisms: &[Prism], limit: usize) -> usize {
        let block = &marked.block;
        let ends = Ends::with(marked.index.clone());
        let mut bad = 0usize;
        let points = self.own().iter();
        for (i, (p, _)) in points.enumerate().filter(|(i, _)| marked.wrong[*i]) {
            let hard = marked.hard[i].get().unwrap_or_else(|| {
                let hard = !self.by_a_hair_with(block, *p, &ends);
                marked.hard[i].set(Some(hard));
                hard
            });
            if hard {
                bad += 1;
                if bad > limit {
                    return bad;
                }
            }
        }
        let step = (self.size * 1e-4).clamp(2e-3, 0.05);
        for pr in prisms {
            for p in prism_points(pr, step) {
                if (0..3).any(|i| p[i] < self.solid.lo[i] - 1. || p[i] > self.solid.hi[i] + 1.) {
                    if block.is(p, true, &ends) {
                        bad += 1;
                        if bad > limit {
                            return bad;
                        }
                    }
                    continue;
                }
                let Some(inside) = self.at(p) else {
                    continue;
                };
                if block.is(p, !inside, &ends) && !self.by_a_hair_with(block, p, &ends) {
                    bad += 1;
                    if bad > limit {
                        return bad;
                    }
                }
            }
        }
        bad
    }
}
