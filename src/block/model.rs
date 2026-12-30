//! What a plan has material at: extrudes, cuts, holes and treated edges, asked point by point.

use super::*;
use std::cell::{Cell, OnceCell, RefCell};
use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

/// An end of a piece, by where the piece is kept, and the height that the stock is looked at: its
/// bits, or a number for a whole band of heights that are alike.
type EndAt = (*const Piece, bool, u64);

/// A place on the wall that cuts an edge's treatment off, the way square to it, and whether there is
/// material on that side of it only, or on the other side only.
type NextWall = (P2, P2, [bool; 2]);

/// What the stock is like past the ends of a plan's treated edges, which takes long to find out and
/// is the same for every point at one height. It's only for a plan that stays as it is.
#[derive(Default)]
pub(super) struct Ends {
    walls: RefCell<HashMap<EndAt, Option<f64>>>,
    tapers: RefCell<HashMap<EndAt, bool>>,
    joined: RefCell<HashMap<EndAt, bool>>,
    next: RefCell<HashMap<EndAt, Option<NextWall>>>,
    levels: OnceCell<Option<(Axis, Vec<f64>)>>,
    /// Whether the last guess left out a reason for doubt.
    unsure: Cell<bool>,
    /// The extrudes and cuts, once enough points were asked about for it to be worth it.
    index: OnceCell<Index>,
    asked: Cell<usize>,
}

impl Ends {
    fn index(&self, block: &Block) -> Option<&Index> {
        if self.index.get().is_none() && self.asked.get() < 32 {
            self.asked.set(self.asked.get() + 1);
            return None;
        }
        Some(self.index.get_or_init(|| Index::new(block)))
    }

    /// For a plan whose extrudes and cuts are already known.
    pub(super) fn with(index: Index) -> Self {
        Ends {
            index: index.into(),
            ..Ends::default()
        }
    }

    /// For when the cuts have changed.
    pub(super) fn set_index(&mut self, index: Index) {
        self.index = index.into();
    }

    /// What stands for a height where the bare stock is looked at. Extrudes along one axis are the
    /// same from where any of them starts or stops to where the next does.
    fn band(&self, block: &Block, axis: Axis, height: f64) -> u64 {
        let levels = self.levels.get_or_init(|| {
            let axis = block.solids.first()?.axis;
            let plain = block.solids.iter().all(|s| s.axis == axis)
                && block.lofts.is_empty()
                && block.tubes.is_empty()
                && block.mouldings.is_empty()
                && block.drafted.is_empty()
                && block.slants.is_empty()
                && block.trims.is_empty()
                && block.crowns.is_empty()
                && block.rounded.is_none();
            let mut levels: Vec<f64> = block.solids.iter().flat_map(|s| [s.lo, s.hi]).collect();
            levels.sort_by(f64::total_cmp);
            plain.then_some((axis, levels))
        });
        match levels {
            Some((own, all)) if *own == axis => all.partition_point(|l| *l <= height) as u64,
            _ => height.to_bits(),
        }
    }
}

/// Each height for itself.
fn by_bits(_: Axis, height: f64) -> u64 {
    height.to_bits()
}

/// What is known about something, or else what is found now.
fn known<T: Copy>(all: &RefCell<HashMap<EndAt, T>>, key: EndAt, find: impl FnOnce() -> T) -> T {
    let had = all.borrow().get(&key).copied();
    had.unwrap_or_else(|| {
        // It may ask about other ends, so nothing is borrowed meanwhile.
        let found = find();
        all.borrow_mut().insert(key, found);
        found
    })
}

impl Block {
    pub fn cost(&self) -> f64 {
        let all = || self.solids.iter().chain(&self.cuts);
        let lines: usize = all()
            .map(|s| {
                let outer = if s.named.is_none() {
                    s.outline.parts()
                } else {
                    0
                };
                let inner: usize = s
                    .voids
                    .iter()
                    .filter(|v| v.named().is_none())
                    .map(Loop::parts)
                    .sum();
                outer + inner
            })
            .sum::<usize>()
            + self
                .trims
                .iter()
                .map(|t| match t {
                    Trim::Outline { outline, .. } => outline.parts(),
                    _ => 0,
                })
                .sum::<usize>()
            + self
                .skews
                .iter()
                .map(|s| {
                    let walls = s.walls.iter().map(|w| w.outline.parts());
                    s.cut.outline.parts() + walls.sum::<usize>()
                })
                .sum::<usize>()
            + self.lofts.iter().map(Loft::parts).sum::<usize>()
            + self.tubes.iter().map(|t| t.along.len()).sum::<usize>()
            + self.mouldings.iter().map(Moulding::parts).sum::<usize>()
            + self.tapered.iter().map(Loft::parts).sum::<usize>()
            + self.drafted.iter().map(Drafted::parts).sum::<usize>()
            + self
                .turned
                .iter()
                .map(|t| t.outline.parts() + t.voids.iter().map(Loop::parts).sum::<usize>())
                .sum::<usize>();
        let odd = self
            .holes
            .iter()
            .filter(|h| h.mouth == Mouth::Covered)
            .count();
        let shaped = self.lofts.len()
            + self.tubes.len()
            + self.mouldings.len()
            + self.tapered.len()
            + self.drafted.len()
            + self.slants.len()
            + self.skews.iter().map(|s| 1 + s.walls.len()).sum::<usize>()
            + self.trims.len()
            + self.turned.len()
            + usize::from(self.rounded.is_some());
        (all().count() + shaped + self.edges.len() + self.cut_edges.len() + self.holes.len() + odd)
            as f64
            + 0.1 * lines as f64
    }

    /// Whether the plan has material at a point. `None` is where two treated edges meet,
    /// whose exact shape this doesn't work out.
    pub fn holds(&self, p: V3) -> Option<bool> {
        self.holds_by(p, &Ends::default())
    }

    /// The same, for many points.
    pub(super) fn holds_by(&self, p: V3, ends: &Ends) -> Option<bool> {
        self.work_out(p, ends, true)
    }

    /// Whether the plan is sure to have material at a point, or sure to have none.
    pub(super) fn is(&self, p: V3, inside: bool, ends: &Ends) -> bool {
        let (guess, sure) = self.guess(p, ends);
        guess == Some(inside) && (sure || self.holds_by(p, ends) == Some(inside))
    }

    /// The same as `holds_by`, or an answer where that has none. It leaves out what takes longest
    /// to find, which is only ever a reason for doubt. With it, whether nothing was left out.
    pub(super) fn guess(&self, p: V3, ends: &Ends) -> (Option<bool>, bool) {
        ends.unsure.set(false);
        let guess = self.work_out(p, ends, false);
        (guess, !ends.unsure.get())
    }

    fn work_out(&self, p: V3, ends: &Ends, doubt: bool) -> Option<bool> {
        if self.flats().any(|t| !t.keeps(p)) {
            return Some(false);
        }
        let mut inside = self.treated_by(p, ends, doubt)?;
        inside = self.cut_by(p, inside, ends);
        let cut = |q: V3| {
            let base = self.treated_by(q, ends, true).unwrap_or(true);
            self.cut_by(q, base, ends)
        };
        let one = |points: &[V3]| {
            let all = |holds: &dyn Fn(V3) -> bool| points.iter().all(|q| holds(*q));
            (self.cuts.iter().any(|s| s.adds && all(&|q| s.holds(q)))
                || all(&|q| self.treated_by(q, ends, true) == Some(true)))
                && all(&cut)
        };
        inside = trimmed_but(
            &self.cut_edges,
            p,
            inside,
            cut,
            one,
            (ends, &by_bits),
            doubt,
        )?;
        inside = inside
            && !self.turned.iter().any(|t| !t.adds && t.holds(p))
            && !self.tapered.iter().any(|l| l.holds(p));
        for h in &self.holes {
            inside = inside && !h.at.iter().any(|a| h.empties(sub(p, *a)));
        }
        Some(inside)
    }

    /// What trims the part once all else is done.
    fn flats(&self) -> impl Iterator<Item = &Trim> {
        self.trims.iter().filter(|t| matches!(t, Trim::Flat { .. }))
    }

    /// What there is at a point once the cuts are made, given what was there before.
    pub(super) fn cut_by(&self, p: V3, before: bool, ends: &Ends) -> bool {
        let before = self.skewed(p, before);
        match ends.index(self) {
            Some(index) if !before && !index.adds => false,
            Some(index) => drawn_quickly(&index.cuts, p, before),
            None => drawn(&self.cuts, p, before),
        }
    }

    pub(super) fn stock_holds(&self, p: V3) -> bool {
        self.bare_stock_holds(p) || self.knobs_hold(p)
    }

    /// The stock with its edges treated. Knobs stand on it only after that.
    pub(super) fn treated_stock_holds(&self, p: V3) -> Option<bool> {
        self.treated_by(p, &Ends::default(), true)
    }

    pub(super) fn treated_by(&self, p: V3, ends: &Ends, doubt: bool) -> Option<bool> {
        if self.knobs_hold(p) {
            return Some(true);
        }
        let bare = |q| self.stock_by(q, ends);
        let one = |points: &[V3]| {
            self.one_body_holds(points) && points.iter().all(|q| self.stock_by(*q, ends))
        };
        let band = |axis, height| ends.band(self, axis, height);
        trimmed_but(&self.edges, p, bare(p), bare, one, (ends, &band), doubt)
    }

    /// Whether one of the bodies that make up the stock has material at all of some points.
    fn one_body_holds(&self, points: &[V3]) -> bool {
        let all = |holds: &dyn Fn(V3) -> bool| points.iter().all(|q| holds(*q));
        self.solids.iter().any(|s| s.adds && all(&|q| s.holds(q)))
            || self.drafted.iter().any(|d| d.adds && all(&|q| d.holds(q)))
            || self.lofts.iter().any(|l| all(&|q| l.holds(q)))
            || self.tubes.iter().any(|t| all(&|q| t.holds(q)))
            || self.mouldings.iter().any(|m| all(&|q| m.holds(q)))
            || self.slants.iter().any(|s| all(&|q| s.holds(q)))
    }

    pub(super) fn knobs_hold(&self, p: V3) -> bool {
        self.turned.iter().any(|t| t.adds && t.holds(p))
    }

    /// The stock without its knobs.
    pub(super) fn bare_stock_holds(&self, p: V3) -> bool {
        self.stock_by(p, &Ends::default())
    }

    pub(super) fn stock_by(&self, p: V3, ends: &Ends) -> bool {
        let extruded = match ends.index(self) {
            Some(index) => drawn_quickly(&index.solids, p, false),
            None => drawn(&self.solids, p, false),
        };
        let kept = self
            .trims
            .iter()
            .all(|t| matches!(t, Trim::Flat { .. }) || t.keeps(p));
        let main = extruded
            && !self
                .rounded
                .is_some_and(|r| boxed::beyond_rounds(self.lo, self.hi, r, p))
            && self.crowns.iter().all(|t| t.holds(p));
        // The last of them that has a point says what is there.
        let last = self.drafted.iter().rev().find(|d| d.holds(p));
        kept && last.map_or(main, |d| d.adds)
            || self.lofts.iter().any(|l| l.holds(p))
            || self.tubes.iter().any(|t| t.holds(p))
            || self.mouldings.iter().any(|m| m.holds(p))
            || self.slants.iter().any(|s| s.holds(p))
    }

    pub(super) fn skewed(&self, p: V3, before: bool) -> bool {
        self.skews
            .iter()
            .fold(before, |inside, s| s.leaves(p, inside))
    }

    pub(super) fn body_by(&self, p: V3, ends: &Ends) -> bool {
        self.cut_by(p, self.stock_by(p, ends) || self.knobs_hold(p), ends)
            && !self.turned.iter().any(|t| !t.adds && t.holds(p))
            && !self.tapered.iter().any(|l| l.holds(p))
    }

    /// Whether a disc lies wholly in the open.
    pub(super) fn clear_by(&self, at: V3, way: V3, radius: f64, ends: &Ends) -> bool {
        disc(at, way, radius).all(|p| !self.body_by(p, ends))
    }

    /// Whether any material lies in a cylinder that starts at a point.
    pub fn meets(&self, from: V3, way: V3, radius: f64) -> bool {
        self.meets_by(from, way, radius, &Ends::default())
    }

    pub(super) fn meets_by(&self, from: V3, way: V3, radius: f64, ends: &Ends) -> bool {
        let (x, y) = square_to(way);
        let reach = norm(sub(self.hi, self.lo));
        // Only what comes near the cylinder can be in it.
        let near = ends.index(self).map(|index| {
            let to = along(from, way, reach + 1e-3);
            let room = radius + 1e-3 + 1e-9 * reach;
            let lo = std::array::from_fn(|k| from[k].min(to[k]) - room);
            let hi = std::array::from_fn(|k| from[k].max(to[k]) + room);
            Ends::with(index.within((lo, hi)))
        });
        let ends = near.as_ref().unwrap_or(ends);
        (1..400).any(|i| {
            let c = along(from, way, reach * f64::from(i) / 400. + 1e-3);
            (0..9).any(|k| {
                let (s, co) = (f64::from(k) * std::f64::consts::FRAC_PI_4).sin_cos();
                let r = if k == 8 { 0. } else { radius * 0.98 };
                self.body_by(add(c, add(scale(x, r * co), scale(y, r * s))), ends)
            })
        })
    }
}

/// The middle of a disc and points round its rim.
pub(super) fn disc(at: V3, way: V3, radius: f64) -> impl Iterator<Item = V3> {
    let (x, y) = square_to(way);
    (0..=24).map(move |k| {
        let (s, c) = (f64::from(k) * std::f64::consts::PI / 12.).sin_cos();
        let r = if k == 24 { 0. } else { radius };
        add(at, add(scale(x, r * c), scale(y, r * s)))
    })
}

/// Whether there is material at a point once some extrudes and cuts are made.
pub(super) fn drawn(prisms: &[Prism], p: V3, before: bool) -> bool {
    prisms
        .iter()
        .fold(before, |inside, s| if s.holds(p) { s.adds } else { inside })
}

/// How many times its size an edge's treatment may matter from the edge. It's looked for up to a
/// hundred times its size past an end, and its size aside.
pub(super) const REACH: f64 = 102.;

/// How far a point is past an end of a piece, and how far inside the piece's own line, with the
/// place that goes with any two such distances.
pub(super) fn past_end(piece: &Piece, q: P2) -> Option<(f64, f64, impl Fn(f64, f64) -> P2)> {
    // Which way it goes on from the end, how far past it, how far inside, and from where.
    let (on, past, inside, arc, from);
    if let (Some(b), Some(own)) = (piece.bow, piece.radius()) {
        if crate::flat::near(piece.start, piece.end) {
            return None;
        }
        let angle = |p: P2| (p[1] - b.centre[1]).atan2(p[0] - b.centre[0]);
        let half = |a: f64| (a + PI).rem_euclid(TAU) - PI;
        let [s, e] = [piece.start, piece.end].map(|p| half(angle(q) - angle(p)));
        let turn = if s.abs() < e.abs() { s } else { e };
        on = [turn.signum(), 0.];
        past = turn.abs() * own;
        let deep = own - dist(q, b.centre);
        inside = if b.ccw { deep } else { -deep };
        from = [angle(q) - turn, own];
        arc = Some(b);
    } else {
        let l = piece.length();
        let g: P2 = [0, 1].map(|i| (piece.end[i] - piece.start[i]) / l);
        let d = [q[0] - piece.start[0], q[1] - piece.start[1]];
        let s = d[0] * g[0] + d[1] * g[1];
        inside = d[1] * g[0] - d[0] * g[1];
        past = if s < 0. { -s } else { s - l };
        on = if s < 0. { [-g[0], -g[1]] } else { g };
        from = if s < 0. { piece.start } else { piece.end };
        arc = None;
    }
    // To the left of a straight piece, whichever end it is.
    let left = {
        let l = piece.length();
        [
            -(piece.end[1] - piece.start[1]) / l,
            (piece.end[0] - piece.start[0]) / l,
        ]
    };
    let place = move |s: f64, u: f64| match arc {
        Some(b) => {
            let r = from[1] - if b.ccw { u } else { -u };
            let a = from[0] + on[0] * s / from[1];
            [b.centre[0] + r * a.cos(), b.centre[1] + r * a.sin()]
        }
        None => [0, 1].map(|i| from[i] + on[i] * s + left[i] * u),
    };
    Some((past, inside, place))
}

/// How far something goes on from nought, unless that is further than a limit.
fn extent(holds: impl Fn(f64) -> bool, step: f64, limit: f64) -> Option<f64> {
    let (mut lo, mut hi) = (0., step);
    while holds(hi) {
        (lo, hi) = (hi, hi * 2.);
        if hi > limit {
            return None;
        }
    }
    for _ in 0..30 {
        let m = (lo + hi) / 2.;
        if holds(m) {
            lo = m;
        } else {
            hi = m;
        }
    }
    Some(lo)
}

/// Whether the material past the end of an edge comes to an outward corner there, of any number
/// of walls. A kernel may carry a round on over all of them, or not, and this doesn't work that
/// out. Where there is a notch instead, the round stops at it.
fn tapers_off(
    piece: &Piece,
    q: P2,
    across: f64,
    solid: impl Fn(P2) -> bool,
    (ends, height): (&Ends, u64),
) -> bool {
    let Some((_, _, place)) = past_end(piece, q) else {
        return false;
    };
    if piece.bow.is_some() {
        return tapers(place, across, solid);
    }
    // The places past the end of a straight piece are the same for any point.
    let at_start = place(0., 0.) == piece.start;
    known(&ends.tapers, (piece, at_start, height), || {
        tapers(place, across, solid)
    })
}

fn tapers(place: impl Fn(f64, f64) -> P2, across: f64, solid: impl Fn(P2) -> bool) -> bool {
    let shares = [
        0., 0.001, 0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 0.999,
    ];
    let mut far = Vec::with_capacity(shares.len());
    for u in shares.map(|k| k * across) {
        let holds = |s: f64| solid(place(s, u.max(1e-6)));
        let Some(v) = extent(holds, across * 1e-3, across * 100.) else {
            return false;
        };
        // Never less than straight from one to the next but one.
        if let [.., (a, s), (b, t)] = far[..]
            && t < s + (v - s) * (b - a) / (u - a) - 1e-5
        {
            return false;
        }
        far.push((u, v));
    }
    true
}

/// Whether the round or chamfer of an edge is still there past its end. It keeps to the edge's
/// own line until the next wall cuts it off, which is further along where that wall leans.
fn runs_on(
    piece: &Piece,
    q: P2,
    reach: f64,
    across: f64,
    solid: impl Fn(P2) -> bool,
    (ends, height): (&Ends, u64),
) -> bool {
    let Some((past, inside, place)) = past_end(piece, q) else {
        return false;
    };
    let furthest = across * 100.;
    if inside <= 0. || inside >= reach || past > furthest {
        return false;
    }
    // One flat wall has to cut off all of it. Where that wall ends too soon, what is left over
    // is a shape that a kernel doesn't make. It has material on one side and none on the other,
    // all along it.
    let wall = || {
        let lo = extent(|s| solid(place(s, across)), across * 1e-3, furthest)?;
        let (corner, far) = (place(0., 0.), place(lo, across));
        let long = dist(corner, far);
        let n: P2 = [-(far[1] - corner[1]) / long, (far[0] - corner[0]) / long];
        let holds = [1e-5, -1e-5].map(|by| {
            [0.25, 0.5, 0.75].iter().all(|k| {
                let beside =
                    |by: f64| [0, 1].map(|i| corner[i] + (far[i] - corner[i]) * k + n[i] * by);
                solid(beside(by)) && !solid(beside(-by))
            })
        });
        Some((corner, n, holds))
    };
    let wall = if piece.bow.is_some() {
        wall()
    } else {
        let at_start = place(0., 0.) == piece.start;
        known(&ends.next, (piece, at_start, height), wall)
    };
    let Some((corner, n, holds)) = wall else {
        return false;
    };
    let side = (q[0] - corner[0]) * n[0] + (q[1] - corner[1]) * n[1];
    if !holds[usize::from(side.is_sign_negative())] {
        return false;
    }
    // At a corner that turns the other way, there is material outside the line too. All the way
    // is looked at, since a slot or a hole may be open further on.
    let along = |k: i32| past * f64::from(k) / 8.;
    (1..=8).all(|k| solid(place(along(k), inside)) && !solid(place(along(k), -1e-6)))
}

pub(super) fn trimmed(
    edges: &[Edges],
    p: V3,
    inside: bool,
    has_cap: impl Fn(V3) -> bool,
) -> Option<bool> {
    trimmed_but(
        edges,
        p,
        inside,
        has_cap,
        |_| false,
        (&Ends::default(), &by_bits),
        true,
    )
}

/// Whether any other piece of a treatment meets the end of one that is nearest to a point. Each
/// may be read short of a corner by as much as the other takes off there.
fn joined(edges: &[Edges], r: &Run, piece: &Piece, q: P2, ends: &Ends) -> bool {
    let at_start = dist(q, piece.start) < dist(q, piece.end);
    let own = if at_start { piece.start } else { piece.end };
    let at = lift(r.axis, own, r.height);
    let find = || {
        edges.iter().any(|e| {
            let far = e.across.max(e.along) + JOIN;
            e.runs.iter().any(|o| {
                let level = o.axis == r.axis && (o.height - r.height).abs() < JOIN;
                let far = if level { JOIN } else { far };
                let mut others = o.pieces.iter().filter(|p| !std::ptr::eq(*p, piece));
                others.any(|p| {
                    [p.start, p.end]
                        .iter()
                        .any(|end| norm(sub(lift(o.axis, *end, o.height), at)) < far)
                })
            })
        })
    };
    known(&ends.joined, (piece, at_start, 0), find)
}

/// Whether a point that a treatment would take off is in another body, one that the edge runs into
/// close by. `one` says whether a single body holds all of some points.
fn buried(r: &Run, piece: &Piece, p: V3, across: f64, one: impl Fn(&[V3]) -> bool) -> bool {
    const EPS: f64 = 2e-3;
    let q = flatten(r.axis, p);
    // The nearest place on the edge, or one that is some way along it, and the way there.
    let near = |by: f64| match (piece.bow, piece.radius()) {
        (Some(b), Some(rad)) => {
            let d = [q[0] - b.centre[0], q[1] - b.centre[1]];
            let (s, c) = (d[1].atan2(d[0]) + by / rad).sin_cos();
            let turn = if b.ccw { 1. } else { -1. };
            let on = [b.centre[0] + c * rad, b.centre[1] + s * rad];
            (on, [-s * turn, c * turn])
        }
        _ => {
            let go = piece.heading(false);
            let s = (q[0] - piece.start[0]) * go[0] + (q[1] - piece.start[1]) * go[1] + by;
            ([0, 1].map(|i| piece.start[i] + go[i] * s), go)
        }
    };
    (-4..=4).any(|k| {
        let (on, go) = near(across * f64::from(k) / 4.);
        // Just outside it, over and under its cap: what holds both goes over the edge.
        let out = [on[0] + go[1] * EPS, on[1] - go[0] * EPS];
        let beside = [EPS, -EPS].map(|h| lift(r.axis, out, r.height + h));
        one(&[beside[0], beside[1], p])
    })
}

/// Whether a treatment reaches a point near an end of its edge that is in a notch. There it stops
/// at the wall that the edge runs into, carried on into the material, so at a slant it reaches
/// further than the edge or less far. Nothing if there is no such flat wall, or no such end near
/// that is `free` of other pieces. Nothing either if a wall there would make no difference, going
/// by `nearest`: how far the piece is, and whether an end of it is what is nearest.
fn up_to_wall(
    piece: &Piece,
    q: P2,
    nearest: (f64, bool),
    free: impl Fn() -> bool,
    (reach, across): (f64, f64),
    solid: impl Fn(P2) -> bool,
    (ends, height): (&Ends, u64),
) -> Option<bool> {
    if crate::flat::near(piece.start, piece.end) {
        return None;
    }
    let at_start = dist(q, piece.start) < dist(q, piece.end);
    let end = if at_start { piece.start } else { piece.end };
    if dist(q, end) > across * 10. {
        return None;
    }
    let inside = match (piece.bow, piece.radius()) {
        (Some(b), Some(own)) => (own - dist(q, b.centre)) * if b.ccw { 1. } else { -1. },
        _ => {
            let go = piece.heading(false);
            (q[1] - end[1]) * go[0] - (q[0] - end[0]) * go[1]
        }
    };
    if inside <= 0. || inside >= reach {
        return None;
    }
    // On from the end, and out of the material beside the edge.
    let go = piece.heading(!at_start);
    let (on, out) = if at_start {
        ([-go[0], -go[1]], [go[1], -go[0]])
    } else {
        (go, [go[1], -go[0]])
    };
    let d = [q[0] - end[0], q[1] - end[1]];
    // Looking for the wall takes long. It is at 15 to 165 degrees to the edge, so it passes a
    // point this far along the edge on a side that is known. The slope is a little over that of
    // 15 degrees, for rounding.
    let past = d[0] * on[0] + d[1] * on[1];
    let slope = 3.8 * (d[0] * out[0] + d[1] * out[1]).abs() + 1e-6;
    let as_well = match nearest {
        (d, false) => past < -slope && d < reach,
        (d, true) => past > slope && d >= reach * 1.5,
    };
    if as_well || !free() {
        return None;
    }
    let way = |a: f64| [0, 1].map(|i| on[i] * a.cos() + out[i] * a.sin());
    // The wall's angle, a little way out and further out. There is material before it only.
    let wall = |far: f64| {
        let holds = |a: f64| solid([0, 1].map(|i| end[i] + way(a)[i] * far));
        let angle = |k: i32| PI * f64::from(k) / 24.;
        let first = (2..=22).find(|k| !holds(angle(*k))).filter(|k| *k > 2)?;
        if (first..=22).any(|k| holds(angle(k))) {
            return None;
        }
        let (mut lo, mut hi) = (angle(first - 1), angle(first));
        for _ in 0..30 {
            let m = f64::midpoint(lo, hi);
            if holds(m) { lo = m } else { hi = m }
        }
        Some(lo)
    };
    let far = known(&ends.walls, (piece, at_start, height), || {
        let (near, far) = (wall(across * 0.1)?, wall(across * 0.3)?);
        ((near - far).abs() <= 1e-3).then_some(far)
    })?;
    let w = way(far);
    // Which side of the wall's line, with the side the edge is on as the positive one.
    let side = |d: P2| w[0] * d[1] - w[1] * d[0];
    Some(side(d) * side([-on[0], -on[1]]) > 0.)
}

/// What is left at a point once edges are treated. An edge may run on inside another body, where
/// there is nothing to take off: `one` says whether a single body holds all of some points. Without
/// `doubt` there may be an answer where there should be none, but no other is different.
fn trimmed_but(
    edges: &[Edges],
    p: V3,
    mut inside: bool,
    has_cap: impl Fn(V3) -> bool,
    one: impl Fn(&[V3]) -> bool,
    (ends, band): (&Ends, &dyn Fn(Axis, f64) -> u64),
    doubt: bool,
) -> Option<bool> {
    for e in edges {
        for r in &e.runs {
            let q = flatten(r.axis, p);
            let t = p[r.axis.index()];
            let down = if r.up { r.height - t } else { t - r.height };
            let t = if e.convex { down } else { -down };
            if t <= 0. || t >= e.along || inside != e.convex {
                continue;
            }
            let reach = if e.round {
                e.across - (e.across.powi(2) - (e.across - t).powi(2)).max(0.).sqrt()
            } else {
                e.across * (1. - t / e.along)
            };
            let (mut touched, mut unsure) = (false, false);
            for piece in &r.pieces {
                // Nothing here looks further than ten times the size.
                if is_beyond(piece, q, 10. * e.across) {
                    continue;
                }
                // A curve has many lines, most of them far away.
                if piece.curve != 0 {
                    let far = |i: usize| (q[i] - piece.start[i]).abs();
                    if far(0).max(far(1)) > reach + dist(piece.start, piece.end) {
                        continue;
                    }
                }
                let (d, end) = piece.distance(q);
                // Where a round offsets *toward* the centre of an arc tighter than its own
                // radius (b.ccw == e.convex), the offset collapses into a 3D corner blend
                // whose exact shape isn't modelled. Mark the height-dependent blend zone
                // unsure without overriding adjacent straight-edge trims.
                if let Some(b) = piece.bow
                    && e.round
                    && b.ccw == e.convex
                    && piece.radius().is_some_and(|rad| rad < e.across - JOIN)
                    && !crate::flat::near(piece.start, piece.end)
                {
                    unsure |= d < reach * 1.5 || dist(q, b.centre) < reach * 2.;
                    continue;
                }
                // Where the lines of one curve join isn't an end of it.
                let end = end && piece.curve == 0;
                // In a notch, it stops at the plane of the wall there.
                if e.convex && piece.curve == 0 {
                    let free = || !joined(edges, r, piece, q, ends);
                    let level = |q: P2| has_cap(lift(r.axis, q, p[r.axis.index()]));
                    // That wall may be of what the edge stands on, past its cap.
                    let past = r.height + if r.up { 2e-3 } else { -2e-3 };
                    let beyond = |q: P2| has_cap(lift(r.axis, q, past));
                    if let Some(on) = up_to_wall(
                        piece,
                        q,
                        (d, end),
                        free,
                        (reach, e.across),
                        level,
                        (ends, band(r.axis, p[r.axis.index()])),
                    )
                    .or_else(|| {
                        up_to_wall(
                            piece,
                            q,
                            (d, end),
                            free,
                            (reach, e.across),
                            beyond,
                            (ends, band(r.axis, past)),
                        )
                    }) {
                        touched |= on && !buried(r, piece, p, e.across, &one);
                        continue;
                    }
                }
                // A convex edge removes material only on the material (left) side of its
                // oriented piece — never across an air gap into a separate neighbouring wall.
                // Guard only `!end` so re-entrant corners near an endpoint stay conservative.
                if !end && e.convex {
                    let material_side = match (piece.bow, piece.radius()) {
                        (Some(b), Some(rad)) => {
                            let radial = dist(q, b.centre);
                            if b.ccw { rad - radial } else { radial - rad }
                        }
                        _ => {
                            let dx = piece.end[0] - piece.start[0];
                            let dy = piece.end[1] - piece.start[1];
                            let len = dx.hypot(dy);
                            if len > 1e-12 {
                                (dx * (q[1] - piece.start[1]) - dy * (q[0] - piece.start[0])) / len
                            } else {
                                0.
                            }
                        }
                    };
                    if material_side < -JOIN {
                        continue;
                    }
                }
                touched |= !end && d < reach && !(e.convex && buried(r, piece, p, e.across, &one));
                // A treatment stops square at an end that nothing joins, or runs on from it.
                let level = |q: P2| has_cap(lift(r.axis, q, p[r.axis.index()]));
                unsure = unsure
                    || !touched
                        && end
                        && d < reach * 1.5
                        && (!e.convex
                            || joined(edges, r, piece, q, ends)
                            || if doubt {
                                tapers_off(
                                    piece,
                                    q,
                                    e.across,
                                    level,
                                    (ends, band(r.axis, p[r.axis.index()])),
                                )
                            } else {
                                ends.unsure.set(true);
                                false
                            });
            }
            if e.convex && !touched {
                let level = |q: P2| has_cap(lift(r.axis, q, p[r.axis.index()]));
                let height = (ends, band(r.axis, p[r.axis.index()]));
                // Not beside an arc whose round closes up into a corner blend, as above.
                let blend = |c: &Piece| {
                    e.round
                        && c.bow.is_some_and(|b| b.ccw)
                        && c.radius().is_some_and(|rad| rad < e.across - JOIN)
                };
                touched = r
                    .pieces
                    .iter()
                    .filter(|c| !is_beyond(c, q, REACH * e.across))
                    .filter(|c| c.curve == 0 && !blend(c) && c.distance(q).1)
                    .any(|c| runs_on(c, q, reach, e.across, level, height));
            }
            // A concave edge sits on a cap at `r.height`; it cannot add material where no
            // supporting cap exists behind that plane. The 1e-3 mm offset (> JOIN) clears
            // rounding between untidied `r.height` and tidied prism bounds.
            if (touched || unsure) && !e.convex {
                let mut on_cap = p;
                on_cap[r.axis.index()] = if r.up {
                    r.height - 1e-3
                } else {
                    r.height + 1e-3
                };
                if !has_cap(on_cap) {
                    continue;
                }
            }
            if touched {
                inside = !e.convex;
            } else if unsure {
                return None;
            }
        }
    }
    Some(inside)
}

impl Holes {
    pub(super) fn empties(&self, rel: V3) -> bool {
        let t = dot(rel, self.into);
        let r = norm(sub(rel, scale(self.into, t)));
        let own = self.diameter / 2.;
        if t < 0. {
            return false;
        }
        let deep = self.depth.unwrap_or(f64::INFINITY);
        (t < deep && r < own)
            || self
                .counterbore
                .is_some_and(|[d, depth]| t < depth && r < d / 2.)
            || self
                .countersink
                .is_some_and(|[d, a]| r < d / 2. - t * (a / 2.).to_radians().tan())
            || self
                .point
                .is_some_and(|a| t >= deep && r < own - (t - deep) * (a / 2.).to_radians().tan())
    }
}

/// Two directions square to a third and to each other.
pub fn square_to(d: V3) -> (V3, V3) {
    let least = (0..3)
        .min_by(|a, b| d[*a].abs().total_cmp(&d[*b].abs()))
        .unwrap_or(0);
    let mut helper = [0.; 3];
    helper[least] = 1.;
    let x = cross(helper, d);
    let x = scale(x, 1. / norm(x));
    (x, cross(d, x))
}

impl Prism {
    pub(super) fn holds(&self, p: V3) -> bool {
        let t = p[self.axis.index()];
        self.lo <= t && t < self.hi && self.contains_uv(flatten(self.axis, p))
    }

    /// Whether `uv` lies inside this prism's 2D region (inside `outline` and outside all `voids`).
    pub fn contains_uv(&self, uv: P2) -> bool {
        self.outline.contains(uv) && !self.voids.iter().any(|v| v.contains(uv))
    }

    /// Whether its outline and voids touch each other or themselves anywhere, which no sketch
    /// can have.
    pub(super) fn pinched(&self) -> bool {
        std::iter::once(&self.outline)
            .chain(&self.voids)
            .any(Loop::crosses_itself)
            || self.voids.iter().enumerate().any(|(i, v)| {
                v.touches(&self.outline) || self.voids[..i].iter().any(|w| v.touches(w))
            })
    }

    /// Minimum distance from `uv` to any boundary loop (`outline` or `voids`) of this prism.
    pub fn boundary_distance(&self, uv: P2) -> f64 {
        self.voids
            .iter()
            .fold(self.outline.distance(uv), |d, v| d.min(v.distance(uv)))
    }

    /// Whether it's a bend in a sheet: part of a ring, cut off square.
    pub fn is_bend(&self) -> bool {
        if !self.voids.is_empty() {
            return false;
        }
        let bows: Vec<_> = self.outline.pieces.iter().filter_map(|p| p.bow).collect();
        self.outline.pieces.len() == 4
            && matches!(bows[..], [a, b] if crate::flat::near(a.centre, b.centre))
    }

    /// Whether it's open along one side of the part.
    pub fn channel(&self, b: &Block) -> bool {
        let (lo, hi) = self.outline.bounds();
        let (from, to) = (flatten(self.axis, b.lo), flatten(self.axis, b.hi));
        (0..2).any(|i| {
            let j = 1 - i;
            (lo[i] < from[i] - JOIN) != (hi[i] > to[i] + JOIN) && lo[j] > from[j] && hi[j] < to[j]
        })
    }

    pub(super) fn same(&self, o: &Prism) -> bool {
        if self.adds != o.adds
            || self.axis != o.axis
            || (self.lo - o.lo).abs() >= JOIN
            || (self.hi - o.hi).abs() >= JOIN
            || !self.outline.same(&o.outline)
            || self.voids.len() != o.voids.len()
        {
            return false;
        }
        let mut used = vec![false; o.voids.len()];
        self.voids.iter().all(|v| {
            if let Some(pos) = o
                .voids
                .iter()
                .enumerate()
                .position(|(k, w)| !used[k] && v.same(w))
            {
                used[pos] = true;
                true
            } else {
                false
            }
        })
    }
}

/// The way out of a face, as an axis and a sign, for a hole on it.
pub fn facing(into: V3) -> Option<(Axis, bool)> {
    [Axis::X, Axis::Y, Axis::Z].into_iter().find_map(|a| {
        (dot(into, direction(a)).abs() > 1. - 1e-12).then(|| (a, into[a.index()] < 0.))
    })
}

/// A point as a flat face has it, whose first direction is mirrored on three of them.
pub fn on_face(axis: Axis, up: bool, p: V3) -> P2 {
    let [u, v] = across(axis).map(|i| p[i]);
    match (axis, up) {
        (Axis::Z, false) => [u, -v],
        (Axis::Y, true) | (Axis::X, false) => [-u, v],
        _ => [u, v],
    }
}
