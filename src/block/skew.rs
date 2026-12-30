//! Cuts that run across the main axis at an angle to the other two, such as the sloped top of
//! a boss in a corner, or a flat that faces a corner of the part.
//!
//! A slope that ends on a wall may only take what is in front of that wall. Unless the wall is
//! square to the slope, no straight cut does so, and the wall is put back where the cut goes
//! into it.

use super::*;
use crate::emit::round10;

/// A cut on a frame of its own, made before the cuts along the axes.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Skew {
    pub cut: Slant,
    /// The sides of the cut that leave no face.
    #[serde(skip)]
    pub(super) free: Vec<Free>,
    /// How far its ends are past the faces that it leaves, unless they are past the part.
    #[serde(skip)]
    pub(super) wide: Option<f64>,
    /// What the cut takes from the walls that it ends on.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub walls: Vec<Prism>,
}

/// A side of a cut that leaves no face, so that it has to be clear of what stands there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Free {
    pub(super) side: Piece,
    /// How far it is from what the cut leaves.
    pub(super) by: f64,
    /// The part of it to look at. Where it goes straight on from a face there's material right
    /// behind it at first, and only its front has to be clear.
    pub(super) share: (f64, f64),
}

/// How much of a cut to put in a plan.
enum Reach {
    None,
    Own,
    All,
}

/// A plan with one more cut, and what puts its walls back.
fn with(block: &Block, s: &Skew, reach: Reach) -> Block {
    let mut out = block.clone();
    if let (Reach::Own, Some(cut)) = (&reach, squared(&s.cut)) {
        out.cuts.push(cut);
        out.cuts.extend(s.walls.iter().cloned());
        return out;
    }
    let huge = 1e6;
    let corners = [[-huge, -huge], [huge, -huge], [huge, huge], [-huge, huge]];
    let outline = Loop {
        pieces: (0..4)
            .map(|i| Piece::line(corners[i], corners[(i + 1) % 4]))
            .collect(),
    };
    if let Some(cut) = squared(&s.cut) {
        if let Reach::All = reach {
            out.cuts.push(Prism {
                lo: -huge,
                hi: huge,
                outline,
                ..cut
            });
        }
        out.cuts.extend(s.walls.iter().cloned());
        return out;
    }
    let whole = || Slant {
        origin: scale(s.cut.out, -huge),
        thickness: 2. * huge,
        outline,
        ..s.cut.clone()
    };
    let cut = match reach {
        Reach::Own => s.cut.clone(),
        Reach::All => whole(),
        Reach::None => Slant {
            thickness: 0.,
            ..s.cut.clone()
        },
    };
    out.skews.push(Skew { cut, ..s.clone() });
    out
}

impl Skew {
    /// Whether there is material at a point after it.
    pub fn leaves(&self, p: V3, before: bool) -> bool {
        drawn(&self.walls, p, before && !self.cut.holds(p))
    }

    pub(super) fn points(&self, step: f64) -> Vec<V3> {
        let mut out = self.cut.points(step);
        // It may be much longer than what it cuts, so look all along its sides for anything
        // that it leaves standing.
        let deep = self.cut.thickness;
        for q in &self.cut.outline.pieces {
            for share in 0..12 {
                let m = q.at((f64::from(share) + 0.5) / 12.);
                let n = front(q, m);
                for side in [step, -step] {
                    let m = [m[0] + n[0] * side, m[1] + n[1] * side];
                    out.extend(
                        (0..48).map(|k| self.cut.place(m, deep * (f64::from(k) + 0.5) / 48.)),
                    );
                }
            }
        }
        for w in &self.walls {
            out.extend(prism_points(w, step));
        }
        out
    }
}

/// How far a cut goes on past the corner that it takes off.
const CLEAR: f64 = 1.;

/// The way that a cut which leaves this face runs, if it's straight across the main axis.
fn runs(solid: &Solid, f: usize, main: Axis) -> Option<V3> {
    if solid.stance(f, main) != Stance::Other {
        return None;
    }
    let m = direction(main);
    let way = match &solid.part.faces[f].surface {
        Surface::Plane { frame } => cross(frame.z, m),
        Surface::Cylinder { frame, .. } if dot(frame.z, m).abs() < 1e-6 => frame.z,
        _ => return None,
    };
    let flat = sub(way, scale(m, dot(way, m)));
    let long = norm(flat);
    (long > 1e-3).then(|| scale(flat, 1. / long))
}

/// The ways in which each part of a group could be cut like this, or `None` if some of it
/// couldn't.
pub(super) fn skew_ways(
    solid: &Solid,
    main: Axis,
    group: &BTreeSet<usize>,
    around: (V3, V3),
) -> Option<Vec<Vec<Skew>>> {
    let mut by_run: Vec<(V3, BTreeSet<usize>)> = Vec::new();
    let is_cap = |f: &usize| matches!(solid.stance(*f, main), Stance::Cap { .. });
    let (caps, faces): (BTreeSet<usize>, BTreeSet<usize>) = group.iter().partition(|f| is_cap(f));
    for f in faces {
        let run = runs(solid, f, main)?;
        let known = by_run.iter_mut().find(|(w, _)| norm(cross(*w, run)) < 1e-6);
        match known {
            Some((_, faces)) => {
                faces.insert(f);
            }
            None => by_run.push((run, BTreeSet::from([f]))),
        }
    }
    // A cap is the ledge that a cut ends under.
    for f in caps {
        let beside = solid.neighbours(f);
        let (_, faces) = by_run
            .iter_mut()
            .find(|(_, faces)| !faces.is_disjoint(&beside))?;
        faces.insert(f);
    }
    let mut out = Vec::new();
    for (run, faces) in by_run {
        let turned = Turn::new(solid, main, run, around)?;
        for part in groups(solid, &faces, &BTreeSet::new()) {
            let mut found = turned.notches(&part);
            if let [f] = part.iter().copied().collect::<Vec<_>>()[..] {
                found.extend(corners(solid, main, f));
            }
            if found.is_empty() {
                return None;
            }
            out.push(found);
        }
    }
    Some(out)
}

/// The part turned about its main axis, so that a skew cut runs along another axis.
struct Turn {
    main: Axis,
    rows: [V3; 3],
    solid: Solid,
    /// What all of the part was cut from lies in this.
    around: (V3, V3),
}

impl Turn {
    fn new(solid: &Solid, main: Axis, run: V3, around: (V3, V3)) -> Option<Self> {
        let m = main.index();
        let mut rows = [[0.; 3]; 3];
        rows[m] = direction(main);
        rows[(m + 1) % 3] = run;
        rows[(m + 2) % 3] = cross(rows[m], run);
        let part = solid
            .part
            .transformed(&rows.map(|r| [r[0], r[1], r[2], 0.]))
            .ok()?;
        let reach = |r: V3| {
            (0..3).fold((0., 0.), |(lo, hi), k| {
                let (a, b) = (r[k] * around.0[k], r[k] * around.1[k]);
                (lo + a.min(b), hi + a.max(b))
            })
        };
        let spans = rows.map(reach);
        Some(Turn {
            around: (spans.map(|s| s.0), spans.map(|s| s.1)),
            main,
            rows,
            solid: Solid::new(part),
        })
    }

    /// The cuts that leave these faces one after the other and are open to one side. Each
    /// goes on past the faces before it turns away, at the ends and at the sides.
    fn notches(&self, group: &BTreeSet<usize>) -> Vec<Skew> {
        let axis = [Axis::X, Axis::Y, Axis::Z][(self.main.index() + 1) % 3];
        let Some(chain) = self.chain(group, axis) else {
            return Vec::new();
        };
        let (iu, im) = if across(axis)[0] == self.main.index() {
            (1, 0)
        } else {
            (0, 1)
        };
        let k = axis.index();
        let box2 = (flatten(axis, self.around.0), flatten(axis, self.around.1));
        let past = |v: f64| (v - JOIN).ceil() + CLEAR;
        let spans = group.iter().map(|f| self.solid.span(*f, axis));
        let own = spans.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), (c, d)| {
            (a.min(c), b.max(d))
        });
        let whole = (-past(-self.around.0[k]), past(self.around.1[k]));
        let wides = [
            (whole, None),
            ((own.0 - CLEAR, own.1 + CLEAR), Some(CLEAR)),
            (
                (own.0 - 0.1 * CLEAR, own.1 + 0.1 * CLEAR),
                Some(0.1 * CLEAR),
            ),
        ];
        let (first, last) = (chain[0], chain[chain.len() - 1]);
        // A side may only be flush with a level of the part itself, which has the same number.
        let levels: Vec<f64> = (0..self.solid.part.faces.len())
            .filter_map(|f| match self.solid.stance(f, self.main) {
                Stance::Cap { height, .. } => Some(tidy(height)),
                _ => None,
            })
            .collect();
        let shared = |p: &Piece| {
            let level = |h: &f64| (p.start[im] - h).abs() < 1e-9 && (p.end[im] - h).abs() < 1e-9;
            levels.iter().any(level)
        };
        // How far to go on before it turns away: some way, or right past the part.
        let ways = [1., 0.1, 0., f64::INFINITY];
        let ons = ways.map(|a| ways.map(|b| (a, b)));
        let ons: Vec<(f64, f64)> = ons.into_iter().flatten().collect();
        let mut out = Vec::new();
        for (i, sign) in [(iu, 1.), (iu, -1.), (im, 1.), (im, -1.)] {
            let shares = [0., 0.5, 1.];
            let shut = |p: &Piece| shares.iter().any(|s| front(p, p.at(*s))[i] * sign < -1e-6);
            if chain.iter().any(shut) {
                continue;
            }
            let far = if sign > 0. {
                past(box2.1[i])
            } else {
                -past(-box2.0[i])
            };
            for &(on, off) in &ons {
                let past_all = |p: &Piece| {
                    let (a, b) = (p.end, beyond(p, 1.));
                    let d = b[1 - i] - a[1 - i];
                    let room = if d > 0. {
                        past(box2.1[1 - i]) - a[1 - i]
                    } else {
                        a[1 - i] + past(-box2.0[1 - i])
                    };
                    (d.abs() > 1e-3).then(|| (room + CLEAR) / d.abs())
                };
                let far_on = |p: &Piece, by: f64| {
                    let by = if by.is_finite() {
                        Some(by * CLEAR)
                    } else {
                        past_all(p)
                    };
                    by.map(|by| beyond(p, by))
                };
                let ends = far_on(&first.reversed(), on).zip(far_on(&last, off));
                let Some((start, stop)) = ends else {
                    continue;
                };
                if (start[1 - i] - stop[1 - i]).abs() < JOIN {
                    continue;
                }
                let level = |mut p: P2| {
                    p[i] = if sign > 0. {
                        far.max(p[i])
                    } else {
                        far.min(p[i])
                    };
                    p
                };
                let points = [stop, level(stop), level(start), start].map(|p| p.map(round10));
                // A flat goes straight on.
                let mut pieces = chain.clone();
                let n = pieces.len();
                if pieces[0].bow.is_none() {
                    pieces[0].start = points[3];
                } else {
                    pieces.insert(0, Piece::line(points[3], first.start));
                }
                let n = pieces.len().max(n);
                if pieces[n - 1].bow.is_none() {
                    pieces[n - 1].end = points[0];
                } else {
                    pieces.push(Piece::line(last.end, points[0]));
                }
                pieces.extend(points.windows(2).map(|w| Piece::line(w[0], w[1])));
                pieces.retain(|p| dist(p.start, p.end) > JOIN);
                let free = |side: Piece, by: f64, share: (f64, f64)| Free {
                    side: side.reversed(),
                    by: by.min(1.) * CLEAR,
                    share,
                };
                let free = [
                    free(Piece::line(points[3], first.start), on, (0.3, 1.)),
                    free(Piece::line(last.end, points[0]), off, (0., 0.7)),
                    free(Piece::line(points[0], points[1]), off, (0., 1.)),
                    free(Piece::line(points[1], points[2]), 1., (0., 1.)),
                    free(Piece::line(points[2], points[3]), on, (0., 1.)),
                ];
                let free: Vec<Free> = free
                    .into_iter()
                    .filter(|f| dist(f.side.start, f.side.end) > JOIN && !shared(&f.side))
                    .collect();
                // One that turns away at once is flush with whatever stands there.
                if free.iter().any(|f| f.by == 0.) {
                    continue;
                }
                // The material is on the left of the faces, so the cut is on their right.
                let outline = Loop {
                    pieces: pieces.iter().rev().map(|p| p.reversed()).collect(),
                };
                if outline.area() < JOIN || crosses(&outline) {
                    continue;
                }
                out.extend(wides.iter().filter_map(|&((lo, hi), wide)| {
                    self.back(
                        &Prism {
                            adds: false,
                            axis,
                            lo,
                            hi,
                            outline: outline.clone(),
                            voids: Vec::new(),
                            named: None,
                        },
                        &free,
                        wide,
                    )
                }));
            }
        }
        out
    }

    /// The section of some faces that all run along an axis, if each goes on from the last.
    fn chain(&self, group: &BTreeSet<usize>, axis: Axis) -> Option<Vec<Piece>> {
        let mut left = Vec::new();
        for f in group {
            let wall = self
                .solid
                .unroll(*f, axis, &BTreeSet::new(), Stock::Profile)?;
            left.extend(wall.full_stretch()?);
        }
        let first = (0..left.len()).find(|i| {
            let start = left[*i].start;
            !left.iter().any(|q| crate::flat::near(q.end, start))
        })?;
        let mut chain = vec![left.swap_remove(first)];
        while !left.is_empty() {
            let end = chain[chain.len() - 1].end;
            let next = left.iter().position(|q| crate::flat::near(q.start, end))?;
            chain.push(left.swap_remove(next));
        }
        Some(chain)
    }

    /// A cut in the turned part, as it is in the part itself.
    fn back(&self, p: &Prism, free: &[Free], wide: Option<f64>) -> Option<Skew> {
        if p.adds || p.axis == self.main || !p.voids.is_empty() {
            return None;
        }
        let [u, v] = across(p.axis).map(|i| self.rows[i]);
        let out = cross(u, v);
        // An outline across `y` is seen from behind.
        let from = if dot(out, self.rows[p.axis.index()]) > 0. {
            p.lo
        } else {
            -p.hi
        };
        Some(Skew {
            cut: Slant {
                origin: scale(out, from).map(round10),
                x: u,
                out,
                thickness: tidy(p.hi - p.lo),
                outline: p.outline.clone(),
            },
            free: free.to_vec(),
            wide,
            walls: Vec::new(),
        })
    }
}

/// Where a line that goes straight on from the end of a piece is after some way.
fn beyond(p: &Piece, by: f64) -> P2 {
    let n = front(p, p.end);
    // The material is on its left.
    [p.end[0] - n[1] * by, p.end[1] + n[0] * by]
}

/// A slope's cuts up to the wall that it ends on, wide of the slope.
fn corners(solid: &Solid, main: Axis, f: usize) -> impl Iterator<Item = Skew> {
    [CLEAR, 0.1 * CLEAR]
        .into_iter()
        .filter_map(move |wider| corner(solid, main, f, wider, 0.))
}

/// The cut that takes a corner off and leaves one slope, whatever wall the slope ends on.
fn corner(solid: &Solid, main: Axis, f: usize, wider: f64, into: f64) -> Option<Skew> {
    let Surface::Plane { frame } = &solid.part.faces[f].surface else {
        return None;
    };
    let (inner, out) = solid.outward(f)?;
    let n = scale(frame.z, dot(frame.z, out).signum());
    let m = direction(main);
    // Away from the wall, and along the cut.
    let u = sub(n, scale(m, dot(n, m)));
    let u = scale(u, 1. / norm(u));
    let run = cross(u, m);
    let edges = solid.part.faces[f].loops.iter().flat_map(|l| &l.edges);
    let rim: Vec<V3> = edges
        .flat_map(|(e, _)| {
            let e = &solid.part.edges[*e];
            [e.start, e.end]
                .into_iter()
                .chain(e.samples.iter().copied())
        })
        .collect();
    let span = |d: V3| {
        rim.iter()
            .map(|p| dot(*p, d))
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), v| {
                (a.min(v), b.max(v))
            })
    };
    let ((near, far), (from, to)) = (span(u), span(run));
    let (near, from, to) = (near - into, from - wider, to + wider);
    let up = dot(n, m).signum();
    let height = |at: f64| (dot(n, frame.origin) - at * dot(n, u)) / dot(n, m);
    let top = height(near);
    let end = top + up * wider;
    let points = [
        [near, top],
        [far + wider, height(far + wider)],
        [far + wider, end],
        [near, end],
    ]
    .map(|p| p.map(round10));
    let mut pieces: Vec<Piece> = (0..4)
        .map(|i| Piece::line(points[i], points[(i + 1) % 4]))
        .filter(|p| dist(p.start, p.end) > JOIN)
        .collect();
    if up < 0. {
        pieces = pieces.iter().rev().map(|p| p.reversed()).collect();
    }
    // Where the near side of the cut stands, in the plane across the main axis.
    let place = |at: f64| flatten(main, add(scale(u, near), scale(run, at)));
    let foot_line: Vec<P2> = (0..=64)
        .map(|k| place(from + (to - from) * f64::from(k) / 64.))
        .collect();
    let mut walls = Vec::new();
    let mut deepest = 0_f64;
    let mut meets = false;
    // The cut is wider than the slope may be, so it may reach the walls beside those too.
    let upright = |g: &usize| solid.stance(*g, main) == Stance::Wall;
    let mut near_by: BTreeSet<usize> = solid.neighbours(f).into_iter().filter(upright).collect();
    for g in near_by.clone() {
        near_by.extend(solid.neighbours(g).into_iter().filter(upright));
    }
    for g in near_by {
        let stretch = solid
            .unroll(g, main, &BTreeSet::new(), Stock::Profile)
            .and_then(|w| w.full_stretch())
            .unwrap_or_default();
        // Any other wall is left as it is, for the check to find.
        let [wall] = stretch[..] else {
            continue;
        };
        // The slope is in front of a wall that it ends on, and behind its own sides.
        if behind(&wall, flatten(main, inner)) > 0. {
            continue;
        }
        let deep = foot_line
            .iter()
            .filter(|p| !wall.distance(**p).1)
            .map(|p| behind(&wall, *p))
            .fold(0., f64::max);
        let faces_it = || behind(&wall, foot_line[32]) > -JOIN;
        if deep < JOIN {
            meets |= faces_it();
            continue;
        }
        deepest = deepest.max(deep);
        // All of the wall that is beside the cut and faces the slope.
        let slack = 2. * deep;
        let at = |p: P2, d: V3| dot(lift(main, p, 0.), d);
        let beside: Vec<u32> = (0..=400)
            .filter(|k| {
                let p = wall.at(f64::from(*k) / 400.);
                let t = at(p, run);
                t > from - slack && t < to + slack && at(front(&wall, p), u) > 0.
            })
            .collect();
        let (Some(first), Some(last)) = (beside.first(), beside.last()) else {
            continue;
        };
        let (first, last) = (*first, *last);
        if (last - first) as usize + 1 != beside.len() {
            return None;
        }
        // Its ends are between two of the places looked at. They aren't each other's mirror
        // image, since the same rounding of both would give the arc another radius than the
        // wall's without showing, and the two have to be one face.
        let (first, last) = (first.saturating_sub(1), (last + 2).min(400));
        let share = |k: u32| wall.at(f64::from(k) / 400.);
        let start = if first == 0 { wall.start } else { share(first) };
        let stop = if last == 400 { wall.end } else { share(last) };
        let farthest = beside
            .iter()
            .map(|k| at(share(*k), u))
            .fold(f64::NEG_INFINITY, f64::max);
        let low = height(farthest) - up * 0.5 * CLEAR;
        // It goes on past the cut, unless the wall is lower than that.
        let (bottom, ceiling) = solid.span(g, main);
        let tall = if up > 0. {
            (end + wider).min(ceiling)
        } else {
            (end - wider).max(bottom)
        };
        if (tall - low) * up < JOIN {
            continue;
        }
        let thick = 1.2 * deep + 0.5 * into;
        let back = |p: P2| {
            let n = front(&wall, p);
            [p[0] - thick * n[0], p[1] - thick * n[1]]
        };
        let inside = Piece {
            start,
            end: stop,
            ..wall
        };
        let outside = Piece {
            start: back(stop),
            end: back(start),
            bow: wall.bow.map(|b| Bow { ccw: !b.ccw, ..b }),
            ..wall
        };
        // A post thinner than that has no such back.
        if wall
            .radius()
            .is_some_and(|r| wall.bow.is_some_and(|b| b.ccw) && r < 2. * thick)
        {
            return None;
        }
        walls.push(Prism {
            adds: true,
            axis: main,
            lo: tidy(low.min(tall)),
            hi: tidy(low.max(tall)),
            outline: Loop {
                pieces: vec![
                    inside,
                    Piece::line(inside.end, outside.start),
                    outside,
                    Piece::line(outside.end, inside.start),
                ],
            },
            voids: Vec::new(),
            named: None,
        });
    }
    // A side that only just touches a wall leaves a sliver, and since the wall is put back
    // the cut may as well go into it.
    if (deepest > 0. || meets) && into == 0. {
        return corner(solid, main, f, wider, (0.1 * deepest).max(0.1 * CLEAR));
    }
    if walls.is_empty() {
        return None;
    }
    let seen = |a: P2, b: P2| {
        let p = Piece::line(a, b);
        if up < 0. { p.reversed() } else { p }
    };
    let side = |a: P2, b: P2, by: f64| Free {
        side: seen(a, b),
        by,
        share: (0., 1.),
    };
    let free = vec![
        side(points[3], points[0], into),
        side(points[1], points[2], wider),
        side(points[2], points[3], wider),
    ];
    Some(Skew {
        cut: Slant {
            origin: scale(run, from).map(round10),
            x: u,
            out: run,
            thickness: tidy(to - from),
            outline: Loop { pieces },
        },
        free,
        wide: Some(wider),
        walls,
    })
}

/// Whether the straight parts of an outline cross or run back over each other, which can't be
/// drawn.
pub(super) fn crosses(outline: &Loop) -> bool {
    let n = outline.pieces.len();
    let line = |i: usize| {
        let p = outline.pieces[i % n];
        p.bow.is_none().then_some(p)
    };
    let side = |l: &Piece, p: P2| {
        let d = [l.end[0] - l.start[0], l.end[1] - l.start[1]];
        (d[0] * (p[1] - l.start[1]) - d[1] * (p[0] - l.start[0])) / d[0].hypot(d[1])
    };
    (0..n).any(|i| {
        let Some(a) = line(i) else {
            return false;
        };
        let turned_back = line(i + 1).is_some_and(|next| {
            // The pieces may be listed against the way they run.
            let (p, q) = if dist(a.end, next.start) < JOIN {
                (a.start, next.end)
            } else {
                (a.end, next.start)
            };
            next.distance(p).0 < JOIN || a.distance(q).0 < JOIN
        });
        let mut others = (i + 2..n).filter(|j| (j + 1) % n != i).filter_map(line);
        turned_back
            || others.any(|b| {
                let across = |l: &Piece, m: &Piece| side(l, m.start) * side(l, m.end) < 0.;
                let touch = |l: &Piece, m: &Piece| {
                    l.distance(m.start).0 < JOIN || l.distance(m.end).0 < JOIN
                };
                across(&a, &b) && across(&b, &a) || touch(&a, &b) || touch(&b, &a)
            })
    })
}

/// The way out of the material at a place on a wall, whose material is on its left.
fn front(wall: &Piece, p: P2) -> P2 {
    let (d, ccw) = match wall.bow {
        Some(b) => ([p[0] - b.centre[0], p[1] - b.centre[1]], b.ccw),
        None => (
            [wall.end[1] - wall.start[1], wall.start[0] - wall.end[0]],
            true,
        ),
    };
    let long = d[0].hypot(d[1]) * if ccw { 1. } else { -1. };
    d.map(|v| v / long)
}

/// How far a point is behind the surface of a wall, on the side of its material.
pub(super) fn behind(wall: &Piece, p: P2) -> f64 {
    match (wall.bow, wall.radius()) {
        (Some(b), Some(r)) => (r - dist(p, b.centre)) * if b.ccw { 1. } else { -1. },
        _ => {
            let n = front(wall, p);
            (wall.start[0] - p[0]) * n[0] + (wall.start[1] - p[1]) * n[1]
        }
    }
}

/// A cut along an axis, on a frame of its own.
fn slanted(p: &Prism) -> Slant {
    let [x, y] = across(p.axis).map(|i| std::array::from_fn(|k| f64::from(u8::from(k == i))));
    let out = cross(x, y);
    // An outline across `y` is seen from behind.
    let from = if dot(out, direction(p.axis)) > 0. {
        p.lo
    } else {
        -p.hi
    };
    Slant {
        origin: scale(out, from),
        x,
        out,
        thickness: p.hi - p.lo,
        outline: p.outline.clone(),
    }
}

/// A cut on a frame that is square to the axes, as an outline carried along one.
pub(super) fn squared(cut: &Slant) -> Option<Prism> {
    let (axis, up) = facing(scale(cut.out, -1.))?;
    let y = cross(cut.out, cut.x);
    let put = |q: P2| {
        let p = add(cut.origin, add(scale(cut.x, q[0]), scale(y, q[1])));
        flatten(axis, p).map(tidy)
    };
    // Whether the outline keeps its sense, or is seen from behind.
    let [u, v] = across(axis);
    let seen = cut.x[u] * y[v] - cut.x[v] * y[u] > 0.;
    let mut pieces: Vec<Piece> = cut
        .outline
        .pieces
        .iter()
        .map(|p| Piece {
            start: put(p.start),
            end: put(p.end),
            bow: p.bow.map(|b| Bow {
                centre: put(b.centre),
                ccw: b.ccw == seen,
            }),
            curve: p.curve,
        })
        .collect();
    if !seen {
        pieces = pieces.iter().rev().map(|p| p.reversed()).collect();
    }
    let from = cut.origin[axis.index()];
    let to = if up {
        from + cut.thickness
    } else {
        from - cut.thickness
    };
    Some(Prism {
        adds: false,
        axis,
        lo: tidy(from.min(to)),
        hi: tidy(from.max(to)),
        outline: Loop { pieces },
        voids: Vec::new(),
        named: None,
    })
}

/// Whether a surface is the one that a piece of a section stands for.
fn is_on(surface: &Surface, axis: Axis, p: &Piece) -> bool {
    const SLACK: f64 = 1e-6;
    match (surface, p.bow, p.radius()) {
        (Surface::Cylinder { frame, radius }, Some(b), Some(r)) => {
            norm(cross(frame.z, direction(axis))) < 1e-9
                && dist(flatten(axis, frame.origin), b.centre) < SLACK
                && (radius - r).abs() < SLACK
        }
        (Surface::Plane { frame }, None, _) => {
            let n = lift(axis, front(p, p.start), 0.);
            norm(cross(frame.z, n)) < 1e-9 && behind(p, flatten(axis, frame.origin)).abs() < SLACK
        }
        _ => false,
    }
}

/// How far back and how far on an outline's piece goes in a direction. An arc is up to half a
/// turn.
fn span_of(p: &Piece, d: P2) -> (f64, f64) {
    let of = |q: P2| q[0] * d[0] + q[1] * d[1];
    let (a, b) = (of(p.start), of(p.end));
    let (mut lo, mut hi) = (a.min(b), a.max(b));
    if let (Some(b), Some(r)) = (p.bow, p.radius()) {
        // Only the arc itself is beyond its chord.
        let beyond = front(&Piece::line(p.start, p.end), p.start);
        let way = if b.ccw { r } else { -r } / d[0].hypot(d[1]).max(f64::MIN_POSITIVE);
        for by in [way, -way] {
            let q = [b.centre[0] + by * d[0], b.centre[1] + by * d[1]];
            let out = (q[0] - p.start[0]) * beyond[0] + (q[1] - p.start[1]) * beyond[1];
            if (out > 0.) == b.ccw {
                (lo, hi) = (lo.min(of(q)), hi.max(of(q)));
            }
        }
    }
    (lo, hi)
}

/// Whether an outline turns only one way, all round.
fn convex(outline: &Loop) -> bool {
    let n = outline.pieces.len();
    let heads = |p: &Piece, at: P2| {
        let f = front(p, at);
        [-f[1], f[0]]
    };
    let turns = (0..n).map(|i| {
        let (p, q) = (&outline.pieces[i], &outline.pieces[(i + 1) % n]);
        let (a, b) = (heads(p, p.end), heads(q, q.start));
        (a[0] * b[1] - a[1] * b[0], a[0] * b[0] + a[1] * b[1])
    });
    let turns: Vec<(f64, f64)> = turns.collect();
    outline.area() > 0.
        && outline
            .pieces
            .iter()
            .all(|p| p.bow.is_none_or(|b| b.ccw && p.sweep() < 3.1))
        && turns
            .iter()
            .all(|(s, c)| *s > -1e-7 && (*s > 1e-7 || *c > 0.))
}

impl Checker<'_> {
    /// The cuts along an axis that leave one slope and go into a wall that it ends on, each
    /// with what puts the wall back.
    pub(super) fn walled_corners(
        &self,
        main: Option<Axis>,
        group: &BTreeSet<usize>,
    ) -> Vec<(Opening, Skew)> {
        let (Some(main), [f]) = (main, &group.iter().copied().collect::<Vec<_>>()[..]) else {
            return Vec::new();
        };
        let sides = [Axis::X, Axis::Y, Axis::Z].into_iter();
        let mut sides = sides.filter(|a| *a != main);
        if self.solid.stance(*f, main) != Stance::Other
            || !sides.any(|a| self.solid.stance(*f, a) == Stance::Wall)
        {
            return Vec::new();
        }
        let step = (self.size * 1e-4).clamp(2e-3, 0.05);
        corners(self.solid, main, *f)
            .filter(|s| !s.walls.is_empty() && self.backed(s, step))
            .filter_map(|s| {
                let mut all = vec![squared(&s.cut)?];
                all.extend(s.walls.iter().cloned());
                Some(((all, Vec::new()), s))
            })
            .collect()
    }

    /// Whether every leaning cut of a finished plan is right, if it was made to have such cuts.
    pub(super) fn slopes_hold(&self, block: &Block) -> bool {
        !self.skews
            || !has_open_arc(&block.edges)
                && !has_open_arc(&block.cut_edges)
                && self.squared_take_nothing(block)
                && self.skews_are_clear(block, &block.skews)
    }

    /// Whether every skew cut of a finished plan is right and clear of what it leaves.
    pub(super) fn skews_are_clear(&self, block: &Block, made: &[Skew]) -> bool {
        let step = (self.size * 1e-4).clamp(2e-3, 0.05);
        made.iter().all(|s| {
            let mut rest = block.clone();
            rest.skews.retain(|o| o.cut != s.cut);
            if let Some(p) = squared(&s.cut) {
                rest.cuts.retain(|c| !c.same(&p));
            }
            self.clear_of(&rest, s, &|_| false) && self.slope_is_right(block, s, step, &|_| false)
        })
    }

    /// Adds the skew cuts to a plan that has everything else, each in the first way that is
    /// right and clear of all that it leaves.
    pub(super) fn with_skews(
        &self,
        block: &mut Block,
        main: Axis,
        ways: Vec<Vec<Skew>>,
    ) -> Result<(), String> {
        let step = (self.size * 1e-4).clamp(2e-3, 0.05);
        // A slope's tip may be all that says how far the stock goes. Flush with that there would
        // be a film left on it, or a flat at its end.
        let levels: Vec<f64> = (0..self.solid.part.faces.len())
            .filter_map(|f| match self.solid.stance(f, main) {
                Stance::Cap { height, .. } => Some(height),
                _ => None,
            })
            .collect();
        let tips: Vec<(f64, f64)> = (0..self.solid.part.faces.len())
            .filter(|f| matches!(self.solid.part.faces[*f].surface, Surface::Plane { .. }))
            .filter(|f| runs(self.solid, *f, main).is_some())
            .map(|f| self.solid.span(f, main))
            .collect();
        let ends: Vec<[f64; 2]> = block.solids.iter().map(|s| [s.lo, s.hi]).collect();
        let mut taller = Vec::new();
        for (i, s) in block.solids.iter().enumerate() {
            let free = |v: f64, side: usize| {
                let mut others = ends.iter().enumerate().filter(|(j, _)| *j != i);
                let tip = |t: &(f64, f64)| ([t.0, t.1][side] - v).abs() < JOIN;
                tips.iter().any(tip)
                    && !levels.iter().any(|h| (h - v).abs() < JOIN)
                    && !others.any(|(_, e)| (e[1 - side] - v).abs() < JOIN)
            };
            if s.axis != main || !s.adds {
                continue;
            }
            if free(s.lo, 0) {
                taller.push((0, s.lo, tidy(((s.lo - 0.5 * CLEAR) * 10.).ceil() / 10.)));
            }
            if free(s.hi, 1) {
                taller.push((1, s.hi, tidy(((s.hi + 0.5 * CLEAR) * 10.).floor() / 10.)));
            }
        }
        // All that ends there goes with it, so that a pocket which is open there stays open.
        let along = |s: &&mut Prism| s.axis == main;
        for s in block.solids.iter_mut().chain(&mut block.cuts).filter(along) {
            for (side, was, now) in &taller {
                let end = if *side == 0 { &mut s.lo } else { &mut s.hi };
                if (*end - was).abs() < JOIN {
                    *end = *now;
                }
            }
        }
        let mut left = ways.len();
        for (i, some) in ways.iter().enumerate() {
            left -= 1;
            // What the slopes still to come may take off isn't this one's fault, but what the
            // original has there is.
            let later: Vec<&Skew> = ways[i + 1..].iter().flatten().collect();
            let skip = |p: V3| {
                left > 0 && later.iter().any(|s| s.cut.holds(p)) && self.at(p) != Some(true)
            };
            let fits = |s: &&Skew| {
                self.clear_of(block, s, &skip)
                    && self.backed(s, step)
                    && self.slope_is_right(&with(block, s, Reach::Own), s, step, &skip)
            };
            let way = some.iter().find(fits);
            let way = way.ok_or("a slope can't be cut clear of what stands beside it")?;
            *block = with(block, way, Reach::Own);
        }
        Ok(())
    }

    /// Whether a plan is like the original all over the surface of one of its cuts.
    fn slope_is_right(
        &self,
        block: &Block,
        s: &Skew,
        step: f64,
        skip: &dyn Fn(V3) -> bool,
    ) -> bool {
        s.points(step).into_iter().all(|p| {
            let wrong = self.at(p).is_some_and(|i| block.holds(p) == Some(!i))
                && !skip(p)
                && !self.by_a_hair(block, p);
            !wrong
        })
    }

    /// Whether each side and end of a cut, other than the faces that it leaves, could as well
    /// be somewhat further in or out. One that couldn't is flush with something, or ends just
    /// short of it, and rounding would then decide whether a film is left.
    fn clear_of(&self, block: &Block, s: &Skew, skip: &dyn Fn(V3) -> bool) -> bool {
        if !self.takes_only_walls(s) {
            return false;
        }
        let (none, all) = (with(block, s, Reach::None), with(block, s, Reach::All));
        let same = |p: V3| none.holds(p) == all.holds(p) || skip(p);
        let cut = &s.cut;
        let deep = cut.thickness;
        let sides_clear = s.free.iter().all(|free| {
            let q = &free.side;
            let offs = [0.45, -0.45, 0.1, -0.1].map(|v| v * free.by);
            let (from, to) = free.share;
            let whole = to - from == 1.;
            let offs = if whole { &offs[..] } else { &offs[2..3] };
            let n = (dist(q.start, q.end).ceil() as u32).clamp(4, 24);
            (0..=n).all(|k| {
                let m = q.at(from + (to - from) * f64::from(k) / f64::from(n));
                // The cut is on the left of its outline.
                let out = front(q, m);
                offs.iter().all(|by| {
                    let m = [m[0] - out[0] * by, m[1] - out[1] * by];
                    (0..=48).all(|j| same(cut.place(m, deep * f64::from(j) / 48.)))
                })
            })
        });
        let Some(by) = s.wide.filter(|_| sides_clear) else {
            return sides_clear;
        };
        let (lo, hi) = cut.outline.bounds();
        let grid = (0..32 * 32).map(|k| {
            let share = |i: u32| (f64::from(i) + 0.5) / 32.;
            [
                lo[0] + (hi[0] - lo[0]) * share(k % 32),
                lo[1] + (hi[1] - lo[1]) * share(k / 32),
            ]
        });
        let grid: Vec<P2> = grid.filter(|q| cut.outline.contains(*q)).collect();
        // Whatever stands near an end is likely to have an edge there.
        let edges = &self.solid.part.edges;
        let rims: Vec<(P2, f64)> = edges
            .iter()
            .flat_map(|e| e.samples.iter().chain([&e.start, &e.end]))
            .map(|p| (cut.flat(*p), dot(sub(*p, cut.origin), cut.out)))
            .collect();
        [0., deep].into_iter().all(|end| {
            let near = rims.iter().filter(|(_, t)| (t - end).abs() < 2. * by);
            let beside = near.flat_map(|(q, _)| {
                [[1., 0.], [-1., 0.], [0., 1.], [0., -1.]]
                    .map(|d| [q[0] + 0.2 * by * d[0], q[1] + 0.2 * by * d[1]])
            });
            let beside = beside.filter(|q| cut.outline.contains(*q));
            grid.iter().copied().chain(beside).all(|q| {
                [0.45, -0.45, 0.1, -0.1]
                    .iter()
                    .all(|v| same(cut.place(q, end + v * by)))
            })
        })
    }

    /// Whether the leaning cuts of a plan that run along an axis take nothing that they shouldn't
    /// either. A cut with a face on each of its sides is a pocket, but any other side was only
    /// drawn to go on past the slope. What puts a wall back comes after its cut.
    fn squared_take_nothing(&self, block: &Block) -> bool {
        let all: Vec<&Prism> = block.solids.iter().chain(&block.cuts).collect();
        all.iter().enumerate().all(|(i, c)| {
            let leans =
                |p: &Piece| p.bow.is_none() && (0..2).all(|k| (p.end[k] - p.start[k]).abs() > JOIN);
            let free = |p: &Piece| {
                let mut faces = self.solid.part.faces.iter();
                !faces.any(|f| is_on(&f.surface, c.axis, p))
            };
            let pieces = &c.outline.pieces;
            if c.adds || !pieces.iter().any(leans) || !pieces.iter().any(free) {
                return true;
            }
            let walls = all[i + 1..].iter();
            let walls = walls.filter(|w| w.adds && w.outline.pieces.len() == 4);
            c.voids.is_empty()
                && self.takes_only_walls(&Skew {
                    cut: slanted(c),
                    free: Vec::new(),
                    wide: None,
                    walls: walls.map(|w| (*w).clone()).collect(),
                })
        })
    }

    /// Whether a cut can't take anything from the part but what is put back. Where two of its
    /// walls meet, each side of there is looked at with the one wall that it has.
    pub(super) fn takes_only_walls(&self, s: &Skew) -> bool {
        let ends = |w: &Prism| {
            let inside = w.outline.pieces[0];
            [inside.start, inside.end].map(|p| lift(w.axis, p, 0.))
        };
        let mut stops = vec![0., s.cut.thickness];
        for (i, a) in s.walls.iter().enumerate() {
            for b in &s.walls[i + 1..] {
                let shared = ends(a).into_iter().filter(|p| {
                    let near = |q: &V3| norm(sub(*p, *q)) < JOIN;
                    ends(b).iter().any(near)
                });
                stops.extend(shared.map(|p| dot(sub(p, s.cut.origin), s.cut.out)));
            }
        }
        stops.retain(|t| (0. ..=s.cut.thickness).contains(t));
        stops.sort_by(f64::total_cmp);
        stops.dedup();
        stops.windows(2).all(|w| {
            let cut = Slant {
                origin: along(s.cut.origin, s.cut.out, w[0]),
                thickness: w[1] - w[0],
                ..s.cut.clone()
            };
            let with = |w: &Prism| self.puts_back(&cut, w) && self.takes_nothing(&cut, Some(w));
            s.walls.iter().any(with) || self.takes_nothing(&cut, None)
        })
    }

    /// Whether a cut can't take anything from the part, by the exact extents of its faces. Holds
    /// for a cut without hollows, which is convex.
    ///
    /// A face is out of the cut if it's wholly beside it. It's also out if none of its edges
    /// goes in, and it ends before the cut does along the straight lines that it's made of.
    ///
    /// The other faces may only go round convex bodies that have one point in common, which is
    /// in the cut and outside the part. If anything of the part were in the cut, a straight line
    /// from there to that point would have to leave the part through one of those faces, and so
    /// leave its body, which it could then never come back to.
    ///
    /// What the cut takes from behind a wall is put back, so with a wall this is only about what is
    /// in front of it. That is convex too, if the wall is flat or hollow.
    fn takes_nothing(&self, cut: &Slant, wall: Option<&Prism>) -> bool {
        const SLACK: f64 = 1e-6;
        let pieces = &cut.outline.pieces;
        // How far a free-form face goes is only known from places on it.
        let known = |s: &Surface| {
            matches!(
                s,
                Surface::Plane { .. }
                    | Surface::Cylinder { .. }
                    | Surface::Cone { .. }
                    | Surface::Sphere { .. }
                    | Surface::Torus { .. }
            )
        };
        let mut faces = self.solid.part.faces.iter();
        if !convex(&cut.outline) || !faces.all(|f| known(&f.surface)) {
            return false;
        }
        let y = cross(cut.out, cut.x);
        let from = dot(cut.origin, cut.out);
        // How far the cut goes in a direction.
        let reach = |d: V3| {
            let flat = [dot(d, cut.x), dot(d, y)];
            let start = dot(cut.origin, d);
            let along = [0., cut.thickness * dot(cut.out, d)];
            let outline = pieces.iter().map(|p| span_of(p, flat).1);
            let most = outline.fold(f64::NEG_INFINITY, f64::max);
            start + most + along[0].max(along[1])
        };
        let mut ways = vec![cut.out];
        for p in pieces.iter().filter(|p| p.bow.is_none()) {
            let n = front(p, p.start);
            ways.push(add(scale(cut.x, n[0]), scale(y, n[1])));
        }
        let part = &self.solid.part;
        let beside = |f: usize| {
            let own = match &part.faces[f].surface {
                Surface::Plane { frame } => Some(frame.z),
                _ => None,
            };
            ways.iter().copied().chain(own).any(|d| {
                let (lo, hi) = part.extent_along(&[f], d);
                hi < SLACK - reach(scale(d, -1.)) || lo > reach(d) - SLACK
            })
        };
        // A face on a round side of the cut ends where that does.
        let on_round = |f: usize| {
            let Surface::Cylinder { frame, radius } = &part.faces[f].surface else {
                return false;
            };
            norm(cross(frame.z, cut.out)) < 1e-9
                && pieces.iter().any(|p| {
                    let (Some(b), Some(r)) = (p.bow, p.radius()) else {
                        return false;
                    };
                    // Up to half a turn, only the arc itself is beyond its chord.
                    let n = front(&Piece::line(p.start, p.end), p.start);
                    let chord = add(scale(cut.x, n[0]), scale(y, n[1]));
                    let level = dot(cut.place(p.start, 0.), chord);
                    dist(cut.flat(frame.origin), b.centre) < SLACK
                        && (radius - r).abs() < SLACK
                        && p.sweep() < 3.1
                        && part.extent_along(&[f], chord).0 > level - SLACK
                })
        };
        let wall = wall.map(|w| (w.axis, w.outline.pieces[0]));
        let on_wall =
            |f: usize| wall.is_some_and(|(axis, p)| is_on(&part.faces[f].surface, axis, &p));
        let mut out: Vec<bool> = (0..part.faces.len())
            .map(|f| beside(f) || on_round(f) || on_wall(f))
            .collect();
        // The sides of the cut that are ahead in a direction, and how far out each is.
        let ends_first = |f: usize, d: V3| {
            wall.is_none_or(|(axis, _)| norm(cross(direction(axis), d)) < 1e-9)
                && pieces.iter().all(|p| {
                    let faces_on = |n: P2| dot(add(scale(cut.x, n[0]), scale(y, n[1])), d) > 1e-9;
                    let ends = [p.start, p.end].map(|q| front(p, q));
                    if p.bow.is_some() {
                        // A round side is only ahead of nothing if neither of its ends is.
                        return p.sweep() < 3.1 && !ends.into_iter().any(faces_on);
                    }
                    let n = add(scale(cut.x, ends[0][0]), scale(y, ends[0][1]));
                    !faces_on(ends[0])
                        || part.extent_along(&[f], n).1 < dot(cut.place(p.start, 0.), n) - SLACK
                })
                && [1., -1.].into_iter().all(|s| {
                    let n = scale(cut.out, s);
                    dot(n, d) < 1e-9 || part.extent_along(&[f], n).1 < reach(n) - SLACK
                })
        };
        // An edge may touch a round side at one of its ends, and then only the tangent there is
        // between the two.
        let edge_beside = |e: usize| {
            let edge = &part.edges[e];
            let (start, end, closed) = (edge.start, edge.end, edge.is_closed());
            let span = edge_interval(&edge.curve, start, end, edge.same_sense, closed);
            let round = pieces.iter().filter(|p| p.bow.is_some());
            let tangents = round.flat_map(|p| {
                [start, end].map(|q| {
                    let n = front(p, cut.flat(q));
                    add(scale(cut.x, n[0]), scale(y, n[1]))
                })
            });
            ways.iter().copied().chain(tangents).any(|d| {
                let most = extremes_along(&edge.curve, span, &[d]);
                let most = most.iter().chain([&start, &end]).map(|p| dot(*p, d));
                most.fold(f64::INFINITY, f64::min) > reach(d) - SLACK
            })
        };
        let edges = part.edge_faces();
        loop {
            let ruled = (0..part.faces.len()).find(|f| {
                let lines: Vec<V3> = match &part.faces[*f].surface {
                    _ if out[*f] => return false,
                    Surface::Cylinder { frame, .. } => vec![frame.z],
                    Surface::Plane { frame } => ways
                        .iter()
                        .filter_map(|w| unit(cross(*w, frame.z)))
                        .collect(),
                    _ => return false,
                };
                let mut rim = part.faces[*f].loops.iter().flat_map(|l| &l.edges);
                rim.all(|(e, _)| edges[*e].iter().any(|g| out[*g]) || edge_beside(*e))
                    && lines
                        .iter()
                        .any(|d| ends_first(*f, *d) || ends_first(*f, scale(*d, -1.)))
            });
            let Some(f) = ruled else {
                break;
            };
            out[f] = true;
        }
        let left: Vec<usize> = (0..part.faces.len()).filter(|f| !out[*f]).collect();
        // Whether a point is well inside the convex body that a face goes round.
        let within = |f: usize, p: V3| {
            let Some((at, out)) = self.solid.outward(f) else {
                return false;
            };
            match &part.faces[f].surface {
                Surface::Plane { frame } => {
                    let out = scale(frame.z, dot(frame.z, out).signum());
                    dot(sub(p, frame.origin), out) < -SLACK
                }
                Surface::Cylinder { frame, radius } => {
                    let from_axis = |p: V3| {
                        let d = sub(p, frame.origin);
                        sub(d, scale(frame.z, dot(d, frame.z)))
                    };
                    dot(from_axis(at), out) > 0. && norm(from_axis(p)) < radius - SLACK
                }
                Surface::Sphere { frame, radius } => {
                    let d = sub(p, frame.origin);
                    dot(sub(at, frame.origin), out) > 0. && norm(d) < radius - SLACK
                }
                _ => false,
            }
        };
        let (lo, hi) = cut.outline.bounds();
        let share = |k: usize, n: usize| (k as f64 + 0.5) / n as f64;
        (0..16 * 16 * 7).any(|k| {
            let q = [
                lo[0] + (hi[0] - lo[0]) * share(k % 16, 16),
                lo[1] + (hi[1] - lo[1]) * share(k / 16 % 16, 16),
            ];
            let p = cut.place(q, cut.thickness * share(k / 256, 7));
            debug_assert!(dot(p, cut.out) > from);
            cut.outline.contains(q)
                && wall.is_none_or(|(axis, w)| behind(&w, flatten(axis, p)) < -SLACK)
                && left.iter().all(|f| within(*f, p))
                && self.at(p) == Some(false)
        })
    }

    /// Whether all that a cut takes from behind a wall is in the piece that is put back, and all
    /// of that piece is in the part. By the corners of the cut, which has flat sides only, and by
    /// the edges of the part's faces.
    fn puts_back(&self, cut: &Slant, wall: &Prism) -> bool {
        const SLACK: f64 = 1e-6;
        let [inside, side, outside, other] = wall.outline.pieces[..] else {
            return false;
        };
        let round = inside.bow.is_some();
        if cut.outline.pieces.iter().any(|p| p.bow.is_some())
            || inside.bow.is_some_and(|b| b.ccw)
            || outside.bow.is_some() != round
            || inside.sweep().abs() > 3.1
        {
            return false;
        }
        let flat = |p: V3| flatten(wall.axis, p);
        let deep = |p: V3| behind(&inside, flat(p));
        // The ends of the cut's edges.
        let near = cut.outline.pieces.iter().map(|p| cut.place(p.start, 0.));
        let near: Vec<V3> = near.collect();
        let far: Vec<V3> = near
            .iter()
            .map(|p| along(*p, cut.out, cut.thickness))
            .collect();
        let n = near.len();
        let edges = (0..n).flat_map(|i| {
            let j = (i + 1) % n;
            [(near[i], near[j]), (far[i], far[j]), (near[i], far[i])]
        });
        let edges: Vec<(V3, V3)> = edges.collect();
        // How far behind the wall the cut goes where something is above 0. Both are at their most
        // at a corner of what is left there.
        let deepest = |beyond: &dyn Fn(V3) -> f64| {
            let mut most = f64::NEG_INFINITY;
            if near.iter().chain(&far).all(|p| beyond(*p) < SLACK) {
                return most;
            }
            for (a, b) in &edges {
                let (s, t) = (beyond(*a), beyond(*b));
                for (p, s) in [(*a, s), (*b, t)] {
                    if s >= 0. {
                        most = most.max(deep(p));
                    }
                }
                if s * t < 0. {
                    most = most.max(deep(along(*a, sub(*b, *a), s / (s - t))));
                }
            }
            most
        };
        let k = wall.axis.index();
        let past = |l: Piece| {
            let n = front(&l, l.start);
            move |p: P2| (p[0] - l.start[0]) * n[0] + (p[1] - l.start[1]) * n[1]
        };
        let (side, other) = (past(side), past(other));
        let thick = behind(&outside, inside.start);
        let whole = deepest(&|p| wall.lo - p[k]) < SLACK
            && deepest(&|p| p[k] - wall.hi) < SLACK
            && deepest(&|p| side(flat(p))) < SLACK
            && deepest(&|p| other(flat(p))) < SLACK
            && deepest(&|_| 1.) < thick;
        if !whole {
            return false;
        }
        // The piece lies between the wall and a flat across its ends and its back.
        let part = &self.solid.part;
        let axis = direction(wall.axis);
        let up = |d: P2| lift(wall.axis, d, 0.);
        let mut ways = vec![(axis, wall.lo, wall.hi)];
        let mut flats = vec![front(&wall.outline.pieces[1], [0.; 2])];
        flats.push(front(&wall.outline.pieces[3], [0.; 2]));
        flats.push(front(&inside, inside.at(0.5)));
        for n in flats {
            let spans = wall.outline.pieces.iter().map(|p| span_of(p, n));
            let span = spans.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), (c, d)| {
                (a.min(c), b.max(d))
            });
            ways.push((up(n), span.0, span.1));
        }
        // On the wall, or a post in front of it.
        let in_front = |f: usize| {
            let post = match (&part.faces[f].surface, inside.bow, inside.radius()) {
                (Surface::Cylinder { frame, radius }, Some(b), Some(r)) => {
                    norm(cross(frame.z, axis)) < 1e-9
                        && dist(flat(frame.origin), b.centre) + radius < r + SLACK
                }
                _ => false,
            };
            post || is_on(&part.faces[f].surface, wall.axis, &inside)
        };
        let clear = |f: usize| {
            let surface = &part.faces[f].surface;
            let beside = ways.iter().any(|(d, lo, hi)| {
                let (a, b) = part.extent_along(&[f], *d);
                b < lo + SLACK || a > hi - SLACK
            });
            // Along straight lines, the farthest from an axis is at one of the ends.
            let ruled = matches!(
                surface,
                Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. }
            );
            let mut rim = part.faces[f].loops.iter().flat_map(|l| &l.edges);
            // The piece may be all inside a round face, such as the outside of the same bend.
            let round = match surface {
                Surface::Cylinder { frame, radius } if norm(cross(frame.z, axis)) < 1e-9 => {
                    let centre = flat(frame.origin);
                    let far = wall.outline.pieces.iter().map(|p| {
                        let arc = p.bow.zip(p.radius());
                        let arc = arc.map_or(0., |(b, r)| dist(b.centre, centre) + r);
                        arc.max(dist(p.start, centre))
                    });
                    far.fold(0., f64::max) < radius + SLACK
                }
                _ => false,
            };
            beside
                || round
                || in_front(f)
                || ruled
                    && rim.all(|(e, _)| {
                        if part.edge_faces()[*e].iter().any(|g| in_front(*g)) {
                            return true;
                        }
                        let e = &part.edges[*e];
                        match &e.curve {
                            Curve::Line { .. } => deep(e.start).max(deep(e.end)) < SLACK,
                            Curve::Circle { frame, radius } => deep(frame.origin) + radius < SLACK,
                            _ => false,
                        }
                    })
        };
        let middle = inside.at(0.5);
        let n = front(&inside, middle);
        let middle = [middle[0] - n[0] * thick / 2., middle[1] - n[1] * thick / 2.];
        (0..part.faces.len()).all(clear)
            && self.at(lift(wall.axis, middle, (wall.lo + wall.hi) / 2.)) == Some(true)
    }

    /// Whether what is put back of each wall has more of the wall behind it, so that it
    /// can't stand out on the other side by less than a check would see.
    fn backed(&self, s: &Skew, step: f64) -> bool {
        s.walls.iter().all(|w| {
            let back = &w.outline.pieces[2];
            (0..=20).all(|k| {
                let p = back.at(f64::from(k) / 20.);
                let n = front(back, p);
                let p = [p[0] + 2. * step * n[0], p[1] + 2. * step * n[1]];
                (0..=8).all(|j| {
                    let t = w.lo + (w.hi - w.lo) * f64::from(j) / 8.;
                    self.at(lift(w.axis, p, t)) == Some(true)
                })
            })
        })
    }

    /// Whether a planar-sided convex loft cut and its clearance probe take nothing from the part,
    /// and the finished block agrees with the solid over the cut's surface.
    pub(super) fn loft_is_clear(&self, block: &Block, cut: &Loft, probe: &Loft) -> bool {
        let step = (self.size * 1e-4).clamp(2e-3, 0.05);
        self.loft_takes_nothing(cut)
            && self.loft_takes_nothing(probe)
            && cut.points(step).into_iter().all(|p| {
                !(self.at(p).is_some_and(|i| block.holds(p) == Some(!i))
                    && !self.by_a_hair(block, p))
            })
    }

    /// Whether a planar-sided convex loft cut cannot take anything from the part, by the exact
    /// extents of its faces (same separating-plane, ruled-face, and convex-witness proof as
    /// `takes_nothing`).
    pub(super) fn loft_takes_nothing(&self, loft: &Loft) -> bool {
        const SLACK: f64 = 1e-6;
        let known = |s: &Surface| {
            matches!(
                s,
                Surface::Plane { .. }
                    | Surface::Cylinder { .. }
                    | Surface::Cone { .. }
                    | Surface::Sphere { .. }
                    | Surface::Torus { .. }
            )
        };
        let part = &self.solid.part;
        let n = loft.bottom.len();
        let ccw = |poly: &[P2]| {
            let area2: f64 = (0..poly.len())
                .map(|i| {
                    let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
                    a[0] * b[1] - a[1] * b[0]
                })
                .sum();
            area2 > 1e-12
        };
        if n < 3
            || loft.top.len() != n
            || !(loft.hi - loft.lo).is_finite()
            || loft.hi - loft.lo <= JOIN
            || !ccw(&loft.bottom)
            || !ccw(&loft.top)
            || !part.faces.iter().all(|f| known(&f.surface))
        {
            return false;
        }
        let bot: Vec<V3> = loft
            .bottom
            .iter()
            .map(|&q| lift(loft.axis, q, loft.lo))
            .collect();
        let top: Vec<V3> = loft
            .top
            .iter()
            .map(|&q| lift(loft.axis, q, loft.hi))
            .collect();
        let verts: Vec<V3> = bot.iter().chain(&top).copied().collect();
        let centre = scale(
            verts.iter().fold([0.; 3], |a, p| add(a, *p)),
            1. / verts.len() as f64,
        );
        let ax = direction(loft.axis);
        let mut planes: Vec<(V3, f64)> = vec![(ax, loft.hi), (scale(ax, -1.), -loft.lo)];
        for k in 0..n {
            let k1 = (k + 1) % n;
            let (a0, b0, a1, b1) = (bot[k], bot[k1], top[k], top[k1]);
            let e0 = sub(b0, a0);
            let e1 = sub(b1, a1);
            let (l0, l1) = (norm(e0), norm(e1));
            if l0 < 1e-9 || l1 < 1e-9 || dot(e0, e1) <= 0. || norm(cross(e0, e1)) > 1e-7 * l0 * l1 {
                return false;
            }
            let Some(mut normal) = unit(cross(e0, sub(a1, a0))) else {
                return false;
            };
            if dot(normal, sub(centre, a0)) > 0. {
                normal = scale(normal, -1.);
            }
            let r = dot(a0, normal);
            if [a0, b0, a1, b1]
                .iter()
                .any(|p| (dot(*p, normal) - r).abs() > 1e-7)
                || verts.iter().any(|v| dot(*v, normal) > r + 1e-7)
            {
                return false;
            }
            planes.push((normal, r));
        }
        let reach = |d: V3| {
            verts
                .iter()
                .map(|v| dot(*v, d))
                .fold(f64::NEG_INFINITY, f64::max)
        };
        let ways: Vec<V3> = planes.iter().map(|(d, _)| *d).collect();
        let beside = |f: usize| {
            let own = match &part.faces[f].surface {
                Surface::Plane { frame } => Some(frame.z),
                _ => None,
            };
            ways.iter().copied().chain(own).any(|d| {
                let (lo, hi) = part.extent_along(&[f], d);
                hi < SLACK - reach(scale(d, -1.)) || lo > reach(d) - SLACK
            })
        };
        let mut out: Vec<bool> = (0..part.faces.len()).map(beside).collect();
        let ends_first = |f: usize, d: V3| {
            planes.iter().all(|&(normal, r)| {
                dot(normal, d) < 1e-9 || part.extent_along(&[f], normal).1 < r - SLACK
            })
        };
        let edge_beside = |e: usize| {
            let edge = &part.edges[e];
            let (start, end, closed) = (edge.start, edge.end, edge.is_closed());
            let span = edge_interval(&edge.curve, start, end, edge.same_sense, closed);
            ways.iter().copied().any(|d| {
                let most = extremes_along(&edge.curve, span, &[d]);
                let most = most.iter().chain([&start, &end]).map(|p| dot(*p, d));
                most.fold(f64::INFINITY, f64::min) > reach(d) - SLACK
            })
        };
        let edges = part.edge_faces();
        loop {
            let ruled = (0..part.faces.len()).find(|f| {
                let lines: Vec<V3> = match &part.faces[*f].surface {
                    _ if out[*f] => return false,
                    Surface::Cylinder { frame, .. } => vec![frame.z],
                    Surface::Plane { frame } => ways
                        .iter()
                        .filter_map(|w| unit(cross(*w, frame.z)))
                        .collect(),
                    _ => return false,
                };
                let mut rim = part.faces[*f].loops.iter().flat_map(|l| &l.edges);
                rim.all(|(e, _)| edges[*e].iter().any(|g| out[*g]) || edge_beside(*e))
                    && lines
                        .iter()
                        .any(|d| ends_first(*f, *d) || ends_first(*f, scale(*d, -1.)))
            });
            let Some(f) = ruled else {
                break;
            };
            out[f] = true;
        }
        let left: Vec<usize> = (0..part.faces.len()).filter(|f| !out[*f]).collect();
        let within = |f: usize, p: V3| {
            let Some((at, out)) = self.solid.outward(f) else {
                return false;
            };
            match &part.faces[f].surface {
                Surface::Plane { frame } => {
                    let out = scale(frame.z, dot(frame.z, out).signum());
                    dot(sub(p, frame.origin), out) < -SLACK
                }
                Surface::Cylinder { frame, radius } => {
                    let from_axis = |p: V3| {
                        let d = sub(p, frame.origin);
                        sub(d, scale(frame.z, dot(d, frame.z)))
                    };
                    dot(from_axis(at), out) > 0. && norm(from_axis(p)) < radius - SLACK
                }
                Surface::Sphere { frame, radius } => {
                    let d = sub(p, frame.origin);
                    dot(sub(at, frame.origin), out) > 0. && norm(d) < radius - SLACK
                }
                _ => false,
            }
        };
        let (mut lo2, mut hi2) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for q in loft.bottom.iter().chain(&loft.top) {
            for i in 0..2 {
                lo2[i] = lo2[i].min(q[i]);
                hi2[i] = hi2[i].max(q[i]);
            }
        }
        let share = |k: usize, m: usize| (k as f64 + 0.5) / m as f64;
        (0..16 * 16 * 7).any(|k| {
            let q = [
                lo2[0] + (hi2[0] - lo2[0]) * share(k % 16, 16),
                lo2[1] + (hi2[1] - lo2[1]) * share(k / 16 % 16, 16),
            ];
            let t = loft.lo + (loft.hi - loft.lo) * share(k / 256, 7);
            let p = lift(loft.axis, q, t);
            planes.iter().all(|&(normal, r)| dot(p, normal) < r - SLACK)
                && left.iter().all(|f| within(*f, p))
                && self.at(p) == Some(false)
        })
    }
}
