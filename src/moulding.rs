//! Plans a part built on a moulding: one section carried along straight runs that meet in mitred
//! corners, as a picture frame's does, or a housing's walls where their rounds and slopes meet at
//! sharp corners. Partdown writes it as `sweep(SKETCH, along: [...])`.

use crate::block::{Block, Checker, Holes, claim_steps, drilled, side_openings_with_lone};
use crate::flat::{Bow, Loop, Piece, dist};
use crate::plan::{Axis, tidy};
use crate::profile::{JOIN, P2};
use crate::recognised::{Recognised, V3};
use crate::solid::{Solid, Stance, Stock, across, flatten, lift};
use crate::turned::{Turned, tapers, turned};
use quiddity::kernel::geom::{Surface, cross, norm, scale, sub};
use serde::Serialize;
use std::collections::BTreeSet;

/// A section carried along a path of straight runs that turn square corners.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Moulding {
    /// The axis that the path's plane is square to.
    pub axis: Axis,
    /// The path's corners, in that plane. A closed path's last one joins its first.
    pub along: Vec<P2>,
    pub closed: bool,
    /// The section: how far to the left of the path, and how far along the axis.
    pub section: Loop,
    #[serde(skip)]
    legs: Vec<Leg>,
}

/// One straight run: where it starts, the way it goes, its length, and which way it turns at its
/// start and end: 1 to the left, -1 to the right, or 0 where it ends square.
#[derive(Clone, Debug, PartialEq)]
struct Leg {
    from: P2,
    way: P2,
    long: f64,
    turns: [f64; 2],
}

/// A straight run in space: the way that it goes, the section's own two directions, and its ends,
/// which move by `turns` for every step to the left.
#[derive(Clone, Copy, Debug)]
pub struct Stretch {
    pub from: V3,
    pub way: V3,
    pub left: V3,
    pub up: V3,
    pub long: f64,
    pub turns: [f64; 2],
}

impl Leg {
    /// How far along and to the left of it a point is.
    fn place(&self, q: P2) -> P2 {
        let d = [q[0] - self.from[0], q[1] - self.from[1]];
        [
            d[0] * self.way[0] + d[1] * self.way[1],
            d[1] * self.way[0] - d[0] * self.way[1],
        ]
    }

    /// Where it starts and ends, so far to the left. Square corners have mitres at 45 degrees.
    fn ends(&self, left: f64) -> (f64, f64) {
        (left * self.turns[0], self.long - left * self.turns[1])
    }
}

impl Moulding {
    pub fn new(axis: Axis, along: Vec<P2>, closed: bool, section: Loop) -> Self {
        let n = along.len();
        let count = if closed { n } else { n - 1 };
        let ways: Vec<(P2, f64)> = (0..count)
            .map(|i| {
                let (a, b) = (along[i], along[(i + 1) % n]);
                let l = dist(a, b);
                ([(b[0] - a[0]) / l, (b[1] - a[1]) / l], l)
            })
            .collect();
        // How it turns from one run into the next.
        let turn = |i: usize| {
            let (a, b) = (ways[i % count].0, ways[(i + 1) % count].0);
            (a[0] * b[1] - a[1] * b[0]).round()
        };
        let legs = (0..count)
            .map(|i| Leg {
                from: along[i],
                way: ways[i].0,
                long: ways[i].1,
                turns: [
                    if i > 0 || closed {
                        turn(i + count - 1)
                    } else {
                        0.
                    },
                    if i + 1 < count || closed { turn(i) } else { 0. },
                ],
            })
            .collect();
        Moulding {
            axis,
            along,
            closed,
            section,
            legs,
        }
    }

    pub fn holds(&self, p: V3) -> bool {
        let (q, h) = (flatten(self.axis, p), p[self.axis.index()]);
        self.legs.iter().any(|l| {
            let [t, left] = l.place(q);
            let (a, b) = l.ends(left);
            a <= t && t <= b && self.section.contains([left, h])
        })
    }

    /// Its straight runs in space, for the check along lines.
    pub fn runs(&self) -> Vec<Stretch> {
        let flat = |q: P2| lift(self.axis, q, 0.);
        let run = |l: &Leg| Stretch {
            from: flat(l.from),
            way: flat(l.way),
            left: flat([-l.way[1], l.way[0]]),
            up: lift(self.axis, [0., 0.], 1.),
            long: l.long,
            turns: l.turns,
        };
        self.legs.iter().map(run).collect()
    }

    pub fn parts(&self) -> usize {
        self.along.len() + self.section.parts()
    }

    /// Whether every run is longer than its mitres take off it, all across the section.
    fn sound(&self) -> bool {
        let (lo, hi) = self.section.bounds();
        self.legs.iter().all(|l| {
            [lo[0], hi[0]].iter().all(|left| {
                let (a, b) = l.ends(*left);
                b - a > JOIN
            })
        })
    }

    /// Points on both sides of its faces, for the check.
    pub fn points(&self, step: f64) -> Vec<V3> {
        let mut out = Vec::new();
        for l in &self.legs {
            let mut put = |t: f64, s: P2| {
                let q = [
                    l.from[0] + t * l.way[0] - s[0] * l.way[1],
                    l.from[1] + t * l.way[1] + s[0] * l.way[0],
                ];
                out.push(lift(self.axis, q, s[1]));
            };
            for piece in &self.section.pieces {
                for share in [0.1, 0.35, 0.5, 0.65, 0.9] {
                    let (a, b) = (piece.at(share - 0.01), piece.at(share + 0.01));
                    let m = piece.at(share);
                    let long = dist(a, b).max(1e-12);
                    let n = [-(b[1] - a[1]) / long, (b[0] - a[0]) / long];
                    for side in [step, -step] {
                        let s = [m[0] + n[0] * side, m[1] + n[1] * side];
                        let (from, to) = l.ends(s[0]);
                        for t in [
                            from - step,
                            from + step,
                            from + 0.3 * (to - from),
                            (from + to) / 2.,
                            from + 0.8 * (to - from),
                            to - step,
                            to + step,
                        ] {
                            put(t, s);
                        }
                    }
                }
            }
        }
        out
    }

    /// Whether some of a face lies on this one's own faces and looks the same way.
    fn has_face(&self, solid: &Solid, face: usize) -> bool {
        let Some(mesh) = &solid.meshes[face] else {
            return false;
        };
        mesh.triangles.iter().any(|t| {
            let [a, b, c] = t.map(|i| mesh.points[i]);
            let n = cross(sub(b, a), sub(c, a));
            let l = norm(n);
            if l < 1e-12 {
                return false;
            }
            let n = scale(n, 1. / l);
            let mut p: V3 = std::array::from_fn(|i| (a[i] + b[i] + c[i]) / 3.);
            // A flat triangle sags off a round face, so put its middle back.
            if let Surface::Cylinder { frame, radius } = &solid.part.faces[face].surface {
                let d = sub(p, frame.origin);
                let t = quiddity::kernel::geom::dot(d, frame.z);
                let out = sub(d, scale(frame.z, t));
                let r = norm(out);
                if r > 1e-9 {
                    p = std::array::from_fn(|i| p[i] + out[i] * (radius / r - 1.));
                }
            }
            let (q, h) = (flatten(self.axis, p), p[self.axis.index()]);
            let m = flatten(self.axis, n);
            let rise = n[self.axis.index()];
            self.legs.iter().any(|l| {
                let [t, left] = l.place(q);
                let (from, to) = l.ends(left);
                let along = m[0] * l.way[0] + m[1] * l.way[1];
                let aside = m[1] * l.way[0] - m[0] * l.way[1];
                let square = |turn: f64, off: f64| {
                    turn == 0.
                        && off.abs() < JOIN
                        && along.abs() > 1. - 1e-6
                        && self.section.contains([left, h])
                };
                if square(l.turns[0], t - from) || square(l.turns[1], t - to) {
                    return true;
                }
                from < t
                    && t < to
                    && self.section.pieces.iter().any(|piece| {
                        let (d, end) = piece.distance([left, h]);
                        if end || d > JOIN {
                            return false;
                        }
                        // Its outward side is on the right, since the section goes round
                        // anticlockwise.
                        let heading = match piece.bow {
                            Some(b) => {
                                let r = [left - b.centre[0], h - b.centre[1]];
                                if b.ccw { [-r[1], r[0]] } else { [r[1], -r[0]] }
                            }
                            None => [piece.end[0] - piece.start[0], piece.end[1] - piece.start[1]],
                        };
                        let long = heading[0].hypot(heading[1]).max(1e-12);
                        (heading[1] * aside - heading[0] * rise) / long > 0.9
                    })
            })
        })
    }
}

/// A line at 45 degrees along which two runs meet, and the edges that lie on it.
struct Mitre {
    /// In the path's plane, `v = slope * u + rise`.
    slope: f64,
    rise: f64,
    edges: Vec<usize>,
}

impl Mitre {
    /// The place along one of the plane's two directions, for a place along the other.
    fn across(&self, from: usize, at: f64) -> f64 {
        if from == 0 {
            self.slope * at + self.rise
        } else {
            self.slope * (at - self.rise)
        }
    }
}

fn along_only(solid: &Solid, face: usize, one: Axis, other: Axis) -> bool {
    solid.stance(face, one) == Stance::Wall && solid.stance(face, other) != Stance::Wall
}

/// Where faces that run along one direction meet faces that run along the other.
fn mitres(solid: &Solid, axis: Axis) -> Vec<Mitre> {
    let [u, v] = sides(axis);
    let mut out: Vec<Mitre> = Vec::new();
    for (e, edge) in solid.part.edges.iter().enumerate() {
        let &[f, g] = solid.edge_faces(e) else {
            continue;
        };
        let meets = |f, g| along_only(solid, f, u, v) && along_only(solid, g, v, u);
        if !meets(f, g) && !meets(g, f) {
            continue;
        }
        let (a, b) = (flatten(axis, edge.start), flatten(axis, edge.end));
        let d = [b[0] - a[0], b[1] - a[1]];
        if d[0].abs() < JOIN || (d[0].abs() - d[1].abs()).abs() > JOIN {
            continue;
        }
        let slope = (d[0] * d[1]).signum();
        let rise = a[1] - slope * a[0];
        let on = |p: &V3| {
            let q = flatten(axis, *p);
            (q[1] - slope * q[0] - rise).abs() < JOIN
        };
        if !edge.samples.iter().all(on) {
            continue;
        }
        match out
            .iter_mut()
            .find(|m| m.slope == slope && (m.rise - rise).abs() < 2. * JOIN)
        {
            Some(m) => m.edges.push(e),
            None => out.push(Mitre {
                slope,
                rise,
                edges: vec![e],
            }),
        }
    }
    out
}

/// The two axes in a path's plane, in the order that `flatten` has them.
fn sides(axis: Axis) -> [Axis; 2] {
    across(axis).map(|i| [Axis::X, Axis::Y, Axis::Z][i])
}

/// The outlines of the solid across an axis, at each stretch where they're the same.
fn sections(solid: &Solid, run: Axis, skip: &BTreeSet<usize>) -> Vec<(f64, Loop)> {
    let walls: Vec<_> = (0..solid.part.faces.len())
        .filter(|f| !skip.contains(f) && solid.stance(*f, run) == Stance::Wall)
        .filter_map(|f| solid.unroll(f, run, skip, Stock::Profile))
        .collect();
    let mut stops: Vec<f64> = walls.iter().flat_map(|w| [w.lo, w.hi]).collect();
    stops.sort_by(f64::total_cmp);
    stops.dedup_by(|a, b| (*a - *b).abs() < JOIN);
    let mut found: Vec<(f64, f64, Loop)> = Vec::new();
    for w in stops.windows(2) {
        let (at, long) = ((w[0] + w[1]) / 2., w[1] - w[0]);
        let mut pieces = Vec::new();
        for wall in walls.iter().filter(|w| w.lo < at && at < w.hi) {
            pieces.extend(wall.cross(at).unwrap_or_default());
        }
        let Some(loops) = Loop::chain(pieces) else {
            continue;
        };
        for l in loops {
            if l.area() <= 0. || l.pieces.iter().any(|p| p.curve != 0) {
                continue;
            }
            match found.iter_mut().find(|(_, _, o)| o.same(&l)) {
                Some(o) => o.1 += long,
                None => found.push((at, long, l)),
            }
        }
    }
    // The one that goes on the longest has the fewest other features in it.
    found.sort_by(|a, b| b.1.total_cmp(&a.1));
    found.into_iter().map(|(at, _, l)| (at, l)).collect()
}

/// The moulding whose section is this outline, if it turns any corner.
fn follow(
    solid: &Solid,
    axis: Axis,
    side: usize,
    at: f64,
    outline: &Loop,
    all: &[Mitre],
) -> Option<Moulding> {
    let runs = sides(axis);
    let up = axis.index();
    // The section as (place across the run, place along the axis).
    let swap = across(runs[side])[0] == up;
    let across_run = |p: P2| if swap { [p[1], p[0]] } else { p };
    let flat: Vec<Piece> = turned_over(&outline.pieces, swap, across_run);
    let bounds = Loop {
        pieces: flat.clone(),
    }
    .bounds();
    let on_section = |p: V3, side: usize, aside: f64, sign: f64| {
        let q = flatten(axis, p);
        // Back from this run's place across it to the first run's.
        let s = [(q[1 - side] - aside) * sign, p[up]];
        flat.iter().any(|piece| {
            let (d, _) = piece.distance([s[0] + bounds.0[0], s[1]]);
            d < 2. * JOIN
        })
    };
    let wide = bounds.1[0] - bounds.0[0];
    // From the first run, one way: the corners, where it ends if it does, and whether it closes.
    let go = |ahead: f64| -> Option<(Vec<P2>, bool)> {
        // Which way it runs, where the section's least edge is across that, and which way the
        // section goes from there.
        let start = (side, ahead, bounds.0[0], 1.);
        let (mut side, mut ahead, mut aside, mut sign) = start;
        // Where this run starts, at the section's least and greatest edges.
        let mut from = [at; 2];
        let mut out: Vec<P2> = Vec::new();
        loop {
            let edges = [aside, aside + sign * wide];
            let on_run = |e: &usize| {
                let edge = &solid.part.edges[*e];
                let mut points = edge.samples.iter().chain([&edge.start, &edge.end]);
                points.all(|p| on_section(*p, side, aside, sign))
            };
            let next = all
                .iter()
                .filter(|m| m.edges.iter().any(on_run))
                .map(|m| edges.map(|e| m.across(1 - side, e)))
                .filter(|to| (0..2).all(|k| (to[k] - from[k]) * ahead > JOIN))
                .min_by(|a, b| (a[0] * ahead).total_cmp(&(b[0] * ahead)));
            let mut corner = [0.; 2];
            corner[1 - side] = aside;
            let Some(to) = next else {
                // It ends square, as far along as any corner of its faces.
                corner[side] = solid
                    .part
                    .edges
                    .iter()
                    .flat_map(|e| [e.start, e.end])
                    .filter(|p| on_section(*p, side, aside, sign))
                    .map(|p| flatten(axis, p)[side])
                    .fold(from[0], |a, b| if (b - a) * ahead > 0. { b } else { a });
                out.push(corner);
                return Some((out, false));
            };
            corner[side] = to[0];
            out.push(corner);
            if out.len() > 64 {
                return None;
            }
            // Material carries on away from the side that it came from.
            let slope = ((to[1] - to[0]) * (edges[1] - edges[0])).signum();
            ahead *= -slope;
            (side, aside, sign, from) = (1 - side, to[0], (to[1] - to[0]).signum(), edges);
            if (side, ahead, sign) == (start.0, start.1, start.3) && (aside - start.2).abs() < JOIN
            {
                return Some((out, true));
            }
        }
    };
    let (mut path, closed) = go(1.)?;
    if !closed {
        let (mut back, _) = go(-1.)?;
        back.reverse();
        back.extend(path);
        path = back;
    }
    if path.len() < 3 {
        return None;
    }
    // Left of a run along the plane's first direction is up its second, and left of one along
    // the second is down the first.
    let left = if side == 0 { 1. } else { -1. };
    let base = bounds.0[0];
    let section = turned_over(&flat, left < 0., |p| [(p[0] - base) * left, p[1]]);
    outside_first(Moulding::new(axis, path, closed, Loop { pieces: section }))
}

/// Pieces moved by a rule that may mirror them, still going round the same way.
pub(crate) fn turned_over(
    pieces: &[Piece],
    mirrored: bool,
    place: impl Fn(P2) -> P2,
) -> Vec<Piece> {
    let moved = pieces.iter().map(|p| Piece {
        curve: p.curve,
        start: place(p.start),
        end: place(p.end),
        bow: p.bow.map(|b| Bow {
            centre: place(b.centre),
            ccw: b.ccw != mirrored,
        }),
    });
    if mirrored {
        let mut all: Vec<Piece> = moved.map(Piece::reversed).collect();
        all.reverse();
        all
    } else {
        moved.collect()
    }
}

/// The same moulding with its path round the outside of its corners, turning left.
fn outside_first(m: Moulding) -> Option<Moulding> {
    let turns: f64 = m.legs.iter().map(|l| l.turns[1]).sum();
    let m = if turns < 0. {
        let back = turned_over(&m.section.pieces, true, |p| [-p[0], p[1]]);
        let along = m.along.into_iter().rev().collect();
        Moulding::new(m.axis, along, m.closed, Loop { pieces: back })
    } else {
        m
    };
    let shift = m.section.bounds().0[0];
    let count = m.legs.len();
    let along = (0..m.along.len()).map(|i| {
        // Beside both runs that meet here, or square to the only one.
        let before = (i > 0 || m.closed).then(|| &m.legs[(i + count - 1) % count]);
        let after = (i < count).then(|| &m.legs[i]);
        let mut q = m.along[i];
        for l in before.into_iter().chain(after) {
            q = [q[0] - shift * l.way[1], q[1] + shift * l.way[0]];
        }
        q.map(tidy)
    });
    let pieces = turned_over(&m.section.pieces, false, |p| [p[0] - shift, p[1]]);
    let made = Moulding::new(m.axis, along.collect(), m.closed, Loop { pieces });
    made.sound().then_some(made)
}

pub fn plan(
    found: &Recognised,
    solid: &Solid,
    checker: &Checker,
) -> Result<(Block, usize), String> {
    let mut claimed = BTreeSet::new();
    let drills: BTreeSet<usize> = found.holes.iter().flat_map(|h| h.faces.clone()).collect();
    let mut round = Vec::new();
    for (t, faces) in turned(solid, &drills) {
        round.push(t);
        claimed.extend(faces);
    }
    let mut holes = Vec::new();
    for h in &found.holes {
        if h.faces.is_disjoint(&claimed)
            && let Some(d) = drilled(h, solid)
        {
            claimed.extend(h.faces.iter().copied());
            holes.push(d);
        }
    }
    for (t, face) in tapers(solid, &claimed) {
        round.push(t);
        claimed.insert(face);
    }
    claim_steps(solid, &mut claimed);
    let mut all: Vec<(usize, Moulding)> = Vec::new();
    for axis in [Axis::Z, Axis::Y, Axis::X] {
        let mitres = mitres(solid, axis);
        if mitres.is_empty() {
            continue;
        }
        for (side, run) in sides(axis).into_iter().enumerate() {
            for (at, outline) in sections(solid, run, &claimed).into_iter().take(8) {
                let Some(m) = follow(solid, axis, side, at, &outline, &mitres) else {
                    continue;
                };
                let wrong = checker.misses(|p| m.holds(p));
                let same = |(w, o): &(usize, Moulding)| {
                    (*w, o.axis) == (wrong, axis) && o.section.same(&m.section)
                };
                if !all.iter().any(same) {
                    all.push((wrong, m));
                }
            }
        }
    }
    // A long opening may be in the section that comes closest, but not go all the way.
    all.sort_by_key(|(wrong, _)| *wrong);
    let mut why = "no section of it turns a mitred corner".to_string();
    for (_, m) in all.into_iter().take(4) {
        match finish(found, solid, checker, &claimed, &round, &holes, m) {
            Ok(done) => return Ok(done),
            Err(e) => why = e,
        }
    }
    Err(why)
}

/// The plan for a moulding with whatever stands on it or is cut in it.
fn finish(
    found: &Recognised,
    solid: &Solid,
    checker: &Checker,
    claimed: &BTreeSet<usize>,
    round: &[Turned],
    holes: &[Holes],
    m: Moulding,
) -> Result<(Block, usize), String> {
    let rest: BTreeSet<usize> = (0..solid.part.faces.len())
        .filter(|f| !claimed.contains(f) && !m.has_face(solid, *f))
        .collect();
    let mut block = Block {
        solids: Vec::new(),
        lofts: Vec::new(),
        tubes: Vec::new(),
        mouldings: vec![m],
        tapered: Vec::new(),
        skews: Vec::new(),
        drafted: Vec::new(),
        slants: Vec::new(),
        rounded: None,
        flush: false,
        trims: Vec::new(),
        crowns: Vec::new(),
        edges: Vec::new(),
        cuts: Vec::new(),
        cut_edges: Vec::new(),
        turned: round.to_vec(),
        holes: Vec::new(),
        lo: solid.lo,
        hi: solid.hi,
    };
    // Pads that stand in its corners have walls on some of their sides only.
    side_openings_with_lone(
        found,
        solid,
        None,
        &rest,
        claimed,
        &BTreeSet::new(),
        (solid.lo, solid.hi),
        holes,
        checker,
        true,
        &mut block,
    )?;
    checker.finish(block)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn outline(points: &[P2]) -> Loop {
        let next = points.iter().cycle().skip(1);
        let pieces = points.iter().zip(next).map(|(a, b)| Piece::line(*a, *b));
        Loop {
            pieces: pieces.collect(),
        }
    }

    /// A step, 4 wide below and 1 wide above.
    fn step() -> Loop {
        outline(&[[0., 0.], [4., 0.], [4., 2.], [1., 2.], [1., 6.], [0., 6.]])
    }

    #[test]
    fn an_open_path_ends_square_and_turns_with_a_mitre() {
        let path = vec![[0., 0.], [20., 0.], [20., 30.]];
        let m = Moulding::new(Axis::Z, path, false, step());
        assert!(m.sound());
        for (p, inside) in [
            ([0.1, 3.9, 1.], true),
            ([-0.1, 3.9, 1.], false),
            ([19.9, 0.1, 5.], true),
            ([16.1, 3.9, 1.], true),
            ([15.9, 4.1, 1.], false),
            ([18.9, 1.1, 5.], false),
            ([19.5, 29.9, 5.], true),
            ([19.5, 30.1, 5.], false),
        ] {
            assert_eq!(m.holds(p), inside, "{p:?}");
        }
    }

    #[test]
    fn a_path_is_kept_on_the_outside_of_its_corners() {
        // Clockwise, with the section on the right.
        let path = vec![[0., 0.], [0., 30.], [20., 30.], [20., 0.]];
        let section = turned_over(&step().pieces, true, |p| [-p[0], p[1]]);
        let made = Moulding::new(Axis::Z, path, true, Loop { pieces: section });
        let m = outside_first(made.clone()).unwrap();
        assert_eq!(m.along[0], [20., 0.]);
        assert_eq!(m.section.bounds().0[0], 0.);
        for p in [
            [1.5, 15., 1.],
            [3.9, 3.9, 1.],
            [10., 29.5, 5.],
            [10., 15., 1.],
        ] {
            assert_eq!(m.holds(p), made.holds(p), "{p:?}");
        }
    }

    #[test]
    fn a_run_shorter_than_its_mitres_is_no_moulding() {
        let path = vec![[0., 0.], [7., 0.], [7., 30.], [0., 30.]];
        assert!(!Moulding::new(Axis::Z, path, true, step()).sound());
    }
}
