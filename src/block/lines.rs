//! The check of a plan along lines. A line meets every surface of the original and of the plan
//! at known places, and nothing changes between two of them, so one point in each stretch says
//! what the whole stretch is. However small a face is, and however thin the gap between two
//! that nearly coincide, a line that crosses it can't step over it.

use super::*;
use crate::profile::{Profile, Shape};
use crate::thread::Groove;
use crate::tube::CenterPiece;
use quiddity::kernel::rays::Hit;
use std::collections::HashSet;
use std::rc::Rc;

/// How far a difference must reach on every side to be one: half of the distance within which
/// two corners of an outline are the same.
pub(super) const THIN: f64 = JOIN / 2.;

/// A line right through the part, from outside it.
#[derive(Clone, Copy, Debug)]
pub(super) struct Line {
    pub(super) from: V3,
    /// Of length 1.
    pub(super) way: V3,
    pub(super) reach: f64,
}

impl Line {
    /// Whether any of it lies in a box.
    fn passes(&self, lo: V3, hi: V3) -> bool {
        let (mut from, mut to) = (0_f64, self.reach);
        (0..3).all(|k| {
            if self.way[k].abs() < 1e-12 {
                return lo[k] <= self.from[k] && self.from[k] <= hi[k];
            }
            let [s, t] = [lo[k], hi[k]].map(|e| (e - self.from[k]) / self.way[k]);
            from = from.max(s.min(t));
            to = to.min(s.max(t));
            from <= to
        })
    }
}

type Boxes = Vec<(V3, V3)>;

/// A plan with only those of its extrudes, cuts and holes that a line comes near, since a part
/// with hundreds of holes has thousands of lines.
struct Nearby<'b> {
    whole: &'b Block,
    /// The boxes of the solids, the cuts, and each place of each group of holes, or nothing
    /// where there are too few to be worth it.
    boxes: Option<[Vec<Boxes>; 3]>,
    index: Index,
    some: Block,
    ends: Ends,
    kept: [Vec<Vec<usize>>; 3],
}

impl<'b> Nearby<'b> {
    fn new(whole: &'b Block, size: f64, soft: f64) -> Self {
        let drills: usize = whole.holes.iter().map(|h| h.at.len()).sum();
        let many = whole.solids.len() + whole.cuts.len() + drills > 8;
        // An edge treatment looks as far as its own size, and a doubted point a little way round.
        let edges = whole.edges.iter().chain(&whole.cut_edges);
        let room = edges.map(|e| e.along.max(e.across)).fold(0., f64::max) + 0.01 + 2. * soft;
        let wider = |(lo, hi): (V3, V3)| (lo.map(|v| v - room), hi.map(|v| v + room));
        let prism = |s: &Prism| {
            let (a, b) = s.outline.bounds();
            vec![wider(box_of(&[
                lift(s.axis, a, s.lo),
                lift(s.axis, b, s.hi),
            ]))]
        };
        let hole = |h: &Holes| {
            let own = h.diameter / 2.;
            let deep = h.depth.unwrap_or(4. * size + 10.);
            let deep = deep + h.point.map_or(0., |a| own / (a / 2.).to_radians().tan());
            let r = [h.counterbore, h.countersink]
                .into_iter()
                .flatten()
                .fold(own, |r, c| r.max(c[0] / 2.));
            let round = |a: &V3| {
                let (lo, hi) = box_of(&[*a, along(*a, h.into, deep)]);
                wider((lo.map(|v| v - r), hi.map(|v| v + r)))
            };
            h.at.iter().map(round).collect()
        };
        let index = Index::new(whole);
        Nearby {
            whole,
            ends: Ends::with(index.clone()),
            index,
            boxes: many.then(|| {
                [
                    whole.solids.iter().map(prism).collect(),
                    whole.cuts.iter().map(prism).collect(),
                    whole.holes.iter().map(hole).collect(),
                ]
            }),
            some: whole.clone(),
            kept: Default::default(),
        }
    }

    fn to(&mut self, l: &Line) -> (&Block, &Ends) {
        let Some(boxes) = &self.boxes else {
            return (self.whole, &self.ends);
        };
        // How far a round runs on depends on what stands there, which may be far from the line.
        let whole = self.whole;
        let all_cuts = !whole.cut_edges.is_empty();
        let all = [all_cuts || !whole.edges.is_empty(), all_cuts, false];
        let keep: [Vec<Vec<usize>>; 3] = std::array::from_fn(|i| {
            let passed = |one: &Boxes| {
                let at = one.iter().enumerate();
                at.filter(|(_, (lo, hi))| all[i] || l.passes(*lo, *hi))
                    .map(|(k, _)| k)
                    .collect()
            };
            boxes[i].iter().map(passed).collect()
        });
        if keep != self.kept {
            let pick = |from: &[Prism], keep: &[Vec<usize>]| {
                let both = from.iter().zip(keep);
                both.filter(|(_, k)| !k.is_empty())
                    .map(|(s, _)| s.clone())
                    .collect()
            };
            if keep[0] != self.kept[0] {
                self.ends = Ends::default();
                self.some.solids = pick(&self.whole.solids, &keep[0]);
            }
            if keep[1] != self.kept[1] {
                // A treatment of the cuts' edges asks about the cuts, but then all are kept.
                self.some.cuts = pick(&self.whole.cuts, &keep[1]);
            }
            let pick = |from: &[Rc<Held>], keep: &[Vec<usize>]| {
                let both = from.iter().zip(keep);
                both.filter(|(_, k)| !k.is_empty())
                    .map(|(s, _)| s.clone())
                    .collect()
            };
            self.ends.set_index(Index {
                solids: pick(&self.index.solids, &keep[0]),
                cuts: pick(&self.index.cuts, &keep[1]),
                adds: self.some.cuts.iter().any(|c| c.adds),
            });
            for ((h, from), k) in self
                .some
                .holes
                .iter_mut()
                .zip(&self.whole.holes)
                .zip(&keep[2])
            {
                h.at.clear();
                h.at.extend(k.iter().map(|k| from.at[*k]));
            }
            self.kept = keep;
        }
        (&self.some, &self.ends)
    }
}

/// Where a line meets the original, in order, and whether each place is a change between
/// inside and outside, which it isn't where the line runs along an edge.
pub(super) type Met = Rc<(Vec<f64>, bool)>;

/// Lines already taken, by where they start and their way, to a ten millionth.
pub(super) type Seen = HashSet<[[i64; 3]; 2]>;

#[allow(clippy::cast_possible_truncation)]
fn key(l: &Line) -> [[i64; 3]; 2] {
    [l.from, l.way].map(|v| v.map(|x| (x * 1e7).round() as i64))
}

fn is_new(l: &Line, seen: &mut Seen) -> bool {
    seen.insert(key(l))
}

/// Something that says where it has material, and where along a line that may change.
pub(super) struct Drawn<'b> {
    pub(super) holds: &'b dyn Fn(V3) -> Option<bool>,
    /// The same but quicker, and it may have an answer where `holds` has none.
    pub(super) guess: Option<&'b dyn Fn(V3) -> Option<bool>>,
    pub(super) marks: &'b dyn Fn(&Line, &mut Vec<f64>),
    /// How thin a difference at a point may be before it counts.
    pub(super) thin: &'b dyn Fn(V3) -> f64,
}

/// A flat or round surface and the box that it lies in, to find those that nearly coincide.
#[derive(Clone, Copy, Debug)]
pub(super) struct Patch {
    round: Option<f64>,
    /// A point on the plane or the axis, and the way of the normal or the axis.
    at: V3,
    way: V3,
    lo: V3,
    hi: V3,
}

impl Checker<'_> {
    /// The line through a point, cut to a box a little larger than the part.
    fn line(&self, p: V3, way: V3) -> Option<Line> {
        let l = norm(way);
        if !l.is_finite() || l < 1e-9 {
            return None;
        }
        // The same way whichever end it was given from, so that equal lines are found out.
        let back = way
            .iter()
            .find(|w| w.abs() > 1e-9 * l)
            .is_some_and(|w| *w < 0.);
        let way = scale(way, if back { -1. } else { 1. } / l);
        let room = 1. + 0.05 * self.size;
        let (mut a, mut b) = (f64::NEG_INFINITY, f64::INFINITY);
        for i in 0..3 {
            let (lo, hi) = (self.solid.lo[i] - room, self.solid.hi[i] + room);
            if way[i].abs() < 1e-12 {
                if p[i] < lo || p[i] > hi {
                    return None;
                }
                continue;
            }
            let (s, t) = ((lo - p[i]) / way[i], (hi - p[i]) / way[i]);
            a = a.max(s.min(t));
            b = b.min(s.max(t));
        }
        (b > a).then(|| Line {
            from: along(p, way, a),
            way,
            reach: b - a,
        })
    }

    fn met(&self, l: &Line) -> Met {
        let key = [l.from, l.way].map(|v| v.map(f64::to_bits));
        if let Some(m) = self.solid.asked.met.borrow().get(&key) {
            return m.clone();
        }
        let rays = self.classifier().rays();
        let places = |h: Vec<Hit>| h.into_iter().map(|h| h.t).collect::<Vec<f64>>();
        let sure = rays
            .trimmed_hits(l.from, l.way, l.reach)
            .filter(|h| h.len().is_multiple_of(2))
            .map(|h| (places(h), true));
        let met = Rc::new(sure.unwrap_or_else(|| {
            let all = rays.hits(l.from, l.way, l.reach);
            (all.map(places).unwrap_or_default(), false)
        }));
        self.solid.asked.met.borrow_mut().insert(key, met.clone());
        met
    }

    /// A point on the line where the two differ, and go on differing all round it.
    fn differs(&self, drawn: &Drawn, l: &Line, stops: &mut Vec<f64>) -> Option<V3> {
        let met = self.met(l);
        stops.clear();
        (drawn.marks)(l, stops);
        stops.retain(|t| *t > 0. && *t < l.reach);
        stops.extend(&met.0);
        stops.extend([0., l.reach]);
        stops.sort_by(f64::total_cmp);
        let mut passed = 0;
        for w in stops.windows(2) {
            if w[1] - w[0] < 2. * THIN {
                continue;
            }
            let t = (w[0] + w[1]) / 2.;
            while passed < met.0.len() && met.0[passed] < t {
                passed += 1;
            }
            let p = along(l.from, l.way, t);
            let was = passed % 2 == 1;
            // Where the plan is right whatever its doubts, they needn't be looked into.
            if met.1 && drawn.guess.is_some_and(|guess| guess(p) != Some(!was)) {
                continue;
            }
            let Some(holds) = (drawn.holds)(p) else {
                continue;
            };
            if met.1 && holds == was {
                continue;
            }
            let wrong = |q: V3| {
                (drawn.holds)(q) == Some(holds) && self.at(q).is_some_and(|inside| inside != holds)
            };
            if !wrong(p) {
                continue;
            }
            let thin = (drawn.thin)(p);
            let around = |k: usize| {
                let mut q = p;
                q[k / 2] += if k.is_multiple_of(2) { thin } else { -thin };
                q
            };
            if (0..6).all(|k| wrong(around(k))) && self.surely_at(p) == Some(!holds) {
                return Some(p);
            }
        }
        self.differs_skipped(drawn, l, &met, stops)
    }

    /// Additional check after `differs`'s main loop: if neighbouring skipped stretches (each
    /// shorter than `2 * THIN`) differ from the original in the same way and together span at
    /// least `2 * THIN`, confirm and refuse. Only refuses more, never accepts what `differs`
    /// refused.
    fn differs_skipped(&self, drawn: &Drawn, l: &Line, met: &Met, stops: &[f64]) -> Option<V3> {
        let confirm = |t: f64, holds: bool| -> Option<V3> {
            let p = along(l.from, l.way, t);
            let wrong = |q: V3| {
                (drawn.holds)(q) == Some(holds) && self.at(q).is_some_and(|inside| inside != holds)
            };
            if !wrong(p) {
                return None;
            }
            let thin = (drawn.thin)(p);
            let around = |k: usize| {
                let mut q = p;
                q[k / 2] += if k.is_multiple_of(2) { thin } else { -thin };
                q
            };
            ((0..6).all(|k| wrong(around(k))) && self.surely_at(p) == Some(!holds)).then_some(p)
        };

        let n = stops.len();
        let mut i = 0;
        let mut passed = 0;
        while i + 1 < n {
            if stops[i + 1] - stops[i] >= 2. * THIN {
                i += 1;
                continue;
            }
            let start = i;
            while i + 1 < n && stops[i + 1] - stops[i] < 2. * THIN {
                i += 1;
            }
            if stops[i] - stops[start] < 2. * THIN {
                continue;
            }
            let mut run: Option<(f64, f64, bool, Vec<f64>)> = None;
            let flush = |run: &mut Option<(f64, f64, bool, Vec<f64>)>| -> Option<V3> {
                let (lo, hi, holds, mids) = run.take()?;
                if hi - lo < 2. * THIN {
                    return None;
                }
                let mid = (lo + hi) / 2.;
                std::iter::once(mid)
                    .chain(mids)
                    .find_map(|t| confirm(t, holds))
            };
            for w in stops[start..=i].windows(2) {
                if w[1] - w[0] <= 1e-12 {
                    continue;
                }
                let t = (w[0] + w[1]) / 2.;
                while passed < met.0.len() && met.0[passed] < t {
                    passed += 1;
                }
                let p = along(l.from, l.way, t);
                let was = passed % 2 == 1;
                let wrong_holds = if met.1
                    && drawn.guess.is_some_and(|guess| guess(p) != Some(!was))
                {
                    None
                } else {
                    (drawn.holds)(p).filter(|&holds| {
                        (!met.1 || holds != was) && self.at(p).is_some_and(|inside| inside != holds)
                    })
                };
                match wrong_holds {
                    Some(holds) => match &mut run {
                        Some((_, hi, rh, mids)) if *rh == holds => {
                            *hi = w[1];
                            mids.push(t);
                        }
                        _ => {
                            if let Some(found) = flush(&mut run) {
                                return Some(found);
                            }
                            run = Some((w[0], w[1], holds, vec![t]));
                        }
                    },
                    None => {
                        if let Some(found) = flush(&mut run) {
                            return Some(found);
                        }
                    }
                }
            }
            if let Some(found) = flush(&mut run) {
                return Some(found);
            }
        }
        None
    }

    /// The same for a plan, which may have short lines for a free-form wall.
    fn thin(&self, block: &Block, p: V3) -> f64 {
        if self.soft > THIN && near_curve(block, p, 2. * self.soft) {
            self.soft
        } else {
            THIN
        }
    }

    fn first_difference<'l>(
        &self,
        drawn: &Drawn,
        lines: impl IntoIterator<Item = &'l Line>,
    ) -> Option<V3> {
        let mut stops = Vec::new();
        lines
            .into_iter()
            .find_map(|l| self.differs(drawn, l, &mut stops))
    }

    /// How far from a face of this width to run a line beside it.
    fn beside(&self, width: f64) -> f64 {
        let step = (self.size * 1e-4).clamp(2e-3, 0.05);
        (width * 0.05).clamp(4. * THIN, step)
    }

    /// Lines through every face of the original, along it on both sides, and along its edges.
    fn own_lines(&self) -> Result<&(Vec<Line>, Seen), String> {
        let made = self.solid.asked.lines.get_or_init(|| {
            let part = &self.solid.part;
            let mut out = Vec::new();
            let mut offs = Vec::new();
            for f in 0..part.faces.len() {
                let points = self.places_on(f);
                let edges = part.face_edges(f);
                let round: f64 = edges
                    .iter()
                    .map(|e| {
                        let s = &part.edges[*e].samples;
                        s.windows(2).map(|w| norm(sub(w[1], w[0]))).sum::<f64>()
                    })
                    .sum();
                let area = self.solid.meshes[f].as_ref().map_or(0., |m| m.area());
                let off = self.beside(2. * area / round.max(1e-9));
                offs.push(off);
                if points.is_empty() {
                    // A face too thin to have an inside is seen from its edges.
                    if edges.is_empty() {
                        return Err("it has a face that can't be looked at".to_string());
                    }
                    continue;
                }
                for (p, n, ways) in points {
                    out.extend(self.line(p, n));
                    for way in ways {
                        for o in [off, -off] {
                            out.extend(self.line(along(p, n, o), way));
                        }
                    }
                }
            }
            for (e, edge) in part.edges.iter().enumerate() {
                let faces = self.solid.edge_faces(e);
                let (Some(&f), Some(&g)) = (faces.first(), faces.last()) else {
                    continue;
                };
                let last = edge.samples.len() - 1;
                let straight = matches!(edge.curve, quiddity::kernel::geom::Curve::Line { .. });
                let spots: Vec<(V3, V3)> = if straight || last < 2 {
                    let d = sub(edge.end, edge.start);
                    vec![(along(edge.start, d, 0.5), d)]
                } else {
                    // Four places round a circle, and as many on any other curve.
                    (0..4)
                        .map(|k| {
                            let i = ((2 * k + 1) * last / 8).min(last - 1);
                            let d = sub(edge.samples[i + 1], edge.samples[i]);
                            (edge.samples[i], d)
                        })
                        .collect()
                };
                let normal = |f: usize, p: V3| {
                    let s = &part.faces[f].surface;
                    let (u, v) = s.parameters(p, None)?;
                    s.normal(u, v)
                };
                let o = offs[f].min(offs[g]);
                for (p, d) in spots {
                    let (Some(m), Some(n)) = (normal(f, p), normal(g, p)) else {
                        continue;
                    };
                    if norm(cross(m, n)) < 1e-3 {
                        continue;
                    }
                    for (a, b) in [(m, n), (n, m)] {
                        for o in [o, -o] {
                            out.extend(self.line(along(p, a, o), b));
                        }
                    }
                    if straight {
                        for (a, b) in [(o, o), (o, -o), (-o, o), (-o, -o)] {
                            out.extend(self.line(along(along(p, m, a), n, b), d));
                        }
                    }
                }
            }
            for (f, off) in offs.iter().enumerate() {
                for (p, n) in self.peaks(f) {
                    self.over(p, n, *off, &mut out);
                }
            }
            let mut seen = Seen::new();
            out.retain(|l| is_new(l, &mut seen));
            Ok((out, seen))
        });
        made.as_ref().map_err(Clone::clone)
    }

    /// Lines across the furthest place of a round surface, and past it on both sides.
    fn over(&self, p: V3, n: V3, off: f64, out: &mut Vec<Line>) {
        let (x, y) = square_to(n);
        // A hair aside, since a line right through a pole meets the seam there.
        let aside = add(scale(x, 0.3 * THIN), scale(y, 0.2 * THIN));
        out.extend(self.line(add(p, aside), n));
        for o in [off, -off] {
            for way in [x, y] {
                out.extend(self.line(along(p, n, o), way));
            }
        }
    }

    /// Where a round face reaches furthest along each axis, and its poles or tip, each with the
    /// way that it faces there. The middles of its triangles are never quite there.
    fn peaks(&self, f: usize) -> Vec<(V3, V3)> {
        let part = &self.solid.part;
        let ways = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
        let ways = ways.iter().flat_map(|w| [*w, scale(*w, -1.)]);
        // The part of a way that is square to an axis.
        let outward = |d: V3, z: V3| {
            let r = sub(d, scale(z, dot(d, z)));
            let l = norm(r);
            (l > 1e-9).then(|| scale(r, 1. / l))
        };
        let b = part.face_bounds(f);
        let mut out: Vec<(V3, V3)> = Vec::new();
        match &part.faces[f].surface {
            // Neither has a tip, and the lines through its middle and beside it reach the rest.
            Surface::Plane { .. } | Surface::Cylinder { .. } => {}
            Surface::Sphere { frame, radius } => {
                let ways = ways.chain([frame.z, scale(frame.z, -1.)]);
                out.extend(ways.map(|d| (along(frame.origin, d, *radius), d)));
            }
            Surface::Torus {
                frame,
                major,
                minor,
            } => {
                for d in ways {
                    let Some(r) = outward(d, frame.z) else {
                        for r in [frame.x, frame.y].iter().flat_map(|r| [*r, scale(*r, -1.)]) {
                            out.push((along(along(frame.origin, r, *major), d, *minor), d));
                        }
                        continue;
                    };
                    for ring in [*major, -*major] {
                        out.push((along(along(frame.origin, r, ring), d, *minor), d));
                    }
                }
            }
            Surface::Cone {
                frame,
                radius,
                semi_angle,
            } => {
                let tip = along(frame.origin, frame.z, -radius / semi_angle.tan());
                out.push((tip, frame.z));
            }
            _ => {
                let points = self.solid.meshes[f].iter().flat_map(|m| &m.points);
                for d in ways {
                    let far = points
                        .clone()
                        .max_by(|a, b| dot(**a, d).total_cmp(&dot(**b, d)));
                    out.extend(far.map(|p| (*p, d)));
                }
            }
        }
        out.retain(|(p, _)| (0..3).all(|k| b.min[k] - JOIN < p[k] && p[k] < b.max[k] + JOIN));
        out
    }

    /// Places inside a face, each with its normal and two ways along the face.
    fn places_on(&self, f: usize) -> Vec<(V3, V3, [V3; 2])> {
        let part = &self.solid.part;
        let surface = &part.faces[f].surface;
        let place = |u: f64, v: f64| {
            let n = surface.normal(u, v)?;
            let ways = if let Surface::Plane { .. } = surface {
                // Along its longest edge, which is how a strip runs.
                let long = part
                    .face_edges(f)
                    .into_iter()
                    .map(|e| sub(part.edges[e].end, part.edges[e].start))
                    .max_by(|a, b| norm(*a).total_cmp(&norm(*b)))
                    .filter(|d| norm(*d) > JOIN)
                    .unwrap_or_else(|| square_to(n).0);
                [long, cross(n, long)]
            } else {
                let (a, b) = surface.partials(u, v);
                [a, b]
            };
            Some((surface.value(u, v), n, ways))
        };
        let mut out = Vec::new();
        if let Some(m) = &self.solid.meshes[f] {
            let n = m.triangles.len();
            let big = (0..n).max_by(|a, b| m.triangle_area(*a).total_cmp(&m.triangle_area(*b)));
            let mut some: BTreeSet<usize> = [n / 6, n / 2, (5 * n / 6).min(n.max(1) - 1)].into();
            some.extend(big);
            for t in some.into_iter().filter(|t| *t < n) {
                let [a, b, c] = m.triangles[t].map(|i| m.points[i]);
                let p: V3 = std::array::from_fn(|i| (a[i] + b[i] + c[i]) / 3.);
                let at = surface.parameters(p, None);
                out.extend(at.and_then(|(u, v)| place(u, v)));
            }
        }
        if out.is_empty()
            && let Some(d) = part.domain(f)
        {
            // Its mesh came to nothing, so look for its inside.
            let ((a, b), (c, e)) = (d.u_range(), d.v_range());
            let at = |k: u32| (f64::from(k) + 0.5) / 12.;
            let grid = (0..144).map(|k| (a + (b - a) * at(k / 12), c + (e - c) * at(k % 12)));
            let inside = grid.filter(|(u, v)| d.contains(*u, *v));
            out.extend(inside.filter_map(|(u, v)| place(u, v)).take(3));
        }
        out
    }

    /// Whether a plan is the original along every line that either one asks for.
    pub(super) fn along_lines(&self, block: &Block) -> Result<usize, String> {
        self.right_along.or_else(block, || self.ask_lines(block))
    }

    fn ask_lines(&self, block: &Block) -> Result<usize, String> {
        let (own, seen) = self.own_lines()?;
        let mut theirs = self.plan_lines(block);
        let mut more = Seen::new();
        theirs.retain(|l| is_new(l, &mut more) && !seen.contains(&key(l)));
        let mut nearby = Nearby::new(block, self.size, self.soft);
        let mut stops = Vec::new();
        // Pass 1: exact v0.1.2 marks and judgement, so nothing v0.1.2 refuses can slip through.
        let first = own.iter().chain(&theirs).find_map(|l| {
            let (block, ends) = nearby.to(l);
            let drawn = Drawn {
                holds: &|p| block.holds_by(p, ends),
                guess: Some(&|p| block.guess(p, ends).0),
                marks: &|l, out| marks(block, l, out),
                thin: &|p| self.thin(block, p),
            };
            self.differs(&drawn, l, &mut stops)
        });
        if let Some(p) = first {
            return Err(wrong_at(p));
        }
        // Pass 2: where Pass 1 passed and the plan has shapes fixed steps can step over, recheck
        // with old marks AND exact crossings together using the same v0.1.2 judgement.
        if has_exact_shapes(block) {
            let second = own.iter().chain(&theirs).find_map(|l| {
                let (block, ends) = nearby.to(l);
                let drawn = Drawn {
                    holds: &|p| block.holds_by(p, ends),
                    guess: Some(&|p| block.guess(p, ends).0),
                    marks: &|l, out| {
                        marks(block, l, out);
                        exact_block_marks(block, l, out);
                    },
                    thin: &|p| self.thin(block, p),
                };
                self.differs(&drawn, l, &mut stops)
            });
            if let Some(p) = second {
                return Err(wrong_at(p));
            }
        }
        Ok(own.len() + theirs.len())
    }

    /// Whether a plan is the original along every line that passes through a prism, inside it.
    pub(super) fn right_within(&self, block: &Block, part: &Prism) -> bool {
        let (a, b) = part.outline.bounds();
        let (lo, hi) = (lift(part.axis, a, part.lo), lift(part.axis, b, part.hi));
        let through = |l: &&Line| l.passes(lo, hi);
        let Ok((own, _)) = self.own_lines() else {
            return false;
        };
        let mut theirs = Vec::new();
        self.prism_lines(part, &mut theirs);
        let i = part.axis.index();
        let mut nearby = Nearby::new(block, self.size, self.soft);
        let mut stops = Vec::new();
        let fails = |extra: bool, nearby: &mut Nearby, stops: &mut Vec<f64>| {
            own.iter().chain(&theirs).filter(through).any(|l| {
                let (block, ends) = nearby.to(l);
                let drawn = Drawn {
                    holds: &|p| {
                        let within = part.lo <= p[i] && p[i] <= part.hi;
                        let within = within && part.contains_uv(flatten(part.axis, p));
                        if within {
                            block.holds_by(p, ends)
                        } else {
                            None
                        }
                    },
                    guess: None,
                    marks: &|l, out| {
                        marks(block, l, out);
                        if extra {
                            exact_block_marks(block, l, out);
                        }
                        prism_marks(part, l, out);
                    },
                    thin: &|p| self.thin(block, p),
                };
                self.differs(&drawn, l, stops).is_some()
            })
        };
        if fails(false, &mut nearby, &mut stops) {
            return false;
        }
        !has_exact_shapes(block) || !fails(true, &mut nearby, &mut stops)
    }

    /// Whether the original is one bent tube.
    pub(crate) fn is_tube(&self, tube: &Tube) -> Result<(), String> {
        let mut lines = Vec::new();
        for p in tube.points(self.beside(f64::INFINITY)).iter().step_by(4) {
            for a in [Axis::X, Axis::Y, Axis::Z] {
                lines.extend(self.line(*p, direction(a)));
            }
        }
        let own = &self.own_lines()?.0;
        let pass1 = Drawn {
            holds: &|p| Some(tube.holds(p)),
            guess: None,
            marks: &|l, out| by_halves(l, (0., l.reach), 200, &|p| tube.holds(p), out),
            thin: &|_| THIN,
        };
        if let Some(p) = self.first_difference(&pass1, own.iter().chain(&lines)) {
            return Err(wrong_at(p));
        }
        let pass2 = Drawn {
            marks: &|l, out| {
                by_halves(l, (0., l.reach), 200, &|p| tube.holds(p), out);
                exact_tube_marks(tube, l, out);
            },
            ..pass1
        };
        match self.first_difference(&pass2, own.iter().chain(&lines)) {
            Some(p) => Err(wrong_at(p)),
            None => Ok(()),
        }
    }

    /// Whether the original is a plain part with grooves cut into it.
    /// Where a groove runs out at the surface, the two may differ by a `hair`: a file with
    /// free-form threads has only nearly the right shape there.
    pub(crate) fn is_threaded(
        &self,
        plain: &Checker,
        grooves: &[Groove],
        hair: f64,
    ) -> Result<usize, String> {
        let mut lines = Vec::new();
        for g in grooves {
            self.groove_lines(g, &mut lines);
        }
        let drawn = Drawn {
            holds: &|p| {
                if grooves.iter().any(|g| g.holds(p)) {
                    Some(false)
                } else {
                    plain.at(p)
                }
            },
            guess: None,
            marks: &|l, out| {
                out.extend(&plain.met(l).0);
                for g in grooves {
                    groove_marks(g, l, out);
                }
            },
            thin: &|p| {
                let on_wall = |g: &Groove| {
                    let mut at = g.sweeps.iter().flat_map(|s| g.unwound(s, p));
                    at.any(|q| g.outline.distance(q) < 2. * hair)
                };
                let at_surface = || {
                    (0..6).any(|k| {
                        let mut q = p;
                        q[k / 2] += if k % 2 == 0 { 2. * hair } else { -2. * hair };
                        plain.at(q) != plain.at(p)
                    })
                };
                if at_surface() && grooves.iter().any(on_wall) {
                    hair.max(THIN)
                } else {
                    THIN
                }
            },
        };
        let (own, seen) = self.own_lines()?;
        let mut more = Seen::new();
        lines.extend(&plain.own_lines()?.0);
        lines.retain(|l| is_new(l, &mut more) && !seen.contains(&key(l)));
        match self.first_difference(&drawn, own.iter().chain(&lines)) {
            Some(p) => Err(wrong_at(p)),
            None => Ok(own.len() + lines.len()),
        }
    }

    /// Lines along a groove's axis and square through it, beside every side of its profile. One
    /// along the axis goes through all the turns.
    fn groove_lines(&self, g: &Groove, out: &mut Vec<Line>) {
        for s in &g.sweeps {
            let centre = along(g.origin, g.out, s.aside);
            let wide = g.outline.bounds().1[0];
            let o = self.beside(
                g.outline
                    .pieces
                    .iter()
                    .map(Piece::length)
                    .fold(wide, f64::min),
            );
            let end = o / (std::f64::consts::TAU * wide);
            let mut turns: Vec<f64> = (0..8)
                .map(|k| (f64::from(k) + 0.4) / 8. * s.turns.min(1.))
                .collect();
            turns.extend([-end, end, s.turns - end, s.turns + end]);
            for p in &g.outline.pieces {
                for share in [0.1, 0.9] {
                    let (m, go) = (p.at(share), p.heading_at(share));
                    for o in [o, -o] {
                        let q = [m[0] - go[1] * o, m[1] + go[0] * o];
                        for t in &turns {
                            let at = g.wound(s, q, *t);
                            let d = sub(at, centre);
                            let level = along(centre, g.axis, dot(d, g.axis));
                            out.extend(self.line(at, g.axis));
                            out.extend(self.line(at, sub(at, level)));
                        }
                    }
                }
            }
        }
    }

    /// Whether the original is an outline turned about an axis.
    pub fn is_turned(&self, way: V3, origin: V3, profile: &Profile) -> Result<(), String> {
        let outline = section(profile);
        if outline.crosses_itself() {
            return Err("its outline touches itself".into());
        }
        if self.solid.checkable().is_err() {
            // The original can't be asked about points, and its outline is its own.
            return Ok(());
        }
        let (x, y) = square_to(way);
        let turned = Turned {
            adds: true,
            axis: Axis::Z,
            centre: [0.; 2],
            outline,
            voids: Vec::new(),
        };
        let local = |p: V3| {
            let d = sub(p, origin);
            [dot(d, x), dot(d, y), dot(d, way)]
        };
        let turn = |d: V3| [dot(d, x), dot(d, y), dot(d, way)];
        let own = &self.own_lines()?.0;
        let pass1 = Drawn {
            holds: &|p| Some(turned.holds(local(p))),
            guess: None,
            marks: &|l, out| {
                let l = Line {
                    from: local(l.from),
                    way: turn(l.way),
                    ..*l
                };
                turned_marks(&turned, &l, out);
            },
            thin: &|_| THIN,
        };
        if let Some(p) = self.first_difference(&pass1, own) {
            return Err(wrong_at(p));
        }
        if has_ring_arc(&turned) {
            let pass2 = Drawn {
                marks: &|l, out| {
                    let l = Line {
                        from: local(l.from),
                        way: turn(l.way),
                        ..*l
                    };
                    turned_marks(&turned, &l, out);
                    exact_turned_ring_marks(&turned, &l, out);
                },
                ..pass1
            };
            if let Some(p) = self.first_difference(&pass2, own) {
                return Err(wrong_at(p));
            }
        }
        Ok(())
    }

    /// Lines beside and across every face that a plan makes.
    fn plan_lines(&self, block: &Block) -> Vec<Line> {
        let mut out = Vec::new();
        for s in prisms(block) {
            self.prism_lines(s, &mut out);
        }
        for Skew { cut, .. } in &block.skews {
            let ends = |_| (0., cut.thickness);
            self.walls(&cut.outline, &ends, &|q, t| cut.place(q, t), &mut out);
        }
        for h in &block.holes {
            let (x, y) = square_to(h.into);
            let deep = h.depth.unwrap_or(self.size);
            let mut rings = vec![(h.diameter / 2., deep)];
            rings.extend(h.counterbore.map(|[d, t]| (d / 2., t)));
            rings.extend(
                h.countersink
                    .map(|[d, a]| (d / 2., (d - h.diameter) / 2. / (a / 2.).to_radians().tan())),
            );
            for a in &h.at {
                for &(r, deep) in &rings {
                    let o = self.beside(r.min(deep));
                    for k in 0..4 {
                        let (s, c) = (f64::from(k) * std::f64::consts::FRAC_PI_2 + 0.3).sin_cos();
                        let out_way = add(scale(x, c), scale(y, s));
                        for r in [r - o, r + o] {
                            out.extend(self.line(along(*a, out_way, r), h.into));
                        }
                        if k < 2 {
                            for t in [o, deep / 2., deep - o] {
                                out.extend(self.line(along(*a, h.into, t), out_way));
                            }
                        }
                    }
                }
            }
        }
        for t in &block.trims {
            let Trim::Flat {
                origin,
                out: up,
                x,
                half,
                ..
            } = t
            else {
                continue;
            };
            // Beside it both ways, and through it, over all of it.
            let y = cross(*up, *x);
            let o = self.beside(f64::INFINITY);
            for k in 0..24 {
                let share = (f64::from(k) + 0.5) / 12. - 1.;
                for (way, over, far) in [(*x, y, half[1]), (y, *x, half[0])] {
                    let p = along(*origin, over, share * far);
                    for side in [o, -o] {
                        out.extend(self.line(along(p, *up, side), way));
                    }
                }
                for j in 0..24 {
                    let across = ((f64::from(j) + 0.5) / 12. - 1.) * half[1];
                    let p = along(along(*origin, *x, share * half[0]), y, across);
                    out.extend(self.line(p, *up));
                }
            }
        }
        // The other shapes are few, and give their own points on either side of each surface.
        let step = self.beside(f64::INFINITY);
        let mut others = Vec::new();
        for l in block.lofts.iter().chain(&block.tapered) {
            self.loft_lines(l, &mut out);
        }
        for d in &block.drafted {
            self.drafted_lines(d, &mut out);
        }
        for m in &block.mouldings {
            for r in m.runs() {
                let to = |q: P2, t: f64| {
                    let p = add(scale(r.left, q[0]), scale(r.up, q[1]));
                    along(add(r.from, p), r.way, t)
                };
                let ends = |q: P2| (q[0] * r.turns[0], r.long - q[0] * r.turns[1]);
                self.walls(&m.section, &ends, &to, &mut out);
            }
        }
        others.extend(block.tubes.iter().map(|t| t.points(step)));
        others.extend(block.slants.iter().map(|s| s.points(step)));
        let trims = block.trims.iter();
        let trims = trims.filter(|t| !matches!(t, Trim::Flat { .. }));
        others.extend(trims.map(|t| t.points(block.lo, block.hi, step)));
        let turned = block.turned.iter().chain(&block.crowns);
        others.extend(turned.clone().map(|t| t.points(step)));
        for t in turned {
            self.turned_peaks(t, step, &mut out);
        }
        for t in &block.trims {
            if let Trim::Dome { axis, centre, .. } = t {
                self.over(*centre, direction(*axis), step, &mut out);
            }
        }
        for points in others {
            for p in points.iter().step_by((points.len() / 60).max(1)) {
                for a in [Axis::X, Axis::Y, Axis::Z] {
                    out.extend(self.line(*p, direction(a)));
                }
            }
        }
        self.close_pairs(block, &mut out);
        out
    }

    fn prism_lines(&self, s: &Prism, out: &mut Vec<Line>) {
        for l in std::iter::once(&s.outline).chain(&s.voids) {
            self.walls(l, &|_| (s.lo, s.hi), &|q, t| lift(s.axis, q, t), out);
        }
    }

    /// Lines beside and across the walls that an outline makes when it's carried along. `ends`
    /// says where it starts and stops at a place in the outline, and `to` puts it in space.
    fn walls(
        &self,
        l: &Loop,
        ends: &dyn Fn(P2) -> (f64, f64),
        to: &dyn Fn(P2, f64) -> V3,
        out: &mut Vec<Line>,
    ) {
        let origin = to([0.; 2], 0.);
        let axis = sub(to([0.; 2], 1.), origin);
        let flat = |d: P2| sub(to(d, 0.), origin);
        // A curve has many short lines, and a few of them will do.
        let curved = l.pieces.iter().filter(|q| q.curve != 0).count();
        for (k, q) in l.pieces.iter().enumerate() {
            if q.curve != 0 && k % (curved / 20).max(1) != 0 {
                continue;
            }
            let (lo, hi) = ends(q.at(0.5));
            let long = q.length();
            let across = q.radius().map_or(long, |r| long.min(r));
            let o = self.beside(across.min(hi - lo));
            let inset = (o / long).min(0.25);
            let mut shares = vec![(inset, true), (0.5, true), (1. - inset, true)];
            if q.curve != 0 {
                shares = vec![(0.5, true)];
            } else if let (Some(b), Some(r)) = (q.bow, q.radius()) {
                // Where it comes furthest along each axis.
                for d in [[1., 0.], [0., 1.], [-1., 0.], [0., -1.]] {
                    let p = [b.centre[0] + r * d[0], b.centre[1] + r * d[1]];
                    let start = [q.start[0] - b.centre[0], q.start[1] - b.centre[1]];
                    let turn = (start[0] * d[1] - start[1] * d[0])
                        .atan2(start[0] * d[0] + start[1] * d[1]);
                    let turn = if b.ccw { turn } else { -turn };
                    let share = turn.rem_euclid(std::f64::consts::TAU) / q.sweep().abs();
                    if share < 1. && dist(p, q.at(share)) < JOIN {
                        shares.push((share, false));
                    }
                }
            }
            for (share, full) in shares {
                let m = q.at(share);
                let (a, b) = (q.at(share - 1e-3), q.at(share + 1e-3));
                let l = dist(a, b).max(1e-12);
                let go: P2 = [(b[0] - a[0]) / l, (b[1] - a[1]) / l];
                let n: P2 = [-go[1], go[0]];
                let sides = [o, -o].map(|o| [m[0] + n[0] * o, m[1] + n[1] * o]);
                for p in sides {
                    out.extend(self.line(to(p, lo), axis));
                }
                if !full {
                    continue;
                }
                let (lo, hi) = ends(m);
                for t in [lo + o, (lo + hi) / 2., hi - o] {
                    out.extend(self.line(to(m, t), flat(n)));
                }
                if q.bow.is_none() && share == 0.5 {
                    for p in sides {
                        let (lo, hi) = ends(p);
                        for t in [lo - o, lo + o, (lo + hi) / 2., hi - o, hi + o] {
                            out.extend(self.line(to(p, t), flat(go)));
                        }
                    }
                }
            }
        }
    }

    /// Lines beside and across every side of a loft, and beside its two ends.
    fn loft_lines(&self, l: &Loft, out: &mut Vec<Line>) {
        for [a, b, c, d] in loft_sides(l) {
            // Its sides may lean and come to a point at either end.
            let at = |u: f64, v: f64| {
                let (p, q) = (along(a, sub(b, a), u), along(c, sub(d, c), u));
                along(p, sub(q, p), v)
            };
            let (go, up) = (sub(at(1., 0.5), at(0., 0.5)), sub(at(0.5, 1.), at(0.5, 0.)));
            let n = cross(go, up);
            let (long, high, big) = (norm(go), norm(up), norm(n));
            if long < JOIN || big < 1e-12 {
                continue;
            }
            let n = scale(n, 1. / big);
            let o = self.beside(long.min(high));
            let (i, j) = ((o / long).min(0.25), (o / high).min(0.25));
            for (u, v) in [(0.5, 0.5), (i, 0.5), (1. - i, 0.5), (0.5, j), (0.5, 1. - j)] {
                out.extend(self.line(at(u, v), n));
                for o in [o, -o] {
                    out.extend(self.line(along(at(u, v), n, o), go));
                    out.extend(self.line(along(at(u, v), n, o), up));
                }
            }
            // Under and over each end, and through it.
            let axis = direction(l.axis);
            let inward = cross(axis, go);
            let inward = scale(inward, 1. / norm(inward).max(1e-12));
            for (p, q) in [(a, b), (c, d)] {
                if norm(sub(q, p)) < JOIN {
                    continue;
                }
                let m = along(p, sub(q, p), 0.5);
                out.extend(self.line(along(m, inward, o), axis));
                out.extend(self.line(along(m, inward, -o), axis));
                for o in [o, -o] {
                    out.extend(self.line(along(m, axis, o), inward));
                }
            }
        }
    }

    /// Lines beside and across the walls of a drafted feature, its round or chamfer, and both ends.
    fn drafted_lines(&self, d: &Drafted, out: &mut Vec<Line>) {
        let foot = d.foot();
        let o = self.beside(foot);
        let mut heights = vec![o, foot / 2., foot - o];
        if d.edged() {
            let edge = d.height - foot;
            let o = self.beside(edge);
            heights.extend([foot + o, foot + edge / 2., d.height - o]);
        }
        for (from, t) in heights.into_iter().map(|t| (d.inset(t), t)) {
            for p in d.moved_in(from) {
                let long = p.length();
                let o = self.beside(long.min(foot)).min(self.beside(foot));
                let i = (o / long.max(1e-12)).min(0.25);
                for share in [i, 0.5, 1. - i] {
                    let (m, go) = (p.at(share), p.heading_at(share));
                    let left = |by: f64| [m[0] - go[1] * by, m[1] + go[0] * by];
                    // The way up the wall, and out of it.
                    let step = 1e-4 * d.height;
                    let more = (d.inset(t + step) - d.inset(t - step)) / (2. * step);
                    let at = d.place(m, t);
                    let up = sub(d.place(left(more), t + 1.), at);
                    let go = sub(d.place([m[0] + go[0], m[1] + go[1]], t), at);
                    let n = cross(go, up);
                    let n = scale(n, 1. / norm(n));
                    out.extend(self.line(at, n));
                    for o in [o, -o] {
                        out.extend(self.line(along(at, n, o), go));
                        out.extend(self.line(along(at, n, o), up));
                    }
                }
            }
        }
        if let Some(r) = d.rolled {
            self.rolled_lines(d, r, out);
        }
        // Under and over each end, right across it, and through it beside its outline.
        for t in [0., d.height] {
            for p in d.moved_in(d.inset(t)) {
                let (m, go) = (p.at(0.5), p.heading_at(0.5));
                let o = self.beside(p.length().min(foot));
                let left = |by: f64| [m[0] - go[1] * by, m[1] + go[0] * by];
                for side in [o, -o] {
                    let q = d.place(m, t + side);
                    out.extend(self.line(q, sub(d.place(left(1.), t + side), q)));
                    let q = d.place(left(o), t + side);
                    let ahead = [left(o)[0] + go[0], left(o)[1] + go[1]];
                    out.extend(self.line(q, sub(d.place(ahead, t + side), q)));
                    out.extend(self.line(d.place(left(side), t), direction(d.axis)));
                }
            }
        }
    }

    /// Lines beside and across the edges between a drafted feature's walls, and through the balls
    /// at its narrow end.
    fn rolled_lines(&self, d: &Drafted, r: f64, out: &mut Vec<Line>) {
        let top = d.height - d.round.unwrap_or(0.);
        let ends = d.balls(r, 0.).into_iter().zip(d.balls(r, top));
        let sides = d.outline.pieces.iter();
        let nexts = d.outline.pieces.iter().cycle().skip(1);
        for ((foot, tip), (a, b)) in ends.zip(sides.zip(nexts)) {
            let go = scale(sub(tip, foot), 1. / norm(sub(tip, foot)));
            // Out of each wall, square to the edge between them.
            let outward = |p: &Piece| {
                let h = p.heading(false);
                let n = sub(d.place([h[1], -h[0]], d.slope), d.place([0., 0.], 0.));
                scale(n, 1. / norm(n))
            };
            let (m, n) = (outward(a), outward(b));
            let ways = [0.1, 0.5, 0.9].map(|s| {
                let n = add(scale(m, 1. - s), scale(n, s));
                scale(n, 1. / norm(n))
            });
            let o = self.beside(top.min(r));
            for n in ways {
                for share in [0.02, 0.5, 0.98] {
                    let at = along(add(foot, scale(sub(tip, foot), share)), n, r);
                    out.extend(self.line(at, n));
                    out.extend(self.line(at, cross(go, n)));
                    for o in [o, -o] {
                        out.extend(self.line(along(at, n, o), cross(go, n)));
                    }
                }
                for o in [o, -o] {
                    out.extend(self.line(along(foot, n, r + o), go));
                }
                if d.round.is_some() {
                    let up = sub(d.place([0., 0.], 1.), d.place([0., 0.], 0.));
                    for more in [0.3, 1., 3.] {
                        let n = add(n, scale(up, more));
                        out.extend(self.line(tip, scale(n, 1. / norm(n))));
                    }
                }
            }
        }
    }

    /// Lines along a turned shape's axis, and through where its rounds reach furthest.
    fn turned_peaks(&self, t: &Turned, step: f64, out: &mut Vec<Line>) {
        let axis = direction(t.axis);
        let (x, y) = square_to(axis);
        self.over(
            lift(t.axis, t.centre, t.outline.bounds().1[1]),
            axis,
            step,
            out,
        );
        let loops = std::iter::once(&t.outline).chain(&t.voids);
        for q in loops.flat_map(|l| &l.pieces) {
            let (Some(b), Some(r)) = (q.bow, q.radius()) else {
                continue;
            };
            let on = |p: P2| p[0] > JOIN && q.distance(p).0 < JOIN;
            for (d, up) in [
                ([0., r], true),
                ([0., -r], true),
                ([r, 0.], false),
                ([-r, 0.], false),
            ] {
                let p = [b.centre[0] + d[0], b.centre[1] + d[1]];
                if !on(p) {
                    continue;
                }
                for k in 0..4 {
                    let (s, c) = (f64::from(k) * std::f64::consts::FRAC_PI_2 + 0.1).sin_cos();
                    let way = add(scale(x, c), scale(y, s));
                    let at = along(lift(t.axis, t.centre, p[1]), way, p[0]);
                    out.extend(self.line(at, if up { axis } else { way }));
                }
            }
        }
    }

    /// Lines through the gaps between two surfaces of the plan, or one of each, that are
    /// parallel or nearly touch, since lines beside either one may miss them.
    fn close_pairs(&self, block: &Block, out: &mut Vec<Line>) {
        let wide = 4. * self.beside(f64::INFINITY);
        let own = self.solid.asked.patches.get_or_init(|| {
            let part = &self.solid.part;
            (0..part.faces.len())
                .filter_map(|f| {
                    let b = part.face_bounds(f);
                    let (round, at, way) = match &part.faces[f].surface {
                        Surface::Plane { frame } => (None, frame.origin, frame.z),
                        Surface::Cylinder { frame, radius } => {
                            (Some(*radius), frame.origin, frame.z)
                        }
                        _ => return None,
                    };
                    Some(Patch {
                        round,
                        at,
                        way,
                        lo: b.min,
                        hi: b.max,
                    })
                })
                .collect()
        });
        // In order along the part's longest side, so that only neighbours are compared.
        let mut all: Vec<(bool, Patch)> = patches(block, self.size)
            .into_iter()
            .map(|p| (true, p))
            .chain(own.iter().map(|p| (false, *p)))
            .collect();
        let long = |k: &usize| self.solid.hi[*k] - self.solid.lo[*k];
        let i = (0..3)
            .max_by(|a, b| long(a).total_cmp(&long(b)))
            .unwrap_or(0);
        all.sort_by(|a, b| a.1.lo[i].total_cmp(&b.1.lo[i]));
        for (k, (mine, a)) in all.iter().enumerate() {
            let next = all[k + 1..].iter();
            for (also, b) in next.take_while(|(_, b)| b.lo[i] <= a.hi[i] + wide) {
                let apart = |k: usize| a.lo[k] > b.hi[k] + wide || b.lo[k] > a.hi[k] + wide;
                if (*mine || *also) && !(0..3).any(apart) {
                    self.gap(a, b, wide, out);
                }
            }
        }
    }

    fn gap(&self, a: &Patch, b: &Patch, wide: f64, out: &mut Vec<Line>) {
        let near = |g: f64| g.abs() > THIN && g.abs() < wide;
        let middle: V3 =
            std::array::from_fn(|k| (a.lo[k].max(b.lo[k]) + a.hi[k].min(b.hi[k])) / 2.);
        let mut add_ways = |p: V3, ways: &[V3]| {
            for w in ways {
                out.extend(self.line(p, *w));
            }
        };
        match (a.round, b.round) {
            (None, None) => {
                if norm(cross(a.way, b.way)) < 1e-3 && near(dot(sub(a.at, b.at), a.way)) {
                    add_ways(middle, &[a.way]);
                }
            }
            (Some(_), None) | (None, Some(_)) => {
                let (c, f) = if a.round.is_some() { (a, b) } else { (b, a) };
                let r = c.round.unwrap_or(0.);
                if dot(c.way, f.way).abs() > 1e-3 {
                    return;
                }
                let away = dot(sub(f.at, c.at), f.way);
                let g = away.abs() - r;
                if near(g) {
                    let foot = along(c.at, c.way, dot(sub(middle, c.at), c.way));
                    let p = along(foot, f.way, away.signum() * (r + g / 2.));
                    add_ways(p, &[f.way, c.way, cross(c.way, f.way)]);
                }
            }
            (Some(r), Some(s)) => {
                let d = sub(b.at, a.at);
                let n = cross(a.way, b.way);
                let foot = along(a.at, a.way, dot(sub(middle, a.at), a.way));
                if norm(n) < 1e-3 {
                    let off = sub(d, scale(a.way, dot(d, a.way)));
                    let far = norm(off);
                    let (x, y) = square_to(a.way);
                    if far < wide {
                        if near(r - s) || far > THIN {
                            for k in 0..8 {
                                let t = f64::from(k) * std::f64::consts::FRAC_PI_4 + 0.1;
                                let out_way = add(scale(x, t.cos()), scale(y, t.sin()));
                                add_ways(foot, &[out_way]);
                                let mid = along(foot, out_way, (r + s) / 2.);
                                add_ways(mid, &[a.way]);
                            }
                        }
                        return;
                    }
                    let to = scale(off, 1. / far);
                    // Side by side, or one inside the other.
                    for (g, at) in [
                        (far - r - s, r + (far - r - s) / 2.),
                        (far + s - r, r + (far + s - r) / 2.),
                        (far + r - s, -r - (s - far - r) / 2.),
                    ] {
                        if near(g) {
                            add_ways(along(foot, to, at), &[to, a.way, cross(a.way, to)]);
                        }
                    }
                } else {
                    let n = scale(n, 1. / norm(n));
                    let far = dot(d, n);
                    // Where the two axes come closest.
                    let w = cross(b.way, n);
                    let foot = along(a.at, a.way, dot(d, w) / dot(a.way, w));
                    for side in [1., -1.] {
                        for g in [far * side - r - s, far * side + s - r] {
                            if near(g) {
                                let p = along(foot, n, side * (r + g / 2.));
                                add_ways(p, &[n, a.way, b.way]);
                            }
                        }
                    }
                }
            }
        }
    }
}

/// All the prisms of a plan, with those that put back what a leaning cut takes too much of.
fn prisms(block: &Block) -> impl Iterator<Item = &Prism> {
    let walls = block.skews.iter().flat_map(|s| &s.walls);
    block.solids.iter().chain(&block.cuts).chain(walls)
}

fn wrong_at(p: V3) -> String {
    format!(
        "the plan is wrong beside a small face, at [{:.4}, {:.4}, {:.4}]",
        p[0], p[1], p[2]
    )
}

/// An outline beside the axis as a closed section, by distance from the axis and height.
fn section(profile: &Profile) -> Loop {
    let swap = |p: P2| [p[1].max(0.), p[0]];
    let mut pieces: Vec<Piece> = profile
        .segments
        .iter()
        .map(|s| Piece {
            bow: match s.shape {
                Shape::Arc { centre, sweep } => Some(Bow {
                    centre: [centre[1], centre[0]],
                    ccw: sweep < 0.,
                }),
                _ => None,
            },
            ..Piece::line(swap(s.start), swap(s.end))
        })
        .collect();
    if let (Some(a), Some(b)) = (pieces.first().copied(), pieces.last().copied())
        && dist(a.start, b.end) > JOIN
    {
        pieces.push(Piece::line(b.end, a.start));
    }
    Loop { pieces }
}

/// The corners of each side of a loft: two at its low end, then two at its high end.
fn loft_sides(l: &Loft) -> impl Iterator<Item = [V3; 4]> {
    let n = l.bottom.len().min(l.top.len());
    (0..n).map(move |k| {
        let next = (k + 1) % n;
        [
            lift(l.axis, l.bottom[k], l.lo),
            lift(l.axis, l.bottom[next], l.lo),
            lift(l.axis, l.top[k], l.hi),
            lift(l.axis, l.top[next], l.hi),
        ]
    })
}

/// Whether a point is as near as this to a short line that stands for part of a curve, or to
/// what an edge treatment takes beside one.
fn near_curve(block: &Block, p: V3, by: f64) -> bool {
    let close = |axis: Axis, pieces: &[Piece], by: f64| {
        let q = flatten(axis, p);
        let mut curves = pieces.iter().filter(|c| c.curve != 0);
        curves.any(|c| c.distance(q).0 < by)
    };
    let prisms = block.solids.iter().chain(&block.cuts);
    let mut walls = prisms.flat_map(|s| {
        let loops = std::iter::once(&s.outline).chain(&s.voids);
        loops.map(|l| (s.axis, l))
    });
    let mut trims = block.trims.iter().filter_map(|t| match t {
        Trim::Outline { axis, outline } => Some((*axis, outline)),
        _ => None,
    });
    walls.any(|(axis, l)| close(axis, &l.pieces, by))
        || trims.any(|(axis, l)| close(axis, &l.pieces, by))
        || block.edges.iter().chain(&block.cut_edges).any(|e| {
            let mut runs = e.runs.iter();
            runs.any(|r| close(r.axis, &r.pieces, by + e.across))
        })
}

/// The box round some points.
fn box_of(points: &[V3]) -> (V3, V3) {
    (
        std::array::from_fn(|k| points.iter().map(|p| p[k]).fold(f64::INFINITY, f64::min)),
        std::array::from_fn(|k| {
            points
                .iter()
                .map(|p| p[k])
                .fold(f64::NEG_INFINITY, f64::max)
        }),
    )
}

fn patches(block: &Block, size: f64) -> Vec<Patch> {
    let mut out = Vec::new();
    let around = |round: Option<f64>, at: V3, way: V3, corners: &[V3]| Patch {
        round,
        at,
        way,
        lo: std::array::from_fn(|k| corners.iter().map(|c| c[k]).fold(f64::MAX, f64::min)),
        hi: std::array::from_fn(|k| corners.iter().map(|c| c[k]).fold(f64::MIN, f64::max)),
    };
    for Skew { cut, .. } in &block.skews {
        let box_of = |l: &Loop, t: [f64; 2]| {
            let (a, b) = l.bounds();
            let flat = [a, b, [a[0], b[1]], [b[0], a[1]]];
            let all = t.into_iter().flat_map(|t| flat.map(|q| cut.place(q, t)));
            all.collect::<Vec<V3>>()
        };
        for t in [0., cut.thickness] {
            let at = cut.place([0., 0.], t);
            out.push(around(None, at, cut.out, &box_of(&cut.outline, [t, t])));
        }
        for q in cut.outline.pieces.iter().filter(|q| q.curve == 0) {
            let corners = box_of(&Loop { pieces: vec![*q] }, [0., cut.thickness]);
            out.push(match (q.bow, q.radius()) {
                (Some(c), Some(r)) => around(Some(r), cut.place(c.centre, 0.), cut.out, &corners),
                _ => {
                    let l = dist(q.start, q.end).max(1e-12);
                    let n = [-(q.end[1] - q.start[1]) / l, (q.end[0] - q.start[0]) / l];
                    let at = cut.place(q.start, 0.);
                    around(None, at, sub(cut.place(n, 0.), cut.origin), &corners)
                }
            });
        }
    }
    for t in &block.trims {
        if let Trim::Flat {
            origin,
            out: up,
            x,
            half,
            ..
        } = t
        {
            let y = cross(*up, *x);
            let corners = [(1., 1.), (1., -1.), (-1., 1.), (-1., -1.)]
                .map(|(i, j)| along(along(*origin, *x, i * half[0]), y, j * half[1]));
            out.push(around(None, *origin, *up, &corners));
        }
    }
    for s in prisms(block) {
        let (a, b) = s.outline.bounds();
        for t in [s.lo, s.hi] {
            out.push(Patch {
                round: None,
                at: lift(s.axis, a, t),
                way: direction(s.axis),
                lo: lift(s.axis, a, t),
                hi: lift(s.axis, b, t),
            });
        }
        let pieces = s.outline.pieces.iter();
        for q in pieces.chain(s.voids.iter().flat_map(|v| &v.pieces)) {
            if q.curve != 0 {
                continue;
            }
            let (a, b) = Loop { pieces: vec![*q] }.bounds();
            let (lo, hi) = (lift(s.axis, a, s.lo), lift(s.axis, b, s.hi));
            out.push(match (q.bow, q.radius()) {
                (Some(c), Some(r)) => Patch {
                    round: Some(r),
                    at: lift(s.axis, c.centre, s.lo),
                    way: direction(s.axis),
                    lo,
                    hi,
                },
                _ => {
                    let l = dist(q.start, q.end).max(1e-12);
                    let n = [-(q.end[1] - q.start[1]) / l, (q.end[0] - q.start[0]) / l];
                    Patch {
                        round: None,
                        at: lift(s.axis, q.start, s.lo),
                        way: lift(s.axis, n, 0.),
                        lo,
                        hi,
                    }
                }
            });
        }
    }
    for l in block.lofts.iter().chain(&block.tapered) {
        for side in loft_sides(l) {
            let [a, b, c, d] = side;
            let n = cross(add(sub(b, a), sub(d, c)), sub(c, a));
            let long = norm(n);
            if long > 1e-12 {
                let (lo, hi) = box_of(&side);
                out.push(Patch {
                    round: None,
                    at: a,
                    way: scale(n, 1. / long),
                    lo,
                    hi,
                });
            }
        }
    }
    for d in &block.drafted {
        let sides = [0., d.foot()].map(|t| (d.moved_in(d.inset(t)), t));
        for t in [0., d.height] {
            let ends = d.moved_in(d.inset(t));
            let corners: Vec<V3> = ends
                .iter()
                .flat_map(|p| [0., 0.25, 0.5, 0.75].map(|s| d.place(p.at(s), t)))
                .collect();
            out.extend(
                corners
                    .first()
                    .map(|at| around(None, *at, direction(d.axis), &corners)),
            );
        }
        for (a, b) in sides[0].0.iter().zip(&sides[1].0) {
            if a.bow.is_some() {
                continue;
            }
            let [p, q] = [a.start, a.end].map(|p| d.place(p, sides[0].1));
            let [r, s] = [b.start, b.end].map(|p| d.place(p, sides[1].1));
            let n = cross(sub(q, p), sub(r, p));
            if norm(n) > 1e-12 {
                out.push(around(None, p, scale(n, 1. / norm(n)), &[p, q, r, s]));
            }
        }
    }
    for m in &block.mouldings {
        for r in m.runs() {
            let to = |q: P2, t: f64| {
                let p = add(scale(r.left, q[0]), scale(r.up, q[1]));
                along(add(r.from, p), r.way, t)
            };
            for q in m.section.pieces.iter().filter(|q| q.curve == 0) {
                let (a, b) = Loop { pieces: vec![*q] }.bounds();
                let ends = |q: P2| (q[0] * r.turns[0], r.long - q[0] * r.turns[1]);
                let corners = [a, [a[0], b[1]], [b[0], a[1]], b].map(|c| {
                    let (lo, hi) = ends(c);
                    [to(c, lo), to(c, hi)]
                });
                let (lo, hi) = box_of(corners.as_flattened());
                let l = dist(q.start, q.end).max(1e-12);
                let n = [-(q.end[1] - q.start[1]) / l, (q.end[0] - q.start[0]) / l];
                let (round, at, way) = match (q.bow, q.radius()) {
                    (Some(c), Some(r2)) => (Some(r2), to(c.centre, 0.), r.way),
                    _ => (None, to(q.start, 0.), sub(to(n, 0.), to([0.; 2], 0.))),
                };
                out.push(Patch {
                    round,
                    at,
                    way,
                    lo,
                    hi,
                });
            }
        }
    }
    for h in &block.holes {
        for a in &h.at {
            let end = along(*a, h.into, h.depth.unwrap_or(size));
            let r = h.diameter / 2.;
            out.push(Patch {
                round: Some(r),
                at: *a,
                way: h.into,
                lo: std::array::from_fn(|k| a[k].min(end[k]) - r),
                hi: std::array::from_fn(|k| a[k].max(end[k]) + r),
            });
        }
    }
    out
}

/// Where along a line the plan may change. It may give places where nothing does.
pub(super) fn marks(block: &Block, l: &Line, out: &mut Vec<f64>) {
    for s in prisms(block) {
        prism_marks(s, l, out);
    }
    for h in &block.holes {
        for a in &h.at {
            let deep = h.depth.unwrap_or(f64::INFINITY);
            cone(l, *a, h.into, h.diameter / 2., 0., out);
            let mut stops = vec![0., deep];
            if let Some([d, t]) = h.counterbore {
                cone(l, *a, h.into, d / 2., 0., out);
                stops.push(t);
            }
            if let Some([d, a2]) = h.countersink {
                cone(l, *a, h.into, d / 2., -(a2 / 2.).to_radians().tan(), out);
            }
            if let Some(p) = h.point {
                let k = (p / 2.).to_radians().tan();
                cone(l, *a, h.into, h.diameter / 2. + deep * k, -k, out);
            }
            let (t, w) = (dot(sub(l.from, *a), h.into), dot(l.way, h.into));
            for s in stops {
                level(t, w, s, out);
            }
        }
    }
    let skews = block.skews.iter().map(|s| &s.cut);
    for s in block.slants.iter().chain(skews) {
        let y = cross(s.out, s.x);
        let v = [dot(l.way, s.x), dot(l.way, y)];
        wall_marks(&s.outline, s.flat(l.from), v, out);
        let (t, w) = (dot(sub(l.from, s.origin), s.out), dot(l.way, s.out));
        level(t, w, 0., out);
        level(t, w, s.thickness, out);
    }
    for f in block.lofts.iter().chain(&block.tapered) {
        let (t, w) = (l.from[f.axis.index()], l.way[f.axis.index()]);
        level(t, w, f.lo, out);
        level(t, w, f.hi, out);
        for [a, b, c, d] in loft_sides(f) {
            // Either end may come to a point.
            let m = cross(add(sub(b, a), sub(d, c)), sub(c, a));
            level(dot(sub(l.from, a), m), dot(l.way, m), 0., out);
        }
    }
    for r in block.mouldings.iter().flat_map(|m| {
        let runs = m.runs().into_iter();
        runs.map(move |r| (&m.section, r))
    }) {
        let (section, r) = r;
        let d = sub(l.from, r.from);
        let [q, v] = [d, l.way].map(|d| [dot(d, r.left), dot(d, r.up)]);
        wall_marks(section, q, v, out);
        // The mitres, or square ends.
        let (t, w) = (dot(d, r.way), dot(l.way, r.way));
        level(t - q[0] * r.turns[0], w - v[0] * r.turns[0], 0., out);
        level(t + q[0] * r.turns[1], w + v[0] * r.turns[1], r.long, out);
    }
    for d in &block.drafted {
        drafted_marks(d, l, out);
    }
    for t in block.turned.iter().chain(&block.crowns) {
        turned_marks(t, l, out);
    }
    for t in &block.trims {
        match t {
            Trim::Cylinder {
                axis,
                centre,
                diameter,
            } => {
                let at = lift(*axis, *centre, 0.);
                cone(l, at, direction(*axis), diameter / 2., 0., out);
            }
            Trim::Dome {
                axis,
                centre,
                radius,
                ..
            } => {
                ball(l, *centre, *radius, out);
                cone(l, *centre, direction(*axis), *radius, 0., out);
                let i = axis.index();
                level(l.from[i], l.way[i], centre[i], out);
            }
            Trim::Flat {
                origin, out: up, ..
            } => {
                level(dot(sub(l.from, *origin), *up), dot(l.way, *up), 0., out);
            }
            Trim::Outline { axis, outline } => {
                let (q, v) = (flatten(*axis, l.from), flatten(*axis, l.way));
                wall_marks(outline, q, v, out);
            }
        }
    }
    for e in block.edges.iter().chain(&block.cut_edges) {
        for r in &e.runs {
            edge_marks(e, r, l, out);
        }
    }
    if !block.tubes.is_empty() || block.rounded.is_some() {
        by_halves(l, (0., l.reach), 200, &|p| block.stock_holds(p), out);
    }
}

fn prism_marks(s: &Prism, l: &Line, out: &mut Vec<f64>) {
    let (q, v) = (flatten(s.axis, l.from), flatten(s.axis, l.way));
    let (t, w) = (l.from[s.axis.index()], l.way[s.axis.index()]);
    level(t, w, s.lo, out);
    level(t, w, s.hi, out);
    for o in std::iter::once(&s.outline).chain(&s.voids) {
        wall_marks(o, q, v, out);
    }
}

/// Where a coordinate that starts at `t` and grows by `w` reaches a level.
fn level(t: f64, w: f64, to: f64, out: &mut Vec<f64>) {
    if w.abs() > 1e-12 && to.is_finite() {
        out.push((to - t) / w);
    }
}

/// Both roots of `a s² + 2 b s + c`.
fn roots(a: f64, b: f64, c: f64, out: &mut Vec<f64>) {
    if a.abs() < 1e-14 {
        if b.abs() > 1e-14 {
            out.push(-c / (2. * b));
        }
        return;
    }
    let d = b * b - a * c;
    if d >= 0. {
        let q = -(b + d.sqrt().copysign(b));
        out.push(q / a);
        if q != 0. {
            out.push(c / q);
        }
    }
}

/// A cone or a cylinder: its radius at a point on its axis, and how much that grows by.
fn cone(l: &Line, at: V3, way: V3, radius: f64, grows: f64, out: &mut Vec<f64>) {
    let d = sub(l.from, at);
    let (t, w) = (dot(d, way), dot(l.way, way));
    let (p, v) = (sub(d, scale(way, t)), sub(l.way, scale(way, w)));
    let r = radius + grows * t;
    let g = grows * w;
    roots(dot(v, v) - g * g, dot(p, v) - r * g, dot(p, p) - r * r, out);
}

fn ball(l: &Line, centre: V3, radius: f64, out: &mut Vec<f64>) {
    let d = sub(l.from, centre);
    roots(1., dot(d, l.way), dot(d, d) - radius * radius, out);
}

/// Where a line, seen along an outline's own axis, crosses it.
fn wall_marks(o: &Loop, q: P2, v: P2, out: &mut Vec<f64>) {
    let fast = v[0] * v[0] + v[1] * v[1];
    if fast < 1e-20 {
        return;
    }
    for p in &o.pieces {
        piece_marks(p, q, v, fast, out);
    }
}

fn piece_marks(p: &Piece, q: P2, v: P2, fast: f64, out: &mut Vec<f64>) {
    if let (Some(b), Some(r)) = (p.bow, p.radius()) {
        let d = [q[0] - b.centre[0], q[1] - b.centre[1]];
        let c = d[0] * d[0] + d[1] * d[1] - r * r;
        roots(fast, d[0] * v[0] + d[1] * v[1], c, out);
        return;
    }
    let side = |c: P2| v[0] * (c[1] - q[1]) - v[1] * (c[0] - q[0]);
    let (a, b) = (side(p.start), side(p.end));
    // A little beyond its ends too, since two pieces may not quite meet.
    let slack = JOIN * fast.sqrt();
    if a.min(b) > slack || a.max(b) < -slack || a == b {
        return;
    }
    let at = |i: usize| p.start[i] + (p.end[i] - p.start[i]) * a / (a - b) - q[i];
    out.push((at(0) * v[0] + at(1) * v[1]) / fast);
}

/// Where a line crosses the ends of a drafted feature, its walls, and the round or chamfer at the
/// narrow end. A wall is marked where it would go on, too, as it does at an inward corner.
fn drafted_marks(d: &Drafted, l: &Line, out: &mut Vec<f64>) {
    let t = d.along(l.from);
    let w = d.along(along(l.from, l.way, 1.)) - t;
    let foot = d.foot();
    for to in [0., foot, d.height] {
        level(t, w, to, out);
    }
    // How far in the wall is at the wide end, and how much more for each mm.
    let mut leans = vec![(0., d.slope)];
    if d.bevel.is_some() {
        let more = (d.inset(d.height) - d.inset(foot)) / (d.height - foot);
        leans.push((d.inset(foot) - more * foot, more));
    }
    // The middle of the round: how far in, and how far from the wide end.
    let round = d.round.map(|r| {
        let middle = d.height - r;
        (d.slope * middle + r * d.slope.hypot(1.), middle, r)
    });
    if let Some(r) = d.rolled {
        let top = d.height - d.round.unwrap_or(0.);
        for (a, b) in d.balls(r, 0.).into_iter().zip(d.balls(r, top)) {
            let way = sub(b, a);
            cone(l, a, scale(way, 1. / norm(way)), r, 0., out);
            if d.round.is_some() {
                ball(l, b, r, out);
            }
        }
    }
    let (q, v) = (flatten(d.axis, l.from), flatten(d.axis, l.way));
    let up = sub(d.place([0.; 2], 1.), d.place([0.; 2], 0.));
    for p in &d.outline.pieces {
        if let (Some(b), Some(own)) = (p.bow, p.radius()) {
            let inward = if b.ccw { -1. } else { 1. };
            for (from, more) in &leans {
                let (r, grows) = (own + inward * from, inward * more);
                cone(l, d.place(b.centre, 0.), up, r, grows, out);
            }
            if let Some((aside, middle, r)) = round {
                ring_marks(
                    l,
                    d.place(b.centre, middle),
                    up,
                    own + inward * aside,
                    r,
                    out,
                );
            }
            continue;
        }
        // How far to the left of the side the line starts, and how fast it goes that way.
        let h = p.heading(false);
        let far = h[0] * (q[1] - p.start[1]) - h[1] * (q[0] - p.start[0]);
        let fast = h[0] * v[1] - h[1] * v[0];
        for (from, more) in &leans {
            level(far - more * t, fast - more * w, *from, out);
        }
        if let Some((aside, middle, r)) = round {
            let (a, b) = (far - aside, t - middle);
            let c = a * a + b * b - r * r;
            roots(fast * fast + w * w, a * fast + b * w, c, out);
        }
    }
}

/// Where a line crosses a groove that winds about an axis. They are exact where the line runs along
/// that axis or through it, and looked for in steps on any other.
fn groove_marks(g: &Groove, l: &Line, out: &mut Vec<f64>) {
    let side = cross(g.axis, g.out);
    let w = dot(l.way, g.axis);
    let v = sub(l.way, scale(g.axis, w));
    let fast = norm(v);
    for s in &g.sweeps {
        let centre = along(g.origin, g.out, s.aside);
        let d = sub(l.from, centre);
        // Both of its ends, which are flat.
        for t in [0., s.turns] {
            let turn = if g.left == s.onward { -t } else { t } * std::f64::consts::TAU;
            let n = add(scale(side, turn.cos()), scale(g.out, -turn.sin()));
            level(dot(d, n), dot(l.way, n), 0., out);
        }
        let high = dot(d, g.axis);
        if fast < 1e-9 {
            for [r, z] in g.unwound(s, l.from) {
                wall_marks(&g.outline, [r, z], [0., w], out);
            }
            continue;
        }
        // Where it comes nearest to the axis.
        let near = -dot(d, v) / (fast * fast);
        let foot = along(sub(d, scale(g.axis, high)), v, near);
        if norm(foot) > 1e-7 {
            let far = g.outline.bounds().1[0] + 2. * s.aside.abs();
            if norm(foot) < far {
                let half = (far * far - dot(foot, foot)).sqrt() / fast;
                by_halves(l, (near - half, near + half), 400, &|p| g.holds(p), out);
            }
            continue;
        }
        // On either side of the axis it keeps to one angle.
        for way in [1., -1.] {
            let from = along(l.from, l.way, near + way / fast);
            for [_, z] in g.unwound(s, from) {
                // Back to where the line starts, on the profile.
                let q = [s.aside - way * fast * near, z - w * (near + way / fast)];
                wall_marks(&g.outline, q, [way * fast, w], out);
            }
        }
    }
}

/// A ring: where its middle is, the way of its axis, and its two radii.
fn ring_marks(l: &Line, centre: V3, way: V3, major: f64, minor: f64, out: &mut Vec<f64>) {
    // It lies inside a ball.
    let mut reach = Vec::new();
    ball(l, centre, major.abs() + minor, &mut reach);
    if let [a, c] = reach[..] {
        let side = |p: V3| {
            let d = sub(p, centre);
            let t = dot(d, way);
            (norm(sub(d, scale(way, t))) - major).hypot(t) < minor
        };
        by_halves(l, (a.min(c), a.max(c)), 48, &side, out);
    }
}

fn turned_marks(t: &Turned, l: &Line, out: &mut Vec<f64>) {
    let way = direction(t.axis);
    let (from, w) = (l.from[t.axis.index()], l.way[t.axis.index()]);
    for p in t
        .outline
        .pieces
        .iter()
        .chain(t.voids.iter().flat_map(|v| &v.pieces))
    {
        level(from, w, p.start[1], out);
        if let (Some(b), Some(r)) = (p.bow, p.radius()) {
            let centre = lift(t.axis, t.centre, b.centre[1]);
            if b.centre[0].abs() < 1e-9 {
                ball(l, centre, r, out);
                continue;
            }
            ring_marks(l, centre, way, b.centre[0], r, out);
        } else if (p.end[1] - p.start[1]).abs() > 1e-9 {
            let grows = (p.end[0] - p.start[0]) / (p.end[1] - p.start[1]);
            let at = lift(t.axis, t.centre, p.start[1]);
            cone(l, at, way, p.start[0], grows, out);
        }
    }
}

/// Where a treated edge begins and ends. Its slope or round is found by halving.
fn edge_marks(e: &Edges, r: &Run, l: &Line, out: &mut Vec<f64>) {
    let i = r.axis.index();
    let (t, w) = (l.from[i], l.way[i]);
    let into = if r.up == e.convex { -1. } else { 1. };
    let far = r.height + into * e.along;
    level(t, w, r.height, out);
    level(t, w, far, out);
    let (q, v) = (flatten(r.axis, l.from), flatten(r.axis, l.way));
    // How far the treatment reaches across the cap at a depth, and the reverse of it.
    let across = |t: f64| {
        if e.round {
            e.across - (e.across.powi(2) - (e.across - t).powi(2)).max(0.).sqrt()
        } else {
            e.across * (1. - t / e.along)
        }
    };
    let fast = v[0] * v[0] + v[1] * v[1];
    if fast < 1e-20 {
        // Straight down through it.
        for p in &r.pieces {
            let past = past_end(p, q).map(|(_, inside, _)| inside);
            let near = [Some(p.distance(q).0), past.filter(|_| p.curve == 0)];
            for d in near.into_iter().flatten() {
                if d <= 0. || d >= e.across {
                    continue;
                }
                let deep = if e.round {
                    across(d)
                } else {
                    e.along * (1. - d / e.across)
                };
                level(t, w, r.height + into * deep, out);
            }
        }
        return;
    }
    let beside = |reach: f64, out: &mut Vec<f64>| {
        for p in &r.pieces {
            if p.curve != 0 {
                continue;
            }
            for o in [reach, -reach] {
                let aside = beside_piece(p, o);
                piece_marks(&aside, q, v, fast, out);
                // It may run on past the ends of its edge.
                if e.convex && o > 0. && p.bow.is_none() {
                    let (a, b) = (aside.start, aside.end);
                    let d = [b[0] - a[0], b[1] - a[1]];
                    let along = v[0] * d[1] - v[1] * d[0];
                    if along.abs() > 1e-12 {
                        out.push(((a[0] - q[0]) * d[1] - (a[1] - q[1]) * d[0]) / along);
                    }
                }
            }
        }
    };
    beside(0., out);
    if w.abs() < 1e-12 {
        let deep = (t - r.height) * into;
        if deep > 0. && deep < e.along {
            beside(across(deep), out);
        }
        return;
    }
    // Askew, so in steps.
    let (a, b) = ((r.height - t) / w, (far - t) / w);
    for k in 1..16 {
        out.push(a + (b - a) * f64::from(k) / 16.);
    }
}

/// The piece moved to its left by a distance.
fn beside_piece(p: &Piece, by: f64) -> Piece {
    if let (Some(b), Some(r)) = (p.bow, p.radius()) {
        let k = (r - if b.ccw { by } else { -by }).max(0.) / r;
        let to = |q: P2| [0, 1].map(|i| b.centre[i] + (q[i] - b.centre[i]) * k);
        return Piece {
            start: to(p.start),
            end: to(p.end),
            ..*p
        };
    }
    let l = dist(p.start, p.end).max(1e-12);
    let n = [-(p.end[1] - p.start[1]) / l, (p.end[0] - p.start[0]) / l];
    let to = |q: P2| [q[0] + n[0] * by, q[1] + n[1] * by];
    Piece {
        start: to(p.start),
        end: to(p.end),
        ..*p
    }
}

/// Changes along a stretch of a line, looked for in steps and then closed in on.
fn by_halves(
    l: &Line,
    (a, b): (f64, f64),
    steps: u32,
    side: &dyn Fn(V3) -> bool,
    out: &mut Vec<f64>,
) {
    let at = |s: f64| side(along(l.from, l.way, s));
    let place = |k: u32| a + (b - a) * f64::from(k) / f64::from(steps);
    let mut was = at(a);
    for k in 1..=steps {
        let is = at(place(k));
        if is != was {
            let (mut lo, mut hi) = (place(k - 1), place(k));
            for _ in 0..40 {
                let m = (lo + hi) / 2.;
                if at(m) == was { lo = m } else { hi = m }
            }
            out.push((lo + hi) / 2.);
        }
        was = is;
    }
}

fn has_ring_arc(t: &Turned) -> bool {
    t.outline
        .pieces
        .iter()
        .chain(t.voids.iter().flat_map(|v| &v.pieces))
        .any(|p| p.bow.is_some_and(|b| b.centre[0].abs() >= 1e-9))
}

fn has_exact_shapes(block: &Block) -> bool {
    !block.tubes.is_empty()
        || block.rounded.is_some()
        || !block.edges.is_empty()
        || !block.cut_edges.is_empty()
        || block.drafted.iter().any(|d| d.round.is_some())
        || block.turned.iter().chain(&block.crowns).any(has_ring_arc)
}

/// Exact crossings added in Pass 2 alongside the v0.1.2 marks, catching thin rings, tubes,
/// rounded boxes, and askew treated edges that fixed steps can step over.
fn exact_block_marks(block: &Block, l: &Line, out: &mut Vec<f64>) {
    for d in &block.drafted {
        let Some(r) = d.round else { continue };
        let middle = d.height - r;
        let aside = d.slope * middle + r * d.slope.hypot(1.);
        let up = sub(d.place([0.; 2], 1.), d.place([0.; 2], 0.));
        for p in &d.outline.pieces {
            if let (Some(b), Some(own)) = (p.bow, p.radius()) {
                let inward = if b.ccw { -1. } else { 1. };
                exact_ring_marks(
                    l,
                    d.place(b.centre, middle),
                    up,
                    own + inward * aside,
                    r,
                    out,
                );
            }
        }
    }
    for t in block.turned.iter().chain(&block.crowns) {
        exact_turned_ring_marks(t, l, out);
    }
    for t in &block.tubes {
        exact_tube_marks(t, l, out);
    }
    if let Some(r) = block.rounded {
        exact_rounded_marks(block.lo, block.hi, r, l, out);
    }
    for e in block.edges.iter().chain(&block.cut_edges) {
        for r in &e.runs {
            exact_edge_marks(e, r, l, out);
        }
    }
}

fn exact_turned_ring_marks(t: &Turned, l: &Line, out: &mut Vec<f64>) {
    let way = direction(t.axis);
    for p in t
        .outline
        .pieces
        .iter()
        .chain(t.voids.iter().flat_map(|v| &v.pieces))
    {
        if let (Some(b), Some(r)) = (p.bow, p.radius())
            && b.centre[0].abs() >= 1e-9
        {
            exact_ring_marks(
                l,
                lift(t.axis, t.centre, b.centre[1]),
                way,
                b.centre[0],
                r,
                out,
            );
        }
    }
}

fn closest_to(l: &Line, centre: V3) -> (f64, V3) {
    let d0 = sub(l.from, centre);
    let s0 = -dot(d0, l.way);
    let p0 = along(d0, l.way, s0);
    let ds = -dot(p0, l.way);
    (s0 + ds, along(p0, l.way, ds))
}

fn bisect(mut lo: f64, mut hi: f64, f: impl Fn(f64) -> f64, iters: u32) -> f64 {
    let lo_neg = f(lo) < 0.;
    for _ in 0..iters {
        let m = f64::midpoint(lo, hi);
        if m == lo || m == hi {
            break;
        }
        if (f(m) < 0.) == lo_neg {
            lo = m;
        } else {
            hi = m;
        }
    }
    f64::midpoint(lo, hi)
}

fn exact_cone(l: &Line, at: V3, way: V3, radius: f64, grows: f64, out: &mut Vec<f64>) {
    if grows == 0. {
        let v = sub(l.way, scale(way, dot(l.way, way)));
        let v_norm = norm(v);
        if v_norm < 1e-15 {
            return;
        }
        let v_hat = scale(v, 1. / v_norm);
        let d = sub(l.from, at);
        let p = sub(d, scale(way, dot(d, way)));
        let s0 = -dot(p, v_hat) / v_norm;
        let d1 = along(d, l.way, s0);
        let p1 = sub(d1, scale(way, dot(d1, way)));
        let ds = -dot(p1, v_hat) / v_norm;
        let s0 = s0 + ds;
        let d_min = norm(along(p1, v, ds));
        let r = radius.abs();
        if d_min <= r {
            let dt = ((r - d_min).max(0.) * (r + d_min)).sqrt() / v_norm;
            out.push(s0 - dt);
            out.push(s0 + dt);
        }
        return;
    }
    let (s0, d) = closest_to(l, at);
    let (t, w) = (dot(d, way), dot(l.way, way));
    let (p, v) = (sub(d, scale(way, t)), sub(l.way, scale(way, w)));
    let r = radius + grows * t;
    let g = grows * w;
    let (a, b, c) = (dot(v, v) - g * g, dot(p, v) - r * g, dot(p, p) - r * r);
    let start = out.len();
    if a.abs() <= 1e-14 * b.abs() || a.abs() < 1e-28 {
        if b.abs() > 1e-28 {
            out.push(-c / (2. * b));
        }
    } else {
        let disc = b * b - a * c;
        if disc >= 0. {
            let q = -(b + disc.sqrt().copysign(b));
            out.push(q / a);
            if q != 0. {
                out.push(c / q);
            }
        }
    }
    for s in &mut out[start..] {
        *s += s0;
    }
}

fn exact_ball(l: &Line, centre: V3, radius: f64, out: &mut Vec<f64>) {
    let (s0, p0) = closest_to(l, centre);
    let p0_norm = norm(p0);
    if p0_norm <= radius {
        let dt = ((radius - p0_norm).max(0.) * (radius + p0_norm)).sqrt();
        out.push(s0 - dt);
        out.push(s0 + dt);
    }
}

/// Exact torus crossings: splits at critical points of distance to the major circle so the
/// signed distance is monotonic on every sub-interval, finding crossings however small `minor` is.
fn exact_ring_marks(l: &Line, centre: V3, way: V3, major: f64, minor: f64, out: &mut Vec<f64>) {
    if minor <= 0. || !minor.is_finite() || !major.is_finite() || (major < 0. && minor < -major) {
        return;
    }
    let wl = norm(way);
    if wl < 1e-12 {
        return;
    }
    let way = scale(way, 1. / wl);
    let (s0, p0) = closest_to(l, centre);
    let outer = major.abs() + minor;
    let p0_norm = norm(p0);
    if p0_norm > outer * (1. + 1e-12) + 1e-12 {
        return;
    }
    let bound = ((outer - p0_norm).max(0.) * (outer + p0_norm)).sqrt() + 1e-9 * (outer + 1.);

    let z0 = dot(p0, way);
    let wz = dot(l.way, way);
    let q_perp = sub(p0, scale(way, z0));
    let v_perp = sub(l.way, scale(way, wz));
    let s_p = norm(v_perp);
    if s_p < 1e-15 {
        let dr = (norm(q_perp) - major).abs();
        if dr <= minor && wz.abs() > 1e-12 {
            let dt = ((minor - dr).max(0.) * (minor + dr)).sqrt();
            out.push(s0 + (dt - z0) / wz);
            out.push(s0 + (-dt - z0) / wz);
        }
        return;
    }

    let v_hat = scale(v_perp, 1. / s_p);
    let q_along = dot(q_perp, v_hat);
    let d_min = norm(sub(q_perp, scale(v_hat, q_along)));
    let f = |u: f64| ((q_along + s_p * u).hypot(d_min) - major).hypot(z0 + wz * u) - minor;

    let mut crits = Vec::with_capacity(5);
    crits.extend([-bound, bound]);
    if d_min <= 1e-100 {
        for u_c in [-q_along / s_p, major * s_p, -major * s_p] {
            if u_c.is_finite() && u_c.abs() < bound {
                crits.push(u_c);
            }
        }
    } else {
        let h = |u: f64| {
            let a = q_along + s_p * u;
            u - major * s_p * a / a.hypot(d_min)
        };
        let mut h_splits = Vec::with_capacity(4);
        h_splits.extend([-bound, bound]);
        if major > 0. && major * s_p * s_p > d_min {
            let r_star = (major * s_p * s_p).cbrt() * d_min.cbrt().powi(2);
            let w_star = ((r_star - d_min).max(0.) * (r_star + d_min)).sqrt();
            for u_inf in [(-q_along - w_star) / s_p, (-q_along + w_star) / s_p] {
                if u_inf.is_finite() && u_inf.abs() < bound {
                    h_splits.push(u_inf);
                }
            }
        }
        h_splits.sort_by(f64::total_cmp);
        for w_iv in h_splits.windows(2) {
            let (a, b) = (w_iv[0], w_iv[1]);
            let (ha, hb) = (h(a), h(b));
            if ha == 0. {
                crits.push(a);
            } else if hb == 0. {
                crits.push(b);
            } else if (ha < 0.) != (hb < 0.) {
                crits.push(bisect(a, b, h, 60));
            }
        }
    }

    crits.sort_by(f64::total_cmp);
    for w_iv in crits.windows(2) {
        let (a, b) = (w_iv[0], w_iv[1]);
        if (f(a) < 0.) != (f(b) < 0.) {
            out.push(s0 + bisect(a, b, f, 60));
        }
    }
}

fn exact_tube_marks(tube: &Tube, l: &Line, out: &mut Vec<f64>) {
    let outer_r = tube.diameter / 2.;
    let inner_r = tube.wall.map(|w| outer_r - w).filter(|&r| r > 0.);
    for piece in tube.pieces() {
        match *piece {
            CenterPiece::Straight { a, dir, len } => {
                let (t, w) = (dot(sub(l.from, a), dir), dot(l.way, dir));
                level(t, w, 0., out);
                level(t, w, len, out);
                exact_cone(l, a, dir, outer_r, 0., out);
                if let Some(ir) = inner_r {
                    exact_cone(l, a, dir, ir, 0., out);
                }
            }
            CenterPiece::Arc {
                center,
                normal,
                ex,
                ey,
                radius,
                sweep,
            } => {
                let d = sub(l.from, center);
                level(dot(d, ey), dot(l.way, ey), 0., out);
                let (s, c) = sweep.sin_cos();
                let end_n = add(scale(ex, -s), scale(ey, c));
                level(dot(d, end_n), dot(l.way, end_n), 0., out);
                exact_ring_marks(l, center, normal, radius, outer_r, out);
                if let Some(ir) = inner_r {
                    exact_ring_marks(l, center, normal, radius, ir, out);
                }
            }
        }
    }
}

fn exact_rounded_marks(lo: V3, hi: V3, r: f64, l: &Line, out: &mut Vec<f64>) {
    let inner = |i: usize| [lo[i] + r, hi[i] - r];
    for i in 0..3 {
        level(l.from[i], l.way[i], lo[i], out);
        level(l.from[i], l.way[i], hi[i], out);
    }
    for axis in [Axis::X, Axis::Y, Axis::Z] {
        let [u, v] = across(axis);
        let dir = direction(axis);
        for cu in inner(u) {
            for cv in inner(v) {
                exact_cone(l, lift(axis, [cu, cv], 0.), dir, r, 0., out);
            }
        }
    }
    for cx in inner(0) {
        for cy in inner(1) {
            for cz in inner(2) {
                exact_ball(l, [cx, cy, cz], r, out);
            }
        }
    }
}

/// Exact askew crossings for treated edges (straight planes/cylinders and circular cones/tori).
fn exact_edge_marks(e: &Edges, r: &Run, l: &Line, out: &mut Vec<f64>) {
    let i = r.axis.index();
    let (t, w) = (l.from[i], l.way[i]);
    if w.abs() < 1e-12 {
        return;
    }
    let (q, v) = (flatten(r.axis, l.from), flatten(r.axis, l.way));
    if v[0] * v[0] + v[1] * v[1] < 1e-20 {
        return;
    }
    let into = if r.up == e.convex { -1. } else { 1. };
    let far = r.height + into * e.along;
    let axis_dir = direction(r.axis);
    let side_sign = if e.convex { 1. } else { -1. };
    let (t_lo, t_hi) = (r.height.min(far) - JOIN, r.height.max(far) + JOIN);
    let t_band = |s: f64| {
        let h = t + s * w;
        h >= t_lo && h <= t_hi
    };

    for p in &r.pieces {
        if let (Some(b), Some(own)) = (p.bow, p.radius()) {
            let inward = if b.ccw { 1. } else { -1. } * side_sign;
            let start = out.len();
            if e.round {
                exact_ring_marks(
                    l,
                    lift(r.axis, b.centre, far),
                    axis_dir,
                    own - inward * e.across,
                    e.across,
                    out,
                );
            } else {
                let r_cap = own - inward * e.across;
                let grows = inward * e.across / (far - r.height);
                exact_cone(
                    l,
                    lift(r.axis, b.centre, r.height),
                    axis_dir,
                    r_cap,
                    grows,
                    out,
                );
            }
            let mut keep = start;
            for idx in start..out.len() {
                if t_band(out[idx]) {
                    out[keep] = out[idx];
                    keep += 1;
                }
            }
            out.truncate(keep);
            continue;
        }
        let h = p.heading(false);
        let d0 = h[0] * (q[1] - p.start[1]) - h[1] * (q[0] - p.start[0]);
        let dv = h[0] * v[1] - h[1] * v[0];
        let start = out.len();
        if e.round {
            let a_c = d0 - side_sign * e.across;
            let b_c = t - far;
            let qa = dv * dv + w * w;
            let qb = a_c * dv + b_c * w;
            let qc = a_c * a_c + b_c * b_c - e.across * e.across;
            roots(qa, qb, qc, out);
        } else {
            let k = side_sign * e.across / e.along;
            level(d0 + k * into * (t - far), dv + k * into * w, 0., out);
        }
        let mut keep = start;
        for idx in start..out.len() {
            if t_band(out[idx]) {
                out[keep] = out[idx];
                keep += 1;
            }
        }
        out.truncate(keep);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::thread::{Groove, Sweep};

    fn has_mark(marks: &[f64], target: f64, tol: f64) -> bool {
        marks.iter().any(|&t| (t - target).abs() < tol)
    }

    fn dir(v: V3) -> V3 {
        unit(v).unwrap()
    }

    #[test]
    fn thin_ring_marks_and_proved_find_all_four_crossings() {
        let l = Line {
            from: [-20., 0., 0.075],
            way: [1., 0., 0.],
            reach: 40.,
        };
        let mut old = Vec::new();
        ring_marks(&l, [0., 0., 0.], [0., 0., 1.], 10., 0.1, &mut old);
        assert!(old.is_empty(), "v0.1.2 48-step ring_marks misses thin ring");

        let mut out = Vec::new();
        exact_ring_marks(&l, [0., 0., 0.], [0., 0., 1.], 10., 0.1, &mut out);
        let dx = (0.1_f64.powi(2) - 0.075_f64.powi(2)).sqrt();
        for t in [
            20. - 10. - dx,
            20. - 10. + dx,
            20. + 10. - dx,
            20. + 10. + dx,
        ] {
            assert!(
                has_mark(&out, t, 1e-6),
                "missing crossing at t={t} in {out:?}"
            );
        }

        // End-to-end through Checker::proved: a 25 mm box with an extra thin ring (R=10, r=0.1)
        // poking 0.05 mm above the top face at z=10, where 48 fixed steps miss the crossings.
        let cube = crate::block::tests::brep_hexahedra(&[crate::block::tests::box_corners(
            [-12., -12., 0.],
            [12., 12., 10.],
        )]);
        let solid = Solid::new(cube);
        let checker = Checker::new(&solid);
        let mut block = Block::empty(&solid);
        let base_loop = Loop {
            pieces: vec![
                Piece::line([-12., -12.], [12., -12.]),
                Piece::line([12., -12.], [12., 12.]),
                Piece::line([12., 12.], [-12., 12.]),
                Piece::line([-12., 12.], [-12., -12.]),
            ],
        };
        block.solids.push(Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 10.,
            named: base_loop.named(),
            outline: base_loop,
            voids: Vec::new(),
        });
        let ring_loop = Loop {
            pieces: vec![Piece {
                bow: Some(Bow {
                    centre: [10., 9.95],
                    ccw: true,
                }),
                ..Piece::line([10.1, 9.95], [10.1, 9.95])
            }],
        };
        block.turned.push(Turned {
            adds: true,
            axis: Axis::Z,
            centre: [0., 0.],
            outline: ring_loop,
            voids: Vec::new(),
        });
        assert!(
            checker.proved(&block).is_err(),
            "Pass 2 must reject thin ring protruding above box"
        );

        // Extreme aspect ratio: major = 1000, minor = 0.01.
        let l_far = Line {
            from: [-1010., 0., 0.006],
            way: [1., 0., 0.],
            reach: 2020.,
        };
        out.clear();
        exact_ring_marks(&l_far, [0., 0., 0.], [0., 0., 1.], 1000., 0.01, &mut out);
        let dx = (0.01_f64.powi(2) - 0.006_f64.powi(2)).sqrt();
        for x in [-1000. - dx, -1000. + dx, 1000. - dx, 1000. + dx] {
            let t = x + 1010.;
            assert!(
                has_mark(&out, t, 1e-6),
                "missing extreme crossing at t={t} in {out:?}"
            );
        }
    }

    #[test]
    fn thin_tube_beats_v012_through_checker_proved() {
        // 100 mm cube vs 100 mm cube + a thin bent tube (d=0.2, bend=10) sticking slightly out
        // at z=100.05 on a narrow bend that 200 steps across 110 mm (~0.55 mm/step) steps over.
        let cube = crate::block::tests::brep_hexahedra(&[crate::block::tests::box_corners(
            [0., 0., 0.],
            [100., 100., 100.],
        )]);
        let solid = Solid::new(cube);
        let checker = Checker::new(&solid);

        let tube = Tube::new(
            vec![[0., 0., 0.], [500., 0., 0.], [500., 500., 0.]],
            1.0,
            Some(0.15),
            50.0,
        );
        let l = Line {
            from: [100., -100., 0.],
            way: [0., 1., 0.],
            reach: 700.,
        };
        let mut out = Vec::new();
        exact_tube_marks(&tube, &l, &mut out);
        for y in [-0.5, -0.35, 0.35, 0.5] {
            assert!(
                has_mark(&out, y + 100., 1e-6),
                "missing tube mark at y={y} in {out:?}"
            );
        }

        // End-to-end Checker::proved on a thin ring/tube protruding from a large cube where
        // 200 fixed steps step over the 0.1 mm protrusion.
        let mut block = Block::empty(&solid);
        block
            .solids
            .push(crate::block::tests::box_prism(Axis::Z, 0., 100., 100.));
        block.tubes.push(Tube::new(
            vec![
                [50., 50., 100.05],
                [50., 50., 50.],
                [60., 50., 50.],
                [60., 50., 99.],
            ],
            0.2,
            None,
            2.0,
        ));
        assert!(
            checker.proved(&block).is_err(),
            "Pass 2 must catch thin tube protrusion on 100 mm cube"
        );
    }

    #[test]
    fn thin_rounded_box_and_askew_edge_marks_found() {
        let l = Line {
            from: [-10., 10.15, 100.],
            way: [
                std::f64::consts::FRAC_1_SQRT_2,
                -std::f64::consts::FRAC_1_SQRT_2,
                0.,
            ],
            reach: 280.,
        };
        let mut out = Vec::new();
        exact_rounded_marks([0., 0., 0.], [200., 200., 200.], 0.2, &l, &mut out);
        let t_mid = (0.075 - l.from[0]) / l.way[0];
        let half = (0.2_f64.powi(2) - 2. * 0.125_f64.powi(2)).sqrt();
        for t in [t_mid - half, t_mid + half] {
            assert!(
                has_mark(&out, t, 1e-6),
                "missing rounded-edge crossing at t={t}"
            );
        }

        // Shallow askew line stepping over a thin chamfer (along=0.4, across=0.4) between the 16
        // fixed steps.
        let way = dir([1., 0., -0.005]);
        let l_askew = Line {
            from: along([0., 0., 9.8], way, -30.),
            way,
            reach: 60.,
        };
        let chamfer = Edges {
            convex: true,
            round: false,
            along: 0.4,
            across: 0.4,
            runs: vec![Run {
                axis: Axis::Z,
                height: 10.,
                up: true,
                pieces: vec![Piece {
                    bow: Some(Bow {
                        centre: [0., 0.],
                        ccw: true,
                    }),
                    ..Piece::line([20., 0.], [20., 0.])
                }],
                rim_of: None,
            }],
        };
        out.clear();
        exact_edge_marks(&chamfer, &chamfer.runs[0], &l_askew, &mut out);
        let t_chamfer = (19.6 + 10. - l_askew.from[2] - l_askew.from[0]) / (way[0] + way[2]);
        assert!(
            has_mark(&out, t_chamfer, 1e-4),
            "missed askew arc chamfer crossing at t={t_chamfer} in {out:?}"
        );
    }

    #[test]
    fn review1_case1_bent_rod_protrusion_refused() {
        let cube = crate::block::tests::brep_hexahedra(&[crate::block::tests::box_corners(
            [0., 0., 0.],
            [10., 10., 10.],
        )]);
        let solid = Solid::new(cube);
        let checker = Checker::new(&solid);
        let mut block = Block::empty(&solid);
        block
            .solids
            .push(crate::block::tests::box_prism(Axis::Z, 0., 10., 10.));
        block.tubes.push(Tube::new(
            vec![
                [3., 5., 10.00015],
                [3., 5., 5.],
                [7., 5., 5.],
                [7., 5., 10.000075],
            ],
            0.2,
            None,
            1.0,
        ));
        assert!(
            checker.proved(&block).is_err(),
            "Pass 1 must reject 0.00015 mm bent rod protrusion as in v0.1.2"
        );
    }

    #[test]
    fn review1_case2_groove_arc_crossings_found() {
        let pi = std::f64::consts::PI;
        let x_arc = 21. - (20_f64.powi(2) - 2_f64.powi(2)).sqrt();
        let outline = Loop {
            pieces: vec![
                Piece {
                    bow: Some(Bow {
                        centre: [21., 0.],
                        ccw: false,
                    }),
                    ..Piece::line([x_arc, -2.], [x_arc, 2.])
                },
                Piece::line([x_arc, 2.], [2., 2.5]),
                Piece::line([2., 2.5], [2., -2.5]),
                Piece::line([2., -2.5], [x_arc, -2.]),
            ],
        };
        let groove = Groove {
            origin: [0., 0., 0.],
            axis: [0., 0., 1.],
            out: [1., 0., 0.],
            pitch: 12. * pi,
            left: false,
            outline,
            sweeps: vec![Sweep {
                aside: 0.,
                onward: true,
                turns: 1.0,
            }],
        };
        let l = Line {
            from: [-45., 1., 3. * pi - 0.5],
            way: [1., 0., 0.],
            reach: 90.,
        };
        let mut out = Vec::new();
        groove_marks(&groove, &l, &mut out);
        for x in [0.047773, 0.370309] {
            assert!(
                has_mark(&out, x + 45., 1e-4),
                "missing arc groove crossing x={x}"
            );
        }
    }

    #[test]
    fn review1_case3_and_review2_case3_tilted_groove_tangent_and_radial() {
        let axis = dir([-0.000011_f64, 0., 1.]);
        let out_dir = [0.8, 0.6, 0.];
        let outline = Loop {
            pieces: vec![
                Piece::line([9.5, -0.3], [10.0, -0.2]),
                Piece::line([10.0, -0.2], [10.0, 0.2]),
                Piece::line([10.0, 0.2], [10.2, 0.4]),
                Piece::line([9.5, 0.4], [9.5, -0.3]),
            ],
        };
        let groove = Groove {
            origin: [0., 0., 0.],
            axis,
            out: out_dir,
            pitch: 2.0,
            left: false,
            outline,
            sweeps: vec![Sweep {
                aside: 0.,
                onward: true,
                turns: 61.0,
            }],
        };
        // Review 1 #3: tangent-direction line near r = 10.0003 at z = 120.
        let side = cross(axis, out_dir);
        let way = dir(side);
        let at_mid = add(scale(out_dir, 10.0003), scale(axis, 120.));
        let l_tan = Line {
            from: along(at_mid, way, -15.),
            way,
            reach: 30.,
        };
        let mut out = Vec::new();
        groove_marks(&groove, &l_tan, &mut out);
        let mut prev = groove.holds(l_tan.from);
        let mut transitions = Vec::new();
        for k in 1..=20_000 {
            let t = l_tan.reach * f64::from(k) / 20_000.;
            let cur = groove.holds(along(l_tan.from, l_tan.way, t));
            if cur != prev {
                transitions.push(t);
            }
            prev = cur;
        }
        assert!(transitions.len() >= 2, "expected >=2 transitions");
        for t in transitions {
            assert!(
                has_mark(&out, t, 2e-3),
                "missed tangent groove crossing t={t}"
            );
        }

        // Review 2 #3: radial crossing at axial height 120 exits at the exact profile radius
        // (10.0 at z=0, and 10.2 at z=0.4), NOT shifted by ~0.001056 from mismatched coords.
        let r_way = dir(sub(out_dir, scale(axis, dot(out_dir, axis))));
        let l_rad = Line {
            from: scale(axis, 120.),
            way: r_way,
            reach: 15.,
        };
        out.clear();
        groove_marks(&groove, &l_rad, &mut out);
        assert!(
            has_mark(&out, 10.0, 1e-6),
            "expected exact radial exit at 10.0 (not shifted by 0.001) in {out:?}"
        );
        let l_rad_top = Line {
            from: scale(axis, 120.39),
            way: r_way,
            reach: 15.,
        };
        out.clear();
        groove_marks(&groove, &l_rad_top, &mut out);
        // At z = 0.39 along the segment [10.0, 0.2] -> [10.2, 0.4], r = 10.19.
        assert!(
            has_mark(&out, 10.19, 1e-5),
            "expected exact radial exit at 10.19 in {out:?}"
        );
    }

    #[test]
    fn review1_case4_distant_and_grazing_rod() {
        let way = dir([8e-8_f64, 0., 1.]);
        let l_shallow = Line {
            from: [-0.002, 0., 0.],
            way,
            reach: 50_000.,
        };
        let mut out = Vec::new();
        exact_cone(&l_shallow, [0., 0., 0.], [0., 0., 1.], 0.001, 0., &mut out);
        assert!(has_mark(&out, 0.001 / way[0], 1e-3) && has_mark(&out, 0.003 / way[0], 1e-3));

        let l_far = Line {
            from: [-1_000_000., 0., 0.],
            way: [1., 0., 0.],
            reach: 2_000_000.,
        };
        out.clear();
        exact_cone(&l_far, [0., 0., 0.], [0., 0., 1.], 0.005, 0., &mut out);
        assert!(has_mark(&out, 999_999.995, 1e-6) && has_mark(&out, 1_000_000.005, 1e-6));
    }

    #[test]
    fn review1_case5_many_turn_groove_stays_fast() {
        let outline = Loop {
            pieces: vec![
                Piece::line([9.5, -0.25], [10.5, -0.25]),
                Piece::line([10.5, -0.25], [10.5, 0.25]),
                Piece::line([10.5, 0.25], [9.5, 0.25]),
                Piece::line([9.5, 0.25], [9.5, -0.25]),
            ],
        };
        let groove = Groove {
            origin: [0., 0., 0.],
            axis: [0., 0., 1.],
            out: [1., 0., 0.],
            pitch: 1.0,
            left: false,
            outline,
            sweeps: vec![Sweep {
                aside: 0.,
                onward: true,
                turns: 2000.0,
            }],
        };
        let l = Line {
            from: [9.9, 0.1, -1.],
            way: dir([1e-4_f64, 0., 1.]),
            reach: 2002.,
        };
        let t0 = std::time::Instant::now();
        let mut out = Vec::new();
        groove_marks(&groove, &l, &mut out);
        assert!(
            t0.elapsed() < std::time::Duration::from_millis(100),
            "2000-turn groove took {:?}",
            t0.elapsed()
        );
    }

    #[test]
    fn review2_case1_post_plus_thin_u_tube_refused() {
        let cube = crate::block::tests::brep_hexahedra(&[crate::block::tests::box_corners(
            [0., 0., 0.],
            [10., 10., 10.],
        )]);
        let solid = Solid::new(cube);
        let checker = Checker::new(&solid);

        let mut block = Block::empty(&solid);
        block
            .solids
            .push(crate::block::tests::box_prism(Axis::Z, 0., 10., 10.));
        // 0.00024 mm square post centred at (3, 5) from z = 5 to z = 10.00015.
        let h = 0.00012;
        let post_loop = Loop {
            pieces: vec![
                Piece::line([3. - h, 5. - h], [3. + h, 5. - h]),
                Piece::line([3. + h, 5. - h], [3. + h, 5. + h]),
                Piece::line([3. + h, 5. + h], [3. - h, 5. + h]),
                Piece::line([3. - h, 5. + h], [3. - h, 5. - h]),
            ],
        };
        block.solids.push(Prism {
            adds: true,
            axis: Axis::Z,
            lo: 5.,
            hi: 10.00015,
            named: post_loop.named(),
            outline: post_loop,
            voids: Vec::new(),
        });
        block.tubes.push(Tube::new(
            vec![
                [3., 5., 10.0004],
                [3., 5., 5.],
                [7., 5., 5.],
                [7., 5., 10.000075],
            ],
            0.00008,
            None,
            1.0,
        ));
        assert!(
            checker.proved(&block).is_err(),
            "Pass 1 must reject post + thin U-tube as v0.1.2 does"
        );
        assert!(
            checker.finish(block).is_err(),
            "Checker::finish must also reject post + thin U-tube"
        );
    }

    #[test]
    fn review2_case2_curve_tagged_chamfer_crossing_detected() {
        let chamfer = Edges {
            convex: true,
            round: false,
            along: 1.,
            across: 1.,
            runs: vec![Run {
                axis: Axis::Z,
                height: 10.,
                up: true,
                pieces: vec![Piece {
                    curve: 1,
                    ..Piece::line([0., 0.], [10., 0.])
                }],
                rim_of: None,
            }],
        };
        let way = dir([1., 0., -1.]);
        let l = Line {
            from: [5., 0.875, 10.],
            way,
            reach: 5.,
        };
        let mut out = Vec::new();
        edge_marks(&chamfer, &chamfer.runs[0], &l, &mut out);
        // z = 9.875 -> s = (10 - 9.875) / (-way[2]) = 0.125 * sqrt(2).
        let s_expected = 0.125 * std::f64::consts::SQRT_2;
        assert!(
            has_mark(&out, s_expected, 1e-6),
            "Pass 1 16-step edge_marks must keep z=9.875 crossing (s={s_expected}) in {out:?}"
        );
    }

    #[test]
    fn review2_case4_two_sub_thin_protrusions_not_falsely_refused() {
        let cube = crate::block::tests::brep_hexahedra(&[crate::block::tests::box_corners(
            [0., 0., 0.],
            [10., 10., 10.],
        )]);
        let solid = Solid::new(cube);
        let checker = Checker::new(&solid);
        let l = Line {
            from: [5., 5., -1.],
            way: [0., 0., 1.],
            reach: 12.,
        };
        let mut stops = Vec::new();
        let two_tiny = Drawn {
            holds: &|p| {
                let in_xy = (0. ..=10.).contains(&p[0]) && (0. ..=10.).contains(&p[1]);
                let z = p[2];
                let in_z = (0. ..=10.00009).contains(&z)
                    || (10.00009 + 5e-11..=10.00016 + 5e-11).contains(&z);
                Some(in_xy && in_z)
            },
            guess: None,
            marks: &|_, out| {
                out.extend([11.0, 11.00009, 11.00009 + 5e-11, 11.00016 + 5e-11]);
            },
            thin: &|_| THIN,
        };
        assert!(
            checker.differs(&two_tiny, &l, &mut stops).is_none(),
            "two sub-thin protrusions separated by 5e-11 must not be joined into a false refusal"
        );
    }

    #[test]
    fn note6a_curve_tagged_chamfer_at_y099_detected() {
        let chamfer = Edges {
            convex: true,
            round: false,
            along: 1.,
            across: 1.,
            runs: vec![Run {
                axis: Axis::Z,
                height: 10.,
                up: true,
                pieces: vec![Piece {
                    curve: 1,
                    ..Piece::line([0., 0.], [10., 0.])
                }],
                rim_of: None,
            }],
        };
        let way = dir([1., 0., -1.]);
        let l = Line {
            from: [5., 0.99, 10.],
            way,
            reach: 5.,
        };
        let mut out = Vec::new();
        exact_edge_marks(&chamfer, &chamfer.runs[0], &l, &mut out);
        // z = 9.99 -> s = (10 - 9.99) / (-way[2]) = 0.01 * sqrt(2).
        let s_expected = 0.01 * std::f64::consts::SQRT_2;
        assert!(
            has_mark(&out, s_expected, 1e-6),
            "exact_edge_marks must find curve-tagged chamfer crossing at z=9.99 (s={s_expected}) in {out:?}"
        );
    }

    #[test]
    fn note6b_ring_seam_split_protrusion_refused() {
        let cube = crate::block::tests::brep_hexahedra(&[crate::block::tests::box_corners(
            [0., 0., 0.],
            [10., 10., 10.],
        )]);
        let solid = Solid::new(cube);
        let checker = Checker::new(&solid);
        let mut block = Block::empty(&solid);
        let sq = Loop::path(&[[0., 0.], [10., 0.], [10., 10.], [0., 10.]]);
        block.solids.push(Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 10.,
            named: sq.named(),
            outline: sq,
            voids: Vec::new(),
        });
        // Ring major 3, minor 0.1 at height 9.90015 (protrudes 0.00015 mm above z=10),
        // with its arc starting at z=10.000075 so `turned_marks` splits the protrusion in two.
        let dt = 10.000075 - 9.90015;
        let dr = (0.1_f64 * 0.1 - dt * dt).sqrt();
        let start = [3.0 + dr, 10.000075];
        let ring = Loop {
            pieces: vec![Piece {
                start,
                end: start,
                bow: Some(Bow {
                    centre: [3.0, 9.90015],
                    ccw: true,
                }),
                curve: 0,
            }],
        };
        block.turned.push(Turned {
            adds: true,
            axis: Axis::Z,
            centre: [5., 5.],
            outline: ring,
            voids: Vec::new(),
        });
        let l = Line {
            from: [8., 5., -1.],
            way: [0., 0., 1.],
            reach: 12.,
        };
        let ends = Ends::with(Index::new(&block));
        let drawn = Drawn {
            holds: &|p| block.holds_by(p, &ends),
            guess: Some(&|p| block.guess(p, &ends).0),
            marks: &|l, out| {
                marks(&block, l, out);
                exact_block_marks(&block, l, out);
            },
            thin: &|p| checker.thin(&block, p),
        };
        let mut stops = Vec::new();
        assert!(
            checker.differs(&drawn, &l, &mut stops).is_some(),
            "seam-split 0.00015 mm ring protrusion above z=10 must be detected by differs"
        );
        assert!(
            checker.proved(&block).is_err(),
            "Checker::proved must refuse seam-split 0.00015 mm ring protrusion"
        );
    }
}
