//! Threads that are modelled turn by turn: a groove swept along a helix, on a screw or in a hole.
//!
//! A thread is found by how its faces run. Whatever its profile, every face of it stays on itself
//! as it turns about the axis and moves along it by the pitch. The groove is taken off, which
//! leaves the plain round part to be planned like any other, and is cut again at the end. A groove
//! may also run out, where a tool draws away from the work: that is the same groove, turned for
//! half a turn about an axis a little to one side.
//!
//! Nothing here is taken on trust: the part without the thread, less the groove, is compared with
//! the original at points on both sides of all their faces.

use crate::block::Checker;
use crate::flat::{Bow, Loop, Piece, dist};
use crate::profile::P2;
use crate::recognised::V3;
use crate::solid::{self, SQUARE, Solid, along};
use quiddity::Part;
use quiddity::kernel::brep::{self, Edge, Face};
use quiddity::kernel::classify::{Classifier, State};
use quiddity::kernel::geom::{
    Curve, Frame, Surface, add, cross, default_x_axis, dot, norm, scale, sub, unit,
};
use quiddity::kernel::mesh::FaceMesh;
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{PI, TAU};

/// How far the edges of a groove may stand from one profile, in mm.
const TRUE: f64 = 1e-3;

/// How far a face's normals may lean from what a helix gives, as a share of the radius.
const LEAN: f64 = 2e-3;

/// One sweep of a groove along a helix, from where it is sketched.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Sweep {
    /// How far to one side of the thread's axis this turns about, toward the sketch.
    pub aside: f64,
    /// Whether it goes the way of the axis, or against it.
    pub onward: bool,
    pub turns: f64,
}

/// A groove, sketched on a plane through the thread's axis.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Groove {
    /// On the axis, level with the middle of the sketch.
    pub origin: V3,
    pub axis: V3,
    /// From the axis toward the sketch.
    pub out: V3,
    pub pitch: f64,
    pub left: bool,
    /// Distance from the axis, and along it from the origin.
    pub outline: Loop,
    pub sweeps: Vec<Sweep>,
}

impl Groove {
    /// Where a point meets the sketch when a sweep is wound back to it, one for each turn.
    pub(crate) fn unwound(&self, sweep: &Sweep, p: V3) -> Vec<P2> {
        let side = cross(self.axis, self.out);
        let d = sub(p, self.origin);
        let (x, y) = (dot(d, self.out) - sweep.aside, dot(d, side));
        let r = x.hypot(y);
        let turns_with = self.left != sweep.onward;
        let share = (if turns_with { y } else { -y }).atan2(x).rem_euclid(TAU) / TAU;
        let rise = if sweep.onward {
            self.pitch
        } else {
            -self.pitch
        };
        let mut out = Vec::new();
        let mut t = share;
        while t <= sweep.turns {
            out.push([sweep.aside + r, dot(d, self.axis) - rise * t]);
            t += 1.;
        }
        out
    }

    pub fn holds(&self, p: V3) -> bool {
        let (lo, hi) = self.outline.bounds();
        // Most points are nowhere near it.
        let d = sub(p, self.origin);
        let off = norm(sub(d, scale(self.axis, dot(d, self.axis))));
        let aside = self.sweeps.iter().map(|s| s.aside.abs()).fold(0., f64::max);
        if off > hi[0] + 2. * aside {
            return false;
        }
        self.sweeps.iter().any(|s| {
            self.unwound(s, p)
                .into_iter()
                .any(|q| (0..2).all(|i| q[i] >= lo[i] && q[i] <= hi[i]) && self.outline.contains(q))
        })
    }

    /// Where a point of the sketch is after a share of a whole turn.
    pub(crate) fn wound(&self, sweep: &Sweep, q: P2, t: f64) -> V3 {
        let side = cross(self.axis, self.out);
        let turn = if self.left == sweep.onward { -t } else { t } * TAU;
        let rise = if sweep.onward {
            self.pitch
        } else {
            -self.pitch
        };
        let r = q[0] - sweep.aside;
        let p = along(self.origin, self.out, sweep.aside + r * turn.cos());
        along(along(p, side, r * turn.sin()), self.axis, q[1] + rise * t)
    }

    /// Points on both sides of the groove's own faces, and beyond both of its ends.
    fn points(&self, step: f64) -> Vec<V3> {
        let mut out = Vec::new();
        for s in &self.sweeps {
            let mut at = vec![
                -step / self.pitch.max(step),
                s.turns + step / self.pitch.max(step),
            ];
            let mut t = 0.03;
            while t < s.turns {
                at.push(t);
                t += 0.17;
            }
            for piece in &self.outline.pieces {
                for share in [0.05, 0.3, 0.5, 0.7, 0.95] {
                    let [a, b, m] = [share - 0.01, share + 0.01, share].map(|v| piece.at(v));
                    let l = dist(a, b).max(1e-12);
                    let n = [-(b[1] - a[1]) / l, (b[0] - a[0]) / l];
                    for t in &at {
                        for d in [step, -step] {
                            out.push(self.wound(s, [m[0] + n[0] * d, m[1] + n[1] * d], *t));
                        }
                    }
                }
            }
        }
        out
    }
}

/// A part without its threads, as a STEP file and as it is read back, and their grooves.
pub struct Plain {
    pub bytes: Vec<u8>,
    pub solid: Solid,
    pub grooves: Vec<Groove>,
    /// How many points it was compared with the original at.
    pub points: usize,
}

/// The part without its threads, or none if it has none that can be cut as they are.
pub fn unthreaded(solid: &Solid) -> Option<Plain> {
    let part = &solid.part;
    let threads = threads(part);
    // PartUp can leave a film or a slit where a groove's cuts meet if they lie at an angle, and
    // the comparison here can't see that. Such a part is set square to the axes first.
    let square = |t: &Found| t.line.z.iter().any(|v| v.abs() > 1. - SQUARE * SQUARE);
    if threads.is_empty() || !threads.iter().all(square) {
        return None;
    }
    let b = part.bounds();
    let size = norm(sub(b.max, b.min));
    let hair = (size * 5e-5).clamp(2e-4, 5e-3);
    let (bytes, plain) = healed(part, &threads, hair)?;
    let plain = Solid::new(plain);
    let check = Compared::new(part, &plain.part, size, hair);
    let (was, is) = (Checker::new(solid), Checker::new(&plain));
    let whole = joined(part, &threads);
    let ways = if whole.len() < threads.len() {
        vec![&whole, &threads]
    } else {
        vec![&threads]
    };
    // Another part of it may stand close to where a thread leaves the part.
    let rooms = ways
        .iter()
        .flat_map(|w| Room::ALL.into_iter().map(move |r| (*w, r)));
    // Four places will nearly always do.
    let mut tries = [1e4, 1e5]
        .into_iter()
        .flat_map(|u| rooms.clone().map(move |(w, r)| (w, r, u)));
    let (grooves, points) = tries.find_map(|(threads, room, unit_of)| {
        let grooves: Vec<Groove> = threads
            .iter()
            .map(|t| cut_with(part, t, room, unit_of))
            .collect::<Option<Vec<_>>>()?
            .into_iter()
            .flatten()
            .collect();
        let points = check.agree(&grooves)? + was.is_threaded(&is, &grooves, hair).ok()?;
        Some((grooves, points))
    })?;
    Some(Plain {
        bytes,
        solid: plain,
        grooves,
        points,
    })
}

/// Threads with those that carry on from one another across a neck made one. Cut one by one, each
/// would start in the groove that the last left, on the very same faces.
fn joined(part: &Part, threads: &[Found]) -> Vec<Found> {
    let mut out: Vec<Found> = Vec::new();
    for t in threads {
        let one = out.iter().enumerate().find_map(|(k, o)| {
            if !close(o.lead, t.lead)
                || o.outside != t.outside
                || (o.crest - t.crest).abs() > 1e-6
                || norm(sub(o.line.z, t.line.z)) > 1e-6
                || dist(
                    [0., 0.],
                    [
                        o.line.local(t.line.origin)[0],
                        o.line.local(t.line.origin)[1],
                    ],
                ) > 1e-5
            {
                return None;
            }
            let mut both = o.clone();
            both.main.extend(&t.main);
            both.ends.extend(t.ends.iter().cloned());
            // Faces that aren't on one helix don't give one profile.
            cut_with(part, &both, Room::ALL[0], 1e4).map(|_| (k, both))
        });
        match one {
            Some((k, both)) => out[k] = both,
            None => out.push(t.clone()),
        }
    }
    out
}

/// All that winds as a thread does, and has a groove's profile.
fn threads(part: &Part) -> Vec<Found> {
    let mut out: Vec<Found> = Vec::new();
    for f in 0..part.faces.len() {
        if !matches!(part.faces[f].surface, Surface::Freeform { .. })
            || out.iter().any(|t| t.main.contains(&f))
        {
            continue;
        }
        let mut lines: Vec<Line> = Vec::new();
        for g in part.neighbours(f) {
            if let Surface::Cylinder { frame, .. } = &part.faces[g].surface
                && !lines.iter().any(|l| l.shares(frame))
            {
                lines.push(Line::new(frame.origin, frame.z));
            }
        }
        // A runout winds about an axis of its own, and is found from the thread that it ends.
        let thread = lines
            .iter()
            .filter(|l| run(part, f, l).is_some_and(|r| r.lead.is_some() && r.aside == [0.; 2]))
            .find_map(|l| {
                found(part, l, f).filter(|t| cut_with(part, t, Room::ALL[0], 1e4).is_some())
            });
        out.extend(thread);
    }
    out
}

/// The axis that a thread may have, in a frame that measures round it.
#[derive(Clone, Copy)]
struct Line {
    origin: V3,
    x: V3,
    y: V3,
    z: V3,
}

impl Line {
    fn new(origin: V3, z: V3) -> Self {
        let x = default_x_axis(z);
        Line {
            origin,
            x,
            y: cross(z, x),
            z,
        }
    }

    fn local(&self, p: V3) -> V3 {
        let d = sub(p, self.origin);
        [dot(d, self.x), dot(d, self.y), dot(d, self.z)]
    }

    /// Whether another axis runs along this one.
    fn shares(&self, frame: &Frame) -> bool {
        let away = self.local(frame.origin);
        norm(cross(self.z, frame.z)) < 1e-6 && away[0].hypot(away[1]) < 1e-5
    }
}

/// How a face runs: about what, and how far along for each radian, if its shape tells.
struct Run {
    aside: P2,
    lead: Option<f64>,
}

/// The least-squares answer to a few linear equations, or none if they don't settle it.
fn solve<const N: usize>(rows: &[([f64; N], f64)]) -> Option<[f64; N]> {
    let mut m = [[0.; N]; N];
    let mut v = [0.; N];
    for (row, value) in rows {
        for i in 0..N {
            for j in 0..N {
                m[i][j] += row[i] * row[j];
            }
            v[i] += row[i] * value;
        }
    }
    let size = (0..N).map(|i| m[i][i]).fold(0., f64::max);
    for i in 0..N {
        let pivot = (i..N).max_by(|a, b| m[*a][i].abs().total_cmp(&m[*b][i].abs()))?;
        if m[pivot][i].abs() < 1e-7 * size {
            return None;
        }
        m.swap(i, pivot);
        v.swap(i, pivot);
        for j in 0..N {
            if j != i {
                let k = m[j][i] / m[i][i];
                let from = m[i];
                for (to, from) in m[j].iter_mut().zip(from) {
                    *to -= k * from;
                }
                v[j] -= k * v[i];
            }
        }
    }
    Some(std::array::from_fn(|i| v[i] / m[i][i]))
}

/// A point turning about an axis at `aside` and moving along it goes `z × (p - aside) + lead z`,
/// which is square to the normal of any face that the turning leaves where it was.
fn run(part: &Part, f: usize, line: &Line) -> Option<Run> {
    let Surface::Freeform { surface, .. } = &part.faces[f].surface else {
        return None;
    };
    let points: Vec<(V3, V3)> = crate::plain::samples(surface, 12)
        .into_iter()
        .map(|(p, n)| (line.local(p), [line.x, line.y, line.z].map(|a| dot(n, a))))
        .collect();
    if points.len() < 72 {
        return None;
    }
    let far = points
        .iter()
        .map(|(p, _)| p[0].hypot(p[1]))
        .fold(0., f64::max);
    let reach = LEAN * far;
    let sideways = |p: &V3, n: &V3| n[0] * p[1] - n[1] * p[0];
    let steep = points.iter().any(|(_, n)| n[2].abs() > 0.02);
    let fits = |a: P2, lead: f64| {
        points
            .iter()
            .all(|(p, n)| (sideways(p, n) + a[0] * n[1] - a[1] * n[0] - lead * n[2]).abs() < reach)
    };
    if steep {
        let rows: Vec<_> = points
            .iter()
            .map(|(p, n)| ([n[2]], sideways(p, n)))
            .collect();
        let [lead] = solve(&rows)?;
        // A face that is only turned doesn't move along at all.
        let winds = |lead: f64| lead.abs() * TAU > 1e-3 * far;
        if fits([0.; 2], lead) {
            return winds(lead).then_some(Run {
                aside: [0.; 2],
                lead: Some(lead),
            });
        }
        let rows: Vec<_> = points
            .iter()
            .map(|(p, n)| ([-n[1], n[0], n[2]], sideways(p, n)))
            .collect();
        let [a, b, lead] = solve(&rows)?;
        (winds(lead) && fits([a, b], lead)).then_some(Run {
            aside: [a, b],
            lead: Some(lead),
        })
    } else {
        if fits([0.; 2], 0.) {
            return Some(Run {
                aside: [0.; 2],
                lead: None,
            });
        }
        let rows: Vec<_> = points
            .iter()
            .map(|(p, n)| ([-n[1], n[0]], sideways(p, n)))
            .collect();
        let aside = solve(&rows)?;
        fits(aside, 0.).then_some(Run { aside, lead: None })
    }
}

/// The faces of one thread.
#[derive(Clone)]
struct Found {
    line: Line,
    /// Along the axis for each radian, positive for a right-handed thread.
    lead: f64,
    /// Whether it is on the outside of the part.
    outside: bool,
    crest: f64,
    /// Its full depth, which goes round and round.
    main: BTreeSet<usize>,
    /// Where it runs out, by the axis that it turns about there.
    ends: Vec<(P2, BTreeSet<usize>)>,
}

impl Found {
    fn pitch(&self) -> f64 {
        self.lead.abs() * TAU
    }

    /// Radius, and height above the helix.
    fn flat(&self, p: V3) -> P2 {
        let q = self.line.local(p);
        [q[0].hypot(q[1]), q[2] - self.lead * q[1].atan2(q[0])]
    }

    /// Height by whole turns, so as to be nearest to another.
    fn nearest(&self, l: f64, to: f64) -> f64 {
        l - ((l - to) / self.pitch()).round() * self.pitch()
    }

    fn removed(&self) -> BTreeSet<usize> {
        let ends = self.ends.iter().flat_map(|(_, faces)| faces);
        self.main.iter().chain(ends).copied().collect()
    }
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 2e-3 * a.abs().max(b.abs())
}

/// Whether the part has its material inside a cylinder, and its distance out.
fn cylinder(part: &Part, f: usize) -> Option<(&Frame, f64, bool)> {
    match &part.faces[f].surface {
        Surface::Cylinder { frame, radius } => {
            let n = part.face_normal(f, 0., 0.)?;
            let p = part.faces[f].surface.value(0., 0.);
            Some((frame, *radius, dot(n, sub(p, frame.origin)) > 0.))
        }
        _ => None,
    }
}

fn found(part: &Part, line: &Line, seed: usize) -> Option<Found> {
    let lead = run(part, seed, line)?.lead?;
    // Only faces that wind as the first does, and touch it or one another.
    let mut main = BTreeSet::from([seed]);
    let mut ends: Vec<(P2, BTreeSet<usize>)> = Vec::new();
    let mut round: Vec<usize> = Vec::new();
    // How well an axis is known from faces that turn about it.
    let near_axis = 2e-3 * (lead.abs() * TAU).max(1.);
    let mut to_do = vec![seed];
    while let Some(f) = to_do.pop() {
        for g in part.neighbours(f) {
            if main.contains(&g) || round.contains(&g) || ends.iter().any(|e| e.1.contains(&g)) {
                continue;
            }
            match &part.faces[g].surface {
                Surface::Cylinder { frame, .. } if line.shares(frame) => {
                    // Its crest or its root: its flanks tell which.
                    round.push(g);
                    if main.contains(&f) && is_root(part, line, &main, g)? {
                        to_do.push(g);
                    }
                }
                Surface::Freeform { .. } => {
                    let Some(r) = run(part, g, line) else {
                        continue;
                    };
                    if r.lead.is_some_and(|l| !close(l, lead)) {
                        continue;
                    }
                    if r.aside == [0.; 2] {
                        main.insert(g);
                    } else if let Some(e) = ends.iter_mut().find(|e| dist(e.0, r.aside) < near_axis)
                    {
                        e.1.insert(g);
                    } else {
                        ends.push((r.aside, BTreeSet::from([g])));
                    }
                    to_do.push(g);
                }
                _ => {}
            }
        }
    }
    let mut crest = None;
    for g in round {
        if is_root(part, line, &main, g)? {
            main.insert(g);
        } else {
            let (_, r, outside) = cylinder(part, g)?;
            match crest {
                None => crest = Some((r, outside)),
                Some((r2, o)) if (r - r2).abs() < 1e-6 && o == outside => {}
                Some(_) => return None,
            }
        }
    }
    // The root of a runout may be a cylinder that stands aside as well.
    for (aside, faces) in &mut ends {
        let more: Vec<usize> = faces
            .iter()
            .flat_map(|f| part.neighbours(*f))
            .filter(|g| match &part.faces[*g].surface {
                Surface::Cylinder { frame, .. } => {
                    let o = line.local(frame.origin);
                    norm(cross(line.z, frame.z)) < 1e-6
                        && dist([o[0], o[1]], *aside) < near_axis
                        && !main.contains(g)
                }
                _ => false,
            })
            .collect();
        faces.extend(more);
    }
    // Two of them may turn about one axis, at either end of the thread.
    let ends = ends
        .into_iter()
        .flat_map(|(aside, faces)| together(part, faces).into_iter().map(move |f| (aside, f)))
        .collect();
    let (crest, outside) = crest?;
    Some(Found {
        line: *line,
        lead,
        outside,
        crest,
        main,
        ends,
    })
}

/// Faces in groups that touch.
fn together(part: &Part, mut faces: BTreeSet<usize>) -> Vec<BTreeSet<usize>> {
    let mut out = Vec::new();
    while let Some(first) = faces.pop_first() {
        let mut group = BTreeSet::from([first]);
        let mut to_do = vec![first];
        while let Some(f) = to_do.pop() {
            for g in part.neighbours(f) {
                if faces.remove(&g) {
                    group.insert(g);
                    to_do.push(g);
                }
            }
        }
        out.push(group);
    }
    out
}

/// Whether a cylinder beside a thread's flanks is at the bottom of the groove.
fn is_root(part: &Part, line: &Line, flanks: &BTreeSet<usize>, g: usize) -> Option<bool> {
    let (_, r, outside) = cylinder(part, g)?;
    let mut span = [f64::MAX, f64::MIN];
    for f in flanks {
        if !matches!(part.faces[*f].surface, Surface::Freeform { .. }) {
            continue;
        }
        for e in part.face_edges(*f) {
            for p in &part.edges[e].samples {
                let q = line.local(*p);
                let r = q[0].hypot(q[1]);
                span = [span[0].min(r), span[1].max(r)];
            }
        }
    }
    let outer = (r - span[1]).abs() < (r - span[0]).abs();
    Some(outer != outside)
}

/// One stretch of a groove's profile, seen from one of its faces.
struct Stretch {
    ends: [usize; 2],
    piece: Piece,
}

/// The groove's profile, from one side of its mouth to the other.
fn profile(part: &Part, t: &Found) -> Option<Vec<Piece>> {
    // An edge that runs along the groove is one point of the profile.
    let mut corners: Vec<P2> = Vec::new();
    let mut mouth = BTreeSet::new();
    let mut of: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
    for f in &t.main {
        for e in part.face_edges(*f) {
            let others: Vec<usize> = part.edge_faces()[e]
                .iter()
                .copied()
                .filter(|g| g != f)
                .collect();
            let [g] = others[..] else { continue };
            let at_mouth = !t.main.contains(&g)
                && cylinder(part, g)
                    .is_some_and(|(w, r, _)| t.line.shares(w) && (r - t.crest).abs() < 1e-6);
            if !at_mouth && !t.main.contains(&g) {
                continue;
            }
            let seen: Vec<P2> = part.edges[e].samples.iter().map(|p| t.flat(*p)).collect();
            let first = *seen.first()?;
            let all: Vec<P2> = seen
                .iter()
                .map(|q| [q[0], t.nearest(q[1], first[1])])
                .collect();
            if all.iter().any(|q| dist(*q, first) > TRUE) {
                // Where one turn of a face carries on from another, or an end of the thread.
                continue;
            }
            #[allow(clippy::cast_precision_loss)]
            let n = all.len() as f64;
            let mean = [0, 1].map(|i| all.iter().map(|q| q[i]).sum::<f64>() / n);
            let same = corners
                .iter()
                .position(|c| dist(*c, [mean[0], t.nearest(mean[1], c[1])]) < 2. * TRUE);
            let k = same.unwrap_or(corners.len());
            if same.is_none() {
                corners.push(mean);
            }
            if at_mouth {
                mouth.insert(k);
            }
            of.entry(*f).or_default().insert(k);
        }
    }
    let mut stretches: Vec<Stretch> = Vec::new();
    for (f, ends) in &of {
        let ends: Vec<usize> = ends.iter().copied().collect();
        // An end of a thread may cut a face down to one edge.
        if ends.len() < 2 {
            continue;
        }
        let [a, b] = ends[..] else { return None };
        if stretches.iter().any(|s| s.ends == [a, b]) {
            continue;
        }
        stretches.push(Stretch {
            ends: [a, b],
            piece: stretch(part, t, *f, corners[a], corners[b])?,
        });
    }
    // From one side of the mouth to the other, through all of them.
    let [from, to]: [usize; 2] = mouth.into_iter().collect::<Vec<_>>().try_into().ok()?;
    let mut out: Vec<Piece> = Vec::new();
    let mut at = from;
    while at != to {
        let k = stretches.iter().position(|s| s.ends.contains(&at))?;
        let s = stretches.swap_remove(k);
        let piece = if s.ends[0] == at {
            s.piece
        } else {
            s.piece.reversed()
        };
        let up = out.last().map_or(0., |p| p.end[1] - piece.start[1]);
        out.push(raised(&piece, up));
        at = if s.ends[0] == at {
            s.ends[1]
        } else {
            s.ends[0]
        };
    }
    if !stretches.is_empty() {
        return None;
    }
    let first = out.first()?;
    if first.start[1] > out.last()?.end[1] {
        out = out.iter().rev().map(|p| p.reversed()).collect();
    }
    Some(out)
}

fn raised(p: &Piece, by: f64) -> Piece {
    let up = |q: P2| [q[0], q[1] + by];
    Piece {
        start: up(p.start),
        end: up(p.end),
        bow: p.bow.map(|b| Bow {
            centre: up(b.centre),
            ..b
        }),
        ..*p
    }
}

/// The line or arc that a face's profile is, between two corners.
fn stretch(part: &Part, t: &Found, f: usize, a: P2, b: P2) -> Option<Piece> {
    let line = |a: P2, b: P2| Piece::line(a, b);
    let Surface::Freeform { surface, .. } = &part.faces[f].surface else {
        // A cylinder is level. Which way round it goes from one corner to the other shows in
        // the middle of any triangle of it.
        let one = Part::new(vec![part.faces[f].clone()], part.edges.clone(), Vec::new());
        let mesh = one.mesh(0.1 * t.pitch(), 0.3).into_iter().next()?.ok()?;
        let big = (0..mesh.triangles.len())
            .max_by(|a, b| mesh.triangle_area(*a).total_cmp(&mesh.triangle_area(*b)))?;
        let uv = mesh.triangles[big].map(|i| mesh.uv[i]);
        let mean = |k: fn(&(f64, f64)) -> f64| uv.iter().map(k).sum::<f64>() / 3.;
        let within = t.flat(part.faces[f].surface.value(mean(|p| p.0), mean(|p| p.1)))[1];
        let up = (a[1] - within).rem_euclid(t.pitch());
        let on = (b[1] - within).rem_euclid(t.pitch());
        // The first corner above it, and the last below.
        let (up, on) = if up < on {
            (up, on - t.pitch())
        } else {
            (up - t.pitch(), on)
        };
        return Some(line([a[0], within + up], [b[0], within + on]));
    };
    let samples = crate::plain::samples(surface, 12);
    let points: Vec<P2> = samples.iter().map(|(p, _)| t.flat(*p)).collect();
    // No face of a groove is half a pitch from its middle to one side.
    let (u0, u1, v0, v1) = surface.domain();
    let middle = t.flat(surface.value(f64::midpoint(u0, u1), f64::midpoint(v0, v1)));
    let level = |p: P2| [p[0], t.nearest(p[1], middle[1])];
    let points: Vec<P2> = points.into_iter().map(level).collect();
    let (a, b) = (level(a), level(b));
    let chord = [b[0] - a[0], b[1] - a[1]];
    let l = chord[0].hypot(chord[1]);
    if l < 2. * TRUE {
        return None;
    }
    let off = |p: &P2| ((p[0] - a[0]) * chord[1] - (p[1] - a[1]) * chord[0]) / l;
    if points.iter().all(|p| off(p).abs() < TRUE / 2.) {
        return Some(line(a, b));
    }
    let far = points
        .iter()
        .max_by(|p, q| off(p).abs().total_cmp(&off(q).abs()))?;
    let centre = centre(a, *far, b)?;
    let r = dist(centre, a);
    if points
        .iter()
        .any(|p| (dist(*p, centre) - r).abs() > TRUE / 2.)
    {
        return None;
    }
    let turn = chord[0] * (far[1] - a[1]) - chord[1] * (far[0] - a[0]);
    Some(Piece {
        bow: Some(Bow {
            centre,
            ccw: turn < 0.,
        }),
        ..line(a, b)
    })
}

/// The centre of the circle through three points.
fn centre(a: P2, b: P2, c: P2) -> Option<P2> {
    let (b, c) = ([b[0] - a[0], b[1] - a[1]], [c[0] - a[0], c[1] - a[1]]);
    let d = 2. * (b[0] * c[1] - b[1] * c[0]);
    let (bb, cc) = (b[0] * b[0] + b[1] * b[1], c[0] * c[0] + c[1] * c[1]);
    (d.abs() > 1e-12).then(|| {
        [
            a[0] + (c[1] * bb - b[1] * cc) / d,
            a[1] + (b[0] * cc - c[0] * bb) / d,
        ]
    })
}

/// How a groove is drawn where it is outside the part.
#[derive(Clone, Copy)]
struct Room {
    /// It reaches well past the crest, which a fine thread on a wide bar needs: its long edges
    /// pass so close to the crest otherwise that PartUp may not tell them apart.
    wide: bool,
    /// It goes on for whole turns once it has left the part.
    long: bool,
}

impl Room {
    /// The easiest to build and read first, then those that fit beside other parts of the body.
    const ALL: [Room; 4] = [
        Room {
            wide: true,
            long: true,
        },
        Room {
            wide: true,
            long: false,
        },
        Room {
            wide: false,
            long: true,
        },
        Room {
            wide: false,
            long: false,
        },
    ];
}

/// The profile closed beyond the mouth, clear of the turns beside it.
fn closed(t: &Found, open: &[Piece], room: Room) -> Option<Loop> {
    let (first, last) = (open.first()?, open.last()?);
    // How far each side moves along the axis for each mm outward.
    let slope = |p: &Piece| {
        let d = [p.end[0] - p.start[0], p.end[1] - p.start[1]];
        (p.bow.is_none() && d[0].abs() > 0.02 * d[1].abs()).then(|| d[1] / d[0])
    };
    let way = if t.outside { 1. } else { -1. };
    let (low, high) = (slope(first)? * way, slope(last)? * way);
    let land = t.pitch() - (last.end[1] - first.start[1]);
    if land < 1e-3 * t.pitch() {
        return None;
    }
    let widens = high - low;
    let (want, share) = if room.wide {
        ((0.1 * t.pitch()).max(0.03 * t.crest), 0.7)
    } else {
        (0.1 * t.pitch(), 0.4)
    };
    let beyond = if widens > 0. {
        want.min(share * land / widens)
    } else {
        want
    };
    if !t.outside && beyond > 0.5 * t.crest {
        return None;
    }
    let from = [first.start[0] + way * beyond, first.start[1] + low * beyond];
    let to = [last.end[0] + way * beyond, last.end[1] + high * beyond];
    let mut pieces = open.to_vec();
    let n = pieces.len() - 1;
    pieces[0].start = from;
    pieces[n].end = to;
    pieces.push(Piece::line(to, from));
    Some(Loop { pieces })
}

/// Where a thread starts to run out: the angle round the axis, and which turn it is on.
struct Joint {
    angle: f64,
    level: f64,
    aside: f64,
    onward: bool,
}

fn joint(part: &Part, t: &Found, open: &[Piece], end: &(P2, BTreeSet<usize>)) -> Option<Joint> {
    let shared: Vec<usize> = end
        .1
        .iter()
        .flat_map(|f| part.face_edges(*f))
        .filter(|e| part.edge_faces()[*e].iter().any(|g| t.main.contains(g)))
        .collect();
    let points: Vec<V3> = shared
        .iter()
        .flat_map(|e| &part.edges[*e].samples)
        .map(|p| t.line.local(*p))
        .collect();
    let first = points.first()?;
    let angle = first[1].atan2(first[0]);
    let out = [angle.cos(), angle.sin()];
    // They all lie on one plane through both axes.
    let across = |p: P2| p[1] * out[0] - p[0] * out[1];
    let aside = end.0[0] * out[0] + end.0[1] * out[1];
    if across(end.0).abs() > 2e-3 * t.pitch().max(1.)
        || points.iter().any(|p| across([p[0], p[1]]).abs() > TRUE)
    {
        return None;
    }
    let level = points.iter().find_map(|p| {
        let l = p[2] - t.lead * angle;
        open.iter().find_map(|piece| {
            let turn = ((l - piece.at(0.5)[1]) / t.pitch()).round() * t.pitch();
            (piece.distance([p[0].hypot(p[1]), l - turn]).0 < 2. * TRUE).then_some(turn)
        })
    })?;
    // Which way it goes on from there.
    let mut angles = 0.;
    for f in &end.1 {
        for e in part.face_edges(*f) {
            for p in &part.edges[e].samples {
                let q = t.line.local(*p);
                let d = [q[0] - end.0[0], q[1] - end.0[1]];
                angles += (d[1] * out[0] - d[0] * out[1]).atan2(d[0] * out[0] + d[1] * out[1]);
            }
        }
    }
    Some(Joint {
        angle,
        level: level + t.lead * angle,
        aside,
        onward: (angles > 0.) == (t.lead > 0.),
    })
}

/// The groove that a thread was cut with, from where each sweep of it starts.
fn cut_with(part: &Part, t: &Found, room: Room, unit_of: f64) -> Option<Vec<Groove>> {
    let open = profile(part, t)?;
    let outline = closed(t, &open, room)?;
    let joints: Vec<Joint> = t
        .ends
        .iter()
        .map(|e| joint(part, t, &open, e))
        .collect::<Option<_>>()?;
    let (lo, hi) = outline.bounds();
    let heights = t.main.iter().flat_map(|f| {
        part.face_edges(*f)
            .into_iter()
            .flat_map(|e| part.edges[e].samples.iter().map(|p| t.line.local(*p)[2]))
    });
    let (low, high) = heights.fold((f64::MAX, f64::MIN), |(a, b), z| (a.min(z), b.max(z)));
    // Whole turns, to where the groove has left the part, or no more than it takes.
    let pitch = t.pitch();
    let clear = |far: f64| {
        let turns = far / pitch + 0.01;
        if !room.long {
            (turns * 16.).ceil() / 16.
        } else {
            turns.ceil().max(1.)
        }
    };
    let up = joints.iter().find(|j| j.onward);
    let down = joints.iter().find(|j| !j.onward);
    if joints.len() > 2 || joints.len() == 2 && (up.is_none() || down.is_none()) {
        return None;
    }
    let half = |j: &Joint| Sweep {
        aside: j.aside,
        onward: j.onward,
        turns: 0.5,
    };
    // A count that is off a round one by the noise of a fit can fail in PartUp where the round
    // one doesn't.
    let round = |turns: f64| {
        let near = (turns * 1e6).round() / 1e6;
        if (turns - near).abs() < 1e-8 {
            near
        } else {
            turns
        }
    };
    let main = |onward: bool, turns: f64| Sweep {
        aside: 0.,
        onward,
        turns: round(turns),
    };
    let sketched: Vec<(f64, f64, Vec<Sweep>)> = match (down, up) {
        (Some(d), Some(u)) => {
            let turns = (u.level - d.level) / pitch;
            if turns <= 0. {
                return None;
            }
            vec![
                (d.angle, d.level, vec![main(true, turns), half(d)]),
                (u.angle, u.level, vec![half(u)]),
            ]
        }
        (None, Some(u)) => {
            let turns = clear(u.level + hi[1] - low);
            vec![(u.angle, u.level, vec![main(false, turns), half(u)])]
        }
        (Some(d), None) => {
            let turns = clear(high - d.level - lo[1]);
            vec![(d.angle, d.level, vec![main(true, turns), half(d)])]
        }
        (None, None) => {
            let start = (low - hi[1]) / pitch - 0.01;
            let start = if !room.long { start } else { start.floor() };
            let angle = start.rem_euclid(1.) * TAU * t.lead.signum();
            let start = start * pitch;
            vec![(angle, start, vec![main(true, clear(high - start - lo[1]))])]
        }
    };
    let middle = f64::midpoint(open.first()?.start[1], open.last()?.end[1]);
    let pieces = outline.pieces.iter().map(|p| raised(p, -middle));
    let outline = Loop {
        pieces: pieces.collect(),
    };
    sketched
        .into_iter()
        .map(|(angle, level, sweeps)| {
            let out = unit(add(
                scale(t.line.x, angle.cos()),
                scale(t.line.y, angle.sin()),
            ))?;
            Some(tidied(
                &Groove {
                    origin: along(t.line.origin, t.line.z, level + middle),
                    axis: t.line.z,
                    out,
                    pitch,
                    left: t.lead < 0.,
                    outline: outline.clone(),
                    sweeps,
                },
                unit_of,
            ))
        })
        .collect()
}

/// The groove without the noise of splines that only stand for a helix, some 1e-5 mm from it. It
/// is this one that is checked. `unit_of` is how many steps there are to a millimetre, for a pitch of
/// one or more.
fn tidied(g: &Groove, unit_of: f64) -> Groove {
    let unit_of = unit_of / 10f64.powf(g.pitch.log10().floor().min(0.));
    let short = |v: f64| (v * unit_of).round() / unit_of + 0.;
    let square = |d: V3| {
        let d = d.map(|v| if v.abs() < 1e-5 { 0. } else { v });
        unit(d).unwrap_or(d)
    };
    let ends = |p: &Piece| [p.start.map(short), p.end.map(short)];
    let pieces = g.outline.pieces.iter().map(|p| {
        let [start, end] = ends(p);
        let bow = p.bow.and_then(|b| {
            Some(Bow {
                centre: centre(start, p.at(0.5).map(short), end)?,
                ..b
            })
        });
        Piece {
            start,
            end,
            bow,
            ..*p
        }
    });
    let sweeps = g.sweeps.iter().map(|s| Sweep {
        aside: short(s.aside),
        ..*s
    });
    Groove {
        origin: g.origin.map(short),
        axis: square(g.axis),
        out: square(g.out),
        // An error in this adds up, turn by turn.
        pitch: (g.pitch * unit_of * 10.).round() / (unit_of * 10.),
        left: g.left,
        outline: Loop {
            pieces: pieces.collect(),
        },
        sweeps: sweeps.collect(),
    }
}

/// Whether two faces lie on one surface that turns about a line.
fn same_surface(line: &Line, a: &Surface, b: &Surface) -> bool {
    let level = |f: &Frame| line.local(f.origin)[2];
    let near = |a: f64, b: f64| (a - b).abs() < 1e-6;
    match (a, b) {
        (Surface::Plane { frame: a }, Surface::Plane { frame: b }) => near(level(a), level(b)),
        (Surface::Cylinder { radius: a, .. }, Surface::Cylinder { radius: b, .. }) => near(*a, *b),
        (
            Surface::Cone {
                frame: a,
                radius: ra,
                semi_angle: sa,
            },
            Surface::Cone {
                frame: b,
                radius: rb,
                semi_angle: sb,
            },
        ) => {
            // How wide each is, level with the line's origin.
            let wide = |f: &Frame, r: f64, s: f64| {
                let slope = s.tan() * dot(f.z, line.z).signum();
                [r - level(f) * slope, slope]
            };
            let (a, b) = (wide(a, *ra, *sa), wide(b, *rb, *sb));
            near(a[0], b[0]) && near(a[1], b[1])
        }
        _ => false,
    }
}

/// Whether a surface turns about a line.
fn turns_about(line: &Line, s: &Surface) -> bool {
    match s {
        Surface::Plane { frame } => norm(cross(line.z, frame.z)) < 1e-6,
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => line.shares(frame),
        _ => false,
    }
}

/// A circle about a thread's axis: which axis, and its level and radius, to 1e-5 mm.
type Ring = (usize, i64, i64);

#[allow(clippy::cast_possible_truncation)]
fn ring(threads: &[Found], edge: &Edge) -> Option<Ring> {
    let Curve::Circle { frame, radius } = &edge.curve else {
        return None;
    };
    let k = threads.iter().position(|t| t.line.shares(frame))?;
    let whole = |v: f64| (v * 1e5).round() as i64;
    let level = threads[k].line.local(frame.origin)[2];
    Some((k, whole(level), whole(*radius)))
}

/// How far round the axis an edge goes, from its start.
fn goes_round(line: &Line, edge: &Edge) -> f64 {
    let at = |p: &V3| {
        let q = line.local(*p);
        q[1].atan2(q[0])
    };
    edge.samples
        .windows(2)
        .map(|w| (at(&w[1]) - at(&w[0]) + PI).rem_euclid(TAU) - PI)
        .sum()
}

/// A thread's faces, with any scrap that a runout may stop at: all of it is on the crest but for
/// rounding.
fn with_scraps(part: &Part, t: &Found, reach: f64) -> BTreeSet<usize> {
    let mut removed = t.removed();
    let on_crest = |f: usize| {
        cylinder(part, f).is_some_and(|(w, r, _)| t.line.shares(w) && (r - t.crest).abs() < 1e-6)
    };
    let scraps: Vec<usize> = removed
        .iter()
        .flat_map(|f| part.neighbours(*f))
        .filter(|g| {
            !removed.contains(g)
                && !on_crest(*g)
                && part
                    .neighbours(*g)
                    .iter()
                    .all(|h| removed.contains(h) || on_crest(*h))
                && part.face_edges(*g).iter().all(|e| {
                    part.edges[*e].samples.iter().all(|p| {
                        let q = t.line.local(*p);
                        (q[0].hypot(q[1]) - t.crest).abs() < reach
                    })
                })
        })
        .collect();
    removed.extend(scraps);
    removed
}

/// The part with the faces that its threads cut into made whole again.
fn healed(part: &Part, threads: &[Found], reach: f64) -> Option<(Vec<u8>, Part)> {
    let each: Vec<_> = threads
        .iter()
        .map(|t| with_scraps(part, t, reach))
        .collect();
    let mut removed: BTreeSet<usize> = each.iter().flatten().copied().collect();
    let gone: BTreeSet<usize> = removed.iter().flat_map(|f| part.face_edges(*f)).collect();
    let mut faces = part.faces.clone();
    let mut edges = part.edges.clone();
    let mut vertex = 1 + edges.iter().map(|e| e.vertices.0.max(e.vertices.1)).max()?;
    let mut whole: BTreeMap<Ring, usize> = BTreeMap::new();
    // What each cut into, by which of them did.
    let mut left: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
    for (k, faces) in each.iter().enumerate() {
        for e in faces.iter().flat_map(|f| part.face_edges(*f)) {
            for g in part.edge_faces()[e].iter().filter(|g| !removed.contains(g)) {
                left.entry(*g).or_default().insert(k);
            }
        }
    }
    while let Some((first, mut by)) = left.pop_first() {
        let line = threads[*by.first()?].line;
        if !turns_about(&line, &part.faces[first].surface) {
            return None;
        }
        let same = |f: usize| {
            turns_about(&line, &part.faces[f].surface)
                && same_surface(&line, &part.faces[first].surface, &part.faces[f].surface)
        };
        // One thread may leave several pieces of a surface. Level ends of two bolts are two.
        let mut group = vec![first];
        while let Some(f) = left
            .iter()
            .find(|(f, to)| !to.is_disjoint(&by) && same(**f))
            .map(|(f, _)| *f)
        {
            by.extend(left.remove(&f)?);
            group.push(f);
        }
        let mut k = 0;
        while k < group.len() {
            for g in part.neighbours(group[k]) {
                if !group.contains(&g) && !removed.contains(&g) && same(g) {
                    group.push(g);
                    left.remove(&g);
                }
            }
            k += 1;
        }
        let loops = whole_loops(part, threads, &group, &gone, |ring, edge, turn| {
            let e = *whole.entry(ring).or_insert_with(|| {
                edges.push(circle(&threads[ring.0].line, edge, vertex));
                vertex += 1;
                edges.len() - 1
            });
            (e, turn > 0.)
        })?;
        let mut face = Face::new(part.faces[first].surface.clone(), loops);
        face.reversed = part.faces[first].reversed;
        faces[first] = face;
        removed.extend(&group[1..]);
    }
    let kept: Vec<usize> = part.solids[0]
        .faces
        .iter()
        .copied()
        .filter(|f| !removed.contains(f))
        .collect();
    let after = Part::new(faces, edges, vec![brep::Solid::new(kept)]);
    let bytes = solid::extract(&after, 0).ok()?;
    let after = quiddity::read_step(&bytes).ok()?;
    (after.solids.len() == 1 && after.solid_is_geometrically_valid(0)).then_some((bytes, after))
}

/// A whole circle, where an arc of it was left.
fn circle(line: &Line, arc: &Edge, vertex: usize) -> Edge {
    let Curve::Circle { frame, radius } = &arc.curve else {
        return arc.clone();
    };
    let middle = along(line.origin, line.z, line.local(frame.origin)[2]);
    let frame = Frame::new(middle, line.x, line.y, line.z);
    let samples: Vec<V3> = (0..=32)
        .map(|k| {
            let a = TAU * f64::from(k) / 32.;
            frame.to_world([radius * a.cos(), radius * a.sin(), 0.])
        })
        .collect();
    let start = samples[0];
    let curve = Curve::Circle {
        frame,
        radius: *radius,
    };
    Edge::new(curve, start, start, (vertex, vertex), true, samples)
}

/// The outlines of some faces of one surface as one face, with the circles that a thread broke
/// made whole, or none if it broke anything else.
fn whole_loops(
    part: &Part,
    threads: &[Found],
    group: &[usize],
    gone: &BTreeSet<usize>,
    mut mend: impl FnMut(Ring, &Edge, f64) -> (usize, bool),
) -> Option<Vec<brep::Loop>> {
    let mut loops = Vec::new();
    let mut loose: Vec<(usize, bool)> = Vec::new();
    let uses = group.iter().flat_map(|f| &part.faces[*f].loops);
    let uses: Vec<usize> = uses.flat_map(|l| l.edges.iter().map(|e| e.0)).collect();
    // A seam, or a line between two halves of the surface.
    let within = |e: usize| uses.iter().filter(|u| **u == e).count() > 1;
    for l in group.iter().flat_map(|f| &part.faces[*f].loops) {
        if l.edges.iter().any(|e| gone.contains(&e.0) || within(e.0)) {
            let kept = l
                .edges
                .iter()
                .filter(|e| !gone.contains(&e.0) && !within(e.0));
            loose.extend(kept);
        } else {
            loops.push(l.clone());
        }
    }
    let mut rings: BTreeMap<Ring, Vec<(usize, bool)>> = BTreeMap::new();
    let mut rest = Vec::new();
    for (e, way) in loose {
        match ring(threads, &part.edges[e]) {
            Some(r) => rings.entry(r).or_default().push((e, way)),
            None => rest.push((e, way)),
        }
    }
    for (ring, arcs) in rings {
        let turn = |(e, way): &(usize, bool)| {
            let a = goes_round(&threads[ring.0].line, &part.edges[*e]);
            if *way { a } else { -a }
        };
        let turns: Vec<f64> = arcs.iter().map(turn).collect();
        if turns.iter().any(|a| a.signum() != turns[0].signum()) {
            return None;
        }
        let round: f64 = turns.iter().sum();
        if round.abs() > TAU + 1e-6 {
            return None;
        }
        if round.abs() > TAU - 1e-6 {
            loops.push(brep::Loop::new(chained(part, arcs)?));
        } else {
            loops.push(brep::Loop::new(vec![mend(
                ring,
                &part.edges[arcs[0].0],
                turns[0],
            )]));
        }
    }
    if !rest.is_empty() {
        return None;
    }
    // The outer one first.
    let wide = |l: &brep::Loop| {
        let edges = l.edges.iter().filter_map(|e| part.edges.get(e.0));
        let points: Vec<V3> = edges.flat_map(|e| e.samples.iter().copied()).collect();
        let far = |i: usize| {
            let of = points.iter().map(|p| p[i]);
            of.clone().fold(f64::MIN, f64::max) - of.fold(f64::MAX, f64::min)
        };
        norm([far(0), far(1), far(2)])
    };
    loops.sort_by(|a, b| wide(b).total_cmp(&wide(a)));
    Some(loops)
}

/// Edges in the order that they follow one another.
fn chained(part: &Part, mut loose: Vec<(usize, bool)>) -> Option<Vec<(usize, bool)>> {
    let ends = |(e, way): (usize, bool)| {
        let (a, b) = part.edges[e].vertices;
        if way { (a, b) } else { (b, a) }
    };
    let mut out = vec![loose.pop()?];
    while !loose.is_empty() {
        let at = ends(*out.last()?).1;
        let k = loose.iter().position(|e| ends(*e).0 == at)?;
        out.push(loose.swap_remove(k));
    }
    (ends(*out.last()?).1 == ends(out[0]).0).then_some(out)
}

/// Points on both sides of every face.
fn beside(meshes: &[FaceMesh], step: f64) -> Vec<V3> {
    let mut out = Vec::new();
    for m in meshes {
        let n = m.triangles.len();
        for t in (0..n).step_by((n / 24).max(1)) {
            let [a, b, c] = m.triangles[t].map(|i| m.points[i]);
            let Some(normal) = unit(cross(sub(b, a), sub(c, a))) else {
                continue;
            };
            let centre = scale(add(add(a, b), c), 1. / 3.);
            // The corners are on the face itself, however much it bends.
            for p in [a, centre] {
                for d in [step, -step, 10. * step, -10. * step] {
                    out.push(along(p, normal, d));
                }
            }
        }
    }
    out
}

/// A part held against the plain one that its grooves are to be cut into.
struct Compared<'a> {
    was: Classifier<'a>,
    is: Classifier<'a>,
    /// Beside the faces of both, with whether each has material there.
    points: Vec<(V3, bool, bool)>,
    step: f64,
    hair: f64,
}

impl<'a> Compared<'a> {
    fn new(part: &'a Part, plain: &'a Part, size: f64, hair: f64) -> Self {
        let step = (size * 1e-4).clamp(2e-3, 0.05);
        let mesh = |p: &Part| -> Vec<FaceMesh> {
            p.mesh(size * 1e-3, 0.3)
                .into_iter()
                .filter_map(Result::ok)
                .collect()
        };
        let mut points = beside(&mesh(part), step);
        points.extend(beside(&mesh(plain), step));
        let mut out = Compared {
            was: Classifier::new(part),
            is: Classifier::new(plain),
            points: Vec::new(),
            step,
            hair,
        };
        out.points = points
            .into_iter()
            .filter_map(|p| Some((p, out.had(p)?, out.has(p)?)))
            .collect();
        out
    }

    fn state(c: &Classifier, p: V3) -> Option<bool> {
        match c.classify(p) {
            State::In => Some(true),
            State::Out => Some(false),
            _ => None,
        }
    }

    fn had(&self, p: V3) -> Option<bool> {
        Self::state(&self.was, p)
    }

    fn has(&self, p: V3) -> Option<bool> {
        Self::state(&self.is, p)
    }

    /// How many points the part and the plain one less its grooves agree at, if they do at them
    /// all.
    fn agree(&self, grooves: &[Groove]) -> Option<usize> {
        let held = |p: V3| grooves.iter().any(|g| g.holds(p));
        // Only by rounding, if it's right a hair to one side.
        let by_a_hair = |p: V3| {
            (0..6).any(|k| {
                let mut q = p;
                q[k / 2] += if k % 2 == 0 { self.hair } else { -self.hair };
                let (Some(had), Some(has)) = (self.had(q), self.has(q)) else {
                    return true;
                };
                had == (has && !held(q))
            })
        };
        let right = |(p, had, has): (V3, bool, bool)| had == (has && !held(p)) || by_a_hair(p);
        if !self.points.iter().all(|p| right(*p)) {
            return None;
        }
        let mut count = self.points.len();
        for p in grooves.iter().flat_map(|g| g.points(self.step)) {
            let (Some(had), Some(has)) = (self.had(p), self.has(p)) else {
                continue;
            };
            if !right((p, had, has)) {
                return None;
            }
            count += 1;
        }
        Some(count)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A groove a little out in any way isn't the one that the part was cut with.
    #[test]
    fn a_groove_must_be_the_right_one() {
        let bytes = std::fs::read("tests/fixtures/threaded_stud.step").unwrap();
        let part = quiddity::read_step(&bytes).unwrap();
        let solid = Solid::new(part);
        let plain = unthreaded(&solid).unwrap();
        let b = solid.part.bounds();
        let size = norm(sub(b.max, b.min));
        let check = Compared::new(&solid.part, &plain.solid.part, size, size * 5e-5);
        let agrees = |change: fn(&mut Groove)| {
            let mut grooves = plain.grooves.clone();
            grooves.iter_mut().for_each(change);
            check.agree(&grooves).is_some()
        };
        assert!(agrees(|_| ()));
        assert!(!agrees(|g| g.pitch *= 1.01));
        assert!(!agrees(|g| g.left = !g.left));
        assert!(!agrees(|g| g.origin[2] += 0.05));
        assert!(!agrees(|g| g.outline.pieces[1].start[0] -= 0.05));
        assert!(!agrees(|g| g
            .sweeps
            .iter_mut()
            .for_each(|s| s.aside *= 1.2)));
        assert!(!agrees(|g| g.sweeps.retain(|s| s.aside == 0.)));
    }
}
