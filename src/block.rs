//! Plans a part as extrudes and cuts along the axes, with its holes and edges as features.

use crate::boxed::{self, Trim};
use crate::flat::{Bow, Loop, Named, Piece, dist};
use crate::loft::{self, Loft};
use crate::plan::{Axis, tidy};
use crate::profile::{JOIN, P2};
use crate::recognised::{Countersink, FoundHole, Recognised, V3};
use crate::sheet::{self, Slant};
use crate::solid::{
    Close, Rim, Slab, Solid, Stance, Stock, across, along, direction, flatten, lift, slabs,
};
use crate::tube::{self, Tube};
use crate::turned::{self, Turned, turned};
use quiddity::kernel::classify::{Classifier, State};
use quiddity::kernel::geom::{Surface, add, cross, dot, norm, scale, sub};
use serde::Serialize;
use std::cell::{OnceCell, RefCell};
use std::collections::{BTreeMap, BTreeSet, HashMap};

/// The body, trimmed, and its edges, then cuts from its sides and theirs, then holes. Each acts on
/// what is there before it.
#[derive(Clone, Debug, Serialize)]
pub struct Block {
    pub solids: Vec<Prism>,
    /// Stacked planar-sided ruled lofts along a principal axis.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub lofts: Vec<Loft>,
    /// Bent rods or hollow tubes combined with extrudes, cuts, or holes.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub tubes: Vec<Tube>,
    /// Panels of folded sheet that lean.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub slants: Vec<Slant>,
    /// Every edge of the first solid, a box, has this radius.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rounded: Option<f64>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub trims: Vec<Trim>,
    /// Turned shapes that the body is trimmed to.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub crowns: Vec<Turned>,
    pub edges: Vec<Edges>,
    pub cuts: Vec<Prism>,
    pub cut_edges: Vec<Edges>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub turned: Vec<Turned>,
    pub holes: Vec<Holes>,
    pub lo: V3,
    pub hi: V3,
}

/// An outline carried along an axis, which adds material or removes it.
#[derive(Clone, Debug, Serialize)]
pub struct Prism {
    pub adds: bool,
    pub axis: Axis,
    pub lo: f64,
    pub hi: f64,
    pub outline: Loop,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub voids: Vec<Loop>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub named: Option<Named>,
}

/// Chamfers or rounds of one size.
#[derive(Clone, Debug, Serialize)]
pub struct Edges {
    pub convex: bool,
    pub round: bool,
    /// Sizes along the wall and across the cap.
    pub along: f64,
    pub across: f64,
    pub runs: Vec<Run>,
}

/// The edges of one cap.
#[derive(Clone, Debug, Serialize)]
pub struct Run {
    pub axis: Axis,
    pub height: f64,
    pub up: bool,
    pub pieces: Vec<Piece>,
    /// The extrude whose whole rim this is.
    pub rim_of: Option<usize>,
}

/// Holes of one size, drilled the same way from one plane.
#[derive(Clone, Debug, Serialize)]
pub struct Holes {
    pub mouth: Mouth,
    /// The way that the drill goes.
    pub into: V3,
    pub at: Vec<V3>,
    pub diameter: f64,
    /// `None` goes right through.
    pub depth: Option<f64>,
    pub counterbore: Option<[f64; 2]>,
    /// Diameter and included angle in degrees.
    pub countersink: Option<[f64; 2]>,
    pub point: Option<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Mouth {
    /// The end of an extrude.
    End { of: usize, up: bool },
    /// The floor of a cut.
    Floor { of: usize },
    /// Anywhere with nothing above it.
    Open,
    /// Material stands above it, so it's cut as a cylinder of known length.
    Covered,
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
            + self.lofts.iter().map(Loft::parts).sum::<usize>()
            + self.tubes.iter().map(|t| t.along.len()).sum::<usize>()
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
            + self.slants.len()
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
        let mut inside = self.stock_holds(p);
        inside = trimmed(&self.edges, p, inside, |q| self.stock_holds(q))?;
        inside = drawn(&self.cuts, p, inside);
        inside = trimmed(&self.cut_edges, p, inside, |q| {
            let base = trimmed(&self.edges, q, self.stock_holds(q), |c| self.stock_holds(c))
                .unwrap_or(true);
            drawn(&self.cuts, q, base)
        })?;
        inside = inside && !self.turned.iter().any(|t| !t.adds && t.holds(p));
        for h in &self.holes {
            inside = inside && !h.at.iter().any(|a| h.empties(sub(p, *a)));
        }
        Some(inside)
    }

    fn stock_holds(&self, p: V3) -> bool {
        drawn(&self.solids, p, false)
            && !self
                .rounded
                .is_some_and(|r| boxed::beyond_rounds(self.lo, self.hi, r, p))
            && self.trims.iter().all(|t| t.keeps(p))
            && self.crowns.iter().all(|t| t.holds(p))
            || self.lofts.iter().any(|l| l.holds(p))
            || self.tubes.iter().any(|t| t.holds(p))
            || self.slants.iter().any(|s| s.holds(p))
            || self.turned.iter().any(|t| t.adds && t.holds(p))
    }

    fn body_holds(&self, p: V3) -> bool {
        drawn(&self.cuts, p, self.stock_holds(p))
            && !self.turned.iter().any(|t| !t.adds && t.holds(p))
    }

    /// Whether a disc lies wholly in the open.
    fn clear(&self, at: V3, way: V3, radius: f64) -> bool {
        disc(at, way, radius).all(|p| !self.body_holds(p))
    }

    /// Whether any material lies in a cylinder that starts at a point.
    pub fn meets(&self, from: V3, way: V3, radius: f64) -> bool {
        let (x, y) = square_to(way);
        let reach = norm(sub(self.hi, self.lo));
        (1..400).any(|i| {
            let c = along(from, way, reach * f64::from(i) / 400. + 1e-3);
            (0..9).any(|k| {
                let (s, co) = (f64::from(k) * std::f64::consts::FRAC_PI_4).sin_cos();
                let r = if k == 8 { 0. } else { radius * 0.98 };
                self.body_holds(add(c, add(scale(x, r * co), scale(y, r * s))))
            })
        })
    }
}

/// The middle of a disc and points round its rim.
fn disc(at: V3, way: V3, radius: f64) -> impl Iterator<Item = V3> {
    let (x, y) = square_to(way);
    (0..=24).map(move |k| {
        let (s, c) = (f64::from(k) * std::f64::consts::PI / 12.).sin_cos();
        let r = if k == 24 { 0. } else { radius };
        add(at, add(scale(x, r * c), scale(y, r * s)))
    })
}

/// Whether there is material at a point once some extrudes and cuts are made.
fn drawn(prisms: &[Prism], p: V3, before: bool) -> bool {
    prisms.iter().fold(before, |inside, s| {
        let t = p[s.axis.index()];
        if s.lo <= t && t < s.hi && s.contains_uv(flatten(s.axis, p)) {
            s.adds
        } else {
            inside
        }
    })
}

fn trimmed(edges: &[Edges], p: V3, mut inside: bool, has_cap: impl Fn(V3) -> bool) -> Option<bool> {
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
                touched |= !end && d < reach;
                unsure |= end && d < reach * 1.5;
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
    fn empties(&self, rel: V3) -> bool {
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

/// Holes as they were found, but with any cone at the mouth as a countersink, and without
/// those that are only the round end of a longer opening, such as a keyhole. A slot that
/// runs into a hole looks the same, so `broken` ones may be kept.
fn whole_holes(found: &Recognised, solid: &Solid, broken: bool) -> Vec<FoundHole> {
    let mut out = Vec::new();
    for h in &found.holes {
        let axis = h.hole.axis;
        let runs_on = |f: &usize| {
            solid.neighbours(*f).into_iter().any(|n| {
                !h.faces.contains(&n)
                    && matches!(&solid.part.faces[n].surface, Surface::Plane { frame }
                        if dot(frame.z, axis).abs() < 1e-6)
                    && solid.part.shared_edges(*f, n).iter().any(|e| {
                        let e = &solid.part.edges[*e];
                        let d = sub(e.end, e.start);
                        norm(d) > JOIN && dot(d, axis).abs() > (1. - 1e-9) * norm(d)
                    })
            })
        };
        if !broken && h.faces.iter().any(runs_on) {
            continue;
        }
        let mut h = h.clone();
        let plain = h.hole.csink.is_none()
            && h.hole.cbore.is_none()
            && h.hole.spotface.is_none()
            && h.hole.mouth_chamfers.is_empty();
        if plain {
            h.hole.csink = sink(&h, solid);
            h.faces
                .extend(h.hole.csink.iter().flat_map(|c| &c.faces).copied());
        }
        out.push(h);
    }
    out
}

/// The cone that a plain hole's mouth opens into, if there is one all the way round.
fn sink(h: &FoundHole, solid: &Solid) -> Option<Countersink> {
    let (axis, at) = (h.hole.axis, h.hole.location);
    let deep = |p: V3| dot(sub(p, at), axis);
    let off = |p: V3| {
        let d = sub(p, at);
        norm(sub(d, scale(axis, dot(d, axis))))
    };
    let mut faces = BTreeSet::new();
    let mut angle = 0.;
    for n in h.faces.iter().flat_map(|f| solid.neighbours(*f)) {
        if let Surface::Cone {
            frame, semi_angle, ..
        } = &solid.part.faces[n].surface
            && dot(frame.z, axis).abs() > 1. - 1e-9
            && off(frame.origin) < JOIN
            && deep(solid.part.face_bounds(n).centre()) < 0.
        {
            faces.insert(n);
            angle = semi_angle.abs();
        }
    }
    let edges = || {
        faces
            .iter()
            .flat_map(|f| &solid.part.faces[*f].loops)
            .flat_map(|l| &l.edges)
            .flat_map(|(e, _)| &solid.part.edges[*e].samples)
            .copied()
    };
    let far = edges().map(deep).fold(0., f64::min);
    let rim: Vec<V3> = edges().filter(|p| (deep(*p) - far).abs() < JOIN).collect();
    let wide = rim.iter().map(|p| off(*p)).fold(0., f64::max);
    // A mouth that isn't flat has no one diameter.
    if faces.is_empty() || far > -JOIN || rim.iter().any(|p| (off(*p) - wide).abs() > JOIN) {
        return None;
    }
    Some(Countersink {
        major_diameter: 2. * wide,
        included_angle: 2. * angle.to_degrees(),
        location: along(at, axis, far),
        faces: faces.into_iter().collect(),
    })
}

/// The best plan over the three axes, and how many points it was checked at.
pub fn plan(found: &Recognised, solid: &Solid) -> Result<(Block, usize), String> {
    let with = |broken: bool| Recognised {
        holes: whole_holes(found, solid, broken),
        ..found.clone()
    };
    let (found, all_found) = (&with(false), with(true));
    if solid.part.solids.len() != 1 {
        return Err("it isn't one solid".into());
    }
    let checker = Checker::new(solid);
    let mut best: Option<(Block, usize)> = None;
    let mut lowest: Option<f64> = None;
    let mut why = Vec::new();
    let mut keep = |made: (Block, usize)| {
        if best
            .as_ref()
            .is_none_or(|(o, _)| made.0.cost() < o.cost() - 1e-9)
        {
            best = Some(made);
        }
    };
    for axis in [Axis::Z, Axis::Y, Axis::X] {
        let [lo, hi] = [solid.lo, solid.hi].map(|p| p[axis.index()]);
        for (keep_holes, stock) in [
            (true, Stock::Profile),
            (true, Stock::Bar),
            (true, Stock::Plate { lo, hi }),
            (true, Stock::Squared),
            (true, Stock::Channelled { up: false, end: lo }),
            (true, Stock::Channelled { up: true, end: hi }),
            (false, Stock::Profile),
        ] {
            let made = along_axis(found, solid, axis, keep_holes, stock, &checker);
            // Checking takes most of the time, so leave a plan that is far from the best.
            if let (Ok(b), Some(best)) = (&made, lowest)
                && b.cost() > 1.5 * best
            {
                continue;
            }
            match made.and_then(|b| checker.finish(b)) {
                Ok(b) => {
                    lowest = Some(lowest.map_or(b.0.cost(), |l: f64| l.min(b.0.cost())));
                    keep(b);
                }
                Err(e) => why.push(if e.starts_with("its section") {
                    e
                } else {
                    format!("along {}, {e}", ["x", "y", "z"][axis.index()])
                }),
            }
        }
    }
    // Few parts are boxes, so why one isn't says little.
    if let Ok(b) = boxed::plan(&all_found, solid, &checker).and_then(|b| checker.finish(b)) {
        keep(b);
    }
    if let Ok(b) = loft::plan(&all_found, solid, &checker).and_then(|b| checker.finish(b)) {
        keep(b);
    }
    if let Ok(b) = turned::plan(&all_found, solid, &checker) {
        keep(b);
    }
    if let Ok(b) = tube::plan_block(&all_found, solid, &checker) {
        keep(b);
    }
    if let Ok(b) = sheet::plan(&all_found, solid, &checker).and_then(|b| checker.finish(b)) {
        keep(b);
    }
    if let Some((block, points)) = best {
        let (factored, changed) = checker.factor_slabs(block.clone());
        if changed {
            let mut refined = checker.loosened(factored);
            if dedup_cuts(&mut refined).is_ok()
                && let Ok(new_points) = checker.check(&refined)
            {
                return Ok((refined, new_points));
            }
        }
        return Ok((block, points));
    }
    // The attempt that got furthest says the most about what stands in the way.
    let far = |e: &String| {
        ["the plan is wrong", "aren't an extrude"]
            .iter()
            .position(|w| e.contains(w))
            .unwrap_or(2)
    };
    // Then the one with the fewest faces left over does.
    let left = |e: &String| {
        let words = e.split(' ');
        words
            .clone()
            .zip(words.skip(1))
            .find_map(|(n, w)| (w == "of").then(|| n.parse::<usize>().ok()).flatten())
    };
    why.sort_by_key(|e| (far(e), left(e)));
    Err(why.swap_remove(0))
}

fn along_axis(
    found: &Recognised,
    solid: &Solid,
    axis: Axis,
    all_holes: bool,
    stock: Stock,
    checker: &Checker,
) -> Result<Block, String> {
    let count = solid.part.faces.len();
    let mut claimed = BTreeSet::new();
    let mut holes = Vec::new();
    let mut round = Vec::new();
    let drills: BTreeSet<usize> = found.holes.iter().flat_map(|h| h.faces.clone()).collect();
    for (t, faces) in turned(solid, &drills) {
        claimed.extend(faces);
        round.push(t);
    }
    for h in &found.holes {
        if h.faces.iter().any(|f| claimed.contains(f)) {
            continue;
        }
        let aligned = h.hole.axis[axis.index()].abs() > 1. - 1e-9;
        let axis_aligned = h.hole.axis.iter().any(|c| c.abs() > 1. - 1e-9);
        if !all_holes && aligned {
            continue;
        }
        if let Some(drilled) = drilled(h, solid) {
            // A plain perpendicular bore (e.g. a hollow boss sitting on a curved body) can
            // also be folded into a hollow prism outline instead of over-drilling into the body.
            if !all_holes
                && axis_aligned
                && drilled.counterbore.is_none()
                && drilled.countersink.is_none()
                && drilled.point.is_none()
            {
                continue;
            }
            claimed.extend(h.faces.iter().copied());
            holes.push(drilled);
        }
    }

    claim_steps(solid, &mut claimed);
    let stance: Vec<Stance> = (0..count).map(|f| solid.stance(f, axis)).collect();
    let mut rims = BTreeMap::new();
    for f in (0..count).filter(|f| !claimed.contains(f) && stance[*f] == Stance::Other) {
        if let Some(r) = solid.rim(f, axis)
            && !claimed.contains(&r.wall)
        {
            rims.insert(f, r);
        }
    }
    let mut own: BTreeSet<usize> = (0..count)
        .filter(|f| !claimed.contains(f) && stance[*f] != Stance::Other)
        .collect();
    let mut rest: BTreeSet<usize> = (0..count)
        .filter(|f| !claimed.contains(f) && !own.contains(f) && !rims.contains_key(f))
        .collect();
    // Where two rounds meet over an upright round of the same size, the corner is a ball,
    // and carries the round along that wall.
    let corners: Vec<usize> = rest
        .iter()
        .copied()
        .filter(|f| solid.is_rim_corner(*f, axis, &rims))
        .collect();
    for f in &corners {
        rest.remove(f);
        let beside = solid.neighbours(*f);
        let wall = beside
            .iter()
            .find(|w| own.contains(w) && stance[**w] == Stance::Wall);
        let next = beside.iter().find_map(|n| rims.get(n)).copied();
        if let (Some(wall), Some(next)) = (wall, next) {
            rims.insert(
                *f,
                Rim {
                    wall: *wall,
                    ..next
                },
            );
        }
    }
    let mut sloped = BTreeSet::new();
    for f in slopes(solid, axis, &rims) {
        rims.remove(&f);
        rest.insert(f);
        sloped.insert(f);
    }
    if stock == Stock::Bar {
        // Only cylinders and the ends that they reach are the bar's own.
        let round = |f: usize| matches!(solid.part.faces[f].surface, Surface::Cylinder { .. });
        let mut ends: Vec<f64> = (0..count)
            .filter(|f| own.contains(f) && stance[*f] == Stance::Wall && round(*f))
            .flat_map(|f| [solid.span(f, axis).0, solid.span(f, axis).1])
            .collect();
        ends.extend(rims.values().map(|r| r.height));
        let cut: Vec<usize> = own
            .iter()
            .copied()
            .filter(|f| match stance[*f] {
                Stance::Cap { height, .. } => !ends.iter().any(|e| (e - height).abs() < JOIN),
                _ => !round(*f),
            })
            .collect();
        if cut.is_empty() {
            return Err("it has no flats to cut from a bar".into());
        }
        for f in cut {
            own.remove(&f);
            rest.insert(f);
        }
        rims.retain(|_, r| own.contains(&r.wall));
    }
    // Trimmed corners are left out of the outline, whose walls carry on past them.
    let mut crowns = Vec::new();
    let mut trimmed_off = BTreeSet::new();
    if stock == Stock::Squared {
        for (t, faces) in turned::crowns(solid, axis, &rest) {
            crowns.push(t);
            trimmed_off.extend(faces);
        }
        rest = &rest - &trimmed_off;
    }
    let channels = match stock {
        Stock::Channelled { up, .. } => {
            let found = channels(solid, axis, up, &rims, &own);
            if found.is_empty() {
                return Err("no channels cross it".into());
            }
            for f in found.iter().flatten() {
                own.remove(f);
                rims.remove(f);
            }
            found
        }
        _ => Vec::new(),
    };
    sideways(solid, axis, &mut own, &mut rims, &mut rest, &claimed);
    rims.retain(|_, r| own.contains(&r.wall));

    let finish = |own: &BTreeSet<usize>,
                  rims: &BTreeMap<usize, Rim>,
                  rest: &BTreeSet<usize>,
                  allow_cap_loop: bool|
     -> Result<Block, String> {
        let mut skip: BTreeSet<usize> = claimed.union(rest).copied().collect();
        skip.extend(channels.iter().flatten());
        skip.extend(&trimmed_off);
        let solids = prisms(
            axis,
            &slabs(solid, axis, own, rims, &skip, stock, Close::Never)?,
            Some(true),
        );
        if solids.is_empty() && !round.iter().any(|t| t.adds) {
            return Err("no material was found".into());
        }
        let runs = edge_runs(solid, axis, rims, &skip, &solids, stock)?;
        // A bar may be larger than the part that is left of it.
        let around = solids
            .iter()
            .fold((solid.lo, solid.hi), |(mut lo, mut hi), s| {
                let (a, b) = s.outline.bounds();
                let (a, b) = (lift(s.axis, a, s.lo), lift(s.axis, b, s.hi));
                for i in 0..3 {
                    lo[i] = lo[i].min(a[i]);
                    hi[i] = hi[i].max(b[i]);
                }
                (lo, hi)
            });
        let mut block = Block {
            solids,
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: crowns.clone(),
            edges: collect_edges(runs),
            cuts: Vec::new(),
            cut_edges: Vec::new(),
            turned: round.clone(),
            holes: Vec::new(),
            lo: solid.lo,
            hi: solid.hi,
        };
        promote_post_edge_bosses(&mut block);
        let stock_up = matches!(stock, Stock::Channelled { up: true, .. });
        for group in &channels {
            block
                .cuts
                .extend(channel(solid, axis, stock_up, group, around)?);
        }
        side_openings_with_lone(
            found,
            solid,
            Some(axis),
            rest,
            &claimed,
            &sloped,
            around,
            &holes,
            checker,
            allow_cap_loop,
            &mut block,
        )?;
        Ok(block)
    };
    let first = finish(&own, &rims, &rest, false);
    if first.as_ref().is_ok_and(|b| checker.check(b).is_ok()) {
        return first;
    }
    let (mut own2, mut rims2, mut rest2) = (own.clone(), rims.clone(), rest.clone());
    if sideways_islands(solid, axis, &mut own2, &mut rims2, &mut rest2, &claimed) {
        rims2.retain(|_, r| own2.contains(&r.wall));
        let second = finish(&own2, &rims2, &rest2, false);
        if second.as_ref().is_ok_and(|b| checker.check(b).is_ok()) {
            return second;
        }
    }
    let (mut own_rp, mut rest_rp) = (own.clone(), rest.clone());
    if rim_piercers(solid, axis, &mut own_rp, &rims, &mut rest_rp) {
        let pierced = finish(&own_rp, &rims, &rest_rp, false);
        if pierced.as_ref().is_ok_and(|b| checker.check(b).is_ok()) {
            return pierced;
        }
    }
    let (mut own_sw, mut rims_sw, mut rest_sw) = (own.clone(), rims.clone(), rest.clone());
    let sw_moved = sideways_walls(
        solid,
        axis,
        &mut own_sw,
        &mut rims_sw,
        &mut rest_sw,
        &claimed,
    );
    if sw_moved {
        let orphaned: Vec<usize> = rims_sw
            .iter()
            .filter_map(|(&f, r)| (!own_sw.contains(&r.wall)).then_some(f))
            .collect();
        for f in orphaned {
            rims_sw.remove(&f);
            rest_sw.insert(f);
        }
        let third = finish(&own_sw, &rims_sw, &rest_sw, false);
        if third.as_ref().is_ok_and(|b| checker.check(b).is_ok()) {
            return third;
        }
    }
    if sideways_walls_inner(solid, axis, &mut own, &mut rims, &mut rest, &claimed, true) {
        let orphaned: Vec<usize> = rims
            .iter()
            .filter_map(|(&f, r)| (!own.contains(&r.wall)).then_some(f))
            .collect();
        for f in orphaned {
            rims.remove(&f);
            rest.insert(f);
        }
        // Only run the cap-loop fallback when `allow_cap_cross` actually moved a distinct set
        // of faces (such as a side rib/bridge whose end caps cross a main-axis deck).
        if !sw_moved || own != own_sw {
            let fourth = finish(&own, &rims, &rest, true);
            if fourth.as_ref().is_ok_and(|b| checker.check(b).is_ok()) {
                return fourth;
            }
        }
    }
    first
}

/// Move main-axis post-rim bosses that pierce strictly into a rim bevel's axial band
/// (with an axial end strictly between the rim's lo and hi) from `own` into `rest`, so the
/// base stock and its rim treatment are planned first and the piercing boss is applied
/// afterwards in `cuts`.
fn rim_piercers(
    solid: &Solid,
    axis: Axis,
    own: &mut BTreeSet<usize>,
    rims: &BTreeMap<usize, Rim>,
    rest: &mut BTreeSet<usize>,
) -> bool {
    if rims.is_empty() {
        return false;
    }
    let rim_walls: BTreeSet<usize> = rims.values().map(|r| r.wall).collect();
    let pierced_rims = |w: usize| -> BTreeSet<usize> {
        if !own.contains(&w) || rim_walls.contains(&w) || solid.stance(w, axis) != Stance::Wall {
            return BTreeSet::new();
        }
        let (wlo, whi) = solid.span(w, axis);
        solid
            .neighbours(w)
            .into_iter()
            .filter(|rf| {
                rims.contains_key(rf) && {
                    let (rlo, rhi) = solid.span(*rf, axis);
                    rhi - rlo > 2. * JOIN
                        && ((whi > rlo + JOIN && whi < rhi - JOIN)
                            || (wlo > rlo + JOIN && wlo < rhi - JOIN))
                }
            })
            .collect()
    };
    let seed_rims: BTreeMap<usize, BTreeSet<usize>> = own
        .iter()
        .copied()
        .filter_map(|w| {
            let rs = pierced_rims(w);
            (!rs.is_empty()).then_some((w, rs))
        })
        .collect();
    if seed_rims.is_empty() {
        return false;
    }
    let mut blocked_cap_heights: Vec<f64> = rim_walls
        .iter()
        .flat_map(|&rw| {
            let (lo, hi) = solid.span(rw, axis);
            [lo, hi]
        })
        .collect();
    blocked_cap_heights.extend(rims.values().map(|r| r.height));
    let is_blocked_cap = |h: f64| blocked_cap_heights.iter().any(|e| (e - h).abs() < JOIN);

    let mut moved = BTreeSet::new();
    let mut visited_seeds = BTreeSet::new();
    for (&seed, rs) in &seed_rims {
        if !visited_seeds.insert(seed) {
            continue;
        }
        // Pass 1: find all piercer walls (and adjacent feature side walls meeting the same
        // pierced rim without spanning all the way to the opposite end of that rim's wall)
        // in the same connected component to determine the feature's axial band.
        let mut seed_comp = BTreeSet::from([seed]);
        let mut comp_rims = rs.clone();
        let mut band = solid.span(seed, axis);
        let mut stack = vec![seed];
        while let Some(cur) = stack.pop() {
            for n in solid.neighbours(cur) {
                if !own.contains(&n) || rim_walls.contains(&n) || seed_comp.contains(&n) {
                    continue;
                }
                if let Some(nrs) = seed_rims.get(&n) {
                    visited_seeds.insert(n);
                    comp_rims.extend(nrs.iter().copied());
                    let (nlo, nhi) = solid.span(n, axis);
                    band.0 = band.0.min(nlo);
                    band.1 = band.1.max(nhi);
                    seed_comp.insert(n);
                    stack.push(n);
                } else if solid.stance(n, axis) == Stance::Wall {
                    let (nlo, nhi) = solid.span(n, axis);
                    let touches_comp_rim = solid.neighbours(n).into_iter().any(|rf| {
                        comp_rims.contains(&rf)
                            && rims.get(&rf).is_some_and(|r| {
                                let (rw_lo, rw_hi) = solid.span(r.wall, axis);
                                // Avoid absorbing a full-height un-rimmed base wall that reaches
                                // the opposite end of the rim's parent wall.
                                if r.up {
                                    nlo > rw_lo + JOIN
                                } else {
                                    nhi < rw_hi - JOIN
                                }
                            })
                    });
                    if touches_comp_rim {
                        band.0 = band.0.min(nlo);
                        band.1 = band.1.max(nhi);
                        seed_comp.insert(n);
                        stack.push(n);
                    }
                } else if matches!(solid.stance(n, axis), Stance::Cap { height, .. } if !is_blocked_cap(height))
                    && solid
                        .neighbours(n)
                        .into_iter()
                        .any(|m| seed_rims.contains_key(&m) && !seed_comp.contains(&m))
                {
                    seed_comp.insert(n);
                    stack.push(n);
                }
            }
        }
        // Pass 2: flood-fill all own walls and caps of this feature within [band_lo, band_hi].
        let mut comp = seed_comp.clone();
        let mut queue: Vec<usize> = seed_comp.into_iter().collect();
        while let Some(cur) = queue.pop() {
            for n in solid.neighbours(cur) {
                if !own.contains(&n) || rim_walls.contains(&n) || comp.contains(&n) {
                    continue;
                }
                let (nlo, nhi) = solid.span(n, axis);
                let fits = match solid.stance(n, axis) {
                    Stance::Wall => nlo >= band.0 - JOIN && nhi <= band.1 + JOIN,
                    Stance::Cap { height, .. } => {
                        !is_blocked_cap(height)
                            && height >= band.0 - JOIN
                            && height <= band.1 + JOIN
                    }
                    Stance::Other => false,
                };
                if fits {
                    comp.insert(n);
                    queue.push(n);
                }
            }
        }
        moved.extend(comp);
    }
    if moved.is_empty() || moved.len() >= own.len() {
        return false;
    }
    for f in moved {
        own.remove(&f);
        rest.insert(f);
    }
    true
}

/// The step in a counterbore is part of its hole.
pub fn claim_steps(solid: &Solid, claimed: &mut BTreeSet<usize>) {
    for f in 0..solid.part.faces.len() {
        let beside = solid.neighbours(f);
        if beside.len() > 1 && beside.is_subset(claimed) {
            claimed.insert(f);
        }
    }
}

/// Flat faces that look like chamfers but go on past the edge that one would treat, over
/// whatever stands beside it. Such a face was cut across the part.
fn slopes(solid: &Solid, axis: Axis, rims: &BTreeMap<usize, Rim>) -> Vec<usize> {
    let i = axis.index();
    let flat = |f: usize| matches!(solid.part.faces[f].surface, Surface::Plane { .. });
    let lone = |f: usize| solid.neighbours(f).iter().all(|n| !rims.contains_key(n));
    let level = |f: usize, height: f64| -> f64 {
        let edges = solid.part.faces[f].loops.iter().flat_map(|l| &l.edges);
        edges
            .map(|(e, _)| &solid.part.edges[*e])
            .filter(|e| {
                [e.start, e.end]
                    .iter()
                    .all(|p| (p[i] - height).abs() < JOIN)
            })
            .map(|e| norm(sub(e.end, e.start)))
            .sum()
    };
    // A planar chamfer on a straight wall never slices obliquely across an adjacent curved
    // continuation wall on the same side of the cap (as opposed to a boss protruding past it).
    let cuts_curved_wall = |f: usize, r: &Rim| {
        let wall_neighbours = solid.neighbours(r.wall);
        solid.neighbours(f).into_iter().any(|n| {
            if n == r.wall
                || solid.stance(n, axis) != Stance::Wall
                || matches!(solid.part.faces[n].surface, Surface::Plane { .. })
                || !wall_neighbours.contains(&n)
            {
                return false;
            }
            let (n_lo, n_hi) = solid.span(n, axis);
            let same_side = if r.up {
                n_hi <= r.height + JOIN
            } else {
                n_lo >= r.height - JOIN
            };
            same_side
                && solid.part.shared_edges(f, n).iter().any(|e| {
                    let e = &solid.part.edges[*e];
                    let (lo_e, hi_e) = std::iter::once(e.start[i])
                        .chain(std::iter::once(e.end[i]))
                        .chain(e.samples.iter().map(|p| p[i]))
                        .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), v| {
                            (a.min(v), b.max(v))
                        });
                    hi_e - lo_e > JOIN
                })
        })
    };
    rims.iter()
        .filter(|(f, r)| {
            let foot = if r.up {
                r.height - r.along
            } else {
                r.height + r.along
            };
            r.convex
                && !r.round
                && flat(**f)
                && ((lone(**f) && level(**f, r.height) > level(**f, foot) + JOIN)
                    || cuts_curved_wall(**f, r))
        })
        .map(|(f, _)| *f)
        .collect()
}

/// Move additive bosses that sit on a convex treated cap and intrude into its chamfer/fillet
/// zone to `block.cuts` (after `block.edges`), extending their base into the rim depth so the
/// rebuilt boss fills the intersection wedge instead of being chipped by the rim.
fn promote_post_edge_bosses(block: &mut Block) {
    debug_assert!(block.cuts.is_empty() && block.cut_edges.is_empty() && block.holes.is_empty());
    if block.edges.is_empty() || block.solids.len() < 2 {
        return;
    }
    let mut moved = vec![false; block.solids.len()];
    let mut extend: Vec<(f64, f64)> = vec![(0., 0.); block.solids.len()];
    for (k, s) in block.solids.iter().enumerate() {
        if !s.adds {
            continue;
        }
        for e in &block.edges {
            if !e.convex {
                continue;
            }
            let probe_delta = (e.along * 0.25).clamp(1e-5, 1e-3);
            let spacing = (e.across * 0.5).max(JOIN);
            for r in &e.runs {
                if r.axis != s.axis || r.rim_of == Some(k) {
                    continue;
                }
                let sits_on = if r.up {
                    (s.lo - r.height).abs() < JOIN && s.hi > r.height + JOIN
                } else {
                    (s.hi - r.height).abs() < JOIN && s.lo < r.height - JOIN
                };
                if !sits_on {
                    continue;
                }
                let probe_h = if r.up {
                    r.height - probe_delta
                } else {
                    r.height + probe_delta
                };
                let check_probe = |q: P2| {
                    let pt = lift(r.axis, q, probe_h);
                    drawn(&block.solids, pt, false)
                        && trimmed(std::slice::from_ref(e), pt, true, |_| true) != Some(true)
                };
                // Probe along the boss boundary (and slightly inside it so edges flush with the
                // base don't miss `Loop::contains`), plus along the rim itself for overhanging
                // bosses whose perimeter lies outside the rim strip.
                let from_boss = std::iter::once(&s.outline).chain(&s.voids).any(|loop_ref| {
                    let loop_inward = if loop_ref.area() >= 0. { 1. } else { -1. };
                    loop_ref.pieces.iter().any(|p| {
                        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                        let steps = ((p.length() / spacing).ceil() as usize).clamp(8, 64);
                        (0..steps).any(|step| {
                            let q = p.at(step as f64 / steps as f64);
                            if check_probe(q) {
                                return true;
                            }
                            if let Some(t) = piece_tangent(p, q) {
                                let nudged = [
                                    q[0] - loop_inward * t[1] * JOIN,
                                    q[1] + loop_inward * t[0] * JOIN,
                                ];
                                return check_probe(nudged);
                            }
                            false
                        })
                    })
                });
                let from_rim = !from_boss
                    && r.pieces.iter().any(|rp| {
                        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                        let steps = ((rp.length() / spacing).ceil() as usize).clamp(8, 64);
                        (0..steps).any(|step| {
                            let q = rp.at(step as f64 / steps as f64);
                            let Some(t) = piece_tangent(rp, q) else {
                                return false;
                            };
                            [1., -1.].into_iter().any(|sign| {
                                let nudged = [q[0] - sign * t[1] * JOIN, q[1] + sign * t[0] * JOIN];
                                s.contains_uv(nudged) && check_probe(nudged)
                            })
                        })
                    });
                if from_boss || from_rim {
                    moved[k] = true;
                    if r.up {
                        extend[k].0 = extend[k].0.max(e.along);
                    } else {
                        extend[k].1 = extend[k].1.max(e.along);
                    }
                }
            }
        }
    }
    if !moved.iter().any(|&m| m) || moved.iter().all(|&m| m) {
        return;
    }
    let old_len = block.solids.len();
    let mut kept_solids = Vec::with_capacity(old_len);
    let mut post_bosses: Vec<(Prism, f64, f64)> = Vec::new();
    let mut kept_map = vec![0usize; old_len];
    let mut moved_indices = Vec::new();
    for (k, mut s) in block.solids.drain(..).enumerate() {
        if moved[k] {
            let (orig_lo, orig_hi) = (s.lo, s.hi);
            let (down, up) = extend[k];
            if down > 0. {
                s.lo = tidy(s.lo - down);
            }
            if up > 0. {
                s.hi = tidy(s.hi + up);
            }
            moved_indices.push(k);
            post_bosses.push((s, orig_lo, orig_hi));
        } else {
            kept_map[k] = kept_solids.len();
            kept_solids.push(s);
        }
    }
    let base = kept_solids.len();
    for (j, &old_k) in moved_indices.iter().enumerate() {
        kept_map[old_k] = base + j;
    }
    block.solids = kept_solids;
    // Move any edge runs (or partial pieces within a shared run) belonging to a promoted boss
    // into `cut_edges`, and remap `rim_of` indices.
    let mut kept_edges = Vec::new();
    let mut moved_edges = Vec::new();
    for mut e in block.edges.drain(..) {
        let mut stay = Vec::new();
        let mut go = Vec::new();
        for mut r in e.runs.drain(..) {
            if let Some(i) = &mut r.rim_of {
                let was_moved = moved[*i];
                *i = kept_map[*i];
                if was_moved {
                    go.push(r);
                } else {
                    stay.push(r);
                }
                continue;
            }
            let piece_on_moved = |p: &Piece| {
                post_bosses.iter().any(|(ms, orig_lo, orig_hi)| {
                    // Convex edges sit on the boss's own end cap; concave fillets sit at its
                    // original base where it met the supporting cap.
                    let end = if e.convex == r.up { *orig_hi } else { *orig_lo };
                    ms.axis == r.axis
                        && (end - r.height).abs() < JOIN
                        && ms.boundary_distance(p.at(0.5)) < JOIN
                })
            };
            let (go_pieces, stay_pieces): (Vec<Piece>, Vec<Piece>) =
                r.pieces.into_iter().partition(piece_on_moved);
            if !stay_pieces.is_empty() {
                stay.push(Run {
                    pieces: stay_pieces,
                    ..r
                });
            }
            if !go_pieces.is_empty() {
                go.push(Run {
                    pieces: go_pieces,
                    ..r
                });
            }
        }
        if !stay.is_empty() {
            kept_edges.push(Edges { runs: stay, ..e });
        }
        if !go.is_empty() {
            moved_edges.push(Edges { runs: go, ..e });
        }
    }
    block.edges = kept_edges;
    merge_edges(&mut block.cut_edges, moved_edges);
    let mut post_prisms: Vec<Prism> = post_bosses.into_iter().map(|(s, _, _)| s).collect();
    post_prisms.append(&mut block.cuts);
    block.cuts = post_prisms;
}

/// The way that a round along a straight edge runs, if that's along an axis.
fn runs_along(solid: &Solid, face: usize) -> Option<Axis> {
    [Axis::X, Axis::Y, Axis::Z].into_iter().find(|a| {
        matches!(solid.part.faces[face].surface, Surface::Cylinder { .. })
            && solid.stance(face, *a) == Stance::Wall
    })
}

/// The faces of each channel with rounded corners that crosses one end of the part: its
/// rounds, its floor, and what is left of its sides. Channels that cross share a floor.
fn channels(
    solid: &Solid,
    main: Axis,
    up: bool,
    rims: &BTreeMap<usize, Rim>,
    own: &BTreeSet<usize>,
) -> Vec<BTreeSet<usize>> {
    let mut by_way: BTreeMap<(usize, i64), BTreeSet<usize>> = BTreeMap::new();
    for (f, r) in rims {
        if r.up != up || r.convex || !r.round {
            continue;
        }
        let Some(way) = runs_along(solid, *f) else {
            continue;
        };
        #[allow(clippy::cast_possible_truncation)]
        let level = (r.height / JOIN).round() as i64;
        let group = by_way.entry((way.index(), level)).or_default();
        group.insert(*f);
        for n in solid.neighbours(*f).intersection(own) {
            let part = match solid.stance(*n, main) {
                Stance::Cap { height, .. } => (height - r.height).abs() < JOIN,
                // A wall that goes on past the round is also the part's own side there.
                _ => {
                    let (lo, hi) = solid.span(*n, main);
                    let foot = if up {
                        r.height + r.along
                    } else {
                        r.height - r.along
                    };
                    solid.stance(*n, way) == Stance::Wall
                        && *n == r.wall
                        && ((if up { lo } else { hi }) - foot).abs() < JOIN
                }
            };
            if part {
                group.insert(*n);
            }
        }
    }
    by_way.into_values().collect()
}

/// Channels at one level as cuts along them, each between the rounds in its two corners.
fn channel(
    solid: &Solid,
    main: Axis,
    up: bool,
    group: &BTreeSet<usize>,
    around: (V3, V3),
) -> Result<Vec<Prism>, String> {
    struct Corner {
        /// Where the channel's side is, and whether that's its low side.
        side: f64,
        low: bool,
        radius: f64,
        floor: f64,
    }
    let way = group
        .iter()
        .find_map(|f| runs_along(solid, *f))
        .ok_or("a channel has no direction")?;
    let i = main.index();
    let c = 3 - i - way.index();
    let mut corners: Vec<Corner> = Vec::new();
    for f in group {
        let Surface::Cylinder { frame, radius } = &solid.part.faces[*f].surface else {
            continue;
        };
        let (_, out) = solid.outward(*f).ok_or("a round couldn't be read")?;
        // The way out of a corner is away from its side and its floor.
        let low = out[c] > 0.;
        let side = tidy(frame.origin[c] + if low { -radius } else { *radius });
        let floor = tidy(frame.origin[i] + if up { -radius } else { *radius });
        let same = |o: &Corner| {
            o.low == low && (o.side - side).abs() < JOIN && (o.radius - radius).abs() < JOIN
        };
        if !corners.iter().any(same) {
            corners.push(Corner {
                side,
                low,
                radius: tidy(*radius),
                floor,
            });
        }
    }
    corners.sort_by(|a, b| a.side.total_cmp(&b.side));
    let [u, _] = across(way);
    let at = |across: f64, height: f64| -> P2 {
        if u == c {
            [across, height]
        } else {
            [height, across]
        }
    };
    let mouth = if up {
        around.1[i] + 1.
    } else {
        around.0[i] - 1.
    };
    let down = if up { 1. } else { -1. };
    let mut out = Vec::new();
    let mut k = 0;
    while k < corners.len() {
        let first = &corners[k];
        // Without a round on its other side, it's a step that goes on past the part.
        let (left, right) = match corners.get(k + 1) {
            Some(next) if first.low && !next.low => (Some(first), Some(next)),
            _ if first.low => (Some(first), None),
            _ => (None, Some(first)),
        };
        k += usize::from(left.is_some()) + usize::from(right.is_some());
        let floor = first.floor;
        let mut points = Vec::new();
        for (corner, open, inward) in [(left, around.0[c] - 1., 1.), (right, around.1[c] + 1., -1.)]
        {
            let mut two = match corner {
                Some(q) => vec![
                    (at(q.side, mouth), None),
                    (
                        at(q.side, floor + down * q.radius),
                        Some(at(q.side + inward * q.radius, floor + down * q.radius)),
                    ),
                    (at(q.side + inward * q.radius, floor), None),
                ],
                None => vec![(at(open, mouth), None), (at(open, floor), None)],
            };
            if inward < 0. {
                // Round the other way, the arc starts at the floor.
                two.reverse();
                if two.len() == 3 {
                    two[0].1 = two[1].1.take();
                }
            }
            points.extend(two);
        }
        let turn = |a: P2, b: P2, m: P2| {
            (a[0] - m[0]) * (b[1] - m[1]) - (a[1] - m[1]) * (b[0] - m[0]) > 0.
        };
        let pieces: Vec<Piece> = (0..points.len())
            .map(|n| {
                let (start, end) = (points[n].0, points[(n + 1) % points.len()].0);
                let bow = points[n].1.map(|centre| Bow {
                    centre,
                    ccw: turn(start, end, centre),
                });
                Piece {
                    start,
                    end,
                    bow,
                    curve: 0,
                }
            })
            .collect();
        let loops = Loop { pieces };
        let outline = if loops.area() < 0. {
            Loop {
                pieces: loops.pieces.iter().rev().map(|p| p.reversed()).collect(),
            }
        } else {
            loops
        };
        let named = outline.named();
        out.push(Prism {
            adds: false,
            axis: way,
            lo: solid.lo[way.index()],
            hi: solid.hi[way.index()],
            outline,
            voids: Vec::new(),
            named,
        });
    }
    Ok(out)
}

/// Add the cuts from the sides, and then the holes. A flat may be a cut of its own or one side
/// of a larger opening, so the second is tried where the first is wrong.
#[allow(clippy::too_many_arguments)]
pub fn side_openings(
    found: &Recognised,
    solid: &Solid,
    main: Option<Axis>,
    rest: &BTreeSet<usize>,
    claimed: &BTreeSet<usize>,
    around: (V3, V3),
    holes: &[Holes],
    checker: &Checker,
    block: &mut Block,
) -> Result<(), String> {
    let none = BTreeSet::new();
    side_openings_with_lone(
        found, solid, main, rest, claimed, &none, around, holes, checker, false, block,
    )
}

#[allow(clippy::too_many_arguments)]
fn side_openings_with_lone(
    found: &Recognised,
    solid: &Solid,
    main: Option<Axis>,
    rest: &BTreeSet<usize>,
    claimed: &BTreeSet<usize>,
    extra_lone: &BTreeSet<usize>,
    around: (V3, V3),
    holes: &[Holes],
    checker: &Checker,
    allow_cap_loop: bool,
    block: &mut Block,
) -> Result<(), String> {
    let none = BTreeSet::new();
    // Drop main-axis curved stock patches stranded inside a hollow side boss (e.g. a pipe's
    // outer wall inside a radial hollow socket): they are already explained by `block.solids`
    // and `Stance::Other` along both side axes, so they belong to stock rather than `rest`.
    let filtered_rest: BTreeSet<usize>;
    let rest = if let Some(main_axis) = main
        && !block.solids.is_empty()
    {
        filtered_rest = rest
            .iter()
            .copied()
            .filter(|&f| {
                !(!matches!(solid.part.faces[f].surface, Surface::Plane { .. })
                    && solid.stance(f, main_axis) == Stance::Wall
                    && [Axis::X, Axis::Y, Axis::Z]
                        .into_iter()
                        .filter(|a| *a != main_axis)
                        .all(|a| solid.stance(f, a) == Stance::Other)
                    && face_explained_by_prisms(solid, f, &block.solids))
            })
            .collect();
        &filtered_rest
    } else {
        rest
    };
    // On a box, a flat is only ever the floor of an opening.
    let flats: BTreeSet<usize> = if main.is_some() {
        found.flat_faces.union(extra_lone).copied().collect()
    } else {
        BTreeSet::new()
    };
    let make = |face_groups: Vec<BTreeSet<usize>>| {
        openings(
            face_groups,
            solid,
            main,
            claimed,
            around,
            holes,
            checker,
            allow_cap_loop,
            block,
        )
    };
    let groups_flats = groups(solid, rest, &flats);
    let mut done = make(groups_flats.clone());
    let mut done_ok: Option<bool> = None;
    let is_done_ok = |done: &Result<Block, String>, cache: &mut Option<bool>| {
        *cache.get_or_insert_with(|| done.as_ref().is_ok_and(|b| checker.check(b).is_ok()))
    };
    let mut groups_none = None;
    if !flats.is_disjoint(rest) && !is_done_ok(&done, &mut done_ok) {
        let gn = groups(solid, rest, &none);
        let joined = make(gn.clone());
        groups_none = Some(gn);
        if joined.as_ref().is_ok_and(|b| checker.check(b).is_ok()) {
            done = joined;
            done_ok = Some(true);
        }
    }
    if let Some(main_axis) = main
        && done_ok != Some(true)
    {
        // Check the cheap graph merge before invoking `Checker::check` when `done_ok` is unknown.
        if let Some(merged) = merge_groove_groups(solid, main_axis, rest, claimed, groups_flats)
            && !is_done_ok(&done, &mut done_ok)
        {
            let grooved = make(merged);
            if grooved.as_ref().is_ok_and(|b| checker.check(b).is_ok()) {
                done = grooved;
                done_ok = Some(true);
            }
        }
        if done_ok != Some(true)
            && let Some(gn) = groups_none
            && let Some(merged) = merge_groove_groups(solid, main_axis, rest, claimed, gn)
            && !is_done_ok(&done, &mut done_ok)
        {
            let grooved_none = make(merged);
            if grooved_none
                .as_ref()
                .is_ok_and(|b| checker.check(b).is_ok())
            {
                done = grooved_none;
            }
        }
    }
    *block = done?;
    Ok(())
}

/// Merge disconnected planar wall groups along a perpendicular axis that share an unclaimed
/// main-axis cap face (such as the two sloped sides of a dovetail or channel groove whose
/// horizontal ceiling/floor sits in `own`). Returns `None` if no groups were merged.
fn merge_groove_groups(
    solid: &Solid,
    main: Axis,
    rest: &BTreeSet<usize>,
    claimed: &BTreeSet<usize>,
    mut gs: Vec<BTreeSet<usize>>,
) -> Option<Vec<BTreeSet<usize>>> {
    if gs.len() < 2 {
        return None;
    }
    let start_len = gs.len();
    let side_axes: [Axis; 2] = match main {
        Axis::X => [Axis::Y, Axis::Z],
        Axis::Y => [Axis::X, Axis::Z],
        Axis::Z => [Axis::X, Axis::Y],
    };
    for side_axis in side_axes {
        let flat_wall = |f: usize| {
            matches!(solid.part.faces[f].surface, Surface::Plane { .. })
                && solid.stance(f, side_axis) == Stance::Wall
        };
        let mut by_cap: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for (gi, g) in gs.iter().enumerate() {
            if g.is_empty() || !g.iter().all(|&f| flat_wall(f)) {
                continue;
            }
            let mut caps = BTreeSet::new();
            for &f in g {
                for n in solid.neighbours(f) {
                    if !claimed.contains(&n)
                        && !rest.contains(&n)
                        && flat_wall(n)
                        && matches!(solid.stance(n, main), Stance::Cap { .. })
                    {
                        caps.insert(n);
                    }
                }
            }
            for cap in caps {
                by_cap.entry(cap).or_default().push(gi);
            }
        }
        let mut merged_any = false;
        let mut parent: Vec<usize> = (0..gs.len()).collect();
        let find = |parent: &mut [usize], mut x: usize| {
            while parent[x] != x {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            x
        };
        for indices in by_cap.values() {
            if indices.len() < 2 {
                continue;
            }
            let r0 = find(&mut parent, indices[0]);
            for &idx in &indices[1..] {
                let r = find(&mut parent, idx);
                if r != r0 {
                    parent[r] = r0;
                    merged_any = true;
                }
            }
        }
        if merged_any {
            let mut buckets: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
            for (gi, g) in gs.into_iter().enumerate() {
                let r = find(&mut parent, gi);
                buckets.entry(r).or_default().extend(g);
            }
            gs = buckets.into_values().collect();
        }
    }
    (gs.len() < start_len).then_some(gs)
}

#[allow(clippy::too_many_arguments)]
fn openings(
    face_groups: Vec<BTreeSet<usize>>,
    solid: &Solid,
    main: Option<Axis>,
    claimed: &BTreeSet<usize>,
    around: (V3, V3),
    holes: &[Holes],
    checker: &Checker,
    allow_cap_loop: bool,
    start: &Block,
) -> Result<Block, String> {
    let mut block = start.clone();
    let mut unexplained = BTreeSet::new();
    let with_holes = |mut b: Block| {
        b.holes = holes.to_vec();
        for i in 0..b.holes.len() {
            let mut h = b.holes[i].clone();
            settle(&mut h, &b);
            b.holes[i] = h;
        }
        b
    };
    // Compute candidate cuts for every group first and fail fast if any group is
    // unexplained, avoiding eager `Checker::data()` B-rep ray-casting on doomed attempts.
    let mut group_ways: Vec<Vec<Opening>> = Vec::new();
    for group in face_groups {
        let ways = side_cuts(solid, main, &group, claimed, around, allow_cap_loop)?;
        if ways.is_empty() {
            unexplained.extend(group);
        } else {
            group_ways.push(ways);
        }
    }
    if !unexplained.is_empty() {
        let kinds: BTreeSet<String> = unexplained
            .iter()
            .map(|f| format!("{:?}", solid.part.faces[*f].surface.kind()).to_lowercase())
            .collect();
        return Err(format!(
            "{} of {} faces ({}) aren't an extrude, a cut, a hole or a treated edge",
            unexplained.len(),
            solid.part.faces.len(),
            kinds.into_iter().collect::<Vec<_>>().join(", ")
        ));
    }
    for mut ways in group_ways {
        // Several directions may explain the same faces, so take the one that is least wrong.
        let best = if ways.len() == 1 {
            0
        } else {
            let trials: Vec<(usize, Block)> = ways
                .iter()
                .map(|w| {
                    let mut trial = block.clone();
                    trial.cuts.extend(w.0.iter().cloned());
                    if !w.1.is_empty() {
                        merge_edges(&mut trial.cut_edges, collect_edges(w.1.clone()));
                    }
                    let trial = with_holes(trial);
                    let fast = checker.wrong(&trial);
                    (fast, trial)
                })
                .collect();
            let min_fast = trials.iter().map(|(w, _)| *w).min().unwrap_or(0);
            let window = (checker.data().points.len() / 200).max(20);
            let mut shortlist: Vec<usize> = trials
                .iter()
                .enumerate()
                .filter(|(_, (w, _))| *w <= min_fast + window)
                .map(|(i, _)| i)
                .collect();
            shortlist.sort_by_key(|&i| (trials[i].0, ways[i].0.len(), ways[i].1.len()));
            shortlist.truncate(16);
            // Skip expensive `wrong_opening` B-rep ray-casting on doomed wrong-axis attempts.
            if shortlist.len() <= 1 || min_fast > 500 {
                shortlist.first().copied().unwrap_or(0)
            } else {
                let mut best_idx = shortlist[0];
                let mut best_key = (usize::MAX, usize::MAX, usize::MAX);
                for i in shortlist {
                    let w = &ways[i];
                    let score = checker.wrong_opening(&trials[i].1, &w.0, best_key.0);
                    let key = (score, w.0.len(), w.1.len());
                    if key < best_key {
                        best_key = key;
                        best_idx = i;
                    }
                }
                best_idx
            }
        };
        let (cuts, more) = ways.swap_remove(best);
        for c in cuts {
            // Two flats at one level give the same cut.
            if !block.cuts.iter().any(|o| o.same(&c)) {
                block.cuts.push(c);
            }
        }
        if !more.is_empty() {
            merge_edges(&mut block.cut_edges, collect_edges(more));
        }
    }
    let mut done = with_holes(block);
    done.holes = collect_holes(done.holes);
    Ok(done)
}

impl Prism {
    /// Whether `uv` lies inside this prism's 2D region (inside `outline` and outside all `voids`).
    pub fn contains_uv(&self, uv: P2) -> bool {
        self.outline.contains(uv) && !self.voids.iter().any(|v| v.contains(uv))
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

    fn same(&self, o: &Prism) -> bool {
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

/// A hole that a drill could make, with its mouth still to find.
pub fn drilled(found: &FoundHole, solid: &Solid) -> Option<Holes> {
    let h = &found.hole;
    if found.odd || h.bottom == "unknown" {
        return None;
    }
    let mut at = h.location;
    let mut depth = h.depth;
    let mut countersink = None;
    let mut counterbore = h
        .cbore
        .as_ref()
        .or(h.spotface.as_ref())
        .map(|c| [c.diameter, c.depth]);
    if h.cbore.is_some() && h.spotface.is_some() {
        return None;
    }
    if let Some([_, d]) = counterbore {
        depth += d;
    }
    if let Some(c) = &h.csink {
        if counterbore.is_some() {
            return None;
        }
        depth += dist3(at, c.location);
        at = c.location;
        countersink = Some([tidy(c.major_diameter), tidy(c.included_angle)]);
    }
    for m in &h.mouth_chamfers {
        // At the drill's own end, a chamfer is a small countersink. At the far one it's an edge.
        let ahead = dot(sub(at, m.location), h.axis);
        if ahead < -JOIN || countersink.is_some() || counterbore.is_some() {
            return None;
        }
        depth += ahead;
        at = m.location;
        let wide = h.diameter + 2. * m.size;
        countersink = Some([
            tidy(wide),
            tidy(2. * (m.size / m.depth).atan().to_degrees()),
        ]);
    }
    let point = found
        .faces
        .iter()
        .find_map(|f| match &solid.part.faces[*f].surface {
            Surface::Cone { semi_angle, .. } if h.bottom != "through" => {
                let far = solid.part.face_bounds(*f).centre();
                (dot(sub(far, at), h.axis) > depth - JOIN)
                    .then(|| (semi_angle.abs().to_degrees() * 200.).round() / 100.)
            }
            _ => None,
        });
    if let Some(c) = &mut counterbore {
        *c = c.map(tidy);
    }
    Some(Holes {
        mouth: Mouth::Open,
        into: h.axis,
        at: vec![at.map(tidy)],
        diameter: tidy(h.diameter),
        // A cavity whose wall slopes may be taken for the point of a drill.
        depth: (h.bottom != "through" && (h.bottom != "drill_point" || point.is_some()))
            .then_some(tidy(depth)),
        counterbore,
        countersink,
        point,
    })
    .map(|mut d| {
        // Kept for `settle`, which decides whether a through hole may run on.
        if d.depth.is_none() {
            d.depth = Some(-tidy(depth));
        }
        d
    })
}

fn dist3(a: V3, b: V3) -> f64 {
    norm(sub(a, b))
}

/// Find what a hole starts from, and whether a through hole can leave out its depth.
pub fn settle(h: &mut Holes, block: &Block) {
    let r = h.diameter / 2.;
    let wide = h.counterbore.or(h.countersink).map_or(r, |c| c[0] / 2.);
    let at = h.at[0];
    let back = scale(h.into, -1.);
    let overhang = block.meets(at, back, wide);
    if let Some(d) = h.depth
        && d < 0.
    {
        let exit = along(at, h.into, -d);
        // One that comes out in a cavity goes on until it's clear of the cavity's wall.
        let on = (0..=40)
            .map(|k| f64::from(k) * r / 20.)
            .find(|on| block.clear(along(exit, h.into, *on), h.into, r));
        let cavity = |p: V3| {
            block.turned.iter().any(|t| !t.adds && t.holds(p))
                || block.tubes.iter().any(|t| t.in_bore(p))
        };
        let into_cavity = disc(along(exit, h.into, r / 50.), h.into, r).any(cavity);
        let on = on.filter(|_| into_cavity).map_or(0., |on| {
            // The disc's rim was looked at in places, so leave some room where there is any.
            let far = on + r / 2.;
            if block.clear(along(exit, h.into, far), h.into, r) {
                far
            } else {
                on + r / 20.
            }
        });
        // Keep an explicit depth whenever overhanging material stands behind the mouth and
        // countersink/point geometry prevents emitting a `Mouth::Covered` cut, so a through
        // hole on `Mouth::End` never drills backward through the overhang.
        let keep_depth = block.meets(exit, h.into, r)
            || (overhang && (h.countersink.is_some() || h.point.is_some()));
        h.depth = keep_depth.then_some(tidy(on - d));
    }
    if overhang && h.countersink.is_none() && h.point.is_none() {
        h.mouth = Mouth::Covered;
        if h.depth.is_none() {
            h.depth = Some(norm(sub(block.hi, block.lo)));
        }
        return;
    }
    let up = [Axis::X, Axis::Y, Axis::Z].into_iter().find_map(|a| {
        let c = h.into[a.index()];
        (c.abs() > 1. - 1e-12).then_some((a, c < 0.))
    });
    if let Some((axis, up)) = up {
        let (q, t) = (flatten(axis, at), at[axis.index()]);
        let fits = |s: &Prism| s.contains_uv(q) && s.boundary_distance(q) > wide - JOIN;
        for (i, s) in block
            .solids
            .iter()
            .chain(&block.cuts)
            .enumerate()
            .filter(|(_, s)| s.axis == axis)
        {
            let end = if up == s.adds { s.hi } else { s.lo };
            if (end - t).abs() > JOIN || !fits(s) {
                continue;
            }
            // A later step may have covered this face or cut it away.
            let above = along(at, h.into, -1e-3);
            let below = along(at, h.into, 1e-3);
            if block.body_holds(below) && !block.body_holds(above) {
                h.mouth = if s.adds {
                    Mouth::End { of: i, up }
                } else {
                    Mouth::Floor { of: i }
                };
                return;
            }
        }
    }
}

fn collect_holes(holes: Vec<Holes>) -> Vec<Holes> {
    let mut out: Vec<Holes> = Vec::new();
    for h in holes {
        let level = |a: V3| dot(a, h.into);
        let twin = out.iter_mut().find(|o| {
            o.mouth == h.mouth
                && o.mouth != Mouth::Covered
                && dist3(o.into, h.into) < 1e-9
                && (level(o.at[0]) - level(h.at[0])).abs() < JOIN
                && o.diameter == h.diameter
                && o.depth == h.depth
                && o.counterbore == h.counterbore
                && o.countersink == h.countersink
                && o.point == h.point
        });
        match twin {
            Some(o) => o.at.extend(h.at),
            None => out.push(h),
        }
    }
    for h in &mut out {
        h.at.sort_by(|a, b| {
            a[2].total_cmp(&b[2])
                .then(a[1].total_cmp(&b[1]))
                .then(a[0].total_cmp(&b[0]))
        });
    }
    out
}

/// Move the faces of side openings from the main outline to the rest: an opening through a
/// wall is drawn from its own side, even where some of its faces run along the main axis.
fn sideways(
    solid: &Solid,
    axis: Axis,
    own: &mut BTreeSet<usize>,
    rims: &mut BTreeMap<usize, Rim>,
    rest: &mut BTreeSet<usize>,
    claimed: &BTreeSet<usize>,
) {
    loop {
        let mut moved = BTreeSet::new();
        for f in own.iter() {
            let outer = solid.part.outer_loop(*f).unwrap_or(0);
            for (_, l) in solid.part.faces[*f]
                .loops
                .iter()
                .enumerate()
                .filter(|(i, _)| *i != outer)
            {
                let edges: BTreeSet<usize> = l.edges.iter().map(|e| e.0).collect();
                let around: BTreeSet<usize> = solid
                    .neighbours(*f)
                    .into_iter()
                    .filter(|n| {
                        solid
                            .part
                            .shared_edges(*f, *n)
                            .iter()
                            .any(|e| edges.contains(e))
                    })
                    .collect();
                // A wall that goes all the way round has a ring at each end, not an opening.
                let i = axis.index();
                let level = |(e, _): &(usize, bool)| {
                    let e = &solid.part.edges[*e];
                    e.samples.iter().all(|p| (p[i] - e.start[i]).abs() < JOIN)
                };
                if solid.stance(*f, axis) == Stance::Wall && l.edges.iter().all(level) {
                    continue;
                }
                // What rises from a cap is a boss, whatever its sides were cut with.
                if let Stance::Cap { height, up } = solid.stance(*f, axis) {
                    let rises = |n: &usize| {
                        let (lo, hi) = solid.span(*n, axis);
                        solid.stance(*n, axis) == Stance::Wall
                            && if up {
                                hi > height + JOIN
                            } else {
                                lo < height - JOIN
                            }
                    };
                    if around.intersection(own).any(rises) {
                        continue;
                    }
                }
                // Inside a wall, what looks like a treated edge is a side of the opening.
                let wall = solid.stance(*f, axis) == Stance::Wall;
                let treated = |n: &usize| wall && rims.contains_key(n);
                if around.iter().any(|n| rest.contains(n) || treated(n)) {
                    moved.extend(around.intersection(own).copied());
                    moved.extend(around.iter().copied().filter(treated));
                }
            }
            let around = solid.neighbours(*f);
            if !around.is_empty()
                && around.iter().any(|n| rest.contains(n))
                && around
                    .iter()
                    .all(|n| rest.contains(n) || claimed.contains(n))
            {
                moved.insert(*f);
            }
        }
        if moved.is_empty() {
            return;
        }
        for f in moved {
            own.remove(&f);
            rims.remove(&f);
            rest.insert(f);
        }
    }
}

/// Move disconnected islands of `own` faces separated from the main body by `rest` faces into
/// `rest` when the whole island and all its neighbouring `rest`/`claimed` faces align with one
/// perpendicular axis (e.g., hexagonal pipe unions/nuts on a side boss or rectangular prongs
/// inside a recessed side socket). Returns `true` if any faces moved.
///
/// Islands containing a `rims` face are left in `own` so main-axis treated rims stay intact.
fn sideways_islands(
    solid: &Solid,
    axis: Axis,
    own: &mut BTreeSet<usize>,
    rims: &mut BTreeMap<usize, Rim>,
    rest: &mut BTreeSet<usize>,
    claimed: &BTreeSet<usize>,
) -> bool {
    if rest.is_empty() {
        return false;
    }
    let mut remaining: BTreeSet<usize> = own.iter().chain(rims.keys()).copied().collect();
    let mut comps: Vec<BTreeSet<usize>> = Vec::new();
    while let Some(first) = remaining.pop_first() {
        let mut comp = BTreeSet::from([first]);
        let mut todo = vec![first];
        while let Some(u) = todo.pop() {
            for n in solid.neighbours(u) {
                if remaining.remove(&n) {
                    comp.insert(n);
                    todo.push(n);
                }
            }
        }
        comps.push(comp);
    }
    if comps.len() <= 1 {
        return false;
    }
    // Rank components by AABB half-surface-area (never collapses to 0 on flat faces and does
    // not penalize thin plates), then AABB perimeter, face count, and lowest face index.
    let keys: Vec<(f64, f64, usize, Option<usize>)> = comps
        .iter()
        .map(|c| {
            let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
            for &f in c {
                let b = solid.part.face_bounds(f);
                for k in 0..3 {
                    lo[k] = lo[k].min(b.min[k]);
                    hi[k] = hi[k].max(b.max[k]);
                }
            }
            let dx = (hi[0] - lo[0]).max(0.);
            let dy = (hi[1] - lo[1]).max(0.);
            let dz = (hi[2] - lo[2]).max(0.);
            let area = dx * dy + dy * dz + dz * dx;
            let perim = dx + dy + dz;
            (area, perim, c.len(), c.first().copied())
        })
        .collect();
    let main_idx = keys
        .iter()
        .enumerate()
        .max_by(|(_, a), (_, b)| {
            a.0.total_cmp(&b.0)
                .then_with(|| a.1.total_cmp(&b.1))
                .then(a.2.cmp(&b.2))
                .then_with(|| b.3.cmp(&a.3))
        })
        .map_or(0, |(i, _)| i);
    let mut moved = BTreeSet::new();
    for (ci, comp) in comps.iter().enumerate() {
        if ci == main_idx || comp.iter().any(|f| rims.contains_key(f)) {
            continue;
        }
        let adj_rest: BTreeSet<usize> = comp
            .iter()
            .flat_map(|f| solid.neighbours(*f))
            .filter(|n| rest.contains(n))
            .collect();
        if adj_rest.is_empty() {
            continue;
        }
        let adj_claimed: BTreeSet<usize> = comp
            .iter()
            .flat_map(|f| solid.neighbours(*f))
            .filter(|n| claimed.contains(n))
            .collect();
        let fits_side = [Axis::X, Axis::Y, Axis::Z].into_iter().any(|a| {
            a != axis
                && comp.iter().all(|f| solid.stance(*f, a) != Stance::Other)
                && adj_rest
                    .iter()
                    .all(|f| solid.stance(*f, a) != Stance::Other)
                && adj_claimed
                    .iter()
                    .all(|f| solid.stance(*f, a) != Stance::Other)
        });
        if fits_side {
            moved.extend(comp.iter().copied());
        }
    }
    if moved.is_empty() || moved.len() >= own.len() {
        return false;
    }
    for f in moved {
        own.remove(&f);
        rims.remove(&f);
        rest.insert(f);
    }
    true
}

/// Move planar walls (and their outward end caps) belonging to perpendicular-axis side
/// features from `own` into `rest` when bracketed on both transverse sides by `rest` walls
/// along the same perpendicular axis (e.g. flat sides of a rounded-rectangle terminal box
/// or flat faces of a hexagonal axle or octagonal strap).
fn sideways_walls(
    solid: &Solid,
    axis: Axis,
    own: &mut BTreeSet<usize>,
    rims: &mut BTreeMap<usize, Rim>,
    rest: &mut BTreeSet<usize>,
    claimed: &BTreeSet<usize>,
) -> bool {
    sideways_walls_inner(solid, axis, own, rims, rest, claimed, false)
}

fn sideways_walls_inner(
    solid: &Solid,
    axis: Axis,
    own: &mut BTreeSet<usize>,
    rims: &mut BTreeMap<usize, Rim>,
    rest: &mut BTreeSet<usize>,
    claimed: &BTreeSet<usize>,
    allow_cap_cross: bool,
) -> bool {
    let side_axes: [Axis; 2] = match axis {
        Axis::X => [Axis::Y, Axis::Z],
        Axis::Y => [Axis::X, Axis::Z],
        Axis::Z => [Axis::X, Axis::Y],
    };
    // Tentatively collect `rims` faces that look like walls of a perpendicular-axis extrude
    // (e.g. horizontal corner cylinders of a side terminal box or slanted walls of a side
    // strap), without touching multi-direction main-axis rim chains. Only commit them if
    // Pass A/B actually moves at least one `own` face or a promoted rim touches existing `rest`.
    let mut promoted_rims: Vec<(usize, Rim)> = Vec::new();
    for (&f, &r) in rims.iter() {
        let is_side_rim = side_axes.iter().any(|&side_axis| {
            solid.stance(f, side_axis) == Stance::Wall
                && solid
                    .neighbours(f)
                    .into_iter()
                    .filter(|n| rims.contains_key(n))
                    .all(|n| solid.stance(n, side_axis) == Stance::Wall)
        });
        if is_side_rim {
            promoted_rims.push((f, r));
        }
    }
    let promoted_touches_rest = promoted_rims.iter().any(|&(f, _)| {
        side_axes.iter().any(|&side_axis| {
            solid.stance(f, side_axis) == Stance::Wall
                && solid
                    .neighbours(f)
                    .into_iter()
                    .any(|n| rest.contains(&n) && solid.stance(n, side_axis) == Stance::Wall)
        })
    });
    for &(f, _) in &promoted_rims {
        rims.remove(&f);
        rest.insert(f);
    }
    if rest.is_empty() {
        return false;
    }

    let mut moved_any_own = false;
    loop {
        let mut moved = BTreeSet::new();
        // Pass A: planar walls along a perpendicular axis whose outer loop is bracketed at
        // both transverse extremes by inward-bending `rest` walls along the same axis.
        for &f in own.iter() {
            if !matches!(solid.part.faces[f].surface, Surface::Plane { .. })
                || rims.values().any(|r| r.wall == f)
                || solid.neighbours(f).iter().any(|n| rims.contains_key(n))
            {
                continue;
            }
            let Some((fp, fn_out)) = solid.outward(f) else {
                continue;
            };
            let outer = solid.part.outer_loop(f).unwrap_or(0);
            let Some(outer_loop) = solid.part.faces[f].loops.get(outer) else {
                continue;
            };
            for side_axis in side_axes {
                if solid.stance(f, side_axis) != Stance::Wall {
                    continue;
                }
                let sd = direction(side_axis);
                let trans = cross(sd, fn_out);
                let trans_len = norm(trans);
                if trans_len < 1e-6 {
                    continue;
                }
                let trans = scale(trans, 1. / trans_len);
                let mut u_min = f64::INFINITY;
                let mut u_max = f64::NEG_INFINITY;
                for &(e, _) in &outer_loop.edges {
                    let edge = &solid.part.edges[e];
                    for p in std::iter::once(&edge.start)
                        .chain(std::iter::once(&edge.end))
                        .chain(&edge.samples)
                    {
                        let u = dot(sub(*p, fp), trans);
                        u_min = u_min.min(u);
                        u_max = u_max.max(u);
                    }
                }
                if !u_min.is_finite() || u_max - u_min <= JOIN {
                    continue;
                }
                let mut has_min = false;
                let mut has_max = false;
                for &(e, _) in &outer_loop.edges {
                    let edge = &solid.part.edges[e];
                    if !matches!(edge.curve, quiddity::kernel::geom::Curve::Line { .. })
                        || edge.samples.is_empty()
                    {
                        continue;
                    }
                    let d = sub(edge.end, edge.start);
                    let len = norm(d);
                    if len <= JOIN || dot(d, sd).abs() <= (1. - 1e-6) * len {
                        continue;
                    }
                    let p2 = flatten(side_axis, edge.start);
                    if !edge
                        .samples
                        .iter()
                        .all(|p| dist(flatten(side_axis, *p), p2) < JOIN)
                    {
                        continue;
                    }
                    let inward_rest = solid.edge_faces(e).iter().any(|&n| {
                        if n == f
                            || !rest.contains(&n)
                            || solid.stance(n, side_axis) != Stance::Wall
                        {
                            return false;
                        }
                        match &solid.part.faces[n].surface {
                            Surface::Cylinder { frame, .. } => {
                                dot(sub(frame.origin, fp), fn_out) < -JOIN
                            }
                            _ => solid
                                .outward(n)
                                .is_some_and(|(np, _)| dot(sub(np, fp), fn_out) < -JOIN),
                        }
                    });
                    if inward_rest {
                        let u = dot(sub(edge.start, fp), trans);
                        if (u - u_min).abs() < JOIN {
                            has_min = true;
                        }
                        if (u - u_max).abs() < JOIN {
                            has_max = true;
                        }
                    }
                }
                if has_min && has_max {
                    moved.insert(f);
                    break;
                }
            }
        }
        // Pass B: outward end caps of perpendicular-axis bosses whose side walls are in `rest`.
        for &f in own.iter() {
            if moved.contains(&f)
                || !matches!(solid.part.faces[f].surface, Surface::Plane { .. })
                || rims.values().any(|r| r.wall == f)
                || solid.neighbours(f).iter().any(|n| rims.contains_key(n))
            {
                continue;
            }
            let outer = solid.part.outer_loop(f).unwrap_or(0);
            let Some(outer_loop) = solid.part.faces[f].loops.get(outer) else {
                continue;
            };
            let outer_edges: BTreeSet<usize> = outer_loop.edges.iter().map(|&(e, _)| e).collect();
            let outer_neighbours: Vec<usize> = solid
                .neighbours(f)
                .into_iter()
                .filter(|&n| {
                    solid
                        .part
                        .shared_edges(f, n)
                        .iter()
                        .any(|e| outer_edges.contains(e))
                })
                .collect();
            for side_axis in side_axes {
                let Stance::Cap { height, up } = solid.stance(f, side_axis) else {
                    continue;
                };
                let terminates_inward = |n: usize| {
                    let (n_lo, n_hi) = solid.span(n, side_axis);
                    if up {
                        n_hi <= height + JOIN && n_lo < height - JOIN
                    } else {
                        n_lo >= height - JOIN && n_hi > height + JOIN
                    }
                };
                let reaches_inward = |n: usize| {
                    let (n_lo, n_hi) = solid.span(n, side_axis);
                    if up {
                        n_lo < height - JOIN
                    } else {
                        n_hi > height + JOIN
                    }
                };
                let mut inward_rest_walls = 0usize;
                let mut curved_rest_wall = false;
                let mut blocked = false;
                let mut rib_lo = f64::INFINITY;
                let mut rib_hi = f64::NEG_INFINITY;
                let mut cap_riders: Vec<(usize, f64, f64)> = Vec::new();
                for &n in &outer_neighbours {
                    if claimed.contains(&n) {
                        blocked = true;
                        break;
                    }
                    if solid.stance(n, side_axis) != Stance::Wall {
                        continue;
                    }
                    if rest.contains(&n) || moved.contains(&n) {
                        if terminates_inward(n) {
                            inward_rest_walls += 1;
                            let (n_lo, n_hi) = solid.span(n, side_axis);
                            rib_lo = rib_lo.min(n_lo);
                            rib_hi = rib_hi.max(n_hi);
                            if matches!(solid.part.faces[n].surface, Surface::Cylinder { .. }) {
                                curved_rest_wall = true;
                            }
                        } else {
                            // A `rest` wall extending outward past this cap means `f` is a
                            // recessed step/floor rather than a boss's outward end cap.
                            blocked = true;
                            break;
                        }
                    } else if own.contains(&n) && !moved.contains(&n) && reaches_inward(n) {
                        // In fallback mode, a main-axis horizontal cap that spans continuously
                        // across `f` (a boss top or deck the side rib meets flush) stays in `own`,
                        // while a rim-free cap terminating strictly within the rib's inward band
                        // (a flat top step of the rib itself) rides along into `rest`.
                        if allow_cap_cross && matches!(solid.stance(n, axis), Stance::Cap { .. }) {
                            if terminates_inward(n)
                                && !rims.values().any(|r| r.wall == n)
                                && !solid.neighbours(n).iter().any(|m| rims.contains_key(m))
                            {
                                let (n_lo, n_hi) = solid.span(n, side_axis);
                                cap_riders.push((n, n_lo, n_hi));
                            }
                        } else {
                            blocked = true;
                            break;
                        }
                    }
                }
                let single_cyl_cap =
                    inward_rest_walls == 1 && curved_rest_wall && outer_neighbours.len() == 1;
                if (inward_rest_walls >= 2 || single_cyl_cap) && !blocked {
                    moved.insert(f);
                    if inward_rest_walls >= 2 {
                        for (n, n_lo, n_hi) in cap_riders {
                            if n_lo >= rib_lo - JOIN && n_hi <= rib_hi + JOIN {
                                moved.insert(n);
                            }
                        }
                    }
                    break;
                }
            }
        }
        if moved.is_empty() {
            break;
        }
        for f in moved {
            own.remove(&f);
            rest.insert(f);
        }
        moved_any_own = true;
        sideways(solid, axis, own, rims, rest, claimed);
    }
    if !moved_any_own && !promoted_touches_rest {
        // Nothing beyond isolated single-direction rims would change — roll back tentative
        // rim promotions so we don't trigger redundant fallback checks on main-axis fillets.
        for (f, r) in promoted_rims {
            rest.remove(&f);
            rims.insert(f, r);
        }
        return false;
    }
    if moved_any_own {
        sideways_islands(solid, axis, own, rims, rest, claimed);
    }
    true
}

/// Faces that touch, together. Flats on a bar are cuts of their own, and those at one level
/// are one cut.
fn groups(solid: &Solid, faces: &BTreeSet<usize>, flats: &BTreeSet<usize>) -> Vec<BTreeSet<usize>> {
    let lone: BTreeSet<usize> = faces.intersection(flats).copied().collect();
    if lone.len() == faces.len() {
        return lone.into_iter().map(|f| BTreeSet::from([f])).collect();
    }
    if !lone.is_empty() {
        let mut out = groups(solid, &(faces - &lone), &BTreeSet::new());
        out.extend(lone.into_iter().map(|f| BTreeSet::from([f])));
        return out;
    }
    let mut left = faces.clone();
    let mut out = Vec::new();
    while let Some(first) = left.pop_first() {
        let mut group = BTreeSet::from([first]);
        let mut todo = vec![first];
        while let Some(f) = todo.pop() {
            for n in solid.neighbours(f) {
                if left.remove(&n) {
                    group.insert(n);
                    todo.push(n);
                }
            }
        }
        out.push(group);
    }
    out
}

/// Slices of an opening, which must be closed all round unless it may be open.
fn side_slabs(
    solid: &Solid,
    axis: Axis,
    group: &BTreeSet<usize>,
    rims: &BTreeMap<usize, Rim>,
    claimed: &BTreeSet<usize>,
    open: Option<(V3, V3)>,
    around: (V3, V3),
) -> Result<Vec<Slab>, String> {
    let layers = slabs(
        solid,
        axis,
        group,
        rims,
        claimed,
        Stock::Profile,
        Close::Outside(around.0, around.1),
    )?;
    // Closing one outside the part takes it past the box.
    let (lo, hi) = (flatten(axis, around.0), flatten(axis, around.1));
    let beyond = layers.iter().flat_map(|s| &s.loops).any(|l| {
        let (a, b) = l.bounds();
        (0..2).any(|i| a[i] < lo[i] - 0.5 || b[i] > hi[i] + 0.5)
    });
    if beyond && open.is_none() {
        Err("it's open".into())
    } else {
        Ok(layers)
    }
}

/// The cuts that make an opening, and the edges treated on them.
type Opening = (Vec<Prism>, Vec<RimRun>);

/// Whether `inner` lies strictly inside `outer` (no crossing or grazing wall contact).
fn strictly_inside(inner: &Loop, outer: &Loop) -> bool {
    if inner.pieces.is_empty() || outer.pieces.is_empty() {
        return false;
    }
    let inner_ok = inner.pieces.iter().all(|q| {
        [0., 0.25, 0.5, 0.75].into_iter().all(|s| {
            let pt = q.at(s);
            outer.contains(pt) && outer.distance(pt) > JOIN
        })
    });
    if !inner_ok {
        return false;
    }
    outer
        .pieces
        .iter()
        .all(|q| [0., 0.5].into_iter().all(|s| !inner.contains(q.at(s))))
}

/// Whether two loops overlap or nest inside each other.
fn loops_overlap(a: &Loop, b: &Loop) -> bool {
    if a.pieces.is_empty() || b.pieces.is_empty() {
        return false;
    }
    let (alo, ahi) = a.bounds();
    let (blo, bhi) = b.bounds();
    if ahi[0] < blo[0] - JOIN
        || bhi[0] < alo[0] - JOIN
        || ahi[1] < blo[1] - JOIN
        || bhi[1] < alo[1] - JOIN
    {
        return false;
    }
    a.contains(b.inner_point())
        || b.contains(a.inner_point())
        || a.pieces.iter().any(|q| {
            [0., 0.25, 0.5, 0.75]
                .into_iter()
                .any(|s| b.contains(q.at(s)))
        })
        || b.pieces.iter().any(|q| {
            [0., 0.25, 0.5, 0.75]
                .into_iter()
                .any(|s| a.contains(q.at(s)))
        })
}

/// Normalize a loop to CCW (positive signed area).
fn to_ccw(l: Loop) -> Loop {
    if l.area() < 0. {
        Loop {
            pieces: l.pieces.iter().rev().map(|p| p.reversed()).collect(),
        }
    } else {
        l
    }
}

/// Fold inner opposite-polarity prisms strictly nested inside an earlier enclosing outer prism
/// into its `voids`, producing a hollow extrude (`outer - inner`) or annular cut
/// (`outer - island`) that leaves material inside the void untouched.
fn fold_hollow(prisms: &[Prism]) -> Option<Vec<Prism>> {
    if prisms.len() < 2 {
        return None;
    }
    let mut parent: Vec<Option<usize>> = vec![None; prisms.len()];
    for (i, inner) in prisms.iter().enumerate() {
        if !inner.voids.is_empty() || inner.outline.pieces.is_empty() {
            continue;
        }
        let inner_area = inner.outline.area().abs();
        parent[i] = prisms[..i]
            .iter()
            .enumerate()
            .filter(|&(_, outer)| {
                let ends_ok = if outer.adds {
                    // For a hollow boss, its bore may stop slightly shallower on a curved base
                    // while sharing the outer cap end.
                    outer.lo <= inner.lo + JOIN
                        && inner.hi <= outer.hi + JOIN
                        && ((outer.lo - inner.lo).abs() < JOIN
                            || (outer.hi - inner.hi).abs() < JOIN)
                } else {
                    (outer.lo - inner.lo).abs() < JOIN && (outer.hi - inner.hi).abs() < JOIN
                };
                outer.axis == inner.axis
                    && outer.adds != inner.adds
                    && ends_ok
                    && outer.outline.area().abs() > inner_area + JOIN * JOIN
                    && strictly_inside(&inner.outline, &outer.outline)
            })
            .min_by(|(_, a), (_, b)| a.outline.area().abs().total_cmp(&b.outline.area().abs()))
            .map(|(j, _)| j);
    }
    // Reject folding if an intervening unrelated prism between `pid` and `i` overlaps `inner`
    // (sequential evaluation order would change).
    let mut children: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (i, p) in parent.iter().enumerate() {
        if let Some(pid) = *p
            && parent[pid].is_none()
            && !parent.contains(&Some(i))
        {
            let inner_ref = &prisms[i];
            let blocked_by_intervening = (pid + 1..i).any(|k| {
                parent[k] != Some(pid) && {
                    let mid = &prisms[k];
                    mid.axis == inner_ref.axis
                        && mid.lo < inner_ref.hi - JOIN
                        && inner_ref.lo < mid.hi - JOIN
                        && loops_overlap(&mid.outline, &inner_ref.outline)
                }
            });
            if !blocked_by_intervening {
                children.entry(pid).or_default().push(i);
            }
        }
    }
    if children.is_empty() {
        return None;
    }
    let mut replacements: BTreeMap<usize, Vec<Prism>> = BTreeMap::new();
    let mut consumed: BTreeSet<usize> = BTreeSet::new();
    for (pid, kids) in children {
        let outer = &prisms[pid];
        // Fast path: try folding all kids into `outer` directly (deduplicating identical voids).
        let mut single = outer.clone();
        let mut single_ok = true;
        for &k in &kids {
            let norm_inner = to_ccw(prisms[k].outline.clone());
            if single.voids.iter().any(|v| v.same(&norm_inner)) {
                continue;
            }
            if single.voids.iter().any(|v| loops_overlap(v, &norm_inner)) {
                single_ok = false;
                break;
            }
            single.voids.push(norm_inner);
        }
        if single_ok {
            replacements.insert(pid, vec![single]);
            consumed.extend(kids);
            continue;
        }
        // When distinct overlapping voids occupy axially disjoint bands of `outer` (e.g. a
        // stepped bore or a deck + lip stacked on one outer outline), split `outer` into one
        // hollow prism per axial band.
        if !outer.adds
            || !outer.lo.is_finite()
            || !outer.hi.is_finite()
            || outer.hi <= outer.lo + JOIN
        {
            continue;
        }
        let norm_kids: Vec<Loop> = kids
            .iter()
            .map(|&k| to_ccw(prisms[k].outline.clone()))
            .collect();
        // Only distinct laterally overlapping voids need to be axially disjoint; a laterally
        // disjoint through-hole can coexist across multiple stepped bands.
        let disjoint = (0..kids.len()).all(|a| {
            (a + 1..kids.len()).all(|b| {
                let pa = &prisms[kids[a]];
                let pb = &prisms[kids[b]];
                norm_kids[a].same(&norm_kids[b])
                    || !loops_overlap(&norm_kids[a], &norm_kids[b])
                    || pa.hi <= pb.lo + JOIN
                    || pb.hi <= pa.lo + JOIN
            })
        });
        if !disjoint {
            continue;
        }
        let mut cuts: Vec<f64> = vec![outer.lo, outer.hi];
        for &k in &kids {
            if prisms[k].lo.is_finite() {
                cuts.push(prisms[k].lo.clamp(outer.lo, outer.hi));
            }
            if prisms[k].hi.is_finite() {
                cuts.push(prisms[k].hi.clamp(outer.lo, outer.hi));
            }
        }
        cuts.sort_by(f64::total_cmp);
        cuts.dedup_by(|a, b| (*a - *b).abs() < JOIN);
        let mut bands: Vec<Prism> = Vec::new();
        let mut bands_ok = true;
        for w in cuts.windows(2) {
            let (blo, bhi) = (w[0], w[1]);
            if bhi - blo <= JOIN {
                continue;
            }
            let mid = 0.5 * (blo + bhi);
            let mut band = Prism {
                lo: blo,
                hi: bhi,
                voids: outer.voids.clone(),
                ..outer.clone()
            };
            for (&k, norm_inner) in kids.iter().zip(&norm_kids) {
                let kp = &prisms[k];
                if kp.lo <= mid && mid <= kp.hi {
                    if band.voids.iter().any(|v| v.same(norm_inner)) {
                        continue;
                    }
                    if band.voids.iter().any(|v| loops_overlap(v, norm_inner)) {
                        bands_ok = false;
                        break;
                    }
                    band.voids.push(norm_inner.clone());
                }
            }
            if !bands_ok {
                break;
            }
            bands.push(band);
        }
        if !bands_ok || bands.is_empty() {
            continue;
        }
        replacements.insert(pid, bands);
        consumed.extend(kids);
    }
    if consumed.is_empty() {
        return None;
    }
    let mut out = Vec::with_capacity(prisms.len());
    for (i, p) in prisms.iter().enumerate() {
        if consumed.contains(&i) {
            continue;
        }
        if let Some(rep) = replacements.remove(&i) {
            out.extend(rep);
        } else {
            out.push(p.clone());
        }
    }
    Some(out)
}

/// The ways in which an opening could be cut from another side, if any.
fn side_cuts(
    solid: &Solid,
    main: Option<Axis>,
    group: &BTreeSet<usize>,
    claimed: &BTreeSet<usize>,
    around: (V3, V3),
    allow_cap_loop: bool,
) -> Result<Vec<Opening>, String> {
    side_cuts_inner(solid, main, group, claimed, around, allow_cap_loop, 0)
}

fn face_explained_by_prisms(solid: &Solid, f: usize, prisms: &[Prism]) -> bool {
    let Some((mut p, _)) = solid.outward(f) else {
        return false;
    };
    // `solid.outward` returns the centroid of a mesh triangle, which sags inward on curved
    // cylinders by more than `TOL`; snap it back onto the analytical cylinder surface.
    if let Surface::Cylinder { frame, radius } = &solid.part.faces[f].surface {
        let d = sub(p, frame.origin);
        let axial = scale(frame.z, dot(d, frame.z));
        let radial = sub(d, axial);
        let r = norm(radial);
        if r > 1e-9 {
            p = add(add(frame.origin, axial), scale(radial, *radius / r));
        }
    }
    const TOL: f64 = 5e-3;
    for axis in [Axis::X, Axis::Y, Axis::Z] {
        let matching: Vec<&Prism> = prisms.iter().filter(|pr| pr.axis == axis).collect();
        if matching.is_empty() {
            continue;
        }
        let uv = flatten(axis, p);
        match solid.stance(f, axis) {
            Stance::Cap { height, .. } => {
                if matching.iter().any(|pr| {
                    ((height - pr.lo).abs() < TOL || (height - pr.hi).abs() < TOL)
                        && (pr.contains_uv(uv) || pr.boundary_distance(uv) < TOL)
                }) {
                    return true;
                }
            }
            Stance::Wall => {
                let (f_lo, f_hi) = solid.span(f, axis);
                let is_curved = !matches!(solid.part.faces[f].surface, Surface::Plane { .. });
                // For curved walls, also verify the face's loop vertices lie on the prism
                // boundary so a grazing tangent cylinder cannot match on its centroid alone.
                let verts_uv: Vec<P2> = if is_curved {
                    solid.part.faces[f]
                        .loops
                        .iter()
                        .flat_map(|l| &l.edges)
                        .flat_map(|&(e, _)| {
                            let edge = &solid.part.edges[e];
                            [flatten(axis, edge.start), flatten(axis, edge.end)]
                        })
                        .collect()
                } else {
                    Vec::new()
                };
                let mut spans: Vec<(f64, f64)> = matching
                    .into_iter()
                    .filter(|pr| {
                        pr.boundary_distance(uv) < TOL
                            && verts_uv.iter().all(|&v| pr.boundary_distance(v) < TOL)
                    })
                    .map(|pr| (pr.lo, pr.hi))
                    .collect();
                if spans.is_empty() {
                    continue;
                }
                spans.sort_by(|a, b| a.0.total_cmp(&b.0));
                let mut cur_lo = spans[0].0;
                let mut cur_hi = spans[0].1;
                for (lo, hi) in spans.into_iter().skip(1) {
                    if lo <= cur_hi + TOL {
                        cur_hi = cur_hi.max(hi);
                    } else {
                        if cur_lo <= f_lo + TOL && cur_hi >= f_hi - TOL {
                            return true;
                        }
                        cur_lo = lo;
                        cur_hi = hi;
                    }
                }
                if cur_lo <= f_lo + TOL && cur_hi >= f_hi - TOL {
                    return true;
                }
            }
            Stance::Other => {}
        }
    }
    false
}

fn push_opening_with_hollow(out: &mut Vec<Opening>, cand: Opening) {
    let mut push_one = |c: Opening| {
        let dup = out.iter().any(|(oc, or): &Opening| {
            or.len() == c.1.len()
                && oc.len() == c.0.len()
                && oc.iter().zip(&c.0).all(|(a, b)| a.same(b))
        });
        if !dup {
            out.push(c);
        }
    };
    // Offer the unfolded prisms first so already-matching plans stay untouched on ties,
    // and the folded hollow candidate second so it wins whenever the inner prism over-cuts
    // overlapping material.
    let hollow = fold_hollow(&cand.0).map(|h| (h, cand.1.clone()));
    push_one(cand);
    if let Some(h) = hollow {
        push_one(h);
    }
}

fn side_cuts_inner(
    solid: &Solid,
    main: Option<Axis>,
    group: &BTreeSet<usize>,
    claimed: &BTreeSet<usize>,
    around: (V3, V3),
    allow_cap_loop: bool,
    depth: u8,
) -> Result<Vec<Opening>, String> {
    let mut out = Vec::new();
    let mut push_unique = |cand: Opening| push_opening_with_hollow(&mut out, cand);
    // Cache per-axis rims and odd-face checks once so the closed/open and side-boss passes
    // don't recompute expensive `solid.rim` (`free_rim`) calls.
    let candidate_axes: Vec<Axis> = [Axis::X, Axis::Y, Axis::Z]
        .into_iter()
        .filter(|a| Some(*a) != main)
        .collect();
    let axis_rims: Vec<(Axis, BTreeMap<usize, Rim>, bool)> = candidate_axes
        .iter()
        .map(|&axis| {
            let mut rims = BTreeMap::new();
            for f in group
                .iter()
                .filter(|f| solid.stance(**f, axis) == Stance::Other)
            {
                if let Some(r) = solid.rim(*f, axis) {
                    rims.insert(*f, r);
                }
            }
            let odd = group.iter().any(|f| {
                solid.stance(*f, axis) == Stance::Other
                    && !rims.contains_key(f)
                    && !solid.is_rim_corner(*f, axis, &rims)
            });
            (axis, rims, odd)
        })
        .collect();

    // An opening with a wall all round says plainly which way it goes, so look for that first.
    let outside_group: BTreeSet<usize> = (0..solid.part.faces.len())
        .filter(|f| !group.contains(f))
        .collect();
    // At `depth > 0` (after splitting a mixed-axis group), also try skipping `!group` so
    // inner loops left by perpendicular features (e.g. a Z-axis gland on an X-axis box face)
    // are healed, while keeping `claimed` first so single-face cuts aren't dropped by `unroll`.
    let side_skips: Vec<&BTreeSet<usize>> = if depth > 0 {
        vec![claimed, &outside_group]
    } else {
        vec![claimed]
    };
    for &side_skip in &side_skips {
        for open in [None, Some(around)] {
            for (axis, rims, odd) in &axis_rims {
                if *odd {
                    continue;
                }
                let Ok(layers) = side_slabs(solid, *axis, group, rims, side_skip, open, around)
                else {
                    continue;
                };
                let cuts = prisms(*axis, &layers, None);
                if cuts.is_empty() {
                    continue;
                }
                let Ok(runs) = edge_runs(solid, *axis, rims, side_skip, &[], Stock::Profile) else {
                    continue;
                };
                push_unique((cuts, runs));
            }
        }
    }
    // It may end on a flat of the body, and then goes along that instead of through it.
    for &axis in &candidate_axes {
        let flat = |f: &usize| {
            matches!(solid.part.faces[*f].surface, Surface::Plane { .. })
                && solid.stance(*f, axis) == Stance::Wall
        };
        if !group.iter().all(flat) {
            continue;
        }
        let mut with = group.clone();
        for f in group {
            with.extend(solid.neighbours(*f).into_iter().filter(|n| {
                let up = main.map(|m| solid.stance(*n, m));
                !claimed.contains(n) && flat(n) && matches!(up, Some(Stance::Cap { .. }))
            }));
        }
        if with.len() == group.len() {
            continue;
        }
        let rests: Vec<usize> = with.difference(group).copied().collect();
        if group.len() >= 2 {
            // For multi-wall grooves (e.g. dovetails), prefer caps that bridge >= 2 walls
            // in `group` so outer body faces don't fold the open cut back over itself.
            let bridge_rests: Vec<usize> = rests
                .iter()
                .copied()
                .filter(|&cap| {
                    solid
                        .neighbours(cap)
                        .into_iter()
                        .filter(|n| group.contains(n))
                        .count()
                        >= 2
                })
                .collect();
            if !bridge_rests.is_empty()
                && let Some(c) = resting_cut(solid, axis, group, &bridge_rests, claimed, around)
            {
                push_unique((vec![c], Vec::new()));
            }
        }
        if let Some(c) = resting_cut(solid, axis, group, &rests, claimed, around) {
            push_unique((vec![c], Vec::new()));
        }
    }
    // One slope takes off a corner, and leaves alone whatever stands further out.
    if let [f] = group.iter().copied().collect::<Vec<_>>()[..]
        && let Some(c) = corner_cut(solid, f, claimed)
    {
        push_unique((vec![c], Vec::new()));
    }
    // Or it may be an additive side boss whose walls are notched where it enters the body
    // (`!group`), so healing `skip = !group` notches restores its full closed cross-section.
    for (axis, rims, odd) in &axis_rims {
        if *odd
            || !group
                .iter()
                .any(|f| solid.stance(*f, *axis) == Stance::Wall)
        {
            continue;
        }
        let mut produced_boss = false;
        if let Ok(layers) = slabs(
            solid,
            *axis,
            group,
            rims,
            &outside_group,
            Stock::Profile,
            Close::Never,
        ) {
            let bosses = prisms(*axis, &layers, None);
            if !bosses.is_empty()
                && bosses.iter().any(|b| b.adds)
                && let Ok(runs) = edge_runs(solid, *axis, rims, &outside_group, &[], Stock::Profile)
            {
                push_unique((bosses, runs));
                produced_boss = true;
            }
        }
        // Fallback when base notches prevent `slabs` from closing: slice just inside each
        // outward end cap where the boss's perimeter is intact.
        if !produced_boss
            && rims.is_empty()
            && let Some(bosses) =
                cap_bosses_inner(solid, *axis, group, &outside_group, allow_cap_loop)
        {
            push_unique((bosses, Vec::new()));
        }
    }
    // Or it may be a bump that stands on the body, and is only part of a cylinder.
    for &axis in &candidate_axes {
        let along = |f: &usize| solid.stance(*f, axis) != Stance::Other;
        if !group.iter().all(along) {
            continue;
        }
        let layers = slabs(
            solid,
            axis,
            group,
            &BTreeMap::new(),
            claimed,
            Stock::Profile,
            Close::Inside,
        );
        let bumps = layers.map(|l| prisms(axis, &l, None)).unwrap_or_default();
        if !bumps.is_empty() && bumps.iter().all(|b| b.adds) {
            push_unique((bumps, Vec::new()));
        }
    }
    // When a touching group mixes features along perpendicular axes (so every single axis
    // sees `odd == true` on the full group, or misses a perpendicular rounded boss), seed
    // partial openings from the subset of faces aligned with each candidate axis; the residual
    // pass below then recovers the remaining faces along their own axis.
    drop(push_unique);
    // When no perpendicular axis explains `group`, it may be a main-axis post-rim boss
    // (moved out of `own` by `rim_piercers`, e.g. a curved arm or stop piercing a chamfer).
    // Route candidates through `push_opening_with_hollow` so `fold_hollow` and dedup apply,
    // and try `cap_bosses` before `Close::Inside` so a notched cap isn't shadowed.
    if out.is_empty()
        && let Some(axis) = main
        && group
            .iter()
            .all(|f| solid.stance(*f, axis) != Stance::Other)
        && group.iter().any(|f| solid.stance(*f, axis) == Stance::Wall)
    {
        let empty = BTreeMap::new();
        let mut produced_main = false;
        if let Ok(layers) = slabs(
            solid,
            axis,
            group,
            &empty,
            &outside_group,
            Stock::Profile,
            Close::Never,
        ) {
            let bumps = prisms(axis, &layers, None);
            if !bumps.is_empty() && bumps.iter().any(|b| b.adds) {
                push_opening_with_hollow(&mut out, (bumps, Vec::new()));
                produced_main = true;
            }
        }
        if !produced_main
            && let Some(bosses) =
                cap_bosses_inner(solid, axis, group, &outside_group, allow_cap_loop)
        {
            push_opening_with_hollow(&mut out, (bosses, Vec::new()));
        }
        for skip_set in [claimed, &outside_group] {
            if let Ok(layers) = slabs(
                solid,
                axis,
                group,
                &empty,
                skip_set,
                Stock::Profile,
                Close::Inside,
            ) {
                let bumps = prisms(axis, &layers, None);
                if !bumps.is_empty() && bumps.iter().any(|b| b.adds) {
                    push_opening_with_hollow(&mut out, (bumps, Vec::new()));
                }
            }
        }
    }
    if depth == 0 {
        let opening_same = |a: &Opening, b: &Opening| {
            a.1.len() == b.1.len()
                && a.0.len() == b.0.len()
                && a.0.iter().zip(&b.0).all(|(x, y)| x.same(y))
        };
        let mut base_cands: Vec<Opening> = out.clone();
        for &(axis, _, odd) in &axis_rims {
            if !odd {
                continue;
            }
            let aligned: BTreeSet<usize> = group
                .iter()
                .copied()
                .filter(|&f| solid.stance(f, axis) != Stance::Other)
                .collect();
            if aligned.is_empty() || aligned.len() == group.len() {
                continue;
            }
            // Strip flat walls and end caps that belong to perpendicular-axis features in
            // `group \ aligned` (e.g. hex flats/caps of a Z-axis gland touching an X-axis box,
            // or a Z-axis rounded bracket touching an X-axis cylindrical pilot).
            let mut pure_aligned = aligned.clone();
            let mut other_sub: BTreeSet<usize> = group
                .iter()
                .copied()
                .filter(|f| !aligned.contains(f))
                .collect();
            let mut empty_rims = BTreeMap::new();
            let purified = sideways_walls(
                solid,
                axis,
                &mut pure_aligned,
                &mut empty_rims,
                &mut other_sub,
                claimed,
            ) && !pure_aligned.is_empty();
            let subsets: Vec<&BTreeSet<usize>> = if purified {
                vec![&pure_aligned, &aligned]
            } else {
                vec![&aligned]
            };
            let mut seen_subs: BTreeSet<BTreeSet<usize>> = BTreeSet::new();
            for subset in subsets {
                for sub in groups(solid, subset, &BTreeSet::new()) {
                    if !seen_subs.insert(sub.clone()) {
                        continue;
                    }
                    if let Ok(ways) = side_cuts_inner(
                        solid,
                        main,
                        &sub,
                        claimed,
                        around,
                        allow_cap_loop,
                        depth + 1,
                    ) {
                        for w in ways {
                            if !base_cands.iter().any(|e| opening_same(e, &w)) {
                                base_cands.push(w);
                            }
                        }
                    }
                }
            }
        }
        // Run the residual pass over deduplicated full-group and axis-subset candidates,
        // bounding combinations per base candidate so early unfolded candidates cannot
        // starve later folded hollow or perpendicular-axis candidates.
        let mut extra: Vec<Opening> = Vec::new();
        for (prisms, runs) in base_cands {
            if !runs.is_empty() && (group.len() > 12 || runs.len() > 1) {
                continue;
            }
            let covered_rim = |f: usize| {
                !runs.is_empty()
                    && runs.iter().any(|run| {
                        axis_rims
                            .iter()
                            .any(|(ax, rims, _)| *ax == run.axis && rims.contains_key(&f))
                    })
            };
            let mut explained_non_rim = false;
            let mut leftover = BTreeSet::new();
            for &f in group {
                if covered_rim(f) {
                    continue;
                }
                if face_explained_by_prisms(solid, f, &prisms) {
                    explained_non_rim = true;
                } else {
                    leftover.insert(f);
                }
            }
            if !explained_non_rim || leftover.is_empty() {
                continue;
            }
            let sub_groups = groups(solid, &leftover, &BTreeSet::new());
            let mut per_sub: Vec<Vec<Opening>> = Vec::with_capacity(sub_groups.len());
            let mut all_ok = true;
            for sub in &sub_groups {
                let Ok(ways) =
                    side_cuts_inner(solid, main, sub, claimed, around, allow_cap_loop, depth + 1)
                else {
                    all_ok = false;
                    break;
                };
                if ways.is_empty() {
                    all_ok = false;
                    break;
                }
                per_sub.push(ways);
            }
            if !all_ok {
                continue;
            }
            // Combine candidate ways across residual sub-groups (capped per base candidate).
            let same_rim_run = |a: &RimRun, b: &RimRun| {
                a.axis == b.axis
                    && a.rim_of == b.rim_of
                    && a.rim.up == b.rim.up
                    && a.rim.convex == b.rim.convex
                    && a.rim.round == b.rim.round
                    && (a.rim.height - b.rim.height).abs() < JOIN
                    && (a.rim.along - b.rim.along).abs() < JOIN
                    && (a.rim.across - b.rim.across).abs() < JOIN
                    && a.pieces.len() == b.pieces.len()
                    && a.pieces.iter().all(|p| b.pieces.iter().any(|q| q.same(p)))
            };
            let mut combos: Vec<(Vec<Prism>, Vec<RimRun>)> = vec![(Vec::new(), runs.clone())];
            for ways in per_sub {
                let mut next = Vec::new();
                for (cp, cr) in &combos {
                    for (wp, wr) in &ways {
                        if next.len() >= 8 {
                            break;
                        }
                        let mut p = cp.clone();
                        p.extend(wp.iter().cloned());
                        let mut r = cr.clone();
                        for run in wr {
                            if !r.iter().any(|e| same_rim_run(e, run)) {
                                r.push(run.clone());
                            }
                        }
                        next.push((p, r));
                    }
                    if next.len() >= 8 {
                        break;
                    }
                }
                combos = next;
            }
            let mut added_here = 0usize;
            for (sub_prisms, sub_runs) in combos {
                if sub_prisms.is_empty() || added_here >= 16 {
                    break;
                }
                let mut first_order = prisms.clone();
                first_order.extend(sub_prisms.iter().cloned());
                extra.push((first_order, sub_runs.clone()));
                added_here += 1;
                let mixed = (prisms.iter().any(|p| p.adds) && sub_prisms.iter().any(|p| !p.adds))
                    || (prisms.iter().any(|p| !p.adds) && sub_prisms.iter().any(|p| p.adds));
                if mixed && added_here < 16 {
                    let mut swapped = sub_prisms;
                    swapped.extend(prisms.clone());
                    extra.push((swapped, sub_runs));
                    added_here += 1;
                }
            }
        }
        for cand in extra {
            if !out.iter().any(|e| opening_same(e, &cand)) {
                out.push(cand);
            }
        }
    }
    Ok(out)
}

/// Recover additive side bosses (including hollow ones with inner bores) from a face
/// group by slicing just inside each outward end cap along `axis`, where the boss's
/// perimeter is intact even if its base is notched by curved or stepped main-body faces.
#[cfg_attr(not(test), allow(dead_code))]
fn cap_bosses(
    solid: &Solid,
    axis: Axis,
    group: &BTreeSet<usize>,
    skip: &BTreeSet<usize>,
) -> Option<Vec<Prism>> {
    cap_bosses_inner(solid, axis, group, skip, false)
}

fn cap_bosses_inner(
    solid: &Solid,
    axis: Axis,
    group: &BTreeSet<usize>,
    skip: &BTreeSet<usize>,
    allow_cap_loop: bool,
) -> Option<Vec<Prism>> {
    let ax = axis.index();
    let mut walls: BTreeMap<usize, crate::solid::Wall> = BTreeMap::new();
    let mut caps: Vec<(usize, f64, bool)> = Vec::new();
    for &f in group {
        match solid.stance(f, axis) {
            Stance::Wall => {
                if let Some(w) = solid.unroll(f, axis, skip, Stock::Profile) {
                    walls.insert(f, w);
                }
            }
            Stance::Cap { height, up } => caps.push((f, height, up)),
            Stance::Other => return None,
        }
    }
    if walls.is_empty() || caps.is_empty() {
        return None;
    }
    let mut prisms_out: Vec<Prism> = Vec::new();
    for (cap_f, height, up) in caps {
        // Walls of `group` bordering this cap on its inward (material) side.
        let cap_walls: Vec<(usize, &crate::solid::Wall)> = solid
            .neighbours(cap_f)
            .into_iter()
            .filter_map(|n| walls.get(&n).map(|w| (n, w)))
            .filter(|(_, w)| {
                if up {
                    (w.hi - height).abs() < JOIN && w.lo < height - JOIN
                } else {
                    (w.lo - height).abs() < JOIN && w.hi > height + JOIN
                }
            })
            .collect();
        if cap_walls.is_empty() {
            continue;
        }
        let min_span = cap_walls
            .iter()
            .map(|(_, w)| w.hi - w.lo)
            .fold(f64::INFINITY, f64::min);
        if min_span <= JOIN {
            continue;
        }
        let eps = (min_span * 0.05)
            .min(0.25)
            .max((min_span * 0.5).min(2. * JOIN));
        let at = if up { height - eps } else { height + eps };
        // Track each wall's clamped axial span alongside its cross-section pieces so outer
        // shells and shallower inner bores keep their own depths without overshooting the solid.
        let mut wall_spans: Vec<(Piece, f64, f64)> = Vec::new();
        let mut pieces = Vec::new();
        for &(wf, w) in &cap_walls {
            let Some(ps) = w.cross(at) else {
                pieces.clear();
                break;
            };
            let (raw_lo, raw_hi) = solid.span(wf, axis);
            let (w_lo, w_hi) = if up {
                (w.lo.min(raw_lo).clamp(solid.lo[ax], height - JOIN), height)
            } else {
                (height, w.hi.max(raw_hi).clamp(height + JOIN, solid.hi[ax]))
            };
            for p in ps {
                wall_spans.push((p, w_lo, w_hi));
                pieces.push(p);
            }
        }
        if pieces.is_empty() {
            continue;
        }
        let (loops, used_cap_loop) = if let Some(ls) = Loop::chain(pieces) {
            (ls, false)
        } else if allow_cap_loop && let Some(l) = planar_cap_loop(solid, cap_f, axis, group) {
            (vec![l], true)
        } else {
            continue;
        };
        // Emit outer additive loops first, then any contained negative inner bores, ordered
        // by nesting depth so hollow bosses preserve their bores.
        let mut staged: Vec<(usize, Prism)> = Vec::new();
        for (li, l) in loops.iter().enumerate() {
            let pt = l.inner_point();
            let depth = loops
                .iter()
                .enumerate()
                .filter(|(lj, other)| *lj != li && other.contains(pt))
                .count();
            let adds = l.area() > 0.;
            // Top-level negative loops aren't bosses; inner negative loops inside an additive
            // outer loop are bores of a hollow boss.
            if !adds && depth == 0 {
                continue;
            }
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for (wp, wlo, whi) in &wall_spans {
                if l.distance(wp.at(0.5)) < JOIN {
                    lo = lo.min(*wlo);
                    hi = hi.max(*whi);
                }
            }
            if !lo.is_finite() && used_cap_loop {
                for (_, wlo, whi) in &wall_spans {
                    lo = lo.min(*wlo);
                    hi = hi.max(*whi);
                }
            }
            if !lo.is_finite() || hi <= lo + JOIN {
                continue;
            }
            staged.push((
                depth,
                Prism {
                    adds,
                    axis,
                    lo: tidy(lo),
                    hi: tidy(hi),
                    voids: Vec::new(),
                    named: l.named(),
                    outline: l.clone(),
                },
            ));
        }
        staged.sort_by_key(|(depth, _)| *depth);
        for (_, p) in staged {
            if !prisms_out.iter().any(|o| o.same(&p)) {
                prisms_out.push(p);
            }
        }
    }
    (!prisms_out.is_empty()).then_some(prisms_out)
}

/// Project a planar cap face's own outer B-rep loop onto `axis` as a CCW 2D `Loop` (lines and
/// circular arcs only). Used when a side rib/bridge merges into main-body cylinders or plates
/// so its wall faces in `group` do not close on their own. Rejects caps with inner holes or
/// curved edges inherited from external (`!group`) cylinders, which would kiss a curved bore
/// with zero volumetric overlap.
fn planar_cap_loop(
    solid: &Solid,
    cap_f: usize,
    axis: Axis,
    group: &BTreeSet<usize>,
) -> Option<Loop> {
    if !matches!(solid.part.faces[cap_f].surface, Surface::Plane { .. })
        || !matches!(solid.stance(cap_f, axis), Stance::Cap { .. })
        || solid.part.faces[cap_f].loops.len() != 1
    {
        return None;
    }
    let outer = solid.part.outer_loop(cap_f)?;
    let loop_edges = &solid.part.faces[cap_f].loops.get(outer)?.edges;
    if loop_edges.is_empty() {
        return None;
    }
    let mut pieces = Vec::with_capacity(loop_edges.len());
    for &(e, forward) in loop_edges {
        let edge = &solid.part.edges[e];
        let (s3, e3) = if forward {
            (edge.start, edge.end)
        } else {
            (edge.end, edge.start)
        };
        let (start, end) = (flatten(axis, s3), flatten(axis, e3));
        match &edge.curve {
            quiddity::kernel::geom::Curve::Line { .. } => {
                if dist(start, end) > JOIN {
                    pieces.push(Piece::line(start, end));
                }
            }
            quiddity::kernel::geom::Curve::Circle { frame, .. } => {
                // Only accept curved boundary edges that belong to a wall inside `group`;
                // arcs shared with external (`!group`) cylinders kiss that bore with zero overlap.
                if !solid
                    .edge_faces(e)
                    .iter()
                    .any(|&n| n != cap_f && group.contains(&n))
                {
                    return None;
                }
                let centre = flatten(axis, frame.origin);
                if edge.samples.len() < 3 {
                    return None;
                }
                let mid = flatten(axis, edge.samples[edge.samples.len() / 2]);
                let ccw_p = Piece {
                    start,
                    end,
                    bow: Some(crate::flat::Bow { centre, ccw: true }),
                    curve: 0,
                };
                let cw_p = Piece {
                    start,
                    end,
                    bow: Some(crate::flat::Bow { centre, ccw: false }),
                    curve: 0,
                };
                let chosen = if ccw_p.distance(mid).0 <= cw_p.distance(mid).0 {
                    ccw_p
                } else {
                    cw_p
                };
                if chosen.distance(mid).0 >= JOIN {
                    return None;
                }
                pieces.push(chosen);
            }
            _ => return None,
        }
    }
    let mut chained = Loop::chain(pieces)?;
    if chained.len() != 1 {
        return None;
    }
    let mut l = chained.pop()?;
    if l.area() < 0. {
        l = Loop {
            pieces: l.pieces.iter().rev().map(|p| p.reversed()).collect(),
        };
    }
    (l.area() > 1e-3).then_some(l)
}

/// The cut that leaves these flat faces and carries on along the caps that they end on.
fn resting_cut(
    solid: &Solid,
    axis: Axis,
    group: &BTreeSet<usize>,
    rests: &[usize],
    claimed: &BTreeSet<usize>,
    around: (V3, V3),
) -> Option<Prism> {
    let walls: Vec<_> = group
        .iter()
        .filter_map(|f| solid.unroll(*f, axis, claimed, Stock::Profile))
        .collect();
    let lo = walls.iter().map(|w| w.lo).fold(f64::INFINITY, f64::min);
    let hi = walls.iter().map(|w| w.hi).fold(f64::NEG_INFINITY, f64::max);
    let middle = (lo + hi) / 2.;
    let mut own: Vec<Piece> = Vec::new();
    for w in &walls {
        own.extend(w.cross(middle)?);
    }
    let near = crate::flat::near;
    let beside = |p: &Piece| {
        own.iter()
            .any(|q| near(p.start, q.end) || near(p.end, q.start))
    };
    let rest_walls: Vec<_> = rests
        .iter()
        .filter_map(|f| solid.unroll(*f, axis, claimed, Stock::Profile))
        .collect();
    let try_close = |use_full: bool| -> Option<Prism> {
        let mut pieces = own.clone();
        for wall in &rest_walls {
            let found = if use_full {
                if wall.hi < lo - JOIN || wall.lo > hi + JOIN {
                    continue;
                }
                let Some(fs) = wall.full_stretch() else {
                    continue;
                };
                fs
            } else {
                let Some(cs) = wall.cross(middle) else {
                    continue;
                };
                cs
            };
            pieces.extend(found.into_iter().filter(beside));
        }
        if pieces.len() == own.len() {
            return None;
        }
        let [outline] =
            &Loop::chain_open(pieces, flatten(axis, around.0), flatten(axis, around.1))?[..]
        else {
            return None;
        };
        (outline.area() < 0.).then(|| {
            let pieces = outline.pieces.iter().rev().map(|p| p.reversed()).collect();
            Prism {
                adds: false,
                axis,
                lo: tidy(lo),
                hi: tidy(hi),
                outline: Loop { pieces },
                voids: Vec::new(),
                named: None,
            }
        })
    };
    try_close(false).or_else(|| try_close(true))
}

/// The cut that takes a corner off and leaves one flat slope.
fn corner_cut(solid: &Solid, f: usize, claimed: &BTreeSet<usize>) -> Option<Prism> {
    const CLEAR: f64 = 1.;
    if !matches!(solid.part.faces[f].surface, Surface::Plane { .. }) {
        return None;
    }
    let axis = [Axis::X, Axis::Y, Axis::Z]
        .into_iter()
        .find(|a| solid.stance(f, *a) == Stance::Wall)?;
    let wall = solid.unroll(f, axis, claimed, Stock::Profile)?;
    let [slope] = wall.cross((wall.lo + wall.hi) / 2.)?[..] else {
        return None;
    };
    // The material is on its left, so the corner is on its right.
    let (a, b) = (slope.start.map(tidy), slope.end.map(tidy));
    let d = [b[0] - a[0], b[1] - a[1]];
    if d.iter().any(|v| v.abs() < JOIN) {
        return None;
    }
    let out = [d[1].signum() * CLEAR, -d[0].signum() * CLEAR];
    // Of the two ways round the corner, the one on the right.
    let points = if d[0] * d[1] > 0. {
        [
            a,
            [a[0], a[1] + out[1]],
            [b[0] + out[0], a[1] + out[1]],
            [b[0] + out[0], b[1]],
            b,
        ]
    } else {
        [
            a,
            [a[0] + out[0], a[1]],
            [a[0] + out[0], b[1] + out[1]],
            [b[0], b[1] + out[1]],
            b,
        ]
    };
    let pieces = (0..5)
        .map(|i| Piece::line(points[(i + 1) % 5], points[i]))
        .collect();
    let outline = Loop { pieces };
    let outline = if outline.area() < 0. {
        Loop {
            pieces: outline.pieces.iter().rev().map(|p| p.reversed()).collect(),
        }
    } else {
        outline
    };
    Some(Prism {
        adds: false,
        axis,
        lo: tidy(wall.lo),
        hi: tidy(wall.hi),
        outline,
        voids: Vec::new(),
        named: None,
    })
}

/// Outlines that stay the same from slab to slab, as one extrude or cut each. An outline
/// inside another has the opposite effect, and comes after it.
fn prisms(axis: Axis, layers: &[Slab], adds: Option<bool>) -> Vec<Prism> {
    struct Open {
        depth: usize,
        prism: Prism,
    }
    let mut out: Vec<Open> = Vec::new();
    for s in layers {
        for (i, l) in s.loops.iter().enumerate() {
            let p = l.inner_point();
            let depth = s
                .loops
                .iter()
                .enumerate()
                .filter(|(j, m)| *j != i && m.contains(p))
                .count();
            let going = out.iter_mut().find(|o| {
                o.depth == depth && (o.prism.hi - s.lo).abs() < JOIN && o.prism.outline.same(l)
            });
            match going {
                Some(o) => o.prism.hi = s.hi,
                None => out.push(Open {
                    depth,
                    prism: Prism {
                        adds: match adds {
                            Some(a) => a == depth.is_multiple_of(2),
                            // Material is on the left, so it's inside an anticlockwise outline.
                            None => l.area() > 0.,
                        },
                        axis,
                        lo: s.lo,
                        hi: s.hi,
                        voids: Vec::new(),
                        named: l.named(),
                        outline: l.clone(),
                    },
                }),
            }
        }
    }
    let bulk = |p: &Prism| p.outline.area().abs() * (p.hi - p.lo);
    out.sort_by(|a, b| {
        a.depth
            .cmp(&b.depth)
            .then(bulk(&b.prism).total_cmp(&bulk(&a.prism)))
    });
    out.into_iter().map(|o| o.prism).collect()
}

#[derive(Clone)]
struct RimRun {
    rim: Rim,
    axis: Axis,
    pieces: Vec<Piece>,
    rim_of: Option<usize>,
}

fn edge_runs(
    solid: &Solid,
    axis: Axis,
    rims: &BTreeMap<usize, Rim>,
    skip: &BTreeSet<usize>,
    solids: &[Prism],
    stock: Stock,
) -> Result<Vec<RimRun>, String> {
    let mut out: Vec<RimRun> = Vec::new();
    for (face, r) in rims {
        // A rim's faces may be split at other places than the walls below them.
        let foot = if r.up == r.convex {
            r.height - r.along
        } else {
            r.height + r.along
        };
        let mut wall: Vec<Piece> = Vec::new();
        let mut foot_pts: Vec<P2> = Vec::new();
        let mut foot_arcs: Vec<(P2, P2, P2)> = Vec::new();
        let at_foot = |p: &V3| (p[axis.index()] - foot).abs() < JOIN;
        let is_foot_edge = |e: usize| {
            let edge = &solid.part.edges[e];
            at_foot(&edge.start) && at_foot(&edge.end) && edge.samples.iter().all(at_foot)
        };
        let level = |w: &usize| {
            solid
                .part
                .shared_edges(*face, *w)
                .into_iter()
                .any(is_foot_edge)
        };
        let below = solid.neighbours(*face).into_iter();
        for w in below.filter(|w| *w != r.wall && level(w)).chain([r.wall]) {
            if solid.stance(w, axis) != Stance::Wall || (skip.contains(&w) && w != r.wall) {
                continue;
            }
            for e in solid.part.shared_edges(*face, w) {
                if is_foot_edge(e) {
                    let edge = &solid.part.edges[e];
                    let a = flatten(axis, edge.start);
                    let b = flatten(axis, edge.end);
                    foot_pts.push(a);
                    foot_pts.push(b);
                    if matches!(edge.curve, quiddity::kernel::geom::Curve::Circle { .. })
                        && dist(a, b) > JOIN
                        && edge.samples.len() >= 3
                    {
                        let mid = flatten(axis, edge.samples[edge.samples.len() / 2]);
                        foot_arcs.push((a, b, mid));
                    }
                }
            }
            // Read it close to the rim, since it may be narrower further away.
            let pieces = solid
                .unroll(w, axis, skip, stock)
                .and_then(|w| {
                    let near = 0.02 * (w.hi - w.lo);
                    w.cross(foot.clamp(w.lo + near, w.hi - near))
                })
                .ok_or("a treated edge couldn't be read")?;
            wall.extend(pieces);
        }
        // One wall may have several edges on a cap, so take the pieces beside this rim.
        let b = solid.part.face_bounds(*face);
        let (lo, hi) = (flatten(axis, b.min), flatten(axis, b.max));
        let pad = r.across + 1e-3;
        let neighbour_rim_bounds: Vec<(P2, P2)> = solid
            .neighbours(*face)
            .into_iter()
            .filter(|n| {
                rims.get(n).is_some_and(|nr| {
                    (nr.height - r.height).abs() < JOIN && nr.up == r.up && nr.convex == r.convex
                }) || solid.is_rim_corner(*n, axis, rims)
            })
            .map(|n| {
                let nb = solid.part.face_bounds(n);
                (flatten(axis, nb.min), flatten(axis, nb.max))
            })
            .collect();
        let has_rim_near = |q: P2| {
            neighbour_rim_bounds
                .iter()
                .any(|(nlo, nhi)| (0..2).all(|k| nlo[k] - pad <= q[k] && q[k] <= nhi[k] + pad))
        };
        let pieces: Vec<Piece> = wall
            .into_iter()
            .flat_map(|p| {
                if stock != Stock::Bar {
                    if p.bow.is_some() {
                        clip_arc_rim_piece(p, &foot_arcs)
                    } else {
                        vec![clip_straight_rim_piece(p, &foot_pts, has_rim_near)]
                    }
                } else {
                    vec![p]
                }
            })
            .filter(|p| {
                let m = p.at(0.5);
                stock == Stock::Bar || (0..2).all(|i| lo[i] - pad < m[i] && m[i] < hi[i] + pad)
            })
            .collect();
        let same = |o: &RimRun| {
            o.axis == axis
                && (o.rim.height - r.height).abs() < JOIN
                && o.rim.up == r.up
                && o.rim.convex == r.convex
                && o.rim.round == r.round
                && (o.rim.along - r.along).abs() < JOIN
                && (o.rim.across - r.across).abs() < JOIN
        };
        match out.iter_mut().find(|o| same(o)) {
            // Two faces of one ring give the same piece on a bar.
            Some(o) => {
                for p in pieces {
                    if !o.pieces.iter().any(|q| q.same(&p)) {
                        o.pieces.push(p);
                    }
                }
            }
            None => out.push(RimRun {
                rim: *r,
                axis,
                pieces,
                rim_of: None,
            }),
        }
    }
    // Split off each extrude whose whole rim is treated, since that has a name.
    let mut named = Vec::new();
    for run in &mut out {
        for (i, s) in solids
            .iter()
            .enumerate()
            .filter(|(_, s)| s.adds && s.voids.is_empty() && run.rim.convex)
        {
            let end = if run.rim.up { s.hi } else { s.lo };
            let on = |p: &Piece| {
                s.outline.distance(p.at(0.5)) < JOIN && s.outline.distance(p.at(0.2)) < JOIN
            };
            let covered: f64 = run.pieces.iter().filter(|p| on(p)).map(Piece::length).sum();
            let whole: f64 = s.outline.pieces.iter().map(Piece::length).sum();
            if (end - run.rim.height).abs() < JOIN && (covered - whole).abs() < 1e-3 * whole {
                let (mine, others) = run.pieces.iter().partition(|p| on(p));
                named.push(RimRun {
                    rim: run.rim,
                    axis,
                    pieces: mine,
                    rim_of: Some(i),
                });
                run.pieces = others;
            }
        }
    }
    out.retain(|r| !r.pieces.is_empty());
    named.extend(out);
    Ok(named)
}

/// If a straight wall piece extends past a rim's foot and no neighbouring rim meets it at
/// that end (e.g. a concave fillet stopping where a shorter block ends), clip the piece to
/// the foot extent so its midpoint stays strictly on the real edge.
fn clip_straight_rim_piece(
    mut p: Piece,
    foot_pts: &[P2],
    has_rim_near: impl Fn(P2) -> bool,
) -> Piece {
    if p.bow.is_some() || p.curve != 0 {
        return p;
    }
    let dx = p.end[0] - p.start[0];
    let dy = p.end[1] - p.start[1];
    let len = dx.hypot(dy);
    if len <= JOIN {
        return p;
    }
    let u = [dx / len, dy / len];
    let (mut s_min, mut s_max) = (f64::INFINITY, f64::NEG_INFINITY);
    for &q in foot_pts {
        let rx = q[0] - p.start[0];
        let ry = q[1] - p.start[1];
        if (rx * u[1] - ry * u[0]).abs() < JOIN {
            let s = rx * u[0] + ry * u[1];
            s_min = s_min.min(s);
            s_max = s_max.max(s);
        }
    }
    if s_max <= s_min + JOIN {
        return p;
    }
    let s0 = s_min.clamp(0., len);
    let s1 = s_max.clamp(0., len);
    if s1 <= s0 + JOIN {
        return p;
    }
    let p0 = [p.start[0] + u[0] * s0, p.start[1] + u[1] * s0];
    let p1 = [p.start[0] + u[0] * s1, p.start[1] + u[1] * s1];
    if s0 > JOIN && !has_rim_near(p0) {
        p.start = p0;
    }
    if s1 < len - JOIN && !has_rim_near(p1) {
        p.end = p1;
    }
    p
}

/// If a full 360° circular wall piece is only partially filleted/chamfered (e.g. a boss
/// whose concave fillet only wraps the side meeting an arm), clip it to the actual foot
/// arc(s) so `edge_runs` keeps the treated span and its midpoint stays inside the rim bbox.
fn clip_arc_rim_piece(p: Piece, foot_arcs: &[(P2, P2, P2)]) -> Vec<Piece> {
    let (Some(bow), Some(r)) = (p.bow, p.radius()) else {
        return vec![p];
    };
    if p.curve != 0 || foot_arcs.is_empty() || !crate::flat::near(p.start, p.end) {
        return vec![p];
    }
    let mut clipped: Vec<Piece> = Vec::new();
    for &(a, b, mid) in foot_arcs {
        if (dist(a, bow.centre) - r).abs() >= JOIN
            || (dist(b, bow.centre) - r).abs() >= JOIN
            || (dist(mid, bow.centre) - r).abs() >= JOIN
        {
            continue;
        }
        let fwd = Piece {
            start: a,
            end: b,
            bow: Some(bow),
            curve: 0,
        };
        let rev = Piece {
            start: b,
            end: a,
            bow: Some(bow),
            curve: 0,
        };
        let chosen = if fwd.distance(mid).0 < rev.distance(mid).0 {
            fwd
        } else {
            rev
        };
        if chosen.distance(mid).0 < JOIN {
            clipped.push(chosen);
        }
    }
    if clipped.is_empty() {
        return vec![p];
    }
    // Merge adjacent foot sub-arcs on the same circle.
    let mut merged = true;
    while merged && clipped.len() > 1 {
        merged = false;
        'outer: for i in 0..clipped.len() {
            for j in 0..clipped.len() {
                if i != j && crate::flat::near(clipped[i].end, clipped[j].start) {
                    clipped[i].end = clipped[j].end;
                    clipped.remove(j);
                    merged = true;
                    break 'outer;
                }
            }
        }
    }
    let total_sweep: f64 = clipped.iter().map(|q| q.sweep().abs()).sum();
    if total_sweep >= std::f64::consts::TAU - 1e-3 {
        return vec![p];
    }
    clipped
}

fn collect_edges(runs: Vec<RimRun>) -> Vec<Edges> {
    let mut out: Vec<Edges> = Vec::new();
    for r in runs {
        let run = Run {
            axis: r.axis,
            height: r.rim.height,
            up: r.rim.up,
            pieces: r.pieces,
            rim_of: r.rim_of,
        };
        let (along, across) = (tidy(r.rim.along), tidy(r.rim.across));
        let twin = out.iter_mut().find(|e| {
            e.convex == r.rim.convex
                && e.round == r.rim.round
                && (e.along - along).abs() < JOIN
                && (e.across - across).abs() < JOIN
                && (along - across).abs() < JOIN
        });
        match twin {
            Some(e) => push_dedup_run(&mut e.runs, run),
            None => out.push(Edges {
                convex: r.rim.convex,
                round: r.rim.round,
                along,
                across,
                runs: vec![run],
            }),
        }
    }
    // The inside corners must be there before the outside edges that end on them.
    out.sort_by_key(|e| e.convex);
    out
}

/// Append `run` to `runs`, dropping any pieces already covered by an existing matching
/// un-named run so duplicate edge selectors are never emitted while keeping disjoint runs intact.
fn push_dedup_run(runs: &mut Vec<Run>, mut run: Run) {
    if run.rim_of.is_none() {
        run.pieces.retain(|p| {
            !runs.iter().any(|o| {
                o.rim_of.is_none()
                    && o.axis == run.axis
                    && o.up == run.up
                    && (o.height - run.height).abs() < JOIN
                    && o.pieces.iter().any(|q| q.same(p))
            })
        });
        if run.pieces.is_empty() {
            return;
        }
    }
    runs.push(run);
}

/// Merge new edge groups into `dest`, preserving matching-size grouping and concave-first order.
fn merge_edges(dest: &mut Vec<Edges>, extra: Vec<Edges>) {
    for e in extra {
        let twin = dest.iter_mut().find(|o| {
            o.convex == e.convex
                && o.round == e.round
                && (o.along - e.along).abs() < JOIN
                && (o.across - e.across).abs() < JOIN
                && (e.along - e.across).abs() < JOIN
        });
        match twin {
            Some(o) => {
                for run in e.runs {
                    push_dedup_run(&mut o.runs, run);
                }
            }
            None => dest.push(e),
        }
    }
    dest.sort_by_key(|e| e.convex);
}

struct CheckerData<'a> {
    classifier: Classifier<'a>,
    points: Vec<(V3, bool)>,
}

/// Asks the original solid and a plan the same questions.
pub struct Checker<'a> {
    solid: &'a Solid,
    /// Built lazily on the first check so solids that fail planning pay zero classification cost.
    data: OnceCell<CheckerData<'a>>,
    /// What the original has at the points of a plan's own faces, which plans share.
    known: RefCell<HashMap<[u64; 3], Option<bool>>>,
    size: f64,
    /// How close to a face a sample may be for either answer to do.
    hair: f64,
}

impl<'a> Checker<'a> {
    pub fn new(solid: &'a Solid) -> Self {
        let size = norm(sub(solid.hi, solid.lo));
        Checker {
            solid,
            data: OnceCell::new(),
            known: RefCell::default(),
            size,
            hair: if solid.curved() {
                (size * 5e-5).clamp(2e-4, 5e-3)
            } else {
                1e-6
            },
        }
    }

    fn data(&self) -> &CheckerData<'a> {
        self.data.get_or_init(|| {
            let classifier = Classifier::new(&self.solid.part);
            let step = (self.size * 1e-4).clamp(2e-3, 0.05);
            let mut points = Vec::new();
            // Close on both sides of every face, so that no face can be missing from a plan.
            for m in self.solid.meshes.iter().flatten() {
                let n = m.triangles.len();
                for t in (0..n).step_by((n / 12).max(1)) {
                    let [a, b, c] = m.triangles[t].map(|i| m.points[i]);
                    let normal = cross(sub(b, a), sub(c, a));
                    let l = norm(normal);
                    if l < 1e-12 {
                        continue;
                    }
                    let centre: V3 = std::array::from_fn(|i| (a[i] + b[i] + c[i]) / 3.);
                    for d in [step, -step, 10. * step, -10. * step] {
                        points.push(along(centre, scale(normal, 1. / l), d));
                    }
                }
            }
            // And evenly through the box, by a sequence that fills space without repeating.
            for i in 1..=4000u32 {
                let at = |a: f64| (0.5 + f64::from(i) * a).fract();
                let s = [
                    at(0.819_172_513_396_164_4),
                    at(0.671_043_606_703_789_3),
                    at(0.549_700_477_901_970_3),
                ];
                points.push(std::array::from_fn(|k| {
                    self.solid.lo[k] + s[k] * (self.solid.hi[k] - self.solid.lo[k])
                }));
            }
            let points = points
                .into_iter()
                .filter_map(|p| match classifier.classify(p) {
                    State::In => Some((p, true)),
                    State::Out => Some((p, false)),
                    _ => None,
                })
                .collect();
            CheckerData { classifier, points }
        })
    }

    /// Whether the original has material at a point, unless it's on a face.
    pub(crate) fn at(&self, p: V3) -> Option<bool> {
        let key = p.map(f64::to_bits);
        *self.known.borrow_mut().entry(key).or_insert_with(|| {
            match self.data().classifier.classify(p) {
                State::In => Some(true),
                State::Out => Some(false),
                _ => None,
            }
        })
    }

    /// The number of the original's own points that a plan gets wrong.
    fn wrong(&self, block: &Block) -> usize {
        let differs = |(p, inside): &&(V3, bool)| block.holds(*p).is_some_and(|h| h != *inside);
        self.data().points.iter().filter(differs).count()
    }

    /// Exact error count (with `by_a_hair`) across the original points plus the surface points
    /// of `prisms`, bailing early once `bad > limit`.
    fn wrong_opening(&self, block: &Block, prisms: &[Prism], limit: usize) -> usize {
        let differs = |p: V3, inside: bool| block.holds(p).is_some_and(|h| h != inside);
        let mut bad = 0usize;
        for &(p, inside) in &self.data().points {
            if differs(p, inside) && !self.by_a_hair(block, p) {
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
                    if block.holds(p) == Some(true) {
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
                if differs(p, inside) && !self.by_a_hair(block, p) {
                    bad += 1;
                    if bad > limit {
                        return bad;
                    }
                }
            }
        }
        bad
    }

    /// The plan with its cuts run on, if it's right, and the number of points it's right at.
    pub(crate) fn finish(&self, block: Block) -> Result<(Block, usize), String> {
        self.check(&block)?;
        let mut block = self.loosened(block);
        // Cuts that were parts of one may now be the same.
        dedup_cuts(&mut block)?;
        let points = self.check(&block)?;
        Ok((block, points))
    }

    /// Merge axially adjacent slabs where one cross-section is a clean subset of the other,
    /// extending the simpler slab across both spans and factoring the perimeter difference
    /// into small additive tabs/bosses or subtractive pockets. Every step is verified with
    /// [`Checker::check`] so geometry never changes. Returns the resulting block and whether
    /// any factorization succeeded.
    fn factor_slabs(&self, mut block: Block) -> (Block, bool) {
        if block.solids.len() < 2
            || block.rounded.is_some()
            || !block.trims.is_empty()
            || block.solids.iter().any(Prism::is_bend)
        {
            return (block, false);
        }
        let mut ids: Vec<u64> = (0..block.solids.len() as u64).collect();
        let mut next_id = block.solids.len() as u64;
        // Remember `(small_id, big_id, is_subtractive)` pairs whose check or extraction failed
        // while neither solid changed, avoiding redundant `Checker::check` re-runs.
        let mut failed: BTreeSet<(u64, u64, bool)> = BTreeSet::new();
        let mut any_changed = false;
        let update_ids = |ids: &mut Vec<u64>,
                          next_id: &mut u64,
                          keep_idx: usize,
                          drop_idx: usize,
                          added: usize| {
            let old_ids = std::mem::take(ids);
            let fresh = *next_id;
            *next_id += 1;
            if drop_idx == 0 {
                ids.push(fresh);
            }
            for (k, id) in old_ids.into_iter().enumerate() {
                if k == drop_idx || (drop_idx == 0 && k == keep_idx) {
                    continue;
                }
                ids.push(if k == keep_idx { fresh } else { id });
            }
            for _ in 0..added {
                ids.push(*next_id);
                *next_id += 1;
            }
        };
        for _ in 0..16 {
            let stats: Vec<(f64, usize)> = block
                .solids
                .iter()
                .map(|s| (s.outline.area().abs(), outline_complexity(s)))
                .collect();
            let mut changed = false;
            'pairs: for i in 0..block.solids.len() {
                for j in (i + 1)..block.solids.len() {
                    let (a, b) = (&block.solids[i], &block.solids[j]);
                    if !a.adds
                        || !b.adds
                        || a.axis != b.axis
                        || !a.voids.is_empty()
                        || !b.voids.is_empty()
                    {
                        continue;
                    }
                    let (area_a, c_a) = stats[i];
                    let (area_b, c_b) = stats[j];
                    if (c_a < 6 && c_b < 6) || c_a == c_b || (area_a - area_b).abs() <= 1e-2 {
                        continue;
                    }
                    let a_below_b = (a.hi - b.lo).abs() < JOIN;
                    let b_below_a = (b.hi - a.lo).abs() < JOIN;
                    if !a_below_b && !b_below_a {
                        continue;
                    }
                    let (small_idx, big_idx) = if area_a < area_b { (i, j) } else { (j, i) };
                    let (small, big) = (&block.solids[small_idx], &block.solids[big_idx]);
                    let (_, c_small) = stats[small_idx];
                    let (_, c_big) = stats[big_idx];
                    let want_add = c_big >= 6 && c_small < c_big;
                    let want_sub = c_small >= 6 && c_big < c_small;
                    let (small_id, big_id) = (ids[small_idx], ids[big_idx]);
                    if (!want_add || failed.contains(&(small_id, big_id, false)))
                        && (!want_sub || failed.contains(&(small_id, big_id, true)))
                    {
                        continue;
                    }
                    if !loop_contained_in(&small.outline, &big.outline) {
                        continue;
                    }
                    let moving_hi_small = (small.hi - big.lo).abs() < JOIN;
                    let moving_hi_big = (big.hi - small.lo).abs() < JOIN;

                    // Try additive factoring first (extend `small`, replace complex `big` with
                    // small additive protrusions `big \ small`).
                    if want_add
                        && !failed.contains(&(small_id, big_id, false))
                        && !solid_protected_for_drop(&block, big_idx)
                        && !solid_moving_end_protected(&block, small_idx, moving_hi_small)
                    {
                        if let Some(loops) =
                            extract_additive_protrusions(&big.outline, &small.outline)
                        {
                            let new_prisms: Vec<Prism> = loops
                                .into_iter()
                                .map(|l| {
                                    let named = l.named();
                                    Prism {
                                        adds: true,
                                        axis: big.axis,
                                        lo: big.lo,
                                        hi: big.hi,
                                        outline: l,
                                        voids: Vec::new(),
                                        named,
                                    }
                                })
                                .collect();
                            let added = new_prisms.len();
                            let new_cost: usize = new_prisms.iter().map(outline_complexity).sum();
                            if new_cost + 2 < c_big
                                && let Some(cand) = try_apply_additive_factor(
                                    &block, small_idx, big_idx, new_prisms,
                                )
                                && self.check(&cand).is_ok()
                            {
                                block = cand;
                                update_ids(&mut ids, &mut next_id, small_idx, big_idx, added);
                                changed = true;
                                any_changed = true;
                                break 'pairs;
                            }
                        }
                        failed.insert((small_id, big_id, false));
                    }

                    // Try subtractive factoring (extend simpler `big`, remove complex `small`,
                    // and cut the missing notch(es) `big \ small` on `small`'s span).
                    if want_sub
                        && !failed.contains(&(small_id, big_id, true))
                        && !solid_protected_for_drop(&block, small_idx)
                        && !solid_moving_end_protected(&block, big_idx, moving_hi_big)
                        && !edges_touch_span(&block, small.axis, small.lo, small.hi)
                    {
                        if let Some(loops) =
                            extract_subtractive_notches(&small.outline, &big.outline)
                        {
                            let new_cuts: Vec<Prism> = loops
                                .into_iter()
                                .map(|l| {
                                    let named = l.named();
                                    Prism {
                                        adds: false,
                                        axis: small.axis,
                                        lo: small.lo,
                                        hi: small.hi,
                                        outline: l,
                                        voids: Vec::new(),
                                        named,
                                    }
                                })
                                .collect();
                            let new_cost: usize = new_cuts.iter().map(outline_complexity).sum();
                            if new_cost + 2 < c_small
                                && let Some(cand) = try_apply_subtractive_factor(
                                    &block, big_idx, small_idx, new_cuts,
                                )
                                && self.check(&cand).is_ok()
                            {
                                block = cand;
                                update_ids(&mut ids, &mut next_id, big_idx, small_idx, 0);
                                changed = true;
                                any_changed = true;
                                break 'pairs;
                            }
                        }
                        failed.insert((small_id, big_id, true));
                    }
                }
            }
            if !changed {
                break;
            }
        }
        (block, any_changed)
    }

    /// Runs each side cut on past the part, where that changes nothing, so that it still
    /// goes through when the part is made larger.
    fn loosened(&self, mut block: Block) -> Block {
        let reach = (0..3).map(|i| (block.lo[i], block.hi[i]));
        let reach: Vec<(f64, f64)> = reach.collect();
        for i in 0..block.cuts.len() {
            if block.cuts[i].adds {
                continue;
            }
            let (pin_lo, pin_hi) = cut_pins(&block, i);
            let (lo, hi) = reach[block.cuts[i].axis.index()];
            let was = (block.cuts[i].lo, block.cuts[i].hi);
            let can_lo = !pin_lo && lo < was.0 - JOIN;
            let can_hi = !pin_hi && hi > was.1 + JOIN;
            let mut tries = [(0., 0.); 3];
            let mut n = 0;
            if can_lo && can_hi {
                tries[n] = (lo, hi);
                n += 1;
            }
            if can_lo {
                tries[n] = (lo, was.1);
                n += 1;
            }
            if can_hi {
                tries[n] = (was.0, hi);
                n += 1;
            }
            for &(a, b) in &tries[..n] {
                if self.try_extend_cut(&mut block, i, a, b) {
                    break;
                }
            }
        }
        // Where a curved side bulges to a cut's very end, or a hollow/annular cut grazes a
        // coplanar wall, stopping flush leaves a sliver or a grazing boolean failure, so take
        // its open end 1 mm into the open.
        let has_planar_cap = |axis: Axis, h: f64, uv_bounds: (P2, P2)| {
            self.solid.part.faces.iter().enumerate().any(|(f, face)| {
                if !matches!(face.surface, Surface::Plane { .. })
                    || !matches!(self.solid.stance(f, axis), Stance::Cap { height, .. } if (height - h).abs() < JOIN)
                {
                    return false;
                }
                let (mut flo, mut fhi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
                for &(e, _) in face.loops.iter().flat_map(|l| &l.edges) {
                    let edge = &self.solid.part.edges[e];
                    for p in [edge.start, edge.end] {
                        let uv = flatten(axis, p);
                        for k in 0..2 {
                            flo[k] = flo[k].min(uv[k]);
                            fhi[k] = fhi[k].max(uv[k]);
                        }
                    }
                }
                flo[0].is_finite()
                    && fhi[0] >= uv_bounds.0[0] - JOIN
                    && flo[0] <= uv_bounds.1[0] + JOIN
                    && fhi[1] >= uv_bounds.0[1] - JOIN
                    && flo[1] <= uv_bounds.1[1] + JOIN
            })
        };
        let has_curved_surface = self
            .solid
            .part
            .faces
            .iter()
            .any(|f| !matches!(f.surface, Surface::Plane { .. }));
        for i in 0..block.cuts.len() {
            if block.cuts[i].adds {
                continue;
            }
            let axis = block.cuts[i].axis;
            let uv_bounds = block.cuts[i].outline.bounds();
            let (pin_lo, pin_hi) = cut_pins(&block, i);
            for by in [[-1., 0.], [0., 1.]] {
                if (pin_lo && by[0] != 0.) || (pin_hi && by[1] != 0.) {
                    continue;
                }
                let was = (block.cuts[i].lo, block.cuts[i].hi);
                let is_hi = by[1] != 0.;
                let end = if is_hi { was.1 } else { was.0 };
                let curved_end = has_curved_surface && !has_planar_cap(axis, end, uv_bounds);
                if self.hair <= 1e-6 && block.cuts[i].voids.is_empty() && !curved_end {
                    continue;
                }
                // Prefer snapping a buried/curved cut end to a clean integer with [0.5, 1.5) mm
                // clearance (also scrubbing sub-1e-4 B-rep chord noise), falling back to +/-1 mm.
                let (snap_a, snap_b) = if is_hi {
                    (was.0, (end + 0.5).ceil() + 0.0)
                } else {
                    ((end - 0.5).floor() + 0.0, was.1)
                };
                let plain = (was.0 + by[0], was.1 + by[1]);
                let extended = self.try_extend_cut(&mut block, i, snap_a, snap_b);
                if !extended && ((snap_a - plain.0).abs() > 1e-9 || (snap_b - plain.1).abs() > 1e-9)
                {
                    self.try_extend_cut(&mut block, i, plain.0, plain.1);
                }
            }
        }
        // Likewise, an additive boss meeting a curved surface (such as a circular saddle on a
        // cylinder) often terminates tangentially right on the curved skin, causing grazing
        // boolean degeneracies. Push any buried non-planar end gently into the supporting stock
        // when the entire extended band already lies inside existing material.
        if has_curved_surface {
            for i in 0..block.cuts.len() {
                if !block.cuts[i].adds {
                    continue;
                }
                let axis = block.cuts[i].axis;
                let uv_bounds = block.cuts[i].outline.bounds();
                let (pin_lo, pin_hi) = cut_pins(&block, i);
                let deep = block.cuts[i].hi - block.cuts[i].lo;
                if deep <= JOIN {
                    continue;
                }
                for (is_hi, pinned) in [(false, pin_lo), (true, pin_hi)] {
                    let end = if is_hi {
                        block.cuts[i].hi
                    } else {
                        block.cuts[i].lo
                    };
                    let has_cut_edge = block.cut_edges.iter().any(|e| {
                        e.runs
                            .iter()
                            .any(|r| r.axis == axis && (r.height - end).abs() < JOIN)
                    });
                    if pinned || has_cut_edge || has_planar_cap(axis, end, uv_bounds) {
                        continue;
                    }
                    // Try snapping a buried boss end to a clean integer within [0.5, 1.5) mm
                    // (and within half the boss's depth) before plain steps.
                    let snap_step = if is_hi {
                        (end + 0.5).ceil() - end
                    } else {
                        end - (end - 0.5).floor()
                    };
                    let mut extended = false;
                    if snap_step > JOIN && snap_step <= 0.5 * deep {
                        extended = self.try_extend_boss(&mut block, i, is_hi, snap_step);
                    }
                    if !extended {
                        for frac in [1.0_f64, 0.25] {
                            let step = frac.min(0.5 * deep);
                            if step <= JOIN {
                                continue;
                            }
                            if self.try_extend_boss(&mut block, i, is_hi, step) {
                                break;
                            }
                        }
                    }
                }
            }
        }
        block
    }

    /// Pushes an additive boss's `lo` or `hi` end inward by `step` only when the entire added
    /// band already lies inside pre-`cuts[i]` solid material (zero geometry change, avoids
    /// grazing tangential boolean joins on curved skins without filling earlier cuts/chamfers).
    fn try_extend_boss(&self, block: &mut Block, i: usize, is_hi: bool, step: f64) -> bool {
        let pr = &block.cuts[i];
        let (band_lo, band_hi) = if is_hi {
            (pr.hi, pr.hi + step)
        } else {
            (pr.lo - step, pr.lo)
        };
        let eps = (step * 0.05).clamp(JOIN, 0.05);
        let levels = [band_lo + eps, 0.5 * (band_lo + band_hi), band_hi - eps];
        // Sample every perimeter piece proportionally to sweep/length, nudged slightly inward
        // into `pr`'s solid region so exact-boundary floating-point flips are avoided, plus a
        // 5x5 interior grid.
        let mut samples_uv: Vec<P2> = Vec::new();
        for (is_outer, loop_ref) in
            std::iter::once((true, &pr.outline)).chain(pr.voids.iter().map(|v| (false, v)))
        {
            let area_sign = if loop_ref.area() >= 0. { 1. } else { -1. };
            // Inward into `pr`'s solid region: left of a CCW outer loop, right of a CCW void.
            let inward_sign = if is_outer { area_sign } else { -area_sign };
            for p in &loop_ref.pieces {
                let steps = if p.bow.is_some() {
                    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                    let n = (p.sweep().abs() / (std::f64::consts::PI / 8.)).ceil() as usize;
                    n.clamp(4, 24)
                } else {
                    4
                };
                for k in 0..steps {
                    let q = p.at(k as f64 / steps as f64);
                    if let Some(t) = piece_tangent(p, q) {
                        let nudged = [
                            q[0] - inward_sign * t[1] * (2. * JOIN),
                            q[1] + inward_sign * t[0] * (2. * JOIN),
                        ];
                        if pr.contains_uv(nudged) {
                            samples_uv.push(nudged);
                            continue;
                        }
                    }
                    samples_uv.push(q);
                }
            }
        }
        let (u_lo, u_hi) = pr.outline.bounds();
        for ix in 1..=5 {
            for iy in 1..=5 {
                let uv = [
                    u_lo[0] + (u_hi[0] - u_lo[0]) * (f64::from(ix) / 6.),
                    u_lo[1] + (u_hi[1] - u_lo[1]) * (f64::from(iy) / 6.),
                ];
                if pr.contains_uv(uv) {
                    samples_uv.push(uv);
                }
            }
        }
        if samples_uv.is_empty() {
            return false;
        }
        // Check buriedness against the material state immediately BEFORE `cuts[i]` is unioned
        // (stock + `edges` + `cuts[..i]`, excluding later cuts and drilled holes so coaxial
        // drilled bosses can still extend cleanly while earlier cuts/chamfers are protected).
        let pre_i_holds = |p: V3| -> bool {
            let base = block.stock_holds(p);
            let Some(after_edges) = trimmed(&block.edges, p, base, |q| block.stock_holds(q)) else {
                return false;
            };
            drawn(&block.cuts[..i], p, after_edges)
        };
        let all_buried = levels.into_iter().all(|h| {
            samples_uv
                .iter()
                .all(|&uv| pre_i_holds(lift(pr.axis, uv, h)))
        });
        if !all_buried {
            return false;
        }
        let was = (block.cuts[i].lo, block.cuts[i].hi);
        if is_hi {
            block.cuts[i].hi = tidy(was.1 + step);
        } else {
            block.cuts[i].lo = tidy(was.0 - step);
        }
        if self.check(block).is_ok() {
            true
        } else {
            (block.cuts[i].lo, block.cuts[i].hi) = was;
            false
        }
    }

    /// Extends subtracting cut `i` to `[a, b]` only if doing so neither removes original
    /// material in the newly added axial spans nor fails the full plan check.
    fn try_extend_cut(&self, block: &mut Block, i: usize, a: f64, b: f64) -> bool {
        let was = (block.cuts[i].lo, block.cuts[i].hi);
        if a == was.0 && b == was.1 {
            return true;
        }
        if self.extension_hits_material(block, i, a, b) {
            return false;
        }
        (block.cuts[i].lo, block.cuts[i].hi) = (a, b);
        if self.check(block).is_ok() {
            true
        } else {
            (block.cuts[i].lo, block.cuts[i].hi) = was;
            false
        }
    }

    /// Tests a single point `p`: if the pre-extension plan does not already treat `p` as empty,
    /// checks whether extending `block.cuts[i]` to `next` removes real material from the
    /// original solid (restoring `was` before returning).
    fn hits_original_material(
        &self,
        block: &mut Block,
        i: usize,
        was: (f64, f64),
        next: (f64, f64),
        p: V3,
    ) -> bool {
        if block.holds(p) == Some(false) {
            return false;
        }
        (block.cuts[i].lo, block.cuts[i].hi) = next;
        let hit =
            block.holds(p) == Some(false) && self.at(p) == Some(true) && !self.by_a_hair(block, p);
        (block.cuts[i].lo, block.cuts[i].hi) = was;
        hit
    }

    /// Whether extending subtracting cut `i` to `[a, b]` removes real material from the
    /// original solid (catching thin opposite walls, slanted walls, curved shells, or small
    /// features that sparse global sampling can miss).
    fn extension_hits_material(&self, block: &mut Block, i: usize, a: f64, b: f64) -> bool {
        let was = (block.cuts[i].lo, block.cuts[i].hi);
        let mut spans = [(0., 0.); 2];
        let mut span_count = 0;
        if a < was.0 {
            spans[span_count] = (a, was.0);
            span_count += 1;
        }
        if b > was.1 {
            spans[span_count] = (was.1, b);
            span_count += 1;
        }
        if span_count == 0 {
            return false;
        }

        let axis = block.cuts[i].axis;
        let ax = axis.index();
        let [iu, iv] = across(axis);
        let (u_lo, u_hi) = block.cuts[i].outline.bounds();
        let step = (self.size * 1e-4).clamp(2e-3, 0.05);
        let min_gap = (2.0 * self.hair).max(JOIN);
        let next = (a, b);
        let offsets = [2.0 * self.hair, step];

        // Quick 3D AABB rejection against the solid's overall bounds.
        if u_hi[0] < self.solid.lo[iu] - JOIN
            || u_lo[0] > self.solid.hi[iu] + JOIN
            || u_hi[1] < self.solid.lo[iv] - JOIN
            || u_lo[1] > self.solid.hi[iv] + JOIN
        {
            return false;
        }

        // Determine which extended spans can actually overlap additive geometry in `block`.
        let has_non_prism_stock = !block.lofts.is_empty()
            || !block.tubes.is_empty()
            || !block.slants.is_empty()
            || block.turned.iter().any(|t| t.adds);
        let span_overlaps_stock = |s_lo: f64, s_hi: f64| -> bool {
            if s_hi - s_lo <= min_gap
                || s_hi < self.solid.lo[ax] - JOIN
                || s_lo > self.solid.hi[ax] + JOIN
            {
                return false;
            }
            if has_non_prism_stock {
                return true;
            }
            block
                .solids
                .iter()
                .chain(block.cuts.iter().filter(|c| c.adds))
                .any(|p| prism_overlaps_box(p, axis, u_lo, u_hi, s_lo, s_hi))
        };

        let mut active_spans = [(0., 0.); 2];
        let mut active_count = 0;
        for &(s_lo, s_hi) in &spans[..span_count] {
            if span_overlaps_stock(s_lo, s_hi) {
                active_spans[active_count] = (s_lo, s_hi);
                active_count += 1;
            }
        }
        if active_count == 0 {
            return false;
        }

        // Collect a bounded, deduplicated set of 2D interior points of the cut's outline:
        // a 5x5 grid plus inward offsets along strided boundary pieces at 15%/50%/85% so
        // thin, curved, or non-convex (U/L/C-shaped) outlines are always covered.
        let uv_pts = {
            let outline = &block.cuts[i].outline;
            let cell = ((u_hi[0] - u_lo[0]).max(u_hi[1] - u_lo[1]) / 32.0).max(step);
            let mut seen = BTreeSet::<(i64, i64)>::new();
            let mut pts = Vec::new();
            let mut push_inside = |q: P2| -> bool {
                if block.cuts[i].contains_uv(q) && block.cuts[i].boundary_distance(q) > self.hair {
                    let key = ((q[0] / cell).round() as i64, (q[1] / cell).round() as i64);
                    if seen.insert(key) {
                        pts.push(q);
                    }
                    true
                } else {
                    false
                }
            };
            for gu in 0..5 {
                let u = u_lo[0] + (f64::from(gu) + 0.5) / 5.0 * (u_hi[0] - u_lo[0]);
                for gv in 0..5 {
                    let v = u_lo[1] + (f64::from(gv) + 0.5) / 5.0 * (u_hi[1] - u_lo[1]);
                    push_inside([u, v]);
                }
            }
            for loop_ref in std::iter::once(outline).chain(&block.cuts[i].voids) {
                let piece_stride = (loop_ref.pieces.len() / 32).max(1);
                for q in loop_ref.pieces.iter().step_by(piece_stride) {
                    let full_closed = crate::flat::near(q.start, q.end);
                    let share_count = if full_closed { 12usize } else { 3usize };
                    for si in 0..share_count {
                        let share = if full_closed {
                            (si as f64 + 0.5) / share_count as f64
                        } else {
                            [0.15, 0.5, 0.85][si]
                        };
                        let (p0, p1, m) = (q.at(share - 0.01), q.at(share + 0.01), q.at(share));
                        let l = dist(p0, p1);
                        if l <= 1e-12 {
                            continue;
                        }
                        let n: P2 = [-(p1[1] - p0[1]) / l, (p1[0] - p0[0]) / l];
                        'probe: for d in [5.0 * step, step, 2.0 * self.hair] {
                            for sign in [1.0, -1.0] {
                                if push_inside([m[0] + n[0] * sign * d, m[1] + n[1] * sign * d]) {
                                    break 'probe;
                                }
                            }
                        }
                    }
                }
            }
            if pts.is_empty() {
                if !block.cuts[i].voids.is_empty() {
                    // Thin hollow/annular cut too narrow to probe safely: refuse to extend.
                    return true;
                }
                pts.push(outline.inner_point());
            }
            pts
        };

        for &(s_lo, s_hi) in &active_spans[..active_count] {
            let mut cuts_t: Vec<f64> = vec![s_lo, s_hi];

            // Pass 1 (targeted & streaming): overlap-centered probes, mesh-triangle probes
            // (for curved shells/hollow rings/small features), and analytic plane intersections
            // (for slanted walls). Short-circuits immediately on the first hit.
            for f in 0..self.solid.part.faces.len() {
                let bb = self.solid.part.face_bounds(f);
                if !bb.min.iter().chain(&bb.max).all(|v| v.is_finite()) {
                    continue;
                }
                if bb.max[iu] < u_lo[0] - JOIN
                    || bb.min[iu] > u_hi[0] + JOIN
                    || bb.max[iv] < u_lo[1] - JOIN
                    || bb.min[iv] > u_hi[1] + JOIN
                    || bb.max[ax] < s_lo - JOIN
                    || bb.min[ax] > s_hi + JOIN
                {
                    continue;
                }
                let t0 = bb.min[ax].clamp(s_lo, s_hi);
                let t1 = bb.max[ax].clamp(s_lo, s_hi);
                cuts_t.push(t0);
                cuts_t.push(t1);

                // 1a. Overlap-box center probes (catches small pins/bosses between `uv_pts`).
                let ou0 = u_lo[0].max(bb.min[iu]);
                let ou1 = u_hi[0].min(bb.max[iu]);
                let ov0 = u_lo[1].max(bb.min[iv]);
                let ov1 = u_hi[1].min(bb.max[iv]);
                if ou0 <= ou1 && ov0 <= ov1 {
                    let uv = [0.5 * (ou0 + ou1), 0.5 * (ov0 + ov1)];
                    if block.cuts[i].contains_uv(uv)
                        && block.cuts[i].boundary_distance(uv) > self.hair
                    {
                        let mid = 0.5 * (t0 + t1);
                        if self.hits_original_material(block, i, was, next, lift(axis, uv, mid)) {
                            return true;
                        }
                        let ends_distinct = (t1 - t0).abs() > JOIN;
                        let end_count = if ends_distinct { 2 } else { 1 };
                        let ends = [t0, t1];
                        for &te in &ends[..end_count] {
                            for d in offsets {
                                for sign in [-1.0, 1.0] {
                                    let t = te + sign * d;
                                    if t > s_lo + self.hair
                                        && t < s_hi - self.hair
                                        && self.hits_original_material(
                                            block,
                                            i,
                                            was,
                                            next,
                                            lift(axis, uv, t),
                                        )
                                    {
                                        return true;
                                    }
                                }
                            }
                        }
                        if t1 - t0 > 4.0 * step {
                            for frac in [0.25, 0.75] {
                                let t = t0 + frac * (t1 - t0);
                                if self.hits_original_material(
                                    block,
                                    i,
                                    was,
                                    next,
                                    lift(axis, uv, t),
                                ) {
                                    return true;
                                }
                            }
                        }
                    }
                }

                // 1b. Analytic intersection for tilted planar faces (slanted walls/gussets
                // whose 2 large triangles may have centroids outside a small cut).
                if let Surface::Plane { frame } = &self.solid.part.faces[f].surface
                    && frame.z[ax].abs() > 1e-6
                    && frame.z[ax].abs() < 1.0 - 1e-6
                {
                    for &uv in &uv_pts {
                        let num = frame.z[iu] * (frame.origin[iu] - uv[0])
                            + frame.z[iv] * (frame.origin[iv] - uv[1]);
                        let t = frame.origin[ax] + num / frame.z[ax];
                        if t < s_lo - step || t > s_hi + step {
                            continue;
                        }
                        let on_plane = lift(axis, uv, t);
                        for d in offsets {
                            for sign in [-1.0, 1.0] {
                                let q = along(on_plane, frame.z, sign * d);
                                if q[ax] <= s_lo + self.hair || q[ax] >= s_hi - self.hair {
                                    continue;
                                }
                                let quv = [q[iu], q[iv]];
                                if block.cuts[i].contains_uv(quv)
                                    && block.cuts[i].boundary_distance(quv) > self.hair
                                    && self.hits_original_material(block, i, was, next, q)
                                {
                                    return true;
                                }
                            }
                        }
                    }
                }

                // 1c. Tessellated mesh-triangle probes (catches curved shells, hollow rings,
                // and features sitting inside non-convex legs of the cut).
                if let Some(Some(m)) = self.solid.meshes.get(f) {
                    let tri_stride = (m.triangles.len() / 256).max(1);
                    for tri in m.triangles.iter().step_by(tri_stride) {
                        let [p0, p1, p2] = tri.map(|idx| m.points[idx]);
                        let c: V3 = std::array::from_fn(|k| (p0[k] + p1[k] + p2[k]) / 3.0);
                        if c[ax] < s_lo - step
                            || c[ax] > s_hi + step
                            || c[iu] < u_lo[0] - step
                            || c[iu] > u_hi[0] + step
                            || c[iv] < u_lo[1] - step
                            || c[iv] > u_hi[1] + step
                        {
                            continue;
                        }
                        let normal = cross(sub(p1, p0), sub(p2, p0));
                        let l = norm(normal);
                        if l < 1e-12 {
                            continue;
                        }
                        let n = scale(normal, 1.0 / l);
                        for d in offsets {
                            for sign in [-1.0, 1.0] {
                                let q = along(c, n, sign * d);
                                if q[ax] <= s_lo + self.hair || q[ax] >= s_hi - self.hair {
                                    continue;
                                }
                                let quv = [q[iu], q[iv]];
                                if block.cuts[i].contains_uv(quv)
                                    && block.cuts[i].boundary_distance(quv) > self.hair
                                    && self.hits_original_material(block, i, was, next, q)
                                {
                                    return true;
                                }
                            }
                        }
                    }
                }
            }

            // Pass 2: axial breakpoints from all overlapping faces + block prisms so every
            // thin axis-normal wall (even with huge 2-triangle faces) is sampled dead-center.
            for p in block.solids.iter().chain(&block.cuts) {
                if p.axis == axis {
                    for t in [p.lo, p.hi] {
                        if (s_lo..=s_hi).contains(&t) {
                            cuts_t.push(t);
                        }
                    }
                } else {
                    let [pu, pv] = across(p.axis);
                    let (plo, phi) = p.outline.bounds();
                    if pu == ax {
                        for t in [plo[0], phi[0]] {
                            if (s_lo..=s_hi).contains(&t) {
                                cuts_t.push(t);
                            }
                        }
                    }
                    if pv == ax {
                        for t in [plo[1], phi[1]] {
                            if (s_lo..=s_hi).contains(&t) {
                                cuts_t.push(t);
                            }
                        }
                    }
                }
            }

            cuts_t.sort_by(f64::total_cmp);
            cuts_t.dedup_by(|x, y| (*x - *y).abs() < JOIN);

            for w in cuts_t.windows(2) {
                let (t0, t1) = (w[0], w[1]);
                if t1 - t0 <= min_gap {
                    continue;
                }
                let slices = [
                    0.5 * (t0 + t1),
                    t0 + 0.25 * (t1 - t0),
                    t0 + 0.75 * (t1 - t0),
                ];
                let slice_count = if t1 - t0 > 4.0 * step { 3 } else { 1 };
                for &t in &slices[..slice_count] {
                    for &uv in &uv_pts {
                        if self.hits_original_material(block, i, was, next, lift(axis, uv, t)) {
                            return true;
                        }
                    }
                }
            }
        }

        false
    }

    /// Whether a point that differs does so only by rounding, on a face or where two parts
    /// of the plan meet. A real difference is there on every side of it too.
    fn by_a_hair(&self, block: &Block, p: V3) -> bool {
        (0..6).any(|k| {
            let mut q = p;
            q[k / 2] += if k % 2 == 0 { self.hair } else { -self.hair };
            self.at(q)
                .is_none_or(|inside| block.holds(q) != Some(!inside))
        })
    }

    /// The number of points compared, or where the first difference is.
    pub fn check(&self, block: &Block) -> Result<usize, String> {
        if has_tangent_edge_conflict(&block.edges, &block.solids)
            || has_tangent_edge_conflict(&block.cut_edges, block.solids.iter().chain(&block.cuts))
            || has_untreated_tangent_chain(block, &block.edges, false)
            || has_untreated_tangent_chain(block, &block.cut_edges, true)
        {
            return Err("an edge treatment meets a tangent edge in one chain".into());
        }
        let points = &self.data().points;
        let differs = |p: V3, inside: bool| block.holds(p).is_some_and(|h| h != inside);
        let mut wrong: Vec<V3> = points
            .iter()
            .filter(|(p, i)| differs(*p, *i) && !self.by_a_hair(block, *p))
            .map(|(p, _)| *p)
            .collect();
        // The plan's own faces too, so that it can't have one that the original lacks.
        let step = (self.size * 1e-4).clamp(2e-3, 0.05);
        let mut count = points.len();
        for p in own_points(block, step) {
            if (0..3).any(|i| p[i] < self.solid.lo[i] - 1. || p[i] > self.solid.hi[i] + 1.) {
                if block.holds(p) == Some(true) {
                    count += 1;
                    wrong.push(p);
                }
                continue;
            }
            let Some(inside) = self.at(p) else {
                continue;
            };
            count += 1;
            if differs(p, inside) && !self.by_a_hair(block, p) {
                wrong.push(p);
            }
        }
        match wrong.first() {
            None => Ok(count),
            Some(p) => Err(format!(
                "the plan is wrong at {} of {count} points, such as [{:.3}, {:.3}, {:.3}]",
                wrong.len(),
                p[0],
                p[1],
                p[2]
            )),
        }
    }
}

/// Whether a prism's 3D AABB overlaps the box `[u_lo, u_hi] × [s_lo, s_hi]` oriented along `axis`.
fn prism_overlaps_box(p: &Prism, axis: Axis, u_lo: P2, u_hi: P2, s_lo: f64, s_hi: f64) -> bool {
    let mut plo3 = [0.; 3];
    let mut phi3 = [0.; 3];
    let pax = p.axis.index();
    let [pu, pv] = across(p.axis);
    let (po_lo, po_hi) = p.outline.bounds();
    plo3[pax] = p.lo;
    phi3[pax] = p.hi;
    plo3[pu] = po_lo[0];
    phi3[pu] = po_hi[0];
    plo3[pv] = po_lo[1];
    phi3[pv] = po_hi[1];

    let ax = axis.index();
    let [iu, iv] = across(axis);
    phi3[ax] >= s_lo - JOIN
        && plo3[ax] <= s_hi + JOIN
        && phi3[iu] >= u_lo[0] - JOIN
        && plo3[iu] <= u_hi[0] + JOIN
        && phi3[iv] >= u_lo[1] - JOIN
        && plo3[iv] <= u_hi[1] + JOIN
}

fn prism_points(s: &Prism, step: f64) -> Vec<V3> {
    let mut out = Vec::new();
    let deep = s.hi - s.lo;
    for loop_ref in std::iter::once(&s.outline).chain(&s.voids) {
        // A curve has many short lines, and a few of them will do.
        let curved = loop_ref.pieces.iter().filter(|q| q.curve != 0).count();
        for (k, q) in loop_ref.pieces.iter().enumerate() {
            if q.curve != 0 && k % (curved / 40).max(1) != 0 {
                continue;
            }
            for share in [0.1, 0.35, 0.5, 0.65, 0.9] {
                let (a, b, m) = (q.at(share - 0.01), q.at(share + 0.01), q.at(share));
                let l = dist(a, b).max(1e-12);
                let n: P2 = [-(b[1] - a[1]) / l, (b[0] - a[0]) / l];
                for side in [step, -step] {
                    for t in [
                        step,
                        0.3 * deep,
                        0.5 * deep,
                        0.8 * deep,
                        deep - step,
                        -step,
                        deep + step,
                    ] {
                        out.push(lift(
                            s.axis,
                            [m[0] + n[0] * side, m[1] + n[1] * side],
                            s.lo + t,
                        ));
                    }
                }
            }
        }
    }
    out
}

fn own_points(block: &Block, step: f64) -> Vec<V3> {
    let mut out = Vec::new();
    for s in block.solids.iter().chain(&block.cuts) {
        out.extend(prism_points(s, step));
    }
    for l in &block.lofts {
        out.extend(l.points(step));
    }
    for t in &block.tubes {
        out.extend(t.points(step));
    }
    for s in &block.slants {
        out.extend(s.points(step));
    }
    for t in &block.trims {
        out.extend(t.points(block.lo, block.hi, step));
    }
    for h in block.turned.iter().chain(&block.crowns) {
        out.extend(h.points(step));
    }
    for h in &block.holes {
        let (x, y) = square_to(h.into);
        for a in &h.at {
            let deep = h.depth.unwrap_or(1.);
            for t in [step, 0.5 * deep, deep - step, deep + step] {
                for r in [0., h.diameter / 2. - step, h.diameter / 2. + step] {
                    for k in 0..4 {
                        let (s, c) = (f64::from(k) * 1.7 + 0.3).sin_cos();
                        let p = along(*a, h.into, t);
                        out.push(add(p, add(scale(x, r * c), scale(y, r * s))));
                    }
                }
            }
        }
    }
    out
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

/// Whether a cut's low/high ends must stay put because a hole starts from its face.
fn cut_pins(block: &Block, cut_index: usize) -> (bool, bool) {
    let target = block.solids.len() + cut_index;
    let mut pin_lo = false;
    let mut pin_hi = false;
    for h in &block.holes {
        match h.mouth {
            Mouth::Floor { of } if of == target => {
                pin_lo = true;
                pin_hi = true;
            }
            Mouth::End { of, up } if of == target => {
                if up {
                    pin_hi = true;
                } else {
                    pin_lo = true;
                }
            }
            _ => {}
        }
    }
    (pin_lo, pin_hi)
}

/// Analytical unit tangent of a line or arc at `p` along its oriented direction.
fn piece_tangent(piece: &Piece, p: P2) -> Option<P2> {
    if let Some(b) = piece.bow {
        let rx = p[0] - b.centre[0];
        let ry = p[1] - b.centre[1];
        let l = rx.hypot(ry);
        if l < 1e-12 {
            return None;
        }
        return Some(if b.ccw {
            [-ry / l, rx / l]
        } else {
            [ry / l, -rx / l]
        });
    }
    let dx = piece.end[0] - piece.start[0];
    let dy = piece.end[1] - piece.start[1];
    let l = dx.hypot(dy);
    (l > 1e-12).then_some([dx / l, dy / l])
}

/// Unit vector pointing from a piece's endpoint back into the piece.
fn into_piece(p: &Piece, at_end: bool) -> Option<P2> {
    let t = piece_tangent(p, if at_end { p.end } else { p.start })?;
    Some(if at_end { [-t[0], -t[1]] } else { t })
}

/// Shared smooth join point between two pieces, if any.
fn smooth_join_point(p1: &Piece, p2: &Piece) -> Option<P2> {
    for (pt1, end1) in [(p1.start, false), (p1.end, true)] {
        for (pt2, end2) in [(p2.start, false), (p2.end, true)] {
            if !crate::flat::near(pt1, pt2) {
                continue;
            }
            if p1.curve != 0 && p1.curve == p2.curve {
                return Some(pt1);
            }
            if let (Some(t1), Some(t2)) = (into_piece(p1, end1), into_piece(p2, end2))
                && t1[0] * t2[0] + t1[1] * t2[1] < -0.999
            {
                return Some(pt1);
            }
        }
    }
    None
}

/// Whether two pieces meet G1-smoothly at a shared endpoint.
fn pieces_join_smoothly(p1: &Piece, p2: &Piece) -> bool {
    smooth_join_point(p1, p2).is_some()
}

/// Whether outline piece `q` and edge-run piece `p` overlap with matching geometry.
fn piece_covers(q: &Piece, p: &Piece) -> bool {
    let tol = if q.curve != 0 || p.curve != 0 {
        5e-3
    } else {
        JOIN
    };
    if q.bow.is_some() != p.bow.is_some() && q.curve == 0 && p.curve == 0 {
        return false;
    }
    if let (Some(bq), Some(bp)) = (q.bow, p.bow) {
        if !crate::flat::near(bq.centre, bp.centre) {
            return false;
        }
        if let (Some(r1), Some(r2)) = (q.radius(), p.radius())
            && (r1 - r2).abs() >= JOIN
        {
            return false;
        }
    } else {
        // Cheap AABB pre-filter for straight / spline segments.
        let pad = tol + JOIN;
        for k in 0..2 {
            let (qlo, qhi) = (q.start[k].min(q.end[k]), q.start[k].max(q.end[k]));
            let (plo, phi) = (p.start[k].min(p.end[k]), p.start[k].max(p.end[k]));
            if qhi + pad < plo || phi + pad < qlo {
                return false;
            }
        }
    }
    let aligned = |m: P2| {
        let (Some(tq), Some(tp)) = (piece_tangent(q, m), piece_tangent(p, m)) else {
            return false;
        };
        (tq[0] * tp[0] + tq[1] * tp[1]).abs() > 0.99
    };
    let mq = q.at(0.5);
    let (dq, end_q) = p.distance(mq);
    if !end_q && dq < tol && aligned(mq) {
        return true;
    }
    let mp = p.at(0.5);
    let (dp, end_p) = q.distance(mp);
    !end_p && dp < tol && aligned(mp)
}

/// Whether two distinct edge treatments of the same convexity at the same cap meet smoothly
/// (G1 tangent) — either directly or bridged by tangent pieces of a prism outline — in which
/// case Partdown's fillet/chamfer would chain across the join and consume the second edge.
fn has_tangent_edge_conflict<'a>(
    edges: &[Edges],
    prisms: impl IntoIterator<Item = &'a Prism>,
) -> bool {
    if edges.len() < 2 {
        return false;
    }
    for (i, e1) in edges.iter().enumerate() {
        for e2 in &edges[i + 1..] {
            if e1.convex != e2.convex {
                continue;
            }
            for r1 in &e1.runs {
                for r2 in &e2.runs {
                    if r1.axis == r2.axis
                        && r1.up == r2.up
                        && (r1.height - r2.height).abs() < JOIN
                        && r1
                            .pieces
                            .iter()
                            .any(|p1| r2.pieces.iter().any(|p2| pieces_join_smoothly(p1, p2)))
                    {
                        return true;
                    }
                }
            }
        }
    }
    // Also check smooth G1 chains on prism outlines at each cap where >= 2 same-convexity
    // edge sizes apply.
    for s in prisms {
        for loop_ref in std::iter::once(&s.outline).chain(&s.voids) {
            let n = loop_ref.pieces.len();
            if n < 2 {
                continue;
            }
            let mut caps: Vec<(bool, bool, f64)> = Vec::new();
            for e in edges {
                for r in &e.runs {
                    if r.axis == s.axis
                        && s.lo - JOIN <= r.height
                        && r.height <= s.hi + JOIN
                        && !caps.iter().any(|(c, u, h)| {
                            *c == e.convex && *u == r.up && (h - r.height).abs() < JOIN
                        })
                    {
                        caps.push((e.convex, r.up, r.height));
                    }
                }
            }
            for (convex, up, height) in caps {
                // Label each prism loop piece with the edge-group index that covers it.
                let mut owner: Vec<Option<usize>> = vec![None; n];
                let mut distinct = BTreeSet::new();
                for (k, q) in loop_ref.pieces.iter().enumerate() {
                    for (ei, e) in edges.iter().enumerate() {
                        if e.convex != convex {
                            continue;
                        }
                        let hit = e.runs.iter().any(|r| {
                            r.axis == s.axis
                                && r.up == up
                                && (r.height - height).abs() < JOIN
                                && r.pieces.iter().any(|p| piece_covers(q, p))
                        });
                        if hit {
                            if owner[k].is_some_and(|prev| prev != ei) {
                                return true;
                            }
                            owner[k] = Some(ei);
                            distinct.insert(ei);
                        }
                    }
                }
                if distinct.len() < 2 {
                    continue;
                }
                // Walk G1-smooth connected components around the closed loop.
                let mut visited = vec![false; n];
                for start in 0..n {
                    if visited[start] {
                        continue;
                    }
                    let mut stack = vec![start];
                    visited[start] = true;
                    let mut seen: Option<usize> = None;
                    while let Some(u) = stack.pop() {
                        if let Some(ei) = owner[u] {
                            if seen.is_some_and(|prev| prev != ei) {
                                return true;
                            }
                            seen = Some(ei);
                        }
                        for v in [(u + n - 1) % n, (u + 1) % n] {
                            if !visited[v]
                                && pieces_join_smoothly(&loop_ref.pieces[u], &loop_ref.pieces[v])
                            {
                                visited[v] = true;
                                stack.push(v);
                            }
                        }
                    }
                }
            }
        }
    }
    false
}

/// Cap plane and convexity for sharp-edge probing.
#[derive(Clone, Copy)]
struct CapProbe {
    axis: Axis,
    up: bool,
    height: f64,
    convex: bool,
}

impl CapProbe {
    /// Whether `(q, t)` on this cap is an exposed sharp edge under `holds`.
    fn is_sharp(
        self,
        q: P2,
        t: P2,
        eps_h: f64,
        eps_n: f64,
        holds: impl Fn(V3) -> Option<bool>,
    ) -> bool {
        let n = [-t[1], t[0]];
        let s_cap = if self.up { -1. } else { 1. };
        let h_behind = self.height + s_cap * eps_h;
        let h_front = self.height - s_cap * eps_h;
        let q_pos = [q[0] + n[0] * eps_n, q[1] + n[1] * eps_n];
        let q_neg = [q[0] - n[0] * eps_n, q[1] - n[1] * eps_n];
        let (Some(b_pos), Some(b_neg), Some(f_pos), Some(f_neg)) = (
            holds(lift(self.axis, q_pos, h_behind)),
            holds(lift(self.axis, q_neg, h_behind)),
            holds(lift(self.axis, q_pos, h_front)),
            holds(lift(self.axis, q_neg, h_front)),
        ) else {
            return false;
        };
        if self.convex {
            (b_pos != b_neg) && !f_pos && !f_neg
        } else {
            b_pos && b_neg && (f_pos != f_neg)
        }
    }
}

/// Whether any edge treatment stops at a vertex where it meets an untreated sharp cap edge
/// G1-tangentially (on either a same-axis prism outline or a cross-axis prism wall) that
/// survives in the finished solid. Partdown's `fillet`/`chamfer` chains smoothly across G1
/// joins and would silently round/bevel that untreated edge.
fn has_untreated_tangent_chain(block: &Block, edges: &[Edges], cut_stage: bool) -> bool {
    if edges.is_empty() {
        return false;
    }
    let has_hollow = block.turned.iter().any(|t| !t.adds);
    let after_can_differ = if cut_stage {
        !block.holes.is_empty() || has_hollow
    } else {
        !block.cuts.is_empty() || !block.holes.is_empty() || has_hollow
    };
    let before_holds = |p: V3| -> Option<bool> {
        if !cut_stage {
            return Some(block.stock_holds(p));
        }
        // `drawn(&block.cuts, ...)` overwrites `base` inside a cut or promoted boss, so avoid
        // letting a `block.edges` unsure zone hide a live edge created by `block.cuts`.
        let after_t = drawn(&block.cuts, p, true);
        let after_f = drawn(&block.cuts, p, false);
        if after_t == after_f {
            return Some(after_t);
        }
        let base = trimmed(&block.edges, p, block.stock_holds(p), |q| {
            block.stock_holds(q)
        })?;
        Some(if base { after_t } else { after_f })
    };
    let after_holds = |p: V3| -> Option<bool> {
        let base = if !cut_stage {
            block.body_holds(p)
        } else {
            before_holds(p)? && !block.turned.iter().any(|t| !t.adds && t.holds(p))
        };
        Some(
            base && !block
                .holes
                .iter()
                .any(|h| h.at.iter().any(|a| h.empties(sub(p, *a)))),
        )
    };
    let sharp_before_and_after = |cap: CapProbe, q: P2, t: P2, eps_h: f64, eps_n: f64| {
        cap.is_sharp(q, t, eps_h, eps_n, before_holds)
            && (!after_can_differ || cap.is_sharp(q, t, eps_h, eps_n, after_holds))
    };
    let prisms: Vec<&Prism> = if cut_stage {
        block.solids.iter().chain(&block.cuts).collect()
    } else {
        block.solids.iter().collect()
    };

    // 1. Same-axis prism outlines: start from treated pieces and walk G1-smooth neighbours
    //    only across live sharp edges in `before_holds` (so bosses, cuts, or flush walls
    //    that interrupt the cap edge stop the walk).
    for s in &prisms {
        for loop_ref in std::iter::once(&s.outline).chain(&s.voids) {
            let n = loop_ref.pieces.len();
            if n == 0 {
                continue;
            }
            for e in edges {
                let mut caps: Vec<(bool, f64)> = Vec::new();
                for r in &e.runs {
                    if r.axis == s.axis
                        && s.lo - JOIN <= r.height
                        && r.height <= s.hi + JOIN
                        && !caps
                            .iter()
                            .any(|(u, h)| *u == r.up && (h - r.height).abs() < JOIN)
                    {
                        caps.push((r.up, r.height));
                    }
                }
                for (up, height) in caps {
                    let cap = CapProbe {
                        axis: s.axis,
                        up,
                        height,
                        convex: e.convex,
                    };
                    let cap_pieces: Vec<&Piece> = e
                        .runs
                        .iter()
                        .filter(|r| {
                            r.axis == s.axis && r.up == up && (r.height - height).abs() < JOIN
                        })
                        .flat_map(|r| &r.pieces)
                        .collect();
                    let touched: Vec<bool> = loop_ref
                        .pieces
                        .iter()
                        .map(|q| cap_pieces.iter().any(|p| piece_covers(q, p)))
                        .collect();
                    if !touched.iter().any(|&c| c) {
                        continue;
                    }
                    let point_covered = |pt: P2| {
                        cap_pieces.iter().any(|p| {
                            let (d, end) = p.distance(pt);
                            !end && d < 5e-3
                        })
                    };
                    let probe_piece_at = |q: &Piece, share: f64| {
                        let pt = q.at(share);
                        piece_tangent(q, pt)
                            .is_some_and(|t| cap.is_sharp(pt, t, 2e-3, 2e-3, before_holds))
                    };
                    let mut visited = vec![false; n];
                    let mut stack = Vec::new();
                    for (k, &is_touched) in touched.iter().enumerate() {
                        if is_touched {
                            visited[k] = true;
                            stack.push(k);
                        }
                    }
                    while let Some(u) = stack.pop() {
                        let qu = &loop_ref.pieces[u];
                        // For untreated pieces reached via a live G1 join, check interior samples too;
                        // partially treated pieces are checked from their exact open endpoints in Part 2
                        // so an interruption (e.g. a boss splitting one straight wall) is never jumped over.
                        if !touched[u] {
                            for share in [0.1, 0.5, 0.9] {
                                let pt = qu.at(share);
                                if point_covered(pt) {
                                    continue;
                                }
                                if let Some(t) = piece_tangent(qu, pt)
                                    && sharp_before_and_after(cap, pt, t, 2e-3, 2e-3)
                                {
                                    return true;
                                }
                            }
                        }
                        if n < 2 {
                            continue;
                        }
                        // Walk across smooth joins only when `qu` is live/covered right up to the join
                        // and `qv` is live right past the join.
                        for v in [(u + n - 1) % n, (u + 1) % n] {
                            if visited[v] {
                                continue;
                            }
                            let qv = &loop_ref.pieces[v];
                            let Some(join_pt) = smooth_join_point(qu, qv) else {
                                continue;
                            };
                            let lu = qu.length();
                            let lv = qv.length();
                            if lu <= 1e-9 || lv <= 1e-9 {
                                continue;
                            }
                            // Ensure the chain actually reaches `join_pt` on `qu` (not cut off mid-piece).
                            let step_u = (0.02 / lu).clamp(1e-3, 0.25);
                            let near_u = if crate::flat::near(qu.start, join_pt) {
                                step_u
                            } else {
                                1. - step_u
                            };
                            let pt_u = qu.at(near_u);
                            if !point_covered(pt_u) && !probe_piece_at(qu, near_u) {
                                continue;
                            }
                            if touched[u] && !point_covered(pt_u) && !probe_piece_at(qu, 0.5) {
                                continue;
                            }
                            let step = (0.02 / lv).clamp(1e-3, 0.25);
                            let (near_s, far_s) = if crate::flat::near(qv.start, join_pt) {
                                (step, 1. - step)
                            } else {
                                (1. - step, step)
                            };
                            let pt_near = qv.at(near_s);
                            if !point_covered(pt_near) {
                                if let Some(t_near) = piece_tangent(qv, pt_near) {
                                    if !cap.is_sharp(pt_near, t_near, 2e-3, 2e-3, before_holds) {
                                        // Interrupted right at the join: Partdown cannot chain here.
                                        continue;
                                    }
                                    if !after_can_differ
                                        || cap.is_sharp(pt_near, t_near, 2e-3, 2e-3, after_holds)
                                    {
                                        return true;
                                    }
                                } else {
                                    continue;
                                }
                            }
                            // Only keep walking through `qv` if the bridge itself stays live to its
                            // far end (a central boss or slot cutting `qv` breaks the chain).
                            if probe_piece_at(qv, 0.5) && probe_piece_at(qv, far_s) {
                                visited[v] = true;
                                stack.push(v);
                            }
                        }
                    }
                }
            }
        }
    }

    // 2. Open endpoints of runs: catch tangent continuations onto cross-axis prism walls,
    //    same-axis curves (including tight arcs R <= 2.5 mm), partially treated pieces, or
    //    flush neighbouring solids.
    for e in edges {
        for r in &e.runs {
            let cap = CapProbe {
                axis: r.axis,
                up: r.up,
                height: r.height,
                convex: e.convex,
            };
            let cap_pieces: Vec<&Piece> = e
                .runs
                .iter()
                .filter(|o| o.axis == r.axis && o.up == r.up && (o.height - r.height).abs() < JOIN)
                .flat_map(|o| &o.pieces)
                .collect();
            let same_axis_prisms: Vec<&Prism> = prisms
                .iter()
                .copied()
                .filter(|s| s.axis == r.axis && s.lo - JOIN <= r.height && r.height <= s.hi + JOIN)
                .collect();
            let rlen = r.pieces.len();
            for (idx, p) in r.pieces.iter().enumerate() {
                if crate::flat::near(p.start, p.end) {
                    continue;
                }
                for (pt, at_end) in [(p.start, false), (p.end, true)] {
                    let Some(t_in) = into_piece(p, at_end) else {
                        continue;
                    };
                    let t_out = [-t_in[0], -t_in[1]];
                    let continues = |p2: &Piece| {
                        if std::ptr::eq(p, p2) {
                            return false;
                        }
                        [(p2.start, false), (p2.end, true)]
                            .into_iter()
                            .any(|(pt2, end2)| {
                                if !crate::flat::near(pt, pt2) {
                                    return false;
                                }
                                if p.curve != 0 && p.curve == p2.curve {
                                    return true;
                                }
                                into_piece(p2, end2)
                                    .is_some_and(|t2| t_out[0] * t2[0] + t_out[1] * t2[1] > 0.999)
                            })
                    };
                    // Check immediate neighbours in `r.pieces` first to avoid O(M^2) on splines.
                    let adj_continues = rlen > 1
                        && (continues(&r.pieces[(idx + rlen - 1) % rlen])
                            || continues(&r.pieces[(idx + 1) % rlen]));
                    if adj_continues || cap_pieces.iter().any(|&p2| continues(p2)) {
                        continue;
                    }
                    // First check curved or straight pieces of any same-axis prism meeting `pt`
                    // smoothly along `t_out` (at an endpoint OR in the interior of a partially
                    // treated piece — exact even for tight arcs R <= 2.5 mm).
                    for s in &same_axis_prisms {
                        for q in s
                            .outline
                            .pieces
                            .iter()
                            .chain(s.voids.iter().flat_map(|v| &v.pieces))
                        {
                            let lq = q.length();
                            if lq <= 1e-9 {
                                continue;
                            }
                            let step = (0.02 / lq).clamp(1e-3, 0.25);
                            let share = if crate::flat::near(pt, q.start)
                                && into_piece(q, false)
                                    .is_some_and(|tq| t_out[0] * tq[0] + t_out[1] * tq[1] > 0.999)
                            {
                                Some(step)
                            } else if crate::flat::near(pt, q.end)
                                && into_piece(q, true)
                                    .is_some_and(|tq| t_out[0] * tq[0] + t_out[1] * tq[1] > 0.999)
                            {
                                Some(1. - step)
                            } else {
                                let (dq, end_q) = q.distance(pt);
                                if !end_q && dq < JOIN {
                                    piece_tangent(q, pt).and_then(|tq| {
                                        let dir = t_out[0] * tq[0] + t_out[1] * tq[1];
                                        if dir.abs() <= 0.999 {
                                            return None;
                                        }
                                        // Find parameter `s0` of `pt` along `q` and step forward.
                                        let s0 = if let Some(b) = q.bow {
                                            let sweep = q.sweep();
                                            if sweep.abs() <= 1e-12 {
                                                return None;
                                            }
                                            let a0 = (q.start[1] - b.centre[1])
                                                .atan2(q.start[0] - b.centre[0]);
                                            let ap =
                                                (pt[1] - b.centre[1]).atan2(pt[0] - b.centre[0]);
                                            let mut turn =
                                                (ap - a0).rem_euclid(std::f64::consts::TAU);
                                            if sweep < 0. {
                                                turn = std::f64::consts::TAU - turn;
                                            }
                                            (turn / sweep.abs()).clamp(0., 1.)
                                        } else {
                                            let d = [q.end[0] - q.start[0], q.end[1] - q.start[1]];
                                            let l2 = d[0] * d[0] + d[1] * d[1];
                                            (((pt[0] - q.start[0]) * d[0]
                                                + (pt[1] - q.start[1]) * d[1])
                                                / l2)
                                                .clamp(0., 1.)
                                        };
                                        let next_s = if dir > 0. { s0 + step } else { s0 - step };
                                        (0.001..=0.999).contains(&next_s).then_some(next_s)
                                    })
                                } else {
                                    None
                                }
                            };
                            let Some(share) = share else {
                                continue;
                            };
                            let qpt = q.at(share);
                            let covered = cap_pieces.iter().any(|p2| {
                                let (d, end) = p2.distance(qpt);
                                !end && d < 5e-3
                            });
                            if !covered
                                && let Some(tq) = piece_tangent(q, qpt)
                                && sharp_before_and_after(cap, qpt, tq, 2e-3, 2e-3)
                            {
                                return true;
                            }
                        }
                    }
                    // Then check straight continuations (e.g. cross-axis prism walls, which
                    // always intersect a cap plane in straight lines).
                    let sharp_at = |d: f64| {
                        let q = [pt[0] + t_out[0] * d, pt[1] + t_out[1] * d];
                        !cap_pieces.iter().any(|p2| {
                            let (dist_p, end) = p2.distance(q);
                            !end && dist_p < 5e-3
                        }) && sharp_before_and_after(cap, q, t_out, 2e-3, 5e-4)
                    };
                    if sharp_at(0.02) && sharp_at(0.05) {
                        return true;
                    }
                }
            }
        }
    }
    false
}

/// Drop duplicate cuts and remap any hole mouth that pointed at a shifted cut index.
fn dedup_cuts(block: &mut Block) -> Result<(), String> {
    let base = block.solids.len();
    let mut cuts: Vec<Prism> = Vec::new();
    let mut remap: Vec<usize> = Vec::with_capacity(block.cuts.len());
    for c in block.cuts.drain(..) {
        let idx = match cuts.iter().position(|o| o.same(&c)) {
            Some(j) => j,
            None => {
                cuts.push(c);
                cuts.len() - 1
            }
        };
        remap.push(idx);
    }
    block.cuts = cuts;
    for h in &mut block.holes {
        match &mut h.mouth {
            Mouth::End { of, .. } | Mouth::Floor { of } if *of >= base => {
                let Some(&mapped) = remap.get(*of - base) else {
                    return Err("a hole's face was lost".into());
                };
                *of = base + mapped;
            }
            _ => {}
        }
    }
    for e in &mut block.cut_edges {
        for r in &mut e.runs {
            if let Some(of) = &mut r.rim_of
                && *of >= base
            {
                let Some(&mapped) = remap.get(*of - base) else {
                    return Err("an edge's face was lost".into());
                };
                *of = base + mapped;
            }
        }
    }
    Ok(())
}

/// Complexity score of a prism's emitted outline (1 for a named primitive, 2 for a radial
/// `circle ± spin(...)` hub, otherwise the raw piece count).
fn outline_complexity(p: &Prism) -> usize {
    if p.named.is_some() {
        1
    } else if p.outline.radial().is_some() {
        2
    } else {
        p.outline.pieces.len()
    }
}

/// Whether every point on `small` lies inside or on the boundary of `big`.
fn loop_contained_in(small: &Loop, big: &Loop) -> bool {
    let (slo, shi) = small.bounds();
    let (blo, bhi) = big.bounds();
    if slo[0] < blo[0] - JOIN
        || slo[1] < blo[1] - JOIN
        || shi[0] > bhi[0] + JOIN
        || shi[1] > bhi[1] + JOIN
    {
        return false;
    }
    if !big.contains(small.inner_point()) {
        return false;
    }
    if !small.pieces.iter().all(|p| {
        [p.start, p.at(0.25), p.at(0.5), p.at(0.75)]
            .into_iter()
            .all(|q| big.contains(q) || big.distance(q) < JOIN)
    }) {
        return false;
    }
    // Reject non-convex `big` notches intruding into `small`'s interior.
    !big.pieces.iter().any(|p| {
        [p.start, p.at(0.25), p.at(0.5), p.at(0.75)]
            .into_iter()
            .any(|q| small.contains(q) && small.distance(q) > JOIN)
    })
}

/// Split each piece in `pieces` wherever any point in `splits` lies strictly in its interior.
fn split_loop_at_points(pieces: &[Piece], splits: &[P2]) -> Vec<Piece> {
    let mut out = Vec::with_capacity(pieces.len());
    for &p in pieces {
        let mut hits: Vec<(f64, P2)> = Vec::new();
        for &q in splits {
            if dist(q, p.start) <= JOIN || dist(q, p.end) <= JOIN {
                continue;
            }
            let (d, at_end) = p.distance(q);
            if d >= JOIN || at_end {
                continue;
            }
            let t = match p.bow {
                Some(bow) => {
                    let sweep = p.sweep();
                    if sweep.abs() <= 1e-9 {
                        continue;
                    }
                    let a0 = (p.start[1] - bow.centre[1]).atan2(p.start[0] - bow.centre[0]);
                    let aq = (q[1] - bow.centre[1]).atan2(q[0] - bow.centre[0]);
                    let mut turn = (aq - a0).rem_euclid(std::f64::consts::TAU);
                    if sweep < 0. {
                        turn = std::f64::consts::TAU - turn;
                    }
                    turn / sweep.abs()
                }
                None => {
                    let dx = p.end[0] - p.start[0];
                    let dy = p.end[1] - p.start[1];
                    let l2 = dx * dx + dy * dy;
                    if l2 <= 1e-24 {
                        continue;
                    }
                    ((q[0] - p.start[0]) * dx + (q[1] - p.start[1]) * dy) / l2
                }
            };
            if t > 0. && t < 1. {
                hits.push((t, q));
            }
        }
        if hits.is_empty() {
            out.push(p);
            continue;
        }
        hits.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut pts = Vec::with_capacity(hits.len() + 2);
        pts.push(p.start);
        for (_, q) in hits {
            if dist(*pts.last().unwrap(), q) > JOIN && dist(q, p.end) > JOIN {
                pts.push(q);
            }
        }
        pts.push(p.end);
        for w in pts.windows(2) {
            out.push(Piece {
                start: w[0],
                end: w[1],
                bow: p.bow,
                curve: p.curve,
            });
        }
    }
    out
}

/// Whether line segment `[a, b]` crosses or folds over `p`, optionally ignoring shared endpoints `a`/`b`.
fn segment_crosses_piece(a: P2, b: P2, p: &Piece, skip_ends: bool) -> bool {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let l2 = dx * dx + dy * dy;
    if l2 <= 1e-24 {
        return false;
    }
    let chord = Piece::line(a, b);
    let near_ab = |q: P2| dist(q, a) < JOIN || dist(q, b) < JOIN;
    if let (Some(bow), Some(r)) = (p.bow, p.radius()) {
        if !skip_ends
            && (chord.distance(p.start).0 < JOIN
                || chord.distance(p.end).0 < JOIN
                || p.distance(a).0 < JOIN
                || p.distance(b).0 < JOIN)
        {
            return true;
        }
        let fx = a[0] - bow.centre[0];
        let fy = a[1] - bow.centre[1];
        let b_coef = 2. * (fx * dx + fy * dy);
        let c_coef = fx * fx + fy * fy - r * r;
        let disc = b_coef * b_coef - 4. * l2 * c_coef;
        let hits_arc = |u: f64| {
            let u = u.clamp(0., 1.);
            let q = [a[0] + u * dx, a[1] + u * dy];
            !(skip_ends && near_ab(q)) && p.distance(q).0 < JOIN
        };
        if disc >= 0. {
            let root = disc.sqrt();
            let eps = JOIN / l2.sqrt();
            for u in [(-b_coef - root) / (2. * l2), (-b_coef + root) / (2. * l2)] {
                if u >= -eps && u <= 1. + eps && hits_arc(u) {
                    return true;
                }
            }
        }
        let u_min = -(fx * dx + fy * dy) / l2;
        if hits_arc(u_min) {
            return true;
        }
        let mid = p.at(0.5);
        return !(skip_ends && near_ab(mid)) && chord.distance(mid).0 < JOIN;
    }
    let cross2 = |p0: P2, q0: P2, r0: P2| {
        (q0[0] - p0[0]) * (r0[1] - p0[1]) - (q0[1] - p0[1]) * (r0[0] - p0[0])
    };
    let c1 = cross2(a, b, p.start);
    let c2 = cross2(a, b, p.end);
    let c3 = cross2(p.start, p.end, a);
    let c4 = cross2(p.start, p.end, b);
    if c1 * c2 < 0. && c3 * c4 < 0. {
        return true;
    }
    if !skip_ends {
        return chord.distance(p.start).0 < JOIN
            || chord.distance(p.end).0 < JOIN
            || p.distance(a).0 < JOIN
            || p.distance(b).0 < JOIN;
    }
    let mid_p = p.at(0.5);
    let mid_c = chord.at(0.5);
    (!near_ab(mid_p) && chord.distance(mid_p).0 < JOIN)
        || (!near_ab(mid_c) && p.distance(mid_c).0 < JOIN)
        || (!near_ab(p.start) && chord.distance(p.start).0 < JOIN)
        || (!near_ab(p.end) && chord.distance(p.end).0 < JOIN)
        || (dist(a, p.start) >= JOIN && dist(a, p.end) >= JOIN && p.distance(a).0 < JOIN)
        || (dist(b, p.start) >= JOIN && dist(b, p.end) >= JOIN && p.distance(b).0 < JOIN)
}

/// Whether the closing chord `[a, b]` strictly crosses or folds over any piece of `chain`.
fn chord_crosses_chain(a: P2, b: P2, chain: &[Piece]) -> bool {
    chain.iter().enumerate().any(|(idx, p)| {
        let touches_ends = idx == 0 || idx + 1 == chain.len();
        segment_crosses_piece(a, b, p, touches_ends)
    })
}

/// Extract closed loops for each contiguous protruding chain of `big \ small` (when `small ⊆ big`).
fn extract_additive_protrusions(big: &Loop, small: &Loop) -> Option<Vec<Loop>> {
    let ccw_big: Vec<Piece> = if big.area() < 0. {
        big.pieces.iter().rev().map(|p| p.reversed()).collect()
    } else {
        big.pieces.clone()
    };
    let splits: Vec<P2> = small.pieces.iter().map(|p| p.start).collect();
    let pieces = split_loop_at_points(&ccw_big, &splits);
    if pieces.len() < 4 {
        return None;
    }
    let mut is_protruding = Vec::with_capacity(pieces.len());
    let mut shared_len = 0.;
    let mut shared_count = 0usize;
    for p in &pieces {
        let samples = [p.at(0.25), p.at(0.5), p.at(0.75)];
        if samples.iter().all(|&q| small.distance(q) < JOIN) {
            is_protruding.push(false);
            shared_len += p.length();
            shared_count += 1;
        } else if samples
            .iter()
            .all(|&q| !small.contains(q) || small.distance(q) < JOIN)
        {
            is_protruding.push(true);
        } else {
            // `big` dips strictly inside `small` -> not a clean superset.
            return None;
        }
    }
    let small_perim: f64 = small.pieces.iter().map(Piece::length).sum();
    if shared_count == 0
        || !is_protruding.iter().any(|&f| f)
        || (shared_count < 2 && shared_len < 0.25 * small_perim)
    {
        return None;
    }
    let first_shared = is_protruding.iter().position(|&f| !f)?;
    let n = pieces.len();
    let mut chains: Vec<Vec<Piece>> = Vec::new();
    let mut cur: Vec<Piece> = Vec::new();
    for step in 0..n {
        let idx = (first_shared + step) % n;
        if is_protruding[idx] {
            cur.push(pieces[idx]);
        } else if !cur.is_empty() {
            chains.push(std::mem::take(&mut cur));
        }
    }
    if !cur.is_empty() {
        chains.push(cur);
    }
    let mut loops = Vec::with_capacity(chains.len());
    for mut chain in chains {
        let start = chain[0].start;
        let end = chain.last()?.end;
        let mut chord_axis_aligned = true;
        if dist(start, end) > JOIN {
            let chord = Piece::line(end, start);
            let samples = [chord.at(0.25), chord.at(0.5), chord.at(0.75)];
            let strictly_inside = samples
                .iter()
                .all(|&q| small.contains(q) && small.distance(q) > JOIN);
            let on_boundary = samples.iter().all(|&q| small.distance(q) < JOIN);
            chord_axis_aligned =
                (start[0] - end[0]).abs() < JOIN || (start[1] - end[1]).abs() < JOIN;
            // Require either volumetric overlap strictly inside `small` or an exact axis-aligned
            // shared flat; oblique kissing chords on `∂small` can drift between 6-decimal
            // `polygon` and 10-decimal `path` rounding and fail downstream B-rep booleans.
            if !(strictly_inside || (on_boundary && chord_axis_aligned))
                || !samples
                    .iter()
                    .all(|&q| big.contains(q) || big.distance(q) < JOIN)
                || chord_crosses_chain(end, start, &chain)
            {
                return None;
            }
            chain.push(chord);
        }
        let mut closed = Loop::chain(chain)?;
        if closed.len() != 1 {
            return None;
        }
        let l = closed.pop()?;
        if l.area() <= 1e-3
            || !loop_contained_in(&l, big)
            || (!chord_axis_aligned && l.named().is_none())
        {
            return None;
        }
        loops.push(l);
    }
    (!loops.is_empty()).then_some(loops)
}

/// Extract closed notch loops for `big \ small` when `small ⊆ big` and `small` has inward cutouts.
fn extract_subtractive_notches(small: &Loop, big: &Loop) -> Option<Vec<Loop>> {
    let ccw_small: Vec<Piece> = if small.area() < 0. {
        small.pieces.iter().rev().map(|p| p.reversed()).collect()
    } else {
        small.pieces.clone()
    };
    let splits: Vec<P2> = big.pieces.iter().map(|p| p.start).collect();
    let pieces = split_loop_at_points(&ccw_small, &splits);
    if pieces.len() < 4 {
        return None;
    }
    let mut is_indented = Vec::with_capacity(pieces.len());
    let mut shared_len = 0.;
    let mut shared_count = 0usize;
    for p in &pieces {
        let samples = [p.at(0.25), p.at(0.5), p.at(0.75)];
        if samples.iter().all(|&q| big.distance(q) < JOIN) {
            is_indented.push(false);
            shared_len += p.length();
            shared_count += 1;
        } else if samples
            .iter()
            .all(|&q| big.contains(q) || big.distance(q) < JOIN)
        {
            is_indented.push(true);
        } else {
            return None;
        }
    }
    let big_perim: f64 = big.pieces.iter().map(Piece::length).sum();
    if shared_count == 0
        || !is_indented.iter().any(|&f| f)
        || (shared_count < 2 && shared_len < 0.25 * big_perim)
    {
        return None;
    }
    let first_shared = is_indented.iter().position(|&f| !f)?;
    let n = pieces.len();
    let mut chains: Vec<Vec<Piece>> = Vec::new();
    let mut cur: Vec<Piece> = Vec::new();
    for step in 0..n {
        let idx = (first_shared + step) % n;
        if is_indented[idx] {
            cur.push(pieces[idx]);
        } else if !cur.is_empty() {
            chains.push(std::mem::take(&mut cur));
        }
    }
    if !cur.is_empty() {
        chains.push(cur);
    }
    let mut loops = Vec::with_capacity(chains.len());
    for mut chain in chains {
        let start = chain[0].start;
        let end = chain.last()?.end;
        let mut chord_axis_aligned = true;
        if dist(start, end) > JOIN {
            chord_axis_aligned =
                (start[0] - end[0]).abs() < JOIN || (start[1] - end[1]).abs() < JOIN;
            let chord = Piece::line(end, start);
            for t in [0.25, 0.5, 0.75] {
                let q = chord.at(t);
                // Reject chords dipping into `small` or cutting strictly inside `big` (leaving
                // uncut material); oblique chords must clear `∂big` strictly to avoid grazing skins.
                if (small.contains(q) && small.distance(q) > JOIN)
                    || (big.contains(q) && big.distance(q) > JOIN)
                    || (!chord_axis_aligned && big.distance(q) <= JOIN)
                {
                    return None;
                }
            }
            if chord_crosses_chain(end, start, &chain)
                || small
                    .pieces
                    .iter()
                    .any(|p| segment_crosses_piece(end, start, p, true))
            {
                return None;
            }
            chain.push(chord);
        }
        let mut closed = Loop::chain(chain)?;
        if closed.len() != 1 {
            return None;
        }
        let mut l = closed.pop()?;
        if l.area() < 0. {
            l = Loop {
                pieces: l.pieces.iter().rev().map(|p| p.reversed()).collect(),
            };
        }
        if l.area() <= 1e-3
            || small.contains(l.inner_point())
            || (!chord_axis_aligned && l.named().is_none())
        {
            return None;
        }
        // Ensure the notch loop neither intrudes into `small` nor encloses any part of `small`.
        if l.pieces.iter().any(|p| {
            [p.start, p.at(0.25), p.at(0.5), p.at(0.75)]
                .into_iter()
                .any(|q| small.contains(q) && small.distance(q) > JOIN)
        }) || small.pieces.iter().any(|p| {
            [p.start, p.at(0.25), p.at(0.5), p.at(0.75)]
                .into_iter()
                .any(|q| l.contains(q) && l.distance(q) > JOIN)
        }) {
            return None;
        }
        loops.push(l);
    }
    (!loops.is_empty()).then_some(loops)
}

/// Whether `solid_idx` is directly referenced by an edge rim, asymmetric chamfer cap, or hole mouth
/// and therefore must not be removed/replaced.
fn solid_protected_for_drop(block: &Block, solid_idx: usize) -> bool {
    let s = &block.solids[solid_idx];
    for e in block.edges.iter().chain(&block.cut_edges) {
        let asym_chamfer = !e.round && (e.along - e.across).abs() >= JOIN;
        for r in &e.runs {
            if r.rim_of == Some(solid_idx) {
                return true;
            }
            if asym_chamfer && r.rim_of.is_none() && r.axis == s.axis {
                let end = if r.up { s.hi } else { s.lo };
                if (end - r.height).abs() < JOIN {
                    return true;
                }
            }
        }
    }
    block.holes.iter().any(|h| {
        matches!(
            h.mouth,
            Mouth::End { of, .. } | Mouth::Floor { of } if of == solid_idx
        )
    })
}

/// Whether moving the `moving_hi` end of `solid_idx` would move a face referenced by an edge rim,
/// asymmetric chamfer cap, or hole mouth.
fn solid_moving_end_protected(block: &Block, solid_idx: usize, moving_hi: bool) -> bool {
    let s = &block.solids[solid_idx];
    let end_h = if moving_hi { s.hi } else { s.lo };
    for e in block.edges.iter().chain(&block.cut_edges) {
        let asym_chamfer = !e.round && (e.along - e.across).abs() >= JOIN;
        for r in &e.runs {
            if r.rim_of == Some(solid_idx) && r.up == moving_hi {
                return true;
            }
            if asym_chamfer
                && r.rim_of.is_none()
                && r.axis == s.axis
                && r.up == moving_hi
                && (end_h - r.height).abs() < JOIN
            {
                return true;
            }
        }
    }
    block.holes.iter().any(|h| {
        matches!(
            h.mouth,
            Mouth::End { of, up } if of == solid_idx && up == moving_hi
        ) || matches!(h.mouth, Mouth::Floor { of } if of == solid_idx)
    })
}

/// Whether any pre-cut edge treatment in `block.edges` overlaps `[lo - JOIN, hi + JOIN]` on `axis`.
fn edges_touch_span(block: &Block, axis: Axis, lo: f64, hi: f64) -> bool {
    let ai = axis.index();
    block.edges.iter().any(|e| {
        e.runs.iter().any(|r| {
            if r.axis == axis {
                let (e_lo, e_hi) = if r.up == e.convex {
                    (r.height - e.along, r.height)
                } else {
                    (r.height, r.height + e.along)
                };
                e_hi >= lo - JOIN && e_lo <= hi + JOIN
            } else {
                r.pieces.iter().any(|p| {
                    let mut p_lo = f64::INFINITY;
                    let mut p_hi = f64::NEG_INFINITY;
                    let mut add = |q: P2| {
                        let z = lift(r.axis, q, r.height)[ai];
                        p_lo = p_lo.min(z);
                        p_hi = p_hi.max(z);
                    };
                    add(p.start);
                    add(p.end);
                    if let (Some(b), Some(rad)) = (p.bow, p.radius()) {
                        for d in [[1., 0.], [0., 1.], [-1., 0.], [0., -1.]] {
                            let q = [b.centre[0] + rad * d[0], b.centre[1] + rad * d[1]];
                            if p.distance(q).0 < JOIN {
                                add(q);
                            }
                        }
                    }
                    p_hi + e.across >= lo - JOIN && p_lo - e.across <= hi + JOIN
                })
            }
        })
    })
}

/// Remap every `rim_of` and `Mouth::{End, Floor}` index after `block.solids` changes layout.
fn remap_solid_indices(
    block: &mut Block,
    old_solids_len: usize,
    solid_map: &[Option<usize>],
) -> Option<()> {
    let new_solids_len = block.solids.len();
    let map_idx = |of: usize| -> Option<usize> {
        if of < old_solids_len {
            solid_map[of]
        } else {
            Some(new_solids_len + (of - old_solids_len))
        }
    };
    for e in block.edges.iter_mut().chain(&mut block.cut_edges) {
        for r in &mut e.runs {
            if let Some(of) = &mut r.rim_of {
                *of = map_idx(*of)?;
            }
        }
    }
    for h in &mut block.holes {
        match &mut h.mouth {
            Mouth::End { of, .. } | Mouth::Floor { of } => {
                *of = map_idx(*of)?;
            }
            Mouth::Open | Mouth::Covered => {}
        }
    }
    Some(())
}

/// Build a candidate `Block` extending `keep_idx` across `drop_idx`'s span and replacing
/// `drop_idx` with `new_prisms` in `block.solids`.
fn try_apply_additive_factor(
    block: &Block,
    keep_idx: usize,
    drop_idx: usize,
    new_prisms: Vec<Prism>,
) -> Option<Block> {
    let mut cand = block.clone();
    let old_len = cand.solids.len();
    let new_lo = cand.solids[keep_idx].lo.min(cand.solids[drop_idx].lo);
    let new_hi = cand.solids[keep_idx].hi.max(cand.solids[drop_idx].hi);
    cand.solids[keep_idx].lo = new_lo;
    cand.solids[keep_idx].hi = new_hi;

    let mut solid_map: Vec<Option<usize>> = vec![None; old_len];
    let mut next_solids: Vec<Prism> = Vec::with_capacity(old_len - 1 + new_prisms.len());
    // If `drop_idx == 0`, promote `keep_idx` into slot 0 so `base` remains the continuous core.
    if drop_idx == 0 {
        solid_map[keep_idx] = Some(0);
        next_solids.push(cand.solids[keep_idx].clone());
    }
    for (k, s) in cand.solids.into_iter().enumerate() {
        if k == drop_idx || (drop_idx == 0 && k == keep_idx) {
            continue;
        }
        solid_map[k] = Some(next_solids.len());
        next_solids.push(s);
    }
    next_solids.extend(new_prisms);
    cand.solids = next_solids;
    remap_solid_indices(&mut cand, old_len, &solid_map)?;
    Some(cand)
}

/// Build a candidate `Block` extending `keep_idx` across `drop_idx`'s span, removing `drop_idx`
/// from `block.solids`, and appending `new_cuts` to `block.cuts`.
fn try_apply_subtractive_factor(
    block: &Block,
    keep_idx: usize,
    drop_idx: usize,
    new_cuts: Vec<Prism>,
) -> Option<Block> {
    let mut cand = block.clone();
    let old_len = cand.solids.len();
    let new_lo = cand.solids[keep_idx].lo.min(cand.solids[drop_idx].lo);
    let new_hi = cand.solids[keep_idx].hi.max(cand.solids[drop_idx].hi);
    cand.solids[keep_idx].lo = new_lo;
    cand.solids[keep_idx].hi = new_hi;

    let mut solid_map: Vec<Option<usize>> = vec![None; old_len];
    let mut next_solids: Vec<Prism> = Vec::with_capacity(old_len - 1);
    if drop_idx == 0 {
        solid_map[keep_idx] = Some(0);
        next_solids.push(cand.solids[keep_idx].clone());
    }
    for (k, s) in cand.solids.into_iter().enumerate() {
        if k == drop_idx || (drop_idx == 0 && k == keep_idx) {
            continue;
        }
        solid_map[k] = Some(next_solids.len());
        next_solids.push(s);
    }
    cand.solids = next_solids;
    cand.cuts.extend(new_cuts);
    remap_solid_indices(&mut cand, old_len, &solid_map)?;
    Some(cand)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn box_prism(axis: Axis, lo: f64, hi: f64, s: f64) -> Prism {
        let outline = Loop {
            pieces: vec![
                Piece::line([0., 0.], [s, 0.]),
                Piece::line([s, 0.], [s, s]),
                Piece::line([s, s], [0., s]),
                Piece::line([0., s], [0., 0.]),
            ],
        };
        Prism {
            adds: true,
            axis,
            lo,
            hi,
            outline,
            voids: Vec::new(),
            named: None,
        }
    }

    #[test]
    fn dedup_cuts_remaps_hole_mouth_indices() {
        let mut block = Block {
            solids: vec![box_prism(Axis::Z, 0., 10., 20.)],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts: vec![
                box_prism(Axis::X, -5., 25., 8.),
                box_prism(Axis::X, -5., 25., 8.), // duplicate of cuts[0]
                box_prism(Axis::Y, -5., 25., 6.),
            ],
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: vec![Holes {
                mouth: Mouth::End { of: 3, up: true }, // pointed at cuts[2]
                into: [0., -1., 0.],
                at: vec![[3., 25., 3.]],
                diameter: 2.,
                depth: None,
                counterbore: None,
                countersink: None,
                point: None,
            }],
            lo: [-5., -5., 0.],
            hi: [25., 25., 10.],
        };
        dedup_cuts(&mut block).unwrap();
        assert_eq!(block.cuts.len(), 2);
        assert_eq!(block.holes[0].mouth, Mouth::End { of: 2, up: true });
    }

    #[test]
    fn cut_pins_protects_hole_mouth_faces() {
        let block = Block {
            solids: vec![box_prism(Axis::Z, 0., 10., 20.)],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts: vec![
                box_prism(Axis::Z, 4., 10., 8.), // idx 1: Floor hole
                box_prism(Axis::Z, 0., 6., 8.),  // idx 2: End { up: true } hole
                box_prism(Axis::Z, 0., 6., 8.),  // idx 3: unreferenced
            ],
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: vec![
                Holes {
                    mouth: Mouth::Floor { of: 1 },
                    into: [0., 0., -1.],
                    at: vec![[4., 4., 4.]],
                    diameter: 2.,
                    depth: None,
                    counterbore: None,
                    countersink: None,
                    point: None,
                },
                Holes {
                    mouth: Mouth::End { of: 2, up: true },
                    into: [0., 0., -1.],
                    at: vec![[4., 4., 6.]],
                    diameter: 2.,
                    depth: None,
                    counterbore: None,
                    countersink: None,
                    point: None,
                },
                Holes {
                    mouth: Mouth::End { of: 0, up: true }, // solid, not a cut
                    into: [0., 0., -1.],
                    at: vec![[15., 15., 10.]],
                    diameter: 2.,
                    depth: None,
                    counterbore: None,
                    countersink: None,
                    point: None,
                },
            ],
            lo: [0., 0., 0.],
            hi: [20., 20., 10.],
        };
        assert_eq!(cut_pins(&block, 0), (true, true));
        assert_eq!(cut_pins(&block, 1), (false, true));
        assert_eq!(cut_pins(&block, 2), (false, false));
    }

    #[test]
    fn trimmed_returns_none_in_tight_corner_blend_zone() {
        let tight_arc = Piece {
            start: [19.5, 0.],
            end: [20., 0.5],
            bow: Some(Bow {
                centre: [19.5, 0.5],
                ccw: true,
            }),
            curve: 0,
        };
        let edges = vec![Edges {
            convex: true,
            round: true,
            along: 1.5,
            across: 1.5,
            runs: vec![Run {
                axis: Axis::Z,
                height: 10.,
                up: true,
                pieces: vec![
                    Piece::line([6., 0.], [19.5, 0.]),
                    tight_arc,
                    Piece::line([20., 0.5], [20., 19.5]),
                ],
                rim_of: None,
            }],
        }];
        // Inside the tight-corner blend zone -> None (both inside sector and behind center).
        assert_eq!(trimmed(&edges, [19.75, 0.25, 9.5], true, |_| true), None);
        assert_eq!(trimmed(&edges, [19.4, 0.6, 9.5], true, |_| true), None);
        assert_eq!(trimmed(&edges, [18.63, 1.37, 9.99], true, |_| true), None);
        // Point clearly on the adjacent straight fillet near the corner -> still trimmed!
        assert_eq!(
            trimmed(&edges, [19.0, 0.1, 9.9], true, |_| true),
            Some(false)
        );
        // Near the fillet bottom (t = 1.4, tiny reach) away from the corner -> stays verified.
        assert_eq!(
            trimmed(&edges, [18.2, 0.05, 8.6], true, |_| true),
            Some(true)
        );
        // Away from the tight corner along the straight side -> cleanly trimmed to false.
        assert_eq!(
            trimmed(&edges, [10., 0.1, 9.9], true, |_| true),
            Some(false)
        );
        // Deep interior well clear of the fillet -> stays true.
        assert_eq!(trimmed(&edges, [10., 10., 9.5], true, |_| true), Some(true));

        // Expanding small arc (b.ccw != e.convex: convex fillet on re-entrant arc) must NOT
        // return None; it offsets outward without collapsing.
        let reentrant = Piece {
            start: [20., 0.5],
            end: [19.5, 0.],
            bow: Some(Bow {
                centre: [19.5, 0.5],
                ccw: false,
            }),
            curve: 0,
        };
        let expanding = vec![Edges {
            convex: true,
            round: true,
            along: 1.5,
            across: 1.5,
            runs: vec![Run {
                axis: Axis::Z,
                height: 10.,
                up: true,
                pieces: vec![reentrant],
                rim_of: None,
            }],
        }];
        // Point on the material (outer, r > 0.5) side of the re-entrant CW arc is trimmed
        // to `Some(false)`, while a point on the air (inner, r < 0.5) side is untouched.
        assert_eq!(
            trimmed(&expanding, [19.95, 0.05, 9.5], true, |_| true),
            Some(false)
        );
        assert_eq!(
            trimmed(&expanding, [19.75, 0.25, 9.5], true, |_| true),
            Some(true)
        );

        // Full 360-degree circle and chamfer must NOT trigger tight_corner.
        let full_circle = vec![Edges {
            convex: true,
            round: true,
            along: 1.5,
            across: 1.5,
            runs: vec![Run {
                axis: Axis::Z,
                height: 10.,
                up: true,
                pieces: vec![Piece {
                    start: [0.5, 0.],
                    end: [0.5, 0.],
                    bow: Some(Bow {
                        centre: [0., 0.],
                        ccw: true,
                    }),
                    curve: 0,
                }],
                rim_of: None,
            }],
        }];
        assert_eq!(
            trimmed(&full_circle, [0.3, 0., 9.5], true, |_| true),
            Some(false)
        );
        let chamfer = vec![Edges {
            convex: true,
            round: false,
            along: 1.5,
            across: 1.5,
            runs: vec![Run {
                axis: Axis::Z,
                height: 10.,
                up: true,
                pieces: vec![tight_arc],
                rim_of: None,
            }],
        }];
        assert_eq!(
            trimmed(&chamfer, [19.75, 0.25, 9.5], true, |_| true),
            Some(false)
        );
    }

    #[test]
    fn has_tangent_edge_conflict_detects_direct_and_bridged_chains() {
        let side = Piece::line([25., 0.], [25., 29.]);
        let corner = Piece {
            start: [25., 29.],
            end: [22.5, 31.5],
            bow: Some(Bow {
                centre: [22.5, 29.],
                ccw: true,
            }),
            curve: 0,
        };
        let top = Piece::line([22.5, 31.5], [-22.5, 31.5]);
        let prism = Prism {
            adds: true,
            axis: Axis::Y,
            lo: -62.5,
            hi: 62.5,
            outline: Loop {
                pieces: vec![
                    side,
                    corner,
                    top,
                    Piece::line([-22.5, 31.5], [-22.5, 0.]),
                    Piece::line([-22.5, 0.], [25., 0.]),
                ],
            },
            voids: Vec::new(),
            named: None,
        };
        let make_edge = |convex: bool, r: f64, height: f64, up: bool, pieces: Vec<Piece>| Edges {
            convex,
            round: true,
            along: r,
            across: r,
            runs: vec![Run {
                axis: Axis::Y,
                height,
                up,
                pieces,
                rim_of: None,
            }],
        };
        // Bridged through `corner` arc on `prism`: conflict.
        assert!(has_tangent_edge_conflict(
            &[
                make_edge(true, 5., -62.5, false, vec![side]),
                make_edge(true, 2.5, -62.5, false, vec![top]),
            ],
            std::slice::from_ref(&prism),
        ));
        // Partial coverage on `side` (only lower half) bridged through `corner`: still conflict.
        let side_half = Piece::line([25., 0.], [25., 10.]);
        assert!(has_tangent_edge_conflict(
            &[
                make_edge(true, 5., -62.5, false, vec![side_half]),
                make_edge(true, 2.5, -62.5, false, vec![top]),
            ],
            std::slice::from_ref(&prism),
        ));
        // Direct tangent join (`corner` in e1, `top` in e2): conflict even without prism.
        assert!(has_tangent_edge_conflict(
            &[
                make_edge(true, 5., -62.5, false, vec![side, corner]),
                make_edge(true, 2.5, -62.5, false, vec![top]),
            ],
            &[],
        ));
        // Opposite convexity (concave vs convex) at the same cap: no conflict.
        assert!(!has_tangent_edge_conflict(
            &[
                make_edge(false, 5., -62.5, false, vec![side, corner]),
                make_edge(true, 2.5, -62.5, false, vec![top]),
            ],
            std::slice::from_ref(&prism),
        ));
        // Different height or opposite `up`: no conflict.
        assert!(!has_tangent_edge_conflict(
            &[
                make_edge(true, 5., -62.5, false, vec![side]),
                make_edge(true, 2.5, 62.5, true, vec![top]),
            ],
            std::slice::from_ref(&prism),
        ));
        // Perpendicular edge crossing `top`'s midpoint: must NOT hijack `top`'s ownership.
        let perp = Piece::line([0., 20.], [0., 40.]);
        assert!(!has_tangent_edge_conflict(
            &[
                make_edge(true, 5., -62.5, false, vec![perp]),
                make_edge(true, 2.5, -62.5, false, vec![side]),
            ],
            std::slice::from_ref(&prism),
        ));
        // Sharp 90-degree corner between two different radii: no conflict.
        let bottom = Piece::line([0., 0.], [25., 0.]);
        assert!(!has_tangent_edge_conflict(
            &[
                make_edge(true, 5., -62.5, false, vec![side]),
                make_edge(true, 2.5, -62.5, false, vec![bottom]),
            ],
            std::slice::from_ref(&prism),
        ));
        // Spline-bridged chain (curve != 0 with >2.56 deg chord bend): conflict.
        let s1 = Piece {
            start: [0., 0.],
            end: [1., 0.],
            bow: None,
            curve: 7,
        };
        let s2 = Piece {
            start: [1., 0.],
            end: [2., 0.2],
            bow: None,
            curve: 7,
        };
        assert!(has_tangent_edge_conflict(
            &[
                make_edge(true, 5., 0., true, vec![s1]),
                make_edge(true, 2.5, 0., true, vec![s2]),
            ],
            &[],
        ));
    }

    #[test]
    fn promote_post_edge_bosses_moves_intruding_boss_and_remaps_rims() {
        let base = box_prism(Axis::Z, 0., 20., 40.);
        // Interior boss at [15..25, 15..25] stays well outside the 5 mm chamfer rim zone.
        let safe_boss = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 20.,
            hi: 30.,
            outline: Loop {
                pieces: vec![
                    Piece::line([15., 15.], [25., 15.]),
                    Piece::line([25., 15.], [25., 25.]),
                    Piece::line([25., 25.], [15., 25.]),
                    Piece::line([15., 25.], [15., 15.]),
                ],
            },
            voids: Vec::new(),
            named: None,
        };
        // Intruding boss at [2..12, 15..25] enters the 5 mm chamfer zone along x = 0.
        let intruding_boss = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 20.,
            hi: 35.,
            outline: Loop {
                pieces: vec![
                    Piece::line([2., 15.], [12., 15.]),
                    Piece::line([12., 15.], [12., 25.]),
                    Piece::line([12., 25.], [2., 25.]),
                    Piece::line([2., 25.], [2., 15.]),
                ],
            },
            voids: Vec::new(),
            named: None,
        };
        let mut block = Block {
            solids: vec![base.clone(), safe_boss, intruding_boss.clone()],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: vec![
                Edges {
                    convex: true,
                    round: false,
                    along: 5.,
                    across: 5.,
                    runs: vec![Run {
                        axis: Axis::Z,
                        height: 20.,
                        up: true,
                        pieces: base.outline.pieces.clone(),
                        rim_of: Some(0),
                    }],
                },
                Edges {
                    convex: true,
                    round: true,
                    along: 1.,
                    across: 1.,
                    runs: vec![Run {
                        axis: Axis::Z,
                        height: 35.,
                        up: true,
                        pieces: intruding_boss.outline.pieces.clone(),
                        rim_of: Some(2),
                    }],
                },
            ],
            cuts: Vec::new(),
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [0., 0., 0.],
            hi: [40., 40., 35.],
        };
        promote_post_edge_bosses(&mut block);
        // base + safe_boss stay in solids; intruding_boss moves to cuts with lo extended by 5 mm.
        assert_eq!(block.solids.len(), 2);
        assert_eq!(block.cuts.len(), 1);
        assert!((block.cuts[0].lo - 15.).abs() < 1e-9);
        assert!((block.cuts[0].hi - 35.).abs() < 1e-9);
        // Base's chamfer stays in edges[0] (rim_of Some(0)); intruding_boss's round moves to
        // cut_edges[0] with remapped rim_of Some(2) (= solids.len() + 0).
        assert_eq!(block.edges.len(), 1);
        assert_eq!(block.edges[0].runs[0].rim_of, Some(0));
        assert_eq!(block.cut_edges.len(), 1);
        assert_eq!(block.cut_edges[0].runs[0].rim_of, Some(2));
        // Point inside the chamfer zone [z=19] AND inside intruding_boss [x=3, y=20] is solid!
        assert_eq!(block.holds([3., 20., 19.]), Some(true));
        // Point inside the chamfer zone [z=19] OUTSIDE intruding_boss [x=3, y=5] is chamfered!
        assert_eq!(block.holds([3., 5., 19.]), Some(false));
    }

    #[test]
    fn trimmed_skips_concave_edge_where_no_cap_exists() {
        let edges = vec![Edges {
            convex: false,
            round: true,
            along: 5.,
            across: 5.,
            runs: vec![Run {
                axis: Axis::X,
                height: 0.,
                up: true,
                pieces: vec![Piece::line([-10., 0.], [-10., 10.])],
                rim_of: None,
            }],
        }];
        let has_cap = |q: V3| q[0] < 0. && q[2] < 5.;
        // Below z = 5, supporting cap exists -> concave fillet adds material.
        assert_eq!(
            trimmed(&edges, [0.5, -10.5, 2.5], false, has_cap),
            Some(true)
        );
        // Above z = 5, no supporting cap exists -> no concave fillet in mid-air.
        assert_eq!(
            trimmed(&edges, [0.5, -10.5, 7.5], false, has_cap),
            Some(false)
        );
    }

    #[test]
    fn dedup_cuts_remaps_cut_edges_rim_of() {
        let cut_a = box_prism(Axis::X, -5., 25., 8.);
        let cut_b = box_prism(Axis::Y, -5., 25., 6.);
        let mut block = Block {
            solids: vec![box_prism(Axis::Z, 0., 10., 20.)],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts: vec![cut_a.clone(), cut_a, cut_b.clone()],
            cut_edges: vec![Edges {
                convex: true,
                round: true,
                along: 1.,
                across: 1.,
                runs: vec![Run {
                    axis: Axis::Y,
                    height: 25.,
                    up: true,
                    pieces: cut_b.outline.pieces,
                    rim_of: Some(3),
                }],
            }],
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [-5., -5., 0.],
            hi: [25., 25., 10.],
        };
        dedup_cuts(&mut block).unwrap();
        assert_eq!(block.cuts.len(), 2);
        assert_eq!(block.cut_edges[0].runs[0].rim_of, Some(2));
    }

    #[test]
    fn promote_post_edge_bosses_handles_flush_boss_solids0_shared_run_and_concave_base() {
        let base = box_prism(Axis::Z, 0., 10., 40.);
        // Tall boss at x in [30, 40], y in [10, 30] flush with base's +x boundary on a 1 mm
        // chamfer, placed at `solids[0]` (as happens when a boss has larger volume than a thin
        // base plate).
        let flush_boss = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 10.,
            hi: 60.,
            outline: Loop {
                pieces: vec![
                    Piece::line([30., 10.], [40., 10.]),
                    Piece::line([40., 10.], [40., 30.]),
                    Piece::line([40., 30.], [30., 30.]),
                    Piece::line([30., 30.], [30., 10.]),
                ],
            },
            voids: Vec::new(),
            named: None,
        };
        let safe_boss = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 10.,
            hi: 60.,
            outline: Loop {
                pieces: vec![
                    Piece::line([10., 10.], [20., 10.]),
                    Piece::line([20., 10.], [20., 20.]),
                    Piece::line([20., 20.], [10., 20.]),
                    Piece::line([10., 20.], [10., 10.]),
                ],
            },
            voids: Vec::new(),
            named: None,
        };
        let mut block = Block {
            solids: vec![flush_boss.clone(), base.clone(), safe_boss.clone()],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: vec![
                // Concave base fillet at z = 10 on flush_boss's inner x = 30 edge.
                Edges {
                    convex: false,
                    round: true,
                    along: 1.,
                    across: 1.,
                    runs: vec![Run {
                        axis: Axis::Z,
                        height: 10.,
                        up: true,
                        pieces: vec![Piece::line([30., 30.], [30., 10.])],
                        rim_of: None,
                    }],
                },
                // 1 mm convex chamfer on base's top cap (rim_of = Some(1)).
                Edges {
                    convex: true,
                    round: false,
                    along: 1.,
                    across: 1.,
                    runs: vec![Run {
                        axis: Axis::Z,
                        height: 10.,
                        up: true,
                        pieces: base.outline.pieces.clone(),
                        rim_of: Some(1),
                    }],
                },
                // Shared partial `rim_of: None` run at z = 60 covering one edge of flush_boss
                // and one edge of safe_boss.
                Edges {
                    convex: true,
                    round: true,
                    along: 1.,
                    across: 1.,
                    runs: vec![Run {
                        axis: Axis::Z,
                        height: 60.,
                        up: true,
                        pieces: vec![
                            Piece::line([30., 10.], [40., 10.]),
                            Piece::line([10., 10.], [20., 10.]),
                        ],
                        rim_of: None,
                    }],
                },
            ],
            cuts: Vec::new(),
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [0., 0., 0.],
            hi: [40., 40., 60.],
        };
        promote_post_edge_bosses(&mut block);
        // flush_boss (originally solids[0]) moved to cuts[0]; base + safe_boss stayed.
        assert_eq!(block.solids.len(), 2);
        assert_eq!(block.cuts.len(), 1);
        assert!((block.cuts[0].lo - 9.).abs() < 1e-9);
        // Base's chamfer remapped from Some(1) -> Some(0); shared z=60 run split so safe_boss's
        // piece stayed in edges and flush_boss's piece moved to cut_edges; concave base fillet
        // at z=10 also moved to cut_edges and is sorted before convex cut_edges.
        assert_eq!(block.edges.len(), 2);
        assert_eq!(block.edges[0].runs[0].rim_of, Some(0));
        assert_eq!(block.edges[1].runs[0].pieces.len(), 1);
        assert_eq!(block.edges[1].runs[0].pieces[0].start, [10., 10.]);
        assert_eq!(block.cut_edges.len(), 2);
        assert!(!block.cut_edges[0].convex);
        assert!(block.cut_edges[1].convex);
        assert_eq!(block.cut_edges[1].runs[0].pieces.len(), 1);
        assert_eq!(block.cut_edges[1].runs[0].pieces[0].start, [30., 10.]);
        // Merging additional cut_edges preserves promoted-boss cut_edges and concave-first order.
        merge_edges(
            &mut block.cut_edges,
            vec![Edges {
                convex: true,
                round: true,
                along: 1.,
                across: 1.,
                runs: vec![Run {
                    axis: Axis::Z,
                    height: 60.,
                    up: true,
                    pieces: vec![Piece::line([40., 10.], [40., 30.])],
                    rim_of: None,
                }],
            }],
        );
        assert_eq!(block.cut_edges.len(), 2);
        assert!(!block.cut_edges[0].convex);
        assert_eq!(block.cut_edges[1].runs.len(), 2);
    }

    #[test]
    fn clip_straight_rim_piece_clips_short_fillet_and_preserves_disjoint_collinear_piece() {
        // Short 20 mm concave fillet on a 100 mm wall: midpoint moves from 50 -> 10.
        let tall = Piece::line([0., 0.], [0., 100.]);
        let clipped = clip_straight_rim_piece(tall, &[[0., 0.], [0., 20.]], |_| false);
        assert_eq!(clipped.start, [0., 0.]);
        assert_eq!(clipped.end, [0., 20.]);
        // Disjoint collinear piece [50, 70] must NOT collapse to zero length.
        let disjoint = Piece::line([0., 50.], [0., 70.]);
        let kept = clip_straight_rim_piece(disjoint, &[[0., 0.], [0., 20.]], |_| false);
        assert_eq!(kept.start, [0., 50.]);
        assert_eq!(kept.end, [0., 70.]);
        // Adjacent rim at y = 20 suppresses clipping at that end.
        let mitered =
            clip_straight_rim_piece(tall, &[[0., 0.], [0., 20.]], |q| (q[1] - 20.).abs() < 1.);
        assert_eq!(mitered.end, [0., 100.]);
    }

    #[test]
    fn holds_checks_edges_when_evaluating_concave_cut_edges_cap() {
        // Base box [0..20, 0..20, 0..10] with a 4 mm chamfer along x = 20 on z = 10,
        // and a concave cut_edge along x = 18 at z = 10: at x = 19, the chamfer removed the cap,
        // so the concave cut_edge must NOT add material above x = 19.
        let base = box_prism(Axis::Z, 0., 10., 20.);
        let block = Block {
            solids: vec![base.clone()],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: vec![Edges {
                convex: true,
                round: false,
                along: 4.,
                across: 4.,
                runs: vec![Run {
                    axis: Axis::Z,
                    height: 10.,
                    up: true,
                    pieces: base.outline.pieces,
                    rim_of: Some(0),
                }],
            }],
            cuts: Vec::new(),
            cut_edges: vec![Edges {
                convex: false,
                round: true,
                along: 2.,
                across: 2.,
                runs: vec![Run {
                    axis: Axis::Z,
                    height: 10.,
                    up: true,
                    pieces: vec![Piece::line([18., 0.], [18., 20.])],
                    rim_of: None,
                }],
            }],
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [0., 0., 0.],
            hi: [20., 20., 12.],
        };
        assert_eq!(block.holds([19., 10., 10.2]), Some(false));
    }

    #[test]
    fn has_untreated_tangent_chain_catches_same_axis_and_cross_axis_continuations() {
        let rect_loop = |lo: P2, hi: P2| Loop {
            pieces: vec![
                Piece::line([lo[0], lo[1]], [hi[0], lo[1]]),
                Piece::line([hi[0], lo[1]], [hi[0], hi[1]]),
                Piece::line([hi[0], hi[1]], [lo[0], hi[1]]),
                Piece::line([lo[0], hi[1]], [lo[0], lo[1]]),
            ],
        };
        let make_block = |solids: Vec<Prism>,
                          cuts: Vec<Prism>,
                          edges: Vec<Edges>,
                          cut_edges: Vec<Edges>| Block {
            solids,
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges,
            cuts,
            cut_edges,
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [0., -2., 0.],
            hi: [14., 10., 10.],
        };

        // 1. Same-axis G1 chain: rounded-corner prism where only the bottom line + arcs are
        //    treated and the tangent vertical walls are untreated -> conflict.
        let r = 1.;
        let p_bot = Piece::line([1., 0.], [9., 0.]);
        let p_arc_r = Piece {
            start: [9., 0.],
            end: [10., 1.],
            bow: Some(Bow {
                centre: [9., 1.],
                ccw: true,
            }),
            curve: 0,
        };
        let p_right = Piece::line([10., 1.], [10., 6.]);
        let p_top = Piece::line([10., 6.], [0., 6.]);
        let p_left = Piece::line([0., 6.], [0., 1.]);
        let p_arc_l = Piece {
            start: [0., 1.],
            end: [1., 0.],
            bow: Some(Bow {
                centre: [1., 1.],
                ccw: true,
            }),
            curve: 0,
        };
        let prism = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 5.,
            outline: Loop {
                pieces: vec![p_bot, p_arc_r, p_right, p_top, p_left, p_arc_l],
            },
            voids: Vec::new(),
            named: None,
        };
        let partial_edge = Edges {
            convex: true,
            round: true,
            along: r,
            across: r,
            runs: vec![Run {
                axis: Axis::Z,
                height: 5.,
                up: true,
                pieces: vec![p_bot, p_arc_r, p_arc_l],
                rim_of: None,
            }],
        };
        let block = make_block(
            vec![prism.clone()],
            Vec::new(),
            vec![partial_edge.clone()],
            Vec::new(),
        );
        assert!(has_untreated_tangent_chain(&block, &block.edges, false));

        // Treating the entire smooth chain (including both tangent vertical walls) is clean.
        let full_chain = Edges {
            runs: vec![Run {
                axis: Axis::Z,
                height: 5.,
                up: true,
                pieces: vec![p_bot, p_arc_r, p_right, p_left, p_arc_l],
                rim_of: None,
            }],
            ..partial_edge.clone()
        };
        let block_full = make_block(
            vec![prism.clone()],
            Vec::new(),
            vec![full_chain],
            Vec::new(),
        );
        assert!(!has_untreated_tangent_chain(
            &block_full,
            &block_full.edges,
            false
        ));

        // If a later cut removes the untreated tangent walls, chaining during `edges` is harmless.
        let notch_cut = Prism {
            adds: false,
            axis: Axis::Z,
            lo: 0.,
            hi: 5.,
            outline: rect_loop([-1., 1.], [11., 7.]),
            voids: Vec::new(),
            named: None,
        };
        let block_cut = make_block(vec![prism], vec![notch_cut], vec![partial_edge], Vec::new());
        assert!(!has_untreated_tangent_chain(
            &block_cut,
            &block_cut.edges,
            false
        ));

        // 2. Cross-axis tangent continuation: bar along Z cut along X so the top-side arc is
        //    tangent to the vertical wall `y = ±1.5` at `z = 4.5`. Filleting only the X-cut arc
        //    at `x = 14` would chain down the untreated vertical walls.
        let bar = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 5.5,
            outline: rect_loop([0., -1.5], [14., 1.5]),
            voids: Vec::new(),
            named: None,
        };
        let arc_r = Piece {
            start: [1.5, 4.5],
            end: [0.8, 5.2],
            bow: Some(Bow {
                centre: [0.8, 4.5],
                ccw: true,
            }),
            curve: 0,
        };
        let top_cut = Piece::line([0.8, 5.2], [-0.8, 5.2]);
        let arc_l = Piece {
            start: [-0.8, 5.2],
            end: [-1.5, 4.5],
            bow: Some(Bow {
                centre: [-0.8, 4.5],
                ccw: true,
            }),
            curve: 0,
        };
        let x_cut = Prism {
            adds: false,
            axis: Axis::X,
            lo: 0.,
            hi: 14.,
            outline: Loop {
                pieces: vec![
                    Piece::line([-1.5, 4.5], [-1.5, 6.5]),
                    Piece::line([-1.5, 6.5], [1.5, 6.5]),
                    Piece::line([1.5, 6.5], [1.5, 4.5]),
                    arc_r,
                    top_cut,
                    arc_l,
                ],
            },
            voids: Vec::new(),
            named: None,
        };
        let end_fillet = Edges {
            convex: true,
            round: true,
            along: 0.7,
            across: 0.7,
            runs: vec![Run {
                axis: Axis::X,
                height: 14.,
                up: true,
                pieces: vec![arc_r, top_cut, arc_l],
                rim_of: None,
            }],
        };
        let block_cross = make_block(
            vec![bar.clone()],
            vec![x_cut.clone()],
            Vec::new(),
            vec![end_fillet],
        );
        assert!(has_untreated_tangent_chain(
            &block_cross,
            &block_cross.cut_edges,
            true
        ));

        // 3. Flipped cross-axis case: straight Z-bar wall edge is filleted, while the tight
        //    R = 0.7 mm tangent arc on `x_cut` is untreated -> still caught despite R <= 2.5 mm.
        let wall_fillet = Edges {
            convex: true,
            round: true,
            along: 0.7,
            across: 0.7,
            runs: vec![Run {
                axis: Axis::X,
                height: 14.,
                up: true,
                pieces: vec![Piece::line([1.5, 0.], [1.5, 4.5])],
                rim_of: None,
            }],
        };
        let block_flipped = make_block(vec![bar], vec![x_cut], Vec::new(), vec![wall_fillet]);
        assert!(has_untreated_tangent_chain(
            &block_flipped,
            &block_flipped.cut_edges,
            true
        ));

        // 4. Interrupted G1 chain: a central boss splits the rounded-corner top cap so the left
        //    and right edges cannot chain across the boss -> NOT a conflict.
        let boss_split = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 5.,
            hi: 8.,
            outline: rect_loop([3., -1.], [7., 7.]),
            voids: Vec::new(),
            named: None,
        };
        let left_only = Edges {
            convex: true,
            round: true,
            along: r,
            across: r,
            runs: vec![Run {
                axis: Axis::Z,
                height: 5.,
                up: true,
                pieces: vec![Piece::line([1., 0.], [3., 0.]), p_arc_l, p_left],
                rim_of: None,
            }],
        };
        let split_prism = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 5.,
            outline: Loop {
                pieces: vec![p_bot, p_arc_r, p_right, p_top, p_left, p_arc_l],
            },
            voids: Vec::new(),
            named: None,
        };
        let block_split = make_block(
            vec![split_prism, boss_split],
            Vec::new(),
            vec![left_only],
            Vec::new(),
        );
        assert!(
            !has_untreated_tangent_chain(&block_split, &block_split.edges, false),
            "a boss splitting a G1 outline must break the chain"
        );

        // 5. Partially-treated single tight arc (R = 0.7 mm) on a same-axis prism -> conflict.
        let half_arc = Piece {
            start: [1.5, 4.5],
            end: [
                0.8 + 0.7 * std::f64::consts::FRAC_1_SQRT_2,
                4.5 + 0.7 * std::f64::consts::FRAC_1_SQRT_2,
            ],
            bow: Some(Bow {
                centre: [0.8, 4.5],
                ccw: true,
            }),
            curve: 0,
        };
        let tight_prism = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 5.,
            outline: Loop {
                pieces: vec![
                    Piece::line([0., 0.], [1.5, 0.]),
                    Piece::line([1.5, 0.], [1.5, 4.5]),
                    arc_r,
                    Piece::line([0.8, 5.2], [0., 5.2]),
                    Piece::line([0., 5.2], [0., 0.]),
                ],
            },
            voids: Vec::new(),
            named: None,
        };
        let partial_arc_edge = Edges {
            convex: true,
            round: true,
            along: 0.3,
            across: 0.3,
            runs: vec![Run {
                axis: Axis::Z,
                height: 5.,
                up: true,
                pieces: vec![half_arc],
                rim_of: None,
            }],
        };
        let block_partial_arc = make_block(
            vec![tight_prism],
            Vec::new(),
            vec![partial_arc_edge],
            Vec::new(),
        );
        assert!(has_untreated_tangent_chain(
            &block_partial_arc,
            &block_partial_arc.edges,
            false
        ));

        // 6. Concave untreated tangent chain: rounded-corner boss sitting on a wider base plate
        //    with a concave fillet along the bottom line + arcs but not the tangent vertical walls.
        let wide_base = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 2.,
            outline: rect_loop([-5., -5.], [15., 15.]),
            voids: Vec::new(),
            named: None,
        };
        let rounded_boss = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 2.,
            hi: 6.,
            outline: Loop {
                pieces: vec![p_bot, p_arc_r, p_right, p_top, p_left, p_arc_l],
            },
            voids: Vec::new(),
            named: None,
        };
        let concave_partial = Edges {
            convex: false,
            round: true,
            along: 0.5,
            across: 0.5,
            runs: vec![Run {
                axis: Axis::Z,
                height: 2.,
                up: true,
                pieces: vec![p_bot, p_arc_r, p_arc_l],
                rim_of: None,
            }],
        };
        let block_concave = make_block(
            vec![wide_base, rounded_boss],
            Vec::new(),
            vec![concave_partial],
            Vec::new(),
        );
        assert!(has_untreated_tangent_chain(
            &block_concave,
            &block_concave.edges,
            false
        ));
    }

    #[test]
    fn sideways_moves_disconnected_side_feature_islands_into_rest() {
        use quiddity::Part;
        use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Solid as BrepSolid};
        use quiddity::kernel::geom::{Curve, Frame};

        // Minimal synthetic solid:
        // - Main box faces 0..6 (large, 0..100^3, all aligned with Z)
        // - Side cylinder face 6 (in `rest`, wall along Y) separating a side hex-like island
        //   consisting of faces 7 (horizontal flat, Z-cap / Y-wall) and 8 (end cap, Z-wall / Y-cap)
        // - A second island (face 9) separated from main only by `claimed` face 10 (must stay in `own`).
        let z_frame = |z| Frame::new([0., 0., z], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
        let y_frame = |y| Frame::new([0., y, 0.], [1., 0., 0.], [0., 0., 1.], [0., 1., 0.]);
        let x_frame = |x| Frame::new([x, 0., 0.], [0., 1., 0.], [0., 0., 1.], [1., 0., 0.]);
        let mut edges = Vec::new();
        let mut add_edge = |a: V3, b: V3| -> usize {
            let id = edges.len();
            let d = sub(b, a);
            let l = norm(d).max(1.);
            edges.push(Edge::new(
                Curve::Line {
                    origin: a,
                    dir: scale(d, 1. / l),
                },
                a,
                b,
                (id * 2, id * 2 + 1),
                true,
                vec![
                    a,
                    [(a[0] + b[0]) / 2., (a[1] + b[1]) / 2., (a[2] + b[2]) / 2.],
                    b,
                ],
            ));
            id
        };
        // Main box edges connect faces 0..6 into one large connected component [0..100]^3.
        let e_m01 = add_edge([0., 0., 0.], [100., 0., 0.]);
        let e_m12 = add_edge([100., 0., 0.], [100., 100., 0.]);
        let e_m23 = add_edge([100., 100., 0.], [100., 100., 100.]);
        let e_m34 = add_edge([0., 100., 100.], [100., 100., 100.]);
        let e_m45 = add_edge([0., 0., 100.], [0., 100., 100.]);
        // Side cylinder (face 6) connects main face 0 to side island faces 7 and 8.
        let e_m0_cyl = add_edge([50., 0., 50.], [50., 0., 60.]);
        let e_cyl_7 = add_edge([50., -10., 60.], [50., -20., 60.]);
        let e_7_8 = add_edge([45., -20., 60.], [55., -20., 60.]);
        let e_cyl_8 = add_edge([45., -20., 50.], [55., -20., 50.]);
        // Claimed separator (face 10) connects main face 1 to island face 9.
        let e_m1_c = add_edge([100., 50., 40.], [100., 50., 60.]);
        let e_c_9 = add_edge([110., 50., 40.], [110., 50., 60.]);

        let mk_face = |surface: Surface, edge_ids: &[usize]| {
            Face::new(
                surface,
                vec![BrepLoop::new(edge_ids.iter().map(|&e| (e, true)).collect())],
            )
        };
        let faces = vec![
            mk_face(Surface::Plane { frame: y_frame(0.) }, &[e_m01, e_m0_cyl]),
            mk_face(
                Surface::Plane {
                    frame: x_frame(100.),
                },
                &[e_m01, e_m12, e_m1_c],
            ),
            mk_face(Surface::Plane { frame: z_frame(0.) }, &[e_m12, e_m23]),
            mk_face(
                Surface::Plane {
                    frame: y_frame(100.),
                },
                &[e_m23, e_m34],
            ),
            mk_face(
                Surface::Plane {
                    frame: z_frame(100.),
                },
                &[e_m34, e_m45],
            ),
            mk_face(Surface::Plane { frame: x_frame(0.) }, &[e_m45]),
            mk_face(
                Surface::Cylinder {
                    frame: y_frame(0.),
                    radius: 5.,
                },
                &[e_m0_cyl, e_cyl_7, e_cyl_8],
            ),
            mk_face(
                Surface::Plane {
                    frame: z_frame(60.),
                },
                &[e_cyl_7, e_7_8],
            ),
            mk_face(
                Surface::Plane {
                    frame: y_frame(-20.),
                },
                &[e_7_8, e_cyl_8],
            ),
            mk_face(
                Surface::Plane {
                    frame: x_frame(110.),
                },
                &[e_c_9],
            ),
            mk_face(
                Surface::Cylinder {
                    frame: x_frame(100.),
                    radius: 5.,
                },
                &[e_m1_c, e_c_9],
            ),
        ];
        let all: Vec<usize> = (0..faces.len()).collect();
        let part = Part::new(faces, edges, vec![BrepSolid::new(all)]);
        let solid = Solid::new(part);

        let mut own: BTreeSet<usize> = [0, 1, 2, 3, 4, 5, 7, 8, 9].into_iter().collect();
        let mut rims = BTreeMap::new();
        let mut rest: BTreeSet<usize> = [6].into_iter().collect();
        let claimed: BTreeSet<usize> = [10].into_iter().collect();

        assert!(sideways_islands(
            &solid,
            Axis::Z,
            &mut own,
            &mut rims,
            &mut rest,
            &claimed
        ));

        // Side island {7, 8} (separated by `rest` face 6, all aligned with Y) moves to `rest`.
        assert!(rest.contains(&7) && rest.contains(&8));
        assert!(!own.contains(&7) && !own.contains(&8));
        // Main box faces stay in `own`.
        for f in 0..6 {
            assert!(own.contains(&f));
        }
        // Island {9} (separated only by `claimed` face 10, not `rest`) stays in `own`.
        assert!(own.contains(&9) && !rest.contains(&9));

        // 2. Flat 0-volume large main plate (100x100 on z=0) vs tiny 3D side boss (2x2x2):
        //    AABB half-surface-area keeps the large flat plate as `main_idx` and moves the boss.
        let mut edges2 = Vec::new();
        let mut add2 = |a: V3, b: V3| -> usize {
            let id = edges2.len();
            let d = sub(b, a);
            let l = norm(d).max(1.);
            edges2.push(Edge::new(
                Curve::Line {
                    origin: a,
                    dir: scale(d, 1. / l),
                },
                a,
                b,
                (id * 2, id * 2 + 1),
                true,
                vec![a, b],
            ));
            id
        };
        let e_p0 = add2([0., 0., 0.], [100., 0., 0.]);
        let e_p1 = add2([100., 0., 0.], [100., 100., 0.]);
        let e_p2 = add2([100., 100., 0.], [0., 100., 0.]);
        let e_p_sep = add2([50., 0., 0.], [52., 0., 0.]);
        let e_sep_b0 = add2([50., -2., 0.], [52., -2., 0.]);
        let e_b0_b1 = add2([50., -2., 0.], [50., -2., 2.]);
        let e_b1_b2 = add2([50., -2., 2.], [52., -2., 2.]);
        let e_b2_z = add2([50., 0., 2.], [52., 0., 2.]);
        // Also add a chamfered cap (face 6) bridged to flat plate (face 0) via rim face 5,
        // and an island (face 7) touching BOTH a Y-rest face and a Z-claimed cylinder (face 8).
        let e_p_rim = add2([0., 100., 0.], [10., 100., 0.]);
        let e_rim_cap = add2([0., 100., 1.], [10., 100., 1.]);
        let e_p_zc = add2([80., 100., 0.], [80., 100., 2.]);
        let e_zc_i = add2([80., 105., 0.], [80., 105., 2.]);
        let e_rest_i = add2([80., 105., 2.], [82., 105., 2.]);
        let faces2 = vec![
            mk_face(
                Surface::Plane { frame: z_frame(0.) },
                &[e_p0, e_p1, e_p2, e_p_sep, e_p_rim, e_p_zc],
            ),
            mk_face(
                Surface::Cylinder {
                    frame: y_frame(0.),
                    radius: 1.,
                },
                &[e_p_sep, e_sep_b0, e_rest_i],
            ),
            mk_face(
                Surface::Plane {
                    frame: y_frame(-2.),
                },
                &[e_sep_b0, e_b0_b1, e_b1_b2],
            ),
            mk_face(Surface::Plane { frame: z_frame(2.) }, &[e_b1_b2, e_b2_z]),
            mk_face(
                Surface::Plane {
                    frame: x_frame(50.),
                },
                &[e_b0_b1, e_b2_z],
            ),
            // Face 5: rim bridging face 0 and face 6.
            mk_face(
                Surface::Plane {
                    frame: y_frame(100.),
                },
                &[e_p_rim, e_rim_cap],
            ),
            // Face 6: cap connected to face 0 through rim face 5.
            mk_face(Surface::Plane { frame: z_frame(1.) }, &[e_rim_cap]),
            // Face 7: island touching Z-axis claimed cylinder (face 8) + Y-axis rest face 1.
            mk_face(
                Surface::Plane {
                    frame: x_frame(80.),
                },
                &[e_zc_i, e_rest_i],
            ),
            // Face 8: Z-axis claimed cylinder (Stance::Other along both X and Y).
            mk_face(
                Surface::Cylinder {
                    frame: z_frame(0.),
                    radius: 3.,
                },
                &[e_p_zc, e_zc_i],
            ),
        ];
        let all2: Vec<usize> = (0..faces2.len()).collect();
        let solid2 = Solid::new(Part::new(faces2, edges2, vec![BrepSolid::new(all2)]));
        let mut own2: BTreeSet<usize> = [0, 2, 3, 4, 6, 7].into_iter().collect();
        let mut rims2 = BTreeMap::new();
        rims2.insert(
            5,
            crate::solid::Rim {
                height: 1.,
                up: true,
                convex: true,
                round: false,
                along: 1.,
                across: 1.,
                wall: 0,
            },
        );
        let mut rest2: BTreeSet<usize> = [1].into_iter().collect();
        let claimed2: BTreeSet<usize> = [8].into_iter().collect();

        assert!(sideways_islands(
            &solid2,
            Axis::Z,
            &mut own2,
            &mut rims2,
            &mut rest2,
            &claimed2
        ));
        // Large flat plate (0) and its rim-bridged cap (6) stay in `own2`.
        assert!(own2.contains(&0) && own2.contains(&6));
        // Tiny 3D Y-boss {2, 3, 4} moves to `rest2`.
        assert!(rest2.contains(&2) && rest2.contains(&3) && rest2.contains(&4));
        // Face 7 (adjacent to Z-axis `claimed` cylinder 8) must stay in `own2`.
        assert!(own2.contains(&7) && !rest2.contains(&7));
    }

    /// Build a closed, outward-oriented B-rep `Part` from one or more disjoint hexahedra.
    /// Each hexahedron is given as 8 corners `[b0, b1, b2, b3, t0, t1, t2, t3]` where `b0..b3`
    /// are counterclockwise when viewed from above (`+Z` for a Z-prism) and `t0..t3` sit above them.
    fn brep_hexahedra(hexes: &[[V3; 8]]) -> quiddity::Part {
        use quiddity::Part;
        use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Solid as BrepSolid};
        use quiddity::kernel::geom::{Curve, Frame, Surface};

        let mut edges = Vec::new();
        let mut faces = Vec::new();

        for (h_idx, v) in hexes.iter().enumerate() {
            let v_base = h_idx * 8;
            let mut edge_map = HashMap::<(usize, usize), usize>::new();
            let mut get_edge = |a: usize, b: usize| -> (usize, bool) {
                if let Some(&id) = edge_map.get(&(a, b)) {
                    return (id, true);
                }
                if let Some(&id) = edge_map.get(&(b, a)) {
                    return (id, false);
                }
                let id = edges.len();
                let d = sub(v[b], v[a]);
                let l = norm(d);
                edges.push(Edge::new(
                    Curve::Line {
                        origin: v[a],
                        dir: scale(d, 1. / l),
                    },
                    v[a],
                    v[b],
                    (v_base + a, v_base + b),
                    true,
                    vec![v[a], v[b]],
                ));
                edge_map.insert((a, b), id);
                (id, true)
            };
            let mut mk_face = |verts: [usize; 4]| -> Face {
                let p0 = v[verts[0]];
                let e1 = sub(v[verts[1]], p0);
                let e2 = sub(v[verts[3]], p0);
                let x = scale(e1, 1. / norm(e1));
                let n = cross(e1, e2);
                let z = scale(n, 1. / norm(n));
                let y = cross(z, x);
                let loop_edges: Vec<(usize, bool)> = (0..4)
                    .map(|k| get_edge(verts[k], verts[(k + 1) % 4]))
                    .collect();
                Face::new(
                    Surface::Plane {
                        frame: Frame::new(p0, x, y, z),
                    },
                    vec![BrepLoop::new(loop_edges)],
                )
            };
            // Six outward-oriented faces of the hexahedron.
            for quad in [
                [0, 3, 2, 1], // bottom
                [4, 5, 6, 7], // top
                [0, 1, 5, 4], // side 0-1
                [1, 2, 6, 5], // side 1-2
                [2, 3, 7, 6], // side 2-3
                [3, 0, 4, 7], // side 3-0
            ] {
                faces.push(mk_face(quad));
            }
        }
        let n_faces = faces.len();
        Part::new(faces, edges, vec![BrepSolid::new((0..n_faces).collect())])
    }

    fn box_corners(lo: V3, hi: V3) -> [V3; 8] {
        let [x0, y0, z0] = lo;
        let [x1, y1, z1] = hi;
        [
            [x0, y0, z0],
            [x1, y0, z0],
            [x1, y1, z0],
            [x0, y1, z0],
            [x0, y0, z1],
            [x1, y0, z1],
            [x1, y1, z1],
            [x0, y1, z1],
        ]
    }

    fn rect_loop(u0: f64, u1: f64, v0: f64, v1: f64) -> Loop {
        Loop {
            pieces: vec![
                Piece::line([u0, v0], [u1, v0]),
                Piece::line([u1, v0], [u1, v1]),
                Piece::line([u1, v1], [u0, v1]),
                Piece::line([u0, v1], [u0, v0]),
            ],
        }
    }

    #[test]
    fn loosened_guards_inset_walls_slanted_walls_and_curved_hair_extensions() {
        // 1. Thin inset wall x in [-92, -91] inside a full [-100, 100] × [0, 100] × [0, 100]
        //    part (with small corner anchors so solid.lo..hi spans the full 200 × 100 × 100 box).
        let part = brep_hexahedra(&[
            box_corners([-92., 0., 0.], [-91., 100., 100.]),
            box_corners([-100., 0., 0.], [-99., 2., 2.]),
            box_corners([99., 98., 98.], [100., 100., 100.]),
        ]);
        let solid = Solid::new(part);
        let checker = Checker::new(&solid);

        let wall = Prism {
            adds: true,
            axis: Axis::X,
            lo: -92.,
            hi: -91.,
            outline: rect_loop(0., 100., 0., 100.),
            voids: Vec::new(),
            named: None,
        };
        let anchor_lo = Prism {
            adds: true,
            axis: Axis::X,
            lo: -100.,
            hi: -99.,
            outline: rect_loop(0., 2., 0., 2.),
            voids: Vec::new(),
            named: None,
        };
        let anchor_hi = Prism {
            adds: true,
            axis: Axis::X,
            lo: 99.,
            hi: 100.,
            outline: rect_loop(98., 100., 98., 100.),
            voids: Vec::new(),
            named: None,
        };
        // Cut 0 starts at [50, 60] directly opposite the thin inset wall [-92, -91] (away from
        // the corner anchors). Extending lo -> -100 punches through the wall, while extending
        // hi -> 100 goes purely into open air (one-sided fallback).
        let one_sided_cut = Prism {
            adds: false,
            axis: Axis::X,
            lo: 50.,
            hi: 60.,
            outline: rect_loop(15., 19., 75., 79.),
            voids: Vec::new(),
            named: None,
        };
        // Cut 1 sits outside the wall's y range so extending both ends to [-100, 100] is valid.
        let open_cut = Prism {
            adds: false,
            axis: Axis::X,
            lo: 50.,
            hi: 60.,
            outline: rect_loop(110., 120., 75., 79.),
            voids: Vec::new(),
            named: None,
        };
        let block = Block {
            solids: vec![wall, anchor_lo, anchor_hi],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts: vec![one_sided_cut, open_cut],
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [-100., 0., 0.],
            hi: [100., 100., 100.],
        };

        // Prove Checker::check alone misses the thin-wall punch-through on this geometry,
        // confirming this test genuinely exercises `extension_hits_material`.
        let mut punched = block.clone();
        punched.cuts[0].lo = -100.;
        punched.cuts[0].hi = 100.;
        assert!(
            checker.check(&punched).is_ok(),
            "sparse Checker::check should miss the 1 mm inset wall so loosened's guard is tested"
        );

        let out = checker.loosened(block);
        // One-sided fallback: lo stays at 50 (blocked by inset wall), hi extends to 100.
        assert!(
            (out.cuts[0].lo - 50.).abs() < JOIN,
            "lo={} hi={} at={:?} solid={:?}..{:?}",
            out.cuts[0].lo,
            out.cuts[0].hi,
            checker.at([-91.5, 17., 77.]),
            solid.lo,
            solid.hi
        );
        assert!((out.cuts[0].hi - 100.).abs() < JOIN);
        assert_eq!(out.holds([-91.5, 17., 77.]), Some(true));

        // Open-air cut still extends across [-100, 100].
        assert!((out.cuts[1].lo - (-100.)).abs() < JOIN);
        assert!((out.cuts[1].hi - 100.).abs() < JOIN);

        // 2. Slanted 45-degree diagonal wall (x - y in [-1, 1], spanning x,y in [0, 100]):
        //    its AABB covers the whole [0, 100] span so fixed axial fractions miss it.
        let slant_hex = [
            [1., 0., 0.],
            [100., 99., 0.],
            [99., 100., 0.],
            [0., 1., 0.],
            [1., 0., 100.],
            [100., 99., 100.],
            [99., 100., 100.],
            [0., 1., 100.],
        ];
        let slant_part = brep_hexahedra(&[slant_hex]);
        let slant_solid = Solid::new(slant_part);
        let slant_checker = Checker::new(&slant_solid);
        let slant_prism = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 100.,
            outline: Loop {
                pieces: vec![
                    Piece::line([1., 0.], [100., 99.]),
                    Piece::line([100., 99.], [99., 100.]),
                    Piece::line([99., 100.], [0., 1.]),
                    Piece::line([0., 1.], [1., 0.]),
                ],
            },
            voids: Vec::new(),
            named: None,
        };
        // X-cut at x in [90, 100], y in [34.5, 36.5], z in [11, 13] misses the diagonal at
        // [90, 100], while extending lo -> 0 punches through the 45-degree wall near x = 35.5.
        let slant_cut = Prism {
            adds: false,
            axis: Axis::X,
            lo: 90.,
            hi: 100.,
            outline: rect_loop(34.5, 36.5, 11., 13.),
            voids: Vec::new(),
            named: None,
        };
        let slant_block = Block {
            solids: vec![slant_prism],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts: vec![slant_cut],
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [0., 0., 0.],
            hi: [100., 100., 100.],
        };
        let mut slant_punched = slant_block.clone();
        slant_punched.cuts[0].lo = 0.;
        assert!(
            slant_checker.check(&slant_punched).is_ok(),
            "sparse Checker::check should miss the narrow 45-degree wall intersection"
        );
        let slant_out = slant_checker.loosened(slant_block);
        assert!((slant_out.cuts[0].lo - 90.).abs() < JOIN);
        assert_eq!(slant_out.holds([35.5, 35.5, 12.]), Some(true));

        // 3. Loop 2 (`hair > 1e-6`, ±1 mm extension): a thin 0.4 mm wall at x in [49.2, 49.6]
        //    sits inside the -1.0 mm step from lo = 50.0, while hi = 100.0 is open.
        let hair_part = brep_hexahedra(&[
            box_corners([49.2, 0., 0.], [49.6, 100., 100.]),
            box_corners([0., 0., 0.], [1., 2., 2.]),
            box_corners([99., 98., 98.], [100., 100., 100.]),
        ]);
        let hair_solid = Solid::new(hair_part);
        let mut hair_checker = Checker::new(&hair_solid);
        hair_checker.hair = 0.005;
        let hair_block = Block {
            solids: vec![
                Prism {
                    adds: true,
                    axis: Axis::X,
                    lo: 49.2,
                    hi: 49.6,
                    outline: rect_loop(0., 100., 0., 100.),
                    voids: Vec::new(),
                    named: None,
                },
                Prism {
                    adds: true,
                    axis: Axis::X,
                    lo: 0.,
                    hi: 1.,
                    outline: rect_loop(0., 2., 0., 2.),
                    voids: Vec::new(),
                    named: None,
                },
                Prism {
                    adds: true,
                    axis: Axis::X,
                    lo: 99.,
                    hi: 100.,
                    outline: rect_loop(98., 100., 98., 100.),
                    voids: Vec::new(),
                    named: None,
                },
            ],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts: vec![Prism {
                adds: false,
                axis: Axis::X,
                lo: 50.,
                hi: 100.,
                outline: rect_loop(15., 19., 75., 79.),
                voids: Vec::new(),
                named: None,
            }],
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [0., 0., 0.],
            hi: [100., 100., 100.],
        };
        let mut hair_punched = hair_block.clone();
        hair_punched.cuts[0].lo = 49.;
        assert!(
            hair_checker.check(&hair_punched).is_ok(),
            "sparse Checker::check should miss the 0.4 mm wall inside the 1 mm hair step"
        );
        let hair_out = hair_checker.loosened(hair_block);
        // Loop 2 must NOT step lo from 50 -> 49 through the 0.4 mm wall, but DOES step hi 100 -> 101.
        assert!((hair_out.cuts[0].lo - 50.).abs() < JOIN);
        assert!((hair_out.cuts[0].hi - 101.).abs() < JOIN);
        assert_eq!(hair_out.holds([49.4, 17., 77.]), Some(true));
    }

    #[test]
    fn sideways_walls_and_cap_bosses_recover_perpendicular_extrude() {
        use quiddity::Part;
        use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Solid as BrepSolid};
        use quiddity::kernel::geom::{Curve, Frame, Surface};

        // 1. Hexagonal rod extruded along Y (y in [0, 30]): 4 slanted faces start in `rest`,
        //    while horizontal top/bottom walls (z = ±5) and end caps (y = 0, y = 30) start in `own`.
        let profile: [[f64; 2]; 6] = [
            [-3., -5.],
            [3., -5.],
            [6., 0.],
            [3., 5.],
            [-3., 5.],
            [-6., 0.],
        ];
        let mut verts: Vec<V3> = Vec::new();
        for y in [0., 30.] {
            for &[x, z] in &profile {
                verts.push([x, y, z]);
            }
        }
        let mut edges = Vec::new();
        let mut edge_map = HashMap::<(usize, usize), usize>::new();
        let mut get_edge = |a: usize, b: usize| -> (usize, bool) {
            if let Some(&id) = edge_map.get(&(a, b)) {
                return (id, true);
            }
            if let Some(&id) = edge_map.get(&(b, a)) {
                return (id, false);
            }
            let id = edges.len();
            let d = sub(verts[b], verts[a]);
            let l = norm(d);
            edges.push(Edge::new(
                Curve::Line {
                    origin: verts[a],
                    dir: scale(d, 1. / l),
                },
                verts[a],
                verts[b],
                (a, b),
                true,
                vec![
                    verts[a],
                    [
                        0.5 * (verts[a][0] + verts[b][0]),
                        0.5 * (verts[a][1] + verts[b][1]),
                        0.5 * (verts[a][2] + verts[b][2]),
                    ],
                    verts[b],
                ],
            ));
            edge_map.insert((a, b), id);
            (id, true)
        };
        let mut mk_poly_face = |ring: &[usize]| -> Face {
            let p0 = verts[ring[0]];
            let e1 = sub(verts[ring[1]], p0);
            let e2 = sub(verts[ring[ring.len() - 1]], p0);
            let x = scale(e1, 1. / norm(e1));
            let n = cross(e1, e2);
            let z = scale(n, 1. / norm(n));
            let y = cross(z, x);
            let loop_edges: Vec<(usize, bool)> = (0..ring.len())
                .map(|k| get_edge(ring[k], ring[(k + 1) % ring.len()]))
                .collect();
            Face::new(
                Surface::Plane {
                    frame: Frame::new(p0, x, y, z),
                },
                vec![BrepLoop::new(loop_edges)],
            )
        };
        let mut faces = Vec::new();
        // 6 outward-oriented side walls (0 = bottom z=-5, 1 = lower-right, 2 = upper-right,
        // 3 = top z=+5, 4 = upper-left, 5 = lower-left).
        for k in 0..6 {
            let kn = (k + 1) % 6;
            faces.push(mk_poly_face(&[k, 6 + k, 6 + kn, kn]));
        }
        // End caps: face 6 at y = 0 (outward -Y), face 7 at y = 30 (outward +Y).
        faces.push(mk_poly_face(&[0, 1, 2, 3, 4, 5]));
        faces.push(mk_poly_face(&[6, 11, 10, 9, 8, 7]));

        let n_faces = faces.len();
        let solid = Solid::new(Part::new(
            faces,
            edges,
            vec![BrepSolid::new((0..n_faces).collect())],
        ));

        // Along Z: faces 0, 3, 6, 7 are in `own`; slanted faces 1, 2, 4, 5 are in `rest`.
        let mut own: BTreeSet<usize> = [0, 3, 6, 7].into_iter().collect();
        let mut rims = BTreeMap::new();
        let mut rest: BTreeSet<usize> = [1, 2, 4, 5].into_iter().collect();
        let claimed = BTreeSet::new();

        assert!(sideways_walls(
            &solid,
            Axis::Z,
            &mut own,
            &mut rims,
            &mut rest,
            &claimed
        ));
        // Both horizontal hex flats (0, 3) and both end caps (6, 7) must move into `rest`.
        assert!(own.is_empty());
        assert_eq!(rest.len(), 8);

        // `cap_bosses` recovers the exact closed hexagonal Y-extrude [0..30] from `rest`.
        let bosses = cap_bosses(&solid, Axis::Y, &rest, &BTreeSet::new()).unwrap();
        assert_eq!(bosses.len(), 1);
        assert!(bosses[0].adds);
        assert_eq!(bosses[0].axis, Axis::Y);
        assert!((bosses[0].lo - 0.).abs() < JOIN);
        assert!((bosses[0].hi - 30.).abs() < JOIN);
        assert!((bosses[0].outline.area() - 90.).abs() < 1e-3);

        // 2. Negative case: Pass B must NOT move an end cap that touches a `claimed` neighbour.
        let mut own_c: BTreeSet<usize> = [6].into_iter().collect();
        let mut rims_c = BTreeMap::new();
        let mut rest_c: BTreeSet<usize> = [1, 2, 4].into_iter().collect();
        let claimed_c: BTreeSet<usize> = [5].into_iter().collect();
        assert!(!sideways_walls(
            &solid,
            Axis::Z,
            &mut own_c,
            &mut rims_c,
            &mut rest_c,
            &claimed_c
        ));
        assert!(own_c.contains(&6));

        // 3. Negative case: an isolated single-edge rim with no `rest` neighbour and no
        //    bracketed `own` wall must be rolled back (not left promoted in `rest`).
        let mut own_r: BTreeSet<usize> = [0, 3, 6, 7].into_iter().collect();
        let mut rims_r = BTreeMap::new();
        rims_r.insert(
            1,
            Rim {
                height: -5.,
                up: false,
                convex: true,
                round: false,
                along: 1.,
                across: 1.,
                wall: 0,
            },
        );
        let mut rest_r = BTreeSet::new();
        assert!(!sideways_walls(
            &solid,
            Axis::Z,
            &mut own_r,
            &mut rims_r,
            &mut rest_r,
            &BTreeSet::new()
        ));
        assert!(rims_r.contains_key(&1) && rest_r.is_empty());

        // 4. Negative case: a main-body cap at z=0 (outward +Z) with two vertical `rest` walls
        //    rising OUTWARD (z in [0, 10]) off it must NOT be moved to `rest`.
        let mut v_out = vec![
            [-10., 0., 0.],
            [10., 0., 0.],
            [10., 20., 0.],
            [-10., 20., 0.],
            [-10., 0., 10.],
            [10., 0., 10.],
            [10., 20., 10.],
            [-10., 20., 10.],
        ];
        let mut e_out = Vec::new();
        let mut em_out = HashMap::<(usize, usize), usize>::new();
        let mut ge_out = |a: usize, b: usize| -> (usize, bool) {
            if let Some(&id) = em_out.get(&(a, b)) {
                return (id, true);
            }
            if let Some(&id) = em_out.get(&(b, a)) {
                return (id, false);
            }
            let id = e_out.len();
            let d = sub(v_out[b], v_out[a]);
            let l = norm(d);
            e_out.push(Edge::new(
                Curve::Line {
                    origin: v_out[a],
                    dir: scale(d, 1. / l),
                },
                v_out[a],
                v_out[b],
                (a, b),
                true,
                vec![v_out[a], v_out[b]],
            ));
            em_out.insert((a, b), id);
            (id, true)
        };
        let mut mf_out = |ring: &[usize]| -> Face {
            let p0 = v_out[ring[0]];
            let e1 = sub(v_out[ring[1]], p0);
            let e2 = sub(v_out[ring[ring.len() - 1]], p0);
            let x = scale(e1, 1. / norm(e1));
            let n = cross(e1, e2);
            let z = scale(n, 1. / norm(n));
            let y = cross(z, x);
            let loop_edges: Vec<(usize, bool)> = (0..ring.len())
                .map(|k| ge_out(ring[k], ring[(k + 1) % ring.len()]))
                .collect();
            Face::new(
                Surface::Plane {
                    frame: Frame::new(p0, x, y, z),
                },
                vec![BrepLoop::new(loop_edges)],
            )
        };
        let f_out = vec![
            mf_out(&[0, 1, 2, 3]), // cap z=0 facing +Z (outward)
            mf_out(&[1, 5, 6, 2]), // wall x=10 rising outward z in [0..10]
            mf_out(&[0, 3, 7, 4]), // wall x=-10 rising outward z in [0..10]
        ];
        let _ = &mut v_out;
        let solid_out = Solid::new(Part::new(f_out, e_out, vec![BrepSolid::new(vec![0, 1, 2])]));
        let mut own_o: BTreeSet<usize> = [0].into_iter().collect();
        let mut rims_o = BTreeMap::new();
        let mut rest_o: BTreeSet<usize> = [1, 2].into_iter().collect();
        assert!(!sideways_walls(
            &solid_out,
            Axis::Z,
            &mut own_o,
            &mut rims_o,
            &mut rest_o,
            &BTreeSet::new()
        ));
        assert!(own_o.contains(&0));

        // 5. Hollow boss in `cap_bosses`: outer 20x20 square with an inner 10x10 bore along Y
        //    must emit BOTH the outer additive prism (+400) AND the inner subtractive bore (-100).
        let outer_sq = [[-10., -10.], [10., -10.], [10., 10.], [-10., 10.]];
        let inner_sq = [[-5., -5.], [5., -5.], [5., 5.], [-5., 5.]];
        let mut hv = Vec::new();
        for y in [0., 20.] {
            for &[x, z] in &outer_sq {
                hv.push([x, y, z]);
            }
        }
        for y in [0., 20.] {
            for &[x, z] in &inner_sq {
                hv.push([x, y, z]);
            }
        }
        let mut he = Vec::new();
        let mut hem = HashMap::<(usize, usize), usize>::new();
        let mut hge = |a: usize, b: usize| -> (usize, bool) {
            if let Some(&id) = hem.get(&(a, b)) {
                return (id, true);
            }
            if let Some(&id) = hem.get(&(b, a)) {
                return (id, false);
            }
            let id = he.len();
            let d = sub(hv[b], hv[a]);
            let l = norm(d);
            he.push(Edge::new(
                Curve::Line {
                    origin: hv[a],
                    dir: scale(d, 1. / l),
                },
                hv[a],
                hv[b],
                (a, b),
                true,
                vec![hv[a], hv[b]],
            ));
            hem.insert((a, b), id);
            (id, true)
        };
        let mut hmf = |rings: &[&[usize]]| -> Face {
            let r0 = rings[0];
            let p0 = hv[r0[0]];
            let e1 = sub(hv[r0[1]], p0);
            let e2 = sub(hv[r0[r0.len() - 1]], p0);
            let x = scale(e1, 1. / norm(e1));
            let n = cross(e1, e2);
            let z = scale(n, 1. / norm(n));
            let y = cross(z, x);
            let loops = rings
                .iter()
                .map(|ring| {
                    BrepLoop::new(
                        (0..ring.len())
                            .map(|k| hge(ring[k], ring[(k + 1) % ring.len()]))
                            .collect(),
                    )
                })
                .collect();
            Face::new(
                Surface::Plane {
                    frame: Frame::new(p0, x, y, z),
                },
                loops,
            )
        };
        let mut hf = Vec::new();
        // 4 outward outer walls (verts 0..4 at y=0, 4..8 at y=20).
        for k in 0..4 {
            let kn = (k + 1) % 4;
            hf.push(hmf(&[&[k, 4 + k, 4 + kn, kn]]));
        }
        // 4 inward-facing bore walls (verts 8..12 at y=0, 12..16 at y=20).
        for k in 0..4 {
            let kn = (k + 1) % 4;
            hf.push(hmf(&[&[8 + k, 8 + kn, 12 + kn, 12 + k]]));
        }
        // Annular end cap at y = 20 (outward +Y) with outer loop and inner bore loop.
        hf.push(hmf(&[&[4, 7, 6, 5], &[12, 13, 14, 15]]));
        let hn = hf.len();
        let h_solid = Solid::new(Part::new(hf, he, vec![BrepSolid::new((0..hn).collect())]));
        let h_group: BTreeSet<usize> = (0..hn).collect();
        let h_bosses = cap_bosses(&h_solid, Axis::Y, &h_group, &BTreeSet::new()).unwrap();
        assert_eq!(h_bosses.len(), 2);
        assert!(h_bosses[0].adds && (h_bosses[0].outline.area() - 400.).abs() < 1e-3);
        assert!(!h_bosses[1].adds && (h_bosses[1].outline.area() + 100.).abs() < 1e-3);
    }

    #[test]
    fn checker_rejects_phantom_material_outside_solid_bbox() {
        let cube = brep_hexahedra(&[[
            [0., 0., 0.],
            [10., 0., 0.],
            [10., 10., 0.],
            [0., 10., 0.],
            [0., 0., 10.],
            [10., 0., 10.],
            [10., 10., 10.],
            [0., 10., 10.],
        ]]);
        let solid = Solid::new(cube);
        let checker = Checker::new(&solid);
        // Loft matches [0, 10]^3 inside the box but extends a phantom nose out to x = 25,
        // cut only on x = [10, 15] so a floating piece stays at x = [15, 25] (> 1 mm outside).
        let phantom = Block {
            solids: Vec::new(),
            lofts: vec![Loft {
                axis: Axis::Z,
                lo: 0.,
                hi: 10.,
                bottom: vec![[0., 0.], [25., 0.], [25., 10.], [0., 10.]],
                top: vec![[0., 0.], [25., 0.], [25., 10.], [0., 10.]],
            }],
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts: vec![Prism {
                adds: false,
                axis: Axis::Z,
                lo: -1.,
                hi: 11.,
                outline: Loop {
                    pieces: vec![
                        Piece::line([10., -1.], [15., -1.]),
                        Piece::line([15., -1.], [15., 11.]),
                        Piece::line([15., 11.], [10., 11.]),
                        Piece::line([10., 11.], [10., -1.]),
                    ],
                },
                voids: Vec::new(),
                named: None,
            }],
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [0., 0., 0.],
            hi: [10., 10., 10.],
        };
        assert!(
            checker.check(&phantom).is_err(),
            "Checker::check must reject phantom additive material beyond solid.lo..hi + 1 mm"
        );
    }

    #[test]
    fn fold_hollow_and_drawn_handle_hollow_bosses_annular_cuts_and_nested_islands() {
        let sq = |half: f64| Loop {
            pieces: vec![
                Piece::line([-half, -half], [half, -half]),
                Piece::line([half, -half], [half, half]),
                Piece::line([half, half], [-half, half]),
                Piece::line([-half, half], [-half, -half]),
            ],
        };
        let mk = |adds: bool, lo: f64, hi: f64, half: f64| Prism {
            adds,
            axis: Axis::Z,
            lo,
            hi,
            outline: sq(half),
            voids: Vec::new(),
            named: None,
        };

        // 1. Hollow additive boss with shallower bore on curved base folds into one Prism with 1 void.
        let boss = vec![mk(true, 0., 20., 10.), mk(false, 3., 20., 5.)];
        let folded = fold_hollow(&boss).expect("hollow boss should fold");
        assert_eq!(folded.len(), 1);
        assert!(folded[0].adds);
        assert_eq!(folded[0].voids.len(), 1);
        assert!(!folded[0].is_bend());
        // Material already present inside the void (before = true) is preserved, while the
        // ring wall adds material (before = false -> true).
        assert!(drawn(&folded, [0., 0., 10.], true));
        assert!(!drawn(&folded, [0., 0., 10.], false));
        assert!(drawn(&folded, [8., 0., 10.], false));
        assert!(!folded[0].same(&boss[0]));

        // 2. Annular subtractive cut (outer cut + inner island) folds into one hollow cut
        //    that leaves existing material inside the island untouched.
        let groove = vec![mk(false, 10., 15., 10.), mk(true, 10., 15., 6.)];
        let folded_g = fold_hollow(&groove).expect("annular groove should fold");
        assert_eq!(folded_g.len(), 1);
        assert!(!folded_g[0].adds);
        assert_eq!(folded_g[0].voids.len(), 1);
        assert!(drawn(&folded_g, [0., 0., 12.], true));
        assert!(!drawn(&folded_g, [8., 0., 12.], true));

        // 3. Concentric 3-ring nesting (outer + bore + inner pin) must NOT fold and drop the pin.
        let rings3 = vec![
            mk(true, 0., 10., 12.),
            mk(false, 0., 10., 8.),
            mk(true, 0., 10., 3.),
        ];
        assert!(fold_hollow(&rings3).is_none());

        // 4. Duplicate inner bore slabs (split across an intersecting feature) deduplicate cleanly.
        let split_bore = vec![
            mk(true, 0., 20., 10.),
            mk(false, 0., 4., 5.),
            mk(false, 16., 20., 5.),
        ];
        let folded_s = fold_hollow(&split_bore).expect("split bore should fold");
        assert_eq!(folded_s.len(), 1);
        assert_eq!(folded_s[0].voids.len(), 1);

        // 5. Partial overlap / boundary-crossing inner loop must NOT fold into `voids`.
        let crossing = Loop {
            pieces: vec![
                Piece::line([5., -2.], [15., -2.]),
                Piece::line([15., -2.], [15., 2.]),
                Piece::line([15., 2.], [5., 2.]),
                Piece::line([5., 2.], [5., -2.]),
            ],
        };
        let cross_boss = vec![
            mk(true, 0., 10., 10.),
            Prism {
                adds: false,
                axis: Axis::Z,
                lo: 0.,
                hi: 10.,
                outline: crossing,
                voids: Vec::new(),
                named: None,
            },
        ];
        assert!(fold_hollow(&cross_boss).is_none());

        // 6. Reversed order (inner before outer) must NOT fold.
        let reversed = vec![mk(false, 0., 10., 5.), mk(true, 0., 10., 10.)];
        assert!(fold_hollow(&reversed).is_none());

        // 7. Coaxial different-size bores (counterbore + bore) must NOT merge nested voids.
        let cbore = vec![
            mk(true, 0., 20., 10.),
            mk(false, 16., 20., 7.),
            mk(false, 0., 20., 4.),
        ];
        assert!(fold_hollow(&cbore).is_none());

        // 8. `Prism::same` enforces 1-to-1 multiset equality on `voids`.
        let mut p_aa = mk(true, 0., 10., 10.);
        p_aa.voids = vec![sq(3.), sq(3.)];
        let mut p_ab = mk(true, 0., 10., 10.);
        p_ab.voids = vec![sq(3.), sq(4.)];
        assert!(!p_aa.same(&p_ab));
        assert!(!p_ab.same(&p_aa));

        // 9. `settle` accepts a hole on an annular end face and rejects one inside or grazing the void.
        let mut hollow_blk = Block {
            solids: folded.clone(),
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts: Vec::new(),
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [-10., -10., 0.],
            hi: [10., 10., 20.],
        };
        let mk_hole = |at: V3| Holes {
            mouth: Mouth::Open,
            into: [0., 0., -1.],
            at: vec![at],
            diameter: 2.,
            depth: Some(5.),
            counterbore: None,
            countersink: None,
            point: None,
        };
        let mut on_ring = mk_hole([7.5, 0., 20.]);
        settle(&mut on_ring, &hollow_blk);
        assert_eq!(on_ring.mouth, Mouth::End { of: 0, up: true });

        let mut in_void = mk_hole([0., 0., 20.]);
        settle(&mut in_void, &hollow_blk);
        assert_eq!(in_void.mouth, Mouth::Open);

        let mut grazing_void = mk_hole([5.2, 0., 20.]);
        settle(&mut grazing_void, &hollow_blk);
        assert_eq!(grazing_void.mouth, Mouth::Open);

        // 10. `has_tangent_edge_conflict` inspects `Prism::voids` rims (rounded-rect void).
        let void_rounded = Loop {
            pieces: vec![
                Piece::line([-2., -3.], [2., -3.]),
                Piece {
                    start: [2., -3.],
                    end: [3., -2.],
                    bow: Some(Bow {
                        centre: [2., -2.],
                        ccw: true,
                    }),
                    curve: 0,
                },
                Piece::line([3., -2.], [3., 2.]),
                Piece {
                    start: [3., 2.],
                    end: [2., 3.],
                    bow: Some(Bow {
                        centre: [2., 2.],
                        ccw: true,
                    }),
                    curve: 0,
                },
                Piece::line([2., 3.], [-2., 3.]),
                Piece {
                    start: [-2., 3.],
                    end: [-3., 2.],
                    bow: Some(Bow {
                        centre: [-2., 2.],
                        ccw: true,
                    }),
                    curve: 0,
                },
                Piece::line([-3., 2.], [-3., -2.]),
                Piece {
                    start: [-3., -2.],
                    end: [-2., -3.],
                    bow: Some(Bow {
                        centre: [-2., -2.],
                        ccw: true,
                    }),
                    curve: 0,
                },
            ],
        };
        hollow_blk.solids[0].voids = vec![void_rounded.clone()];
        let conflict_edges = vec![
            Edges {
                convex: true,
                round: true,
                along: 0.5,
                across: 0.5,
                runs: vec![Run {
                    axis: Axis::Z,
                    height: 20.,
                    up: true,
                    pieces: vec![void_rounded.pieces[0]],
                    rim_of: None,
                }],
            },
            Edges {
                convex: true,
                round: true,
                along: 1.0,
                across: 1.0,
                runs: vec![Run {
                    axis: Axis::Z,
                    height: 20.,
                    up: true,
                    pieces: vec![void_rounded.pieces[2]],
                    rim_of: None,
                }],
            },
        ];
        assert!(
            has_tangent_edge_conflict(&conflict_edges, hollow_blk.solids.iter()),
            "distinct edge sizes bridged by a G1 corner arc on a void rim must conflict"
        );

        // 7. Axially disjoint overlapping voids (e.g. lip + deck stacked on one outer outline)
        //    split the outer additive prism into one hollow prism per axial band.
        let stacked = vec![
            mk(true, -34., 0., 20.),
            mk(false, -34., -6., 18.),
            mk(false, -6., 0., 12.),
        ];
        let bands = fold_hollow(&stacked).expect("axially disjoint voids should split bands");
        assert_eq!(bands.len(), 2);
        assert!((bands[0].lo + 34.).abs() < 1e-9 && (bands[0].hi + 6.).abs() < 1e-9);
        assert_eq!(bands[0].voids.len(), 1);
        assert!((bands[1].lo + 6.).abs() < 1e-9 && bands[1].hi.abs() < 1e-9);
        assert_eq!(bands[1].voids.len(), 1);
        // Existing material inside the inner void (r < 12) is preserved across both bands.
        assert!(drawn(&bands, [0., 0., -3.], true));
        assert!(!drawn(&bands, [0., 0., -3.], false));
        assert!(drawn(&bands, [15., 0., -3.], false));
        assert!(!drawn(&bands, [15., 0., -20.], false));
        assert!(drawn(&bands, [19., 0., -20.], false));

        // 8. Pre-existing `outer.voids` overlapping a child prism must NOT produce overlapping
        //    voids in any split band.
        let mut pre_voided = mk(true, 0., 20., 20.);
        pre_voided.voids = vec![sq(10.)];
        assert!(fold_hollow(&[pre_voided, mk(false, 0., 10., 14.)]).is_none());
    }

    #[test]
    fn settle_marks_hole_covered_when_material_stands_above_prism_end() {
        let sq = |half: f64| Loop {
            pieces: vec![
                Piece::line([-half, -half], [half, -half]),
                Piece::line([half, -half], [half, half]),
                Piece::line([half, half], [-half, half]),
                Piece::line([-half, half], [-half, -half]),
            ],
        };
        // Lower plate at z = [0, 6] underneath an upper roof at z = [50, 58].
        let b = Block {
            solids: vec![
                Prism {
                    adds: true,
                    axis: Axis::Z,
                    lo: 0.,
                    hi: 6.,
                    outline: sq(30.),
                    voids: Vec::new(),
                    named: None,
                },
                Prism {
                    adds: true,
                    axis: Axis::Z,
                    lo: 50.,
                    hi: 58.,
                    outline: sq(30.),
                    voids: Vec::new(),
                    named: None,
                },
            ],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts: Vec::new(),
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [-30., -30., 0.],
            hi: [30., 30., 58.],
        };
        let mut h = Holes {
            mouth: Mouth::Open,
            into: [0., 0., -1.],
            at: vec![[0., 0., 6.]],
            diameter: 10.,
            depth: Some(-6.),
            counterbore: None,
            countersink: None,
            point: None,
        };
        settle(&mut h, &b);
        assert_eq!(
            h.mouth,
            Mouth::Covered,
            "a through-hole on a prism face underneath overhanging material must be Covered"
        );
        assert!(h.depth.is_some());

        // When countersink/point is present under an overhang, preserve `Mouth::End` with an
        // explicit depth rather than dropping countersink/point via `Mouth::Covered`.
        let mut h_cs = Holes {
            mouth: Mouth::Open,
            into: [0., 0., -1.],
            at: vec![[0., 0., 6.]],
            diameter: 10.,
            depth: Some(-6.),
            counterbore: None,
            countersink: Some([16., 90.]),
            point: None,
        };
        settle(&mut h_cs, &b);
        assert_eq!(h_cs.mouth, Mouth::End { of: 0, up: true });
        assert_eq!(h_cs.depth, Some(6.));
    }

    #[test]
    fn face_explained_by_prisms_snaps_curved_cylinder_centroid_onto_surface() {
        use quiddity::Part;
        use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Solid as BrepSolid};
        use quiddity::kernel::geom::{Curve, Frame, Surface};

        // Quarter-cylinder corner of a Y-axis rounded rect (`x in [-6, 6]`, `z in [98, 118]`,
        // `r = 2`, center at `(4, y, 100)`, `y in [-15, -11]`), tessellated coarsely so the
        // triangle centroid sags well over `5e-3` mm inside the analytical cylinder surface.
        let r = 2.0_f64;
        let p_a = [4., -15., 98.];
        let p_b = [6., -15., 100.];
        let p_c = [6., -11., 100.];
        let p_d = [4., -11., 98.];
        let e0 = Edge::new(
            Curve::Circle {
                frame: Frame::new([4., -15., 100.], [0., 0., -1.], [1., 0., 0.], [0., 1., 0.]),
                radius: r,
            },
            p_a,
            p_b,
            (0, 1),
            true,
            vec![
                p_a,
                [4. + r * 0.5_f64.sqrt(), -15., 100. - r * 0.5_f64.sqrt()],
                p_b,
            ],
        );
        let e1 = Edge::new(
            Curve::Line {
                origin: p_b,
                dir: [0., 1., 0.],
            },
            p_b,
            p_c,
            (1, 2),
            true,
            vec![p_b, [6., -13., 100.], p_c],
        );
        let e2 = Edge::new(
            Curve::Circle {
                frame: Frame::new([4., -11., 100.], [0., 0., -1.], [1., 0., 0.], [0., 1., 0.]),
                radius: r,
            },
            p_c,
            p_d,
            (2, 3),
            true,
            vec![
                p_c,
                [4. + r * 0.5_f64.sqrt(), -11., 100. - r * 0.5_f64.sqrt()],
                p_d,
            ],
        );
        let e3 = Edge::new(
            Curve::Line {
                origin: p_d,
                dir: [0., -1., 0.],
            },
            p_d,
            p_a,
            (3, 0),
            true,
            vec![p_d, [4., -13., 98.], p_a],
        );
        let face = Face::new(
            Surface::Cylinder {
                frame: Frame::new([4., -15., 100.], [0., 0., -1.], [1., 0., 0.], [0., 1., 0.]),
                radius: r,
            },
            vec![BrepLoop::new(vec![
                (0, true),
                (1, true),
                (2, true),
                (3, true),
            ])],
        );
        let solid = Solid::new(Part::new(
            vec![face],
            vec![e0, e1, e2, e3],
            vec![BrepSolid::new(vec![0])],
        ));
        let seg = |start, end| Piece {
            start,
            end,
            bow: None,
            curve: 0,
        };
        let arc = |start, end, centre| Piece {
            start,
            end,
            bow: Some(Bow { centre, ccw: true }),
            curve: 0,
        };
        let outline = Loop {
            pieces: vec![
                seg([-4., 98.], [4., 98.]),
                arc([4., 98.], [6., 100.], [4., 100.]),
                seg([6., 100.], [6., 116.]),
                arc([6., 116.], [4., 118.], [4., 116.]),
                seg([4., 118.], [-4., 118.]),
                arc([-4., 118.], [-6., 116.], [-4., 116.]),
                seg([-6., 116.], [-6., 100.]),
                arc([-6., 100.], [-4., 98.], [-4., 100.]),
            ],
        };
        let matching = Prism {
            adds: true,
            axis: Axis::Y,
            lo: -15.,
            hi: -11.,
            outline: outline.clone(),
            voids: Vec::new(),
            named: None,
        };
        assert!(face_explained_by_prisms(&solid, 0, &[matching]));

        let wrong_span = Prism {
            adds: true,
            axis: Axis::Y,
            lo: -15.,
            hi: -13.,
            outline,
            voids: Vec::new(),
            named: None,
        };
        assert!(!face_explained_by_prisms(&solid, 0, &[wrong_span]));
    }

    #[test]
    fn sideways_walls_pass_b_moves_single_cylinder_end_cap() {
        use quiddity::Part;
        use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Solid as BrepSolid};
        use quiddity::kernel::geom::{Curve, Frame, Surface};

        // Vertical Z-cylinder (`r = 5`, `z in [0, 10]`) as a single curved face (face 0, in `rest`
        // when planning along Y) capped at `z = 10` by a planar disc (face 1, in `own`).
        let r = 5.0_f64;
        let top_a = [r, 0., 10.];
        let top_b = [-r, 0., 10.];
        let bot_a = [r, 0., 0.];
        let bot_b = [-r, 0., 0.];
        let z_top = Frame::new([0., 0., 10.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
        let z_bot = Frame::new([0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
        let edges = vec![
            Edge::new(
                Curve::Circle {
                    frame: z_top,
                    radius: r,
                },
                top_a,
                top_b,
                (0, 1),
                true,
                vec![top_a, [0., r, 10.], top_b],
            ),
            Edge::new(
                Curve::Circle {
                    frame: z_top,
                    radius: r,
                },
                top_b,
                top_a,
                (1, 0),
                true,
                vec![top_b, [0., -r, 10.], top_a],
            ),
            Edge::new(
                Curve::Circle {
                    frame: z_bot,
                    radius: r,
                },
                bot_a,
                bot_b,
                (2, 3),
                true,
                vec![bot_a, [0., r, 0.], bot_b],
            ),
            Edge::new(
                Curve::Circle {
                    frame: z_bot,
                    radius: r,
                },
                bot_b,
                bot_a,
                (3, 2),
                true,
                vec![bot_b, [0., -r, 0.], bot_a],
            ),
        ];
        // Add a square inner loop on `cap` bordering a planar `own` face (face 2) so plain
        // `sideways()` would NOT move `cap` — proving Pass B uniquely moves a single-cylinder cap.
        let mut edges_inner = edges;
        let sq_pts = [
            [-1., -1., 10.],
            [1., -1., 10.],
            [1., 1., 10.],
            [-1., 1., 10.],
        ];
        let sq_base = edges_inner.len();
        for k in 0..4 {
            let a = sq_pts[k];
            let b = sq_pts[(k + 1) % 4];
            let d = sub(b, a);
            let l = norm(d);
            edges_inner.push(Edge::new(
                Curve::Line {
                    origin: a,
                    dir: scale(d, 1. / l),
                },
                a,
                b,
                (10 + k, 10 + (k + 1) % 4),
                true,
                vec![a, [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]), 10.], b],
            ));
        }
        // Extra vertical edges for face 2 (`x = -1`, `z in [10, 12]`, `y in [-1, 1]`).
        let v_a = [-1., -1., 12.];
        let v_b = [-1., 1., 12.];
        let e_up1 = edges_inner.len();
        edges_inner.push(Edge::new(
            Curve::Line {
                origin: sq_pts[0],
                dir: [0., 0., 1.],
            },
            sq_pts[0],
            v_a,
            (10, 20),
            true,
            vec![sq_pts[0], [-1., -1., 11.], v_a],
        ));
        let e_top = edges_inner.len();
        edges_inner.push(Edge::new(
            Curve::Line {
                origin: v_a,
                dir: [0., 1., 0.],
            },
            v_a,
            v_b,
            (20, 21),
            true,
            vec![v_a, [-1., 0., 12.], v_b],
        ));
        let e_dn = edges_inner.len();
        edges_inner.push(Edge::new(
            Curve::Line {
                origin: v_b,
                dir: [0., 0., -1.],
            },
            v_b,
            sq_pts[3],
            (21, 13),
            true,
            vec![v_b, [-1., 1., 11.], sq_pts[3]],
        ));
        let cyl = Face::new(
            Surface::Cylinder {
                frame: z_bot,
                radius: r,
            },
            vec![
                BrepLoop::new(vec![(2, true), (3, true)]),
                BrepLoop::new(vec![(0, false), (1, false)]),
            ],
        );
        let cap = Face::new(
            Surface::Plane { frame: z_top },
            vec![
                BrepLoop::new(vec![(0, true), (1, true)]),
                BrepLoop::new(vec![
                    (sq_base, false),
                    (sq_base + 3, false),
                    (sq_base + 2, false),
                    (sq_base + 1, false),
                ]),
            ],
        );
        let inner_wall = Face::new(
            Surface::Plane {
                frame: Frame::new(sq_pts[0], [0., 1., 0.], [0., 0., 1.], [-1., 0., 0.]),
            },
            vec![BrepLoop::new(vec![
                (sq_base + 3, true),
                (e_up1, true),
                (e_top, true),
                (e_dn, true),
            ])],
        );
        let solid = Solid::new(Part::new(
            vec![cyl, cap, inner_wall],
            edges_inner,
            vec![BrepSolid::new(vec![0, 1, 2])],
        ));
        // Plain `sideways()` must NOT move `cap` because it touches `own` face 2.
        let mut own_s = BTreeSet::from([1, 2]);
        let mut rest_s = BTreeSet::from([0]);
        let mut rims_s = BTreeMap::new();
        sideways(
            &solid,
            Axis::Y,
            &mut own_s,
            &mut rims_s,
            &mut rest_s,
            &BTreeSet::new(),
        );
        assert!(own_s.contains(&1));

        // `sideways_walls` Pass B moves `cap` because its outer loop is a single inward cylinder.
        let mut own = BTreeSet::from([1, 2]);
        let mut rest = BTreeSet::from([0]);
        let mut rims = BTreeMap::new();
        let moved = sideways_walls(
            &solid,
            Axis::Y,
            &mut own,
            &mut rims,
            &mut rest,
            &BTreeSet::new(),
        );
        assert!(moved);
        assert!(!own.contains(&1));
        assert!(rest.contains(&1));

        // Negative test: an outward-extending cylinder (`z in [10, 20]`, `!terminates_inward`)
        // must NOT move `cap` (a recessed step/floor rather than a boss end cap).
        let z_hi = Frame::new([0., 0., 20.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
        let out_edges = vec![
            Edge::new(
                Curve::Circle {
                    frame: z_top,
                    radius: r,
                },
                top_a,
                top_b,
                (0, 1),
                true,
                vec![top_a, [0., r, 10.], top_b],
            ),
            Edge::new(
                Curve::Circle {
                    frame: z_top,
                    radius: r,
                },
                top_b,
                top_a,
                (1, 0),
                true,
                vec![top_b, [0., -r, 10.], top_a],
            ),
            Edge::new(
                Curve::Circle {
                    frame: z_hi,
                    radius: r,
                },
                [r, 0., 20.],
                [-r, 0., 20.],
                (2, 3),
                true,
                vec![[r, 0., 20.], [0., r, 20.], [-r, 0., 20.]],
            ),
            Edge::new(
                Curve::Circle {
                    frame: z_hi,
                    radius: r,
                },
                [-r, 0., 20.],
                [r, 0., 20.],
                (3, 2),
                true,
                vec![[-r, 0., 20.], [0., -r, 20.], [r, 0., 20.]],
            ),
        ];
        let out_cyl = Face::new(
            Surface::Cylinder {
                frame: z_top,
                radius: r,
            },
            vec![
                BrepLoop::new(vec![(0, true), (1, true)]),
                BrepLoop::new(vec![(2, false), (3, false)]),
            ],
        );
        let floor_cap = Face::new(
            Surface::Plane { frame: z_top },
            vec![BrepLoop::new(vec![(0, true), (1, true)])],
        );
        let solid_out = Solid::new(Part::new(
            vec![out_cyl, floor_cap],
            out_edges,
            vec![BrepSolid::new(vec![0, 1])],
        ));
        let mut own_o = BTreeSet::from([1]);
        let mut rest_o = BTreeSet::from([0]);
        let mut rims_o = BTreeMap::new();
        assert!(!sideways_walls(
            &solid_out,
            Axis::Y,
            &mut own_o,
            &mut rims_o,
            &mut rest_o,
            &BTreeSet::new(),
        ));
        assert!(own_o.contains(&1));
    }

    #[test]
    fn wrong_opening_catches_phantom_protrusion_and_try_extend_boss_guards_cuts() {
        // Build a real 20x20x10 solid box `[0..20, 0..20, 0..10]` so `Checker` classifies exact
        // inside/outside points.
        let part = brep_hexahedra(&[[
            [0., 0., 0.],
            [20., 0., 0.],
            [20., 20., 0.],
            [0., 20., 0.],
            [0., 0., 10.],
            [20., 0., 10.],
            [20., 20., 10.],
            [0., 20., 10.],
        ]]);
        let solid = Solid::new(part);
        let checker = Checker::new(&solid);
        let base = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 10.,
            outline: rect_loop(0., 20., 0., 20.),
            voids: Vec::new(),
            named: None,
        };
        let make_block = |cuts: Vec<Prism>| Block {
            solids: vec![base.clone()],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts,
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [0., 0., 0.],
            hi: [20., 20., 10.],
        };

        // Candidate A (clean buried boss) vs Candidate B (protrudes out to z = 14).
        let clean_boss = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 5.,
            hi: 10.,
            outline: rect_loop(6., 14., 6., 14.),
            voids: Vec::new(),
            named: None,
        };
        let phantom_boss = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 5.,
            hi: 14.,
            outline: rect_loop(6., 14., 6., 14.),
            voids: Vec::new(),
            named: None,
        };
        let b_clean = make_block(vec![clean_boss.clone()]);
        let b_phantom = make_block(vec![phantom_boss.clone()]);
        assert_eq!(
            checker.wrong_opening(&b_clean, std::slice::from_ref(&clean_boss), 100),
            0
        );
        // `wrong_opening` detects the protrusion above z = 10 and honors early-exit `limit = 0`.
        assert!(checker.wrong_opening(&b_phantom, std::slice::from_ref(&phantom_boss), 100) > 0);
        assert_eq!(checker.wrong_opening(&b_phantom, &[phantom_boss], 0), 1);

        // `try_extend_boss` extends `clean_boss.lo` from 5 -> 4 (buried inside the 0..10 box),
        // even when a coaxial hole exists in `block.holes`, because buriedness checks pre-`cuts[i]`.
        let mut b_ext = make_block(vec![clean_boss.clone()]);
        assert!(checker.try_extend_boss(&mut b_ext, 0, false, 1.0));
        assert!((b_ext.cuts[0].lo - 4.0).abs() < JOIN);

        // Extending `hi` from 10 -> 11 pokes outside the box and MUST be rejected.
        assert!(!checker.try_extend_boss(&mut b_ext, 0, true, 1.0));
        assert!((b_ext.cuts[0].hi - 10.0).abs() < JOIN);

        // If an earlier subtractive cut removes `z in [3, 5]`, `try_extend_boss` MUST NOT extend
        // `lo` from 5 -> 4 into that earlier cut (pre-`cuts[i]` is empty there).
        let earlier_cut = Prism {
            adds: false,
            axis: Axis::Z,
            lo: 3.,
            hi: 5.,
            outline: rect_loop(8., 12., 8., 12.),
            voids: Vec::new(),
            named: None,
        };
        let mut b_cut = make_block(vec![earlier_cut, clean_boss]);
        assert!(!checker.try_extend_boss(&mut b_cut, 1, false, 1.0));
        assert!((b_cut.cuts[1].lo - 5.0).abs() < JOIN);
    }

    #[test]
    fn trimmed_convex_edge_ignores_point_on_air_side() {
        // Straight convex chamfer along y = 10 with material on the left (y > 10)
        // and air on the right (y < 10), such as a bar wall facing a nearby protruding arm.
        let line_edges = vec![Edges {
            convex: true,
            round: false,
            along: 0.5,
            across: 0.5,
            runs: vec![Run {
                axis: Axis::Z,
                height: 6.,
                up: true,
                pieces: vec![Piece::line([0., 10.], [10., 10.])],
                rim_of: None,
            }],
        }];
        // Point on the material side (y = 10.2) within reach -> chamfered away.
        assert_eq!(
            trimmed(&line_edges, [5., 10.2, 5.99], true, |_| true),
            Some(false)
        );
        // Point on the air side (y = 9.7, e.g. on an adjacent solid arm across a 0.3 mm gap)
        // must NOT be chamfered away by the opposing wall's convex edge.
        assert_eq!(
            trimmed(&line_edges, [5., 9.7, 5.99], true, |_| true),
            Some(true)
        );

        // Convex CCW arc of radius 10 centred at [0, 0] (material inside r < 10, air r > 10).
        let arc_edges = vec![Edges {
            convex: true,
            round: false,
            along: 1.,
            across: 1.,
            runs: vec![Run {
                axis: Axis::Z,
                height: 6.,
                up: true,
                pieces: vec![Piece {
                    start: [10., 0.],
                    end: [0., 10.],
                    bow: Some(Bow {
                        centre: [0., 0.],
                        ccw: true,
                    }),
                    curve: 0,
                }],
                rim_of: None,
            }],
        }];
        // Inside the arc (r = 9.6) within reach -> chamfered away.
        let inner = 9.6 / std::f64::consts::SQRT_2;
        assert_eq!(
            trimmed(&arc_edges, [inner, inner, 5.99], true, |_| true),
            Some(false)
        );
        // Outside the arc (r = 10.4, on the air side) -> untouched.
        let outer = 10.4 / std::f64::consts::SQRT_2;
        assert_eq!(
            trimmed(&arc_edges, [outer, outer, 5.99], true, |_| true),
            Some(true)
        );
    }

    #[test]
    fn trimmed_convex_cw_hole_arc_ignores_point_inside_bore() {
        // CW hole arc of radius 10 centred at [0, 0] (material outside r > 10, air inside r < 10).
        let hole_edges = vec![Edges {
            convex: true,
            round: false,
            along: 1.,
            across: 1.,
            runs: vec![Run {
                axis: Axis::Z,
                height: 6.,
                up: true,
                pieces: vec![Piece {
                    start: [0., 10.],
                    end: [10., 0.],
                    bow: Some(Bow {
                        centre: [0., 0.],
                        ccw: false,
                    }),
                    curve: 0,
                }],
                rim_of: None,
            }],
        }];
        // Outside the hole (r = 10.4, material side) -> chamfered away.
        let outer = 10.4 / std::f64::consts::SQRT_2;
        assert_eq!(
            trimmed(&hole_edges, [outer, outer, 5.99], true, |_| true),
            Some(false)
        );
        // Inside the hole (r = 9.6, air side, e.g. a coaxial pin) -> untouched.
        let inner = 9.6 / std::f64::consts::SQRT_2;
        assert_eq!(
            trimmed(&hole_edges, [inner, inner, 5.99], true, |_| true),
            Some(true)
        );
    }

    #[test]
    fn rim_piercers_moves_piercing_boss_and_protects_rim_walls_and_base_caps() {
        use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Part, Solid as BrepSolid};
        use quiddity::kernel::geom::{Curve, Frame, Surface, cross, norm, scale, sub, unit};

        let mut edges: Vec<Edge> = Vec::new();
        let mut faces: Vec<Face> = Vec::new();
        let mut push_edge = |a: V3, b: V3| {
            let id = edges.len();
            let d = sub(b, a);
            let l = norm(d).max(1e-9);
            edges.push(Edge::new(
                Curve::Line {
                    origin: a,
                    dir: scale(d, 1. / l),
                },
                a,
                b,
                (id * 2, id * 2 + 1),
                true,
                vec![a, b],
            ));
            id
        };
        let plane_face = |origin: V3, normal: V3, es: Vec<(usize, bool)>| {
            let u = unit(normal).unwrap();
            let raw_x = if u[0].abs() < 0.9 {
                [0., -u[2], u[1]]
            } else {
                [-u[2], 0., u[0]]
            };
            let x = unit(raw_x).unwrap();
            let y = cross(u, x);
            Face::new(
                Surface::Plane {
                    frame: Frame::new(origin, x, y, u),
                },
                vec![BrepLoop::new(es)],
            )
        };
        // Synthetic topology along Axis::Z:
        // f0: base wall (rim_wall, z in [0, 5]), f1: top chamfer rim (z in [5, 6], up=true)
        // f2: base top cap (z = 6), f3: base bottom cap (z = 0)
        // f4: piercing boss side wall (z in [2, 5.5], touches rim f1 -> seed)
        // f5: piercing boss top cap (z = 5.5, touches f4)
        // f6: piercing boss front wall (z in [2, 5.5], touches f4 & f5)
        // f7: full-height un-rimmed base side wall (z in [0, 6], touches rim f1 & f4)
        //     must NOT be absorbed by Pass 1 because it reaches rw_lo = 0!
        let e_f0_f1 = push_edge([0., 0., 5.], [10., 0., 5.]);
        let e_f0_f3 = push_edge([0., 0., 0.], [10., 0., 0.]);
        let e_f1_f2 = push_edge([0., 1., 6.], [10., 1., 6.]);
        let e_f1_f4 = push_edge([4., 0., 5.], [4., 0.5, 5.5]);
        let e_f4_f5 = push_edge([4., -2., 5.5], [4., 0.5, 5.5]);
        let e_f4_f6 = push_edge([4., -2., 2.], [4., -2., 5.5]);
        let e_f5_f6 = push_edge([4., -2., 5.5], [6., -2., 5.5]);
        let e_f1_f7 = push_edge([0., 0., 5.], [0., 1., 6.]);
        let e_f4_f7 = push_edge([0., 0., 2.], [0., 0., 5.5]);
        let e_f7_bot = push_edge([0., 0., 0.], [0., 1., 0.]);

        faces.push(plane_face(
            [0., 0., 0.],
            [0., -1., 0.],
            vec![(e_f0_f3, true), (e_f0_f1, false)],
        )); // f0
        faces.push(plane_face(
            [0., 0., 5.],
            [0., -1., 1.],
            vec![
                (e_f0_f1, true),
                (e_f1_f2, false),
                (e_f1_f4, true),
                (e_f1_f7, true),
            ],
        )); // f1
        faces.push(plane_face(
            [0., 1., 6.],
            [0., 0., 1.],
            vec![(e_f1_f2, true)],
        )); // f2
        faces.push(plane_face(
            [0., 0., 0.],
            [0., 0., -1.],
            vec![(e_f0_f3, true), (e_f7_bot, true)],
        )); // f3
        faces.push(plane_face(
            [4., 0., 2.],
            [-1., 0., 0.],
            vec![
                (e_f1_f4, true),
                (e_f4_f5, true),
                (e_f4_f6, true),
                (e_f4_f7, true),
            ],
        )); // f4
        faces.push(plane_face(
            [4., 0., 5.5],
            [0., 0., 1.],
            vec![(e_f4_f5, true), (e_f5_f6, true)],
        )); // f5
        faces.push(plane_face(
            [4., -2., 2.],
            [0., -1., 0.],
            vec![(e_f4_f6, true), (e_f5_f6, true)],
        )); // f6
        faces.push(plane_face(
            [0., 0., 0.],
            [-1., 0., 0.],
            vec![(e_f1_f7, true), (e_f4_f7, true), (e_f7_bot, true)],
        )); // f7

        let solid = Solid::new(Part::new(
            faces,
            edges,
            vec![BrepSolid::new((0..8).collect())],
        ));
        let mut own: BTreeSet<usize> = [0, 2, 3, 4, 5, 6, 7].into_iter().collect();
        let mut rims = BTreeMap::new();
        rims.insert(
            1,
            Rim {
                wall: 0,
                height: 6.0,
                up: true,
                convex: true,
                round: false,
                along: 1.0,
                across: 1.0,
            },
        );
        let mut rest = BTreeSet::new();
        assert!(rim_piercers(&solid, Axis::Z, &mut own, &rims, &mut rest));
        assert_eq!(rest, BTreeSet::from([4, 5, 6]));
        assert_eq!(own, BTreeSet::from([0, 2, 3, 7]));
    }

    #[test]
    fn loosened_snaps_buried_cut_and_boss_ends_to_clean_integers() {
        // 1. Cut snapping: a 20x20x10 box `[0..20, 0..20, 0..10]` with a through-cut slot
        // `[8..12, 8..12]` starting slightly off-integer at `lo = 0.00002`, `hi = 10.4`
        // (and a thin sibling box at z in [-1.2..-0.8] for fallback testing).
        let rect_loop = |x0: f64, x1: f64, y0: f64, y1: f64| Loop {
            pieces: vec![
                Piece::line([x0, y0], [x1, y0]),
                Piece::line([x1, y0], [x1, y1]),
                Piece::line([x1, y1], [x0, y1]),
                Piece::line([x0, y1], [x0, y0]),
            ],
        };
        let box_part = brep_hexahedra(&[[
            [0., 0., 0.],
            [20., 0., 0.],
            [20., 20., 0.],
            [0., 20., 0.],
            [0., 0., 10.],
            [20., 0., 10.],
            [20., 20., 10.],
            [0., 20., 10.],
        ]]);
        let solid = Solid::new(box_part);
        let mut checker = Checker::new(&solid);
        checker.hair = 1e-4; // enable cut loosening on planar box
        let base = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 10.,
            outline: rect_loop(0., 20., 0., 20.),
            voids: Vec::new(),
            named: None,
        };
        let make_block = |cuts: Vec<Prism>| Block {
            solids: vec![base.clone()],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts,
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [0., 0., 0.],
            hi: [20., 20., 10.],
        };
        // Non-integer cut outside the box (`x in [22..26], z in [-0.4..10.5]`) snaps cleanly to
        // integers `lo = -1.0` (from `-0.4`, delta -0.6) and `hi = 11.0` (from `10.5`, delta +0.5).
        let free_cut = Prism {
            adds: false,
            axis: Axis::Z,
            lo: -0.4,
            hi: 10.5,
            outline: rect_loop(22., 26., 8., 12.),
            voids: Vec::new(),
            named: None,
        };
        let loosened = checker.loosened(make_block(vec![free_cut]));
        assert!((loosened.cuts[0].lo - (-1.0)).abs() < 1e-9);
        assert!((loosened.cuts[0].hi - 11.0).abs() < 1e-9);

        // Cut at `lo = 10.4` above the box (z in [0..10]): integer snap `(10.4 - 0.5).floor() = 9.0`
        // would cut into the box [0..10], so it must NOT snap to 9.0 (falls back cleanly, and
        // `plain = 9.4` also hits the box, leaving `lo = 10.4` intact while `hi = 15.4` snaps to `16.0`).
        let above_cut = Prism {
            adds: false,
            axis: Axis::Z,
            lo: 10.4,
            hi: 15.4,
            outline: rect_loop(8., 12., 8., 12.),
            voids: Vec::new(),
            named: None,
        };
        let above_out = checker.loosened(make_block(vec![above_cut]));
        assert!((above_out.cuts[0].lo - 10.4).abs() < 1e-9);
        assert!((above_out.cuts[0].hi - 16.0).abs() < 1e-9);

        // 2. Boss snapping on a curved-surface solid: buried `lo = 5.4` inside `[0..10]` snaps
        // cleanly to `lo = 4.0` (step 1.4 <= 0.5 * deep) when `deep = 4.6`, and falls back to
        // small step when `deep = 0.8` (`0.5 * deep = 0.4 < snap_step`).
        use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Part, Solid as BrepSolid};
        use quiddity::kernel::geom::{Curve, Frame, Surface};
        // Clone the 20x20x10 box and attach a tiny non-planar face outside `[8..12]` so
        // `has_curved_surface` is true while `lo = 5.4` has no planar cap.
        let mut curved_part = brep_hexahedra(&[[
            [0., 0., 0.],
            [20., 0., 0.],
            [20., 20., 0.],
            [0., 20., 0.],
            [0., 0., 10.],
            [20., 0., 10.],
            [20., 20., 10.],
            [0., 20., 10.],
        ]]);
        let e_dummy = curved_part.edges.len();
        let cf = Frame::new([0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
        curved_part.edges.push(Edge::new(
            Curve::Line {
                origin: [0., 0., 0.],
                dir: [0., 0., 1.],
            },
            [0., 0., 0.],
            [0., 0., 1.],
            (0, 1),
            true,
            vec![[0., 0., 0.], [0., 0., 1.]],
        ));
        curved_part.faces.push(Face::new(
            Surface::Cylinder {
                frame: cf,
                radius: 0.1,
            },
            vec![BrepLoop::new(vec![(e_dummy, true)])],
        ));
        let curved_solid = Solid::new(Part::new(
            curved_part.faces,
            curved_part.edges,
            vec![BrepSolid::new(vec![0, 1, 2, 3, 4, 5])],
        ));
        let curved_checker = Checker::new(&curved_solid);

        let tall_boss = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 5.4,
            hi: 10.0,
            outline: rect_loop(8., 12., 8., 12.),
            voids: Vec::new(),
            named: None,
        };
        let out_tall = curved_checker.loosened(make_block(vec![tall_boss]));
        assert!((out_tall.cuts[0].lo - 4.0).abs() < 1e-9);

        let thin_boss = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 9.2,
            hi: 10.0,
            outline: rect_loop(8., 12., 8., 12.),
            voids: Vec::new(),
            named: None,
        };
        let out_thin = curved_checker.loosened(make_block(vec![thin_boss]));
        // `deep = 0.8`, `0.5 * deep = 0.4 < snap_step = 1.2` -> falls back to `0.4` (`lo = 8.8`).
        assert!((out_thin.cuts[0].lo - 8.8).abs() < 1e-9);
    }

    #[test]
    fn factor_slabs_extracts_additive_tabs_subtractive_notches_and_respects_guards() {
        // 1. L-shaped 6-edge base outline (complexity 6) vs 10-edge tabbed superset (complexity 10):
        // additive factoring extracts the single rectangular tab `[10..14, 0..-3]` cleanly.
        let core = Loop {
            pieces: vec![
                Piece::line([0., 0.], [20., 0.]),
                Piece::line([20., 0.], [20., 10.]),
                Piece::line([20., 10.], [10., 10.]),
                Piece::line([10., 10.], [10., 20.]),
                Piece::line([10., 20.], [0., 20.]),
                Piece::line([0., 20.], [0., 0.]),
            ],
        };
        let tabbed = Loop {
            pieces: vec![
                Piece::line([0., 0.], [10., 0.]),
                Piece::line([10., 0.], [10., -3.]),
                Piece::line([10., -3.], [14., -3.]),
                Piece::line([14., -3.], [14., 0.]),
                Piece::line([14., 0.], [20., 0.]),
                Piece::line([20., 0.], [20., 10.]),
                Piece::line([20., 10.], [10., 10.]),
                Piece::line([10., 10.], [10., 20.]),
                Piece::line([10., 20.], [0., 20.]),
                Piece::line([0., 20.], [0., 0.]),
            ],
        };
        assert!(loop_contained_in(&core, &tabbed));
        let tabs = extract_additive_protrusions(&tabbed, &core).expect("additive tab");
        assert_eq!(tabs.len(), 1);
        assert!(matches!(
            tabs[0].named(),
            Some(Named::Rect { width, height, .. })
                if (width - 4.).abs() < JOIN && (height - 3.).abs() < JOIN
        ));

        // 2. Same 6-edge core vs 10-edge notched subset (indent `[10..14, 0..3]`):
        // subtractive factoring extracts the single rectangular notch `[10..14, 0..3]` cleanly.
        let notched = Loop {
            pieces: vec![
                Piece::line([0., 0.], [10., 0.]),
                Piece::line([10., 0.], [10., 3.]),
                Piece::line([10., 3.], [14., 3.]),
                Piece::line([14., 3.], [14., 0.]),
                Piece::line([14., 0.], [20., 0.]),
                Piece::line([20., 0.], [20., 10.]),
                Piece::line([20., 10.], [10., 10.]),
                Piece::line([10., 10.], [10., 20.]),
                Piece::line([10., 20.], [0., 20.]),
                Piece::line([0., 20.], [0., 0.]),
            ],
        };
        assert!(loop_contained_in(&notched, &core));
        let notches = extract_subtractive_notches(&notched, &core).expect("subtractive notch");
        assert_eq!(notches.len(), 1);
        assert!(matches!(
            notches[0].named(),
            Some(Named::Rect { width, height, .. })
                if (width - 4.).abs() < JOIN && (height - 3.).abs() < JOIN
        ));

        // 3. `try_apply_additive_factor` with `drop_idx == 0` promotes `keep_idx` into slot 0
        // and remaps solid `rim_of` + cut `Mouth::Floor` indices cleanly.
        let mk = |l: Loop, lo: f64, hi: f64| Prism {
            adds: true,
            axis: Axis::Z,
            lo,
            hi,
            named: l.named(),
            outline: l,
            voids: Vec::new(),
        };
        let tab_prism = mk(tabs[0].clone(), 0., 5.);
        let cut_prism = Prism {
            adds: false,
            axis: Axis::Z,
            lo: 8.,
            hi: 10.,
            outline: box_prism(Axis::Z, 8., 10., 4.).outline,
            voids: Vec::new(),
            named: box_prism(Axis::Z, 8., 10., 4.).named,
        };
        let b = Block {
            solids: vec![mk(tabbed.clone(), 0., 5.), mk(core.clone(), 5., 10.)],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: vec![Edges {
                round: true,
                convex: true,
                across: 0.5,
                along: 0.5,
                runs: vec![Run {
                    axis: Axis::Z,
                    height: 10.,
                    up: true,
                    pieces: vec![Piece::line([0., 0.], [20., 0.])],
                    rim_of: Some(1), // stationary top end of `core`
                }],
            }],
            cuts: vec![cut_prism],
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: vec![Holes {
                mouth: Mouth::Floor { of: 2 }, // points to `cuts[0]`
                into: [0., 0., -1.],
                at: vec![[2., 2., 8.]],
                diameter: 2.,
                depth: None,
                counterbore: None,
                countersink: None,
                point: None,
            }],
            lo: [0., -3., 0.],
            hi: [20., 20., 10.],
        };
        assert!(!solid_protected_for_drop(&b, 0));
        assert!(solid_protected_for_drop(&b, 1));
        assert!(!solid_moving_end_protected(&b, 1, false)); // moving bottom end is free
        assert!(solid_moving_end_protected(&b, 1, true)); // top end has rim_of

        let cand = try_apply_additive_factor(&b, 1, 0, vec![tab_prism]).expect("apply additive");
        assert_eq!(cand.solids.len(), 2);
        assert!((cand.solids[0].lo - 0.).abs() < 1e-9 && (cand.solids[0].hi - 10.).abs() < 1e-9);
        assert_eq!(cand.edges[0].runs[0].rim_of, Some(0)); // promoted core -> slot 0
        assert_eq!(cand.holes[0].mouth, Mouth::Floor { of: 2 }); // cuts[0] still at index 2

        // 4. `try_apply_subtractive_factor` removes `drop_idx`, extends `keep_idx`, appends cut,
        // and shifts existing cut mouth indices down by 1.
        let b_sub = Block {
            solids: vec![mk(core, 5., 10.), mk(notched, 0., 5.)],
            edges: Vec::new(),
            ..b
        };
        let notch_cut = Prism {
            adds: false,
            axis: Axis::Z,
            lo: 0.,
            hi: 5.,
            named: notches[0].named(),
            outline: notches[0].clone(),
            voids: Vec::new(),
        };
        let cand_sub =
            try_apply_subtractive_factor(&b_sub, 0, 1, vec![notch_cut]).expect("apply subtractive");
        assert_eq!(cand_sub.solids.len(), 1);
        assert!(
            (cand_sub.solids[0].lo - 0.).abs() < 1e-9 && (cand_sub.solids[0].hi - 10.).abs() < 1e-9
        );
        assert_eq!(cand_sub.cuts.len(), 2);
        assert_eq!(cand_sub.holes[0].mouth, Mouth::Floor { of: 1 }); // shifted from 2 -> 1
    }

    #[test]
    fn factor_slabs_handles_arcs_wraparound_rejections_and_end_to_end() {
        use std::f64::consts::FRAC_1_SQRT_2;
        let arc = |start: P2, end: P2, centre: P2, ccw: bool| Piece {
            start,
            end,
            bow: Some(crate::flat::Bow { centre, ccw }),
            curve: 0,
        };

        // 1. `split_loop_at_points`: CCW arc crossing ±π, CW arc with multiple splits, full circle.
        let ccw_cross_pi = arc(
            [-10. * FRAC_1_SQRT_2, 10. * FRAC_1_SQRT_2],
            [-10. * FRAC_1_SQRT_2, -10. * FRAC_1_SQRT_2],
            [0., 0.],
            true,
        );
        let split_pi = split_loop_at_points(&[ccw_cross_pi], &[[-10., 0.]]);
        assert_eq!(split_pi.len(), 2);
        assert!(dist(split_pi[0].end, [-10., 0.]) < 1e-9);
        assert!(dist(split_pi[1].start, [-10., 0.]) < 1e-9);

        let cw_arc = arc([0., 10.], [0., -10.], [0., 0.], false);
        let p_hi = [10. * 0.5_f64, 10. * 0.75_f64.sqrt()]; // 60 deg
        let p_lo = [10. * 0.5_f64, -10. * 0.75_f64.sqrt()]; // -60 deg
        let split_cw = split_loop_at_points(&[cw_arc], &[p_lo, p_hi]);
        assert_eq!(split_cw.len(), 3);
        assert!(dist(split_cw[0].end, p_hi) < 1e-6);
        assert!(dist(split_cw[1].end, p_lo) < 1e-6);

        let full = arc([10., 0.], [10., 0.], [0., 0.], true);
        let split_full = split_loop_at_points(&[full], &[[0., 10.], [-10., 0.]]);
        assert_eq!(split_full.len(), 3);
        assert!(dist(split_full[0].end, [0., 10.]) < 1e-9);
        assert!(dist(split_full[1].end, [-10., 0.]) < 1e-9);

        // 2. `chord_crosses_chain`: transverse arc crossing, long end-piece foldback, arc end-piece.
        let arc_mid = arc([0., 10.], [10., 0.], [0., 0.], false);
        assert!(chord_crosses_chain(
            [1., 1.],
            [12., 12.],
            &[
                Piece::line([12., 12.], [0., 10.]),
                arc_mid,
                Piece::line([10., 0.], [1., 1.]),
            ]
        ));
        // Long collinear end-piece folding back past chord `[2, 0] -> [0, 0]`.
        assert!(chord_crosses_chain(
            [2., 0.],
            [0., 0.],
            &[
                Piece::line([0., 0.], [10., 0.]),
                Piece::line([10., 0.], [2., 5.]),
                Piece::line([2., 5.], [2., 0.]),
            ]
        ));
        // Chord crossing an arc end-piece's interior (enters circle at [0, 10], exits right arc before [12, 0]).
        let long_end_arc = arc([0., 10.], [0., -10.], [0., 0.], false);
        assert!(chord_crosses_chain(
            [12., 0.],
            [0., 10.],
            &[long_end_arc, Piece::line([0., -10.], [12., 0.])]
        ));

        // 3. `edges_touch_span`: same-axis `e.along` reach and cross-axis spanning line + arc.
        let base_box = box_prism(Axis::Z, 0., 20., 20.);
        let mk_block = |edges: Vec<Edges>| Block {
            solids: vec![base_box.clone()],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges,
            cuts: Vec::new(),
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [-10., -10., 0.],
            hi: [10., 10., 20.],
        };
        let reaching_z = mk_block(vec![Edges {
            round: true,
            convex: true,
            across: 4.,
            along: 4.,
            runs: vec![Run {
                axis: Axis::Z,
                height: 12.,
                up: true,
                pieces: vec![Piece::line([-10., -10.], [10., -10.])],
                rim_of: None,
            }],
        }]);
        assert!(edges_touch_span(&reaching_z, Axis::Z, 5., 10.));
        assert!(!edges_touch_span(&reaching_z, Axis::Z, 0., 4.));

        // Vertical edge on Axis::X plane (`lift(X, [y, z], x) = [x, y, z]`) spanning z ∈ [0, 20].
        let spanning_x = mk_block(vec![Edges {
            round: true,
            convex: true,
            across: 1.,
            along: 1.,
            runs: vec![Run {
                axis: Axis::X,
                height: 10.,
                up: true,
                pieces: vec![Piece::line([0., 0.], [0., 20.])],
                rim_of: None,
            }],
        }]);
        assert!(edges_touch_span(&spanning_x, Axis::Z, 5., 10.));

        // Cross-axis arc whose endpoints are at z = 0, but arc bulges up to z = 6 into [5, 10].
        let bulging_arc = mk_block(vec![Edges {
            round: true,
            convex: true,
            across: 0.5,
            along: 0.5,
            runs: vec![Run {
                axis: Axis::X,
                height: 10.,
                up: true,
                pieces: vec![arc([-6., 0.], [6., 0.], [0., 0.], false)],
                rim_of: None,
            }],
        }]);
        assert!(edges_touch_span(&bulging_arc, Axis::Z, 5., 10.));

        // Asymmetric chamfer protection on `solid_protected_for_drop` / `solid_moving_end_protected`.
        let asym_block = mk_block(vec![Edges {
            round: false,
            convex: true,
            across: 1.,
            along: 3.,
            runs: vec![Run {
                axis: Axis::Z,
                height: 20.,
                up: true,
                pieces: vec![Piece::line([-10., -10.], [10., -10.])],
                rim_of: None,
            }],
        }]);
        assert!(solid_protected_for_drop(&asym_block, 0));
        assert!(solid_moving_end_protected(&asym_block, 0, true));
        assert!(!solid_moving_end_protected(&asym_block, 0, false));

        // 4. `loop_contained_in` rejects non-convex `big` with an intruding notch.
        let square = Loop {
            pieces: vec![
                Piece::line([0., 0.], [20., 0.]),
                Piece::line([20., 0.], [20., 20.]),
                Piece::line([20., 20.], [0., 20.]),
                Piece::line([0., 20.], [0., 0.]),
            ],
        };
        let notched_big = Loop {
            pieces: vec![
                Piece::line([0., 0.], [2., 0.]),
                Piece::line([2., 0.], [2., 5.]),
                Piece::line([2., 5.], [4., 5.]),
                Piece::line([4., 5.], [4., 0.]),
                Piece::line([4., 0.], [20., 0.]),
                Piece::line([20., 0.], [20., 20.]),
                Piece::line([20., 20.], [0., 20.]),
                Piece::line([0., 20.], [0., 0.]),
            ],
        };
        assert!(!loop_contained_in(&square, &notched_big));

        // 5. `extract_subtractive_notches` rejects chord cutting strictly inside circular `big`
        // and rejects narrow peninsula of `small` crossing chord.
        let circle_big = Loop {
            pieces: vec![arc([10., 0.], [10., 0.], [0., 0.], true)],
        };
        let clipped_circle = Loop {
            pieces: vec![
                arc([0., 10.], [0., -10.], [0., 0.], true),
                Piece::line([0., -10.], [0., -4.]),
                Piece::line([0., -4.], [5., -4.]),
                Piece::line([5., -4.], [5., 4.]),
                Piece::line([5., 4.], [0., 4.]),
                Piece::line([0., 4.], [0., 10.]),
            ],
        };
        assert!(extract_subtractive_notches(&clipped_circle, &circle_big).is_none());

        let peninsula_small = Loop {
            pieces: vec![
                Piece::line([0., 0.], [4., 0.]),
                Piece::line([4., 0.], [4., 8.]),
                Piece::line([4., 8.], [6., 8.]),
                Piece::line([6., 8.], [6., -0.5]),
                Piece::line([6., -0.5], [7., -0.5]),
                Piece::line([7., -0.5], [7., 8.]),
                Piece::line([7., 8.], [16., 8.]),
                Piece::line([16., 8.], [16., 0.]),
                Piece::line([16., 0.], [20., 0.]),
                Piece::line([20., 0.], [20., 20.]),
                Piece::line([20., 20.], [0., 20.]),
                Piece::line([0., 20.], [0., 0.]),
            ],
        };
        assert!(extract_subtractive_notches(&peninsula_small, &square).is_none());

        // 6. Cyclic wrap-around + two disconnected additive tabs on a circular hub + rotated lug.
        let big_two_tabs = Loop {
            pieces: vec![
                Piece::line([14., -3.], [14., 0.]),
                Piece::line([14., 0.], [20., 0.]),
                Piece::line([20., 0.], [20., 6.]),
                Piece::line([20., 6.], [23., 6.]),
                Piece::line([23., 6.], [23., 10.]),
                Piece::line([23., 10.], [20., 10.]),
                Piece::line([20., 10.], [20., 20.]),
                Piece::line([20., 20.], [0., 20.]),
                Piece::line([0., 20.], [0., 0.]),
                Piece::line([0., 0.], [10., 0.]),
                Piece::line([10., 0.], [10., -3.]),
                Piece::line([10., -3.], [14., -3.]),
            ],
        };
        let two_tabs = extract_additive_protrusions(&big_two_tabs, &square).expect("two tabs");
        assert_eq!(two_tabs.len(), 2);

        // Circular hub `r = 10` with a 45°-rotated rectangular lug protruding cleanly past the circle.
        let ang = std::f64::consts::FRAC_PI_4;
        let (ca, sa) = (ang.cos(), ang.sin());
        let rot = |u: f64, v: f64| [u * ca - v * sa, u * sa + v * ca];
        let x_hit = (100.0_f64 - 4.0).sqrt(); // circle radius 10 at v = ±2
        let p_top = rot(x_hit, 2.);
        let p_bot = rot(x_hit, -2.);
        let hub_with_lug = Loop {
            pieces: vec![
                arc(p_top, p_bot, [0., 0.], true),
                Piece::line(p_bot, rot(15., -2.)),
                Piece::line(rot(15., -2.), rot(15., 2.)),
                Piece::line(rot(15., 2.), p_top),
            ],
        };
        let lug = extract_additive_protrusions(&hub_with_lug, &circle_big).expect("oblique lug");
        assert_eq!(lug.len(), 1);
        assert!(
            matches!(lug[0].named(), Some(Named::Rect { turn, .. }) if (turn.abs() - 45.).abs() < 1e-4)
        );

        // 7. End-to-end `Checker::factor_slabs` on a stepped 2-box solid (base [0..20]x[0..20]x[0..10]
        // plus tab [10..14]x[-3..0]x[0..5]), verifying both factoring and the `rounded` guard.
        let hex_box = |x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| {
            [
                [x0, y0, z0],
                [x1, y0, z0],
                [x1, y1, z0],
                [x0, y1, z0],
                [x0, y0, z1],
                [x1, y0, z1],
                [x1, y1, z1],
                [x0, y1, z1],
            ]
        };
        let part = brep_hexahedra(&[
            hex_box(0., 20., 0., 20., 0., 10.),
            hex_box(10., 14., -3., 0., 0., 5.),
        ]);
        let solid = Solid::new(part);
        let checker = Checker::new(&solid);
        let bottom_tabbed = Loop {
            pieces: vec![
                Piece::line([0., 0.], [10., 0.]),
                Piece::line([10., 0.], [10., -3.]),
                Piece::line([10., -3.], [14., -3.]),
                Piece::line([14., -3.], [14., 0.]),
                Piece::line([14., 0.], [20., 0.]),
                Piece::line([20., 0.], [20., 20.]),
                Piece::line([20., 20.], [0., 20.]),
                Piece::line([0., 20.], [0., 0.]),
            ],
        };
        let e2e_block = Block {
            solids: vec![
                Prism {
                    adds: true,
                    axis: Axis::Z,
                    lo: 0.,
                    hi: 5.,
                    named: bottom_tabbed.named(),
                    outline: bottom_tabbed,
                    voids: Vec::new(),
                },
                Prism {
                    adds: true,
                    axis: Axis::Z,
                    lo: 5.,
                    hi: 10.,
                    named: square.named(),
                    outline: square,
                    voids: Vec::new(),
                },
            ],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts: Vec::new(),
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [0., -3., 0.],
            hi: [20., 20., 10.],
        };
        let (factored, did_factor) = checker.factor_slabs(e2e_block.clone());
        assert!(did_factor);
        assert_eq!(factored.solids.len(), 2);
        assert!(factored.solids[0].named.is_some());
        assert!(
            (factored.solids[0].lo - 0.).abs() < 1e-9 && (factored.solids[0].hi - 10.).abs() < 1e-9
        );
        assert!(factored.solids[1].named.is_some());
        assert!(
            (factored.solids[1].lo - 0.).abs() < 1e-9 && (factored.solids[1].hi - 5.).abs() < 1e-9
        );

        let mut guarded = e2e_block;
        guarded.rounded = Some(1.);
        let (_, did_guard) = checker.factor_slabs(guarded);
        assert!(!did_guard);
    }

    #[test]
    fn clip_arc_rim_piece_and_dedup_runs_work() {
        let full = Piece {
            start: [19., 0.],
            end: [19., 0.],
            bow: Some(crate::flat::Bow {
                centre: [0., 0.],
                ccw: true,
            }),
            curve: 0,
        };
        // Semicircular foot arc on the +X half of `r = 19` clips the full circle cleanly.
        let clipped = clip_arc_rim_piece(full, &[([0., -19.], [0., 19.], [19., 0.])]);
        assert_eq!(clipped.len(), 1);
        assert!(dist(clipped[0].at(0.5), [19., 0.]) < JOIN);
        assert!((clipped[0].sweep() - std::f64::consts::PI).abs() < 1e-6);

        // CW full circle clipped to -X semicircle preserves CW orientation.
        let cw_full = Piece {
            start: [19., 0.],
            end: [19., 0.],
            bow: Some(crate::flat::Bow {
                centre: [0., 0.],
                ccw: false,
            }),
            curve: 0,
        };
        let cw_clip = clip_arc_rim_piece(cw_full, &[([0., -19.], [0., 19.], [-19., 0.])]);
        assert_eq!(cw_clip.len(), 1);
        assert!(dist(cw_clip[0].at(0.5), [-19., 0.]) < JOIN);
        assert!((cw_clip[0].sweep() + std::f64::consts::PI).abs() < 1e-6);

        // Two split quarter-arcs on +X merge into one semicircle.
        let s = 19. * std::f64::consts::FRAC_1_SQRT_2;
        let q1 = ([0., -19.], [19., 0.], [s, -s]);
        let q2 = ([19., 0.], [0., 19.], [s, s]);
        let merged = clip_arc_rim_piece(full, &[q2, q1]);
        assert_eq!(merged.len(), 1);
        assert!(dist(merged[0].at(0.5), [19., 0.]) < JOIN);

        // Two opposing semicircles closing 360° keep the original full circle.
        let full_back = clip_arc_rim_piece(
            full,
            &[
                ([0., -19.], [0., 19.], [19., 0.]),
                ([0., 19.], [0., -19.], [-19., 0.]),
            ],
        );
        assert_eq!(full_back.len(), 1);
        assert!(crate::flat::near(full_back[0].start, full_back[0].end));

        // `push_dedup_run` merges identical un-named runs while preserving disjoint runs.
        let mut runs = Vec::new();
        let r1 = Run {
            axis: Axis::Z,
            height: 7.,
            up: true,
            pieces: clipped.clone(),
            rim_of: None,
        };
        let r2 = Run {
            axis: Axis::Z,
            height: 7.,
            up: true,
            pieces: vec![Piece::line([0., 0.], [10., 0.])],
            rim_of: None,
        };
        push_dedup_run(&mut runs, r1.clone());
        push_dedup_run(&mut runs, r1);
        push_dedup_run(&mut runs, r2);
        assert_eq!(runs.len(), 2);
        assert_eq!(runs[0].pieces.len(), 1);
    }

    #[test]
    fn planar_cap_loop_and_merge_groove_groups_respect_guards() {
        use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Part, Solid as BrepSolid};
        use quiddity::kernel::geom::{Curve, Frame, Surface};

        // 1. `planar_cap_loop`: accepts a single-loop planar X-cap with a circular arc owned by
        // `group`, rejects when the arc belongs only to an external (`!group`) cylinder, and
        // rejects caps with an inner hole loop.
        let mut edges = Vec::new();
        let mk_line = |edges: &mut Vec<Edge>, a: V3, b: V3| -> usize {
            let id = edges.len();
            let d = sub(b, a);
            let l = norm(d).max(1e-12);
            edges.push(Edge::new(
                Curve::Line {
                    origin: a,
                    dir: scale(d, 1. / l),
                },
                a,
                b,
                (0, 0),
                true,
                vec![a, b],
            ));
            id
        };
        let e0 = mk_line(&mut edges, [0., 0., 0.], [0., 20., 0.]);
        let e1 = mk_line(&mut edges, [0., 20., 0.], [0., 20., 10.]);
        // Semicircular top arc in YZ plane centered at [0, 10, 10], radius 10, bulging to z = 20.
        let arc_samples: Vec<V3> = (0..=16)
            .map(|k| {
                let th = std::f64::consts::PI * (k as f64 / 16.);
                [0., 10. + 10. * th.cos(), 10. + 10. * th.sin()]
            })
            .collect();
        let e_arc = edges.len();
        edges.push(Edge::new(
            Curve::Circle {
                frame: Frame::new([0., 10., 10.], [0., 1., 0.], [0., 0., 1.], [1., 0., 0.]),
                radius: 10.,
            },
            [0., 20., 10.],
            [0., 0., 10.],
            (0, 0),
            true,
            arc_samples,
        ));
        let e3 = mk_line(&mut edges, [0., 0., 10.], [0., 0., 0.]);
        // Inner hole loop for the multi-loop rejection test.
        let h0 = mk_line(&mut edges, [0., 8., 2.], [0., 12., 2.]);
        let h1 = mk_line(&mut edges, [0., 12., 2.], [0., 12., 6.]);
        let h2 = mk_line(&mut edges, [0., 12., 6.], [0., 8., 6.]);
        let h3 = mk_line(&mut edges, [0., 8., 6.], [0., 8., 2.]);

        let cap_plane = Surface::Plane {
            frame: Frame::new([0., 0., 0.], [0., 1., 0.], [0., 0., 1.], [1., 0., 0.]),
        };
        let outer = BrepLoop::new(vec![(e0, true), (e1, true), (e_arc, true), (e3, true)]);
        let inner = BrepLoop::new(vec![(h0, true), (h1, true), (h2, true), (h3, true)]);
        let cyl_face = Face::new(
            Surface::Cylinder {
                frame: Frame::new([0., 10., 10.], [0., 1., 0.], [0., 0., 1.], [1., 0., 0.]),
                radius: 10.,
            },
            vec![BrepLoop::new(vec![(e_arc, false)])],
        );
        let solid = Solid::new(Part::new(
            vec![
                Face::new(cap_plane.clone(), vec![outer.clone()]), // f0: single-loop cap
                cyl_face,                                          // f1: curved wall sharing e_arc
                Face::new(cap_plane, vec![outer, inner]),          // f2: holed cap
            ],
            edges,
            vec![BrepSolid::new(vec![0, 1, 2])],
        ));
        // Owned arc (`f1` in `group`) succeeds with CCW area ≈ 20*10 + 0.5*pi*10^2.
        let l = planar_cap_loop(&solid, 0, Axis::X, &BTreeSet::from([0, 1])).expect("valid cap");
        let want_area = 200. + 0.5 * std::f64::consts::PI * 100.;
        assert!((l.area() - want_area).abs() < 1e-2);
        // External arc (`f1` not in `group`) is rejected so caps never kiss external curved bores.
        assert!(planar_cap_loop(&solid, 0, Axis::X, &BTreeSet::from([0])).is_none());
        // Multi-loop (holed) cap is rejected.
        assert!(planar_cap_loop(&solid, 2, Axis::X, &BTreeSet::from([2, 1])).is_none());

        // 2. `merge_groove_groups`: merges two disconnected X-walls sharing an unclaimed Z-cap,
        // and returns `None` when the shared Z-cap is claimed.
        let mut ge = Vec::new();
        let e_l = mk_line(&mut ge, [0., -10., 8.], [10., -10., 8.]);
        let e_r = mk_line(&mut ge, [0., 10., 8.], [10., 10., 8.]);
        let f_left = Face::new(
            Surface::Plane {
                frame: Frame::new(
                    [0., -10., 8.],
                    [1., 0., 0.],
                    [0., 0.5, -0.866],
                    [0., 0.866, 0.5],
                ),
            },
            vec![BrepLoop::new(vec![(e_l, true)])],
        );
        let f_right = Face::new(
            Surface::Plane {
                frame: Frame::new(
                    [0., 10., 8.],
                    [1., 0., 0.],
                    [0., -0.5, -0.866],
                    [0., -0.866, 0.5],
                ),
            },
            vec![BrepLoop::new(vec![(e_r, true)])],
        );
        let f_cap = Face::new(
            Surface::Plane {
                frame: Frame::new([0., 0., 8.], [1., 0., 0.], [0., 1., 0.], [0., 0., -1.]),
            },
            vec![BrepLoop::new(vec![(e_l, false), (e_r, false)])],
        );
        let gsolid = Solid::new(Part::new(
            vec![f_left, f_right, f_cap],
            ge,
            vec![BrepSolid::new(vec![0, 1, 2])],
        ));
        let rest = BTreeSet::from([0, 1]);
        let gs = vec![BTreeSet::from([0]), BTreeSet::from([1])];
        let merged = merge_groove_groups(&gsolid, Axis::Z, &rest, &BTreeSet::new(), gs.clone())
            .expect("should merge across unclaimed Z-cap");
        assert_eq!(merged, vec![BTreeSet::from([0, 1])]);
        assert!(merge_groove_groups(&gsolid, Axis::Z, &rest, &BTreeSet::from([2]), gs).is_none());
    }
}
