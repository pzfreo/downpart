//! What to draw, as typed sizes with no source text.
//!
//! A part is planned as features (a stepped bar, bores, edge treatments) when that
//! rebuilds its outline, and otherwise as its whole outline turned round the axis.

use crate::block::{self, Block, Checker};
use crate::profile::{self, JOIN, P2, Profile, Segment, Shape, Side};
use crate::recognised::{FoundHole, Recognised, Turned, V3};
use crate::solid::Solid;
use crate::thread::Groove;
use crate::tube::{self, Tube};
use serde::Serialize;
use std::collections::BTreeMap;

/// The most a feature plan may differ from the original outline, in mm.
pub const TOLERANCE: f64 = 1e-3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Style {
    /// Features if they rebuild the part, else the outline.
    Auto,
    Features,
    Outline,
}

#[derive(Clone, Debug, Serialize)]
pub struct Plan {
    pub name: String,
    pub source_sha256: String,
    pub quiddity: String,
    pub body: Body,
    /// Grooves cut along a helix into the finished body.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub threads: Vec<Groove>,
    pub check: Check,
    /// Why the part isn't drawn as features.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub outline_because: Option<String>,
}

/// How the plan was held against the original.
#[derive(Clone, Copy, Debug, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Check {
    /// The largest difference in radius from the original outline, in mm.
    Radius(f64),
    /// The number of points that are inside, or outside, both.
    Points(usize),
    /// The outline is the original's own.
    Copied,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Body {
    Features(Features),
    /// Boxed, as it is far larger than the others.
    Block(Box<Block>),
    Tube(Tube),
    Outline(Outline),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Axis {
    X,
    Y,
    Z,
}

impl Axis {
    pub fn index(self) -> usize {
        self as usize
    }
}

/// An end of the part, or of one step, along the axis.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum End {
    Low,
    High,
}

#[derive(Clone, Debug, Serialize)]
pub struct Features {
    pub axis: Axis,
    /// Where the axis passes, in the file's coordinates. The entry along the axis is 0.
    pub centre: V3,
    /// Axial position of the low end.
    pub start: f64,
    pub steps: Vec<Step>,
    pub bores: Vec<Bore>,
    pub edges: Vec<Edge>,
}

#[derive(Clone, Debug, Serialize)]
pub struct Step {
    pub diameter: f64,
    pub length: f64,
    /// An earlier step that this one continues beyond a groove, with one diameter for both.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub continues: Option<usize>,
}

#[derive(Clone, Debug, Serialize)]
pub struct Bore {
    pub from: End,
    pub diameter: f64,
    /// `None` goes right through.
    pub depth: Option<f64>,
    /// Included angle of a drilled tip, in degrees.
    pub point: Option<f64>,
    /// Diameter and depth.
    pub counterbore: Option<[f64; 2]>,
    /// Diameter and included angle in degrees.
    pub countersink: Option<[f64; 2]>,
}

/// A chamfer or a round on one end of a step.
#[derive(Clone, Debug, Serialize)]
pub struct Edge {
    pub step: usize,
    pub end: End,
    pub kind: EdgeKind,
    /// The quiddity record it came from.
    pub record: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum EdgeKind {
    /// Sizes across the end face and along the side.
    Chamfer {
        face: f64,
        side: f64,
    },
    Round {
        radius: f64,
    },
    /// In the corner between the step and the larger one beside it.
    Root {
        radius: f64,
    },
}

#[derive(Clone, Debug, Serialize)]
pub struct Outline {
    /// Unit direction of the axis, and the point on it at axial position 0.
    pub direction: V3,
    pub origin: V3,
    /// Set when the axis is one of the file's own.
    pub axis: Option<Axis>,
    /// Corners as (axial position, radius), and how each is reached from the last.
    pub start: P2,
    pub path: Vec<Reach>,
}

#[derive(Clone, Copy, Debug, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Reach {
    Line { to: P2 },
    Arc { to: P2, centre: P2, sweep: f64 },
}

impl Reach {
    pub fn to(self) -> P2 {
        match self {
            Reach::Line { to } | Reach::Arc { to, .. } => to,
        }
    }
}

/// A STEP file's decimals carry noise such as 2.4999999999999996.
pub fn tidy(v: f64) -> f64 {
    let r = (v * 1e6).round() / 1e6;
    if r == 0. { 0. } else { r }
}

fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// What the turned planner reads.
struct View<'a> {
    turned: &'a Turned,
    found: &'a Recognised,
}

/// A plan with cuts that run along no axis, for a part that has no other.
pub fn skewed(part: &Recognised, solid: &Solid) -> Result<Plan, String> {
    let (b, points) = block::skewed_plan(part, solid)?;
    Ok(Plan {
        name: part.name.clone(),
        source_sha256: part.sha256.clone(),
        quiddity: part.quiddity.clone(),
        body: Body::Block(Box::new(b)),
        check: Check::Points(points),
        outline_because: None,
        threads: Vec::new(),
    })
}

/// A plan of pieces that run along different axes, for a part that has no other.
pub fn pieced(part: &Recognised, solid: &Solid) -> Result<Plan, String> {
    let (b, points) = block::plan_cells(part, solid, &Checker::new(solid))?;
    Ok(Plan {
        name: part.name.clone(),
        source_sha256: part.sha256.clone(),
        quiddity: part.quiddity.clone(),
        body: Body::Block(Box::new(b)),
        check: Check::Points(points),
        outline_because: None,
        threads: Vec::new(),
    })
}

pub fn build(part: &Recognised, solid: &Solid, style: Style) -> Result<Plan, String> {
    let plan = |body, check, outline_because| Plan {
        name: part.name.clone(),
        source_sha256: part.sha256.clone(),
        quiddity: part.quiddity.clone(),
        body,
        threads: Vec::new(),
        check,
        outline_because,
    };
    let view = part.turned.as_ref().map(|turned| View {
        turned,
        found: part,
    });
    let mut why = String::from("asked for");
    if style != Style::Outline {
        match &view {
            Ok(v) => match features(v).and_then(|f| turned_right(v, solid).map(|()| f)) {
                Ok((f, off)) => return Ok(plan(Body::Features(f), Check::Radius(off), None)),
                Err(e) => {
                    crate::note_why("features", &e);
                    why = e;
                }
            },
            Err(e) => {
                crate::note_why("features", e);
                why = e.to_string();
            }
        }
        match block::plan(part, solid) {
            // One turned outline has more of its sizes named than a turned shape in a block.
            Ok((b, _))
                if b.solids.is_empty()
                    && b.lofts.is_empty()
                    && b.drafted.is_empty()
                    && b.tubes.is_empty()
                    && b.mouldings.is_empty()
                    && view.is_ok()
                    && style == Style::Auto => {}
            Ok((b, points)) => {
                return Ok(plan(Body::Block(Box::new(b)), Check::Points(points), None));
            }
            Err(e) => {
                match tube::plan(solid) {
                    Ok((t, points)) => match Checker::new(solid).is_tube(&t) {
                        Ok(()) => return Ok(plan(Body::Tube(t), Check::Points(points), None)),
                        Err(te) => crate::note_why("tube", &te),
                    },
                    Err(te) => crate::note_why("tube", &te),
                }
                if view.is_err() || style == Style::Features {
                    return Err(format!("{why}, and {e}"));
                }
            }
        }
    }
    let view = view.map_err(|e| format!("{e}, so it has no turned outline"))?;
    if let Err(e) = turned_right(&view, solid) {
        crate::note_why("outline", &e);
        return Err(e);
    }
    Ok(plan(
        Body::Outline(outline(view.turned)),
        Check::Copied,
        Some(why),
    ))
}

/// Whether the outline that quiddity read is the whole of the part.
fn turned_right(part: &View, solid: &Solid) -> Result<(), String> {
    let Turned {
        axis,
        origin,
        profile,
    } = part.turned;
    Checker::new(solid).is_turned(*axis, *origin, profile)
}

fn principal(d: V3) -> Option<Axis> {
    [Axis::X, Axis::Y, Axis::Z]
        .into_iter()
        .find(|a| (d[a.index()] - 1.).abs() < 1e-12)
}

fn features(part: &View) -> Result<(Features, f64), String> {
    let axis = principal(part.turned.axis).ok_or("its axis is tilted in the file")?;
    let offset = part.turned.origin[axis.index()];
    let (start, mut steps, edges) = stepped_bar(part)?;
    share_diameters(&mut steps);
    let length: f64 = steps.iter().map(|s| s.length).sum();
    let bores = part
        .found
        .holes
        .iter()
        .map(|h| bore(h, part, start, start + length))
        .collect::<Result<Vec<_>, _>>()?;

    let mut centre = part.turned.origin.map(tidy);
    centre[axis.index()] = 0.;
    let plan = Features {
        axis,
        centre,
        start: tidy(start + offset),
        steps,
        bores,
        edges,
    };

    let off = profile::deviation(&redraw(&plan, offset), &part.turned.profile.segments);
    if off > TOLERANCE {
        return Err(format!("the features found leave it {off:.3} mm off"));
    }
    Ok((plan, off))
}

/// The outside as cylinders between shoulders, with a treatment on any of their ends.
fn stepped_bar(part: &View) -> Result<(f64, Vec<Step>, Vec<Edge>), String> {
    struct Band {
        radius: f64,
        lo: f64,
        hi: f64,
    }
    let run = part.turned.profile.outside_run();
    let mut bands: Vec<Band> = Vec::new();
    let mut edges = Vec::new();
    let mut used = vec![false; run.len()];
    for (i, s) in run.iter().enumerate() {
        if s.side == Side::Shoulder {
            used[i] = true;
        }
        if s.shape != Shape::Cylinder || s.side != Side::Outside {
            continue;
        }
        used[i] = true;
        let mut band = Band {
            radius: s.start[1],
            lo: s.start[0],
            hi: s.end[0],
        };
        let step = bands.len();
        for (end, j) in [(End::Low, i.checked_sub(1)), (End::High, Some(i + 1))] {
            let Some((j, t)) = j.and_then(|j| Some((j, run.get(j)?))) else {
                continue;
            };
            if used[j] || t.side != Side::Outside {
                continue;
            }
            let Some((kind, record)) = treatment(part, t, band.radius) else {
                continue;
            };
            used[j] = true;
            match end {
                End::Low => band.lo = t.start[0],
                End::High => band.hi = t.end[0],
            }
            edges.push(Edge {
                step,
                end,
                kind,
                record,
            });
        }
        bands.push(band);
    }
    if let Some(i) = used.iter().position(|u| !u) {
        let what = match run[i].shape {
            Shape::Cone => "a taper",
            Shape::Arc { .. } => "a curved surface",
            _ => "an undercut",
        };
        return Err(format!(
            "it has {what} that isn't a chamfer or round on a step"
        ));
    }
    let first = bands.first().ok_or("it has no cylinder on the outside")?;
    if let Some(gap) = bands.windows(2).find(|w| (w[0].hi - w[1].lo).abs() > JOIN) {
        return Err(format!(
            "two steps don't meet, at {} and {}",
            gap[0].hi, gap[1].lo
        ));
    }
    let steps = bands
        .iter()
        .map(|b| Step {
            diameter: tidy(2. * b.radius),
            length: tidy(b.hi - b.lo),
            continues: None,
        })
        .collect();
    Ok((first.lo, steps, edges))
}

/// A chamfer or round that quiddity recognised beside a cylinder.
fn treatment(part: &View, s: &Segment, radius: f64) -> Option<(EdgeKind, String)> {
    let far = if (s.start[1] - radius).abs() < JOIN {
        s.end
    } else {
        s.start
    };
    let near = if far == s.end { s.start } else { s.end };
    let (along, across) = ((far[0] - near[0]).abs(), (far[1] - near[1]).abs());
    match s.shape {
        Shape::Cone if far[1] < radius => {
            let record = part.found.chamfer_faces.get(&s.face)?.clone();
            Some((
                EdgeKind::Chamfer {
                    face: tidy(across),
                    side: tidy(along),
                },
                record,
            ))
        }
        // Only a quarter turn is tangent to both the side and the shoulder.
        Shape::Arc { .. } if (along - across).abs() < JOIN => {
            let record = part.found.fillet_faces.get(&s.face)?.clone();
            let radius_of = tidy(along);
            let kind = if far[1] < radius {
                EdgeKind::Round { radius: radius_of }
            } else {
                EdgeKind::Root { radius: radius_of }
            };
            Some((kind, record))
        }
        _ => None,
    }
}

/// The two sides of a groove are one bar, so they share a diameter.
fn share_diameters(steps: &mut [Step]) {
    for i in 2..steps.len() {
        if steps[i].diameter == steps[i - 2].diameter && steps[i - 1].diameter < steps[i].diameter {
            steps[i].continues = Some(steps[i - 2].continues.unwrap_or(i - 2));
        }
    }
}

fn bore(found: &FoundHole, part: &View, low: f64, high: f64) -> Result<Bore, String> {
    let hole = &found.hole;
    let along = dot(hole.axis, part.turned.axis);
    if (along.abs() - 1.).abs() > 1e-9 {
        return Err("it has a hole that isn't along the axis".into());
    }
    let from = if along > 0. { End::Low } else { End::High };
    // A countersunk hole's own location is where the countersink ends.
    let mouth = hole.csink.as_ref().map_or(hole.location, |c| c.location);
    let at = |p: V3| {
        dot(
            [0, 1, 2].map(|i| p[i] - part.turned.origin[i]),
            part.turned.axis,
        )
    };
    let face = if from == End::Low { low } else { high };
    if (at(mouth) - face).abs() > JOIN {
        return Err("it has a bore that doesn't start at an end".into());
    }
    let r = hole.diameter / 2.;
    let tip = part.turned.profile.segments.iter().find_map(|s| {
        let (a, b) = if s.start[1] > s.end[1] {
            (s.start, s.end)
        } else {
            (s.end, s.start)
        };
        let drilled = s.shape == Shape::Cone && s.side == Side::Inside && b[1] < TOLERANCE;
        (drilled && (a[1] - r).abs() < JOIN)
            .then(|| 2. * ((a[1] - b[1]) / (a[0] - b[0]).abs()).atan().to_degrees())
    });
    // From the face to the bottom of the full diameter.
    let above = hole
        .cbore
        .as_ref()
        .or(hole.spotface.as_ref())
        .map_or(0., |c| c.depth);
    let depth = hole.depth + above + (at(hole.location) - at(mouth)).abs();
    Ok(Bore {
        from,
        diameter: tidy(hole.diameter),
        depth: (hole.bottom != "through").then(|| tidy(depth)),
        // Drills are ground to round angles, and the file's is only as good as its tip.
        point: tip.map(|a| (a * 100.).round() / 100.),
        counterbore: hole
            .cbore
            .as_ref()
            .or(hole.spotface.as_ref())
            .map(|c| [tidy(c.diameter), tidy(c.depth)]),
        countersink: hole
            .csink
            .as_ref()
            .map(|c| [tidy(c.major_diameter), tidy(c.included_angle)]),
    })
}

/// The outline that a feature plan would make, to hold against the original.
/// `offset` is what the profile's axial positions lack of the file's.
fn redraw(plan: &Features, offset: f64) -> Vec<Segment> {
    let start = plan.start - offset;
    let mut out = Vec::new();
    let mut lo = start;
    for (i, step) in plan.steps.iter().enumerate() {
        let r = step.diameter / 2.;
        let hi = lo + step.length;
        let (mut a, mut b) = (lo, hi);
        for e in plan.edges.iter().filter(|e| e.step == i) {
            let (face, inward) = if e.end == End::Low {
                (lo, 1.)
            } else {
                (hi, -1.)
            };
            let (side, far, shape) = match e.kind {
                EdgeKind::Chamfer { face: f, side } => (side, r - f, Shape::Cone),
                EdgeKind::Round { radius } => (
                    radius,
                    r - radius,
                    quarter([face + inward * radius, r - radius], inward),
                ),
                EdgeKind::Root { radius } => (
                    radius,
                    r + radius,
                    quarter([face + inward * radius, r + radius], -inward),
                ),
            };
            let end = face + inward * side;
            out.push(Segment::new(shape, Side::Outside, [face, far], [end, r]));
            if e.end == End::Low { a = end } else { b = end }
        }
        out.push(Segment::new(Shape::Cylinder, Side::Outside, [a, r], [b, r]));
        lo = hi;
    }
    for b in &plan.bores {
        let (face, inward) = if b.from == End::Low {
            (start, 1.)
        } else {
            (lo, -1.)
        };
        let at = |d: f64| face + inward * d;
        let r = b.diameter / 2.;
        let mut inside = |shape, a: P2, c: P2| out.push(Segment::new(shape, Side::Inside, a, c));
        let bottom = b.depth.unwrap_or(lo - start);
        inside(Shape::Cylinder, [at(0.), r], [at(bottom), r]);
        if let Some([d, depth]) = b.counterbore {
            inside(Shape::Cylinder, [at(0.), d / 2.], [at(depth), d / 2.]);
        }
        if let Some([d, angle]) = b.countersink {
            let depth = (d / 2. - r) / (angle / 2.).to_radians().tan();
            inside(Shape::Cone, [at(0.), d / 2.], [at(depth), r]);
        }
        if let Some(angle) = b.point {
            let tip = bottom + r / (angle / 2.).to_radians().tan();
            inside(Shape::Cone, [at(bottom), r], [at(tip), 0.]);
        }
    }
    out
}

fn quarter(centre: P2, turn: f64) -> Shape {
    Shape::Arc {
        centre,
        sweep: -turn * std::f64::consts::FRAC_PI_2,
    }
}

fn outline(part: &Turned) -> Outline {
    let axis = principal(part.axis);
    let shift = axis.map_or(0., |a| part.origin[a.index()]);
    let Profile { segments } = &part.profile;
    let straight = segments
        .iter()
        .all(|s| !matches!(s.shape, Shape::Arc { .. }));
    let clean = |v: f64| if straight { tidy(v) } else { v };
    let place = |p: P2| {
        [
            clean(p[0] + shift),
            if p[1] < JOIN { 0. } else { clean(p[1]) },
        ]
    };
    let mut origin = part.origin;
    if let Some(a) = axis {
        origin = origin.map(tidy);
        origin[a.index()] = 0.;
    }
    // Corners are joined by hand, since two faces may give one corner in slightly different places.
    let mut corners = BTreeMap::new();
    let mut corner = |p: P2| {
        let key = [p[0], p[1]].map(|v| (v / JOIN).round() as i64);
        *corners.entry(key).or_insert_with(|| place(p))
    };
    let start = corner(segments[0].start);
    let mut path: Vec<Reach> = Vec::new();
    for s in segments {
        let to = corner(s.end);
        path.push(match s.shape {
            Shape::Arc { centre, sweep } => Reach::Arc {
                to,
                centre: [clean(centre[0] + shift), clean(centre[1])],
                sweep,
            },
            _ => Reach::Line { to },
        });
    }
    Outline {
        direction: part.axis,
        origin,
        axis,
        start,
        path,
    }
}
