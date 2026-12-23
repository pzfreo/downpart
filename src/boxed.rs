//! Plans a part as a box, with its edges rounded and its sides trimmed to a cylinder or a
//! sphere, before the usual cuts and holes.
//!
//! A curved side can leave nothing of the box's own faces and edges on that side, so the box
//! is taken from the part's bounds and not from its walls.

use crate::block::{Block, Checker, Prism, claim_steps, drilled, settle, side_openings};
use crate::flat::{Loop, Named, Piece};
use crate::plan::{Axis, tidy};
use crate::profile::{JOIN, P2};
use crate::recognised::{Recognised, V3};
use crate::solid::{Solid, Stance, across, flatten, lift};
use quiddity::kernel::geom::{Surface, dot, sub};
use serde::Serialize;
use std::collections::BTreeSet;

/// All that lies outside this is removed.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Trim {
    Cylinder {
        axis: Axis,
        centre: P2,
        diameter: f64,
    },
    /// Half a ball on one end of the part.
    Dome {
        axis: Axis,
        up: bool,
        centre: V3,
        radius: f64,
    },
}

impl Trim {
    pub fn keeps(&self, p: V3) -> bool {
        match *self {
            Trim::Cylinder {
                axis,
                centre,
                diameter,
            } => crate::flat::dist(flatten(axis, p), centre) < diameter / 2.,
            Trim::Dome {
                axis,
                up,
                centre,
                radius,
            } => {
                let d = sub(p, centre);
                let above = if up {
                    d[axis.index()]
                } else {
                    -d[axis.index()]
                };
                // Below its middle, the ball is carried on as a cylinder.
                let above = above.max(0.);
                let across = dot(d, d) - d[axis.index()].powi(2);
                above * above + across < radius * radius
            }
        }
    }
}

impl Trim {
    /// Points on either side of its surface.
    pub fn points(&self, lo: V3, hi: V3, step: f64) -> Vec<V3> {
        let mut out = Vec::new();
        for i in 0..72 {
            let (s, c) = (f64::from(i) * 5.0_f64).to_radians().sin_cos();
            for j in 0..24 {
                let share = (f64::from(j) + 0.5) / 24.;
                for side in [step, -step] {
                    out.push(match *self {
                        Trim::Cylinder {
                            axis,
                            centre,
                            diameter,
                        } => {
                            let r = diameter / 2. + side;
                            let i = axis.index();
                            let t = lo[i] + share * (hi[i] - lo[i]);
                            lift(axis, [centre[0] + r * c, centre[1] + r * s], t)
                        }
                        Trim::Dome {
                            axis,
                            up,
                            centre,
                            radius,
                        } => {
                            let r = radius + side;
                            let (rise, run) = (share * std::f64::consts::FRAC_PI_2).sin_cos();
                            let i = axis.index();
                            let t = centre[i] + if up { r * rise } else { -r * rise };
                            let m = flatten(axis, centre);
                            lift(axis, [m[0] + r * run * c, m[1] + r * run * s], t)
                        }
                    });
                }
            }
        }
        out
    }
}

/// Whether a point is outside the rounded edges of a box that it's inside.
pub fn beyond_rounds(lo: V3, hi: V3, radius: f64, p: V3) -> bool {
    let over = |i: usize| (lo[i] + radius - p[i]).max(p[i] - hi[i] + radius).max(0.);
    (0..3).map(|i| over(i).powi(2)).sum::<f64>() > radius * radius
}

pub fn plan(found: &Recognised, solid: &Solid, checker: &Checker) -> Result<Block, String> {
    let (lo, hi) = (solid.lo, solid.hi);
    let mut claimed = BTreeSet::new();
    let mut holes = Vec::new();
    for h in &found.holes {
        if let Some(d) = drilled(h, solid) {
            claimed.extend(h.faces.iter().copied());
            holes.push(d);
        }
    }

    claim_steps(solid, &mut claimed);

    // Which of the box's sides something of this reach, from this centre, just touches.
    let touches =
        |i: usize, c: f64, r: f64| (c + r - hi[i]).abs() < JOIN || (c - r - lo[i]).abs() < JOIN;
    let mut rounds: Vec<f64> = Vec::new();
    let mut trims: Vec<Trim> = Vec::new();
    let mut rest = BTreeSet::new();
    for f in (0..solid.part.faces.len()).filter(|f| !claimed.contains(f)) {
        let Some((point, out)) = solid.outward(f) else {
            return Err("one of its faces couldn't be read".into());
        };
        let own = [Axis::X, Axis::Y, Axis::Z].into_iter().any(|a| {
            matches!(solid.stance(f, a), Stance::Cap { height, up }
                if (height - if up { hi } else { lo }[a.index()]).abs() < JOIN)
        });
        if own {
            continue;
        }
        let trim = match &solid.part.faces[f].surface {
            Surface::Cylinder { frame, radius } => {
                let axis = [Axis::X, Axis::Y, Axis::Z]
                    .into_iter()
                    .find(|a| solid.stance(f, *a) == Stance::Wall);
                let bulges = dot(sub(point, frame.origin), out) > 0.;
                match axis {
                    Some(axis) if bulges => {
                        let centre = flatten(axis, frame.origin);
                        let [u, v] = across(axis);
                        if touches(u, centre[0], *radius) && touches(v, centre[1], *radius) {
                            rounds.push(*radius);
                            continue;
                        }
                        Some(Trim::Cylinder {
                            axis,
                            centre: centre.map(tidy),
                            diameter: tidy(2. * radius),
                        })
                    }
                    _ => None,
                }
            }
            Surface::Sphere { frame, radius } if dot(sub(point, frame.origin), out) > 0. => {
                if (0..3).all(|i| touches(i, frame.origin[i], *radius)) {
                    rounds.push(*radius);
                    continue;
                }
                // The dome is on the end that it faces the most.
                let i = (0..3)
                    .max_by(|a, b| out[*a].abs().total_cmp(&out[*b].abs()))
                    .unwrap_or(2);
                Some(Trim::Dome {
                    axis: [Axis::X, Axis::Y, Axis::Z][i],
                    up: out[i] > 0.,
                    centre: frame.origin.map(tidy),
                    radius: tidy(*radius),
                })
            }
            _ => None,
        };
        match trim {
            Some(t) if !trims.contains(&t) => trims.push(t),
            Some(_) => {}
            None => {
                rest.insert(f);
            }
        }
    }
    let rounded = rounds.first().copied().map(tidy);
    if rounds.iter().any(|r| (r - rounds[0]).abs() > JOIN) {
        return Err("its box has rounds of several sizes".into());
    }
    // Rounds that meet leave no flat between them, and a fillet needs one.
    if rounded.is_some_and(|r| (0..3).any(|i| hi[i] - lo[i] < 2. * r + JOIN)) {
        return Err("its rounds use up a whole side".into());
    }
    if rounded.is_none() && trims.is_empty() {
        return Err("it has no rounds or trimmed sides for a box to have".into());
    }

    let corners = [
        [lo[0], lo[1]],
        [hi[0], lo[1]],
        [hi[0], hi[1]],
        [lo[0], hi[1]],
    ];
    let outline = Loop {
        pieces: (0..4)
            .map(|i| Piece::line(corners[i], corners[(i + 1) % 4]))
            .collect(),
    };
    let named = outline.named().filter(|n| matches!(n, Named::Rect { .. }));
    let mut block = Block {
        solids: vec![Prism {
            adds: true,
            axis: Axis::Z,
            lo: lo[2],
            hi: hi[2],
            outline,
            named,
        }],
        slants: Vec::new(),
        rounded,
        trims,
        edges: Vec::new(),
        cuts: Vec::new(),
        cut_edges: Vec::new(),
        crowns: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo,
        hi,
    };
    for h in &mut holes {
        settle(h, &block);
    }
    side_openings(
        found,
        solid,
        None,
        &rest,
        &claimed,
        (lo, hi),
        &holes,
        checker,
        &mut block,
    )?;
    Ok(block)
}
