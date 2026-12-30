//! Plans a part as extrudes and cuts along the axes, with its holes and edges as features.

mod cells;
mod channels;
mod checker;
mod corners;
mod edges;
mod factor;
mod holes;
mod hollow;
mod lines;
mod loosen;
mod model;
mod openings;
mod quick;
mod rims;
mod side_cuts;
mod sideways;
mod skew;
mod tangent;
#[cfg(test)]
mod tests;
mod trials;

pub(crate) use cells::plan as plan_cells;
use channels::*;
pub use checker::*;
use corners::Corner;
use edges::*;
use factor::*;
pub use holes::*;
use hollow::*;
use lines::*;
use model::Ends;
pub use model::*;
pub use openings::*;
use quick::*;
pub use rims::unrimmed;
use side_cuts::*;
use sideways::*;
pub use skew::*;
use tangent::*;
use trials::*;

use crate::boxed::{self, Trim};
use crate::draft::{self, Drafted};
use crate::flat::{Bow, Loop, Named, Piece, dist};
use crate::loft::{self, Loft};
use crate::moulding::{self, Moulding};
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
use quiddity::kernel::geom::{Curve, Surface, add, cross, dot, norm, scale, sub, unit};
use quiddity::kernel::sampling::{edge_interval, extremes_along};
use serde::Serialize;
use std::cell::{OnceCell, RefCell};
use std::collections::{BTreeMap, BTreeSet, HashMap};

/// The body, trimmed, and its edges, then cuts from its sides and theirs, then holes. Each acts on
/// what is there before it.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Block {
    pub solids: Vec<Prism>,
    /// Stacked planar-sided ruled lofts along a principal axis.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub lofts: Vec<Loft>,
    /// Bent rods or hollow tubes combined with extrudes, cuts, or holes.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub tubes: Vec<Tube>,
    /// Sections carried round mitred corners.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub mouldings: Vec<Moulding>,
    /// Cuts whose flat sides lean, made after the others.
    pub tapered: Vec<Loft>,
    /// Bodies, bosses and pockets whose walls all lean at one angle, each made after those before
    /// it.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub drafted: Vec<Drafted>,
    /// Panels of folded sheet that lean.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub slants: Vec<Slant>,
    /// Cuts along neither the main axis nor the others, before those that are.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub skews: Vec<Skew>,
    /// Every edge of the first solid, a box, has this radius.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rounded: Option<f64>,
    /// The extrudes only meet at faces, so each has to be written exactly where it is: a gap of
    /// a millionth would leave them apart.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub flush: bool,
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

impl Block {
    /// A plan for a part, with nothing in it yet.
    pub(crate) fn empty(solid: &Solid) -> Self {
        Block {
            solids: Vec::new(),
            lofts: Vec::new(),
            tubes: Vec::new(),
            mouldings: Vec::new(),
            tapered: Vec::new(),
            drafted: Vec::new(),
            skews: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            flush: false,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts: Vec::new(),
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: solid.lo,
            hi: solid.hi,
        }
    }
}

/// An outline carried along an axis, which adds material or removes it.
#[derive(Clone, Debug, PartialEq, Serialize)]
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
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Edges {
    pub convex: bool,
    pub round: bool,
    /// Sizes along the wall and across the cap.
    pub along: f64,
    pub across: f64,
    pub runs: Vec<Run>,
}

/// The edges of one cap.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Run {
    pub axis: Axis,
    pub height: f64,
    pub up: bool,
    pub pieces: Vec<Piece>,
    /// The extrude whose whole rim this is.
    pub rim_of: Option<usize>,
}

/// Holes of one size, drilled the same way from one plane.
#[derive(Clone, Debug, PartialEq, Serialize)]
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

/// The best plan over the three axes, and how many points it was checked at.
pub fn plan(found: &Recognised, solid: &Solid) -> Result<(Block, usize), String> {
    plan_with(found, solid, false)
}

/// The best plan that has a cut which runs along none of the axes.
pub fn skewed_plan(found: &Recognised, solid: &Solid) -> Result<(Block, usize), String> {
    let faces = 0..solid.part.faces.len();
    let axes = [Axis::X, Axis::Y, Axis::Z];
    let caps = |f: usize| axes.map(|a| matches!(solid.stance(f, a), Stance::Cap { .. }));
    let flat = |f: &usize| matches!(solid.part.faces[*f].surface, Surface::Plane { .. });
    if faces.filter(flat).all(|f| caps(f).contains(&true)) {
        return Err("no flat leans".into());
    }
    plan_with(found, solid, true)
}

fn plan_with(found: &Recognised, solid: &Solid, skews: bool) -> Result<(Block, usize), String> {
    let with = |broken: bool| Recognised {
        holes: whole_holes(found, solid, broken),
        ..found.clone()
    };
    let (found, all_found) = (&with(false), with(true));
    if solid.part.solids.len() != 1 {
        return Err("it isn't one solid".into());
    }
    solid.checkable()?;
    let mut checker = Checker::new(solid);
    checker.skews = skews;
    let checker = checker;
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
            let made = along_axis(
                found,
                solid,
                axis,
                keep_holes,
                stock,
                &checker,
                (&[], &[], &BTreeSet::new()),
            );
            // Checking takes most of the time, so leave a plan that is far from the best.
            if let (Ok(b), Some(best)) = (&made, lowest)
                && b.cost() > 1.5 * best
            {
                continue;
            }
            match made.and_then(|b| checker.finish(b)) {
                Ok((b, _)) if !checker.slopes_hold(&b) => {
                    why.push("a slope isn't clear of what stands beside it".into());
                }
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
    if !skews {
        // Few parts are boxes, so why one isn't says little.
        match boxed::plan(&all_found, solid, &checker).and_then(|b| checker.finish(b)) {
            Ok(b) => keep(b),
            Err(e) => crate::note_why("boxed", &e),
        }
        match loft::plan(&all_found, solid, &checker).and_then(|b| checker.finish(b)) {
            Ok(b) => keep(b),
            Err(e) => crate::note_why("loft", &e),
        }
        match turned::plan(&all_found, solid, &checker) {
            Ok(b) => keep(b),
            Err(e) => crate::note_why("turned", &e),
        }
        match tube::plan_block(&all_found, solid, &checker) {
            Ok(b) => keep(b),
            Err(e) => crate::note_why("tube_block", &e),
        }
        match sheet::plan(&all_found, solid, &checker).and_then(|b| checker.finish(b)) {
            Ok(b) => keep(b),
            Err(e) => crate::note_why("sheet", &e),
        }
    }
    // A bore that has a round is cut, so that the holes beside it can still be drilled.
    if best.is_none() && found.holes.iter().any(|h| rounded(h, solid)) {
        let mut found = found.clone();
        found.holes.retain(|h| !rounded(h, solid));
        for axis in [Axis::Z, Axis::Y, Axis::X] {
            let [lo, hi] = [solid.lo, solid.hi].map(|p| p[axis.index()]);
            for stock in [Stock::Profile, Stock::Bar, Stock::Plate { lo, hi }] {
                let nothing = (&[][..], &[][..], &BTreeSet::new());
                let made = along_axis(&found, solid, axis, true, stock, &checker, nothing);
                if let Ok(b) = made.and_then(|b| checker.finish(b))
                    && checker.slopes_hold(&b.0)
                    && best.as_ref().is_none_or(|(o, _)| b.0.cost() < o.cost())
                {
                    best = Some(b);
                }
            }
        }
    }
    if best.is_none() {
        best = with_tapered(found, solid, &checker);
    }
    // Round corners that lean are turned shapes of their own, unless the whole wall is one feature.
    if best.as_ref().is_none_or(|(b, _)| !b.turned.is_empty())
        && let Some(made) = draft::plan(&all_found, solid, &checker)
        && best
            .as_ref()
            .is_none_or(|(b, _)| made.0.cost() < b.cost() - 1e-9)
    {
        best = Some(made);
    }
    // Mitred corners are what is left once nothing simpler explains them.
    if best.is_none() {
        let faces =
            |f: &Recognised| -> Vec<_> { f.holes.iter().map(|h| h.faces.clone()).collect() };
        let more = faces(found) != faces(&all_found);
        best = [Some(found), more.then_some(&all_found)]
            .into_iter()
            .flatten()
            .find_map(|f| match moulding::plan(f, solid, &checker) {
                Ok(b) => Some(b),
                Err(e) => {
                    crate::note_why("moulding", &e);
                    None
                }
            });
    }
    if let Some((block, points)) = best {
        let (factored, changed) = checker.factor_slabs(block.clone());
        if changed {
            let mut refined = checker.loosened(factored);
            if dedup_cuts(&mut refined).is_ok()
                && let Ok(new_points) = checker.proved(&refined)
                && checker.slopes_hold(&refined)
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
    let best_err = why.swap_remove(0);
    crate::note_why(if skews { "block(skew)" } else { "block" }, &best_err);
    Err(best_err)
}

/// The simplest plan with cuts whose sides lean and meet in mitres, such as a chamfer that stops
/// short of the ends of its edge.
fn with_tapered(found: &Recognised, solid: &Solid, checker: &Checker) -> Option<(Block, usize)> {
    let (cuts, faces): (Vec<Loft>, Vec<BTreeSet<usize>>) = loft::cuts(solid).into_iter().unzip();
    if cuts.is_empty() {
        return None;
    }
    let taken: BTreeSet<usize> = faces.into_iter().flatten().collect();
    let mut best: Option<(Block, usize)> = None;
    for axis in [Axis::Z, Axis::Y, Axis::X] {
        let made = along_axis(
            found,
            solid,
            axis,
            true,
            Stock::Profile,
            checker,
            (&cuts, &[], &taken),
        );
        if let Ok(b) = made.and_then(|b| checker.finish(b))
            && best.as_ref().is_none_or(|o| b.0.cost() < o.0.cost() - 1e-9)
        {
            best = Some(b);
        }
    }
    best
}

/// A plan along an axis that has drafted features in it, whose faces are left out of the rest.
pub(crate) fn with_drafted(
    found: &Recognised,
    solid: &Solid,
    axis: Axis,
    drafted: &[Drafted],
    faces: &BTreeSet<usize>,
    checker: &Checker,
) -> Result<Block, String> {
    let taken = (&[][..], drafted, faces);
    along_axis(found, solid, axis, true, Stock::Profile, checker, taken)
}

fn along_axis(
    found: &Recognised,
    solid: &Solid,
    axis: Axis,
    all_holes: bool,
    stock: Stock,
    checker: &Checker,
    (tapered, drafted, taken): (&[Loft], &[Drafted], &BTreeSet<usize>),
) -> Result<Block, String> {
    let count = solid.part.faces.len();
    let mut claimed = taken.clone();
    let mut holes = Vec::new();
    let mut round = Vec::new();
    let drills: BTreeSet<usize> = found.holes.iter().flat_map(|h| h.faces.clone()).collect();
    for (t, faces) in turned(solid, &drills) {
        // What a drafted feature explains isn't a knob as well.
        if draft::explains(solid, taken, &faces) {
            continue;
        }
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
        if solids.is_empty() && drafted.is_empty() && !round.iter().any(|t| t.adds) {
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
            mouldings: Vec::new(),
            tapered: tapered.to_vec(),
            drafted: drafted.to_vec(),
            slants: Vec::new(),
            skews: Vec::new(),
            rounded: None,
            flush: false,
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
    let spanned = |b: Block| {
        let mut whole = b.clone();
        // Where a rim carries on smoothly, treating a piece of it treats all of it.
        if has_untreated_tangent_chain(&b, &b.edges, false)
            && span_windows(&mut whole)
            && checker.will_do(&whole)
        {
            return whole;
        }
        b
    };
    let first = finish(&own, &rims, &rest, false).map(spanned);
    if first.as_ref().is_ok_and(|b| checker.will_do(b)) {
        return first;
    }
    let (mut own2, mut rims2, mut rest2) = (own.clone(), rims.clone(), rest.clone());
    if sideways_islands(solid, axis, &mut own2, &mut rims2, &mut rest2, &claimed) {
        rims2.retain(|_, r| own2.contains(&r.wall));
        let second = finish(&own2, &rims2, &rest2, false);
        if second.as_ref().is_ok_and(|b| checker.will_do(b)) {
            return second;
        }
    }
    let (mut own_rp, mut rest_rp) = (own.clone(), rest.clone());
    if rim_piercers(solid, axis, &mut own_rp, &rims, &mut rest_rp) {
        let pierced = finish(&own_rp, &rims, &rest_rp, false);
        if pierced.as_ref().is_ok_and(|b| checker.will_do(b)) {
            return pierced;
        }
    }
    let (mut own_ww, mut rims_ww, mut rest_ww) = (own.clone(), rims.clone(), rest.clone());
    if wall_windows(solid, axis, &mut own_ww, &mut rims_ww, &mut rest_ww) {
        rims_ww.retain(|_, r| own_ww.contains(&r.wall));
        let windowed = finish(&own_ww, &rims_ww, &rest_ww, false).map(spanned);
        if windowed.as_ref().is_ok_and(|b| checker.is_right(b)) {
            return windowed;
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
        if third.as_ref().is_ok_and(|b| checker.will_do(b)) {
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
            if fourth.as_ref().is_ok_and(|b| checker.will_do(b)) {
                return fourth;
            }
        }
    }
    first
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
