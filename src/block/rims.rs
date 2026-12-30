//! Un-rimming: strips recognised chamfers and rounds from a solid, plans the sharp-edged part
//! that is left (by the usual planner or the split method), then puts the rims back as fillets
//! and chamfers and verifies the whole against the original solid.

use super::*;
use crate::Decompiled;
use crate::emit;
use crate::plan::{Body, Check, Plan, Style};
use crate::recognised;
use crate::solid;
use quiddity::Part;
use quiddity::kernel::brep::{Edge, Face};
use quiddity::kernel::geom::{Curve, Frame, Surface};

/// Maximum number of rim chains peeled from one solid.
const MAX_CHAINS: usize = 48;
/// Deterministic work budget (total faces validated across peel rounds) so unsuccessful
/// fallbacks stay bounded in cost.
pub(super) const MAX_PEEL_WORK: usize = 3_500;

/// Whether the solid contains `other3` faces that no block planner can handle (an off-axis
/// cone/torus, or many non-extruded 3D freeform faces beyond a 1–2 face revolved ogive/dome).
pub(super) fn has_unplannable_other3(solid: &Solid) -> bool {
    let axes = [Axis::X, Axis::Y, Axis::Z];
    let mut non_extruded_freeform = 0usize;
    for f in 0..solid.part.faces.len() {
        if !axes.iter().all(|&a| solid.stance(f, a) == Stance::Other) {
            continue;
        }
        match &solid.part.faces[f].surface {
            Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Sphere { .. } => {}
            Surface::Torus { frame, .. } | Surface::Cone { frame, .. } => {
                if axes.iter().all(|&a| frame.z[a.index()].abs() < 1. - 1e-6) {
                    return true;
                }
            }
            Surface::Freeform { surface, .. } => {
                if !axes.iter().any(|&a| {
                    crate::curve::Curve::of(surface, 0, direction(a), across(a), 0.1).is_some()
                }) {
                    non_extruded_freeform += 1;
                    if non_extruded_freeform >= 4 {
                        return true;
                    }
                }
            }
            _ => return true,
        }
    }
    false
}

/// Plan a solid by taking recognised rim chains off, planning the plain solid that remains,
/// putting the rims back as fillets/chamfers, and proving the result against the original solid.
pub fn unrimmed(
    name: &str,
    solid: &Solid,
    style: Style,
    orig_sha256: Option<&str>,
) -> Option<Decompiled> {
    if style == Style::Outline || solid.part.solids.len() != 1 || solid.checkable().is_err() {
        return None;
    }
    let read = solid.as_read();
    let start_part = read.as_ref().unwrap_or(&solid.part);
    let axes = [Axis::X, Axis::Y, Axis::Z];

    // Quick gate: reject solids containing faces no block planner can ever take (3D freeform
    // skins or off-axis cones/tori), and require at least one recognised rim face alongside
    // either an `other3` face or a 2-axis straight bevel.
    if has_unplannable_other3(solid) {
        return None;
    }
    let has_other3 = (0..solid.part.faces.len())
        .any(|f| axes.iter().all(|&a| solid.stance(f, a) == Stance::Other));
    let mut any_rim = false;
    let mut has_bevel = false;
    for f in 0..solid.part.faces.len() {
        for &a in &axes {
            if solid.stance(f, a) == Stance::Other
                && let Some(r) = solid.rim(f, a)
            {
                any_rim = true;
                if !r.round {
                    has_bevel = true;
                }
            }
        }
    }
    if !(has_other3 && any_rim) && !has_bevel {
        return None;
    }

    let mut cur_bytes = solid::extract(start_part, 0).ok()?;
    let mut cur_solid = Solid::new(quiddity::read_step(&cur_bytes).ok()?);
    if cur_solid.part.faces.len() > MAX_PEEL_WORK {
        return None;
    }
    let mut runs: Vec<RimRun> = Vec::new();

    // Recognise single-countersink holes once up front (only when cones exist) so we never
    // re-run full Quiddity recognition inside the peel loop.
    let kept_csk_holes: Vec<(Axis, P2, f64)> = if cur_solid
        .part
        .faces
        .iter()
        .any(|f| matches!(f.surface, Surface::Cone { .. }))
    {
        recognised::read_bytes(name, cur_bytes.clone())
            .ok()
            .map(|f| {
                whole_holes(&f, &cur_solid, false)
                    .into_iter()
                    .filter_map(|h| {
                        let inner_rims = h
                            .faces
                            .iter()
                            .filter(|&&hf| {
                                axes.iter().any(|&a| {
                                    cur_solid.stance(hf, a) == Stance::Other
                                        && cur_solid.rim(hf, a).is_some()
                                })
                            })
                            .count();
                        let has_other_rim = h.faces.iter().any(|&hf| {
                            cur_solid.neighbours(hf).into_iter().any(|n| {
                                !h.faces.contains(&n)
                                    && axes.iter().any(|&a| {
                                        cur_solid.stance(n, a) == Stance::Other
                                            && cur_solid.rim(n, a).is_some()
                                    })
                            })
                        });
                        if inner_rims > 1 || has_other_rim {
                            return None;
                        }
                        let ha = axes
                            .into_iter()
                            .find(|a| h.hole.axis[a.index()].abs() > 1. - 1e-6)?;
                        Some((ha, flatten(ha, h.hole.location), h.hole.diameter / 2.))
                    })
                    .collect()
            })
            .unwrap_or_default()
    } else {
        Vec::new()
    };

    let active_hole_faces = |solid: &Solid, runs: &[RimRun]| -> BTreeSet<usize> {
        if kept_csk_holes.is_empty() {
            return BTreeSet::new();
        }
        (0..solid.part.faces.len())
            .filter(|&f| {
                let Surface::Cone { frame, .. } = &solid.part.faces[f].surface else {
                    return false;
                };
                kept_csk_holes.iter().any(|&(ha, c2, hr)| {
                    frame.z[ha.index()].abs() > 1. - 1e-6
                        && crate::flat::near(flatten(ha, frame.origin), c2)
                        && !runs.iter().any(|rr| run_touches_circle(rr, ha, c2, hr))
                })
            })
            .collect()
    };

    let mut peel_work = 0usize;
    let try_plan_and_restore =
        |cur_bytes: &Vec<u8>, cur_solid: &Solid, runs: &[RimRun]| -> Option<Decompiled> {
            if runs.is_empty() {
                return None;
            }
            // Cheap check before expensive recognition/planning: if unpeeled `other3` rim
            // cones/tori still span >= 2 distinct axes, neither single-axis planners nor
            // `cells::plan` can handle the remaining solid.
            let mut rem_other3_rim_axes = 0u8;
            for f in 0..cur_solid.part.faces.len() {
                if !axes
                    .iter()
                    .all(|&a| cur_solid.stance(f, a) == Stance::Other)
                {
                    continue;
                }
                if !matches!(
                    cur_solid.part.faces[f].surface,
                    Surface::Torus { .. } | Surface::Cone { .. }
                ) {
                    continue;
                }
                for &a in &axes {
                    if cur_solid.rim(f, a).is_some() {
                        rem_other3_rim_axes |= 1 << a.index();
                    }
                }
            }
            if rem_other3_rim_axes.count_ones() >= 2 {
                return None;
            }

            let fnd_plain = recognised::read_bytes(name, cur_bytes.clone()).ok()?;
            let plain_part_for_lie = quiddity::read_step(cur_bytes).ok()?;
            let mut candidates: Vec<(Plan, bool)> = Vec::new();
            if let Ok(done) = crate::as_it_lies(
                name,
                cur_bytes.clone(),
                Solid::new(plain_part_for_lie),
                style,
            ) && done.plan.threads.is_empty()
                && matches!(done.plan.body, Body::Block(_))
            {
                candidates.push((done.plan, false));
            }
            if candidates.is_empty()
                && let Ok(plan) = crate::plan::skewed(&fnd_plain, cur_solid)
            {
                candidates.push((plan, true));
            }
            if let Ok(plan) = crate::plan::pieced(&fnd_plain, cur_solid) {
                candidates.push((plan, false));
            }

            let mut rev_runs = runs.to_vec();
            rev_runs.reverse();

            for (mut plan, from_skewed) in candidates {
                let Body::Block(ref mut blk) = plan.body else {
                    continue;
                };
                promote_rimmed_holes(blk, &rev_runs);
                blk.lo = solid.lo;
                blk.hi = solid.hi;

                let new_edges = collect_edges(rev_runs.clone());
                let no_cuts = blk.cuts.is_empty() && blk.skews.is_empty();
                let mut attempts: Vec<(Block, bool)> = Vec::new();
                if no_cuts && blk.edges.is_empty() {
                    let mut b = (**blk).clone();
                    merge_edges(&mut b.edges, new_edges.clone());
                    attempts.push((b, false));
                } else {
                    let mut b_cut = (**blk).clone();
                    merge_edges(&mut b_cut.cut_edges, new_edges.clone());
                    attempts.push((b_cut, true));
                    let mut b_ed = (**blk).clone();
                    merge_edges(&mut b_ed.edges, new_edges.clone());
                    attempts.push((b_ed, false));
                }

                for (cand, cut_stage) in attempts {
                    if let Some(pts) =
                        accept_restored(solid, &cand, &new_edges, cut_stage, from_skewed)
                    {
                        **blk = cand;
                        plan.check = Check::Points(pts);
                        if let Some(sha) = orig_sha256 {
                            plan.source_sha256 = sha.to_string();
                        }
                        let source = emit::part(&plan);
                        return Some(Decompiled {
                            plan,
                            source,
                            upright: None,
                            copy_of: None,
                        });
                    }
                }
            }
            None
        };

    // Stage 1: peel `other3`-covering rim chains (tori, cones, rim-corner spheres).
    // Stage 2 (if Stage 1 did not produce a proved plan): also peel clean 2-axis straight bevels
    // when they unblock planning.
    for other3_only in [true, false] {
        let mut hit_budget = false;
        let runs_before = runs.len();
        while runs.len() < MAX_CHAINS {
            let hole_faces = active_hole_faces(&cur_solid, &runs);
            let cands = candidate_chains(&cur_solid, &hole_faces, other3_only);
            if cands.is_empty() {
                break;
            }
            let cost = cur_solid.part.faces.len();
            if peel_work + cost > MAX_PEEL_WORK {
                hit_budget = true;
                break;
            }
            let room = MAX_CHAINS - runs.len();
            if let Some((nb, np, batch_runs)) =
                strip_batch(&cur_solid, &cands, room, &mut peel_work, &mut hit_budget)
            {
                runs.extend(batch_runs);
                cur_bytes = nb;
                cur_solid = Solid::new(np);
                continue;
            }
            if hit_budget {
                break;
            }
            let mut stripped_one = false;
            for (ax, comp, r0) in cands {
                if peel_work + cost > MAX_PEEL_WORK {
                    hit_budget = true;
                    break;
                }
                peel_work += cost;
                if let Some((nb, np, run)) = strip_one_chain(&cur_solid, ax, &comp, r0) {
                    runs.push(run);
                    cur_bytes = nb;
                    cur_solid = Solid::new(np);
                    stripped_one = true;
                    break;
                }
            }
            if hit_budget || !stripped_one {
                break;
            }
        }
        if !hit_budget && runs.len() >= MAX_CHAINS {
            let hole_faces = active_hole_faces(&cur_solid, &runs);
            if !candidate_chains(&cur_solid, &hole_faces, other3_only).is_empty() {
                hit_budget = true;
            }
        }
        if hit_budget {
            return None;
        }
        if runs.len() > runs_before
            && let Some(done) = try_plan_and_restore(&cur_bytes, &cur_solid, &runs)
        {
            return Some(done);
        }
    }

    None
}

/// Centralized final acceptance for a restored block: preserves every guard of the originating
/// planner (including skew guards whenever `from_skewed` or `!cand.skews.is_empty()`), checks
/// notch clearance on restored rims, and proves against the original solid.
pub(super) fn accept_restored(
    orig_solid: &Solid,
    cand: &Block,
    restored: &[Edges],
    cut_stage: bool,
    from_skewed: bool,
) -> Option<usize> {
    if has_notched_restored_rim(cand, restored, cut_stage) {
        return None;
    }
    let mut checker = Checker::new(orig_solid);
    checker.skews = from_skewed || !cand.skews.is_empty();
    let pts = checker.proved(cand).ok()?;
    (checker.slopes_hold(cand) && checker.skews_are_clear(cand, &cand.skews)).then_some(pts)
}

/// Whether an earlier cut or notch in the stock slices across or intrudes into the cap-face
/// blend footprint of a restored convex rim, preventing PartUp from building the blend.
pub(super) fn has_notched_restored_rim(block: &Block, restored: &[Edges], cut_stage: bool) -> bool {
    let memo = Ends::default();
    for e in restored.iter().filter(|e| e.convex) {
        for r in &e.runs {
            let down = if r.up { -1. } else { 1. };
            let eps_z = (2e-3_f64).min(0.1 * e.along);
            let cap_holds = |q: P2| {
                before_edges(
                    block,
                    cut_stage,
                    lift(r.axis, q, r.height + down * eps_z),
                    &memo,
                )
            };
            let is_open = |p: &Piece, pt: P2| {
                !crate::flat::near(p.start, p.end)
                    && !r.pieces.iter().any(|o| {
                        !std::ptr::eq(o, p)
                            && (crate::flat::near(o.start, pt) || crate::flat::near(o.end, pt))
                    })
            };
            for p in r.pieces.iter().filter(|p| p.curve == 0) {
                let band_states = |s: f64| {
                    let q = p.at(s);
                    let t = piece_tangent(p, q)?;
                    let n_in = [-t[1], t[0]];
                    let mut states = [None; 7];
                    for (idx, f) in [0.05, 0.15, 0.30, 0.50, 0.70, 0.85, 0.95]
                        .into_iter()
                        .enumerate()
                    {
                        states[idx] = cap_holds([
                            q[0] + n_in[0] * f * e.across,
                            q[1] + n_in[1] * f * e.across,
                        ]);
                    }
                    Some(states)
                };
                // 1. Check whether the inward cap strip crosses air then solid (a slit/notch
                //    inside the blend width).
                for s in [0.02, 0.1, 0.5, 0.9, 0.98] {
                    let Some(st) = band_states(s) else {
                        continue;
                    };
                    let mut seen_true = false;
                    let mut seen_gap = false;
                    for v in st {
                        match v {
                            Some(true) if seen_gap => return true,
                            Some(true) => seen_true = true,
                            Some(false) if seen_true => seen_gap = true,
                            _ => {}
                        }
                    }
                }
                // 2. Check whether the inward blend ray at an open endpoint exits the cap face
                //    into a slot/cutout and then re-enters solid on the far side within `across`.
                //    A perpendicular slot wide/deep enough for the blend runs parallel to `n_in`
                //    and never crosses air back into solid; an oblique narrow notch does.
                const END_FRACS: [f64; 17] = [
                    0.002, 0.005, 0.01, 0.02, 0.035, 0.06, 0.10, 0.16, 0.24, 0.34, 0.45, 0.56,
                    0.67, 0.78, 0.88, 0.95, 1.0,
                ];
                for pt in [p.start, p.end] {
                    if !is_open(p, pt) {
                        continue;
                    }
                    let Some(t_edge) = piece_tangent(p, pt) else {
                        continue;
                    };
                    let n_in = [-t_edge[1], t_edge[0]];
                    let mut saw_air = false;
                    for f in END_FRACS {
                        let q = [
                            pt[0] + n_in[0] * f * e.across,
                            pt[1] + n_in[1] * f * e.across,
                        ];
                        match cap_holds(q) {
                            Some(false) => saw_air = true,
                            Some(true) if saw_air => return true,
                            _ => {}
                        }
                    }
                }
            }
        }
    }
    false
}

fn run_touches_circle(rr: &RimRun, ha: Axis, c2: P2, hr: f64) -> bool {
    rr.axis == ha
        && rr.pieces.iter().any(|p| {
            p.bow.is_some_and(|b| crate::flat::near(b.centre, c2))
                && p.radius().is_some_and(|r| (r - hr).abs() < JOIN)
        })
}

/// Any plain hole whose cylindrical wall has a stripped rim must be cut before `cut_edges`
/// (as a circular prism cut in `block.cuts`) because `block.holes` are drilled after `cut_edges`.
pub(super) fn promote_rimmed_holes(blk: &mut Block, runs: &[RimRun]) {
    let mut kept_holes = Vec::new();
    for h_ent in std::mem::take(&mut blk.holes) {
        let h_ax = [Axis::X, Axis::Y, Axis::Z]
            .into_iter()
            .find(|a| h_ent.into[a.index()].abs() > 1. - 1e-6);
        let plain_cyl =
            h_ent.counterbore.is_none() && h_ent.countersink.is_none() && h_ent.point.is_none();
        let mut rem_at = Vec::new();
        for at in h_ent.at {
            let touched = plain_cyl
                && h_ax.is_some_and(|ha| {
                    let c2 = flatten(ha, at);
                    let hr = h_ent.diameter / 2.;
                    runs.iter().any(|rr| run_touches_circle(rr, ha, c2, hr))
                });
            if touched {
                let ha = h_ax.unwrap();
                let c2 = flatten(ha, at);
                let hr = h_ent.diameter / 2.;
                let z0 = at[ha.index()];
                let rim_heights: Vec<f64> = runs
                    .iter()
                    .filter(|rr| run_touches_circle(rr, ha, c2, hr))
                    .map(|rr| rr.rim.height)
                    .collect();
                let min_h = rim_heights.iter().copied().fold(f64::INFINITY, f64::min);
                let max_h = rim_heights
                    .iter()
                    .copied()
                    .fold(f64::NEG_INFINITY, f64::max);
                let disc_clear = |t: f64| {
                    let pts = [
                        c2,
                        [c2[0] + hr, c2[1]],
                        [c2[0] - hr, c2[1]],
                        [c2[0], c2[1] + hr],
                        [c2[0], c2[1] - hr],
                    ];
                    pts.iter().all(|&q| !blk.stock_holds(lift(ha, q, t)))
                };
                let (lo, hi) = if max_h - min_h > JOIN {
                    let pad = (0.25 * (max_h - min_h)).min(0.5);
                    let lo = if disc_clear(min_h - pad) {
                        min_h - pad
                    } else {
                        min_h
                    };
                    let hi = if disc_clear(max_h + pad) {
                        max_h + pad
                    } else {
                        max_h
                    };
                    (lo, hi)
                } else if let Some(d) = h_ent.depth {
                    let pad = (0.25 * d).min(0.5);
                    if h_ent.into[ha.index()] > 0. {
                        let lo = if disc_clear(z0 - pad) { z0 - pad } else { z0 };
                        (lo, z0 + d)
                    } else {
                        let hi = if disc_clear(z0 + pad) { z0 + pad } else { z0 };
                        (z0 - d, hi)
                    }
                } else {
                    (blk.lo[ha.index()] - 1., blk.hi[ha.index()] + 1.)
                };
                let start = [c2[0] + hr, c2[1]];
                let circle = Loop {
                    pieces: vec![Piece {
                        start,
                        end: start,
                        bow: Some(Bow {
                            centre: c2,
                            ccw: true,
                        }),
                        curve: 0,
                    }],
                };
                blk.cuts.push(Prism {
                    adds: false,
                    axis: ha,
                    lo,
                    hi,
                    named: circle.named(),
                    outline: circle,
                    voids: Vec::new(),
                });
            } else {
                rem_at.push(at);
            }
        }
        if !rem_at.is_empty() {
            kept_holes.push(Holes {
                at: rem_at,
                ..h_ent
            });
        }
    }
    blk.holes = kept_holes;
}

pub(super) type ChainCand = (Axis, BTreeSet<usize>, Rim);

/// Candidate clean rim chains ordered cleanest-first. When `other3_only` is true, only chains
/// covering at least one `Stance::Other`-on-all-3-axes face are returned; otherwise clean 2-axis
/// straight bevel chains are also returned.
pub(super) fn candidate_chains(
    solid: &Solid,
    hole_faces: &BTreeSet<usize>,
    other3_only: bool,
) -> Vec<ChainCand> {
    let axes = [Axis::X, Axis::Y, Axis::Z];
    let nfaces = solid.part.faces.len();
    let other3: BTreeSet<usize> = (0..nfaces)
        .filter(|&f| {
            !hole_faces.contains(&f) && axes.iter().all(|&a| solid.stance(f, a) == Stance::Other)
        })
        .collect();
    if other3_only && other3.is_empty() {
        return Vec::new();
    }
    let mut cands: Vec<((usize, usize, usize, usize), ChainCand)> = Vec::new();
    for a in axes {
        let mut rims = BTreeMap::new();
        for f in 0..nfaces {
            if !hole_faces.contains(&f)
                && solid.stance(f, a) == Stance::Other
                && let Some(r) = solid.rim(f, a)
            {
                rims.insert(f, r);
            }
        }
        let mut corners = BTreeSet::new();
        for f in 0..nfaces {
            if !hole_faces.contains(&f)
                && solid.stance(f, a) == Stance::Other
                && !rims.contains_key(&f)
                && solid.is_rim_corner(f, a, &rims)
            {
                corners.insert(f);
            }
        }
        let mut left: BTreeSet<usize> = rims
            .keys()
            .copied()
            .chain(corners.iter().copied())
            .collect();
        while let Some(first) = left.pop_first() {
            let Some(&r0) = rims.get(&first).or_else(|| {
                solid
                    .neighbours(first)
                    .into_iter()
                    .find_map(|n| rims.get(&n))
            }) else {
                continue;
            };
            let mut comp = BTreeSet::from([first]);
            let mut stack = vec![first];
            while let Some(u) = stack.pop() {
                for n in solid.neighbours(u) {
                    if !left.contains(&n) {
                        continue;
                    }
                    let ok = if let Some(rn) = rims.get(&n) {
                        rn.up == r0.up
                            && rn.convex == r0.convex
                            && rn.round == r0.round
                            && (rn.height - r0.height).abs() < JOIN
                            && (rn.along - r0.along).abs() < JOIN
                            && (rn.across - r0.across).abs() < JOIN
                    } else {
                        corners.contains(&n)
                    };
                    if ok {
                        left.remove(&n);
                        comp.insert(n);
                        stack.push(n);
                    }
                }
            }
            let c3 = comp.iter().filter(|f| other3.contains(f)).count();
            if other3_only && c3 == 0 {
                continue;
            }
            if !other3_only && c3 == 0 && r0.round {
                continue;
            }
            let foot = if r0.up == r0.convex {
                r0.height - r0.along
            } else {
                r0.height + r0.along
            };
            let mut ends = 0usize;
            let mut oth = 0usize;
            for &f in &comp {
                for n in solid.neighbours(f) {
                    if comp.contains(&n) {
                        continue;
                    }
                    match solid.stance(n, a) {
                        Stance::Cap { height, up }
                            if (height - r0.height).abs() < JOIN && up == r0.up => {}
                        Stance::Wall => {
                            let is_foot = solid.shared_edges(f, n).iter().any(|&e| {
                                solid.part.edges[e]
                                    .samples
                                    .iter()
                                    .all(|p| (p[a.index()] - foot).abs() < JOIN)
                            });
                            if !is_foot {
                                ends += 1;
                            }
                        }
                        _ => {
                            oth += 1;
                        }
                    }
                }
            }
            if oth == 0 {
                let key = if other3_only {
                    (0, usize::from(ends > 0), usize::MAX - c3, comp.len())
                } else {
                    (
                        usize::from(c3 == 0),
                        usize::from(ends > 0),
                        usize::from(r0.round),
                        usize::MAX - comp.len(),
                    )
                };
                cands.push((key, (a, comp, r0)));
            }
        }
    }
    cands.sort_by_key(|c| c.0);
    cands.into_iter().map(|(_, cand)| cand).collect()
}

fn line_edge(a: V3, b: V3, va: usize, vb: usize) -> Option<Edge> {
    let d = sub(b, a);
    let dir = unit(d)?;
    Some(Edge::new(
        Curve::Line { origin: a, dir },
        a,
        b,
        (va, vb),
        true,
        vec![a, b],
    ))
}

/// Horizontal edge on `z = height` from `a` to `b` lying on vertical face `end_face` (a plane or
/// cylinder parallel to `axis`), guided by the original end edge's midpoint `mid_hint`.
fn horiz_end_edge(
    end_face: &Face,
    axis: Axis,
    height: f64,
    (va, a): (usize, V3),
    (vb, b): (usize, V3),
    mid_hint: V3,
) -> Option<Edge> {
    match &end_face.surface {
        Surface::Plane { .. } => line_edge(a, b, va, vb),
        Surface::Cylinder { frame, radius } => {
            let c2 = flatten(axis, frame.origin);
            let centre = lift(axis, c2, height);
            let r_a = sub(a, centre);
            let r_b = sub(b, centre);
            if (norm(r_a) - *radius).abs() > 1e-4 || (norm(r_b) - *radius).abs() > 1e-4 {
                return None;
            }
            let x = unit(r_a)?;
            let z = direction(axis);
            let y = cross(z, x);
            let ang = |p: V3| {
                let d = sub(p, centre);
                dot(d, y).atan2(dot(d, x)).rem_euclid(std::f64::consts::TAU)
            };
            let t_b = ang(b);
            let t_m = ang(lift(axis, flatten(axis, mid_hint), height));
            if t_b < 1e-6 || (std::f64::consts::TAU - t_b) < 1e-6 {
                return None;
            }
            // Choose sense so `mid_hint` lies on the arc between `a` (angle 0) and `b` (angle t_b).
            let ccw = t_m > 0. && t_m < t_b;
            let sweep = if ccw {
                t_b
            } else {
                t_b - std::f64::consts::TAU
            };
            let samples: Vec<V3> = (0..=8)
                .map(|k| {
                    let t = sweep * f64::from(k) / 8.;
                    add(
                        centre,
                        add(scale(x, *radius * t.cos()), scale(y, *radius * t.sin())),
                    )
                })
                .collect();
            let frame = Frame::new(centre, x, y, z);
            Some(Edge::new(
                Curve::Circle {
                    frame,
                    radius: *radius,
                },
                a,
                b,
                (va, vb),
                ccw,
                samples,
            ))
        }
        _ => None,
    }
}

pub(super) fn cancel_backtracks(loop_edges: &mut Vec<(usize, bool)>) {
    let mut changed = true;
    while changed && loop_edges.len() >= 2 {
        changed = false;
        let mut i = 0;
        while i + 1 < loop_edges.len() {
            if loop_edges[i].0 == loop_edges[i + 1].0 && loop_edges[i].1 != loop_edges[i + 1].1 {
                loop_edges.drain(i..=i + 1);
                changed = true;
            } else {
                i += 1;
            }
        }
        if loop_edges.len() >= 2 {
            let last = loop_edges.len() - 1;
            if loop_edges[0].0 == loop_edges[last].0 && loop_edges[0].1 != loop_edges[last].1 {
                loop_edges.pop();
                loop_edges.remove(0);
                changed = true;
            }
        }
    }
}

fn foot_edge_piece(solid: &Solid, axis: Axis, e_id: usize, wall: usize) -> Option<Piece> {
    let edge = &solid.part.edges[e_id];
    let (a, b) = (flatten(axis, edge.start), flatten(axis, edge.end));
    let mut piece = match &edge.curve {
        Curve::Line { .. } => {
            if crate::flat::near(a, b) {
                return None;
            }
            Piece::line(a, b)
        }
        Curve::Circle { frame, .. } => {
            let centre = flatten(axis, frame.origin);
            if edge.vertices.0 == edge.vertices.1 || crate::flat::near(a, b) {
                Piece {
                    start: a,
                    end: a,
                    bow: Some(Bow { centre, ccw: true }),
                    curve: 0,
                }
            } else {
                let mid = if edge.samples.len() >= 3 {
                    edge.samples[edge.samples.len() / 2]
                } else {
                    edge.midpoint()
                };
                crate::sheet::arc(a, b, flatten(axis, mid), centre)
            }
        }
        _ => return None,
    };

    // Orient so material is on the left (outward normal on the right).
    let (p_out, n_out) = solid.outward(wall)?;
    let m3 = if edge.samples.len() >= 3 {
        edge.samples[edge.samples.len() / 2]
    } else {
        edge.midpoint()
    };
    let n3 = match &solid.part.faces[wall].surface {
        Surface::Plane { .. } => n_out,
        Surface::Cylinder { frame, .. } => {
            let rad = |p: V3| {
                let d = sub(p, frame.origin);
                sub(d, scale(frame.z, dot(d, frame.z)))
            };
            let sign = dot(rad(p_out), n_out).signum();
            scale(unit(rad(m3))?, sign)
        }
        _ => return None,
    };
    let n2 = flatten(axis, n3);
    let m2 = piece.at(0.5);
    let t2 = piece_tangent(&piece, m2)?;
    if t2[0] * n2[1] - t2[1] * n2[0] > 0. {
        piece = piece.reversed();
    }
    Some(piece)
}

/// Mutable B-rep working state shared across a batch of mutually-disjoint rim peels.
struct PeelState {
    faces: Vec<Face>,
    edges: Vec<Edge>,
    next_vid: usize,
    removed: BTreeSet<usize>,
    /// Faces whose walls/ends were modified or removed (cannot be touched by another chain in the
    /// same batch).
    locked_faces: BTreeSet<usize>,
    /// Cap faces touched only on specific loops (other chains may edit distinct loops on the same
    /// cap face, but cannot remove or modify that cap as a wall/end).
    cap_faces: BTreeSet<usize>,
    locked_loops: BTreeSet<(usize, usize)>,
}

impl PeelState {
    fn new(part: &Part) -> Self {
        let next_vid = 1 + part
            .edges
            .iter()
            .map(|e| e.vertices.0.max(e.vertices.1))
            .max()
            .unwrap_or(0);
        Self {
            faces: part.faces.clone(),
            edges: part.edges.clone(),
            next_vid,
            removed: BTreeSet::new(),
            locked_faces: BTreeSet::new(),
            cap_faces: BTreeSet::new(),
            locked_loops: BTreeSet::new(),
        }
    }

    fn finish(self, part: &Part, grow: bool) -> Option<(Vec<u8>, Part)> {
        let kept_faces: Vec<Face> = self
            .faces
            .into_iter()
            .enumerate()
            .filter(|(idx, _)| !self.removed.contains(idx))
            .map(|(_, f)| f)
            .collect();
        crate::lean::read_back_checked(part, kept_faces, self.edges, grow)
    }
}

/// Try peeling a batch of mutually-disjoint, same-convexity rim chains in a single STEP
/// round-trip and validation. Returns `None` if fewer than 2 chains fit, validation fails, or the
/// chain/work budget would be exceeded (setting `*hit_budget = true` in that case).
pub(super) fn strip_batch(
    solid: &Solid,
    cands: &[ChainCand],
    limit: usize,
    peel_work: &mut usize,
    hit_budget: &mut bool,
) -> Option<(Vec<u8>, Part, Vec<RimRun>)> {
    if cands.len() < 2 || limit < 2 {
        return None;
    }
    let cost = solid.part.faces.len();
    if *peel_work + cost > MAX_PEEL_WORK {
        *hit_budget = true;
        return None;
    }
    let convex = cands[0].2.convex;
    let mut state = PeelState::new(&solid.part);
    let mut runs = Vec::new();
    for (ax, comp, r0) in cands {
        if r0.convex != convex {
            continue;
        }
        if let Some(run) = apply_chain(solid, *ax, comp, *r0, &mut state) {
            runs.push(run);
            if runs.len() > limit {
                *hit_budget = true;
                return None;
            }
        }
    }
    if runs.len() < 2 {
        return None;
    }
    *peel_work += cost;
    let (bytes, after) = state.finish(&solid.part, convex)?;
    Some((bytes, after, runs))
}

fn strip_one_chain(
    solid: &Solid,
    axis: Axis,
    comp: &BTreeSet<usize>,
    r0: Rim,
) -> Option<(Vec<u8>, Part, RimRun)> {
    let mut state = PeelState::new(&solid.part);
    let run = apply_chain(solid, axis, comp, r0, &mut state)?;
    let (bytes, after) = state.finish(&solid.part, r0.convex)?;
    Some((bytes, after, run))
}

fn apply_chain(
    solid: &Solid,
    axis: Axis,
    comp: &BTreeSet<usize>,
    r0: Rim,
    state: &mut PeelState,
) -> Option<RimRun> {
    let part = &solid.part;
    let i = axis.index();
    let foot = if r0.up == r0.convex {
        r0.height - r0.along
    } else {
        r0.height + r0.along
    };
    let shift = r0.height - foot;
    let mut shift_vec = [0.; 3];
    shift_vec[i] = shift;

    let at_z = |p: V3, z: f64| (p[i] - z).abs() < JOIN;
    let edge_at_z = |e: usize, z: f64| {
        let ed = &part.edges[e];
        at_z(ed.start, z) && at_z(ed.end, z) && ed.samples.iter().all(|p| at_z(*p, z))
    };

    let mut cap_edges: BTreeMap<usize, usize> = BTreeMap::new();
    let mut foot_edges: BTreeMap<usize, usize> = BTreeMap::new();
    let mut end_edges: BTreeMap<usize, usize> = BTreeMap::new();

    for &f in comp {
        for &(e, _) in part.faces[f].loops.iter().flat_map(|l| &l.edges) {
            let ef = solid.edge_faces(e);
            if ef.len() != 2 {
                return None;
            }
            let other = if ef[0] == f { ef[1] } else { ef[0] };
            if comp.contains(&other) {
                continue;
            }
            if matches!(solid.stance(other, axis), Stance::Cap { height, up } if (height - r0.height).abs() < JOIN && up == r0.up)
                && edge_at_z(e, r0.height)
            {
                cap_edges.insert(e, other);
            } else if solid.stance(other, axis) == Stance::Wall && edge_at_z(e, foot) {
                foot_edges.insert(e, other);
            } else if matches!(
                part.faces[other].surface,
                Surface::Plane { .. } | Surface::Cylinder { .. }
            ) && solid.stance(other, axis) == Stance::Wall
            {
                let ed = &part.edges[e];
                let spans = (at_z(ed.start, foot) && at_z(ed.end, r0.height))
                    || (at_z(ed.start, r0.height) && at_z(ed.end, foot));
                if spans {
                    end_edges.insert(e, other);
                } else {
                    return None;
                }
            } else {
                return None;
            }
        }
    }

    if foot_edges.is_empty() || cap_edges.is_empty() {
        return None;
    }
    let caps: BTreeSet<usize> = cap_edges.values().copied().collect();
    if caps.len() != 1 {
        return None;
    }
    let cap_face = *caps.first()?;
    let wall_faces: BTreeSet<usize> = foot_edges.values().copied().collect();
    let end_face_set: BTreeSet<usize> = end_edges.values().copied().collect();

    // Verify this chain is completely disjoint from any chain already applied in `state`.
    let lp_idx = state.faces[cap_face]
        .loops
        .iter()
        .position(|lp| lp.edges.iter().any(|(e, _)| cap_edges.contains_key(e)))?;
    if state.locked_faces.contains(&cap_face) || state.locked_loops.contains(&(cap_face, lp_idx)) {
        return None;
    }
    let mut touch_non_cap = comp.clone();
    touch_non_cap.extend(&wall_faces);
    touch_non_cap.extend(&end_face_set);
    if touch_non_cap.contains(&cap_face)
        || touch_non_cap
            .iter()
            .any(|f| state.locked_faces.contains(f) || state.cap_faces.contains(f))
    {
        return None;
    }

    let mut pieces = Vec::new();
    for (&e_id, &wall) in &foot_edges {
        pieces.push(foot_edge_piece(solid, axis, e_id, wall)?);
    }
    let run = RimRun {
        rim: r0,
        axis,
        pieces,
        rim_of: None,
    };

    // Work on a local copy of only the new edges/loops until all fallible geometry checks pass,
    // so a failed `apply_chain` leaves `state` untouched.
    let mut new_edges_added: Vec<Edge> = Vec::new();
    let base_edge_len = state.edges.len();
    let mut next_vid = state.next_vid;
    let orig_edges = &part.edges;

    let mut foot_vpos: BTreeMap<usize, V3> = BTreeMap::new();
    for &e_id in foot_edges.keys() {
        let ed = &orig_edges[e_id];
        foot_vpos.insert(ed.vertices.0, ed.start);
        foot_vpos.insert(ed.vertices.1, ed.end);
    }

    let mut end_info: BTreeMap<usize, (usize, usize, V3, V3)> = BTreeMap::new();
    let mut foot_end_edge: BTreeMap<usize, usize> = BTreeMap::new();
    for &e_id in end_edges.keys() {
        let ed = &orig_edges[e_id];
        let mid_hint = if ed.samples.len() >= 3 {
            ed.samples[ed.samples.len() / 2]
        } else {
            ed.midpoint()
        };
        let (vf, vc, pc) = if at_z(ed.start, foot) && at_z(ed.end, r0.height) {
            (ed.vertices.0, ed.vertices.1, ed.end)
        } else {
            (ed.vertices.1, ed.vertices.0, ed.start)
        };
        if !foot_vpos.contains_key(&vf) {
            return None;
        }
        if foot_end_edge.insert(vf, e_id).is_some() {
            return None;
        }
        end_info.insert(e_id, (vf, vc, pc, mid_hint));
    }

    let mut v_sharp: BTreeMap<usize, usize> = BTreeMap::new();
    let mut v_vert: BTreeMap<usize, usize> = BTreeMap::new();
    let mut end_horiz: BTreeMap<usize, Option<usize>> = BTreeMap::new();

    for (&vf, &p_foot) in &foot_vpos {
        let p_sharp = add(p_foot, shift_vec);
        let is_pure_circle = end_edges.is_empty()
            && foot_edges.len() == 1
            && {
                let only_e = *foot_edges.keys().next()?;
                orig_edges[only_e].vertices.0 == vf && orig_edges[only_e].vertices.1 == vf
            }
            && !orig_edges.iter().enumerate().any(|(ei, ed)| {
                !foot_edges.contains_key(&ei)
                    && !cap_edges.contains_key(&ei)
                    && (ed.vertices.0 == vf || ed.vertices.1 == vf)
                    && solid.edge_faces(ei).iter().any(|f| !comp.contains(f))
            });
        if is_pure_circle {
            let vs = next_vid;
            next_vid += 1;
            v_sharp.insert(vf, vs);
            continue;
        }
        if let Some(&e_end) = foot_end_edge.get(&vf) {
            let (_, vc, p_cap, mid_hint) = end_info[&e_end];
            if norm(sub(p_sharp, p_cap)) < 1e-5 {
                v_sharp.insert(vf, vc);
                let ev = base_edge_len + new_edges_added.len();
                new_edges_added.push(line_edge(p_foot, p_cap, vf, vc)?);
                v_vert.insert(vf, ev);
                end_horiz.insert(e_end, None);
            } else {
                let vs = next_vid;
                next_vid += 1;
                v_sharp.insert(vf, vs);
                let ev = base_edge_len + new_edges_added.len();
                new_edges_added.push(line_edge(p_foot, p_sharp, vf, vs)?);
                v_vert.insert(vf, ev);
                let end_f = end_edges[&e_end];
                let eh = base_edge_len + new_edges_added.len();
                new_edges_added.push(horiz_end_edge(
                    &part.faces[end_f],
                    axis,
                    r0.height,
                    (vs, p_sharp),
                    (vc, p_cap),
                    mid_hint,
                )?);
                end_horiz.insert(e_end, Some(eh));
            }
        } else {
            let vs = next_vid;
            next_vid += 1;
            v_sharp.insert(vf, vs);
            let ev = base_edge_len + new_edges_added.len();
            new_edges_added.push(line_edge(p_foot, p_sharp, vf, vs)?);
            v_vert.insert(vf, ev);
        }
    }

    let mut foot_to_sharp: BTreeMap<usize, usize> = BTreeMap::new();
    for &e_foot in foot_edges.keys() {
        let (v0, v1) = orig_edges[e_foot].vertices;
        let mut new_e = crate::deep::shifted(&orig_edges[e_foot], shift_vec)?;
        new_e.vertices = (v_sharp[&v0], v_sharp[&v1]);
        let id = base_edge_len + new_edges_added.len();
        new_edges_added.push(new_e);
        foot_to_sharp.insert(e_foot, id);
    }

    let edge_verts = |e: usize| -> (usize, usize) {
        if e < base_edge_len {
            state.edges[e].vertices
        } else {
            new_edges_added[e - base_edge_len].vertices
        }
    };
    let start_v = |(e, fwd): (usize, bool)| {
        let (v0, v1) = edge_verts(e);
        if fwd { v0 } else { v1 }
    };
    let end_v = |(e, fwd): (usize, bool)| {
        let (v0, v1) = edge_verts(e);
        if fwd { v1 } else { v0 }
    };

    type FaceLoopsUpdate = (usize, Vec<Vec<(usize, bool)>>);
    let mut cap_repl: Vec<(usize, bool)> = Vec::new();
    let mut updated_walls: Vec<FaceLoopsUpdate> = Vec::new();
    for &w in &wall_faces {
        let mut new_loops = Vec::with_capacity(state.faces[w].loops.len());
        for lp in &state.faces[w].loops {
            let mut new_edges = Vec::with_capacity(lp.edges.len() + 4);
            for &(e, fwd) in &lp.edges {
                if foot_edges.get(&e) == Some(&w) {
                    let (v0, v1) = edge_verts(e);
                    let (va, vb) = if fwd { (v0, v1) } else { (v1, v0) };
                    if let Some(&ev) = v_vert.get(&va) {
                        new_edges.push((ev, true));
                    }
                    let es = foot_to_sharp[&e];
                    new_edges.push((es, fwd));
                    cap_repl.push((es, !fwd));
                    if let Some(&ev) = v_vert.get(&vb) {
                        new_edges.push((ev, false));
                    }
                } else {
                    new_edges.push((e, fwd));
                }
            }
            cancel_backtracks(&mut new_edges);
            new_loops.push(new_edges);
        }
        updated_walls.push((w, new_loops));
    }

    let mut updated_ends: Vec<FaceLoopsUpdate> = Vec::new();
    for &sf in &end_face_set {
        let mut new_loops = Vec::with_capacity(state.faces[sf].loops.len());
        for lp in &state.faces[sf].loops {
            let mut new_edges = Vec::with_capacity(lp.edges.len() + 4);
            for &(e, fwd) in &lp.edges {
                if end_edges.get(&e) == Some(&sf) {
                    let (vf, _, _, _) = end_info[&e];
                    let va = start_v((e, fwd));
                    let ev = v_vert[&vf];
                    let eh = end_horiz[&e];
                    if va == vf {
                        new_edges.push((ev, true));
                        if let Some(eh) = eh {
                            new_edges.push((eh, true));
                            cap_repl.push((eh, false));
                        }
                    } else {
                        if let Some(eh) = eh {
                            new_edges.push((eh, false));
                            cap_repl.push((eh, true));
                        }
                        new_edges.push((ev, false));
                    }
                } else {
                    new_edges.push((e, fwd));
                }
            }
            cancel_backtracks(&mut new_edges);
            new_loops.push(new_edges);
        }
        updated_ends.push((sf, new_loops));
    }

    let mut cap_loop_edges = state.faces[cap_face].loops[lp_idx].edges.clone();
    if end_edges.is_empty() {
        if !cap_loop_edges
            .iter()
            .all(|(e, _)| cap_edges.contains_key(e))
            || cap_loop_edges.len() != cap_edges.len()
        {
            return None;
        }
        let mut rem = cap_repl;
        let mut cycle = vec![rem.remove(0)];
        while !rem.is_empty() {
            let cur = end_v(*cycle.last()?);
            let pos = rem.iter().position(|&ed| start_v(ed) == cur)?;
            cycle.push(rem.remove(pos));
        }
        if end_v(*cycle.last()?) != start_v(cycle[0]) {
            return None;
        }
        cap_loop_edges = cycle;
    } else {
        let first_out = cap_loop_edges
            .iter()
            .position(|(e, _)| !cap_edges.contains_key(e))?;
        cap_loop_edges.rotate_left(first_out);
        let first_in = cap_loop_edges
            .iter()
            .position(|(e, _)| cap_edges.contains_key(e))?;
        let last_in = cap_loop_edges
            .iter()
            .rposition(|(e, _)| cap_edges.contains_key(e))?;
        if (first_in..=last_in).any(|k| !cap_edges.contains_key(&cap_loop_edges[k].0))
            || last_in - first_in + 1 != cap_edges.len()
        {
            return None;
        }
        let v_from = start_v(cap_loop_edges[first_in]);
        let v_to = end_v(cap_loop_edges[last_in]);
        let mut rem = cap_repl;
        let mut chain = Vec::with_capacity(rem.len());
        let mut cur = v_from;
        while !rem.is_empty() {
            let pos = rem.iter().position(|&ed| start_v(ed) == cur)?;
            let next = rem.remove(pos);
            cur = end_v(next);
            chain.push(next);
        }
        if cur != v_to {
            return None;
        }
        cap_loop_edges.splice(first_in..=last_in, chain);
        cancel_backtracks(&mut cap_loop_edges);
    }

    // Commit all edits atomically into `state`.
    state.edges.extend(new_edges_added);
    state.next_vid = next_vid;
    for (w, loops) in updated_walls {
        for (lp, ne) in state.faces[w].loops.iter_mut().zip(loops) {
            lp.edges = ne;
        }
        state.faces[w].pcurves.clear();
    }
    for (sf, loops) in updated_ends {
        for (lp, ne) in state.faces[sf].loops.iter_mut().zip(loops) {
            lp.edges = ne;
        }
        state.faces[sf].pcurves.clear();
    }
    state.faces[cap_face].loops[lp_idx].edges = cap_loop_edges;
    state.faces[cap_face].pcurves.clear();
    state.removed.extend(comp.iter().copied());
    state.locked_faces.extend(touch_non_cap);
    state.cap_faces.insert(cap_face);
    state.locked_loops.insert((cap_face, lp_idx));
    Some(run)
}
