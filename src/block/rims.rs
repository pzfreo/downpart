//! Un-rimming: strips recognised chamfers and rounds from a solid, plans the sharp-edged part
//! that is left (by the usual planner or the split method), then puts the rims back as fillets
//! and chamfers and verifies the whole against the original solid.

use super::*;
use crate::plan::{Body, Check, Style};
use crate::{Decompiled, emit, recognised, solid};
use quiddity::Part;
use quiddity::kernel::brep::{Edge, Face};
use quiddity::kernel::geom::{Curve, Frame, Surface};

const AXES: [Axis; 3] = [Axis::X, Axis::Y, Axis::Z];
/// Maximum number of rim chains peeled from one solid.
const MAX_CHAINS: usize = 48;
/// Deterministic work budget (total faces validated across peel rounds) so unsuccessful
/// fallbacks stay bounded in cost.
pub(super) const MAX_PEEL_WORK: usize = 3_500;

fn aligned_axis(v: V3) -> Option<Axis> {
    AXES.into_iter().find(|a| v[a.index()].abs() > 1. - 1e-6)
}

fn is_other3(solid: &Solid, f: usize) -> bool {
    AXES.iter().all(|&a| solid.stance(f, a) == Stance::Other)
}

fn has_any_rim(solid: &Solid, f: usize) -> bool {
    AXES.iter()
        .any(|&a| solid.stance(f, a) == Stance::Other && solid.rim(f, a).is_some())
}

fn rim_foot(r: Rim) -> f64 {
    if r.up == r.convex {
        r.height - r.along
    } else {
        r.height + r.along
    }
}

fn edge_mid(e: &Edge) -> V3 {
    if e.samples.len() >= 3 {
        e.samples[e.samples.len() / 2]
    } else {
        e.midpoint()
    }
}

/// Whether the solid contains `other3` faces that no block planner can handle (an off-axis
/// cone/torus, or many non-extruded 3D freeform faces beyond a 1–2 face revolved ogive/dome).
pub(super) fn has_unplannable_other3(solid: &Solid) -> bool {
    let mut freeform = 0usize;
    for f in (0..solid.part.faces.len()).filter(|&f| is_other3(solid, f)) {
        match &solid.part.faces[f].surface {
            Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Sphere { .. } => {}
            Surface::Torus { frame, .. } | Surface::Cone { frame, .. } => {
                if aligned_axis(frame.z).is_none() {
                    return true;
                }
            }
            Surface::Freeform { surface, .. } => {
                if !AXES.iter().any(|&a| {
                    crate::curve::Curve::of(surface, 0, direction(a), across(a), 0.1).is_some()
                }) {
                    freeform += 1;
                    if freeform >= 4 {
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
    if style == Style::Outline
        || solid.part.solids.len() != 1
        || solid.checkable().is_err()
        || has_unplannable_other3(solid)
    {
        return None;
    }
    let (mut has_other3, mut any_rim, mut has_bevel) = (false, false, false);
    for f in 0..solid.part.faces.len() {
        has_other3 |= is_other3(solid, f);
        for a in AXES {
            if solid.stance(f, a) == Stance::Other
                && let Some(r) = solid.rim(f, a)
            {
                any_rim = true;
                has_bevel |= !r.round;
            }
        }
    }
    if !(has_other3 && any_rim) && !has_bevel {
        return None;
    }

    let read = solid.as_read();
    let mut cur_bytes = solid::extract(read.as_ref().unwrap_or(&solid.part), 0).ok()?;
    let mut cur_solid = Solid::new(quiddity::read_step(&cur_bytes).ok()?);
    if cur_solid.part.faces.len() > MAX_PEEL_WORK {
        return None;
    }
    let kept_csk = kept_countersinks(name, &cur_bytes, &cur_solid);
    let (mut runs, mut peel_work) = (Vec::new(), 0usize);

    // Stage 1 peels `other3`-covering rims (tori, cones, rim-corner spheres); Stage 2 also peels
    // clean 2-axis straight bevels if Stage 1 did not yield a proved plan.
    for other3_only in [true, false] {
        let (mut hit_budget, runs_before) = (false, runs.len());
        loop {
            let hole_faces = active_hole_faces(&cur_solid, &kept_csk, &runs);
            let cands = candidate_chains(&cur_solid, &hole_faces, other3_only);
            if cands.is_empty() {
                break;
            }
            if runs.len() >= MAX_CHAINS {
                hit_budget = true;
                break;
            }
            let room = MAX_CHAINS - runs.len();
            if let Some((nb, np, batch)) =
                strip_batch(&cur_solid, &cands, room, &mut peel_work, &mut hit_budget)
            {
                runs.extend(batch);
                (cur_bytes, cur_solid) = (nb, Solid::new(np));
                continue;
            }
            if hit_budget {
                break;
            }
            let cost = cur_solid.part.faces.len();
            let mut peeled = false;
            for (ax, comp, r0) in cands {
                if peel_work + cost > MAX_PEEL_WORK {
                    hit_budget = true;
                    break;
                }
                peel_work += cost;
                let mut state = PeelState::new(&cur_solid.part);
                if let Some(run) = apply_chain(&cur_solid, ax, &comp, r0, &mut state)
                    && let Some((nb, np)) = state.finish(&cur_solid.part, r0.convex)
                {
                    runs.push(run);
                    (cur_bytes, cur_solid, peeled) = (nb, Solid::new(np), true);
                    break;
                }
            }
            if hit_budget || !peeled {
                break;
            }
        }
        if hit_budget {
            return None;
        }
        if runs.len() > runs_before
            && let Some(done) = plan_and_restore(
                name,
                solid,
                &cur_bytes,
                &cur_solid,
                &runs,
                style,
                orig_sha256,
            )
        {
            return Some(done);
        }
    }
    None
}

/// Recognise single-countersink holes once up front (only when cones exist) so full Quiddity
/// recognition is never repeated inside the peel loop.
fn kept_countersinks(name: &str, bytes: &[u8], solid: &Solid) -> Vec<(Axis, P2, f64)> {
    if !solid
        .part
        .faces
        .iter()
        .any(|f| matches!(f.surface, Surface::Cone { .. }))
    {
        return Vec::new();
    }
    let Ok(found) = recognised::read_bytes(name, bytes.to_vec()) else {
        return Vec::new();
    };
    whole_holes(&found, solid, false)
        .into_iter()
        .filter_map(|h| {
            let inner = h.faces.iter().filter(|&&f| has_any_rim(solid, f)).count();
            let adj = h.faces.iter().any(|&f| {
                solid
                    .neighbours(f)
                    .into_iter()
                    .any(|n| !h.faces.contains(&n) && has_any_rim(solid, n))
            });
            let ha = (inner <= 1 && !adj)
                .then(|| aligned_axis(h.hole.axis))
                .flatten()?;
            Some((ha, flatten(ha, h.hole.location), h.hole.diameter / 2.))
        })
        .collect()
}

fn active_hole_faces(
    solid: &Solid,
    kept_csk: &[(Axis, P2, f64)],
    runs: &[RimRun],
) -> BTreeSet<usize> {
    if kept_csk.is_empty() {
        return BTreeSet::new();
    }
    (0..solid.part.faces.len())
        .filter(|&f| {
            let Surface::Cone { frame, .. } = &solid.part.faces[f].surface else {
                return false;
            };
            kept_csk.iter().any(|&(ha, c2, hr)| {
                frame.z[ha.index()].abs() > 1. - 1e-6
                    && crate::flat::near(flatten(ha, frame.origin), c2)
                    && !runs.iter().any(|rr| run_touches_circle(rr, ha, c2, hr))
            })
        })
        .collect()
}

fn plan_and_restore(
    name: &str,
    orig: &Solid,
    cur_bytes: &[u8],
    cur_solid: &Solid,
    runs: &[RimRun],
    style: Style,
    orig_sha256: Option<&str>,
) -> Option<Decompiled> {
    // Cheap check before recognition/planning: unpeeled `other3` rim cones/tori spanning >= 2 axes
    // cannot be planned by any single-axis planner or `cells::plan`.
    let rem_axes = (0..cur_solid.part.faces.len()).fold(0u8, |mask, f| {
        let s = &cur_solid.part.faces[f].surface;
        if !is_other3(cur_solid, f) || !matches!(s, Surface::Torus { .. } | Surface::Cone { .. }) {
            return mask;
        }
        AXES.into_iter().fold(mask, |m, a| {
            m | (u8::from(cur_solid.rim(f, a).is_some()) << a.index())
        })
    });
    if runs.is_empty() || rem_axes.count_ones() >= 2 {
        return None;
    }

    let fnd = recognised::read_bytes(name, cur_bytes.to_vec()).ok()?;
    let plain_part = quiddity::read_step(cur_bytes).ok()?;
    let mut candidates = Vec::new();
    if let Ok(done) = crate::as_it_lies(name, cur_bytes.to_vec(), Solid::new(plain_part), style)
        && done.plan.threads.is_empty()
        && matches!(done.plan.body, Body::Block(_))
    {
        candidates.push((done.plan, false));
    } else if let Ok(plan) = crate::plan::skewed(&fnd, cur_solid) {
        candidates.push((plan, true));
    }
    if let Ok(plan) = crate::plan::pieced(&fnd, cur_solid) {
        candidates.push((plan, false));
    }

    let rev_runs: Vec<RimRun> = runs.iter().rev().cloned().collect();
    for (mut plan, from_skewed) in candidates {
        let Body::Block(ref mut blk) = plan.body else {
            continue;
        };
        promote_rimmed_holes(blk, &rev_runs);
        (blk.lo, blk.hi) = (orig.lo, orig.hi);
        let base_blk = (**blk).clone();
        let new_edges = collect_edges(rev_runs.clone());
        let plain =
            base_blk.cuts.is_empty() && base_blk.skews.is_empty() && base_blk.edges.is_empty();
        let stages: &[bool] = if plain { &[false] } else { &[true, false] };
        for &cut_stage in stages {
            let mut cand = base_blk.clone();
            merge_edges(
                if cut_stage {
                    &mut cand.cut_edges
                } else {
                    &mut cand.edges
                },
                new_edges.clone(),
            );
            if let Some(pts) = accept_restored(orig, &cand, &new_edges, cut_stage, from_skewed) {
                plan.body = Body::Block(Box::new(cand));
                plan.check = Check::Points(pts);
                if let Some(sha) = orig_sha256 {
                    plan.source_sha256 = sha.to_string();
                }
                let source = emit::part(&plan);
                if missing_chamfer_along(&source) {
                    continue;
                }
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

/// Whether any emitted two-distance chamfer lacks an `along:` face reference.
pub(super) fn missing_chamfer_along(source: &str) -> bool {
    source
        .lines()
        .any(|l| l.contains("_across, ") && l.contains("_along]") && !l.contains(", along: "))
}

/// Whether an earlier cut or notch in the stock slices across or intrudes into the cap-face
/// blend footprint of a restored convex rim, preventing PartUp from building the blend.
pub(super) fn has_notched_restored_rim(block: &Block, restored: &[Edges], cut_stage: bool) -> bool {
    let memo = Ends::default();
    let mut ts = Vec::new();
    for e in restored.iter().filter(|e| e.convex) {
        for r in &e.runs {
            let z = r.height + (if r.up { -1. } else { 1. }) * (2e-3_f64).min(0.1 * e.along);
            let mut crosses_gap = |q: P2, t: P2, mut seen_true: bool| {
                let n_in = [-t[1], t[0]];
                let line = lines::Line {
                    from: lift(r.axis, q, z),
                    way: lift(r.axis, n_in, 0.),
                    reach: e.across,
                };
                ts.clear();
                lines::marks(block, &line, &mut ts);
                ts.retain(|d| d.is_finite() && *d > 0. && *d < e.across);
                ts.push(0.);
                ts.push(e.across);
                ts.sort_by(f64::total_cmp);
                ts.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
                let mut seen_gap = false;
                for w in ts.windows(2) {
                    let mid = 0.5 * (w[0] + w[1]);
                    let pt = [q[0] + n_in[0] * mid, q[1] + n_in[1] * mid];
                    match before_edges(block, cut_stage, lift(r.axis, pt, z), &memo) {
                        Some(true) if seen_gap => return true,
                        Some(true) => seen_true = true,
                        Some(false) if seen_true => seen_gap = true,
                        _ => {}
                    }
                }
                false
            };
            let is_open = |p: &Piece, pt: P2| {
                !crate::flat::near(p.start, p.end)
                    && !r.pieces.iter().any(|o| {
                        !std::ptr::eq(o, p)
                            && (crate::flat::near(o.start, pt) || crate::flat::near(o.end, pt))
                    })
            };
            for p in r.pieces.iter().filter(|p| p.curve == 0) {
                for s in [0.02, 0.1, 0.5, 0.9, 0.98] {
                    let q = p.at(s);
                    if piece_tangent(p, q).is_some_and(|t| crosses_gap(q, t, false)) {
                        return true;
                    }
                }
                for pt in [p.start, p.end] {
                    if is_open(p, pt)
                        && piece_tangent(p, pt).is_some_and(|t| crosses_gap(pt, t, true))
                    {
                        return true;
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
    let mut kept = Vec::new();
    for h_ent in std::mem::take(&mut blk.holes) {
        let plain =
            h_ent.counterbore.is_none() && h_ent.countersink.is_none() && h_ent.point.is_none();
        let Some(ha) = aligned_axis(h_ent.into).filter(|_| plain) else {
            kept.push(h_ent);
            continue;
        };
        let (hr, mut rem_at) = (h_ent.diameter / 2., Vec::new());
        for at in h_ent.at {
            let c2 = flatten(ha, at);
            let (mut min_h, mut max_h, mut any) = (f64::INFINITY, f64::NEG_INFINITY, false);
            for rr in runs.iter().filter(|rr| run_touches_circle(rr, ha, c2, hr)) {
                (min_h, max_h, any) = (min_h.min(rr.rim.height), max_h.max(rr.rim.height), true);
            }
            if !any {
                rem_at.push(at);
                continue;
            }
            let pad_end = |t: f64, delta: f64| {
                let clear = [[0., 0.], [hr, 0.], [-hr, 0.], [0., hr], [0., -hr]]
                    .into_iter()
                    .all(|d| !blk.stock_holds(lift(ha, [c2[0] + d[0], c2[1] + d[1]], t + delta)));
                if clear { t + delta } else { t }
            };
            let z0 = at[ha.index()];
            let (lo, hi) = if max_h - min_h > JOIN {
                let pad = (0.25 * (max_h - min_h)).min(0.5);
                (pad_end(min_h, -pad), pad_end(max_h, pad))
            } else if let Some(d) = h_ent.depth {
                let pad = (0.25 * d).min(0.5);
                if h_ent.into[ha.index()] > 0. {
                    (pad_end(z0, -pad), z0 + d)
                } else {
                    (z0 - d, pad_end(z0, pad))
                }
            } else {
                (blk.lo[ha.index()] - 1., blk.hi[ha.index()] + 1.)
            };
            let start = [c2[0] + hr, c2[1]];
            let bow = Some(Bow {
                centre: c2,
                ccw: true,
            });
            let outline = Loop {
                pieces: vec![Piece {
                    start,
                    end: start,
                    bow,
                    curve: 0,
                }],
            };
            blk.cuts.push(Prism {
                adds: false,
                axis: ha,
                lo,
                hi,
                named: outline.named(),
                outline,
                voids: Vec::new(),
            });
        }
        if !rem_at.is_empty() {
            kept.push(Holes {
                at: rem_at,
                ..h_ent
            });
        }
    }
    blk.holes = kept;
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
    let nfaces = solid.part.faces.len();
    let other3: BTreeSet<usize> = (0..nfaces)
        .filter(|&f| !hole_faces.contains(&f) && is_other3(solid, f))
        .collect();
    if other3_only && other3.is_empty() {
        return Vec::new();
    }
    let same_rim = |a: Rim, b: Rim| {
        a.up == b.up
            && a.convex == b.convex
            && a.round == b.round
            && (a.height - b.height).abs() < JOIN
            && (a.along - b.along).abs() < JOIN
            && (a.across - b.across).abs() < JOIN
    };
    let mut cands = Vec::new();
    for a in AXES {
        let rims: BTreeMap<usize, Rim> = (0..nfaces)
            .filter(|&f| !hole_faces.contains(&f) && solid.stance(f, a) == Stance::Other)
            .filter_map(|f| solid.rim(f, a).map(|r| (f, r)))
            .collect();
        let corners: BTreeSet<usize> = (0..nfaces)
            .filter(|&f| {
                !hole_faces.contains(&f)
                    && solid.stance(f, a) == Stance::Other
                    && !rims.contains_key(&f)
                    && solid.is_rim_corner(f, a, &rims)
            })
            .collect();
        let mut left: BTreeSet<usize> = rims.keys().chain(&corners).copied().collect();
        while let Some(first) = left.pop_first() {
            let Some(&r0) = rims.get(&first).or_else(|| {
                solid
                    .neighbours(first)
                    .into_iter()
                    .find_map(|n| rims.get(&n))
            }) else {
                continue;
            };
            let (mut comp, mut stack) = (BTreeSet::from([first]), vec![first]);
            while let Some(u) = stack.pop() {
                for n in solid.neighbours(u) {
                    if left.contains(&n)
                        && rims
                            .get(&n)
                            .map_or_else(|| corners.contains(&n), |&rn| same_rim(rn, r0))
                    {
                        left.remove(&n);
                        comp.insert(n);
                        stack.push(n);
                    }
                }
            }
            let c3 = comp.iter().filter(|f| other3.contains(f)).count();
            if (other3_only && c3 == 0) || (!other3_only && c3 == 0 && r0.round) {
                continue;
            }
            if let Some(b) = chain_boundary(solid, a, &comp, r0) {
                let open = usize::from(!b.end_edges.is_empty());
                let key = if other3_only {
                    (0, open, usize::MAX - c3, comp.len())
                } else {
                    (
                        usize::from(c3 == 0),
                        open,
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
    let curve = Curve::Line {
        origin: a,
        dir: unit(sub(b, a))?,
    };
    Some(Edge::new(curve, a, b, (va, vb), true, vec![a, b]))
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
            let centre = lift(axis, flatten(axis, frame.origin), height);
            let (r_a, r_b) = (sub(a, centre), sub(b, centre));
            if (norm(r_a) - *radius).abs() > 1e-4 || (norm(r_b) - *radius).abs() > 1e-4 {
                return None;
            }
            let (x, z) = (unit(r_a)?, direction(axis));
            let y = cross(z, x);
            let ang = |p: V3| {
                let d = sub(p, centre);
                dot(d, y).atan2(dot(d, x)).rem_euclid(std::f64::consts::TAU)
            };
            let t_b = ang(b);
            if t_b < 1e-6 || (std::f64::consts::TAU - t_b) < 1e-6 {
                return None;
            }
            let t_m = ang(lift(axis, flatten(axis, mid_hint), height));
            let ccw = t_m > 0. && t_m < t_b;
            let sweep = if ccw {
                t_b
            } else {
                t_b - std::f64::consts::TAU
            };
            let samples = (0..=8)
                .map(|k| {
                    let (s, c) = (sweep * f64::from(k) / 8.).sin_cos();
                    add(centre, add(scale(x, *radius * c), scale(y, *radius * s)))
                })
                .collect();
            let curve = Curve::Circle {
                frame: Frame::new(centre, x, y, z),
                radius: *radius,
            };
            Some(Edge::new(curve, a, b, (va, vb), ccw, samples))
        }
        _ => None,
    }
}

pub(super) fn cancel_backtracks(edges: &mut Vec<(usize, bool)>) {
    loop {
        let n = edges.len();
        if n < 2 {
            return;
        }
        if let Some(i) =
            (0..n - 1).find(|&i| edges[i].0 == edges[i + 1].0 && edges[i].1 != edges[i + 1].1)
        {
            edges.drain(i..=i + 1);
        } else if edges[0].0 == edges[n - 1].0 && edges[0].1 != edges[n - 1].1 {
            edges.pop();
            edges.remove(0);
        } else {
            return;
        }
    }
}

fn foot_edge_piece(solid: &Solid, axis: Axis, e_id: usize, wall: usize) -> Option<Piece> {
    let edge = &solid.part.edges[e_id];
    let (a, b, m3) = (
        flatten(axis, edge.start),
        flatten(axis, edge.end),
        edge_mid(edge),
    );
    let mut piece = match &edge.curve {
        Curve::Line { .. } => (!crate::flat::near(a, b)).then(|| Piece::line(a, b))?,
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
                crate::sheet::arc(a, b, flatten(axis, m3), centre)
            }
        }
        _ => return None,
    };
    // Orient so material is on the left (outward normal on the right).
    let (p_out, n_out) = solid.outward(wall)?;
    let n3 = match &solid.part.faces[wall].surface {
        Surface::Plane { .. } => n_out,
        Surface::Cylinder { frame, .. } => {
            let rad = |p: V3| {
                let d = sub(p, frame.origin);
                sub(d, scale(frame.z, dot(d, frame.z)))
            };
            scale(unit(rad(m3))?, dot(rad(p_out), n_out).signum())
        }
        _ => return None,
    };
    let (n2, t2) = (flatten(axis, n3), piece_tangent(&piece, piece.at(0.5))?);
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
    locked_faces: BTreeSet<usize>,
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
        let kept = self
            .faces
            .into_iter()
            .enumerate()
            .filter_map(|(i, f)| (!self.removed.contains(&i)).then_some(f))
            .collect();
        crate::lean::read_back_checked(part, kept, self.edges, grow)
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
    let (mut state, mut runs) = (PeelState::new(&solid.part), Vec::new());
    for (ax, comp, r0) in cands.iter().filter(|(_, _, r)| r.convex == convex) {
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

fn chain_edges(
    mut rem: Vec<(usize, bool)>,
    mut cur: usize,
    target: usize,
    edge_verts: impl Fn(usize) -> (usize, usize),
) -> Option<Vec<(usize, bool)>> {
    let mut out = Vec::with_capacity(rem.len());
    while !rem.is_empty() {
        let pos = rem.iter().position(|&(e, fwd)| {
            let (v0, v1) = edge_verts(e);
            (if fwd { v0 } else { v1 }) == cur
        })?;
        let next = rem.remove(pos);
        let (v0, v1) = edge_verts(next.0);
        cur = if next.1 { v1 } else { v0 };
        out.push(next);
    }
    (cur == target).then_some(out)
}

fn rewrite_loops(
    face: &Face,
    mut each: impl FnMut(usize, bool, &mut Vec<(usize, bool)>),
) -> Vec<Vec<(usize, bool)>> {
    face.loops
        .iter()
        .map(|lp| {
            let mut ne = Vec::with_capacity(lp.edges.len() + 4);
            for &(e, fwd) in &lp.edges {
                each(e, fwd, &mut ne);
            }
            cancel_backtracks(&mut ne);
            ne
        })
        .collect()
}

fn replace_cap_loop(
    mut cap_loop: Vec<(usize, bool)>,
    cap_edges: &BTreeMap<usize, usize>,
    mut cap_repl: Vec<(usize, bool)>,
    closed: bool,
    edge_verts: impl Fn(usize) -> (usize, usize),
) -> Option<Vec<(usize, bool)>> {
    let end_pt = |(e, fwd): (usize, bool), at_end: bool| {
        let (v0, v1) = edge_verts(e);
        if fwd == at_end { v1 } else { v0 }
    };
    if closed {
        if cap_loop.len() != cap_edges.len()
            || !cap_loop.iter().all(|(e, _)| cap_edges.contains_key(e))
        {
            return None;
        }
        let first = cap_repl.remove(0);
        let mut cycle = vec![first];
        cycle.extend(chain_edges(
            cap_repl,
            end_pt(first, true),
            end_pt(first, false),
            edge_verts,
        )?);
        return Some(cycle);
    }
    let first_out = cap_loop
        .iter()
        .position(|(e, _)| !cap_edges.contains_key(e))?;
    cap_loop.rotate_left(first_out);
    let first_in = cap_loop
        .iter()
        .position(|(e, _)| cap_edges.contains_key(e))?;
    let last_in = cap_loop
        .iter()
        .rposition(|(e, _)| cap_edges.contains_key(e))?;
    if last_in - first_in + 1 != cap_edges.len()
        || (first_in..=last_in).any(|k| !cap_edges.contains_key(&cap_loop[k].0))
    {
        return None;
    }
    let chain = chain_edges(
        cap_repl,
        end_pt(cap_loop[first_in], false),
        end_pt(cap_loop[last_in], true),
        edge_verts,
    )?;
    cap_loop.splice(first_in..=last_in, chain);
    cancel_backtracks(&mut cap_loop);
    Some(cap_loop)
}

struct ChainBoundary {
    cap_face: usize,
    cap_edges: BTreeMap<usize, usize>,
    foot_edges: BTreeMap<usize, usize>,
    end_edges: BTreeMap<usize, usize>,
}

fn chain_boundary(
    solid: &Solid,
    axis: Axis,
    comp: &BTreeSet<usize>,
    r0: Rim,
) -> Option<ChainBoundary> {
    let part = &solid.part;
    let (i, foot) = (axis.index(), rim_foot(r0));
    let at_z = |p: V3, z: f64| (p[i] - z).abs() < JOIN;
    let edge_at_z = |e: usize, z: f64| {
        let ed = &part.edges[e];
        at_z(ed.start, z) && at_z(ed.end, z) && ed.samples.iter().all(|p| at_z(*p, z))
    };
    let (mut cap_edges, mut foot_edges, mut end_edges) =
        (BTreeMap::new(), BTreeMap::new(), BTreeMap::new());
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
            let ed = &part.edges[e];
            match solid.stance(other, axis) {
                Stance::Cap { height, up }
                    if (height - r0.height).abs() < JOIN
                        && up == r0.up
                        && edge_at_z(e, r0.height) =>
                {
                    cap_edges.insert(e, other);
                }
                Stance::Wall if edge_at_z(e, foot) => {
                    foot_edges.insert(e, other);
                }
                Stance::Wall
                    if matches!(
                        part.faces[other].surface,
                        Surface::Plane { .. } | Surface::Cylinder { .. }
                    ) && ((at_z(ed.start, foot) && at_z(ed.end, r0.height))
                        || (at_z(ed.start, r0.height) && at_z(ed.end, foot))) =>
                {
                    end_edges.insert(e, other);
                }
                _ => return None,
            }
        }
    }
    let caps: BTreeSet<usize> = cap_edges.values().copied().collect();
    if foot_edges.is_empty() || caps.len() != 1 {
        return None;
    }
    Some(ChainBoundary {
        cap_face: *caps.first()?,
        cap_edges,
        foot_edges,
        end_edges,
    })
}

fn apply_chain(
    solid: &Solid,
    axis: Axis,
    comp: &BTreeSet<usize>,
    r0: Rim,
    state: &mut PeelState,
) -> Option<RimRun> {
    let ChainBoundary {
        cap_face,
        cap_edges,
        foot_edges,
        end_edges,
    } = chain_boundary(solid, axis, comp, r0)?;
    let part = &solid.part;
    let (i, foot) = (axis.index(), rim_foot(r0));
    let mut shift_vec = [0.; 3];
    shift_vec[i] = r0.height - foot;
    let at_z = |p: V3, z: f64| (p[i] - z).abs() < JOIN;

    let wall_faces: BTreeSet<usize> = foot_edges.values().copied().collect();
    let end_face_set: BTreeSet<usize> = end_edges.values().copied().collect();

    let lp_idx = state.faces[cap_face]
        .loops
        .iter()
        .position(|lp| lp.edges.iter().any(|(e, _)| cap_edges.contains_key(e)))?;
    let touch_non_cap: BTreeSet<usize> = comp
        .iter()
        .chain(&wall_faces)
        .chain(&end_face_set)
        .copied()
        .collect();
    if state.locked_faces.contains(&cap_face)
        || state.locked_loops.contains(&(cap_face, lp_idx))
        || touch_non_cap.contains(&cap_face)
        || touch_non_cap
            .iter()
            .any(|f| state.locked_faces.contains(f) || state.cap_faces.contains(f))
    {
        return None;
    }

    let pieces = foot_edges
        .iter()
        .map(|(&e_id, &wall)| foot_edge_piece(solid, axis, e_id, wall))
        .collect::<Option<_>>()?;
    let run = RimRun {
        rim: r0,
        axis,
        pieces,
        rim_of: None,
    };

    // Build new edges/loops locally until all checks pass so `state` stays untouched on failure.
    let (mut new_edges, base_edge_len, mut next_vid) =
        (Vec::new(), state.edges.len(), state.next_vid);
    let orig_edges = &part.edges;
    let mut foot_vpos = BTreeMap::new();
    for &e_id in foot_edges.keys() {
        let ed = &orig_edges[e_id];
        foot_vpos.insert(ed.vertices.0, ed.start);
        foot_vpos.insert(ed.vertices.1, ed.end);
    }

    let (mut end_info, mut foot_end_edge) = (BTreeMap::new(), BTreeMap::new());
    for &e_id in end_edges.keys() {
        let ed = &orig_edges[e_id];
        let (vf, vc, pc) = if at_z(ed.start, foot) && at_z(ed.end, r0.height) {
            (ed.vertices.0, ed.vertices.1, ed.end)
        } else {
            (ed.vertices.1, ed.vertices.0, ed.start)
        };
        if !foot_vpos.contains_key(&vf) || foot_end_edge.insert(vf, e_id).is_some() {
            return None;
        }
        end_info.insert(e_id, (vf, vc, pc, edge_mid(ed)));
    }

    let pure_circle_v = (end_edges.is_empty() && foot_edges.len() == 1)
        .then(|| orig_edges[*foot_edges.keys().next().unwrap()].vertices)
        .filter(|&(v0, v1)| {
            v0 == v1
                && !orig_edges.iter().enumerate().any(|(ei, ed)| {
                    !foot_edges.contains_key(&ei)
                        && !cap_edges.contains_key(&ei)
                        && (ed.vertices.0 == v0 || ed.vertices.1 == v0)
                        && solid.edge_faces(ei).iter().any(|f| !comp.contains(f))
                })
        })
        .map(|(v0, _)| v0);

    let (mut v_sharp, mut v_vert, mut end_horiz) =
        (BTreeMap::new(), BTreeMap::new(), BTreeMap::new());
    let mut alloc_v = || {
        let v = next_vid;
        next_vid += 1;
        v
    };
    let mut push_edge = |e: Edge| {
        let id = base_edge_len + new_edges.len();
        new_edges.push(e);
        id
    };
    for (&vf, &p_foot) in &foot_vpos {
        if pure_circle_v == Some(vf) {
            v_sharp.insert(vf, alloc_v());
            continue;
        }
        let p_sharp = add(p_foot, shift_vec);
        let (vs, p_top) = match foot_end_edge.get(&vf) {
            Some(&e_end) if norm(sub(p_sharp, end_info[&e_end].2)) < 1e-5 => {
                end_horiz.insert(e_end, None);
                (end_info[&e_end].1, end_info[&e_end].2)
            }
            Some(&e_end) => {
                let (_, vc, p_cap, mid_hint) = end_info[&e_end];
                let vs = alloc_v();
                let eh = push_edge(horiz_end_edge(
                    &part.faces[end_edges[&e_end]],
                    axis,
                    r0.height,
                    (vs, p_sharp),
                    (vc, p_cap),
                    mid_hint,
                )?);
                end_horiz.insert(e_end, Some(eh));
                (vs, p_sharp)
            }
            None => (alloc_v(), p_sharp),
        };
        v_sharp.insert(vf, vs);
        v_vert.insert(vf, push_edge(line_edge(p_foot, p_top, vf, vs)?));
    }

    let mut foot_to_sharp = BTreeMap::new();
    for &e_foot in foot_edges.keys() {
        let (v0, v1) = orig_edges[e_foot].vertices;
        let mut shifted = crate::deep::shifted(&orig_edges[e_foot], shift_vec)?;
        shifted.vertices = (v_sharp[&v0], v_sharp[&v1]);
        foot_to_sharp.insert(e_foot, push_edge(shifted));
    }

    let edge_verts = |e: usize| {
        if e < base_edge_len {
            state.edges[e].vertices
        } else {
            new_edges[e - base_edge_len].vertices
        }
    };
    let (mut cap_repl, mut updated_faces) = (Vec::new(), Vec::new());
    for &w in &wall_faces {
        updated_faces.push((
            w,
            rewrite_loops(&state.faces[w], |e, fwd, ne| {
                if foot_edges.get(&e) != Some(&w) {
                    return ne.push((e, fwd));
                }
                let (v0, v1) = edge_verts(e);
                let (va, vb) = if fwd { (v0, v1) } else { (v1, v0) };
                if let Some(&ev) = v_vert.get(&va) {
                    ne.push((ev, true));
                }
                let es = foot_to_sharp[&e];
                ne.push((es, fwd));
                cap_repl.push((es, !fwd));
                if let Some(&ev) = v_vert.get(&vb) {
                    ne.push((ev, false));
                }
            }),
        ));
    }
    for &sf in &end_face_set {
        updated_faces.push((
            sf,
            rewrite_loops(&state.faces[sf], |e, fwd, ne| {
                if end_edges.get(&e) != Some(&sf) {
                    return ne.push((e, fwd));
                }
                let vf = end_info[&e].0;
                let (ev, eh) = (v_vert[&vf], end_horiz[&e]);
                let (v0, v1) = edge_verts(e);
                let flip = (if fwd { v0 } else { v1 }) != vf;
                if flip && let Some(eh) = eh {
                    ne.push((eh, false));
                    cap_repl.push((eh, true));
                }
                ne.push((ev, !flip));
                if !flip && let Some(eh) = eh {
                    ne.push((eh, true));
                    cap_repl.push((eh, false));
                }
            }),
        ));
    }

    let cap_loop_edges = replace_cap_loop(
        state.faces[cap_face].loops[lp_idx].edges.clone(),
        &cap_edges,
        cap_repl,
        end_edges.is_empty(),
        edge_verts,
    )?;

    state.edges.extend(new_edges);
    state.next_vid = next_vid;
    for (f, loops) in updated_faces {
        for (lp, ne) in state.faces[f].loops.iter_mut().zip(loops) {
            lp.edges = ne;
        }
        state.faces[f].pcurves.clear();
    }
    state.faces[cap_face].loops[lp_idx].edges = cap_loop_edges;
    state.faces[cap_face].pcurves.clear();
    state.removed.extend(comp.iter().copied());
    state.locked_faces.extend(touch_non_cap);
    state.cap_faces.insert(cap_face);
    state.locked_loops.insert((cap_face, lp_idx));
    Some(run)
}
