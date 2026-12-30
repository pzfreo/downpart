//! The cuts and bosses that could explain a group of faces along one axis.

use super::*;

/// The cuts that make an opening, and the edges treated on them.
pub(super) type Opening = (Vec<Prism>, Vec<RimRun>);

/// How far a bump is carried on into what it stands on.
const DEEP: f64 = 1.;

/// The bumps that a group of faces makes along an axis, each carried on this far into the body
/// that it stands on.
fn bumps(
    solid: &Solid,
    axis: Axis,
    group: &BTreeSet<usize>,
    claimed: &BTreeSet<usize>,
    deep: f64,
) -> Vec<Prism> {
    let layers = slabs(
        solid,
        axis,
        group,
        &BTreeMap::new(),
        claimed,
        Stock::Profile,
        Close::Inside(deep),
    );
    let bumps = layers.map(|l| prisms(axis, &l, None)).unwrap_or_default();
    if bumps.iter().all(|b| b.adds) {
        bumps
    } else {
        Vec::new()
    }
}

/// The bumps on a body so thin that `DEEP` would take them right through it.
pub(super) fn shallow_bumps(
    solid: &Solid,
    main: Option<Axis>,
    group: &BTreeSet<usize>,
    claimed: &BTreeSet<usize>,
) -> Vec<Opening> {
    let axes = [Axis::X, Axis::Y, Axis::Z].into_iter();
    axes.filter(|a| Some(*a) != main)
        .filter(|a| group.iter().all(|f| solid.stance(*f, *a) != Stance::Other))
        .filter_map(|axis| {
            let thin = across(axis).map(|i| solid.hi[i] - solid.lo[i]);
            let deep = thin[0].min(thin[1]) / 4.;
            (deep < DEEP).then(|| bumps(solid, axis, group, claimed, deep))
        })
        .filter(|b| !b.is_empty())
        .map(|b| (b, Vec::new()))
        .collect()
}

/// The ways in which an opening could be cut from another side, if any.
pub(super) fn side_cuts(
    solid: &Solid,
    main: Option<Axis>,
    group: &BTreeSet<usize>,
    claimed: &BTreeSet<usize>,
    around: (V3, V3),
    allow_cap_loop: bool,
) -> Result<Vec<Opening>, String> {
    side_cuts_inner(solid, main, group, claimed, around, allow_cap_loop, 0)
}

pub(super) fn face_explained_by_prisms(solid: &Solid, f: usize, prisms: &[Prism]) -> bool {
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
        // Those that are open somewhere come after all that aren't.
        let mut open = Vec::new();
        for (axis, rims, odd) in &axis_rims {
            if *odd {
                continue;
            }
            let Ok((layers, beyond)) = side_slabs(solid, *axis, group, rims, side_skip, around)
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
            if beyond {
                open.push((cuts, runs));
            } else {
                push_unique((cuts, runs));
            }
        }
        for way in open {
            push_unique(way);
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
                // What has no main axis, such as a moulding, may have flats on any side.
                let across = |m| matches!(solid.stance(*n, m), Stance::Cap { .. });
                !claimed.contains(n) && flat(n) && main.map_or(allow_cap_loop, across)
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
        let bumps = bumps(solid, axis, group, claimed, DEEP);
        if !bumps.is_empty() {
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
                Close::Inside(DEEP),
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

/// The channels whose sides run from one opening into another, such as from a recess into a hole
/// beside it. Neither has a wall where they meet, so each end is closed straight across.
pub(super) fn channel_between(
    solid: &Solid,
    axis: Axis,
    group: &BTreeSet<usize>,
) -> Option<Vec<Prism>> {
    let mut sides: Vec<(Piece, f64, f64)> = Vec::new();
    for f in group {
        match solid.stance(*f, axis) {
            Stance::Cap { .. } => {}
            Stance::Wall => {
                let w = solid.unroll(*f, axis, &BTreeSet::new(), Stock::Profile)?;
                let pieces = w.cross((w.lo + w.hi) / 2.)?;
                sides.extend(pieces.into_iter().map(|p| (p, w.lo, w.hi)));
            }
            Stance::Other => return None,
        }
    }
    // The side across from it, however short it is itself.
    let closest = |from: &Piece| {
        let others = sides.iter().filter(|(p, ..)| p != from);
        let starts = others.map(|(p, ..)| p.start);
        starts.min_by(|a, b| dist(*a, from.end).total_cmp(&dist(*b, from.end)))
    };
    let mut pieces: Vec<Piece> = sides.iter().map(|s| s.0).collect();
    for (p, ..) in &sides {
        let to = closest(p)?;
        if dist(p.end, to) > JOIN {
            pieces.push(Piece::line(p.end, to));
        }
    }
    let loops = Loop::chain(pieces)?;
    if loops.is_empty() {
        return None;
    }
    loops
        .into_iter()
        .map(|l| {
            let own = sides.iter().filter(|(p, ..)| l.distance(p.at(0.5)) < JOIN);
            let (lo, hi) = own.map(|s| (s.1, s.2)).reduce(|a, b| {
                let same = (a.0 - b.0).abs() < JOIN && (a.1 - b.1).abs() < JOIN;
                if same { a } else { (0., 0.) }
            })?;
            (l.area() < 0. && hi - lo > JOIN).then(|| {
                let pieces = l.pieces.iter().rev().map(|p| p.reversed()).collect();
                let outline = Loop { pieces };
                Prism {
                    adds: false,
                    axis,
                    lo: tidy(lo),
                    hi: tidy(hi),
                    voids: Vec::new(),
                    named: outline.named(),
                    outline,
                }
            })
        })
        .collect()
}

/// Recover additive side bosses (including hollow ones with inner bores) from a face
/// group by slicing just inside each outward end cap along `axis`, where the boss's
/// perimeter is intact even if its base is notched by curved or stepped main-body faces.
#[cfg_attr(not(test), allow(dead_code))]
pub(super) fn cap_bosses(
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
        if allow_cap_loop && let Some(pad) = pad(solid, cap_f, height, up, axis, group) {
            if !prisms_out.iter().any(|o| o.same(&pad)) {
                prisms_out.push(pad);
            }
            continue;
        }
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

/// A pad that stands against walls of the body: its own walls don't go all round it, so its
/// flat end says what its outline is, and they say how far it goes.
fn pad(
    solid: &Solid,
    cap: usize,
    height: f64,
    up: bool,
    axis: Axis,
    group: &BTreeSet<usize>,
) -> Option<Prism> {
    let beyond = |f: &usize| {
        let (lo, hi) = solid.span(*f, axis);
        let (near, far) = if up { (hi, lo) } else { (lo, hi) };
        ((near - height).abs() < JOIN).then_some(far)
    };
    let beside = solid.neighbours(cap);
    // One with walls of its own all round, or none, is read from those.
    if beside.is_subset(group) {
        return None;
    }
    let ends: Vec<f64> = beside
        .iter()
        .filter(|f| group.contains(f) && solid.stance(**f, axis) == Stance::Wall)
        .map(beyond)
        .collect::<Option<_>>()?;
    let far = ends
        .into_iter()
        .max_by(|a, b| (a - height).abs().total_cmp(&(b - height).abs()))?;
    if (far - height).abs() < JOIN {
        return None;
    }
    let outline = planar_cap_loop(solid, cap, axis, group)?;
    Some(Prism {
        adds: true,
        axis,
        lo: tidy(far.min(height)),
        hi: tidy(far.max(height)),
        voids: Vec::new(),
        named: outline.named(),
        outline,
    })
}

/// Project a planar cap face's own outer B-rep loop onto `axis` as a CCW 2D `Loop` (lines and
/// circular arcs only). Used when a side rib/bridge merges into main-body cylinders or plates
/// so its wall faces in `group` do not close on their own. Rejects caps with inner holes or
/// curved edges inherited from external (`!group`) cylinders, which would kiss a curved bore
/// with zero volumetric overlap.
pub(super) fn planar_cap_loop(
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
