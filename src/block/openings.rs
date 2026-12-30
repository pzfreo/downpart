//! Openings in the sides: which faces belong together, and which way to cut them.

use super::*;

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
pub(crate) fn side_openings_with_lone(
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
        *cache.get_or_insert_with(|| done.as_ref().is_ok_and(|b| checker.will_do(b)))
    };
    let mut groups_none = None;
    if !flats.is_disjoint(rest) && !is_done_ok(&done, &mut done_ok) {
        let gn = groups(solid, rest, &none);
        let joined = make(gn.clone());
        groups_none = Some(gn);
        if joined.as_ref().is_ok_and(|b| checker.will_do(b)) {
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
            if grooved.as_ref().is_ok_and(|b| checker.will_do(b)) {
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
            if grooved_none.as_ref().is_ok_and(|b| checker.will_do(b)) {
                done = grooved_none;
            }
        }
    }
    if !block.mouldings.is_empty()
        && !is_done_ok(&done, &mut done_ok)
        && let Some(apart) = inner_groups(solid, rest)
    {
        let split = make(apart);
        if split.as_ref().is_ok_and(|b| checker.is_right(b)) {
            done = split;
        }
    }
    *block = done?;
    Ok(())
}

/// Merge disconnected planar wall groups along a perpendicular axis that share an unclaimed
/// main-axis cap face (such as the two sloped sides of a dovetail or channel groove whose
/// horizontal ceiling/floor sits in `own`). Returns `None` if no groups were merged.
pub(super) fn merge_groove_groups(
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
pub(super) fn openings(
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
    let with_holes = |mut b: Block, last: Option<&Marked>| {
        b.holes = settled(holes, &b, last);
        b
    };
    // Compute candidate cuts for every group first and fail fast if any group is
    // unexplained, avoiding eager `Checker::own()` B-rep ray-casting on doomed attempts.
    let mut group_ways: Vec<(BTreeSet<usize>, Vec<Opening>)> = Vec::new();
    let mut skewed = Vec::new();
    for group in face_groups {
        let mut ways = side_cuts(solid, main, &group, claimed, around, allow_cap_loop)?;
        // It may only join openings that are there already. Beside walls that lean, the other ways
        // can't tell where it stops.
        if ways.is_empty() || !start.drafted.is_empty() {
            let joining = [Axis::X, Axis::Y, Axis::Z].map(|a| channel_between(solid, a, &group));
            ways.extend(joining.into_iter().flatten().map(|cuts| (cuts, Vec::new())));
        }
        if !start.drafted.is_empty() {
            ways.extend(shallow_bumps(solid, main, &group, claimed));
        }
        // No cut along an axis leaves a face that is square to none of them.
        let leans = |f: &usize| {
            let mut axes = [Axis::X, Axis::Y, Axis::Z].into_iter();
            axes.all(|a| solid.stance(*f, a) == Stance::Other)
        };
        let unfit =
            ways.is_empty() || ways.iter().all(|w| w.1.is_empty()) && group.iter().any(leans);
        let skews = main
            .filter(|_| unfit && checker.skews)
            .and_then(|m| skew_ways(solid, m, &group, around));
        if let Some(ways) = skews {
            skewed.extend(ways);
        } else if ways.is_empty() {
            unexplained.extend(group);
        } else {
            group_ways.push((group, ways));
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
    let skewed_none = skewed.is_empty();
    let mut put_back = Vec::new();
    // The plan so far, and what is wrong with it.
    let mut now: Option<Marked> = None;
    for (group, mut ways) in group_ways {
        let (walled, slopes): (Vec<Opening>, Vec<Skew>) = checker
            .walled_corners(main.filter(|_| checker.skews), &group)
            .into_iter()
            .unzip();
        let others = ways.len();
        ways.extend(walled);
        // Several directions may explain the same faces, so take the one that is least wrong.
        let best = if ways.len() == 1 {
            0
        } else {
            let last = now.take();
            let last = last.as_ref();
            let base = with_holes(block.clone(), last);
            let base = now.insert(checker.marked(base, last));
            let trials: Vec<(usize, Marked)> = ways
                .iter()
                .map(|w| {
                    let mut trial = block.clone();
                    trial.cuts.extend(w.0.iter().cloned());
                    if !w.1.is_empty() {
                        merge_edges(&mut trial.cut_edges, collect_edges(w.1.clone()));
                    }
                    let trial = with_holes(trial, Some(base));
                    let trial = checker.marked(trial, Some(base));
                    (trial.wrong(), trial)
                })
                .collect();
            let min_fast = trials.iter().map(|(w, _)| *w).min().unwrap_or(0);
            let window = (checker.own().len() / 200).max(20);
            let mut shortlist: Vec<usize> = trials
                .iter()
                .enumerate()
                .filter(|(_, (w, _))| *w <= min_fast + window)
                .map(|(i, _)| i)
                .collect();
            shortlist.sort_by_key(|&i| (trials[i].0, ways[i].0.len(), ways[i].1.len()));
            shortlist.truncate(16);
            // A cut that is open on the inside of a ring can run on into its far side, and put
            // another opening there right by chance, so there what it spoils comes first.
            if !block.mouldings.is_empty() {
                let spoils: BTreeMap<usize, (bool, usize)> = shortlist
                    .iter()
                    .map(|&i| {
                        let cuts = &ways[i].0;
                        let broken = checker.broken(&block, &trials[i].1.block, cuts);
                        (i, (cuts.iter().any(Prism::pinched), broken))
                    })
                    .collect();
                let least = spoils.values().min().copied().unwrap_or_default();
                if least.1 > 0 {
                    return Err("every way to cut an opening takes too much".into());
                }
                shortlist.retain(|i| spoils[i] == least);
                shortlist.sort_by_cached_key(|&i| {
                    let (w, spoilt) = (&ways[i], &trials[i].1);
                    let extent = w.0.iter().map(|c| c.outline.area().abs() * (c.hi - c.lo));
                    let extent: f64 = extent.sum();
                    (
                        checker.wrong_opening(spoilt, &w.0, usize::MAX),
                        w.0.len(),
                        w.1.len(),
                        // Never negative, so its bits sort as it does.
                        extent.to_bits(),
                    )
                });
                shortlist.truncate(1);
            }
            // Skip expensive `wrong_opening` B-rep ray-casting on doomed wrong-axis attempts.
            if shortlist.len() <= 1 || min_fast > 500 {
                shortlist.first().copied().unwrap_or(0)
            } else {
                let mut best_idx = shortlist[0];
                let mut best_key = (usize::MAX, true, usize::MAX, usize::MAX);
                for i in shortlist {
                    let w = &ways[i];
                    let trial = &trials[i].1.block;
                    let score = checker.wrong_opening(&trials[i].1, &w.0, best_key.0);
                    // One with an edge that nothing can treat would only be refused.
                    let lacking = has_missing_edge(trial, &trial.cut_edges, true);
                    let key = (score, lacking, w.0.len(), w.1.len());
                    if key < best_key {
                        best_key = key;
                        best_idx = i;
                    }
                }
                best_idx
            }
        };
        if best >= others {
            put_back.push(slopes[best - others].clone());
        }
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
    if let Some(main) = main.filter(|_| !skewed.is_empty()) {
        block = with_holes(block, None);
        checker.with_skews(&mut block, main, skewed)?;
        now = None;
    }
    if checker.skews && skewed_none && put_back.is_empty() {
        return Err("no cut leans".into());
    }
    let mut done = with_holes(block, now.as_ref());
    done.holes = collect_holes(done.holes);
    if !checker.skews_are_clear(&done, &put_back) {
        return Err("a slope isn't clear of what stands beside it".into());
    }
    Ok(done)
}

/// Faces that touch, together. Flats on a bar are cuts of their own, and those at one level
/// are one cut.
pub(super) fn groups(
    solid: &Solid,
    faces: &BTreeSet<usize>,
    flats: &BTreeSet<usize>,
) -> Vec<BTreeSet<usize>> {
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

/// Faces that touch, but not across a loop inside a face: what stands or opens within a face is a
/// feature of its own. Returns nothing where that makes no difference.
fn inner_groups(solid: &Solid, faces: &BTreeSet<usize>) -> Option<Vec<BTreeSet<usize>>> {
    let inner: BTreeSet<usize> = faces
        .iter()
        .flat_map(|f| {
            let outer = solid.part.outer_loop(*f);
            let loops = solid.part.faces[*f].loops.iter().enumerate();
            loops
                .filter(move |(i, _)| outer.is_some_and(|o| o != *i))
                .flat_map(|(_, l)| l.edges.iter().map(|(e, _)| *e))
        })
        .collect();
    let mut left = faces.clone();
    let mut out = Vec::new();
    while let Some(first) = left.pop_first() {
        let mut group = BTreeSet::from([first]);
        let mut todo = vec![first];
        while let Some(f) = todo.pop() {
            let edges = solid.part.faces[f].loops.iter().flat_map(|l| &l.edges);
            for (e, _) in edges.filter(|(e, _)| !inner.contains(e)) {
                for n in solid.edge_faces(*e) {
                    if left.remove(n) {
                        group.insert(*n);
                        todo.push(*n);
                    }
                }
            }
        }
        out.push(group);
    }
    (out.len() > groups(solid, faces, &BTreeSet::new()).len()).then_some(out)
}

/// Slices of an opening, and whether it's open somewhere, not closed all round.
pub(super) fn side_slabs(
    solid: &Solid,
    axis: Axis,
    group: &BTreeSet<usize>,
    rims: &BTreeMap<usize, Rim>,
    claimed: &BTreeSet<usize>,
    around: (V3, V3),
) -> Result<(Vec<Slab>, bool), String> {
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
    Ok((layers, beyond))
}
