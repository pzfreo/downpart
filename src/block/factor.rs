//! Overlapping slabs made into one base with tabs and notches, and equal cuts into one.

use super::*;

impl<'a> Checker<'a> {
    /// Merge axially adjacent slabs where one cross-section is a clean subset of the other,
    /// extending the simpler slab across both spans and factoring the perimeter difference
    /// into small additive tabs/bosses or subtractive pockets. Every step is verified with
    /// [`Checker::check`] so geometry never changes. Returns the resulting block and whether
    /// any factorization succeeded.
    pub(super) fn factor_slabs(&self, mut block: Block) -> (Block, bool) {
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
                                && self.is_right(&cand)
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
                                && self.is_right(&cand)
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
}

/// Drop duplicate cuts and remap any hole mouth that pointed at a shifted cut index.
pub(super) fn dedup_cuts(block: &mut Block) -> Result<(), String> {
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
pub(super) fn loop_contained_in(small: &Loop, big: &Loop) -> bool {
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
pub(super) fn split_loop_at_points(pieces: &[Piece], splits: &[P2]) -> Vec<Piece> {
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
pub(super) fn chord_crosses_chain(a: P2, b: P2, chain: &[Piece]) -> bool {
    chain.iter().enumerate().any(|(idx, p)| {
        let touches_ends = idx == 0 || idx + 1 == chain.len();
        segment_crosses_piece(a, b, p, touches_ends)
    })
}

/// Extract closed loops for each contiguous protruding chain of `big \ small` (when `small ⊆ big`).
pub(super) fn extract_additive_protrusions(big: &Loop, small: &Loop) -> Option<Vec<Loop>> {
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
pub(super) fn extract_subtractive_notches(small: &Loop, big: &Loop) -> Option<Vec<Loop>> {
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
pub(super) fn solid_protected_for_drop(block: &Block, solid_idx: usize) -> bool {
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
pub(super) fn solid_moving_end_protected(block: &Block, solid_idx: usize, moving_hi: bool) -> bool {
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
pub(super) fn edges_touch_span(block: &Block, axis: Axis, lo: f64, hi: f64) -> bool {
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
pub(super) fn try_apply_additive_factor(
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
pub(super) fn try_apply_subtractive_factor(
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
