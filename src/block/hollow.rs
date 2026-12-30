//! Outlines inside outlines, folded into hollow prisms.

use super::*;

/// Whether `inner` lies strictly inside `outer` (no crossing or grazing wall contact).
pub(super) fn strictly_inside(inner: &Loop, outer: &Loop) -> bool {
    if inner.pieces.is_empty() || outer.pieces.is_empty() {
        return false;
    }
    let inner_ok = inner.pieces.iter().all(|q| {
        [0., 0.25, 0.5, 0.75].into_iter().all(|s| {
            let pt = q.at(s);
            outer.contains(pt) && outer.is_clear_of(pt, JOIN)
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

/// Whether two loops overlap, nest or touch, so that they can't both be voids of one outline.
fn meet(a: &Loop, b: &Loop) -> bool {
    loops_overlap(a, b) || a.touches(b)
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
pub(super) fn fold_hollow(prisms: &[Prism]) -> Option<Vec<Prism>> {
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
    // One that touches the outer outline, or another inside it, can't be drawn in one sketch
    // with it, and stays an extrude or cut of its own.
    let touching: Vec<usize> = (0..prisms.len())
        .filter(|&i| {
            let Some(pid) = parent[i] else { return false };
            let inner = &prisms[i];
            inner.outline.touches(&prisms[pid].outline)
                || (0..prisms.len()).any(|k| {
                    let other = &prisms[k];
                    k != i
                        && parent[k] == Some(pid)
                        && other.lo < inner.hi - JOIN
                        && inner.lo < other.hi - JOIN
                        && !other.outline.same(&inner.outline)
                        && other.outline.touches(&inner.outline)
                })
        })
        .collect();
    for i in touching {
        parent[i] = None;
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
            if single.voids.iter().any(|v| meet(v, &norm_inner)) {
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
                    || !meet(&norm_kids[a], &norm_kids[b])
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
                    if band.voids.iter().any(|v| meet(v, norm_inner)) {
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
