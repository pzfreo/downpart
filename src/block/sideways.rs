//! Faces that belong to a feature on another axis, moved out of the way of the main one.

use super::*;

/// Move main-axis post-rim bosses that pierce strictly into a rim bevel's axial band
/// (with an axial end strictly between the rim's lo and hi) from `own` into `rest`, so the
/// base stock and its rim treatment are planned first and the piercing boss is applied
/// afterwards in `cuts`.
pub(super) fn rim_piercers(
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

/// Move windows through a wall whose rounded corners were taken for treated edges, as they are
/// where the window reaches down into the rounds at the wall's foot.
pub(super) fn wall_windows(
    solid: &Solid,
    axis: Axis,
    own: &mut BTreeSet<usize>,
    rims: &mut BTreeMap<usize, Rim>,
    rest: &mut BTreeSet<usize>,
) -> bool {
    let flats: Vec<(usize, V3)> = own
        .iter()
        .filter(|f| solid.stance(**f, axis) == Stance::Wall)
        .filter_map(|f| match &solid.part.faces[*f].surface {
            Surface::Plane { frame } => Some((*f, frame.z)),
            _ => None,
        })
        .collect();
    // A hollow round about the way through the wall.
    let corner = |f: usize, way: V3| match &solid.part.faces[f].surface {
        Surface::Cylinder { frame, .. } => solid.outward(f).is_some_and(|(at, n)| {
            dot(frame.z, way).abs() > 1. - 1e-9 && dot(sub(at, frame.origin), n) < 0.
        }),
        _ => false,
    };
    let mut moved = BTreeSet::new();
    for (i, (a, way)) in flats.iter().enumerate() {
        for (b, _) in flats[i + 1..]
            .iter()
            .filter(|(_, w)| dot(*w, *way).abs() > 1. - 1e-9)
        {
            let both = &solid.neighbours(*a) & &solid.neighbours(*b);
            let mut next: Vec<usize> = both
                .iter()
                .copied()
                .filter(|f| rims.contains_key(f) && corner(*f, *way))
                .collect();
            while let Some(f) = next.pop() {
                if moved.insert(f) {
                    next.extend(solid.neighbours(f).intersection(&both));
                }
            }
        }
    }
    for f in &moved {
        own.remove(f);
        rims.remove(f);
        rest.insert(*f);
    }
    !moved.is_empty()
}

/// Carry straight rims on across the windows that interrupt them, if there are any. An edge is
/// treated whole, and the window is cut afterwards, so the wall has to be there until then.
pub(super) fn span_windows(block: &mut Block) -> bool {
    let mut any = false;
    let mut edges = std::mem::take(&mut block.edges);
    for e in &mut edges {
        for run in &mut e.runs {
            let down = if run.up == e.convex {
                -e.along
            } else {
                e.along
            };
            let walled = |from: P2, to: P2| {
                let l = crate::flat::dist(from, to);
                let d = sub2(to, from).map(|v| v / l * 10. * JOIN);
                [0.1, 0.5, 0.9].iter().all(|s| {
                    let c = [0, 1].map(|k| from[k] + s * (to[k] - from[k]));
                    [0.05, 0.5, 0.95].iter().all(|deep| {
                        let holds = |side: f64| {
                            let at = [c[0] - side * d[1], c[1] + side * d[0]];
                            block.stock_holds(lift(run.axis, at, run.height + deep * down))
                        };
                        holds(1.) != holds(-1.)
                    })
                })
            };
            let joins = |p: &Piece, q: &Piece| {
                let (d, l) = (sub2(p.end, p.start), p.length());
                let ahead = |c: P2| {
                    let v = sub2(c, p.start);
                    let off = (d[0] * v[1] - d[1] * v[0]) / l;
                    (off.abs() < JOIN).then_some((d[0] * v[0] + d[1] * v[1]) / l)
                };
                p.bow.is_none()
                    && q.bow.is_none()
                    && matches!((ahead(q.start), ahead(q.end)), (Some(a), Some(b))
                        if -JOIN < a && a < b && l < b
                            && (a < l + JOIN || walled(p.end, q.start)))
            };
            let mut i = 0;
            while i < run.pieces.len() {
                let p = run.pieces[i];
                let far = |j: &usize| crate::flat::dist(p.start, run.pieces[*j].start);
                let next = (0..run.pieces.len())
                    .filter(|j| joins(&p, &run.pieces[*j]))
                    .min_by(|a, b| far(a).total_cmp(&far(b)));
                match next {
                    Some(j) => {
                        any = true;
                        run.pieces[i] = Piece::line(p.start, run.pieces[j].end);
                        run.pieces.remove(j);
                        i -= usize::from(j < i);
                    }
                    None => i += 1,
                }
            }
        }
    }
    block.edges = edges;
    any
}

fn sub2(a: P2, b: P2) -> P2 {
    [a[0] - b[0], a[1] - b[1]]
}

/// Move the faces of side openings from the main outline to the rest: an opening through a
/// wall is drawn from its own side, even where some of its faces run along the main axis.
pub(super) fn sideways(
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
pub(super) fn sideways_islands(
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
pub(super) fn sideways_walls(
    solid: &Solid,
    axis: Axis,
    own: &mut BTreeSet<usize>,
    rims: &mut BTreeMap<usize, Rim>,
    rest: &mut BTreeSet<usize>,
    claimed: &BTreeSet<usize>,
) -> bool {
    sideways_walls_inner(solid, axis, own, rims, rest, claimed, false)
}

pub(super) fn sideways_walls_inner(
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
