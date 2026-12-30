//! Equal prisms written once, with `repeat` or `spin`.

use super::*;

pub(super) enum PatternKind {
    Single,
    Repeat {
        template: Loop,
        template_named: Option<Named>,
        centres: Vec<P2>,
    },
    Spin {
        centre: P2,
        template: Loop,
        template_named: Option<Named>,
        turn_deg: Option<f64>,
        member_angles: Vec<f64>,
    },
}

pub(super) struct PrismGroup {
    pub(super) members: Vec<usize>,
    pub(super) kind: PatternKind,
}

pub(super) fn group_word(
    b: &Block,
    slice: &[Prism],
    g: &PrismGroup,
    is_solids: bool,
) -> &'static str {
    let rep = &slice[g.members[0]];
    if g.members.len() == 1 {
        let folded = b.solids.iter().any(Prism::is_bend);
        let first_solid = is_solids && g.members[0] == 0;
        return match (first_solid, rep.adds, rep.named) {
            (true, ..) => "base",
            (_, true, _) if rep.is_bend() => "bend",
            (_, true, _) if folded => "panel",
            (_, true, Some(Named::Circle { .. })) => "boss",
            (_, true, _) => "block",
            (_, false, Some(Named::Circle { .. })) => "bore",
            (_, false, Some(Named::Slot { .. })) => "slot",
            (_, false, _) if through(b, rep) && rep.channel(b) => "channel",
            (_, false, _) if through(b, rep) => "opening",
            (_, false, _) => "pocket",
        };
    }
    let named = match &g.kind {
        PatternKind::Repeat { template_named, .. } | PatternKind::Spin { template_named, .. } => {
            *template_named
        }
        PatternKind::Single => rep.named,
    };
    match (rep.adds, named) {
        (true, Some(Named::Circle { .. })) => "bosses",
        (true, _) => "blocks",
        (false, Some(Named::Circle { .. })) => "bores",
        (false, Some(Named::Slot { .. })) => "slots",
        (false, _) if through(b, rep) && rep.channel(b) => "channels",
        (false, _) if through(b, rep) => "openings",
        (false, _) => "pockets",
    }
}

fn centroid_2d(l: &Loop, named: Option<Named>) -> P2 {
    match named {
        Some(Named::Circle { centre, .. })
        | Some(Named::Rect { centre, .. })
        | Some(Named::Ngon { centre, .. })
        | Some(Named::Ellipse { centre, .. }) => centre,
        Some(Named::Slot { from, to, .. }) => [0.5 * (from[0] + to[0]), 0.5 * (from[1] + to[1])],
        None => {
            let mut sum = [0., 0.];
            let mut total = 0.;
            for p in &l.pieces {
                let len = p.length();
                let m = p.at(0.5);
                sum[0] += m[0] * len;
                sum[1] += m[1] * len;
                total += len;
            }
            if total > 1e-12 {
                [sum[0] / total, sum[1] / total]
            } else {
                let (lo, hi) = l.bounds();
                [0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1])]
            }
        }
    }
}

fn translate_loop(l: &Loop, d: P2) -> Loop {
    Loop {
        pieces: l
            .pieces
            .iter()
            .map(|p| Piece {
                start: [p.start[0] + d[0], p.start[1] + d[1]],
                end: [p.end[0] + d[0], p.end[1] + d[1]],
                bow: p.bow.map(|b| Bow {
                    centre: [b.centre[0] + d[0], b.centre[1] + d[1]],
                    ccw: b.ccw,
                }),
                curve: p.curve,
            })
            .collect(),
    }
}

pub(super) fn rotate_loop(l: &Loop, origin: P2, rad: f64) -> Loop {
    let (s, c) = rad.sin_cos();
    let rot = |p: P2| -> P2 {
        let x = p[0] - origin[0];
        let y = p[1] - origin[1];
        [origin[0] + x * c - y * s, origin[1] + x * s + y * c]
    };
    Loop {
        pieces: l
            .pieces
            .iter()
            .map(|p| Piece {
                start: rot(p.start),
                end: rot(p.end),
                bow: p.bow.map(|b| Bow {
                    centre: rot(b.centre),
                    ccw: b.ccw,
                }),
                curve: p.curve,
            })
            .collect(),
    }
}

fn translate_named(n: Option<Named>, d: P2) -> Option<Named> {
    n.map(|named| match named {
        Named::Circle { centre, diameter } => Named::Circle {
            centre: [centre[0] + d[0], centre[1] + d[1]],
            diameter,
        },
        Named::Rect {
            centre,
            width,
            height,
            corner,
            turn,
        } => Named::Rect {
            centre: [centre[0] + d[0], centre[1] + d[1]],
            width,
            height,
            corner,
            turn,
        },
        Named::Ngon {
            sides,
            across,
            centre,
            turn,
            corner,
        } => Named::Ngon {
            sides,
            across,
            centre: [centre[0] + d[0], centre[1] + d[1]],
            turn,
            corner,
        },
        Named::Slot { from, to, width } => Named::Slot {
            from: [from[0] + d[0], from[1] + d[1]],
            to: [to[0] + d[0], to[1] + d[1]],
            width,
        },
        Named::Ellipse {
            centre,
            width,
            height,
            turn,
        } => Named::Ellipse {
            centre: [centre[0] + d[0], centre[1] + d[1]],
            width,
            height,
            turn,
        },
    })
}

fn prism_aabb_3d(p: &Prism) -> (V3, V3) {
    let (lo2, hi2) = p.outline.bounds();
    let [u, v] = across(p.axis);
    let mut lo = [0.; 3];
    let mut hi = [0.; 3];
    lo[p.axis.index()] = p.lo;
    hi[p.axis.index()] = p.hi;
    lo[u] = lo2[0];
    hi[u] = hi2[0];
    lo[v] = lo2[1];
    hi[v] = hi2[1];
    (lo, hi)
}

fn aabb_overlaps(a: (V3, V3), b: (V3, V3)) -> bool {
    (0..3).all(|k| a.1[k] >= b.0[k] - JOIN && b.1[k] >= a.0[k] - JOIN)
}

pub(super) fn loops_disjoint_2d(a: &Loop, b: &Loop) -> bool {
    let (alo, ahi) = a.bounds();
    let (blo, bhi) = b.bounds();
    if ahi[0] < blo[0] - JOIN
        || bhi[0] < alo[0] - JOIN
        || ahi[1] < blo[1] - JOIN
        || bhi[1] < alo[1] - JOIN
    {
        return true;
    }
    !a.touches(b) && !b.contains(a.inner_point()) && !a.contains(b.inner_point())
}

fn can_move_group_to_first(slice: &[Prism], members: &[usize]) -> bool {
    let Some(&first) = members.first() else {
        return true;
    };
    let rep = &slice[first];
    let adds = rep.adds;
    // Tighten bucket tolerance against `members[0]`, whose bounds are emitted.
    if members
        .iter()
        .skip(1)
        .any(|&m| (slice[m].lo - rep.lo).abs() >= JOIN || (slice[m].hi - rep.hi).abs() >= JOIN)
    {
        return false;
    }
    let member_set: BTreeSet<usize> = members.iter().copied().collect();
    for &m in &members[1..] {
        let mb = prism_aabb_3d(&slice[m]);
        for (j, other) in slice.iter().enumerate().take(m).skip(first + 1) {
            if member_set.contains(&j) || (!adds && other.adds == adds) {
                continue;
            }
            if aabb_overlaps(mb, prism_aabb_3d(other)) {
                return false;
            }
        }
    }
    for (ai, &i) in members.iter().enumerate() {
        for &j in &members[ai + 1..] {
            if !loops_disjoint_2d(&slice[i].outline, &slice[j].outline) {
                return false;
            }
        }
    }
    true
}

fn is_axis_aligned_named(n: Option<Named>) -> bool {
    match n {
        Some(Named::Ellipse { turn, .. })
        | Some(Named::Rect { turn, .. })
        | Some(Named::Ngon { turn, .. }) => turn.abs() < 1e-6,
        Some(_) => true,
        None => false,
    }
}

fn loop_perimeter(l: &Loop) -> f64 {
    l.pieces.iter().map(Piece::length).sum()
}

pub(super) fn try_spin_group(slice: &[Prism], idxs: &[usize]) -> Option<PrismGroup> {
    if idxs.len() < 3 {
        return None;
    }
    let k = idxs.len();
    let centres: Vec<P2> = idxs
        .iter()
        .map(|&i| centroid_2d(&slice[i].outline, slice[i].named))
        .collect();
    let raw_c = [
        centres.iter().map(|p| p[0]).sum::<f64>() / k as f64,
        centres.iter().map(|p| p[1]).sum::<f64>() / k as f64,
    ];
    let centre = raw_c.map(tidy);
    let r = crate::flat::dist(centre, centres[0]);
    if r <= JOIN
        || !centres
            .iter()
            .all(|&p| (crate::flat::dist(centre, p) - r).abs() < JOIN)
    {
        return None;
    }
    // Order members around the ring by angle in [0, TAU).
    let mut ring: Vec<(f64, usize, P2)> = idxs
        .iter()
        .zip(&centres)
        .map(|(&idx, &p)| {
            let mut a = (p[1] - centre[1]).atan2(p[0] - centre[0]);
            if a < -1e-6 {
                a += std::f64::consts::TAU;
            }
            if a > std::f64::consts::TAU - 1e-6 {
                a = 0.;
            }
            (a, idx, p)
        })
        .collect();
    ring.sort_by(|a, b| a.0.total_cmp(&b.0));
    let step = std::f64::consts::TAU / k as f64;
    let ang_tol = (JOIN / r).max(1e-4);
    let a0 = ring[0].0;
    if !ring
        .iter()
        .enumerate()
        .all(|(m, (a, _, _))| (a - (a0 + m as f64 * step)).abs() < ang_tol)
    {
        return None;
    }
    // If all members are already translationally identical (e.g. circles or upright hexes),
    // prefer `repeat(..., at: ring(...))` over `spin(...)`.
    let rep0 = &slice[ring[0].1];
    let all_trans_same = ring[1..].iter().all(|(_, idx, p)| {
        let d = [p[0] - ring[0].2[0], p[1] - ring[0].2[1]];
        translate_loop(&rep0.outline, d).same(&slice[*idx].outline)
    });
    if all_trans_same {
        return None;
    }
    // Pick the canonical member closest to angle 0, preferring one whose shifted outline
    // is already an axis-aligned named primitive (e.g. `rect(..., center: [r, 0])`).
    let base_pos = (0..k)
        .min_by(|&a, &b| {
            let sa = translate_loop(&slice[ring[a].1].outline, [-centre[0], -centre[1]]);
            let sb = translate_loop(&slice[ring[b].1].outline, [-centre[0], -centre[1]]);
            let na = !is_axis_aligned_named(sa.named());
            let nb = !is_axis_aligned_named(sb.named());
            na.cmp(&nb).then_with(|| ring[a].0.total_cmp(&ring[b].0))
        })
        .unwrap_or(0);
    let base_idx = ring[base_pos].1;
    let base_ang = ring[base_pos].0;
    let base_outline = &slice[base_idx].outline;
    // Verify exact rotational congruence for every member around `centre`.
    for m in 0..k {
        let target_pos = (base_pos + m) % k;
        let rot = rotate_loop(base_outline, centre, m as f64 * step);
        if !rot.same(&slice[ring[target_pos].1].outline) {
            return None;
        }
    }
    let mut members: Vec<usize> = idxs.to_vec();
    members.sort_unstable();
    if !can_move_group_to_first(slice, &members) {
        return None;
    }
    // Compute template in `centre`-relative coordinates, reducing `turn_deg` modulo `360 / k`
    // so an exact step multiple (e.g. `120 deg` on a 3-fold ring) omits redundant `turn(...)`.
    let shifted = translate_loop(base_outline, [-centre[0], -centre[1]]);
    let shifted_named = shifted.named();
    let step_deg = 360. / k as f64;
    let (template, template_named, turn_deg, shift_steps) = if is_axis_aligned_named(shifted_named)
    {
        (shifted, shifted_named, None, 0.0_f64)
    } else if base_ang.abs() > 1e-6 {
        let unrot = rotate_loop(&shifted, [0., 0.], -base_ang);
        let raw_mod = base_ang.to_degrees().rem_euclid(step_deg);
        let deg = if raw_mod < 1e-4 || (step_deg - raw_mod).abs() < 1e-4 {
            0.
        } else {
            tidy(raw_mod)
        };
        let shift_steps = ((base_ang - deg.to_radians()) / step).round();
        if let Some(named) = unrot.named()
            && rotate_loop(&unrot, [0., 0.], deg.to_radians() + shift_steps * step).same(&shifted)
        {
            (unrot, Some(named), (deg > 0.).then_some(deg), shift_steps)
        } else {
            (shifted, shifted_named, None, 0.0_f64)
        }
    } else {
        (shifted, shifted_named, None, 0.0_f64)
    };
    let member_angles: Vec<f64> = members
        .iter()
        .map(|&idx| {
            let pos = ring.iter().position(|r| r.1 == idx).unwrap();
            let steps = ((pos + k - base_pos) as f64 + shift_steps).rem_euclid(k as f64);
            steps * step
        })
        .collect();
    Some(PrismGroup {
        members,
        kind: PatternKind::Spin {
            centre,
            template,
            template_named,
            turn_deg,
            member_angles,
        },
    })
}

pub(super) fn plan_prism_groups(
    b: &Block,
    slice: &[Prism],
    offset: usize,
    protected: &BTreeSet<usize>,
) -> Vec<PrismGroup> {
    // Group eligible prisms into buckets with matching `(adds, axis, lo, hi, through)`.
    let mut buckets: Vec<Vec<usize>> = Vec::new();
    for (i, s) in slice.iter().enumerate() {
        if protected.contains(&(offset + i)) {
            continue;
        }
        let g = through(b, s);
        if let Some(bucket) = buckets.iter_mut().find(|bk| {
            let r = &slice[bk[0]];
            r.adds == s.adds
                && r.axis == s.axis
                && through(b, r) == g
                && (r.lo - s.lo).abs() < JOIN
                && (r.hi - s.hi).abs() < JOIN
        }) {
            bucket.push(i);
        } else {
            buckets.push(vec![i]);
        }
    }

    let mut groups_by_first: BTreeMap<usize, PrismGroup> = BTreeMap::new();
    let mut grouped: BTreeSet<usize> = BTreeSet::new();

    for bucket in buckets {
        if bucket.len() < 2 {
            continue;
        }
        // Step 1: rotational `spin(...)` on sub-buckets of identical (piece count, perimeter, area).
        let mut shape_bins: Vec<Vec<usize>> = Vec::new();
        for &i in &bucket {
            let p_cnt = slice[i].outline.pieces.len();
            let perim = loop_perimeter(&slice[i].outline);
            let area = slice[i].outline.area().abs();
            if let Some(bin) = shape_bins.iter_mut().find(|bin| {
                let r = &slice[bin[0]];
                r.outline.pieces.len() == p_cnt
                    && (loop_perimeter(&r.outline) - perim).abs() < JOIN * (p_cnt as f64).max(1.)
                    && (r.outline.area().abs() - area).abs() < JOIN * perim.max(1.)
            }) {
                bin.push(i);
            } else {
                shape_bins.push(vec![i]);
            }
        }
        for bin in shape_bins.into_iter().filter(|_| !b.flush) {
            if let Some(g) = try_spin_group(slice, &bin) {
                for &m in &g.members {
                    grouped.insert(m);
                }
                groups_by_first.insert(g.members[0], g);
            }
        }

        // Step 2: translational `repeat(...)` on remaining ungrouped members of this bucket.
        let remaining: Vec<usize> = bucket
            .into_iter()
            .filter(|i| !grouped.contains(i))
            .collect();
        let mut trans_classes: Vec<Vec<(usize, P2)>> = Vec::new();
        for i in remaining {
            let mut ci = centroid_2d(&slice[i].outline, slice[i].named);
            if b.flush {
                ci = ci.map(round10);
            }
            if let Some(cls) = trans_classes.iter_mut().find(|cls| {
                let (r_idx, rc) = cls[0];
                let d = [ci[0] - rc[0], ci[1] - rc[1]];
                translate_loop(&slice[r_idx].outline, d).same(&slice[i].outline)
            }) {
                cls.push((i, ci));
            } else {
                trans_classes.push(vec![(i, ci)]);
            }
        }
        for mut cls in trans_classes {
            if cls.len() < 2 {
                continue;
            }
            cls.sort_by_key(|(idx, _)| *idx);
            let members: Vec<usize> = cls.iter().map(|(idx, _)| *idx).collect();
            if !can_move_group_to_first(slice, &members) {
                continue;
            }
            let (rep_idx, rep_c) = cls[0];
            let shift = [-rep_c[0], -rep_c[1]];
            let template = translate_loop(&slice[rep_idx].outline, shift);
            let template_named = translate_named(slice[rep_idx].named, shift);
            let centres: Vec<P2> = cls.iter().map(|(_, c)| *c).collect();
            for &m in &members {
                grouped.insert(m);
            }
            groups_by_first.insert(
                members[0],
                PrismGroup {
                    members,
                    kind: PatternKind::Repeat {
                        template,
                        template_named,
                        centres,
                    },
                },
            );
        }
    }

    let mut out = Vec::new();
    for i in 0..slice.len() {
        if let Some(g) = groups_by_first.remove(&i) {
            out.push(g);
        } else if !grouped.contains(&i) {
            out.push(PrismGroup {
                members: vec![i],
                kind: PatternKind::Single,
            });
        }
    }
    out
}

fn translate_emitted(eo: &EmittedOutline, d: P2) -> EmittedOutline {
    EmittedOutline {
        pieces: eo
            .pieces
            .iter()
            .map(|p| Piece {
                start: [p.start[0] + d[0], p.start[1] + d[1]],
                end: [p.end[0] + d[0], p.end[1] + d[1]],
                bow: p.bow.map(|b| Bow {
                    centre: [b.centre[0] + d[0], b.centre[1] + d[1]],
                    ccw: b.ccw,
                }),
                curve: p.curve,
            })
            .collect(),
        spline_knots: eo
            .spline_knots
            .iter()
            .map(|p| [p[0] + d[0], p[1] + d[1]])
            .collect(),
        ellipses: eo
            .ellipses
            .iter()
            .map(|e| EmittedEllipse {
                centre: [e.centre[0] + d[0], e.centre[1] + d[1]],
                ..*e
            })
            .collect(),
    }
}

fn rotate_and_translate_emitted(eo: &EmittedOutline, rad: f64, shift: P2) -> EmittedOutline {
    let (s, c) = rad.sin_cos();
    let xform = |p: P2| -> P2 {
        [
            shift[0] + p[0] * c - p[1] * s,
            shift[1] + p[0] * s + p[1] * c,
        ]
    };
    EmittedOutline {
        pieces: eo
            .pieces
            .iter()
            .map(|p| Piece {
                start: xform(p.start),
                end: xform(p.end),
                bow: p.bow.map(|b| Bow {
                    centre: xform(b.centre),
                    ccw: b.ccw,
                }),
                curve: p.curve,
            })
            .collect(),
        spline_knots: eo.spline_knots.iter().map(|&p| xform(p)).collect(),
        ellipses: eo
            .ellipses
            .iter()
            .map(|e| {
                let st = e.st * c + e.ct * s;
                let ct = e.ct * c - e.st * s;
                EmittedEllipse {
                    centre: xform(e.centre),
                    rx: e.rx,
                    ry: e.ry,
                    st,
                    ct,
                }
            })
            .collect(),
    }
}

pub(super) fn emit_prism_group<'a>(
    sheet: &mut Sheet,
    b: &Block,
    slice: &'a [Prism],
    g: &PrismGroup,
    n: &str,
    need_geom: bool,
    emitted_prisms: &mut Vec<(&'a Prism, EmittedOutline)>,
) {
    let rep = &slice[g.members[0]];
    match &g.kind {
        PatternKind::Single => {
            let (shape, outline) = shape_and_geometry(sheet, rep, n, need_geom);
            prism_with_shape(sheet, b, rep, n, &shape);
            if need_geom {
                emitted_prisms.push((rep, outline));
            }
        }
        PatternKind::Repeat {
            template,
            template_named,
            centres,
        } => {
            let (tmpl_str, tmpl_geom) =
                loop_shape_and_geometry(sheet, rep.axis, template, *template_named, n, need_geom);
            let params = sheet.params.len();
            let (mut at_str, mut emitted_centres) = places_with_coords(sheet, centres, n);
            let mut pairs = centres.iter().zip(&emitted_centres);
            if b.flush && pairs.any(|(c, e)| crate::flat::dist(*c, *e) > 1e-9) {
                sheet.params.truncate(params);
                let list: Vec<String> = centres.iter().map(|p| point_fine(*p)).collect();
                at_str = format!("[{}]", list.join(", "));
                emitted_centres.clone_from(centres);
            }
            let shape = format!("repeat({tmpl_str}, at: {at_str})");
            prism_with_shape(sheet, b, rep, n, &shape);
            if need_geom {
                for (&m, &c) in g.members.iter().zip(&emitted_centres) {
                    emitted_prisms.push((&slice[m], translate_emitted(&tmpl_geom, c)));
                }
            }
        }
        PatternKind::Spin {
            centre,
            template,
            template_named,
            turn_deg,
            member_angles,
        } => {
            let (tmpl_str, tmpl_geom) =
                loop_shape_and_geometry(sheet, rep.axis, template, *template_named, n, need_geom);
            let base_shape = match turn_deg {
                Some(deg) => format!("turn({tmpl_str}, {} deg)", number(*deg)),
                None => tmpl_str,
            };
            let spun = format!("spin({base_shape}, count: {})", g.members.len());
            let emit_centre = centre.map(tidy);
            let shape = if emit_centre == [0., 0.] {
                spun
            } else {
                format!("move({spun}, by: {})", point(emit_centre))
            };
            prism_with_shape(sheet, b, rep, n, &shape);
            if need_geom {
                let extra = turn_deg.map(|d| tidy(d).to_radians()).unwrap_or(0.);
                for (&m, &ang) in g.members.iter().zip(member_angles) {
                    emitted_prisms.push((
                        &slice[m],
                        rotate_and_translate_emitted(&tmpl_geom, ang + extra, emit_centre),
                    ));
                }
            }
        }
    }
}
