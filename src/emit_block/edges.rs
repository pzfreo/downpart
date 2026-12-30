//! Chamfers and fillets, and the points that pick their edges.

use super::*;

/// Format a `fillet(...)` or `chamfer(...)` call, wrapping 3+ long `edges(...)` terms onto lines.
pub(super) fn write_edge_call(
    body: &mut String,
    name: &str,
    op: &str,
    terms: &[String],
    tail: &str,
) {
    let single = format!("  {name} = {op}({}, {tail})", terms.join(" + "));
    if terms.len() < 3 || single.len() <= 100 {
        let _ = writeln!(body, "{single}");
        return;
    }
    let _ = writeln!(body, "  {name} = {op}(");
    for (i, term) in terms.iter().enumerate() {
        if i == 0 {
            let _ = write!(body, "    {term}");
        } else {
            let _ = write!(body, "\n      + {term}");
        }
    }
    let _ = writeln!(body, ",\n    {tail}\n  )");
}

pub(super) fn edges(
    sheet: &mut Sheet,
    b: &Block,
    e: &Edges,
    n: &str,
    names: &[String],
    emitted: &[(&Prism, EmittedOutline)],
) {
    let mut terms = Vec::new();
    let mut faces: Vec<String> = Vec::new();
    for r in &e.runs {
        match r.rim_of {
            Some(i) => {
                let cap = format!("{}.{}", names[i], end_word(r.axis, r.up));
                terms.push(format!("edges({cap}, {}.sides)", names[i]));
                faces.push(cap);
            }
            None => {
                let at = sheet.height_or_number(r.axis, r.height);
                for p in chain_middles(r, emitted) {
                    let mut c = [String::new(), String::new(), String::new()];
                    let [u, v] = across(r.axis);
                    c[u] = number_fine(p[0]);
                    c[v] = number_fine(p[1]);
                    c[r.axis.index()] = at.clone();
                    terms.push(format!("edges(near: [{}])", c.join(", ")));
                }
                for i in capped(b, r) {
                    faces.push(format!("{}.{}", names[i], end_word(r.axis, r.up)));
                }
            }
        }
    }
    let l = label(n);
    sheet.body.push('\n');
    if e.round {
        if let Some(capped) = capped_fillet_radius(e, emitted) {
            param_fine(
                &mut sheet.params,
                &format!("{n}_r"),
                capped,
                &format!("{l} radius"),
            );
        } else {
            param(
                &mut sheet.params,
                &format!("{n}_r"),
                e.across,
                &format!("{l} radius"),
            );
        }
        write_edge_call(&mut sheet.body, n, "fillet", &terms, &format!("{n}_r"));
    } else if (e.along - e.across).abs() < JOIN {
        param(
            &mut sheet.params,
            &format!("{n}_size"),
            e.across,
            &format!("{l} size"),
        );
        write_edge_call(&mut sheet.body, n, "chamfer", &terms, &format!("{n}_size"));
    } else {
        param(
            &mut sheet.params,
            &format!("{n}_across"),
            e.across,
            &format!("{l} across the face"),
        );
        param(
            &mut sheet.params,
            &format!("{n}_along"),
            e.along,
            &format!("{l} along the side"),
        );
        // One on a side of the body has no end to name, so a point on the face picks it.
        if faces.is_empty()
            && let Some(face) = e
                .runs
                .first()
                .and_then(|r| face_beside(b, r, e.across, names))
        {
            faces.push(face);
        }
        let mut seen = std::collections::BTreeSet::new();
        faces.retain(|f| seen.insert(f.clone()));
        let along = if faces.is_empty() {
            String::new()
        } else {
            format!(", along: {}", faces.join(" + "))
        };
        write_edge_call(
            &mut sheet.body,
            n,
            "chamfer",
            &terms,
            &format!("[{n}_across, {n}_along]{along}"),
        );
    }
}

/// The face that a rim is on, by a point beside it and the body that it's a side of.
fn face_beside(b: &Block, r: &Run, across: f64, names: &[String]) -> Option<String> {
    let piece = r.pieces.first()?;
    // The material, and so the face, is on the left.
    let (a, m, z) = (piece.at(0.49), piece.at(0.5), piece.at(0.51));
    let far = 1.5 * across / crate::flat::dist(a, z);
    let on = [m[0] - (z[1] - a[1]) * far, m[1] + (z[0] - a[0]) * far];
    let at = |height: f64| crate::solid::lift(r.axis, on, height);
    let step = if r.up { 1e-3 } else { -1e-3 };
    let (inside, outside) = (at(r.height - step), at(r.height + step));
    let holds = |s: &Prism, p: [f64; 3]| {
        let t = p[s.axis.index()];
        s.lo < t && t < s.hi && s.contains_uv(crate::solid::flatten(s.axis, p))
    };
    let of = |s: &Prism| s.adds && holds(s, inside) && !holds(s, outside);
    let solid = b.solids.iter().position(of);
    let loft = |l: &crate::loft::Loft| l.holds(inside) && !l.holds(outside);
    let body = if let Some(i) = solid {
        names.get(i)?.clone()
    } else if let Some(i) = b.lofts.iter().position(loft) {
        loft_name(b, i)
    } else {
        let mut all = b.mouldings.iter();
        all.any(|m| m.holds(inside) && !m.holds(outside))
            .then(|| "moulding".to_string())?
    };
    Some(format!(
        "{body}.near([{}])",
        at(r.height).map(number_fine).join(", ")
    ))
}

/// When 6-decimal rounding would push a fillet radius slightly above an emitted corner
/// arc of the same nominal radius on the treated cap, cap it at the emitted arc's radius
/// (floored to 10 decimals) so the kernel does not reject the fillet as wider than the corner.
pub(super) fn capped_fillet_radius(e: &Edges, emitted: &[(&Prism, EmittedOutline)]) -> Option<f64> {
    let rounded_r = tidy(e.across);
    let mut capped: Option<f64> = None;
    for r in &e.runs {
        for (s, outline) in emitted {
            if s.axis != r.axis || r.height < s.lo - JOIN || r.height > s.hi + JOIN {
                continue;
            }
            for piece in &outline.pieces {
                let Some(b) = piece.bow else { continue };
                let rad = crate::flat::dist(piece.start, b.centre)
                    .min(crate::flat::dist(piece.end, b.centre));
                // Ignore sub-picometre IEEE-754 subtraction noise (e.g. `10.0 - 8.8 = 1.2 - 1 ULP`)
                // and ignore genuinely distinct corner radii (>= 5e-6 mm smaller).
                let diff = rounded_r - rad;
                if diff <= 1e-12 || diff >= 5e-6 {
                    continue;
                }
                let mid = piece.at(0.5);
                let touches = r.pieces.iter().any(|rp| {
                    rp.distance(mid).0 < JOIN
                        || rp.distance(piece.start).0 < JOIN
                        || rp.distance(piece.end).0 < JOIN
                });
                if touches {
                    let scaled = (rad * 1e10).floor();
                    let mut floor10 = scaled / 1e10;
                    if floor10 > rad {
                        floor10 = (scaled - 1.) / 1e10;
                    }
                    if floor10 > 0. {
                        capped = Some(capped.map_or(floor10, |prev| prev.min(floor10)));
                    }
                }
            }
        }
    }
    capped
}

/// The extrudes whose ends a run of edges is on, which may be several side by side.
pub(super) fn capped(b: &Block, r: &Run) -> Vec<usize> {
    let level = |s: &Prism| {
        let end = if r.up { s.hi } else { s.lo };
        s.adds && s.axis == r.axis && (end - r.height).abs() < JOIN
    };
    // Bosses on other sides come after the body, and so do their names.
    let all: Vec<&Prism> = b.solids.iter().chain(&b.cuts).collect();
    let ends: Vec<usize> = (0..all.len()).filter(|i| level(all[*i])).collect();
    let beside = |i: &usize| {
        r.pieces
            .iter()
            .any(|p| all[*i].boundary_distance(p.at(0.5)) < JOIN)
    };
    let on: Vec<usize> = ends.iter().copied().filter(beside).collect();
    if on.is_empty() {
        ends.into_iter().take(1).collect()
    } else {
        on
    }
}

/// Closest point on a straight line or circular arc piece, and whether it lies strictly
/// in the interior of the piece (or anywhere on a full 360-degree circle).
pub(super) fn closest_on_piece(piece: &Piece, p: P2) -> (f64, P2, bool) {
    if let (Some(b), Some(r)) = (piece.bow, piece.radius()) {
        if crate::flat::dist(p, b.centre) < 1e-12 {
            return (r, piece.start, false);
        }
        let full = crate::flat::near(piece.start, piece.end);
        let sweep = piece.sweep();
        let a0 = (piece.start[1] - b.centre[1]).atan2(piece.start[0] - b.centre[0]);
        let ap = (p[1] - b.centre[1]).atan2(p[0] - b.centre[0]);
        let mut turn = (ap - a0).rem_euclid(std::f64::consts::TAU);
        if sweep < 0. {
            turn = std::f64::consts::TAU - turn;
        }
        if full || (turn > 0. && turn < sweep.abs()) {
            let proj = [b.centre[0] + r * ap.cos(), b.centre[1] + r * ap.sin()];
            return (crate::flat::dist(p, proj), proj, true);
        }
        let d_start = crate::flat::dist(p, piece.start);
        let d_end = crate::flat::dist(p, piece.end);
        return if d_start <= d_end {
            (d_start, piece.start, false)
        } else {
            (d_end, piece.end, false)
        };
    }
    let d = [piece.end[0] - piece.start[0], piece.end[1] - piece.start[1]];
    let l2 = d[0] * d[0] + d[1] * d[1];
    if l2 < 1e-24 {
        return (crate::flat::dist(p, piece.start), piece.start, false);
    }
    let s = ((p[0] - piece.start[0]) * d[0] + (p[1] - piece.start[1]) * d[1]) / l2;
    let clamped = s.clamp(0., 1.);
    let proj = [
        piece.start[0] + d[0] * clamped,
        piece.start[1] + d[1] * clamped,
    ];
    (crate::flat::dist(p, proj), proj, s > 0. && s < 1.)
}

/// Unit tangent direction of a line or circular arc at point `p` on it.
fn piece_tangent(piece: &Piece, p: P2) -> Option<P2> {
    if let Some(b) = piece.bow {
        let rx = p[0] - b.centre[0];
        let ry = p[1] - b.centre[1];
        let l = rx.hypot(ry);
        if l < 1e-12 {
            return None;
        }
        return Some([-ry / l, rx / l]);
    }
    let dx = piece.end[0] - piece.start[0];
    let dy = piece.end[1] - piece.start[1];
    let l = dx.hypot(dy);
    (l > 1e-12).then_some([dx / l, dy / l])
}

/// Snap a query point onto the actually emitted (rounded) sketch boundary or spline knot
/// so `edges(near: ...)` lands squarely on the rebuilt Partdown edge.
pub(super) fn snap_to_emitted(chain: &[&Piece], best: &Piece, relevant: &[&EmittedOutline]) -> P2 {
    let mut raw = best.at(0.5);
    if best.curve != 0 {
        // Open ends of a directed chain (start with no predecessor, end with no successor)
        // are avoided so the picked spline knot stays strictly inside this run.
        let mut open_ends = Vec::new();
        for (i, p) in chain.iter().enumerate() {
            let has_prev = chain
                .iter()
                .enumerate()
                .any(|(j, q)| j != i && crate::flat::near(q.end, p.start));
            if !has_prev {
                open_ends.push(p.start);
            }
            let has_next = chain
                .iter()
                .enumerate()
                .any(|(j, q)| j != i && crate::flat::near(q.start, p.end));
            if !has_next {
                open_ends.push(p.end);
            }
        }
        // First project analytically onto emitted ellipses so `edges(near:)` lands
        // squarely on the exact rebuilt rim even on large ellipses, staying off the
        // `th = 0` seam and any open endpoints of the chain.
        const ELLIPSE_SNAP_TOL: f64 = 5e-3;
        let mut best_ellipse: Option<(f64, P2)> = None;
        for outline in relevant {
            for ell in &outline.ellipses {
                let Some((d, mut proj, th)) = ell.project(raw) else {
                    continue;
                };
                if d >= ELLIPSE_SNAP_TOL {
                    continue;
                }
                let near_seam = |a: f64| {
                    let rem = a.rem_euclid(std::f64::consts::TAU);
                    rem < 1e-3 || std::f64::consts::TAU - rem < 1e-3
                };
                let bad = |pt: P2, a: f64| {
                    near_seam(a) || open_ends.iter().any(|e| crate::flat::near(*e, pt))
                };
                if bad(proj, th) {
                    let mut nudged = None;
                    'nudge: for step in [0.02_f64, 0.005, 0.0015] {
                        for sign in [1., -1.] {
                            let a = th + sign * step;
                            let cand = ell.eval(a);
                            if !bad(cand, a)
                                && chain
                                    .iter()
                                    .any(|cp| cp.distance(cand).0 < ELLIPSE_SNAP_TOL)
                            {
                                nudged = Some(cand);
                                break 'nudge;
                            }
                        }
                    }
                    if let Some(cand) = nudged {
                        proj = cand;
                    } else if near_seam(th) {
                        proj = ell.eval(th + 0.002);
                    }
                }
                if best_ellipse.is_none_or(|(prev, _)| d < prev) {
                    best_ellipse = Some((d, proj));
                }
            }
        }
        if let Some((_, pt)) = best_ellipse {
            return pt;
        }
        let mut best_knot: Option<(f64, P2)> = None;
        for outline in relevant {
            for &knot in &outline.spline_knots {
                if !chain.iter().any(|cp| cp.distance(knot).0 < JOIN) {
                    continue;
                }
                if open_ends.iter().any(|e| crate::flat::near(*e, knot)) {
                    continue;
                }
                let d = crate::flat::dist(raw, knot);
                if best_knot.is_none_or(|(prev, _)| d < prev) {
                    best_knot = Some((d, knot));
                }
            }
        }
        if let Some((_, knot)) = best_knot {
            return knot;
        }
        return raw;
    }
    if best.bow.is_some() {
        // A circular arc (or 180°-rotated full circle) whose midpoint lands on an emitted full
        // circle's `0°` seam vertex (`piece.start == piece.end`) triggers ambiguous edge selection
        // in PartUp (cylinder seam vs circular rim); nudge onto an off-seam interior point.
        let hits_circle_seam = |q: P2| {
            relevant.iter().any(|outline| {
                outline.pieces.iter().any(|piece| {
                    piece.bow.is_some()
                        && crate::flat::near(piece.start, piece.end)
                        && crate::flat::near(piece.start, q)
                })
            })
        };
        if hits_circle_seam(raw) {
            for t in [0.37_f64, 0.63, 0.25, 0.75] {
                let cand = best.at(t);
                if !hits_circle_seam(cand) {
                    raw = cand;
                    break;
                }
            }
        }
    }
    let Some(t_best) = piece_tangent(best, raw) else {
        return raw;
    };
    let mut snapped: Option<(f64, P2)> = None;
    for outline in relevant {
        for piece in &outline.pieces {
            if piece.bow.is_some() != best.bow.is_some() {
                continue;
            }
            if let (Some(r1), Some(r2)) = (piece.radius(), best.radius())
                && (r1 - r2).abs() >= JOIN
            {
                continue;
            }
            let (d, proj, interior) = closest_on_piece(piece, raw);
            if !interior || d >= JOIN {
                continue;
            }
            let Some(t_piece) = piece_tangent(piece, proj) else {
                continue;
            };
            if (t_piece[0] * t_best[0] + t_piece[1] * t_best[1]).abs() <= 0.99 {
                continue;
            }
            if snapped.is_none_or(|(prev, _)| d < prev) {
                snapped = Some((d, proj));
            }
        }
    }
    snapped.map_or(raw, |(_, p)| p)
}

/// The middle of one piece in each smooth run, since a fillet follows a run by itself.
pub(super) fn chain_middles(r: &Run, emitted: &[(&Prism, EmittedOutline)]) -> Vec<P2> {
    let relevant: Vec<&EmittedOutline> = emitted
        .iter()
        .filter(|(s, _)| s.axis == r.axis && s.lo - JOIN <= r.height && r.height <= s.hi + JOIN)
        .map(|(_, o)| o)
        .collect();
    let heading = |p: &Piece, share: f64| {
        let (a, b) = (p.at(share - 1e-4), p.at(share + 1e-4));
        (b[1] - a[1]).atan2(b[0] - a[0])
    };
    let follows = |a: &Piece, b: &Piece| {
        crate::flat::near(a.end, b.start)
            && (a.curve != 0 && a.curve == b.curve || {
                let turn = heading(b, 0.) - heading(a, 1.);
                turn.sin().abs() < 2e-3 && turn.cos() > 0.
            })
    };
    let mut left: Vec<&Piece> = r.pieces.iter().collect();
    let mut out = Vec::new();
    while let Some(first) = left.pop() {
        let mut chain = vec![first];
        while let Some(i) = left
            .iter()
            .position(|p| chain.iter().any(|c| follows(c, p) || follows(p, c)))
        {
            chain.push(left.swap_remove(i));
        }
        if let Some(best) = chain
            .iter()
            .max_by(|a, b| a.length().total_cmp(&b.length()))
        {
            out.push(snap_to_emitted(&chain, best, &relevant));
        }
    }
    out.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    out
}
