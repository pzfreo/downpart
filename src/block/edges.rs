//! Chamfers and rounds along the rims of prisms.

use super::*;

/// Move additive bosses that sit on a convex treated cap and intrude into its chamfer/fillet
/// zone to `block.cuts` (after `block.edges`), extending their base into the rim depth so the
/// rebuilt boss fills the intersection wedge instead of being chipped by the rim. A pocket that
/// opens in such a zone is cut after it too, or the rim's treatment has no room beside it.
pub(super) fn promote_post_edge_bosses(block: &mut Block) {
    debug_assert!(block.cuts.is_empty() && block.cut_edges.is_empty() && block.holes.is_empty());
    if block.edges.is_empty() || block.solids.len() < 2 {
        return;
    }
    let mut moved = vec![false; block.solids.len()];
    let mut extend: Vec<(f64, f64)> = vec![(0., 0.); block.solids.len()];
    for (k, s) in block.solids.iter().enumerate() {
        if !s.adds {
            // What stands in a pocket has to come after it.
            let holds_more = block.solids[k + 1..]
                .iter()
                .any(|o| o.adds && o.lo < s.hi - JOIN && s.lo < o.hi - JOIN);
            moved[k] = !holds_more && block.edges.iter().any(|e| crowds(s, e));
            continue;
        }
        for e in &block.edges {
            if !e.convex {
                continue;
            }
            let probe_delta = (e.along * 0.25).clamp(1e-5, 1e-3);
            let spacing = (e.across * 0.5).max(JOIN);
            for r in &e.runs {
                if r.axis != s.axis || r.rim_of == Some(k) {
                    continue;
                }
                let sits_on = if r.up {
                    (s.lo - r.height).abs() < JOIN && s.hi > r.height + JOIN
                } else {
                    (s.hi - r.height).abs() < JOIN && s.lo < r.height - JOIN
                };
                if !sits_on {
                    continue;
                }
                let probe_h = if r.up {
                    r.height - probe_delta
                } else {
                    r.height + probe_delta
                };
                let check_probe = |q: P2| {
                    let pt = lift(r.axis, q, probe_h);
                    drawn(&block.solids, pt, false)
                        && trimmed(std::slice::from_ref(e), pt, true, |_| true) != Some(true)
                };
                // Probe along the boss boundary (and slightly inside it so edges flush with the
                // base don't miss `Loop::contains`), plus along the rim itself for overhanging
                // bosses whose perimeter lies outside the rim strip.
                let from_boss = std::iter::once(&s.outline).chain(&s.voids).any(|loop_ref| {
                    let loop_inward = if loop_ref.area() >= 0. { 1. } else { -1. };
                    loop_ref.pieces.iter().any(|p| {
                        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                        let steps = ((p.length() / spacing).ceil() as usize).clamp(8, 64);
                        (0..steps).any(|step| {
                            let q = p.at(step as f64 / steps as f64);
                            if check_probe(q) {
                                return true;
                            }
                            if let Some(t) = piece_tangent(p, q) {
                                let nudged = [
                                    q[0] - loop_inward * t[1] * JOIN,
                                    q[1] + loop_inward * t[0] * JOIN,
                                ];
                                return check_probe(nudged);
                            }
                            false
                        })
                    })
                });
                let from_rim = !from_boss
                    && r.pieces.iter().any(|rp| {
                        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                        let steps = ((rp.length() / spacing).ceil() as usize).clamp(8, 64);
                        (0..steps).any(|step| {
                            let q = rp.at(step as f64 / steps as f64);
                            let Some(t) = piece_tangent(rp, q) else {
                                return false;
                            };
                            [1., -1.].into_iter().any(|sign| {
                                let nudged = [q[0] - sign * t[1] * JOIN, q[1] + sign * t[0] * JOIN];
                                s.contains_uv(nudged) && check_probe(nudged)
                            })
                        })
                    });
                if from_boss || from_rim {
                    moved[k] = true;
                    if r.up {
                        extend[k].0 = extend[k].0.max(e.along);
                    } else {
                        extend[k].1 = extend[k].1.max(e.along);
                    }
                }
            }
        }
    }
    if !moved.iter().any(|&m| m) || moved.iter().all(|&m| m) {
        return;
    }
    let old_len = block.solids.len();
    let mut kept_solids = Vec::with_capacity(old_len);
    let mut post_bosses: Vec<(Prism, f64, f64)> = Vec::new();
    let mut kept_map = vec![0usize; old_len];
    let mut moved_indices = Vec::new();
    for (k, mut s) in block.solids.drain(..).enumerate() {
        if moved[k] {
            let (orig_lo, orig_hi) = (s.lo, s.hi);
            let (down, up) = extend[k];
            if down > 0. {
                s.lo = tidy(s.lo - down);
            }
            if up > 0. {
                s.hi = tidy(s.hi + up);
            }
            moved_indices.push(k);
            post_bosses.push((s, orig_lo, orig_hi));
        } else {
            kept_map[k] = kept_solids.len();
            kept_solids.push(s);
        }
    }
    let base = kept_solids.len();
    for (j, &old_k) in moved_indices.iter().enumerate() {
        kept_map[old_k] = base + j;
    }
    block.solids = kept_solids;
    // Move any edge runs (or partial pieces within a shared run) belonging to a promoted boss
    // into `cut_edges`, and remap `rim_of` indices.
    let mut kept_edges = Vec::new();
    let mut moved_edges = Vec::new();
    for mut e in block.edges.drain(..) {
        let mut stay = Vec::new();
        let mut go = Vec::new();
        for mut r in e.runs.drain(..) {
            if let Some(i) = &mut r.rim_of {
                let was_moved = moved[*i];
                *i = kept_map[*i];
                if was_moved {
                    go.push(r);
                } else {
                    stay.push(r);
                }
                continue;
            }
            let piece_on_moved = |p: &Piece| {
                post_bosses.iter().any(|(ms, orig_lo, orig_hi)| {
                    // Convex edges sit on the boss's own end cap; concave fillets sit at its
                    // original base where it met the supporting cap.
                    let end = if e.convex == r.up { *orig_hi } else { *orig_lo };
                    ms.axis == r.axis
                        && (end - r.height).abs() < JOIN
                        && ms.boundary_distance(p.at(0.5)) < JOIN
                })
            };
            let (go_pieces, stay_pieces): (Vec<Piece>, Vec<Piece>) =
                r.pieces.into_iter().partition(piece_on_moved);
            if !stay_pieces.is_empty() {
                stay.push(Run {
                    pieces: stay_pieces,
                    ..r
                });
            }
            if !go_pieces.is_empty() {
                go.push(Run {
                    pieces: go_pieces,
                    ..r
                });
            }
        }
        if !stay.is_empty() {
            kept_edges.push(Edges { runs: stay, ..e });
        }
        if !go.is_empty() {
            moved_edges.push(Edges { runs: go, ..e });
        }
    }
    block.edges = kept_edges;
    merge_edges(&mut block.cut_edges, moved_edges);
    let mut post_prisms: Vec<Prism> = post_bosses.into_iter().map(|(s, _, _)| s).collect();
    post_prisms.append(&mut block.cuts);
    block.cuts = post_prisms;
}

/// Whether a pocket's mouth is partly in the strip that a rim's treatment takes from its cap.
fn crowds(pocket: &Prism, e: &Edges) -> bool {
    e.convex
        && e.runs.iter().any(|r| {
            let mouth = if r.up { pocket.hi } else { pocket.lo };
            r.axis == pocket.axis
                && (mouth - r.height).abs() < JOIN
                && pocket.outline.pieces.iter().any(|p| {
                    (0..=16).any(|k| {
                        let at = p.at(f64::from(k) / 16.);
                        let off = r.pieces.iter().map(|q| q.distance(at).0);
                        let off = off.fold(f64::INFINITY, f64::min);
                        JOIN < off && off < e.across + JOIN
                    })
                })
        })
}

#[derive(Clone)]
pub(super) struct RimRun {
    pub(super) rim: Rim,
    pub(super) axis: Axis,
    pub(super) pieces: Vec<Piece>,
    pub(super) rim_of: Option<usize>,
}

pub(super) fn edge_runs(
    solid: &Solid,
    axis: Axis,
    rims: &BTreeMap<usize, Rim>,
    skip: &BTreeSet<usize>,
    solids: &[Prism],
    stock: Stock,
) -> Result<Vec<RimRun>, String> {
    let mut out: Vec<RimRun> = Vec::new();
    for (face, r) in rims {
        // A rim's faces may be split at other places than the walls below them.
        let foot = if r.up == r.convex {
            r.height - r.along
        } else {
            r.height + r.along
        };
        let mut wall: Vec<Piece> = Vec::new();
        let mut foot_pts: Vec<P2> = Vec::new();
        let mut foot_arcs: Vec<(P2, P2, P2)> = Vec::new();
        let at_foot = |p: &V3| (p[axis.index()] - foot).abs() < JOIN;
        let is_foot_edge = |e: usize| {
            let edge = &solid.part.edges[e];
            at_foot(&edge.start) && at_foot(&edge.end) && edge.samples.iter().all(at_foot)
        };
        let level = |w: &usize| {
            solid
                .part
                .shared_edges(*face, *w)
                .into_iter()
                .any(is_foot_edge)
        };
        let below = solid.neighbours(*face).into_iter();
        for w in below.filter(|w| *w != r.wall && level(w)).chain([r.wall]) {
            if solid.stance(w, axis) != Stance::Wall || (skip.contains(&w) && w != r.wall) {
                continue;
            }
            for e in solid.part.shared_edges(*face, w) {
                if is_foot_edge(e) {
                    let edge = &solid.part.edges[e];
                    let a = flatten(axis, edge.start);
                    let b = flatten(axis, edge.end);
                    foot_pts.push(a);
                    foot_pts.push(b);
                    if matches!(edge.curve, quiddity::kernel::geom::Curve::Circle { .. })
                        && dist(a, b) > JOIN
                        && edge.samples.len() >= 3
                    {
                        let mid = flatten(axis, edge.samples[edge.samples.len() / 2]);
                        foot_arcs.push((a, b, mid));
                    }
                }
            }
            // Read it close to the rim, since it may be narrower further away.
            let pieces = solid
                .unroll(w, axis, skip, stock)
                .and_then(|w| {
                    let near = 0.02 * (w.hi - w.lo);
                    w.cross(foot.clamp(w.lo + near, w.hi - near))
                })
                .ok_or("a treated edge couldn't be read")?;
            wall.extend(pieces);
        }
        if r.convex {
            wall.extend(overhung(solid, axis, *face, foot));
        }
        // One wall may have several edges on a cap, so take the pieces beside this rim.
        let b = solid.part.face_bounds(*face);
        let (lo, hi) = (flatten(axis, b.min), flatten(axis, b.max));
        let pad = r.across + 1e-3;
        let neighbour_rim_bounds: Vec<(P2, P2)> = solid
            .neighbours(*face)
            .into_iter()
            .filter(|n| {
                rims.get(n).is_some_and(|nr| {
                    (nr.height - r.height).abs() < JOIN && nr.up == r.up && nr.convex == r.convex
                }) || solid.is_rim_corner(*n, axis, rims)
            })
            .map(|n| {
                let nb = solid.part.face_bounds(n);
                (flatten(axis, nb.min), flatten(axis, nb.max))
            })
            .collect();
        let has_rim_near = |q: P2| {
            neighbour_rim_bounds
                .iter()
                .any(|(nlo, nhi)| (0..2).all(|k| nlo[k] - pad <= q[k] && q[k] <= nhi[k] + pad))
        };
        let pieces: Vec<Piece> = wall
            .into_iter()
            .flat_map(|p| {
                if stock != Stock::Bar {
                    if p.bow.is_some() {
                        clip_arc_rim_piece(p, &foot_arcs)
                    } else {
                        vec![clip_straight_rim_piece(p, &foot_pts, has_rim_near)]
                    }
                } else {
                    vec![p]
                }
            })
            .filter(|p| {
                let m = p.at(0.5);
                stock == Stock::Bar || (0..2).all(|i| lo[i] - pad < m[i] && m[i] < hi[i] + pad)
            })
            .collect();
        let same = |o: &RimRun| {
            o.axis == axis
                && (o.rim.height - r.height).abs() < JOIN
                && o.rim.up == r.up
                && o.rim.convex == r.convex
                && o.rim.round == r.round
                && (o.rim.along - r.along).abs() < JOIN
                && (o.rim.across - r.across).abs() < JOIN
        };
        match out.iter_mut().find(|o| same(o)) {
            // Two faces of one ring give the same piece on a bar.
            Some(o) => {
                for p in pieces {
                    if !o.pieces.iter().any(|q| q.same(&p)) {
                        o.pieces.push(p);
                    }
                }
            }
            None => out.push(RimRun {
                rim: *r,
                axis,
                pieces,
                rim_of: None,
            }),
        }
    }
    // Split off each extrude whose whole rim is treated, since that has a name.
    let mut named = Vec::new();
    for run in &mut out {
        for (i, s) in solids
            .iter()
            .enumerate()
            .filter(|(_, s)| s.adds && s.voids.is_empty() && run.rim.convex)
        {
            let end = if run.rim.up { s.hi } else { s.lo };
            let on = |p: &Piece| {
                s.outline.distance(p.at(0.5)) < JOIN && s.outline.distance(p.at(0.2)) < JOIN
            };
            let covered: f64 = run.pieces.iter().filter(|p| on(p)).map(Piece::length).sum();
            let whole: f64 = s.outline.pieces.iter().map(Piece::length).sum();
            // A notch in a corner leaves an outline as long as it was, so length alone won't do.
            let treated = |q: &Piece| {
                let near = |at: P2| run.pieces.iter().any(|p| p.distance(at).0 < JOIN);
                near(q.at(0.5)) && near(q.at(0.2))
            };
            if (end - run.rim.height).abs() < JOIN
                && (covered - whole).abs() < 1e-3 * whole
                && s.outline.pieces.iter().all(treated)
            {
                let (mine, others) = run.pieces.iter().partition(|p| on(p));
                named.push(RimRun {
                    rim: run.rim,
                    axis,
                    pieces: mine,
                    rim_of: Some(i),
                });
                run.pieces = others;
            }
        }
    }
    out.retain(|r| !r.pieces.is_empty());
    named.extend(out);
    Ok(named)
}

/// The parts of a rim's foot that have no wall below them, since a recess reaches up to it.
fn overhung(solid: &Solid, axis: Axis, face: usize, foot: f64) -> Vec<Piece> {
    let level = |p: &V3| (p[axis.index()] - foot).abs() < JOIN;
    let Some((inner, _)) = solid.outward(face) else {
        return Vec::new();
    };
    let inner = flatten(axis, inner);
    let caps = solid.neighbours(face).into_iter().filter(|n| {
        matches!(solid.stance(*n, axis), Stance::Cap { height, .. } if (height - foot).abs() < JOIN)
    });
    caps.flat_map(|n| solid.part.shared_edges(face, n))
        .filter_map(|e| {
            let e = &solid.part.edges[e];
            if !level(&e.start) || !level(&e.end) || !e.samples.iter().all(level) {
                return None;
            }
            let (a, b) = (flatten(axis, e.start), flatten(axis, e.end));
            let piece = match &e.curve {
                Curve::Line { .. } => Piece::line(a, b),
                Curve::Circle { frame, .. } if dist(a, b) > JOIN => {
                    let by = flatten(axis, *e.samples.get(e.samples.len() / 2)?);
                    sheet::arc(a, b, by, flatten(axis, frame.origin))
                }
                _ => return None,
            };
            Some(if behind(&piece, inner) < 0. {
                piece.reversed()
            } else {
                piece
            })
        })
        .collect()
}

/// If a straight wall piece extends past a rim's foot and no neighbouring rim meets it at
/// that end (e.g. a concave fillet stopping where a shorter block ends), clip the piece to
/// the foot extent so its midpoint stays strictly on the real edge.
pub(super) fn clip_straight_rim_piece(
    mut p: Piece,
    foot_pts: &[P2],
    has_rim_near: impl Fn(P2) -> bool,
) -> Piece {
    if p.bow.is_some() || p.curve != 0 {
        return p;
    }
    let dx = p.end[0] - p.start[0];
    let dy = p.end[1] - p.start[1];
    let len = dx.hypot(dy);
    if len <= JOIN {
        return p;
    }
    let u = [dx / len, dy / len];
    let (mut s_min, mut s_max) = (f64::INFINITY, f64::NEG_INFINITY);
    for &q in foot_pts {
        let rx = q[0] - p.start[0];
        let ry = q[1] - p.start[1];
        if (rx * u[1] - ry * u[0]).abs() < JOIN {
            let s = rx * u[0] + ry * u[1];
            s_min = s_min.min(s);
            s_max = s_max.max(s);
        }
    }
    if s_max <= s_min + JOIN {
        return p;
    }
    let s0 = s_min.clamp(0., len);
    let s1 = s_max.clamp(0., len);
    if s1 <= s0 + JOIN {
        return p;
    }
    let p0 = [p.start[0] + u[0] * s0, p.start[1] + u[1] * s0];
    let p1 = [p.start[0] + u[0] * s1, p.start[1] + u[1] * s1];
    if s0 > JOIN && !has_rim_near(p0) {
        p.start = p0;
    }
    if s1 < len - JOIN && !has_rim_near(p1) {
        p.end = p1;
    }
    p
}

/// If a full 360° circular wall piece is only partially filleted/chamfered (e.g. a boss
/// whose concave fillet only wraps the side meeting an arm), clip it to the actual foot
/// arc(s) so `edge_runs` keeps the treated span and its midpoint stays inside the rim bbox.
pub(super) fn clip_arc_rim_piece(p: Piece, foot_arcs: &[(P2, P2, P2)]) -> Vec<Piece> {
    let (Some(bow), Some(r)) = (p.bow, p.radius()) else {
        return vec![p];
    };
    if p.curve != 0 || foot_arcs.is_empty() || !crate::flat::near(p.start, p.end) {
        return vec![p];
    }
    let mut clipped: Vec<Piece> = Vec::new();
    for &(a, b, mid) in foot_arcs {
        if (dist(a, bow.centre) - r).abs() >= JOIN
            || (dist(b, bow.centre) - r).abs() >= JOIN
            || (dist(mid, bow.centre) - r).abs() >= JOIN
        {
            continue;
        }
        let fwd = Piece {
            start: a,
            end: b,
            bow: Some(bow),
            curve: 0,
        };
        let rev = Piece {
            start: b,
            end: a,
            bow: Some(bow),
            curve: 0,
        };
        let chosen = if fwd.distance(mid).0 < rev.distance(mid).0 {
            fwd
        } else {
            rev
        };
        if chosen.distance(mid).0 < JOIN {
            clipped.push(chosen);
        }
    }
    if clipped.is_empty() {
        return vec![p];
    }
    // Merge adjacent foot sub-arcs on the same circle.
    let mut merged = true;
    while merged && clipped.len() > 1 {
        merged = false;
        'outer: for i in 0..clipped.len() {
            for j in 0..clipped.len() {
                if i != j && crate::flat::near(clipped[i].end, clipped[j].start) {
                    clipped[i].end = clipped[j].end;
                    clipped.remove(j);
                    merged = true;
                    break 'outer;
                }
            }
        }
    }
    let total_sweep: f64 = clipped.iter().map(|q| q.sweep().abs()).sum();
    if total_sweep >= std::f64::consts::TAU - 1e-3 {
        return vec![p];
    }
    clipped
}

pub(super) fn collect_edges(runs: Vec<RimRun>) -> Vec<Edges> {
    let mut out: Vec<Edges> = Vec::new();
    for r in runs {
        let run = Run {
            axis: r.axis,
            height: r.rim.height,
            up: r.rim.up,
            pieces: r.pieces,
            rim_of: r.rim_of,
        };
        let (along, across) = (tidy(r.rim.along), tidy(r.rim.across));
        let twin = out.iter_mut().find(|e| {
            e.convex == r.rim.convex
                && e.round == r.rim.round
                && (e.along - along).abs() < JOIN
                && (e.across - across).abs() < JOIN
                && (along - across).abs() < JOIN
        });
        match twin {
            Some(e) => push_dedup_run(&mut e.runs, run),
            None => out.push(Edges {
                convex: r.rim.convex,
                round: r.rim.round,
                along,
                across,
                runs: vec![run],
            }),
        }
    }
    // The inside corners must be there before the outside edges that end on them.
    out.sort_by_key(|e| e.convex);
    out
}

/// Append `run` to `runs`, dropping any pieces already covered by an existing matching
/// un-named run so duplicate edge selectors are never emitted while keeping disjoint runs intact.
pub(super) fn push_dedup_run(runs: &mut Vec<Run>, mut run: Run) {
    if run.rim_of.is_none() {
        run.pieces.retain(|p| {
            !runs.iter().any(|o| {
                o.rim_of.is_none()
                    && o.axis == run.axis
                    && o.up == run.up
                    && (o.height - run.height).abs() < JOIN
                    && o.pieces.iter().any(|q| q.same(p))
            })
        });
        if run.pieces.is_empty() {
            return;
        }
    }
    runs.push(run);
}

/// Merge new edge groups into `dest`, preserving matching-size grouping and concave-first order.
pub(super) fn merge_edges(dest: &mut Vec<Edges>, extra: Vec<Edges>) {
    for e in extra {
        let twin = dest.iter_mut().find(|o| {
            o.convex == e.convex
                && o.round == e.round
                && (o.along - e.along).abs() < JOIN
                && (o.across - e.across).abs() < JOIN
                && (e.along - e.across).abs() < JOIN
        });
        match twin {
            Some(o) => {
                for run in e.runs {
                    push_dedup_run(&mut o.runs, run);
                }
            }
            None => dest.push(e),
        }
    }
    dest.sort_by_key(|e| e.convex);
}
