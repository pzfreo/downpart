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
use quiddity::kernel::brep::{self, Edge, Face};
use quiddity::kernel::geom::{Curve, Frame, Surface};

/// Maximum number of rim chains peeled from one solid.
const MAX_CHAINS: usize = 48;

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

    // Quick gate: only run when the solid has faces that are `Stance::Other` along all three
    // axes and at least one face recognised by `Solid::rim`.
    let has_other3 = (0..solid.part.faces.len())
        .any(|f| axes.iter().all(|&a| solid.stance(f, a) == Stance::Other));
    if !has_other3
        || !(0..solid.part.faces.len()).any(|f| {
            axes.iter()
                .any(|&a| solid.stance(f, a) == Stance::Other && solid.rim(f, a).is_some())
        })
    {
        return None;
    }

    let mut cur_bytes = solid::extract(start_part, 0).ok()?;
    let mut cur_solid = Solid::new(quiddity::read_step(&cur_bytes).ok()?);
    let mut runs: Vec<RimRun> = Vec::new();

    for _ in 0..MAX_CHAINS {
        let hole_faces = recognised::read_bytes(name, cur_bytes.clone())
            .ok()
            .map(|f| {
                whole_holes(&f, &cur_solid, false)
                    .into_iter()
                    .filter(|h| {
                        // Keep a hole's own countersink intact unless the hole also carries
                        // another rim (either still on the solid or already stripped in `runs`),
                        // in which case strip all rims on that bore so it can be cut before
                        // `cut_edges`.
                        let has_other_rim = h.faces.iter().any(|&hf| {
                            cur_solid.neighbours(hf).into_iter().any(|n| {
                                !h.faces.contains(&n)
                                    && axes.iter().any(|&a| {
                                        cur_solid.stance(n, a) == Stance::Other
                                            && cur_solid.rim(n, a).is_some()
                                    })
                            })
                        });
                        let already_stripped = axes.into_iter().any(|ha| {
                            h.hole.axis[ha.index()].abs() > 1. - 1e-6 && {
                                let c2 = flatten(ha, h.hole.location);
                                let hr = h.hole.diameter / 2.;
                                runs.iter().any(|rr| run_touches_circle(rr, ha, c2, hr))
                            }
                        });
                        !has_other_rim && !already_stripped
                    })
                    .flat_map(|h| h.faces)
                    .collect::<BTreeSet<usize>>()
            })
            .unwrap_or_default();
        let cands = candidate_chains(&cur_solid, &hole_faces);
        if cands.is_empty() {
            break;
        }
        let mut stripped_one = false;
        for (ax, comp, r0) in cands {
            if let Some((nb, np, run)) = strip_one_chain(&cur_solid, ax, &comp, r0) {
                runs.push(run);
                cur_bytes = nb;
                cur_solid = Solid::new(np);
                stripped_one = true;
                break;
            }
        }
        if !stripped_one {
            break;
        }
    }

    if runs.is_empty() {
        return None;
    }

    let orig_checker = Checker::new(solid);
    let fnd_plain = recognised::read_bytes(name, cur_bytes.clone()).ok()?;

    // Try planning the plain solid with the usual planners first (cleaner Partdown), then the
    // split method (`cells::plan`).
    let plain_part_for_lie = quiddity::read_step(&cur_bytes).ok()?;
    let mut candidates: Vec<Plan> = Vec::new();
    if let Ok(done) = crate::as_it_lies(
        name,
        cur_bytes.clone(),
        Solid::new(plain_part_for_lie),
        style,
    ) && done.plan.threads.is_empty()
        && matches!(done.plan.body, Body::Block(_))
    {
        candidates.push(done.plan);
    }
    if candidates.is_empty()
        && let Ok(plan) = crate::plan::skewed(&fnd_plain, &cur_solid)
    {
        candidates.push(plan);
    }
    if let Ok(plan) = crate::plan::pieced(&fnd_plain, &cur_solid) {
        candidates.push(plan);
    }

    let mut rev_runs = runs;
    rev_runs.reverse();

    for mut plan in candidates {
        let Body::Block(ref mut blk) = plan.body else {
            continue;
        };
        promote_rimmed_holes(blk, &rev_runs);
        blk.lo = solid.lo;
        blk.hi = solid.hi;

        let new_edges = collect_edges(rev_runs.clone());
        let no_cuts = blk.cuts.is_empty() && blk.skews.is_empty();
        let mut attempts: Vec<Block> = Vec::new();
        if no_cuts && blk.edges.is_empty() {
            let mut b = (**blk).clone();
            merge_edges(&mut b.edges, new_edges.clone());
            attempts.push(b);
        } else {
            let mut b_cut = (**blk).clone();
            merge_edges(&mut b_cut.cut_edges, new_edges.clone());
            attempts.push(b_cut);
            let mut b_ed = (**blk).clone();
            merge_edges(&mut b_ed.edges, new_edges);
            attempts.push(b_ed);
        }

        for cand in attempts {
            if let Ok(pts) = orig_checker.proved(&cand)
                && orig_checker.slopes_hold(&cand)
                && orig_checker.skews_are_clear(&cand, &cand.skews)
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

type ChainCand = (Axis, BTreeSet<usize>, Rim);

/// Candidate clean rim chains covering at least one face that is `Stance::Other` on all 3 axes,
/// ordered cleanest-first (closed loops before open chains, then most `other3` faces covered).
fn candidate_chains(solid: &Solid, hole_faces: &BTreeSet<usize>) -> Vec<ChainCand> {
    let axes = [Axis::X, Axis::Y, Axis::Z];
    let nfaces = solid.part.faces.len();
    let other3: BTreeSet<usize> = (0..nfaces)
        .filter(|&f| {
            !hole_faces.contains(&f) && axes.iter().all(|&a| solid.stance(f, a) == Stance::Other)
        })
        .collect();
    if other3.is_empty() {
        return Vec::new();
    }
    let mut cands: Vec<((usize, usize, usize), ChainCand)> = Vec::new();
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
            if c3 == 0 {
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
                cands.push((
                    (usize::from(ends > 0), usize::MAX - c3, comp.len()),
                    (a, comp, r0),
                ));
            }
        }
    }
    cands.sort_by_key(|c| c.0);
    cands.into_iter().map(|(_, cand)| cand).collect()
}

fn shift_edge(edge: &Edge, by: V3, v0: usize, v1: usize) -> Option<Edge> {
    let put = |p: V3| add(p, by);
    let curve = match &edge.curve {
        Curve::Line { origin, dir } => Curve::Line {
            origin: put(*origin),
            dir: *dir,
        },
        Curve::Circle { frame, radius } => Curve::Circle {
            frame: Frame::new(put(frame.origin), frame.x, frame.y, frame.z),
            radius: *radius,
        },
        Curve::Ellipse {
            frame,
            major,
            minor,
        } => Curve::Ellipse {
            frame: Frame::new(put(frame.origin), frame.x, frame.y, frame.z),
            major: *major,
            minor: *minor,
        },
        _ => return None,
    };
    let samples = edge.samples.iter().map(|p| put(*p)).collect();
    Some(Edge::new(
        curve,
        put(edge.start),
        put(edge.end),
        (v0, v1),
        edge.same_sense,
        samples,
    ))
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

fn strip_one_chain(
    solid: &Solid,
    axis: Axis,
    comp: &BTreeSet<usize>,
    r0: Rim,
) -> Option<(Vec<u8>, Part, RimRun)> {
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

    let mut faces = part.faces.clone();
    let mut edges = part.edges.clone();
    let mut next_vid = 1 + edges
        .iter()
        .map(|e| e.vertices.0.max(e.vertices.1))
        .max()
        .unwrap_or(0);

    let mut foot_vpos: BTreeMap<usize, V3> = BTreeMap::new();
    for &e_id in foot_edges.keys() {
        let ed = &edges[e_id];
        foot_vpos.insert(ed.vertices.0, ed.start);
        foot_vpos.insert(ed.vertices.1, ed.end);
    }

    let mut end_info: BTreeMap<usize, (usize, usize, V3, V3)> = BTreeMap::new();
    let mut foot_end_edge: BTreeMap<usize, usize> = BTreeMap::new();
    for &e_id in end_edges.keys() {
        let ed = &edges[e_id];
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
                edges[only_e].vertices.0 == vf && edges[only_e].vertices.1 == vf
            }
            && !edges.iter().enumerate().any(|(ei, ed)| {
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
                let ev = edges.len();
                edges.push(line_edge(p_foot, p_cap, vf, vc)?);
                v_vert.insert(vf, ev);
                end_horiz.insert(e_end, None);
            } else {
                let vs = next_vid;
                next_vid += 1;
                v_sharp.insert(vf, vs);
                let ev = edges.len();
                edges.push(line_edge(p_foot, p_sharp, vf, vs)?);
                v_vert.insert(vf, ev);
                let end_f = end_edges[&e_end];
                let eh = edges.len();
                edges.push(horiz_end_edge(
                    &faces[end_f],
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
            let ev = edges.len();
            edges.push(line_edge(p_foot, p_sharp, vf, vs)?);
            v_vert.insert(vf, ev);
        }
    }

    let mut foot_to_sharp: BTreeMap<usize, usize> = BTreeMap::new();
    for &e_foot in foot_edges.keys() {
        let (v0, v1) = edges[e_foot].vertices;
        let new_e = shift_edge(&edges[e_foot], shift_vec, v_sharp[&v0], v_sharp[&v1])?;
        let id = edges.len();
        edges.push(new_e);
        foot_to_sharp.insert(e_foot, id);
    }

    let mut cap_repl: Vec<(usize, bool)> = Vec::new();

    let wall_faces: BTreeSet<usize> = foot_edges.values().copied().collect();
    for &w in &wall_faces {
        for lp in &mut faces[w].loops {
            let mut new_edges = Vec::with_capacity(lp.edges.len() + 4);
            for &(e, fwd) in &lp.edges {
                if foot_edges.get(&e) == Some(&w) {
                    let (va, vb) = if fwd {
                        edges[e].vertices
                    } else {
                        (edges[e].vertices.1, edges[e].vertices.0)
                    };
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
            lp.edges = new_edges;
        }
        faces[w].pcurves.clear();
    }

    let end_face_set: BTreeSet<usize> = end_edges.values().copied().collect();
    for &sf in &end_face_set {
        for lp in &mut faces[sf].loops {
            let mut new_edges = Vec::with_capacity(lp.edges.len() + 4);
            for &(e, fwd) in &lp.edges {
                if end_edges.get(&e) == Some(&sf) {
                    let (vf, _, _, _) = end_info[&e];
                    let va = if fwd {
                        edges[e].vertices.0
                    } else {
                        edges[e].vertices.1
                    };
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
            lp.edges = new_edges;
        }
        faces[sf].pcurves.clear();
    }

    let start_v = |edges: &[Edge], (e, fwd): (usize, bool)| {
        if fwd {
            edges[e].vertices.0
        } else {
            edges[e].vertices.1
        }
    };
    let end_v = |edges: &[Edge], (e, fwd): (usize, bool)| {
        if fwd {
            edges[e].vertices.1
        } else {
            edges[e].vertices.0
        }
    };

    let lp_idx = faces[cap_face]
        .loops
        .iter()
        .position(|lp| lp.edges.iter().any(|(e, _)| cap_edges.contains_key(e)))?;
    let lp = &mut faces[cap_face].loops[lp_idx];

    if end_edges.is_empty() {
        if !lp.edges.iter().all(|(e, _)| cap_edges.contains_key(e))
            || lp.edges.len() != cap_edges.len()
        {
            return None;
        }
        let mut rem = cap_repl;
        let mut cycle = vec![rem.remove(0)];
        while !rem.is_empty() {
            let cur = end_v(&edges, *cycle.last()?);
            let pos = rem.iter().position(|&ed| start_v(&edges, ed) == cur)?;
            cycle.push(rem.remove(pos));
        }
        if end_v(&edges, *cycle.last()?) != start_v(&edges, cycle[0]) {
            return None;
        }
        lp.edges = cycle;
    } else {
        let first_out = lp
            .edges
            .iter()
            .position(|(e, _)| !cap_edges.contains_key(e))?;
        lp.edges.rotate_left(first_out);
        let first_in = lp
            .edges
            .iter()
            .position(|(e, _)| cap_edges.contains_key(e))?;
        let last_in = lp
            .edges
            .iter()
            .rposition(|(e, _)| cap_edges.contains_key(e))?;
        if (first_in..=last_in).any(|k| !cap_edges.contains_key(&lp.edges[k].0))
            || last_in - first_in + 1 != cap_edges.len()
        {
            return None;
        }
        let v_from = start_v(&edges, lp.edges[first_in]);
        let v_to = end_v(&edges, lp.edges[last_in]);
        let mut rem = cap_repl;
        let mut chain = Vec::with_capacity(rem.len());
        let mut cur = v_from;
        while !rem.is_empty() {
            let pos = rem.iter().position(|&ed| start_v(&edges, ed) == cur)?;
            let next = rem.remove(pos);
            cur = end_v(&edges, next);
            chain.push(next);
        }
        if cur != v_to {
            return None;
        }
        lp.edges.splice(first_in..=last_in, chain);
        cancel_backtracks(&mut lp.edges);
    }
    faces[cap_face].pcurves.clear();

    let kept_faces: Vec<Face> = faces
        .into_iter()
        .enumerate()
        .filter(|(idx, _)| !comp.contains(idx))
        .map(|(_, f)| f)
        .collect();
    let whole = brep::Solid::new((0..kept_faces.len()).collect());
    let bytes = solid::extract(&Part::new(kept_faces, edges, vec![whole]), 0).ok()?;
    let after = quiddity::read_step(&bytes).ok()?;
    let vol_before = part.solid_mass(0)?.0;
    let vol_after = after.solid_mass(0)?.0;
    let vol_ok = if r0.convex {
        vol_after > vol_before - 1e-6
    } else {
        vol_after < vol_before + 1e-6
    };
    if after.solids.len() != 1 || !after.solid_is_geometrically_valid(0) || !vol_ok {
        return None;
    }
    Some((bytes, after, run))
}
