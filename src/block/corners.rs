//! A flat that runs along no axis, such as the facet where three chamfers meet or a tilted bevel
//! ending on a flat ledge: what it took off the part, and the cut on a frame of its own that takes
//! it off again.

use super::*;
use crate::emit::round10;
use crate::solid::SQUARE;

/// The final cut that removes a filled-back corner again: a prism on a frame of its own, or a
/// planar-sided ruled frustum (`cut(loft: ...)`) when concave mitres lean independently.
pub(super) enum Cut {
    Skew(Skew),
    Loft { cut: Loft, probe: Loft },
}

/// A flat on a corner, step bevel, or hollow mitre, and the material that was there before it.
pub(super) struct Corner {
    /// Faces wholly hidden once the corner is filled back (always includes `face`, and includes a
    /// concave ledge face when wholly covered by the filled-back polyhedron).
    pub gone: Vec<usize>,
    pub cut: Cut,
    /// Each flat beside it, with the flat's own first. The corner is in front of the first
    /// (`dot(n, p) >= d`) and behind the rest (`dot(n, p) <= d`); concave neighbours are stored
    /// negated so the same `<=` test applies.
    planes: Vec<(V3, f64)>,
    /// What each convex face beside it had more of, in triangles.
    pub more: Vec<(usize, Vec<[V3; 3]>)>,
}

/// Two places this close are one when intersecting corner planes.
const SAME: f64 = 1e-5;

/// At most this many planes may enter the O(n^3) polyhedron solve.
const MAX_PLANES: usize = 20;

/// At most this many extra closing planes may be drawn from a concave ledge.
const MAX_CLOSING: usize = 8;

impl Corner {
    /// Whether a point is in what was taken off.
    pub fn holds(&self, p: V3) -> bool {
        let (own, beside) = self.planes.split_at(1);
        beside.iter().all(|(n, d)| dot(*n, p) <= *d) && own.iter().all(|(n, d)| dot(*n, p) >= *d)
    }

    /// The corner or step bevel that a flat took off, if the flats round it bound it (either all
    /// convexly, or with one concave planar ledge/wall that the cut can run along).
    pub fn of(solid: &Solid, checker: &Checker, face: usize) -> Option<Self> {
        let part = &solid.part;
        if !leans(solid, face) {
            return None;
        }
        let (own, middle) = loop_vertices(part, face)?;
        // Try the original all-convex corner first, without the concave-classification angle floor,
        // so shallow convex bevels keep converting with the exact same cut.
        if let Some(corner) = Self::convex_corner(solid, face, &own, middle) {
            return Some(corner);
        }
        let own_plane = face_plane(solid, face)?;
        let [edges] = &part.faces[face].loops[..] else {
            return None;
        };
        // Classify each neighbouring face as convex or concave along its shared edge with `face`.
        let edge_faces = part.edge_faces();
        let mut convex: Vec<(usize, (V3, f64))> = Vec::new();
        let mut concave: Vec<(usize, (V3, f64))> = Vec::new();
        for &(e, _) in &edges.edges {
            let other = other_face(edge_faces, e, face)?;
            let nbr = face_plane(solid, other).filter(|_| !leans(solid, other))?;
            let is_convex = edge_convex(part, e, own_plane.0, middle, &own, nbr.0)?;
            if is_convex {
                if concave.iter().any(|(f, _)| *f == other) {
                    return None;
                }
                if !convex.iter().any(|(f, _)| *f == other) {
                    convex.push((other, nbr));
                }
            } else {
                if convex.iter().any(|(f, _)| *f == other) {
                    return None;
                }
                if !concave.iter().any(|(f, _)| *f == other) {
                    concave.push((other, nbr));
                }
            }
        }
        match concave[..] {
            [(ledge, ledge_plane)] => Self::concave_bevel(
                solid,
                checker,
                face,
                own_plane,
                &own,
                ledge,
                ledge_plane,
                &convex,
            )
            .or_else(|| {
                Self::hollow_mitre(solid, checker, face, own_plane, &own, &convex, &concave)
            }),
            [_, _] => Self::hollow_mitre(solid, checker, face, own_plane, &own, &convex, &concave),
            _ => None,
        }
    }

    /// Original convex corner: all neighbouring planes fold behind `face`.
    fn convex_corner(solid: &Solid, face: usize, own: &[V3], middle: V3) -> Option<Self> {
        let part = &solid.part;
        let plane = |f: usize| {
            let Surface::Plane { .. } = &part.faces[f].surface else {
                return None;
            };
            let (p, n) = solid.outward(f)?;
            Some((n, dot(n, p)))
        };
        let mut planes = vec![plane(face)?];
        let beside: Vec<usize> = solid.neighbours(face).into_iter().collect();
        let mut convex: Vec<(usize, (V3, f64))> = Vec::with_capacity(beside.len());
        for f in beside {
            let p = plane(f).filter(|_| !leans(solid, f))?;
            planes.push(p);
            convex.push((f, p));
        }
        let corners = solve_polyhedron(solid, &planes)?;
        if !matches_own(&corners, own) {
            return None;
        }
        let (out, level) = planes[0];
        let high = corners
            .iter()
            .map(|c| dot(out, c.0) - level)
            .fold(0., f64::max);
        if high < JOIN {
            return None;
        }
        let mut cut = Slant {
            origin: middle,
            x: square_to(out).0,
            out,
            thickness: 1.5 * high,
            outline: Loop::path(&[]),
        };
        // Past the flat's own edges is in the open, so the cut goes on there.
        let round: Vec<P2> = corners
            .iter()
            .map(|c| cut.flat(c.0).map(|v| 1.2 * v))
            .collect();
        cut.outline = Loop::path(&around(round));
        let more = extend_faces(&convex, &planes, 1, &corners);
        Some(Corner {
            gone: vec![face],
            cut: Cut::Skew(Skew {
                cut,
                free: Vec::new(),
                wide: None,
                walls: Vec::new(),
            }),
            planes,
            more,
        })
    }

    /// A tilted bevel meeting one concave planar ledge or step wall: cut along the line where the
    /// bevel and the concave face meet, so the cut stops flush on both.
    #[allow(clippy::too_many_arguments)]
    fn concave_bevel(
        solid: &Solid,
        checker: &Checker,
        face: usize,
        own_plane: (V3, f64),
        own: &[V3],
        ledge: usize,
        ledge_plane: (V3, f64),
        convex: &[(usize, (V3, f64))],
    ) -> Option<Self> {
        let (n0, d0) = own_plane;
        let (ng, dg) = ledge_plane;
        let run = unit(cross(n0, ng))?;
        if norm(cross(n0, ng)) < 1e-4 {
            return None;
        }
        let mut all_convex = convex.to_vec();
        let build_planes = |conv: &[(usize, (V3, f64))]| {
            let mut planes = vec![own_plane, (scale(ng, -1.), -dg)];
            planes.extend(conv.iter().map(|(_, p)| *p));
            planes
        };
        let mut planes = build_planes(&all_convex);
        let (corners, used_closing) = match solve_polyhedron(solid, &planes) {
            Some(c) => (c, false),
            None => {
                // An open step bevel (e.g. two parallel walls on opposite sides of the step) can be
                // closed by the concave face's own convex planar boundaries.
                let extra = ledge_closing_planes(solid, face, ledge, ledge_plane, &all_convex)?;
                if extra.is_empty()
                    || extra.len() > MAX_CLOSING
                    || 2 + all_convex.len() + extra.len() > MAX_PLANES
                {
                    return None;
                }
                all_convex.extend(extra);
                planes = build_planes(&all_convex);
                (solve_polyhedron(solid, &planes)?, true)
            }
        };
        // Plane 0 (`face`) must match `face`'s own loop corners exactly.
        if !matches_own(&corners, own) {
            return None;
        }
        let high = corners.iter().map(|c| dot(n0, c.0) - d0).fold(0., f64::max);
        let high_g = corners.iter().map(|c| dot(ng, c.0) - dg).fold(0., f64::max);
        if high < JOIN || high_g < JOIN {
            return None;
        }
        // Check whether the concave face is wholly covered by the filled-back polyhedron. If not,
        // it must be an axis-aligned cap so `Cells` splits along its plane instead of crossing it.
        let in_poly = |p: V3| {
            dot(n0, p) >= d0 - JOIN && planes[1..].iter().all(|(n, d)| dot(*n, p) <= d + JOIN)
        };
        let g_covered = solid.part.faces[ledge]
            .loops
            .iter()
            .flat_map(|l| &l.edges)
            .flat_map(|(e, _)| {
                let e = &solid.part.edges[*e];
                [e.start, e.end]
                    .into_iter()
                    .chain(e.samples.iter().copied())
            })
            .all(in_poly);
        if !g_covered
            && (used_closing
                || ![Axis::X, Axis::Y, Axis::Z]
                    .iter()
                    .any(|a| matches!(solid.stance(ledge, *a), Stance::Cap { .. })))
        {
            return None;
        }

        // Right-handed cut frame `(x, y, out)` with `out = -run`, `y = -ng`, and `x` along the
        // ledge pointing into the cut side (`dot(x, n0) = sin_t > 0`). Placing the cut in `y <= 0`
        // keeps the ledge plane `y = 0` on the top (open) edge of `Loop::contains` so boundary
        // probes along `ledge` never sample points on the cap of a partially-covered baseplate.
        let out = scale(run, -1.);
        let x = unit(cross(ng, run))?;
        let sin_t = dot(n0, x);
        let cos_t = dot(n0, ng);
        if sin_t < 1e-4 {
            return None;
        }
        // Anchor on the intersection line of `face` and `ledge`.
        let on_line: Vec<V3> = corners
            .iter()
            .filter(|c| c.1.contains(&0) && c.1.contains(&1))
            .map(|c| c.0)
            .collect();
        if on_line.len() < 2 {
            return None;
        }
        let p_line = scale(
            on_line.iter().fold([0.; 3], |a, p| add(a, *p)),
            1. / on_line.len() as f64,
        );
        let (mut t_lo, mut t_hi) = (f64::INFINITY, f64::NEG_INFINITY);
        let (mut x_max, mut y_max) = (f64::NEG_INFINITY, 0_f64);
        for (c, _) in &corners {
            let d = sub(*c, p_line);
            let t = dot(d, out);
            t_lo = t_lo.min(t);
            t_hi = t_hi.max(t);
            x_max = x_max.max(dot(d, x));
            y_max = y_max.max(dot(d, ng));
        }
        let span_t = t_hi - t_lo;
        let x_span = x_max.max(0.) - (-y_max * cos_t / sin_t).min(0.);
        if span_t < JOIN || x_span < JOIN || y_max < JOIN {
            return None;
        }

        // Pick the widest clearance margin whose right-trapezoid cut — plus the 0.5x probe margin
        // used by `clear_of` on its open sides and ends — provably takes nothing from the part.
        // Making the far side `p2 -> p1` square to `ledge` ensures its outward probe never dips
        // below `ledge` even when the bevel is not square to `ledge`.
        let skew = [0.25, 0.1, 0.04, 0.015, 0.005, 0.002]
            .into_iter()
            .find_map(|k| {
                let pad_x = (k * x_span).max(2. * JOIN);
                let pad_y = (k * y_max).max(2. * JOIN);
                let pad_t = (k * span_t).max(2. * JOIN);
                let from = t_lo - pad_t;
                let raw_thick = (t_hi + pad_t) - from;
                let thickness = tidy(raw_thick);
                let pad_t_eff = (from + thickness - t_hi).min(t_lo - from);
                if thickness < JOIN || pad_t_eff < JOIN {
                    return None;
                }
                let make_cut = |extra: f64| {
                    let y_cut = y_max + extra * pad_y;
                    let p3_x = -y_cut * cos_t / sin_t;
                    let x_cut = x_max.max(p3_x).max(0.) + extra * pad_x;
                    let p0 = [0., 0.];
                    let p3 = [p3_x, -y_cut];
                    let p2 = [x_cut, -y_cut];
                    let p1 = [x_cut, 0.];
                    let cut_from = t_lo - extra * pad_t;
                    let cut_thick = if extra == 1. {
                        thickness
                    } else {
                        (t_hi + extra * pad_t) - cut_from
                    };
                    (
                        Slant {
                            origin: along(p_line, out, cut_from),
                            x,
                            out,
                            thickness: cut_thick,
                            outline: Loop::path(&[p0, p3, p2, p1]),
                        },
                        [p3, p2, p1],
                    )
                };
                let (cut, [p3, p2, p1]) = make_cut(1.);
                // Stop the free-side probe slightly below `y = 0` so a half-open prism cap at
                // `ledge` is not sampled right on its boundary plane.
                let p1_clear = [p1[0], -0.01 * pad_y];
                let free = vec![
                    Free {
                        side: Piece::line(p3, p2),
                        by: pad_y,
                        share: (0., 1.),
                    },
                    Free {
                        side: Piece::line(p2, p1_clear),
                        by: pad_x,
                        share: (0., 1.),
                    },
                ];
                let skew = Skew {
                    cut,
                    free,
                    wide: Some(pad_t_eff),
                    walls: Vec::new(),
                };
                let (wide_cut, _) = make_cut(1.5);
                let probe = Skew {
                    cut: wide_cut,
                    free: Vec::new(),
                    wide: None,
                    walls: Vec::new(),
                };
                (checker.takes_only_walls(&skew) && checker.takes_only_walls(&probe))
                    .then_some(skew)
            })?;

        let more = extend_faces(&all_convex, &planes, 2, &corners);
        let gone = if g_covered {
            vec![face, ledge]
        } else {
            vec![face]
        };
        Some(Corner {
            gone,
            cut: Cut::Skew(skew),
            planes,
            more,
        })
    }

    /// A tilted bevel meeting one or two other tilted flats in a hollow mitre along an axis-aligned
    /// cap: cut as a planar-sided ruled frustum (`cut(loft: ...)`) whose sides follow `face` and
    /// every concave mitre plane exactly while offsetting convex neighbours into open air.
    fn hollow_mitre(
        solid: &Solid,
        checker: &Checker,
        face: usize,
        own_plane: (V3, f64),
        own: &[V3],
        convex: &[(usize, (V3, f64))],
        concave: &[(usize, (V3, f64))],
    ) -> Option<Self> {
        let (n0, d0) = own_plane;
        let mut planes = vec![own_plane];
        planes.extend(concave.iter().map(|(_, (n, d))| (scale(*n, -1.), -*d)));
        planes.extend(convex.iter().map(|(_, p)| *p));
        let corners = solve_polyhedron(solid, &planes)?;
        if !matches_own(&corners, own) {
            return None;
        }
        let high = corners.iter().map(|c| dot(n0, c.0) - d0).fold(0., f64::max);
        if high < JOIN
            || concave.iter().any(|(_, (nc, dc))| {
                corners
                    .iter()
                    .map(|c| dot(*nc, c.0) - *dc)
                    .fold(0., f64::max)
                    < JOIN
            })
        {
            return None;
        }

        // Find a convex axis-aligned cap neighbour whose axis defines the loft direction.
        let (cap_idx, axis, up, h_cap) =
            convex.iter().enumerate().find_map(|(i, (_, (n, d)))| {
                let (axis, up) = facing(scale(*n, -1.))?;
                let h = *d * n[axis.index()];
                Some((i, axis, up, h))
            })?;
        let w = axis.index();
        // `face` and every concave mitre plane must lean the same way toward the open cap.
        if n0[w].abs() <= SQUARE
            || (n0[w] > 0.) != up
            || !concave
                .iter()
                .all(|(_, (nc, _))| nc[w].abs() > SQUARE && (nc[w] > 0.) == up)
        {
            return None;
        }
        let non_cap_convex: Vec<(V3, f64)> = convex
            .iter()
            .enumerate()
            .filter(|(i, _)| *i != cap_idx)
            .map(|(_, (_, p))| *p)
            .collect();
        if non_cap_convex.is_empty()
            || non_cap_convex
                .iter()
                .any(|(nv, _)| dist(flatten(axis, *nv), [0., 0.]) < 1e-3)
        {
            return None;
        }
        let (h_lo, h_hi) = corners
            .iter()
            .map(|(p, _)| p[w])
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), v| {
                (a.min(v), b.max(v))
            });
        let h_span = h_hi - h_lo;
        let h_outer = if up { h_hi } else { h_lo };
        let h_inner = if up { h_lo } else { h_hi };
        if h_span < JOIN || (h_outer - h_cap).abs() > JOIN {
            return None;
        }
        let (mut u_lo, mut u_hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for (p, _) in &corners {
            let q = flatten(axis, *p);
            for i in 0..2 {
                u_lo[i] = u_lo[i].min(q[i]);
                u_hi[i] = u_hi[i].max(q[i]);
            }
        }
        let xy_size = dist(u_lo, u_hi);
        if xy_size < JOIN {
            return None;
        }
        let box_pad = 10. * xy_size.max(h_span);

        // Slice the side halfspaces (`face` and concave mitres exact; non-cap convex walls offset
        // outward by `side_pad`) at height `t` along `axis`.
        let build_loft = |side_pad: f64, outer_pad: f64, inner_pad: f64| -> Option<Loft> {
            let mut sides: Vec<(usize, V3, f64)> = Vec::new();
            sides.push((0, scale(n0, -1.), -d0));
            for (k, (_, (nc, dc))) in concave.iter().enumerate() {
                sides.push((k + 1, scale(*nc, -1.), -*dc));
            }
            let base = 1 + concave.len();
            for (k, &(nv, dv)) in non_cap_convex.iter().enumerate() {
                sides.push((base + k, nv, dv + side_pad));
            }
            let section = |t: f64| -> Vec<(P2, Option<usize>)> {
                let l = [u_lo[0] - box_pad, u_lo[1] - box_pad];
                let h = [u_hi[0] + box_pad, u_hi[1] + box_pad];
                let mut poly: Vec<(P2, Option<usize>)> = vec![
                    (l, None),
                    ([h[0], l[1]], None),
                    (h, None),
                    ([l[0], h[1]], None),
                ];
                for &(id, n, d) in &sides {
                    let flat = flatten(axis, n);
                    let len = dist(flat, [0., 0.]);
                    if len < 1e-9 {
                        return Vec::new();
                    }
                    let out_n = [flat[0] / len, flat[1] / len];
                    let rhs = (d - n[w] * t) / len;
                    poly = clip_halfplane(&poly, out_n, rhs, id);
                    if poly.len() < 3 {
                        return Vec::new();
                    }
                }
                poly
            };
            let (lo, hi) = if up {
                (round10(h_inner - inner_pad), round10(h_outer + outer_pad))
            } else {
                (round10(h_outer - outer_pad), round10(h_inner + inner_pad))
            };
            if hi - lo < JOIN {
                return None;
            }
            let bot = section(lo);
            let mut top = section(hi);
            if bot.len() < 3 || bot.len() != top.len() {
                return None;
            }
            let bot_ids: Vec<Option<usize>> = bot.iter().map(|v| v.1).collect();
            if bot_ids.iter().any(Option::is_none) {
                return None;
            }
            let shift = top.iter().position(|v| v.1 == bot_ids[0])?;
            top.rotate_left(shift);
            if top.iter().map(|v| v.1).collect::<Vec<_>>() != bot_ids {
                return None;
            }
            let pts = |s: &[(P2, Option<usize>)]| -> Option<Vec<P2>> {
                let out: Vec<P2> = s.iter().map(|(p, _)| p.map(round10)).collect();
                let m = out.len();
                (0..m)
                    .all(|i| dist(out[i], out[(i + 1) % m]) > JOIN)
                    .then_some(out)
            };
            Some(Loft {
                axis,
                lo,
                hi,
                bottom: pts(&bot)?,
                top: pts(&top)?,
            })
        };

        let (cut, probe) = [0.25, 0.1, 0.04, 0.015, 0.005]
            .into_iter()
            .flat_map(|k| [0.1, 0.0].map(move |in_frac| (k, in_frac)))
            .find_map(|(k, in_frac)| {
                let side_pad = (k * xy_size).max(2. * JOIN);
                let outer_pad = (k * h_span).max(2. * JOIN);
                let inner_pad = if in_frac > 0. {
                    (in_frac * outer_pad).max(2. * JOIN)
                } else {
                    0.
                };
                let cut = build_loft(side_pad, outer_pad, inner_pad)?;
                let probe = build_loft(1.5 * side_pad, 1.5 * outer_pad, 1.5 * inner_pad)?;
                (checker.loft_takes_nothing(&cut) && checker.loft_takes_nothing(&probe))
                    .then_some((cut, probe))
            })?;

        let in_poly = |p: V3| {
            dot(n0, p) >= d0 - JOIN && planes[1..].iter().all(|(n, d)| dot(*n, p) <= d + JOIN)
        };
        let mut gone = vec![face];
        for &(c_face, _) in concave {
            let covered = solid.part.faces[c_face]
                .loops
                .iter()
                .flat_map(|l| &l.edges)
                .flat_map(|(e, _)| {
                    let e = &solid.part.edges[*e];
                    [e.start, e.end]
                        .into_iter()
                        .chain(e.samples.iter().copied())
                })
                .all(in_poly);
            if covered {
                gone.push(c_face);
            }
        }
        let more = extend_faces(convex, &planes, 1 + concave.len(), &corners);
        Some(Corner {
            gone,
            cut: Cut::Loft { cut, probe },
            planes,
            more,
        })
    }
}

/// Clips a CCW tagged 2D polygon to `{dot(p, out_n) <= rhs}`, tagging the new edge with `Some(id)`.
/// Each vertex `(pt, edge_id)` carries the id of the edge leaving `pt`.
fn clip_halfplane(
    poly: &[(P2, Option<usize>)],
    out_n: P2,
    rhs: f64,
    id: usize,
) -> Vec<(P2, Option<usize>)> {
    let n = poly.len();
    if n < 3 {
        return Vec::new();
    }
    let val = |p: P2| p[0] * out_n[0] + p[1] * out_n[1] - rhs;
    let mut out: Vec<(P2, Option<usize>)> = Vec::with_capacity(n + 1);
    for i in 0..n {
        let (a, ea) = poly[i];
        let (b, _) = poly[(i + 1) % n];
        let (da, db) = (val(a), val(b));
        let (in_a, in_b) = (da <= 1e-12, db <= 1e-12);
        if in_a {
            out.push((a, ea));
        }
        if in_a != in_b {
            let t = (da / (da - db)).clamp(0., 1.);
            let p = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
            out.push((p, if in_a { Some(id) } else { ea }));
        }
    }
    // Remove degenerate zero-length edges while preserving outgoing tags.
    let mut clean: Vec<(P2, Option<usize>)> = Vec::with_capacity(out.len());
    for v in out {
        if clean.last().is_some_and(|prev| dist(prev.0, v.0) < 1e-10) {
            if let Some(last) = clean.last_mut() {
                last.1 = v.1;
            }
        } else {
            clean.push(v);
        }
    }
    if clean.len() > 1 && dist(clean[0].0, clean[clean.len() - 1].0) < 1e-10 {
        clean.pop();
    }
    clean
}

/// Whether a face runs along no axis and lies square to none.
fn leans(solid: &Solid, face: usize) -> bool {
    [Axis::X, Axis::Y, Axis::Z].map(|a| solid.stance(face, a)) == [Stance::Other; 3]
}

/// Outward-oriented analytic plane `(normal, offset)` of a planar face.
fn face_plane(solid: &Solid, face: usize) -> Option<(V3, f64)> {
    let Surface::Plane { frame } = &solid.part.faces[face].surface else {
        return None;
    };
    let (_, out) = solid.outward(face)?;
    let z = unit(frame.z)?;
    let s = dot(z, out);
    if s.abs() < 1e-6 {
        return None;
    }
    let n = scale(z, s.signum());
    Some((n, dot(n, frame.origin)))
}

/// The loop vertices and centroid of a single-loop face (at least 3 vertices).
fn loop_vertices(part: &quiddity::kernel::brep::Part, face: usize) -> Option<(Vec<V3>, V3)> {
    let [edges] = &part.faces[face].loops[..] else {
        return None;
    };
    let verts: Vec<V3> = edges
        .edges
        .iter()
        .map(|(e, forward)| {
            let e = &part.edges[*e];
            if *forward { e.start } else { e.end }
        })
        .collect();
    if verts.len() < 3 {
        return None;
    }
    let share = 1. / verts.len() as f64;
    let middle = verts.iter().fold([0.; 3], |a, p| add(a, scale(*p, share)));
    Some((verts, middle))
}

/// Whether plane 0's polyhedron vertices match `own` one-to-one.
fn matches_own(corners: &[(V3, BTreeSet<usize>)], own: &[V3]) -> bool {
    let here = || corners.iter().filter(|c| c.1.contains(&0));
    let known = |p: &V3| own.iter().any(|q| norm(sub(*p, *q)) < JOIN);
    here().count() == own.len() && here().all(|c| known(&c.0))
}

/// The single neighbour face sharing edge `e` with `face`.
fn other_face(edge_faces: &[Vec<usize>], e: usize, face: usize) -> Option<usize> {
    let mut others = edge_faces[e].iter().copied().filter(|f| *f != face);
    let first = others.next()?;
    others.next().is_none().then_some(first)
}

/// Whether face `b` (outward normal `n_b`) folds convexly (`true`) or concavely (`false`) across
/// shared edge `e` from planar face `a` (outward normal `n_a`, loop centroid `mid_a`, loop
/// vertices `verts_a`). Returns `None` if `a` is non-convex across `e` or the faces are coplanar.
fn edge_convex(
    part: &quiddity::kernel::brep::Part,
    e: usize,
    n_a: V3,
    mid_a: V3,
    verts_a: &[V3],
    n_b: V3,
) -> Option<bool> {
    let edge = &part.edges[e];
    let ed = unit(sub(edge.end, edge.start))?;
    let emid = scale(add(edge.start, edge.end), 0.5);
    let mut v = cross(n_a, ed);
    if dot(sub(mid_a, emid), v) < 0. {
        v = scale(v, -1.);
    }
    if verts_a.iter().any(|q| dot(sub(*q, emid), v) < -JOIN) {
        return None;
    }
    let s = dot(v, n_b);
    if s < -1e-4 {
        Some(true)
    } else if s > 1e-4 {
        Some(false)
    } else {
        None
    }
}

/// Additional convex planar boundaries of a single-loop concave face `ledge` that close an open
/// step bevel. Returns `None` if `ledge` has holes, too many closing planes, or any non-planar,
/// leaning, or concave extra boundary.
fn ledge_closing_planes(
    solid: &Solid,
    face: usize,
    ledge: usize,
    ledge_plane: (V3, f64),
    already_convex: &[(usize, (V3, f64))],
) -> Option<Vec<(usize, (V3, f64))>> {
    let part = &solid.part;
    let (verts, middle) = loop_vertices(part, ledge)?;
    let [edges] = &part.faces[ledge].loops[..] else {
        return None;
    };
    let edge_faces = part.edge_faces();
    let mut extra: Vec<(usize, (V3, f64))> = Vec::new();
    for &(e, _) in &edges.edges {
        let other = other_face(edge_faces, e, ledge)?;
        if other == face || already_convex.iter().any(|(f, _)| *f == other) {
            continue;
        }
        let p = face_plane(solid, other).filter(|_| !leans(solid, other))?;
        if !edge_convex(part, e, ledge_plane.0, middle, &verts, p.0)? {
            return None;
        }
        if !extra.iter().any(|(f, _)| *f == other) {
            if extra.len() >= MAX_CLOSING || 2 + already_convex.len() + extra.len() >= MAX_PLANES {
                return None;
            }
            extra.push((other, p));
        }
    }
    Some(extra)
}

/// Vertices of the bounded polyhedron `{dot(planes[0].0, p) >= planes[0].1}` and
/// `{dot(n, p) <= d}` for `planes[1..]`. Returns `None` if there are too many planes or the
/// polyhedron is unbounded (hits the outer box).
fn solve_polyhedron(solid: &Solid, planes: &[(V3, f64)]) -> Option<Vec<(V3, BTreeSet<usize>)>> {
    if planes.len() > MAX_PLANES {
        return None;
    }
    let mut all = planes.to_vec();
    let own = all.len();
    let far = norm(sub(solid.hi, solid.lo));
    for i in 0..3 {
        for way in [1., -1.] {
            let mut n = [0.; 3];
            n[i] = way;
            let end = if way > 0. { solid.hi[i] } else { solid.lo[i] };
            all.push((n, end * way + far));
        }
    }
    let (out, level) = all[0];
    let inside =
        |p: V3| dot(out, p) > level - SAME && all[1..].iter().all(|(n, d)| dot(*n, p) < d + SAME);
    let mut corners: Vec<(V3, BTreeSet<usize>)> = Vec::new();
    for i in 0..all.len() {
        for j in i + 1..all.len() {
            for k in j + 1..all.len() {
                let Some(p) = meeting([all[i], all[j], all[k]]).filter(|p| inside(*p)) else {
                    continue;
                };
                if k >= own {
                    return None;
                }
                match corners.iter_mut().find(|c| norm(sub(c.0, p)) < SAME) {
                    Some(c) => c.1.extend([i, j, k]),
                    None => corners.push((p, BTreeSet::from([i, j, k]))),
                }
            }
        }
    }
    Some(corners)
}

/// Triangles filling each convex neighbour face over the polyhedron.
fn extend_faces(
    convex: &[(usize, (V3, f64))],
    planes: &[(V3, f64)],
    offset: usize,
    corners: &[(V3, BTreeSet<usize>)],
) -> Vec<(usize, Vec<[V3; 3]>)> {
    convex
        .iter()
        .enumerate()
        .map(|(i, (f, _))| {
            let idx = i + offset;
            let (n, d) = planes[idx];
            let (x, y) = square_to(n);
            let on = corners.iter().filter(|c| c.1.contains(&idx));
            let on: Vec<P2> = on.map(|c| [dot(c.0, x), dot(c.0, y)]).collect();
            let place = |p: P2| add(scale(n, d), add(scale(x, p[0]), scale(y, p[1])));
            let rim: Vec<V3> = around(on).into_iter().map(place).collect();
            let fan = (2..rim.len()).map(|k| [rim[0], rim[k - 1], rim[k]]);
            (*f, fan.collect())
        })
        .collect()
}

/// Where three planes meet.
fn meeting([a, b, c]: [(V3, f64); 3]) -> Option<V3> {
    let (bc, ca, ab) = (cross(b.0, c.0), cross(c.0, a.0), cross(a.0, b.0));
    let whole = dot(a.0, bc);
    let sum = add(scale(bc, a.1), add(scale(ca, b.1), scale(ab, c.1)));
    (whole.abs() > 1e-6).then(|| scale(sum, 1. / whole))
}

/// The outline round some places, anticlockwise.
fn around(mut points: Vec<P2>) -> Vec<P2> {
    points.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    let half = |points: &mut dyn Iterator<Item = &P2>| {
        let mut out: Vec<P2> = Vec::new();
        for p in points {
            while let [.., a, b] = out[..]
                && (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) < 1e-12
            {
                out.pop();
            }
            out.push(*p);
        }
        out.pop();
        out
    };
    let mut all = half(&mut points.iter());
    all.extend(half(&mut points.iter().rev()));
    all
}

#[cfg(test)]
mod tests {
    use super::*;
    use quiddity::Part;
    use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Solid as BrepSolid};
    use quiddity::kernel::geom::{Curve as GeomCurve, Frame};

    fn empty_found() -> Recognised {
        Recognised {
            name: String::new(),
            sha256: String::new(),
            quiddity: String::new(),
            turned: Err(String::new()),
            holes: Vec::new(),
            chamfer_faces: BTreeMap::new(),
            fillet_faces: BTreeMap::new(),
            flat_faces: BTreeSet::new(),
        }
    }

    /// Builds a watertight planar `Solid` from CCW-outward polygons.
    fn poly_solid(polys: &[Vec<V3>]) -> Solid {
        let mut verts: Vec<V3> = Vec::new();
        let vid = |verts: &mut Vec<V3>, p: V3| -> usize {
            if let Some(i) = verts.iter().position(|q| norm(sub(*q, p)) < 1e-7) {
                i
            } else {
                verts.push(p);
                verts.len() - 1
            }
        };
        let mut edges: Vec<Edge> = Vec::new();
        let mut edge_map: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        let mut faces: Vec<Face> = Vec::new();
        for poly in polys {
            let ids: Vec<usize> = poly.iter().map(|p| vid(&mut verts, *p)).collect();
            let o = verts[ids[0]];
            let n = (1..ids.len() - 1)
                .find_map(|k| unit(cross(sub(verts[ids[k]], o), sub(verts[ids[k + 1]], o))))
                .expect("non-degenerate face");
            let (x, y) = square_to(n);
            let mut ring = Vec::with_capacity(ids.len());
            for k in 0..ids.len() {
                let (a, b) = (ids[k], ids[(k + 1) % ids.len()]);
                let (lo, hi, fwd) = if a < b { (a, b, true) } else { (b, a, false) };
                let eid = *edge_map.entry((lo, hi)).or_insert_with(|| {
                    let (pa, pb) = (verts[lo], verts[hi]);
                    let d = unit(sub(pb, pa)).expect("non-zero edge");
                    edges.push(Edge::new(
                        GeomCurve::Line { origin: pa, dir: d },
                        pa,
                        pb,
                        (lo, hi),
                        true,
                        vec![pa, pb],
                    ));
                    edges.len() - 1
                });
                ring.push((eid, fwd));
            }
            faces.push(Face::new(
                Surface::Plane {
                    frame: Frame::new(o, x, y, n),
                },
                vec![BrepLoop::new(ring)],
            ));
        }
        let fids: Vec<usize> = (0..faces.len()).collect();
        Solid::new(Part::new(faces, edges, vec![BrepSolid::new(fids)]))
    }

    /// Box `[0, 10] x [0, 10] x [0, 8]` with a drafted corner bevel on `(x=0, y=0, z in [4, 8])`
    /// stopping at a horizontal concave floor ledge `z = 4`.
    fn ledge_bevel_solid() -> Solid {
        // Bevel plane: x + y - 0.1 * (z - 4) = 3, outward normal unit([-1, -1, 0.1]).
        // At z = 4: (3, 0, 4) -- (0, 3, 4); at z = 8: (3.4, 0, 8) -- (0, 3.4, 8).
        let (x4, y4) = (3.0, 3.0);
        let (x8, y8) = (3.4, 3.4);
        poly_solid(&[
            // Bottom z = 0 (-Z)
            vec![[0., 0., 0.], [0., 10., 0.], [10., 10., 0.], [10., 0., 0.]],
            // Top z = 8 (+Z)
            vec![
                [x8, 0., 8.],
                [10., 0., 8.],
                [10., 10., 8.],
                [0., 10., 8.],
                [0., y8, 8.],
            ],
            // Back x = 10 (+X)
            vec![[10., 0., 0.], [10., 10., 0.], [10., 10., 8.], [10., 0., 8.]],
            // Back y = 10 (+Y)
            vec![[0., 10., 0.], [0., 10., 8.], [10., 10., 8.], [10., 10., 0.]],
            // Front y = 0 (-Y)
            vec![
                [0., 0., 0.],
                [10., 0., 0.],
                [10., 0., 8.],
                [x8, 0., 8.],
                [x4, 0., 4.],
                [0., 0., 4.],
            ],
            // Left x = 0 (-X)
            vec![
                [0., 0., 0.],
                [0., 0., 4.],
                [0., y4, 4.],
                [0., y8, 8.],
                [0., 10., 8.],
                [0., 10., 0.],
            ],
            // Concave floor ledge z = 4 (+Z)
            vec![[0., 0., 4.], [x4, 0., 4.], [0., y4, 4.]],
            // Tilted corner bevel (face 7)
            vec![[x4, 0., 4.], [x8, 0., 8.], [0., y8, 8.], [0., y4, 4.]],
        ])
    }

    /// Drafted bar along Z (`x` walls tilted in Z) with a 45° step bevel on `+Y` whose concave
    /// step wall runs down to the flat bottom cap `z = 0`.
    fn step_bevel_solid() -> Solid {
        // Left wall: x = 0.05 * z, Right wall: x = 4 - 0.05 * z; y in [-2, 2], z in [0, 10].
        // Step cut on y in [1, 2], z <= 4: bevel connects (y=1, z=3) to (y=2, z=4),
        // with a small x-tilt so the bevel plane leans in all 3 axes: y - z + 0.05 * x = -2.
        let xl = |z: f64| 0.05 * z;
        let xr = |z: f64| 4.0 - 0.05 * z;
        // Intersection of bevel `y - z + 0.05 * x = -2` with left/right walls at y = 1 and y = 2:
        // Left (x = 0.05 z): y - 0.9975 z = -2 => z = (y + 2) / 0.9975
        // Right (x = 4 - 0.05 z): y - 1.0025 z + 0.2 = -2 => z = (y + 2.2) / 1.0025
        let zl1 = 3.0 / 0.9975;
        let zl2 = 4.0 / 0.9975;
        let zr1 = 3.2 / 1.0025;
        let zr2 = 4.2 / 1.0025;
        poly_solid(&[
            // Bottom cap z = 0 (-Z), narrower in y: [-2, 1]
            vec![
                [xl(0.), -2., 0.],
                [xl(0.), 1., 0.],
                [xr(0.), 1., 0.],
                [xr(0.), -2., 0.],
            ],
            // Top cap z = 10 (+Z)
            vec![
                [xl(10.), -2., 10.],
                [xr(10.), -2., 10.],
                [xr(10.), 2., 10.],
                [xl(10.), 2., 10.],
            ],
            // Back y = -2 (-Y)
            vec![
                [xl(0.), -2., 0.],
                [xr(0.), -2., 0.],
                [xr(10.), -2., 10.],
                [xl(10.), -2., 10.],
            ],
            // Upper front y = 2 (+Y)
            vec![
                [xl(zl2), 2., zl2],
                [xl(10.), 2., 10.],
                [xr(10.), 2., 10.],
                [xr(zr2), 2., zr2],
            ],
            // Concave step wall y = 1 (+Y)
            vec![
                [xl(0.), 1., 0.],
                [xl(zl1), 1., zl1],
                [xr(zr1), 1., zr1],
                [xr(0.), 1., 0.],
            ],
            // Left drafted wall (-X)
            vec![
                [xl(0.), -2., 0.],
                [xl(10.), -2., 10.],
                [xl(10.), 2., 10.],
                [xl(zl2), 2., zl2],
                [xl(zl1), 1., zl1],
                [xl(0.), 1., 0.],
            ],
            // Right drafted wall (+X)
            vec![
                [xr(0.), -2., 0.],
                [xr(0.), 1., 0.],
                [xr(zr1), 1., zr1],
                [xr(zr2), 2., zr2],
                [xr(10.), 2., 10.],
                [xr(10.), -2., 10.],
            ],
            // Tilted step bevel (face 7)
            vec![
                [xl(zl1), 1., zl1],
                [xl(zl2), 2., zl2],
                [xr(zr2), 2., zr2],
                [xr(zr1), 1., zr1],
            ],
        ])
    }

    #[test]
    fn shallow_convex_corner_keeps_012_path() {
        // Plane `x + 5e-5 * y + 5e-5 * z = 0.00045` trims the `(0, 0, 0)` corner of `[0, 10]^3`
        // with dihedral sin ~7e-5 (< 1e-4) against `x = 0`, matching 0.1.2's all-convex path.
        let (dx, ey, ez) = (0.00045, 9.0, 9.0);
        let solid = poly_solid(&[
            // x = 10 (+X)
            vec![
                [10., 0., 0.],
                [10., 10., 0.],
                [10., 10., 10.],
                [10., 0., 10.],
            ],
            // y = 10 (+Y)
            vec![
                [0., 10., 0.],
                [0., 10., 10.],
                [10., 10., 10.],
                [10., 10., 0.],
            ],
            // z = 10 (+Z)
            vec![
                [0., 0., 10.],
                [10., 0., 10.],
                [10., 10., 10.],
                [0., 10., 10.],
            ],
            // x = 0 (-X)
            vec![
                [0., ey, 0.],
                [0., 0., ez],
                [0., 0., 10.],
                [0., 10., 10.],
                [0., 10., 0.],
            ],
            // y = 0 (-Y)
            vec![
                [dx, 0., 0.],
                [10., 0., 0.],
                [10., 0., 10.],
                [0., 0., 10.],
                [0., 0., ez],
            ],
            // z = 0 (-Z)
            vec![
                [dx, 0., 0.],
                [0., ey, 0.],
                [0., 10., 0.],
                [10., 10., 0.],
                [10., 0., 0.],
            ],
            // Shallow corner facet (face 6)
            vec![[dx, 0., 0.], [0., 0., ez], [0., ey, 0.]],
        ]);
        let checker = Checker::new(&solid);
        let corner = Corner::of(&solid, &checker, 6).expect("shallow convex corner");
        assert_eq!(corner.gone, vec![6]);
    }

    #[test]
    fn concave_ledge_bevel_plans_and_clears() {
        let solid = ledge_bevel_solid();
        let checker = Checker::new(&solid);
        let corner = Corner::of(&solid, &checker, 7).expect("concave ledge bevel");
        assert!(corner.gone.contains(&7) && corner.gone.contains(&6));
        assert!(corner.holds([0.5, 0.5, 6.0]));
        assert!(!corner.holds([0.5, 0.5, 3.0]));
        let super::Cut::Skew(ref skew) = corner.cut else {
            panic!("expected skew cut");
        };
        assert!(skew.cut.holds([0.5, 0.5, 6.0]));
        assert!(!skew.cut.holds([0.5, 0.5, 3.0]));
        let (block, _) =
            plan_cells(&empty_found(), &solid, &checker).expect("cells plans ledge bevel");
        assert_eq!(block.skews.len(), 1);
    }

    #[test]
    fn concave_step_bevel_closes_with_end_cap() {
        let solid = step_bevel_solid();
        let checker = Checker::new(&solid);
        let corner = Corner::of(&solid, &checker, 7).expect("concave step bevel");
        assert!(corner.gone.contains(&7) && corner.gone.contains(&4));
        assert!(corner.holds([2.0, 1.5, 1.0]));
        assert!(!corner.holds([2.0, 0.5, 1.0]));
        let (block, _) =
            plan_cells(&empty_found(), &solid, &checker).expect("cells plans step bevel");
        assert_eq!(block.skews.len(), 1);
    }

    #[test]
    fn concave_ledge_bevel_on_larger_baseplate_keeps_cap() {
        // Baseplate [-4, 10] x [-4, 10] x [0, 4], boss [0, 10] x [0, 10] x [4, 8] with a tilted
        // bevel on its (0, 0) corner so the concave cap z = 4 extends well beyond the bevel.
        let (x4, y4) = (3.0, 3.0);
        let (x8, y8) = (3.4, 3.4);
        let solid = poly_solid(&[
            // Bottom z = 0 (-Z)
            vec![
                [-4., -4., 0.],
                [-4., 10., 0.],
                [10., 10., 0.],
                [10., -4., 0.],
            ],
            // Base front y = -4 (-Y)
            vec![
                [-4., -4., 0.],
                [10., -4., 0.],
                [10., -4., 4.],
                [-4., -4., 4.],
            ],
            // Base left x = -4 (-X)
            vec![
                [-4., -4., 0.],
                [-4., -4., 4.],
                [-4., 10., 4.],
                [-4., 10., 0.],
            ],
            // Shared back x = 10 (+X)
            vec![
                [10., -4., 0.],
                [10., 10., 0.],
                [10., 10., 8.],
                [10., 0., 8.],
                [10., 0., 4.],
                [10., -4., 4.],
            ],
            // Shared back y = 10 (+Y)
            vec![
                [-4., 10., 0.],
                [-4., 10., 4.],
                [0., 10., 4.],
                [0., 10., 8.],
                [10., 10., 8.],
                [10., 10., 0.],
            ],
            // Top cap z = 8 (+Z)
            vec![
                [x8, 0., 8.],
                [10., 0., 8.],
                [10., 10., 8.],
                [0., 10., 8.],
                [0., y8, 8.],
            ],
            // Boss front y = 0 (-Y)
            vec![[x4, 0., 4.], [10., 0., 4.], [10., 0., 8.], [x8, 0., 8.]],
            // Boss left x = 0 (-X)
            vec![[0., y4, 4.], [0., y8, 8.], [0., 10., 8.], [0., 10., 4.]],
            // Shared concave cap z = 4 (+Z) (face 8)
            vec![
                [-4., -4., 4.],
                [10., -4., 4.],
                [10., 0., 4.],
                [x4, 0., 4.],
                [0., y4, 4.],
                [0., 10., 4.],
                [-4., 10., 4.],
            ],
            // Tilted bevel (face 9)
            vec![[x4, 0., 4.], [x8, 0., 8.], [0., y8, 8.], [0., y4, 4.]],
        ]);
        let checker = Checker::new(&solid);
        let corner = Corner::of(&solid, &checker, 9).expect("bevel on larger cap");
        assert_eq!(corner.gone, vec![9], "exposed baseplate cap must stay");
        let (block, _) =
            plan_cells(&empty_found(), &solid, &checker).expect("cells plans bevel on baseplate");
        assert_eq!(block.skews.len(), 1);

        // Mirrored across Z with a non-integer cap height so `even_out` rounding and half-open
        // `[lo, hi)` prism bounds are exercised on the exposed cap plane.
        let z0 = -4.123_456_789_f64;
        let z_hi = 0.0;
        let z_lo = -8.123_456_789_f64;
        let mirrored = poly_solid(&[
            vec![
                [-4., -4., z_hi],
                [10., -4., z_hi],
                [10., 10., z_hi],
                [-4., 10., z_hi],
            ],
            vec![
                [-4., -4., z_hi],
                [-4., -4., z0],
                [10., -4., z0],
                [10., -4., z_hi],
            ],
            vec![
                [-4., -4., z_hi],
                [-4., 10., z_hi],
                [-4., 10., z0],
                [-4., -4., z0],
            ],
            vec![
                [10., -4., z_hi],
                [10., -4., z0],
                [10., 0., z0],
                [10., 0., z_lo],
                [10., 10., z_lo],
                [10., 10., z_hi],
            ],
            vec![
                [-4., 10., z_hi],
                [10., 10., z_hi],
                [10., 10., z_lo],
                [0., 10., z_lo],
                [0., 10., z0],
                [-4., 10., z0],
            ],
            vec![
                [x8, 0., z_lo],
                [0., y8, z_lo],
                [0., 10., z_lo],
                [10., 10., z_lo],
                [10., 0., z_lo],
            ],
            vec![[x4, 0., z0], [x8, 0., z_lo], [10., 0., z_lo], [10., 0., z0]],
            vec![[0., y4, z0], [0., 10., z0], [0., 10., z_lo], [0., y8, z_lo]],
            vec![
                [-4., -4., z0],
                [-4., 10., z0],
                [0., 10., z0],
                [0., y4, z0],
                [x4, 0., z0],
                [10., 0., z0],
                [10., -4., z0],
            ],
            vec![[x4, 0., z0], [0., y4, z0], [0., y8, z_lo], [x8, 0., z_lo]],
        ]);
        let m_checker = Checker::new(&mirrored);
        let (m_block, _) = plan_cells(&empty_found(), &mirrored, &m_checker)
            .expect("cells plans mirrored non-integer bevel on baseplate");
        assert_eq!(m_block.skews.len(), 1);
    }

    /// Watertight block with a 3-wall concave bay whose top rim has a 45° chamfer along an
    /// angled wall meeting two concave adjacent chamfers (`face 13`).
    fn hollow_mitre_solid(undercut_left: bool) -> Solid {
        let s13 = 13.0_f64.sqrt();
        // When `undercut_left` is true, the left bevel leans outward (+x with +z) instead of
        // inward toward the top cap, creating an undercut across the mitre.
        let x_left_top = if undercut_left { 2.5 } else { 0.5 };
        // Intersect `2x - 3y = -8 - 1.5*s13` with `x = x_left_top` and `y = 7.5`.
        let yb = (2.0 * x_left_top + 8.0 + 1.5 * s13) / 3.0;
        let xc = 7.25 - 0.75 * s13;
        poly_solid(&[
            // 0: Bottom z = 0 (-Z)
            vec![
                [0., 0., 0.],
                [0., 10., 0.],
                [10., 10., 0.],
                [10., 0., 0.],
                [8., 0., 0.],
                [8., 6., 0.],
                [5., 6., 0.],
                [2., 4., 0.],
                [2., 0., 0.],
            ],
            // 1: Top z = 6 (+Z)
            vec![
                [0., 0., 6.],
                [x_left_top, 0., 6.],
                [x_left_top, yb, 6.],
                [xc, 7.5, 6.],
                [8., 7.5, 6.],
                [8., 0., 6.],
                [10., 0., 6.],
                [10., 10., 6.],
                [0., 10., 6.],
            ],
            // 2: Outer left x = 0 (-X)
            vec![[0., 0., 0.], [0., 0., 6.], [0., 10., 6.], [0., 10., 0.]],
            // 3: Outer back y = 10 (+Y)
            vec![[0., 10., 0.], [0., 10., 6.], [10., 10., 6.], [10., 10., 0.]],
            // 4: Outer right x = 10 (+X)
            vec![[10., 0., 0.], [10., 10., 0.], [10., 10., 6.], [10., 0., 6.]],
            // 5: Front left y = 0 (-Y)
            vec![
                [0., 0., 0.],
                [2., 0., 0.],
                [2., 0., 4.5],
                [x_left_top, 0., 6.],
                [0., 0., 6.],
            ],
            // 6: Front right y = 0 (-Y)
            vec![[8., 0., 0.], [10., 0., 0.], [10., 0., 6.], [8., 0., 6.]],
            // 7: Left bay wall x = 2 (+X)
            vec![[2., 0., 0.], [2., 4., 0.], [2., 4., 4.5], [2., 0., 4.5]],
            // 8: Angled bay wall 2x - 3y = -8
            vec![[2., 4., 0.], [5., 6., 0.], [5., 6., 4.5], [2., 4., 4.5]],
            // 9: Back bay wall y = 6 (-Y)
            vec![[5., 6., 0.], [8., 6., 0.], [8., 6., 4.5], [5., 6., 4.5]],
            // 10: Right bay wall x = 8 (-X)
            vec![
                [8., 0., 0.],
                [8., 0., 6.],
                [8., 7.5, 6.],
                [8., 6., 4.5],
                [8., 6., 0.],
            ],
            // 11: Left bay bevel (concave neighbour)
            vec![
                [2., 0., 4.5],
                [2., 4., 4.5],
                [x_left_top, yb, 6.],
                [x_left_top, 0., 6.],
            ],
            // 12: Back bay bevel (concave neighbour)
            vec![[5., 6., 4.5], [8., 6., 4.5], [8., 7.5, 6.], [xc, 7.5, 6.]],
            // 13: Angled hollow-mitre bevel (tilted in all 3 axes)
            vec![
                [2., 4., 4.5],
                [5., 6., 4.5],
                [xc, 7.5, 6.],
                [x_left_top, yb, 6.],
            ],
        ])
    }

    #[test]
    fn hollow_mitre_two_concave_bevels_plans_and_clears() {
        let solid = hollow_mitre_solid(false);
        let checker = Checker::new(&solid);
        let corner = Corner::of(&solid, &checker, 13).expect("hollow mitre corner");
        assert_eq!(corner.gone, vec![13]);
        assert!(corner.holds([3.5, 5.2, 5.5]));
        assert!(!corner.holds([3.5, 5.2, 2.0]));
        let super::Cut::Loft { ref cut, ref probe } = corner.cut else {
            panic!("expected loft cut");
        };
        assert!(cut.holds([3.5, 5.2, 5.5]));
        assert!(checker.loft_takes_nothing(cut));
        assert!(checker.loft_takes_nothing(probe));
        let (block, _) =
            plan_cells(&empty_found(), &solid, &checker).expect("cells plans hollow mitre");
        assert_eq!(block.tapered.len(), 1);
    }

    #[test]
    fn hollow_mitre_refuses_undercut_neighbour() {
        let solid = hollow_mitre_solid(true);
        let checker = Checker::new(&solid);
        assert!(Corner::of(&solid, &checker, 13).is_none());
    }
}
