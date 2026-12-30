//! Plans a part as a box, with its edges rounded and its sides trimmed to a cylinder or a
//! sphere, before the usual cuts and holes.
//!
//! A curved side can leave nothing of the box's own faces and edges on that side, so the box
//! is taken from the part's bounds and not from its walls.

use crate::block::{Block, Checker, Prism, claim_steps, drilled, settle, side_openings};
use crate::flat::{Loop, Named, Piece};
use crate::plan::{Axis, tidy};
use crate::profile::{JOIN, P2};
use crate::recognised::{Recognised, V3};
use crate::solid::{Solid, Stance, across, flatten, lift};
use quiddity::kernel::geom::{Surface, add, cross, dot, norm, scale, sub};
use serde::Serialize;
use std::collections::BTreeSet;

/// All that lies outside this is removed.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Trim {
    Cylinder {
        axis: Axis,
        centre: P2,
        diameter: f64,
    },
    /// Half a ball on one end of the part.
    Dome {
        axis: Axis,
        up: bool,
        centre: V3,
        radius: f64,
    },
    /// A convex polygon silhouette along an axis; everything outside it is cut away.
    Outline { axis: Axis, outline: Loop },
    /// A flat that lies at an angle and trims the finished part, after its cuts and holes.
    Flat {
        origin: V3,
        out: V3,
        /// Where the outline's x runs on it, half its size each way, and how far it cuts.
        x: V3,
        half: P2,
        depth: f64,
    },
}

impl Trim {
    pub fn keeps(&self, p: V3) -> bool {
        match self {
            Trim::Cylinder {
                axis,
                centre,
                diameter,
            } => crate::flat::dist(flatten(*axis, p), *centre) < diameter / 2.,
            Trim::Dome {
                axis,
                up,
                centre,
                radius,
            } => {
                let d = sub(p, *centre);
                let above = if *up {
                    d[axis.index()]
                } else {
                    -d[axis.index()]
                };
                // Below its middle, the ball is carried on as a cylinder.
                let above = above.max(0.);
                let across = dot(d, d) - d[axis.index()].powi(2);
                above * above + across < radius * radius
            }
            Trim::Outline { axis, outline } => outline.contains(flatten(*axis, p)),
            Trim::Flat { origin, out, .. } => dot(sub(p, *origin), *out) < 0.,
        }
    }

    /// Points on either side of its surface.
    pub fn points(&self, lo: V3, hi: V3, step: f64) -> Vec<V3> {
        let mut out = Vec::new();
        match self {
            Trim::Outline { axis, outline } => {
                let i = axis.index();
                let [u, v] = across(*axis);
                let deep = hi[i] - lo[i];
                for q in &outline.pieces {
                    for share in [0.1, 0.35, 0.5, 0.65, 0.9] {
                        let m = q.at(share);
                        if m[0] < lo[u] - step
                            || m[0] > hi[u] + step
                            || m[1] < lo[v] - step
                            || m[1] > hi[v] + step
                        {
                            continue;
                        }
                        let (a, b) = (q.at(share - 0.01), q.at(share + 0.01));
                        let l = crate::flat::dist(a, b).max(1e-12);
                        let n: P2 = [-(b[1] - a[1]) / l, (b[0] - a[0]) / l];
                        for side in [step, -step] {
                            for frac in [0.02, 0.25, 0.5, 0.75, 0.98] {
                                out.push(lift(
                                    *axis,
                                    [m[0] + n[0] * side, m[1] + n[1] * side],
                                    lo[i] + frac * deep,
                                ));
                            }
                        }
                    }
                }
            }
            Trim::Flat {
                origin,
                out: up,
                x,
                half,
                ..
            } => {
                let y = cross(*up, *x);
                for k in 0..40 * 40 {
                    let at = |i: u32| (f64::from(i) + 0.5) / 20. - 1.;
                    let p = add(
                        scale(*x, half[0] * at(k % 40)),
                        scale(y, half[1] * at(k / 40)),
                    );
                    for side in [step, -step] {
                        out.push(add(add(*origin, p), scale(*up, side)));
                    }
                }
            }
            Trim::Cylinder {
                axis,
                centre,
                diameter,
            } => {
                let i = axis.index();
                for k in 0..72 {
                    let (s, c) = (f64::from(k) * 5.0_f64).to_radians().sin_cos();
                    for j in 0..24 {
                        let share = (f64::from(j) + 0.5) / 24.;
                        let t = lo[i] + share * (hi[i] - lo[i]);
                        for side in [step, -step] {
                            let r = diameter / 2. + side;
                            out.push(lift(*axis, [centre[0] + r * c, centre[1] + r * s], t));
                        }
                    }
                }
            }
            Trim::Dome {
                axis,
                up,
                centre,
                radius,
            } => {
                let i = axis.index();
                let m = flatten(*axis, *centre);
                for k in 0..72 {
                    let (s, c) = (f64::from(k) * 5.0_f64).to_radians().sin_cos();
                    for j in 0..24 {
                        let share = (f64::from(j) + 0.5) / 24.;
                        let (rise, run) = (share * std::f64::consts::FRAC_PI_2).sin_cos();
                        for side in [step, -step] {
                            let r = radius + side;
                            let t = centre[i] + if *up { r * rise } else { -r * rise };
                            out.push(lift(*axis, [m[0] + r * run * c, m[1] + r * run * s], t));
                        }
                    }
                }
            }
        }
        out
    }
}

/// Clip a CCW convex polygon by the 2D half-plane `(x - p) · n <= 0` (`n` unit outward).
fn clip_half_plane(poly: &[P2], p: P2, n: P2) -> Vec<P2> {
    if poly.is_empty() {
        return Vec::new();
    }
    let scale = poly
        .iter()
        .flat_map(|q| [q[0].abs(), q[1].abs()])
        .fold(1.0_f64, f64::max);
    let eps = (scale * 1e-12).max(1e-9);
    let eval = |q: P2| (q[0] - p[0]) * n[0] + (q[1] - p[1]) * n[1];
    let mut out = Vec::with_capacity(poly.len() + 1);
    let len = poly.len();
    for (i, &a) in poly.iter().enumerate() {
        let b = poly[(i + 1) % len];
        let da = eval(a);
        let db = eval(b);
        let a_in = da <= eps;
        let b_in = db <= eps;
        if a_in {
            out.push(a);
        }
        if a_in != b_in {
            let denom = da - db;
            if denom.abs() > 1e-15 {
                let t = (da / denom).clamp(0., 1.);
                out.push([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]);
            }
        }
    }
    let mut clean: Vec<P2> = Vec::with_capacity(out.len());
    for q in out {
        if clean
            .last()
            .is_none_or(|prev| crate::flat::dist(*prev, q) > JOIN)
        {
            clean.push(q);
        }
    }
    while clean.len() > 1 && crate::flat::dist(clean[0], *clean.last().unwrap()) <= JOIN {
        clean.pop();
    }
    // Drop collinear vertices left by grazing clips.
    let mut simplified: Vec<P2> = Vec::with_capacity(clean.len());
    let m = clean.len();
    for (i, &cur) in clean.iter().enumerate() {
        let prev = clean[(i + m - 1) % m];
        let next = clean[(i + 1) % m];
        let d1 = [cur[0] - prev[0], cur[1] - prev[1]];
        let d2 = [next[0] - cur[0], next[1] - cur[1]];
        let l1 = d1[0].hypot(d1[1]);
        let l2 = d2[0].hypot(d2[1]);
        if l1 > JOIN && l2 > JOIN && (d1[0] * d2[1] - d1[1] * d2[0]).abs() / (l1 * l2) > 1e-7 {
            simplified.push(cur);
        }
    }
    if simplified.len() < 3 {
        return Vec::new();
    }
    simplified
}

/// Build a canonical CCW convex `Loop` by clipping the 2D box `[u_lo..u_hi] x [v_lo..v_hi]`
/// (optionally padded outward by `pad`) with a list of `(point, unit_outward_normal)` half-planes.
fn clip_box_loop(lo: V3, hi: V3, axis: Axis, planes: &[(P2, P2)], pad: f64) -> Option<Loop> {
    let [u, v] = across(axis);
    let mut poly = vec![
        [lo[u] - pad, lo[v] - pad],
        [hi[u] + pad, lo[v] - pad],
        [hi[u] + pad, hi[v] + pad],
        [lo[u] - pad, hi[v] + pad],
    ];
    for &(p, n) in planes {
        poly = clip_half_plane(&poly, p, n);
        if poly.is_empty() {
            return None;
        }
    }
    // Rotate to the canonical lowest-then-leftmost vertex so output does not depend on face order.
    if let Some((start, _)) = poly
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| a[1].total_cmp(&b[1]).then(a[0].total_cmp(&b[0])))
    {
        poly.rotate_left(start);
    }
    let count = poly.len();
    let pieces = (0..count)
        .map(|i| Piece::line(poly[i], poly[(i + 1) % count]))
        .collect();
    Some(Loop { pieces })
}

/// Whether a point is outside the rounded edges of a box that it's inside.
pub fn beyond_rounds(lo: V3, hi: V3, radius: f64, p: V3) -> bool {
    let over = |i: usize| (lo[i] + radius - p[i]).max(p[i] - hi[i] + radius).max(0.);
    (0..3).map(|i| over(i).powi(2)).sum::<f64>() > radius * radius
}

pub fn plan(found: &Recognised, solid: &Solid, checker: &Checker) -> Result<Block, String> {
    let (lo, hi) = (solid.lo, solid.hi);
    let mut claimed = BTreeSet::new();
    let mut holes = Vec::new();
    for h in &found.holes {
        if let Some(d) = drilled(h, solid) {
            claimed.extend(h.faces.iter().copied());
            holes.push(d);
        }
    }

    claim_steps(solid, &mut claimed);

    let size = (0..3).map(|i| hi[i] - lo[i]).fold(0.0_f64, f64::max);
    let plane_tol = (size * 1e-7).max(JOIN);
    let sample_pts: Vec<V3> = solid
        .part
        .edges
        .iter()
        .flat_map(|e| {
            std::iter::once(e.start)
                .chain(std::iter::once(e.end))
                .chain(e.samples.iter().copied())
        })
        .chain(
            solid
                .meshes
                .iter()
                .flatten()
                .flat_map(|m| m.points.iter().copied()),
        )
        .collect();
    // Which of the box's sides something of this reach, from this centre, just touches.
    let touches =
        |i: usize, c: f64, r: f64| (c + r - hi[i]).abs() < JOIN || (c - r - lo[i]).abs() < JOIN;
    let mut rounds: Vec<f64> = Vec::new();
    let mut trims: Vec<Trim> = Vec::new();
    let mut axis_planes: [Vec<(P2, P2)>; 3] = [Vec::new(), Vec::new(), Vec::new()];
    let mut axis_faces: [Vec<usize>; 3] = [Vec::new(), Vec::new(), Vec::new()];
    let mut rest = BTreeSet::new();
    for f in (0..solid.part.faces.len()).filter(|f| !claimed.contains(f)) {
        let Some((point, out)) = solid.outward(f) else {
            return Err("one of its faces couldn't be read".into());
        };
        let own = [Axis::X, Axis::Y, Axis::Z].into_iter().any(|a| {
            matches!(solid.stance(f, a), Stance::Cap { height, up }
                if (height - if up { hi } else { lo }[a.index()]).abs() < JOIN)
        });
        if own {
            continue;
        }
        let trim = match &solid.part.faces[f].surface {
            Surface::Plane { frame } => {
                // Use the exact analytical plane frame (oriented by `out`) rather than mesh
                // triangle normals so large-coordinate solids do not suffer tessellation noise.
                let z_len = norm(frame.z);
                if z_len > 1e-12 {
                    let sign = if dot(frame.z, out) < 0. { -1. } else { 1. };
                    let exact_out = scale(frame.z, sign / z_len);
                    let exact_pt = frame.origin;
                    let aligned_axes: Vec<Axis> = [Axis::X, Axis::Y, Axis::Z]
                        .into_iter()
                        .filter(|a| exact_out[a.index()].abs() < 1e-6)
                        .collect();
                    if aligned_axes.len() == 1
                        && sample_pts
                            .iter()
                            .all(|v| dot(sub(*v, exact_pt), exact_out) <= plane_tol)
                    {
                        let axis = aligned_axes[0];
                        let p2 = flatten(axis, exact_pt);
                        let raw_n = flatten(axis, exact_out);
                        let len = raw_n[0].hypot(raw_n[1]);
                        if len > 1e-9 {
                            let n2 = [raw_n[0] / len, raw_n[1] / len];
                            let list = &mut axis_planes[axis.index()];
                            if let Some(existing) = list.iter_mut().find(|&&mut (op, on)| {
                                n2[0] * on[0] + n2[1] * on[1] > 1. - 1e-12
                                    && ((p2[0] - op[0]) * n2[0] + (p2[1] - op[1]) * n2[1])
                                        .abs()
                                        .max(
                                            ((op[0] - p2[0]) * on[0] + (op[1] - p2[1]) * on[1])
                                                .abs(),
                                        )
                                        < JOIN
                            }) {
                                // Keep the tighter (innermost) half-plane.
                                let d_new = p2[0] * n2[0] + p2[1] * n2[1];
                                let d_old =
                                    existing.0[0] * existing.1[0] + existing.0[1] * existing.1[1];
                                if d_new < d_old {
                                    *existing = (p2, n2);
                                }
                            } else {
                                list.push((p2, n2));
                            }
                            axis_faces[axis.index()].push(f);
                            continue;
                        }
                    }
                }
                None
            }
            Surface::Cylinder { frame, radius } => {
                let axis = [Axis::X, Axis::Y, Axis::Z]
                    .into_iter()
                    .find(|a| solid.stance(f, *a) == Stance::Wall);
                let bulges = dot(sub(point, frame.origin), out) > 0.;
                match axis {
                    Some(axis) if bulges => {
                        let centre = flatten(axis, frame.origin);
                        let [u, v] = across(axis);
                        if touches(u, centre[0], *radius) && touches(v, centre[1], *radius) {
                            rounds.push(*radius);
                            continue;
                        }
                        if sample_pts.iter().all(|p| {
                            crate::flat::dist(flatten(axis, *p), centre) <= *radius + plane_tol
                        }) {
                            Some(Trim::Cylinder {
                                axis,
                                centre: centre.map(tidy),
                                diameter: tidy(2. * radius),
                            })
                        } else {
                            None
                        }
                    }
                    _ => None,
                }
            }
            Surface::Sphere { frame, radius } if dot(sub(point, frame.origin), out) > 0. => {
                if (0..3).all(|i| touches(i, frame.origin[i], *radius)) {
                    rounds.push(*radius);
                    continue;
                }
                // The dome is on the end that it faces the most.
                let i = (0..3)
                    .max_by(|a, b| out[*a].abs().total_cmp(&out[*b].abs()))
                    .unwrap_or(2);
                let axis = [Axis::X, Axis::Y, Axis::Z][i];
                let up = out[i] > 0.;
                let max_r2 = (*radius + plane_tol).powi(2);
                let encloses = sample_pts.iter().all(|v| {
                    let d = sub(*v, frame.origin);
                    let above = if up { d[i] } else { -d[i] }.max(0.);
                    let across = dot(d, d) - d[i].powi(2);
                    above * above + across <= max_r2
                });
                if encloses {
                    Some(Trim::Dome {
                        axis,
                        up,
                        centre: frame.origin.map(tidy),
                        radius: tidy(*radius),
                    })
                } else {
                    None
                }
            }
            _ => None,
        };
        match trim {
            Some(t) if !trims.contains(&t) => trims.push(t),
            Some(_) => {}
            None => {
                rest.insert(f);
            }
        }
    }
    let rounded = rounds.first().copied().map(tidy);
    if rounds.iter().any(|r| (r - rounds[0]).abs() > JOIN) {
        return Err("its box has rounds of several sizes".into());
    }
    // Rounds that meet leave no flat between them, and a fillet needs one.
    if rounded.is_some_and(|r| (0..3).any(|i| hi[i] - lo[i] < 2. * r + JOIN)) {
        return Err("its rounds use up a whole side".into());
    }
    let active_axes: Vec<Axis> = [Axis::X, Axis::Y, Axis::Z]
        .into_iter()
        .filter(|a| !axis_planes[a.index()].is_empty())
        .collect();
    // Only use orthographic outline trims when at least two axes contribute (or alongside
    // existing rounds/curved trims); a single-axis polygon is planned directly by `block::plan`.
    let use_outlines = active_axes.len() >= 2
        || (!active_axes.is_empty() && (rounded.is_some() || !trims.is_empty()));
    if !use_outlines {
        for faces in &axis_faces {
            rest.extend(faces.iter().copied());
        }
    }
    if rounded.is_none() && trims.is_empty() && !use_outlines {
        return Err("it has no rounds or trimmed sides for a box to have".into());
    }

    let trim_pad = (size * 1e-2).clamp(0.5, 5.0);
    let base_prism = if use_outlines && rounded.is_none() {
        // Extrude along the axis with the most outer-envelope oblique faces, and trim the
        // remaining axes with `cut(..., outside: true)`. Pad the trim boxes outward so unclipped
        // bbox edges do not graze `base_prism` or leave 1e-6 mm rounding slivers.
        let base_axis = active_axes
            .iter()
            .copied()
            .max_by_key(|a| (axis_planes[a.index()].len(), a.index()))
            .unwrap();
        let outline = clip_box_loop(lo, hi, base_axis, &axis_planes[base_axis.index()], 0.)
            .ok_or("its outline couldn't be built")?;
        for &a in &active_axes {
            if a == base_axis {
                continue;
            }
            let trim_loop = clip_box_loop(lo, hi, a, &axis_planes[a.index()], trim_pad)
                .ok_or("its trim outline couldn't be built")?;
            trims.push(Trim::Outline {
                axis: a,
                outline: trim_loop,
            });
        }
        Prism {
            adds: true,
            axis: base_axis,
            lo: lo[base_axis.index()],
            hi: hi[base_axis.index()],
            named: outline.named(),
            outline,
            voids: Vec::new(),
        }
    } else {
        if use_outlines {
            for &a in &active_axes {
                let trim_loop = clip_box_loop(lo, hi, a, &axis_planes[a.index()], trim_pad)
                    .ok_or("its trim outline couldn't be built")?;
                trims.push(Trim::Outline {
                    axis: a,
                    outline: trim_loop,
                });
            }
        }
        let corners = [
            [lo[0], lo[1]],
            [hi[0], lo[1]],
            [hi[0], hi[1]],
            [lo[0], hi[1]],
        ];
        let outline = Loop {
            pieces: (0..4)
                .map(|i| Piece::line(corners[i], corners[(i + 1) % 4]))
                .collect(),
        };
        let named = outline.named().filter(|n| matches!(n, Named::Rect { .. }));
        Prism {
            adds: true,
            axis: Axis::Z,
            lo: lo[2],
            hi: hi[2],
            outline,
            voids: Vec::new(),
            named,
        }
    };
    let mut block = Block {
        solids: vec![base_prism],
        lofts: Vec::new(),
        tubes: Vec::new(),
        mouldings: Vec::new(),
        tapered: Vec::new(),
        drafted: Vec::new(),
        slants: Vec::new(),
        skews: Vec::new(),
        rounded,
        flush: false,
        trims,
        edges: Vec::new(),
        cuts: Vec::new(),
        cut_edges: Vec::new(),
        crowns: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo,
        hi,
    };
    for h in &mut holes {
        settle(h, &block);
    }
    side_openings(
        found,
        solid,
        None,
        &rest,
        &claimed,
        (lo, hi),
        &holes,
        checker,
        &mut block,
    )?;
    Ok(block)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clip_box_loop_builds_clean_convex_polygon_and_drops_collinear_or_empty() {
        let lo = [0., 0., 0.];
        let hi = [10., 10., 10.];
        // Cut off the upper-right corner (x + y <= 14) with a duplicate plane and a grazing plane.
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let planes = [
            ([10., 4.], [s, s]),
            ([4., 10.], [s, s]),
            ([0., 10.], [0., 1.]),
        ];
        let outline = clip_box_loop(lo, hi, Axis::Z, &planes, 0.).expect("valid pentagon");
        assert_eq!(outline.pieces.len(), 5);
        assert!((outline.area() - (100. - 18.)).abs() < 1e-6);
        assert!(outline.contains([5., 5.]));
        assert!(!outline.contains([9., 9.]));

        // Vertex ordering is canonical (independent of half-plane order).
        let rev_planes = [
            ([0., 10.], [0., 1.]),
            ([4., 10.], [s, s]),
            ([10., 4.], [s, s]),
        ];
        let outline_rev = clip_box_loop(lo, hi, Axis::Z, &rev_planes, 0.).unwrap();
        assert!(outline.same(&outline_rev));
        assert!(
            outline
                .pieces
                .iter()
                .zip(&outline_rev.pieces)
                .all(|(a, b)| crate::flat::near(a.start, b.start))
        );

        // Works across X and Y axes and at both large (60,000 mm) and small (0.1 mm) scales.
        let big_lo = [-10_000., -20_000., 50_000.];
        let big_hi = [10_000., -10_000., 60_000.];
        let big = clip_box_loop(
            big_lo,
            big_hi,
            Axis::X,
            &[([-10_000., 56_000.], [s, s])],
            2.,
        )
        .expect("large-scale trim");
        assert!(big.contains([-15_000., 55_000.]));
        assert!(!big.contains([-10_000., 59_500.]));

        let small = clip_box_loop(
            [0., 0., 0.],
            [0.1, 0.1, 0.1],
            Axis::Y,
            &[([0.1, 0.04], [s, s])],
            0.,
        )
        .expect("small-scale trim");
        assert!(small.contains([0.05, 0.05]));
        assert!(!small.contains([0.09, 0.09]));

        // A half-plane that excludes the entire box returns None.
        assert!(clip_box_loop(lo, hi, Axis::Z, &[([-1., 0.], [1., 0.])], 0.).is_none());
    }

    #[test]
    fn trim_outline_keeps_points_and_equality() {
        let lo = [0., 0., 0.];
        let hi = [10., 10., 20.];
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let outline = clip_box_loop(lo, hi, Axis::Z, &[([10., 4.], [s, s])], 1.).unwrap();
        let t1 = Trim::Outline {
            axis: Axis::Z,
            outline: outline.clone(),
        };
        let t2 = Trim::Outline {
            axis: Axis::Z,
            outline,
        };
        assert_eq!(t1, t2);
        assert!(t1.keeps([5., 5., 10.]));
        assert!(!t1.keeps([9., 9., 10.]));

        let pts = t1.points(lo, hi, 0.01);
        assert!(!pts.is_empty());
        assert!(pts.iter().any(|p| t1.keeps(*p)));
        assert!(pts.iter().any(|p| !t1.keeps(*p)));
        // Sample points stay near the solid bounds (not out on padded walls).
        assert!(pts.iter().all(|p| p[0] <= 10.1 && p[1] <= 10.1));
    }
}
