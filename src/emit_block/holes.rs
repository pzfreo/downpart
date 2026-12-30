//! Drilled holes, and the patterns they are placed in.

use super::*;

pub(super) fn end_word(axis: Axis, up: bool) -> &'static str {
    if up == (axis != Axis::Y) {
        "end"
    } else {
        "start"
    }
}

/// Whether a cut's flat end is where its sketch is. PartUp drills away from the material there,
/// so a hole needs a frame of its own.
fn floor_is_start(b: &Block, of: usize, at: f64) -> bool {
    b.solids.iter().chain(&b.cuts).nth(of).is_some_and(|cut| {
        let from = if cut.axis == Axis::Y { cut.lo } else { cut.hi };
        (at - from).abs() < JOIN
    })
}

pub(super) fn holes(sheet: &mut Sheet, b: &Block, h: &Holes, n: &str, names: &[String]) {
    let l = label(n);
    sheet.body.push('\n');
    if h.mouth == Mouth::Covered {
        return covered(sheet, h, n);
    }
    let (on, at) = match (h.mouth, facing(h.into)) {
        (Mouth::End { of, up }, Some((axis, _))) => {
            let points: Vec<P2> = h.at.iter().map(|p| on_face(axis, up, *p)).collect();
            (format!("{}.{}", names[of], end_word(axis, up)), points)
        }
        (Mouth::Floor { of }, Some((axis, up)))
            if !floor_is_start(b, of, h.at[0][axis.index()]) =>
        {
            (
                format!("{}.floor", names[of]),
                h.at.iter().map(|p| on_face(axis, up, *p)).collect(),
            )
        }
        (_, Some((axis, up))) => {
            // The frame has the directions of a face that looks the same way.
            let mut origin = [0.; 3].map(number);
            origin[axis.index()] = sheet.height_or_number(axis, h.at[0][axis.index()]);
            let mut z = [0; 3];
            z[axis.index()] = if up { 1 } else { -1 };
            let x = match (axis, up) {
                (Axis::Z, _) | (Axis::Y, false) => [1, 0, 0],
                (Axis::Y, true) => [-1, 0, 0],
                (Axis::X, true) => [0, 1, 0],
                (Axis::X, false) => [0, -1, 0],
            };
            let _ = writeln!(
                sheet.body,
                "  frame {n}_mouth = place(origin: [{}], z: {z:?}, x: {x:?})",
                origin.join(", ")
            );
            (
                format!("{n}_mouth"),
                h.at.iter().map(|p| on_face(axis, up, *p)).collect(),
            )
        }
        (_, None) => {
            let out = h.into.map(|c| -c);
            let (x, y) = square_to(out);
            let fine = |v: [f64; 3]| v.map(|c| format!("{c:.12}")).join(", ");
            let _ = writeln!(
                sheet.body,
                "  frame {n}_mouth = place(origin: [{}], z: [{}], x: [{}])",
                h.at[0].map(number).join(", "),
                fine(out),
                fine(x)
            );
            let points =
                h.at.iter()
                    .map(|p| {
                        let d = sub(*p, h.at[0]);
                        [dot(d, x), dot(d, y)]
                    })
                    .collect();
            (format!("{n}_mouth"), points)
        }
    };
    param(
        &mut sheet.params,
        &format!("{n}_d"),
        h.diameter,
        &format!("{l} diameter"),
    );
    let places = places(sheet, &at, n);
    let mut line = format!("  {n} = hole({on}, at: {places}, d: {n}_d");
    let sheet_deep = |d: f64| sheet.thickness.is_some_and(|t| (t - d).abs() < JOIN);
    if h.depth.is_some_and(sheet_deep) {
        line.push_str(", depth: thickness");
    } else if let Some(d) = h.depth {
        param(
            &mut sheet.params,
            &format!("{n}_depth"),
            d,
            &format!("{l} depth"),
        );
        let _ = write!(line, ", depth: {n}_depth");
    }
    if let Some(a) = h.point {
        angle(
            &mut sheet.params,
            &format!("{n}_point"),
            a,
            &format!("{l} drill point"),
        );
        let _ = write!(line, ", point: {n}_point");
    }
    if let Some([d, depth]) = h.counterbore {
        param(
            &mut sheet.params,
            &format!("{n}_cbore_d"),
            d,
            &format!("{l} counterbore diameter"),
        );
        param(
            &mut sheet.params,
            &format!("{n}_cbore_depth"),
            depth,
            &format!("{l} counterbore depth"),
        );
        let _ = write!(
            line,
            ", counterbore_d: {n}_cbore_d, counterbore_depth: {n}_cbore_depth"
        );
    }
    if let Some([d, a]) = h.countersink {
        param(
            &mut sheet.params,
            &format!("{n}_csink_d"),
            d,
            &format!("{l} countersink diameter"),
        );
        angle(
            &mut sheet.params,
            &format!("{n}_csink_angle"),
            a,
            &format!("{l} countersink angle"),
        );
        let _ = write!(
            line,
            ", countersink_d: {n}_csink_d, countersink_angle: {n}_csink_angle"
        );
    }
    let _ = writeln!(sheet.body, "{line})");
}

/// A hole under other material, which a drill can't reach: a cylinder of known length.
fn covered(sheet: &mut Sheet, h: &Holes, n: &str) {
    let l = label(n);
    let a = h.at[0];
    let deep = h.depth.unwrap_or(0.);
    param(
        &mut sheet.params,
        &format!("{n}_d"),
        h.diameter,
        &format!("{l} diameter"),
    );
    param(
        &mut sheet.params,
        &format!("{n}_depth"),
        deep,
        &format!("{l} depth"),
    );
    let out = h.into.map(|c| -c);
    let (x, _) = square_to(out);
    let fine = |v: [f64; 3]| v.map(|c| format!("{c:.12}")).join(", ");
    let _ = writeln!(
        sheet.body,
        "  frame {n}_mouth = place(origin: [{}], z: [{}], x: [{}])\n  \
         sketch {n}_plan on {n}_mouth {{ outline = circle(d: {n}_d) }}\n  \
         {n} = cut({n}_plan, depth: {n}_depth)",
        a.map(number).join(", "),
        fine(out),
        fine(x)
    );
    if let Some([d, depth]) = h.counterbore {
        param(
            &mut sheet.params,
            &format!("{n}_cbore_d"),
            d,
            &format!("{l} counterbore diameter"),
        );
        param(
            &mut sheet.params,
            &format!("{n}_cbore_depth"),
            depth,
            &format!("{l} counterbore depth"),
        );
        let _ = writeln!(
            sheet.body,
            "  sketch {n}_cbore_plan on {n}_mouth {{ outline = circle(d: {n}_cbore_d) }}\n  \
             {n}_cbore = cut({n}_cbore_plan, depth: {n}_cbore_depth)"
        );
    }
}

/// Points as a row, a grid or a ring, where they are one, or else as a list.
pub(super) fn places(sheet: &mut Sheet, at: &[P2], n: &str) -> String {
    places_with_coords(sheet, at, n).0
}

/// Like [`places`], also returning the exact 2D coordinates implied by the emitted pattern
/// (in the same order as `at`) so edge snapping aligns with what PartUp actually builds.
pub(super) fn places_with_coords(sheet: &mut Sheet, at: &[P2], n: &str) -> (String, Vec<P2>) {
    let l = label(n);
    let at: Vec<P2> = at.iter().map(|p| p.map(tidy)).collect();
    if at.len() == 1 {
        return (point(at[0]), at);
    }
    // 3+ evenly spaced collinear points (axis-aligned or diagonal) -> `row(...)`.
    if at.len() >= 3 {
        let mut best_pair = (0usize, 1usize, 0.0_f64);
        for i in 0..at.len() {
            for j in i + 1..at.len() {
                let d = crate::flat::dist(at[i], at[j]);
                if d > best_pair.2 {
                    best_pair = (i, j, d);
                }
            }
        }
        if best_pair.2 > JOIN {
            let mut a = at[best_pair.0];
            let mut b = at[best_pair.1];
            // Canonical endpoint order: smaller x, then smaller y.
            if (b[0] - a[0]) < -JOIN || ((b[0] - a[0]).abs() <= JOIN && b[1] < a[1]) {
                std::mem::swap(&mut a, &mut b);
            }
            let dir = [(b[0] - a[0]) / best_pair.2, (b[1] - a[1]) / best_pair.2];
            let mut proj: Vec<(f64, usize, P2)> = at
                .iter()
                .enumerate()
                .map(|(idx, &p)| {
                    let dx = p[0] - a[0];
                    let dy = p[1] - a[1];
                    (dx * dir[0] + dy * dir[1], idx, p)
                })
                .collect();
            proj.sort_by(|x, y| x.0.total_cmp(&y.0));
            let step = best_pair.2 / (at.len() - 1) as f64;
            let on_line = proj.iter().all(|(_, _, p)| {
                let dx = p[0] - a[0];
                let dy = p[1] - a[1];
                (dx * dir[1] - dy * dir[0]).abs() < JOIN
            });
            // Compare each point against the exact `row(...)` lattice position `k * step`
            // so small per-gap deviations cannot accumulate into cumulative drift on long rows.
            let even_step = proj
                .iter()
                .enumerate()
                .all(|(k, (t, _, _))| (*t - (k as f64) * step).abs() < JOIN);
            if on_line && even_step && step > 2. * JOIN {
                let p0 = proj[0].2;
                let p1 = proj[proj.len() - 1].2;
                let mut coords = vec![[0., 0.]; at.len()];
                let denom = (at.len() - 1) as f64;
                for (k, (_, idx, _)) in proj.iter().enumerate() {
                    let frac = k as f64 / denom;
                    coords[*idx] = [
                        p0[0] + (p1[0] - p0[0]) * frac,
                        p0[1] + (p1[1] - p0[1]) * frac,
                    ];
                }
                return (
                    format!(
                        "row(from: {}, to: {}, count: {})",
                        point(p0),
                        point(p1),
                        at.len()
                    ),
                    coords,
                );
            }
        }
    }
    let distinct = |i: usize| {
        let mut v: Vec<f64> = at.iter().map(|p| p[i]).collect();
        v.sort_by(f64::total_cmp);
        v.dedup_by(|a, b| (*a - *b).abs() < JOIN);
        v
    };
    let (xs, ys) = (distinct(0), distinct(1));
    let even = |v: &[f64]| {
        let step = if v.len() > 1 { v[1] - v[0] } else { 0. };
        v.windows(2)
            .all(|w| (w[1] - w[0] - step).abs() < JOIN)
            .then_some(step)
    };
    if xs.len() >= 2
        && ys.len() >= 2
        && xs.len() * ys.len() == at.len()
        && let (Some(dx), Some(dy)) = (even(&xs), even(&ys))
    {
        let centre = [
            (xs[0] + xs[xs.len() - 1]) / 2.,
            (ys[0] + ys[ys.len() - 1]) / 2.,
        ]
        .map(tidy);
        let mut step = |d: f64, which: &str| {
            param(
                &mut sheet.params,
                &format!("{n}_{which}_step"),
                d,
                &format!("{l} {which} spacing"),
            );
            format!("{n}_{which}_step")
        };
        let (sx, sy) = (step(dx, "across"), step(dy, "up"));
        let (dx_t, dy_t) = (tidy(dx), tidy(dy));
        let mut lattice = Vec::with_capacity(at.len());
        for ix in 0..xs.len() {
            let x = centre[0] + (ix as f64 - (xs.len() - 1) as f64 / 2.) * dx_t;
            for iy in 0..ys.len() {
                let y = centre[1] + (iy as f64 - (ys.len() - 1) as f64 / 2.) * dy_t;
                lattice.push([x, y]);
            }
        }
        let coords: Vec<P2> = at
            .iter()
            .map(|&p| {
                lattice
                    .iter()
                    .copied()
                    .min_by(|a, b| crate::flat::dist(p, *a).total_cmp(&crate::flat::dist(p, *b)))
                    .unwrap_or(p)
            })
            .collect();
        return (
            format!(
                "grid(center: {}, count: [{}, {}], step: [{sx}, {sy}])",
                point(centre),
                xs.len(),
                ys.len()
            ),
            coords,
        );
    }
    let k = at.len() as f64;
    let c = [0, 1].map(|i| at.iter().map(|p| p[i]).sum::<f64>() / k);
    let r = crate::flat::dist(c, at[0]);
    if at.len() > 2
        && at
            .iter()
            .all(|p| (crate::flat::dist(c, *p) - r).abs() < JOIN)
    {
        let mut turns: Vec<f64> = at
            .iter()
            .map(|p| {
                (p[1] - c[1])
                    .atan2(p[0] - c[0])
                    .to_degrees()
                    .rem_euclid(360.)
            })
            .map(|a| if a > 360. - 1e-4 { 0. } else { a })
            .collect();
        turns.sort_by(f64::total_cmp);
        let step = 360. / k;
        if turns.windows(2).all(|w| (w[1] - w[0] - step).abs() < 1e-3) {
            param(
                &mut sheet.params,
                &format!("{n}_ring_d"),
                2. * r,
                &format!("{l} ring diameter"),
            );
            let c_t = c.map(tidy);
            let r_t = tidy(2. * r) / 2.;
            let start_t = tidy(turns[0]);
            let ring_pts: Vec<P2> = (0..at.len())
                .map(|m| {
                    let ang = (start_t + m as f64 * step).to_radians();
                    [c_t[0] + r_t * ang.cos(), c_t[1] + r_t * ang.sin()]
                })
                .collect();
            let coords: Vec<P2> = at
                .iter()
                .map(|&p| {
                    ring_pts
                        .iter()
                        .copied()
                        .min_by(|a, b| {
                            crate::flat::dist(p, *a).total_cmp(&crate::flat::dist(p, *b))
                        })
                        .unwrap_or(p)
                })
                .collect();
            return (
                format!(
                    "ring(center: {}, d: {n}_ring_d, count: {}, start: {} deg)",
                    point(c_t),
                    at.len(),
                    number(turns[0])
                ),
                coords,
            );
        }
    }
    let list: Vec<String> = at.iter().map(|p| point(*p)).collect();
    (format!("[{}]", list.join(", ")), at)
}
