//! Outlines as named shapes or paths.

use super::*;

pub fn label(n: &str) -> String {
    let words = n.replace('_', " ");
    let mut c = words.chars();
    c.next()
        .map(|f| f.to_uppercase().chain(c).collect())
        .unwrap_or_default()
}

pub(super) fn point(p: P2) -> String {
    format!("[{}, {}]", number(p[0]), number(p[1]))
}

pub(super) fn point_fine(p: P2) -> String {
    format!("[{}, {}]", number_fine(p[0]), number_fine(p[1]))
}

fn centred(c: P2, fine: bool) -> String {
    let c = c.map(if fine { round10 } else { tidy });
    if c == [0., 0.] {
        String::new()
    } else {
        format!(", center: {}", if fine { point_fine(c) } else { point(c) })
    }
}

pub fn shape(sheet: &mut Sheet, s: &Prism, n: &str) -> String {
    shape_and_geometry(sheet, s, n, false).0
}

/// Analytic representation of an emitted `ellipse(...)` (possibly rotated and translated).
#[derive(Clone, Copy)]
pub(super) struct EmittedEllipse {
    pub(super) centre: P2,
    pub(super) rx: f64,
    pub(super) ry: f64,
    pub(super) st: f64,
    pub(super) ct: f64,
}

impl EmittedEllipse {
    pub(super) fn eval(&self, th: f64) -> P2 {
        let (s, c) = th.sin_cos();
        let lx = self.rx * c;
        let ly = self.ry * s;
        [
            self.centre[0] + lx * self.ct - ly * self.st,
            self.centre[1] + lx * self.st + ly * self.ct,
        ]
    }

    /// Closest point on the ellipse to `p`, returning `(distance, point, eccentric_angle)`.
    pub(super) fn project(&self, p: P2) -> Option<(f64, P2, f64)> {
        if self.rx <= 1e-12 || self.ry <= 1e-12 {
            return None;
        }
        let dx = p[0] - self.centre[0];
        let dy = p[1] - self.centre[1];
        let lx = dx * self.ct + dy * self.st;
        let ly = -dx * self.st + dy * self.ct;
        let mut th = (ly / self.ry).atan2(lx / self.rx);
        let diff = self.ry * self.ry - self.rx * self.rx;
        for _ in 0..8 {
            let (s, c) = th.sin_cos();
            let g = diff * s * c + lx * self.rx * s - ly * self.ry * c;
            let h = diff * (c * c - s * s) + lx * self.rx * c + ly * self.ry * s;
            if h <= 1e-12 {
                break;
            }
            let delta = (g / h).clamp(-0.5, 0.5);
            th -= delta;
            if delta.abs() < 1e-13 {
                break;
            }
        }
        let pt = self.eval(th);
        Some((crate::flat::dist(p, pt), pt, th))
    }
}

/// The exact 2D boundary written into a sketch after parameter and coordinate rounding.
#[derive(Default)]
pub(super) struct EmittedOutline {
    pub(super) pieces: Vec<Piece>,
    /// Interior interpolation knots of emitted `spline([...])` curves.
    pub(super) spline_knots: Vec<P2>,
    /// Analytic ellipses emitted as `ellipse(...)` (possibly turned/moved).
    pub(super) ellipses: Vec<EmittedEllipse>,
}

/// The sides of an outline as they are when read back from what is written for it.
pub(crate) fn written(axis: Axis, outline: &Loop) -> Vec<Piece> {
    let mut sheet = Sheet::default();
    let named = outline.named();
    loop_shape_and_geometry(&mut sheet, axis, outline, named, "", true)
        .1
        .pieces
}

pub(super) fn shape_and_geometry(
    sheet: &mut Sheet,
    s: &Prism,
    n: &str,
    need_geom: bool,
) -> (String, EmittedOutline) {
    let (mut shape, mut geom) =
        loop_shape_and_geometry(sheet, s.axis, &s.outline, s.named, n, need_geom);
    for (vi, v) in s.voids.iter().enumerate() {
        let vn = if s.voids.len() == 1 {
            format!("{n}_inner")
        } else {
            format!("{n}_inner_{}", vi + 1)
        };
        let (v_shape, v_geom) =
            loop_shape_and_geometry(sheet, s.axis, v, v.named(), &vn, need_geom);
        shape.push_str(" - ");
        if has_top_level_binop(&v_shape) {
            shape.push('(');
            shape.push_str(&v_shape);
            shape.push(')');
        } else {
            shape.push_str(&v_shape);
        }
        if need_geom {
            geom.pieces.extend(v_geom.pieces);
            geom.spline_knots.extend(v_geom.spline_knots);
            geom.ellipses.extend(v_geom.ellipses);
        }
    }
    (shape, geom)
}

pub(super) fn loop_shape_and_geometry(
    sheet: &mut Sheet,
    axis: Axis,
    outline: &Loop,
    named: Option<Named>,
    n: &str,
    need_geom: bool,
) -> (String, EmittedOutline) {
    let [u, v] = across(axis).map(|i| LETTERS[i]);
    let l = label(n);
    let fine = sheet.fine;
    // An angle can't be written closely enough to share a side with something else.
    let straight = |n: &Named| match n {
        Named::Circle { .. } => true,
        Named::Rect { turn, .. } => turn.abs() < 1e-6,
        _ => false,
    };
    let named = named.filter(|n| !fine || straight(n));
    let tidy: fn(f64) -> f64 = if fine { round10 } else { tidy };
    let param: Param = if fine { param_fine } else { param };
    let p = &mut sheet.params;
    match named {
        Some(Named::Circle { centre, diameter }) => {
            param(p, &format!("{n}_d"), diameter, &format!("{l} diameter"));
            let text = format!("circle(d: {n}_d{})", centred(centre, fine));
            let geom = if need_geom {
                let c = centre.map(tidy);
                let r = (tidy(diameter) / 2.).max(0.);
                let start = [c[0] + r, c[1]];
                EmittedOutline {
                    pieces: vec![Piece {
                        start,
                        end: start,
                        bow: Some(Bow {
                            centre: c,
                            ccw: true,
                        }),
                        curve: 0,
                    }],
                    spline_knots: Vec::new(),
                    ellipses: Vec::new(),
                }
            } else {
                EmittedOutline::default()
            };
            (text, geom)
        }
        Some(Named::Rect {
            centre,
            width,
            height,
            corner,
            turn,
        }) => {
            let (w_name, h_name, turn_str) = if turn.abs() < 1e-6 {
                let wn = format!("{n}_{u}");
                let hn = format!("{n}_{v}");
                param(p, &wn, width, &format!("{l} size along {u}"));
                param(p, &hn, height, &format!("{l} size along {v}"));
                (wn, hn, String::new())
            } else {
                let wn = format!("{n}_width");
                let hn = format!("{n}_height");
                let tn = format!("{n}_turn");
                param(p, &wn, width, &format!("{l} width"));
                param(p, &hn, height, &format!("{l} height"));
                angle(p, &tn, turn, &format!("{l} angle"));
                (wn, hn, format!(", turn: {tn}"))
            };
            let mut c_str = String::new();
            let corner_t = tidy(corner).max(0.);
            if corner_t > 0. {
                param(
                    p,
                    &format!("{n}_corner"),
                    corner,
                    &format!("{l} corner radius"),
                );
                c_str = format!(", corner: {n}_corner");
            }
            let text = format!(
                "rect({w_name}, {h_name}{}{turn_str}{c_str})",
                centred(centre, fine)
            );
            let geom = if need_geom {
                let c = centre.map(tidy);
                let w = tidy(width).max(0.);
                let h = tidy(height).max(0.);
                let t = if turn.abs() < 1e-6 { 0. } else { tidy(turn) };
                EmittedOutline {
                    pieces: crate::flat::rect_loop(c, w, h, corner_t, t).pieces,
                    spline_knots: Vec::new(),
                    ellipses: Vec::new(),
                }
            } else {
                EmittedOutline::default()
            };
            (text, geom)
        }
        Some(Named::Ngon {
            sides,
            across,
            centre,
            turn,
            corner,
        }) => {
            param(
                p,
                &format!("{n}_across"),
                across,
                &format!("{l} across flats"),
            );
            let mut turn_str = String::new();
            if turn.abs() >= 1e-6 {
                angle(p, &format!("{n}_turn"), turn, &format!("{l} angle"));
                turn_str = format!(", turn: {n}_turn");
            }
            let mut c_str = String::new();
            let corner_t = tidy(corner).max(0.);
            if corner_t > 0. {
                param(
                    p,
                    &format!("{n}_corner"),
                    corner,
                    &format!("{l} corner radius"),
                );
                c_str = format!(", corner: {n}_corner");
            }
            let text = format!(
                "ngon({sides}, across: {n}_across{}{turn_str}{c_str})",
                centred(centre, fine)
            );
            let geom = if need_geom {
                let c = centre.map(tidy);
                let a = tidy(across).max(0.);
                let t = if turn.abs() < 1e-6 { 0. } else { tidy(turn) };
                EmittedOutline {
                    pieces: crate::flat::ngon_loop(sides, a, c, t, corner_t).pieces,
                    spline_knots: Vec::new(),
                    ellipses: Vec::new(),
                }
            } else {
                EmittedOutline::default()
            };
            (text, geom)
        }
        Some(Named::Slot { from, to, width }) => {
            param(p, &format!("{n}_width"), width, &format!("{l} width"));
            let text = format!(
                "slot(from: {}, to: {}, width: {n}_width)",
                point(from),
                point(to)
            );
            let geom = if need_geom {
                let a = from.map(tidy);
                let b = to.map(tidy);
                let r = (tidy(width) / 2.).max(0.);
                let d = [b[0] - a[0], b[1] - a[1]];
                let len = d[0].hypot(d[1]);
                let pieces = if len > 1e-12 {
                    let normal = [-d[1] / len * r, d[0] / len * r];
                    let a_pos = [a[0] + normal[0], a[1] + normal[1]];
                    let b_pos = [b[0] + normal[0], b[1] + normal[1]];
                    let b_neg = [b[0] - normal[0], b[1] - normal[1]];
                    let a_neg = [a[0] - normal[0], a[1] - normal[1]];
                    vec![
                        Piece::line(a_neg, b_neg),
                        Piece {
                            start: b_neg,
                            end: b_pos,
                            bow: Some(Bow {
                                centre: b,
                                ccw: true,
                            }),
                            curve: 0,
                        },
                        Piece::line(b_pos, a_pos),
                        Piece {
                            start: a_pos,
                            end: a_neg,
                            bow: Some(Bow {
                                centre: a,
                                ccw: true,
                            }),
                            curve: 0,
                        },
                    ]
                } else {
                    let start = [a[0] + r, a[1]];
                    vec![Piece {
                        start,
                        end: start,
                        bow: Some(Bow {
                            centre: a,
                            ccw: true,
                        }),
                        curve: 0,
                    }]
                };
                EmittedOutline {
                    pieces,
                    spline_knots: Vec::new(),
                    ellipses: Vec::new(),
                }
            } else {
                EmittedOutline::default()
            };
            (text, geom)
        }
        Some(Named::Ellipse {
            centre,
            width,
            height,
            turn,
        }) => {
            let text = if turn.abs() < 1e-6 {
                param(
                    p,
                    &format!("{n}_{u}"),
                    width,
                    &format!("{l} size along {u}"),
                );
                param(
                    p,
                    &format!("{n}_{v}"),
                    height,
                    &format!("{l} size along {v}"),
                );
                format!("ellipse({n}_{u}, {n}_{v}{})", centred(centre, fine))
            } else {
                param(p, &format!("{n}_major"), width, &format!("{l} major axis"));
                param(p, &format!("{n}_minor"), height, &format!("{l} minor axis"));
                angle(p, &format!("{n}_turn"), turn, &format!("{l} angle"));
                let turned = format!("turn(ellipse({n}_major, {n}_minor), {n}_turn)");
                let c = centre.map(tidy);
                if c == [0., 0.] {
                    turned
                } else {
                    format!("move({turned}, by: {})", point(centre))
                }
            };
            let geom = if need_geom {
                let c = centre.map(tidy);
                let rx = (tidy(width) / 2.).max(0.);
                let ry = (tidy(height) / 2.).max(0.);
                let (st, ct) = if turn.abs() < 1e-6 {
                    (0., 1.)
                } else {
                    tidy(turn).to_radians().sin_cos()
                };
                EmittedOutline {
                    pieces: Vec::new(),
                    spline_knots: Vec::new(),
                    ellipses: vec![EmittedEllipse {
                        centre: c,
                        rx,
                        ry,
                        st,
                        ct,
                    }],
                }
            } else {
                EmittedOutline::default()
            };
            (text, geom)
        }
        None => {
            if let Some(rad) = outline.radial().filter(|_| !fine) {
                return emit_radial(sheet, &rad, n, need_geom);
            }
            let ccw: Vec<Piece> = if outline.area() < 0. {
                outline.pieces.iter().rev().map(|p| p.reversed()).collect()
            } else {
                outline.pieces.clone()
            };
            if ccw.iter().all(|q| q.bow.is_none() && q.curve == 0) {
                let corner = |q: &Piece| {
                    if fine {
                        point_fine(q.start)
                    } else {
                        point(q.start)
                    }
                };
                let corners: Vec<String> = ccw.iter().map(corner).collect();
                let text = format_point_list("polygon", &corners);
                let geom = if need_geom {
                    let verts: Vec<P2> = ccw.iter().map(|q| q.start.map(tidy)).collect();
                    let count = verts.len();
                    let pieces = (0..count)
                        .map(|i| Piece::line(verts[i], verts[(i + 1) % count]))
                        .collect();
                    EmittedOutline {
                        pieces,
                        spline_knots: Vec::new(),
                        ellipses: Vec::new(),
                    }
                } else {
                    EmittedOutline::default()
                };
                (text, geom)
            } else {
                path_and_geometry(&ccw, fine)
            }
        }
    }
}

pub fn path(pieces: &[Piece]) -> String {
    path_and_geometry(pieces, false).0
}

/// Whether `expr` contains a top-level (parenthesis/bracket depth 0) `" + "` or `" - "` operator.
fn has_top_level_binop(expr: &str) -> bool {
    let bytes = expr.as_bytes();
    let mut depth = 0i32;
    for i in 0..bytes.len() {
        match bytes[i] {
            b'(' | b'[' => depth += 1,
            b')' | b']' => depth -= 1,
            b'+' | b'-'
                if depth == 0
                    && i > 0
                    && i + 1 < bytes.len()
                    && bytes[i - 1] == b' '
                    && bytes[i + 1] == b' ' =>
            {
                return true;
            }
            _ => {}
        }
    }
    false
}

fn emit_radial(
    sheet: &mut Sheet,
    rad: &crate::flat::Radial,
    n: &str,
    need_geom: bool,
) -> (String, EmittedOutline) {
    let l = label(n);
    let p = &mut sheet.params;
    param(p, &format!("{n}_d"), rad.diameter, &format!("{l} diameter"));
    let feat = match rad.feature {
        crate::flat::RadialFeature::Rect { len, width, offset } => {
            let kind = if rad.adds { "fin" } else { "notch" };
            param(
                p,
                &format!("{n}_{kind}_len"),
                len,
                &format!("{l} {kind} length"),
            );
            param(
                p,
                &format!("{n}_{kind}_w"),
                width,
                &format!("{l} {kind} width"),
            );
            format!(
                "rect({n}_{kind}_len, {n}_{kind}_w, center: [{}, 0])",
                number(offset)
            )
        }
        crate::flat::RadialFeature::Circle { diameter, offset } => {
            let kind = if rad.adds { "lobe" } else { "scallop" };
            param(
                p,
                &format!("{n}_{kind}_d"),
                diameter,
                &format!("{l} {kind} diameter"),
            );
            format!("circle(d: {n}_{kind}_d, center: [{}, 0])", number(offset))
        }
    };
    let turn_t = if rad.turn.abs() < 1e-6 {
        0.
    } else {
        tidy(rad.turn)
    };
    let base_feat = if turn_t > 0. {
        angle(p, &format!("{n}_turn"), rad.turn, &format!("{l} angle"));
        format!("turn({feat}, {n}_turn)")
    } else {
        feat
    };
    let op = if rad.adds { "+" } else { "-" };
    let expr = format!(
        "circle(d: {n}_d) {op} spin({base_feat}, count: {})",
        rad.count
    );
    let emit_c = rad.centre.map(tidy);
    let text = if emit_c == [0., 0.] {
        expr
    } else {
        format!("move({expr}, by: {})", point(emit_c))
    };
    let geom = if need_geom {
        EmittedOutline {
            pieces: crate::flat::radial_loop(&rad.tidied()).pieces,
            spline_knots: Vec::new(),
            ellipses: Vec::new(),
        }
    } else {
        EmittedOutline::default()
    };
    (text, geom)
}

/// `fine` is for points that must be written as closely as they can.
pub(super) fn path_and_geometry(pieces: &[Piece], fine: bool) -> (String, EmittedOutline) {
    let n = pieces.len();
    if n == 0 {
        return ("spline([])".to_string(), EmittedOutline::default());
    }
    let starts =
        |i: usize| pieces[i].curve == 0 || pieces[i].curve != pieces[(i + n - 1) % n].curve;
    let nodes = |run: &[Piece]| {
        let ends = run.iter().map(|p| p.end);
        std::iter::once(run[0].start)
            .chain(ends)
            .collect::<Vec<P2>>()
    };
    let through = |points: &[P2], closed| fitted(points, closed).unwrap_or_else(|| points.to_vec());
    let Some(first) = (0..n).find(|i| starts(*i)) else {
        let knots: Vec<P2> = through(&nodes(pieces), true)
            .into_iter()
            .map(|p| p.map(tidy))
            .collect();
        let all: Vec<String> = knots.iter().map(|p| point(*p)).collect();
        // Exclude knots[0], which is the closed-wire seam where a vertical seam edge meets the rim.
        let spline_knots = if knots.len() > 1 {
            knots[1..].to_vec()
        } else {
            knots
        };
        return (
            format_point_list("spline", &all),
            EmittedOutline {
                pieces: Vec::new(),
                spline_knots,
                ellipses: Vec::new(),
            },
        );
    };
    let mut pieces = pieces.to_vec();
    pieces.rotate_left(first);
    // Unify each step's end with the next step's start so arc start/end radii see the
    // exact same coordinates that Partdown parses from the path.
    let verts: Vec<P2> = pieces.iter().map(|p| p.start).collect();
    for i in 0..n {
        pieces[i].end = verts[(i + 1) % n];
    }
    let rounded = |p: P2, f: bool| if f { p.map(round10) } else { p.map(tidy) };
    let err = |a: P2, b: P2, c: P2| (crate::flat::dist(a, c) - crate::flat::dist(b, c)).abs();
    // Use 1e-9 (below PartUp's 1e-8 path-closing threshold). If any arc in the path needs
    // fine coordinates, upgrade every vertex and arc center in the path uniformly so tangent
    // lines do not tilt into adjacent arcs and neighboring tangent arcs stay consistent.
    let uneven = |(i, q): (usize, &Piece)| {
        let Some(b) = q.bow else { return false };
        let j = (i + 1) % n;
        err(
            rounded(verts[i], false),
            rounded(verts[j], false),
            rounded(b.centre, false),
        ) > 1e-9
    };
    let fine = fine || pieces.iter().enumerate().any(uneven);
    if fine {
        for (i, q) in pieces.iter_mut().enumerate() {
            let Some(b) = &mut q.bow else { continue };
            let j = (i + 1) % n;
            let a = rounded(verts[i], true);
            let end = rounded(verts[j], true);
            if err(a, end, rounded(b.centre, true)) > 1e-9 {
                b.centre = snap_arc_centre(a, end, b.centre);
            }
        }
    }
    let fmt = |p: P2, f: bool| if f { point_fine(p) } else { point(p) };
    let start = fmt(verts[0], fine);
    let mut steps = Vec::new();
    let mut emitted_pieces = Vec::new();
    let mut spline_knots = Vec::new();
    let mut idx = 0;
    while idx < n {
        if pieces[idx].curve != 0 {
            let id = pieces[idx].curve;
            let end_idx = (idx + 1..n).find(|&k| pieces[k].curve != id).unwrap_or(n);
            let rest = through(&nodes(&pieces[idx..end_idx]), false)
                .into_iter()
                .skip(1);
            let pts: Vec<P2> = rest.collect();
            // Interior spline knots lie strictly inside the run (away from sharp corners).
            for p in pts.iter().take(pts.len().saturating_sub(1)) {
                spline_knots.push(p.map(tidy));
            }
            let formatted: Vec<String> = pts
                .iter()
                .enumerate()
                .map(|(k, p)| fmt(*p, k + 1 == pts.len() && fine))
                .collect();
            steps.push(format!("spline([{}])", formatted.join(", ")));
            idx = end_idx;
        } else {
            let q = pieces[idx];
            let next = (idx + 1) % n;
            let a = rounded(verts[idx], fine);
            let b_pt = rounded(verts[next], fine);
            emitted_pieces.push(Piece {
                start: a,
                end: b_pt,
                bow: q.bow.map(|b| Bow {
                    centre: rounded(b.centre, fine),
                    ccw: b.ccw,
                }),
                curve: 0,
            });
            steps.push(match q.bow {
                None => format!("line({})", fmt(verts[next], fine)),
                Some(b) => format!(
                    "arc({}, center: {}, way: {})",
                    fmt(verts[next], fine),
                    fmt(b.centre, fine),
                    if b.ccw { "ccw" } else { "cw" }
                ),
            });
            idx += 1;
        }
    }
    (
        format_path(&start, &steps),
        EmittedOutline {
            pieces: emitted_pieces,
            spline_knots,
            ellipses: Vec::new(),
        },
    )
}

/// A path whose points are written in some other way.
pub fn path_with(pieces: &[Piece], point: &mut dyn FnMut(P2) -> String) -> String {
    // Each curve's lines are written as one spline, so start where one begins.
    let n = pieces.len();
    let starts =
        |i: usize| pieces[i].curve == 0 || pieces[i].curve != pieces[(i + n - 1) % n].curve;
    let nodes = |run: &[Piece]| {
        let ends = run.iter().map(|p| p.end);
        std::iter::once(run[0].start)
            .chain(ends)
            .collect::<Vec<P2>>()
    };
    // The whole curve could be written, so a run of it can too.
    let through = |points: &[P2], closed| fitted(points, closed).unwrap_or_else(|| points.to_vec());
    let Some(first) = (0..n).find(|i| starts(*i)) else {
        let all: Vec<String> = through(&nodes(pieces), true)
            .into_iter()
            .map(point)
            .collect();
        return format_point_list("spline", &all);
    };
    let mut pieces = pieces.to_vec();
    pieces.rotate_left(first);
    let start = point(pieces[0].start);
    let steps: Vec<String> = pieces
        .chunk_by(|a, b| a.curve != 0 && a.curve == b.curve)
        .map(|run| {
            if run[0].curve != 0 {
                let rest = through(&nodes(run), false).into_iter().skip(1);
                return format!(
                    "spline([{}])",
                    rest.map(&mut *point).collect::<Vec<_>>().join(", ")
                );
            }
            let q = run[0];
            match q.bow {
                None => format!("line({})", point(q.end)),
                Some(b) => format!(
                    "arc({}, center: {}, way: {})",
                    point(q.end),
                    point(b.centre),
                    if b.ccw { "ccw" } else { "cw" }
                ),
            }
        })
        .collect();
    format_path(&start, &steps)
}

/// Write a `sketch` statement, switching to a multi-line block when its shape wraps.
pub(crate) fn write_sketch(body: &mut String, name: &str, on: &str, shape: &str) {
    if shape.contains('\n') {
        let _ = writeln!(
            body,
            "  sketch {name} on {on} {{\n    outline = {shape}\n  }}"
        );
    } else {
        let _ = writeln!(body, "  sketch {name} on {on} {{ outline = {shape} }}");
    }
}

/// Format a `path(start, step1, ...)` call, wrapping long paths with 5+ steps onto indented lines.
pub(super) fn format_path(start: &str, steps: &[String]) -> String {
    let single = format!("path({start}, {})", steps.join(", "));
    if steps.len() < 5 || single.len() <= 100 {
        return single;
    }
    let mut out = format!("path(\n      {start}");
    for step in steps {
        out.push_str(",\n      ");
        out.push_str(step);
    }
    out.push_str("\n    )");
    out
}

/// Format a `polygon([...])` or `spline([...])` call, wrapping long lists of 6+ points 4 per line.
pub(super) fn format_point_list(kind: &str, points: &[String]) -> String {
    let single = format!("{kind}([{}])", points.join(", "));
    if points.len() < 6 || single.len() <= 100 {
        return single;
    }
    let mut out = format!("{kind}([\n");
    for (ci, chunk) in points.chunks(4).enumerate() {
        if ci > 0 {
            out.push_str(",\n");
        }
        out.push_str("      ");
        out.push_str(&chunk.join(", "));
    }
    out.push_str("\n    ])");
    out
}
