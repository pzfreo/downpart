//! A plan of extrudes, cuts, holes and edges, written as Partdown.

mod bodies;
mod edges;
mod holes;
mod patterns;
mod shapes;
#[cfg(test)]
mod tests;

pub use bodies::*;
use edges::*;
use holes::*;
use patterns::*;
pub use shapes::*;

use crate::block::{Block, Edges, Holes, Mouth, Prism, Run, facing, on_face, square_to};
use crate::boxed::Trim;
use crate::curve::fitted;
use crate::draft::Drafted;
use crate::emit::{angle, number, number_fine, param, param_fine, round10, snap_arc_centre};
use crate::emit_sheet;
use crate::flat::{Bow, Loop, Named, Piece};
use crate::plan::{Axis, tidy};
use crate::profile::{JOIN, P2};
use crate::recognised::V3;
use crate::solid::{across, along};
use crate::turned::Turned;
use quiddity::kernel::geom::{dot, scale, sub};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;

pub const LETTERS: [&str; 3] = ["x", "y", "z"];

/// Writes a length: where to, its name, the length and its label.
type Param = fn(&mut String, &str, f64, &str);

/// Lines for the params and lines for the features, which are written in that order.
#[derive(Default)]
pub struct Sheet {
    pub params: String,
    pub body: String,
    /// The name of each height along each axis that something ends at.
    pub heights: Vec<(Axis, f64, String)>,
    /// The thickness of folded sheet, which has a param of its own.
    pub thickness: Option<f64>,
    /// Whether outlines share slopes and arcs, so that a point off by 1e-6 would show.
    pub fine: bool,
}

impl Sheet {
    fn height(&self, axis: Axis, t: f64) -> Option<String> {
        self.heights
            .iter()
            .find(|(a, h, _)| *a == axis && (h - t).abs() < JOIN)
            .map(|(_, _, n)| n.clone())
    }

    fn name_height(&mut self, axis: Axis, t: f64, name: &str, formula: &str) {
        let _ = writeln!(self.body, "  let {name} = {formula}");
        self.heights.push((axis, t, name.to_string()));
    }

    pub fn height_or_number(&self, axis: Axis, t: f64) -> String {
        self.height(axis, t).unwrap_or_else(|| self.number(t))
    }

    fn number(&self, v: f64) -> String {
        if self.fine { number_fine(v) } else { number(v) }
    }
}

pub fn block(out: &mut String, b: &Block) {
    let mut sheet = Sheet {
        fine: b.flush,
        ..Sheet::default()
    };
    let all_edges = || b.edges.iter().chain(&b.cut_edges);
    let edge_names = numbered(all_edges().map(|e| match (e.round, e.convex) {
        (true, true) => "rounds",
        (true, false) => "corner_rounds",
        (false, true) => "chamfers",
        (false, false) => "corner_chamfers",
    }));
    // Prisms referenced directly by an edge rim (`rim_of`), an asymmetric chamfer's `along:`
    // face (`capped`), the first solid (`base`), hollow prisms (`!voids.is_empty()`), and
    // sheet bends are never folded into patterns.
    let mut protected: BTreeSet<usize> = BTreeSet::new();
    if !b.solids.is_empty() {
        protected.insert(0);
    }
    for e in all_edges() {
        let asym_chamfer = !e.round && (e.along - e.across).abs() >= JOIN;
        for r in &e.runs {
            if let Some(idx) = r.rim_of {
                protected.insert(idx);
            } else if asym_chamfer {
                protected.extend(capped(b, r));
            }
        }
    }
    for (idx, s) in b.solids.iter().chain(&b.cuts).enumerate() {
        if !s.voids.is_empty() || s.is_bend() {
            protected.insert(idx);
        }
    }

    let cut_groups = plan_prism_groups(b, &b.cuts, b.solids.len(), &protected);

    // Try folded-sheet emission first (which never mutates `sheet` when it returns `false`).
    // Name `b.solids` and `cut_groups` in a single `numbered(...)` pass so `emit_sheet::sheet`
    // and `cut_groups` never collide when `b.cuts` contains additive prisms.
    let mut drawn = Vec::new();
    let sheet_solid_groups: Vec<PrismGroup> = (0..b.solids.len())
        .map(|i| PrismGroup {
            members: vec![i],
            kind: PatternKind::Single,
        })
        .collect();
    let sheet_all_gnames = numbered(
        sheet_solid_groups
            .iter()
            .map(|g| group_word(b, &b.solids, g, true))
            .chain(cut_groups.iter().map(|g| group_word(b, &b.cuts, g, false))),
    );
    let (sheet_solid_names, sheet_cut_gnames) = sheet_all_gnames.split_at(b.solids.len());
    let sheet_emitted = emit_sheet::sheet(&mut sheet, b, sheet_solid_names, &mut drawn);

    let solid_groups = if sheet_emitted {
        sheet_solid_groups
    } else {
        plan_prism_groups(b, &b.solids, 0, &protected)
    };

    let (names, solid_group_names, cut_group_names) = if sheet_emitted {
        let mut names = vec![String::new(); b.solids.len() + b.cuts.len()];
        for (i, n) in sheet_solid_names.iter().enumerate() {
            names[i] = n.clone();
        }
        for (g, gname) in cut_groups.iter().zip(sheet_cut_gnames) {
            for &m in &g.members {
                names[b.solids.len() + m] = gname.clone();
            }
        }
        (names, Vec::new(), sheet_cut_gnames.to_vec())
    } else {
        let mut words: Vec<&str> = Vec::with_capacity(solid_groups.len() + cut_groups.len());
        for g in &solid_groups {
            words.push(group_word(b, &b.solids, g, true));
        }
        for g in &cut_groups {
            words.push(group_word(b, &b.cuts, g, false));
        }
        let all_gnames = numbered(words.into_iter());
        let (sg, cg) = all_gnames.split_at(solid_groups.len());
        let mut names = vec![String::new(); b.solids.len() + b.cuts.len()];
        for (g, gname) in solid_groups.iter().zip(sg) {
            for &m in &g.members {
                names[m] = gname.clone();
            }
        }
        for (g, gname) in cut_groups.iter().zip(cg) {
            for &m in &g.members {
                names[b.solids.len() + m] = gname.clone();
            }
        }
        (names, sg.to_vec(), cg.to_vec())
    };

    // Edges come before the cuts that interrupt them.
    let need_geom = all_edges().any(|e| e.round || e.runs.iter().any(|r| r.rim_of.is_none()));
    let mut emitted_prisms: Vec<(&Prism, EmittedOutline)> = Vec::new();
    drafted(&mut sheet, b, true);
    if !sheet_emitted {
        for (g, n) in solid_groups.iter().zip(&solid_group_names) {
            emit_prism_group(
                &mut sheet,
                b,
                &b.solids,
                g,
                n,
                need_geom,
                &mut emitted_prisms,
            );
        }
        lofts(&mut sheet, b);
        tubes(&mut sheet, b);
        mouldings(&mut sheet, b);
        slanted(&mut sheet, b);
    }
    drafted(&mut sheet, b, false);
    shaped(&mut sheet, b);
    turned(&mut sheet, &b.crowns, true, "crown", true);
    let (own, cut) = edge_names.split_at(b.edges.len());
    for (e, n) in b.edges.iter().zip(own) {
        edges(&mut sheet, b, e, n, &names, &emitted_prisms);
    }
    // A round can't go on under a knob that is there already.
    turned(&mut sheet, &b.turned, true, "knob", false);
    skews(&mut sheet, b);
    let need_cut_geom = b
        .cut_edges
        .iter()
        .any(|e| e.round || e.runs.iter().any(|r| r.rim_of.is_none()));
    for (g, n) in cut_groups.iter().zip(&cut_group_names) {
        emit_prism_group(
            &mut sheet,
            b,
            &b.cuts,
            g,
            n,
            need_cut_geom,
            &mut emitted_prisms,
        );
    }
    for (e, n) in b.cut_edges.iter().zip(cut) {
        edges(&mut sheet, b, e, n, &names, &emitted_prisms);
    }
    turned(&mut sheet, &b.turned, false, "hollow", false);
    tapered(&mut sheet, b);
    let mut grouped: BTreeSet<usize> = BTreeSet::new();
    for g in &solid_groups {
        if g.members.len() > 1 {
            grouped.extend(g.members.iter().copied());
        }
    }
    for g in &cut_groups {
        if g.members.len() > 1 {
            grouped.extend(g.members.iter().map(|&m| b.solids.len() + m));
        }
    }
    // Some are in a leaning panel's own sketch by now.
    // Holes whose mouth points to a prism folded into a multi-body `repeat`/`spin` group
    // cannot use `{name}.end` / `{name}.floor` (which has multiple face fragments and fails
    // PartUp with `ambiguous face`), so lower their mouth to an explicit plane frame
    // (`Mouth::Open`) and merge identical coplanar lowered holes into a single pattern.
    let mut left: Vec<(Holes, bool)> = Vec::new();
    for (i, h) in b.holes.iter().enumerate() {
        if drawn.contains(&i) {
            continue;
        }
        let mut h = h.clone();
        let lowered = match h.mouth {
            Mouth::End { of, .. } | Mouth::Floor { of } if grouped.contains(&of) => {
                h.mouth = Mouth::Open;
                true
            }
            _ => false,
        };
        if h.mouth == Mouth::Open
            && !h.at.is_empty()
            && let Some((twin, twin_lowered)) = left.iter_mut().find(|(o, o_lowered)| {
                (lowered || *o_lowered)
                    && o.mouth == Mouth::Open
                    && !o.at.is_empty()
                    && {
                        let d = sub(o.into, h.into);
                        dot(d, d) < 1e-18
                    }
                    && (dot(o.at[0], h.into) - dot(h.at[0], h.into)).abs() < JOIN
                    && o.diameter == h.diameter
                    && o.depth == h.depth
                    && o.counterbore == h.counterbore
                    && o.countersink == h.countersink
                    && o.point == h.point
            })
        {
            twin.at.extend(h.at);
            twin.at.sort_by(|a, b| {
                a[2].total_cmp(&b[2])
                    .then(a[1].total_cmp(&b[1]))
                    .then(a[0].total_cmp(&b[0]))
            });
            *twin_lowered |= lowered;
            continue;
        }
        left.push((h, lowered));
    }
    let hole_names = numbered(
        left.iter()
            .map(|(h, _)| if h.at.len() > 1 { "holes" } else { "hole" }),
    );
    for ((h, _), n) in left.iter().zip(&hole_names) {
        holes(&mut sheet, b, h, n, &names);
    }
    sloped(&mut sheet, b);
    let body = prune_unused_lets(&sheet.body);
    let sep = if !sheet.params.is_empty() && !body.is_empty() && !body.starts_with('\n') {
        "\n"
    } else {
        ""
    };
    let _ = write!(out, "\n{}{sep}{body}", sheet.params);
}

/// Remove unreferenced `let` bindings and inline single-use bare-number `let` bindings
/// (cleanly simplifying `xz(-name)` when negated inside a sketch plane).
fn prune_unused_lets(body: &str) -> String {
    fn is_ident(b: u8) -> bool {
        b.is_ascii_alphanumeric() || b == b'_'
    }
    /// Strict Partdown bare number: optional `-`, digits, optional `.digits` (no `NaN`/`inf`/`+`/`e`).
    fn is_bare_number(s: &str) -> bool {
        let rest = s.strip_prefix('-').unwrap_or(s);
        if rest.is_empty() {
            return false;
        }
        match rest.split_once('.') {
            Some((int, frac)) => {
                !int.is_empty()
                    && !frac.is_empty()
                    && int.bytes().all(|b| b.is_ascii_digit())
                    && frac.bytes().all(|b| b.is_ascii_digit())
            }
            None => rest.bytes().all(|b| b.is_ascii_digit()),
        }
    }
    /// Byte ranges of whole-identifier references to `name` in `line` (outside `//` comments,
    /// `"..."` strings with `\"` escapes, `.member` suffixes, and `arg:` parameter names).
    fn ident_uses(line: &str, name: &str) -> Vec<(usize, usize)> {
        let bytes = line.as_bytes();
        let nbytes = name.as_bytes();
        let mut out = Vec::new();
        let mut in_str = false;
        let mut i = 0;
        while i < bytes.len() {
            if in_str {
                if bytes[i] == b'\\' && i + 1 < bytes.len() {
                    i += 2;
                    continue;
                }
                if bytes[i] == b'"' {
                    in_str = false;
                }
                i += 1;
                continue;
            }
            if bytes[i] == b'"' {
                in_str = true;
                i += 1;
                continue;
            }
            if bytes[i] == b'/' && i + 1 < bytes.len() && bytes[i + 1] == b'/' {
                break;
            }
            if bytes[i..].starts_with(nbytes) {
                let before_ok = i == 0 || (!is_ident(bytes[i - 1]) && bytes[i - 1] != b'.');
                let end = i + nbytes.len();
                let after_ok = end == bytes.len() || (!is_ident(bytes[end]) && bytes[end] != b':');
                if before_ok && after_ok {
                    out.push((i, end));
                    i = end;
                    continue;
                }
            }
            i += 1;
        }
        out
    }
    fn parse_let(line: &str) -> Option<(&str, &str)> {
        let rest = line.strip_prefix("  let ")?;
        let (lhs, rhs) = rest.split_once(" = ")?;
        let name = lhs.trim();
        let rhs = rhs.trim();
        if !name.is_empty() && name.bytes().all(is_ident) {
            Some((name, rhs))
        } else {
            None
        }
    }

    let trailing_nl = body.ends_with('\n');
    let mut lines: Vec<String> = body.lines().map(String::from).collect();

    // Pass 1: iteratively drop `let` lines whose identifier is never referenced elsewhere.
    loop {
        let mut removed = false;
        let mut idx = 0;
        while idx < lines.len() {
            let Some((name, _)) = parse_let(&lines[idx]) else {
                idx += 1;
                continue;
            };
            let name = name.to_string();
            let used = lines
                .iter()
                .enumerate()
                .any(|(j, l)| j != idx && !ident_uses(l, &name).is_empty());
            if !used {
                lines.remove(idx);
                removed = true;
            } else {
                idx += 1;
            }
        }
        if !removed {
            break;
        }
    }

    // Pass 2: inline bare-number `let name = 79` bindings that are referenced exactly once
    // on a later non-`let` line (avoiding clutter for standalone feature start planes).
    let mut idx = 0;
    while idx < lines.len() {
        let Some((name, rhs)) = parse_let(&lines[idx]) else {
            idx += 1;
            continue;
        };
        if !is_bare_number(rhs) {
            idx += 1;
            continue;
        }
        let name = name.to_string();
        let rhs = rhs.to_string();
        let mut uses: Vec<(usize, usize, usize)> = Vec::new();
        for (j, l) in lines.iter().enumerate() {
            if j == idx {
                continue;
            }
            for (s, e) in ident_uses(l, &name) {
                uses.push((j, s, e));
            }
        }
        if let [(use_line, start, end)] = uses[..]
            && use_line > idx
            && parse_let(&lines[use_line]).is_none()
        {
            let target = &lines[use_line];
            let bytes = target.as_bytes();
            let negated_in_parens =
                start >= 2 && bytes[start - 1] == b'-' && bytes[start - 2] == b'(';
            let prev_non_ws = target[..start]
                .bytes()
                .rev()
                .find(|b| !b.is_ascii_whitespace());
            let adjacent_sign = matches!(prev_non_ws, Some(b'-' | b'+'));
            if negated_in_parens {
                let replacement = if rhs.parse::<f64>().is_ok_and(|v| v == 0.0) {
                    "0".to_string()
                } else if let Some(pos) = rhs.strip_prefix('-') {
                    pos.to_string()
                } else {
                    format!("-{rhs}")
                };
                let mut updated = String::with_capacity(target.len());
                updated.push_str(&target[..start - 1]);
                updated.push_str(&replacement);
                updated.push_str(&target[end..]);
                lines[use_line] = updated;
                lines.remove(idx);
                continue;
            } else if !(bytes.get(start.wrapping_sub(1)) == Some(&b'-')
                || (rhs.starts_with('-') && adjacent_sign))
            {
                let mut updated = String::with_capacity(target.len());
                updated.push_str(&target[..start]);
                updated.push_str(&rhs);
                updated.push_str(&target[end..]);
                lines[use_line] = updated;
                lines.remove(idx);
                continue;
            }
        }
        idx += 1;
    }

    let mut out = lines.join("\n");
    if trailing_nl {
        out.push('\n');
    }
    out
}

/// The flats that trim the finished part at an angle.
fn sloped(sheet: &mut Sheet, b: &Block) {
    let flats = || b.trims.iter().filter(|t| matches!(t, Trim::Flat { .. }));
    let names = numbered(flats().map(|_| "slope"));
    for (t, n) in flats().zip(&names) {
        let Trim::Flat {
            origin,
            out,
            x,
            half,
            depth,
        } = t
        else {
            continue;
        };
        // All its digits, or the flat would miss an edge that it should run through.
        let exact = |p: V3| p.map(|v| format!("{}", v + 0.)).join(", ");
        let _ = writeln!(
            sheet.body,
            "\n  // A flat at an angle to the rest, which takes off all that is beyond it.\n  \
             frame {n}_flat = place(origin: [{}], z: [{}], x: [{}])\n  \
             sketch {n}_plan on {n}_flat {{ outline = rect({}, {}) }}\n  \
             {n} = cut({n}_plan, depth: {})",
            exact(*origin),
            exact(scale(*out, -1.)),
            exact(*x),
            number(2. * half[0]),
            number(2. * half[1]),
            number(*depth),
        );
    }
}

/// The box's own rounds, and what its sides are trimmed to.
fn shaped(sheet: &mut Sheet, b: &Block) {
    if let Some(r) = b.rounded {
        param(&mut sheet.params, "base_edge_r", r, "Base edge radius");
        let _ = writeln!(
            sheet.body,
            "\n  base_edges = fillet(edges(base), base_edge_r)"
        );
    }
    let names = numbered(b.trims.iter().map(|t| match t {
        Trim::Cylinder { .. } => "curved_side",
        Trim::Dome { .. } => "dome",
        Trim::Outline { .. } => "trim",
        Trim::Flat { .. } => "slope",
    }));
    for (t, n) in b.trims.iter().zip(&names) {
        let l = label(n);
        match t {
            // These come last.
            Trim::Flat { .. } => {}
            Trim::Cylinder {
                axis,
                centre,
                diameter,
            } => {
                let (axis, centre, diameter) = (*axis, *centre, *diameter);
                param(
                    &mut sheet.params,
                    &format!("{n}_d"),
                    diameter,
                    &format!("{l} diameter"),
                );
                let places: Vec<String> = across(axis)
                    .iter()
                    .zip(centre)
                    .map(|(i, c)| touching(b, *i, c, diameter / 2., &format!("{n}_d / 2")))
                    .collect();
                let _ = writeln!(
                    sheet.body,
                    "\n  // Only what is inside this circle stays.\n  \
                     sketch {n}_plan on {} {{ outline = circle(d: {n}_d, center: [{}]) }}\n  \
                     {n} = cut({n}_plan, outside: true)",
                    plane(axis, "0"),
                    places.join(", ")
                );
            }
            Trim::Dome {
                axis,
                up,
                centre,
                radius,
            } => {
                let (axis, up, centre, radius) = (*axis, *up, *centre, *radius);
                param(
                    &mut sheet.params,
                    &format!("{n}_r"),
                    radius,
                    &format!("{l} radius"),
                );
                let i = axis.index();
                let r = format!("{n}_r");
                let (tip, foot) = if up {
                    (b.hi[i], b.lo[i])
                } else {
                    (b.lo[i], b.hi[i])
                };
                let (away, back) = if up { ("+", "-") } else { ("-", "+") };
                let tip_name = sheet.height_or_number(axis, tip);
                let foot = format!("{} {back} 1", sheet.height_or_number(axis, foot));
                let on_tip = (centre[i] + if up { radius } else { -radius } - tip).abs() < JOIN;
                let middle = if on_tip {
                    format!("{tip_name} {back} {r}")
                } else {
                    number(centre[i])
                };
                let top = if on_tip {
                    tip_name
                } else {
                    format!("{middle} {away} {r}")
                };
                // The half outline is drawn on one side of the axis, in a plane through it.
                let along_x = axis == Axis::X;
                let (on, shift) = match axis {
                    Axis::X => (format!("xz({})", number(-centre[1])), centre[2]),
                    Axis::Y => (format!("xy({})", number(centre[2])), centre[0]),
                    Axis::Z => (format!("xz({})", number(-centre[1])), centre[0]),
                };
                let out = if shift == 0. {
                    r.clone()
                } else {
                    format!("{} + {r}", number(shift))
                };
                let at = |t: &str, r: &str| {
                    if along_x {
                        format!("[{t}, {r}]")
                    } else {
                        format!("[{r}, {t}]")
                    }
                };
                let axis_at = number(shift);
                let moved = if shift == 0. {
                    String::new()
                } else {
                    format!(", at: {axis_at}")
                };
                let _ = writeln!(
                    sheet.body,
                    "\n  // Only what is under this dome stays.\n  \
                     sketch {n}_half on {on} {{\n    outline = path({}, line({}), line({}), arc({}, center: {}, way: {}))\n  }}\n  \
                     {n} = cut({n}_half, axis: {}{moved}, outside: true)",
                    at(&foot, &axis_at),
                    at(&foot, &out),
                    at(&middle, &out),
                    at(&top, &axis_at),
                    at(&middle, &axis_at),
                    if up != along_x { "ccw" } else { "cw" },
                    if along_x { "x" } else { "y" },
                );
            }
            Trim::Outline { axis, outline } => {
                let shape = if let Some((corners, r)) = outline
                    .rounded_corners()
                    .filter(|_| outline.named().is_none())
                {
                    param(
                        &mut sheet.params,
                        &format!("{n}_corner"),
                        r,
                        &format!("{l} corner radius"),
                    );
                    let corners: Vec<String> = corners.into_iter().map(point).collect();
                    let list = format_point_list("polygon", &corners);
                    format!("{}, corner: {n}_corner)", &list[..list.len() - 1])
                } else if outline.pieces.iter().any(|q| q.bow.is_some()) {
                    let prism = Prism {
                        adds: true,
                        axis: *axis,
                        lo: b.lo[axis.index()],
                        hi: b.hi[axis.index()],
                        outline: outline.clone(),
                        voids: Vec::new(),
                        named: outline.named(),
                    };
                    shape(sheet, &prism, n)
                } else {
                    let corners = outline.pieces.iter().map(|q| point(q.start));
                    format_point_list("polygon", &corners.collect::<Vec<String>>())
                };
                let _ = writeln!(sheet.body, "\n  // Only what is inside this outline stays.");
                write_sketch(
                    &mut sheet.body,
                    &format!("{n}_plan"),
                    &plane(*axis, "0"),
                    &shape,
                );
                let _ = writeln!(sheet.body, "  {n} = cut({n}_plan, outside: true)");
            }
        }
    }
}
