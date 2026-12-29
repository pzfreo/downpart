//! A plan of extrudes, cuts, holes and edges, written as Partdown.

use crate::block::{Block, Edges, Holes, Mouth, Prism, Run, facing, on_face, square_to};
use crate::boxed::Trim;
use crate::curve::fitted;
use crate::emit::{angle, number, number_fine, param, param_fine, round10, snap_arc_centre};
use crate::emit_sheet;
use crate::flat::{Bow, Loop, Named, Piece};
use crate::plan::{Axis, tidy};
use crate::profile::{JOIN, P2};
use crate::recognised::V3;
use crate::solid::across;
use crate::turned::Turned;
use quiddity::kernel::geom::{dot, sub};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;

pub const LETTERS: [&str; 3] = ["x", "y", "z"];

/// Lines for the params and lines for the features, which are written in that order.
#[derive(Default)]
pub struct Sheet {
    pub params: String,
    pub body: String,
    /// The name of each height along each axis that something ends at.
    pub heights: Vec<(Axis, f64, String)>,
    /// The thickness of folded sheet, which has a param of its own.
    pub thickness: Option<f64>,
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
        self.height(axis, t).unwrap_or_else(|| number(t))
    }
}

pub fn block(out: &mut String, b: &Block) {
    let mut sheet = Sheet::default();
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
        slanted(&mut sheet, b);
    }
    shaped(&mut sheet, b);
    turned(&mut sheet, &b.crowns, true, "crown", true);
    turned(&mut sheet, &b.turned, true, "knob", false);
    let (own, cut) = edge_names.split_at(b.edges.len());
    for (e, n) in b.edges.iter().zip(own) {
        edges(&mut sheet, b, e, n, &names, &emitted_prisms);
    }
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
    }));
    for (t, n) in b.trims.iter().zip(&names) {
        let l = label(n);
        match t {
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
                let corners: Vec<String> = outline.pieces.iter().map(|q| point(q.start)).collect();
                let shape = format_point_list("polygon", &corners);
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

/// Stacked planar-sided ruled lofts along a principal axis.
fn lofts(sheet: &mut Sheet, b: &Block) {
    if b.lofts.is_empty() {
        return;
    }
    let same_poly = |a: &[P2], c: &[P2]| {
        a.len() == c.len()
            && a.iter()
                .zip(c)
                .all(|(p, q)| crate::flat::dist(*p, *q) < JOIN)
    };
    let mut section_idx = 0usize;
    let mut prev: Option<(Axis, f64, Vec<P2>, String)> = None;
    let mut emit_section = |sheet: &mut Sheet, axis: Axis, at: f64, pts: &[P2]| -> String {
        let name = format!("loft_section_{section_idx}");
        section_idx += 1;
        let corners: Vec<String> = pts.iter().map(|p| point_fine(*p)).collect();
        let shape = format_point_list("polygon", &corners);
        write_sketch(
            &mut sheet.body,
            &name,
            &plane(axis, &number_fine(at)),
            &shape,
        );
        name
    };
    if !sheet.body.is_empty() {
        sheet.body.push('\n');
    }
    let mut pairs: Vec<(String, String, String)> = Vec::with_capacity(b.lofts.len());
    for (i, l) in b.lofts.iter().enumerate() {
        let bot_name = match &prev {
            Some((pa, ph, pt, pname))
                if *pa == l.axis && (*ph - l.lo).abs() < JOIN && same_poly(pt, &l.bottom) =>
            {
                pname.clone()
            }
            _ => emit_section(sheet, l.axis, l.lo, &l.bottom),
        };
        let top_name = emit_section(sheet, l.axis, l.hi, &l.top);
        let feat_name = if b.solids.is_empty() && b.lofts.len() == 1 {
            "body".to_string()
        } else {
            format!("loft_{}", i + 1)
        };
        pairs.push((feat_name, bot_name, top_name.clone()));
        prev = Some((l.axis, l.hi, l.top.clone(), top_name));
    }
    for (feat_name, bot_name, top_name) in pairs {
        let _ = writeln!(sheet.body, "  {feat_name} = loft([{bot_name}, {top_name}])");
    }
}

/// Bent rods or hollow tubes forming part of the stock.
fn tubes(sheet: &mut Sheet, b: &Block) {
    if b.tubes.is_empty() {
        return;
    }
    let names = numbered(b.tubes.iter().map(|_| "tube"));
    for (t, n) in b.tubes.iter().zip(&names) {
        let l = label(n);
        param(
            &mut sheet.params,
            &format!("{n}_d"),
            t.diameter,
            &format!("{l} diameter"),
        );
        if let Some(wall) = t.wall {
            param(
                &mut sheet.params,
                &format!("{n}_wall"),
                wall,
                &format!("{l} wall thickness"),
            );
        }
        param(
            &mut sheet.params,
            &format!("{n}_bend"),
            t.bend,
            &format!("{l} bend radius"),
        );
        let stations: Vec<String> = t
            .along
            .iter()
            .map(|p| {
                format!(
                    "[{}, {}, {}]",
                    number_fine(p[0]),
                    number_fine(p[1]),
                    number_fine(p[2])
                )
            })
            .collect();
        let wall = if t.wall.is_some() {
            format!(", wall: {n}_wall")
        } else {
            String::new()
        };
        let _ = writeln!(
            sheet.body,
            "\n  {n} = tube(along: [{}], d: {n}_d, bend: {n}_bend{wall})",
            stations.join(", "),
        );
    }
}

/// Panels that lean, each on a frame of its own.
fn slanted(sheet: &mut Sheet, b: &Block) {
    let names = numbered(b.slants.iter().map(|_| "leaning_panel"));
    let list = |p: V3| format!("[{}]", p.map(number).join(", "));
    for (s, n) in b.slants.iter().zip(&names) {
        param(
            &mut sheet.params,
            &format!("{n}_thickness"),
            s.thickness,
            &format!("{} thickness", label(n)),
        );
        let direction = |p: V3| format!("[{}]", p.map(|v| format!("{}", v + 0.)).join(", "));
        let shape = path(&s.outline.pieces);
        let _ = writeln!(
            sheet.body,
            "\n  frame {n}_base = place(origin: {}, z: {}, x: {})",
            list(s.origin),
            direction(s.out),
            direction(s.x),
        );
        write_sketch(
            &mut sheet.body,
            &format!("{n}_plan"),
            &format!("{n}_base"),
            &shape,
        );
        let _ = writeln!(sheet.body, "  {n} = extrude({n}_plan, {n}_thickness)");
    }
}

/// Knobs or hollows, each as half of its section turned about its axis.
fn turned(sheet: &mut Sheet, all: &[Turned], adds: bool, word: &str, trims: bool) {
    let mine = || all.iter().filter(|t| t.adds == adds);
    let names = numbered(mine().map(|_| word));
    let how = if adds && !trims { "revolve" } else { "cut" };
    let why = if trims {
        "Only what is inside this turned shape stays."
    } else {
        "Turned about its own axis."
    };
    for (h, n) in mine().zip(&names) {
        let along_x = h.axis == Axis::X;
        // The plane is through the axis, and the axis is at a place across it.
        let [u, v] = h.centre;
        let (on, shift) = match h.axis {
            Axis::X => (plane(Axis::Y, &number(u)), v),
            Axis::Y => (plane(Axis::Z, &number(v)), u),
            Axis::Z => (plane(Axis::Y, &number(v)), u),
        };
        let place = |[r, t]: P2| {
            let r = shift + r;
            if along_x { [t, r] } else { [r, t] }
        };
        let to_2d = |l: &Loop| -> Vec<Piece> {
            // `place` swaps `(r, t) -> (t, r)` for `Axis::X` (det = -1), so pre-reverse
            // `(r, t)` when `(l.area() < 0.) != along_x` to make every emitted 2D path CCW.
            let oriented: Vec<Piece> = if (l.area() < 0.) != along_x {
                l.pieces.iter().rev().map(|p| p.reversed()).collect()
            } else {
                l.pieces.clone()
            };
            oriented
                .into_iter()
                .map(|p| Piece {
                    curve: p.curve,
                    start: place(p.start),
                    end: place(p.end),
                    bow: p.bow.map(|w| Bow {
                        centre: place(w.centre),
                        ccw: w.ccw != along_x,
                    }),
                })
                .collect()
        };
        let mut shape = path(&to_2d(&h.outline));
        for v in &h.voids {
            shape.push_str(" - ");
            shape.push_str(&path(&to_2d(v)));
        }
        let moved = if shift == 0. {
            String::new()
        } else {
            format!(", at: {}", number(shift))
        };
        let keeps = if trims { ", outside: true" } else { "" };
        let _ = writeln!(sheet.body, "\n  // {why}");
        write_sketch(&mut sheet.body, &format!("{n}_half"), &on, &shape);
        let _ = writeln!(
            sheet.body,
            "  {n} = {how}({n}_half, axis: {}{moved}{keeps})",
            if along_x { "x" } else { "y" },
        );
    }
}

/// A centre as a formula, where the curve just touches a side of the box, so that it still
/// does when either changes size.
fn touching(b: &Block, i: usize, centre: f64, reach: f64, name: &str) -> String {
    let has_rect_dim = b.solids.first().is_some_and(|s| {
        matches!(s.named, Some(Named::Rect { turn, .. }) if turn.abs() < 1e-6)
            && across(s.axis).contains(&i)
    });
    if !has_rect_dim {
        return number(centre);
    }
    let middle = tidy((b.lo[i] + b.hi[i]) / 2.);
    let half = format!("base_{} / 2", LETTERS[i]);
    let from = |sign: &str| match (middle == 0., sign) {
        (true, "+") => half.clone(),
        (true, _) => format!("-{half}"),
        _ => format!("{} {sign} {half}", number(middle)),
    };
    if (centre + reach - b.hi[i]).abs() < JOIN {
        format!("{} - {name}", from("+"))
    } else if (centre - reach - b.lo[i]).abs() < JOIN {
        format!("{} + {name}", from("-"))
    } else {
        number(centre)
    }
}

fn numbered<'a>(words: impl Iterator<Item = &'a str>) -> Vec<String> {
    let words: Vec<&str> = words.collect();
    let mut seen: BTreeMap<&str, usize> = BTreeMap::new();
    words
        .iter()
        .map(|w| {
            let n = seen.entry(w).or_insert(0);
            *n += 1;
            let many = words.iter().filter(|o| *o == w).count() > 1;
            if many {
                format!("{w}_{n}")
            } else {
                (*w).to_string()
            }
        })
        .collect()
}

fn through(b: &Block, s: &Prism) -> bool {
    let i = s.axis.index();
    !s.adds && s.lo < b.lo[i] + JOIN && s.hi > b.hi[i] - JOIN
}

/// `xy(z)`, `xz(-y)` or `yz(x)`: the plane at a height.
pub fn plane(axis: Axis, at: &str) -> String {
    match axis {
        Axis::X => format!("yz({at})"),
        Axis::Y if at == "0" => "xz(0)".into(),
        Axis::Y => match at.strip_prefix('-') {
            Some(rest) if rest.parse::<f64>().is_ok() => format!("xz({rest})"),
            _ => format!("xz(-{at})"),
        },
        Axis::Z => format!("xy({at})"),
    }
}

fn prism_with_shape(sheet: &mut Sheet, b: &Block, s: &Prism, n: &str, shape: &str) {
    let letter = LETTERS[s.axis.index()];
    let gone = through(b, s);
    let (lo, hi) = (sheet.height(s.axis, s.lo), sheet.height(s.axis, s.hi));
    sheet.body.push('\n');
    let size = format!("{n}_{letter}");
    let mut deep = size.clone();
    if !gone {
        let what = if s.adds { "thickness" } else { "depth" };
        if lo.is_none() || hi.is_none() {
            param(
                &mut sheet.params,
                &size,
                s.hi - s.lo,
                &format!("{} {what}", label(n)),
            );
        }
        match (&lo, &hi) {
            (Some(l), Some(h)) => deep = format!("{h} - {l}"),
            (Some(l), None) => {
                sheet.name_height(s.axis, s.hi, &format!("{n}_hi"), &format!("{l} + {size}"));
            }
            (None, Some(h)) => {
                sheet.name_height(s.axis, s.lo, &format!("{n}_lo"), &format!("{h} - {size}"));
            }
            (None, None) => {
                let from = format!("{n}_lo");
                sheet.name_height(s.axis, s.lo, &from, &number(s.lo));
                sheet.name_height(
                    s.axis,
                    s.hi,
                    &format!("{n}_hi"),
                    &format!("{from} + {size}"),
                );
            }
        }
    }
    // An extrude from `xz` goes toward -Y, and a cut the other way.
    let from = if (s.axis == Axis::Y) == s.adds {
        s.hi
    } else {
        s.lo
    };
    let from = if s.adds {
        from
    } else if s.axis == Axis::Y {
        s.lo
    } else {
        s.hi
    };
    let at = sheet.height_or_number(s.axis, from);
    write_sketch(
        &mut sheet.body,
        &format!("{n}_plan"),
        &plane(s.axis, &at),
        shape,
    );
    let _ = match (s.adds, gone) {
        (true, _) => writeln!(sheet.body, "  {n} = extrude({n}_plan, {deep})"),
        (false, true) => writeln!(sheet.body, "  {n} = cut({n}_plan)"),
        (false, false) => writeln!(sheet.body, "  {n} = cut({n}_plan, depth: {deep})"),
    };
}

enum PatternKind {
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

struct PrismGroup {
    members: Vec<usize>,
    kind: PatternKind,
}

fn group_word(b: &Block, slice: &[Prism], g: &PrismGroup, is_solids: bool) -> &'static str {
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

fn rotate_loop(l: &Loop, origin: P2, rad: f64) -> Loop {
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

fn cross2(a: P2, b: P2, c: P2) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// Whether two 2D boundary pieces intersect or pass within `tol` of each other.
fn pieces_close_2d(a: &Piece, b: &Piece, tol: f64) -> bool {
    if b.distance(a.start).0 <= tol
        || b.distance(a.end).0 <= tol
        || a.distance(b.start).0 <= tol
        || a.distance(b.end).0 <= tol
    {
        return true;
    }
    match (a.bow, b.bow) {
        (None, None) => {
            let c1 = cross2(a.start, a.end, b.start);
            let c2 = cross2(a.start, a.end, b.end);
            let c3 = cross2(b.start, b.end, a.start);
            let c4 = cross2(b.start, b.end, a.end);
            c1 * c2 <= 0. && c3 * c4 <= 0. && (c1.abs() + c2.abs() + c3.abs() + c4.abs() > 0.)
        }
        (None, Some(bow)) | (Some(bow), None) => {
            let (seg, arc) = if a.bow.is_none() { (a, b) } else { (b, a) };
            let Some(r) = arc.radius() else {
                return false;
            };
            let d = [seg.end[0] - seg.start[0], seg.end[1] - seg.start[1]];
            let l2 = d[0] * d[0] + d[1] * d[1];
            if l2 <= 1e-24 {
                return false;
            }
            let f = [seg.start[0] - bow.centre[0], seg.start[1] - bow.centre[1]];
            let t_proj = -(f[0] * d[0] + f[1] * d[1]) / l2;
            if (0. ..=1.).contains(&t_proj) && arc.distance(seg.at(t_proj)).0 <= tol {
                return true;
            }
            let b_coef = 2. * (f[0] * d[0] + f[1] * d[1]);
            let c_coef = f[0] * f[0] + f[1] * f[1] - r * r;
            let disc = b_coef * b_coef - 4. * l2 * c_coef;
            if disc >= 0. {
                let sq = disc.sqrt();
                for sgn in [-1., 1.] {
                    let t = (-b_coef + sgn * sq) / (2. * l2);
                    if (0. ..=1.).contains(&t) && arc.distance(seg.at(t)).0 <= tol {
                        return true;
                    }
                }
            }
            false
        }
        (Some(ba), Some(bb)) => {
            let (Some(ra), Some(rb)) = (a.radius(), b.radius()) else {
                return false;
            };
            let d = crate::flat::dist(ba.centre, bb.centre);
            if d > ra + rb + tol || d < (ra - rb).abs() - tol {
                return false;
            }
            if d < 1e-12 {
                return (ra - rb).abs() <= tol
                    && (b.distance(a.at(0.5)).0 <= tol || a.distance(b.at(0.5)).0 <= tol);
            }
            let u = [
                (bb.centre[0] - ba.centre[0]) / d,
                (bb.centre[1] - ba.centre[1]) / d,
            ];
            let v = [-u[1], u[0]];
            for sgn in [-1., 1.] {
                let pa = [
                    ba.centre[0] + sgn * ra * u[0],
                    ba.centre[1] + sgn * ra * u[1],
                ];
                if a.distance(pa).0 <= 1e-9 && b.distance(pa).0 <= tol {
                    return true;
                }
                let pb = [
                    bb.centre[0] + sgn * rb * u[0],
                    bb.centre[1] + sgn * rb * u[1],
                ];
                if b.distance(pb).0 <= 1e-9 && a.distance(pb).0 <= tol {
                    return true;
                }
            }
            if d >= (ra - rb).abs() - 1e-12 && d <= ra + rb + 1e-12 {
                let x = (d * d + ra * ra - rb * rb) / (2. * d);
                let h = (ra * ra - x * x).max(0.).sqrt();
                for sgn in [-1., 1.] {
                    let p = [
                        ba.centre[0] + x * u[0] + sgn * h * v[0],
                        ba.centre[1] + x * u[1] + sgn * h * v[1],
                    ];
                    if a.distance(p).0 <= tol && b.distance(p).0 <= tol {
                        return true;
                    }
                }
            }
            false
        }
    }
}

fn loops_disjoint_2d(a: &Loop, b: &Loop) -> bool {
    let (alo, ahi) = a.bounds();
    let (blo, bhi) = b.bounds();
    if ahi[0] < blo[0] - JOIN
        || bhi[0] < alo[0] - JOIN
        || ahi[1] < blo[1] - JOIN
        || bhi[1] < alo[1] - JOIN
    {
        return true;
    }
    for pa in &a.pieces {
        for pb in &b.pieces {
            if pieces_close_2d(pa, pb, JOIN) {
                return false;
            }
        }
    }
    !b.contains(a.inner_point()) && !a.contains(b.inner_point())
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

fn try_spin_group(slice: &[Prism], idxs: &[usize]) -> Option<PrismGroup> {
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

fn plan_prism_groups(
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
        for bin in shape_bins {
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
            let ci = centroid_2d(&slice[i].outline, slice[i].named);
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

fn emit_prism_group<'a>(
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
            let (at_str, emitted_centres) = places_with_coords(sheet, centres, n);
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

pub fn label(n: &str) -> String {
    let words = n.replace('_', " ");
    let mut c = words.chars();
    c.next()
        .map(|f| f.to_uppercase().chain(c).collect())
        .unwrap_or_default()
}

fn point(p: P2) -> String {
    format!("[{}, {}]", number(p[0]), number(p[1]))
}

fn point_fine(p: P2) -> String {
    format!("[{}, {}]", number_fine(p[0]), number_fine(p[1]))
}

fn centred(c: P2) -> String {
    let c = c.map(tidy);
    if c == [0., 0.] {
        String::new()
    } else {
        format!(", center: {}", point(c))
    }
}

pub fn shape(sheet: &mut Sheet, s: &Prism, n: &str) -> String {
    shape_and_geometry(sheet, s, n, false).0
}

/// Analytic representation of an emitted `ellipse(...)` (possibly rotated and translated).
#[derive(Clone, Copy)]
struct EmittedEllipse {
    centre: P2,
    rx: f64,
    ry: f64,
    st: f64,
    ct: f64,
}

impl EmittedEllipse {
    fn eval(&self, th: f64) -> P2 {
        let (s, c) = th.sin_cos();
        let lx = self.rx * c;
        let ly = self.ry * s;
        [
            self.centre[0] + lx * self.ct - ly * self.st,
            self.centre[1] + lx * self.st + ly * self.ct,
        ]
    }

    /// Closest point on the ellipse to `p`, returning `(distance, point, eccentric_angle)`.
    fn project(&self, p: P2) -> Option<(f64, P2, f64)> {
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
struct EmittedOutline {
    pieces: Vec<Piece>,
    /// Interior interpolation knots of emitted `spline([...])` curves.
    spline_knots: Vec<P2>,
    /// Analytic ellipses emitted as `ellipse(...)` (possibly turned/moved).
    ellipses: Vec<EmittedEllipse>,
}

fn shape_and_geometry(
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

fn loop_shape_and_geometry(
    sheet: &mut Sheet,
    axis: Axis,
    outline: &Loop,
    named: Option<Named>,
    n: &str,
    need_geom: bool,
) -> (String, EmittedOutline) {
    let [u, v] = across(axis).map(|i| LETTERS[i]);
    let l = label(n);
    let p = &mut sheet.params;
    match named {
        Some(Named::Circle { centre, diameter }) => {
            param(p, &format!("{n}_d"), diameter, &format!("{l} diameter"));
            let text = format!("circle(d: {n}_d{})", centred(centre));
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
                centred(centre)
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
                centred(centre)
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
                format!("ellipse({n}_{u}, {n}_{v}{})", centred(centre))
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
            if let Some(rad) = outline.radial() {
                return emit_radial(sheet, &rad, n, need_geom);
            }
            let ccw: Vec<Piece> = if outline.area() < 0. {
                outline.pieces.iter().rev().map(|p| p.reversed()).collect()
            } else {
                outline.pieces.clone()
            };
            if ccw.iter().all(|q| q.bow.is_none() && q.curve == 0) {
                let corners: Vec<String> = ccw.iter().map(|q| point(q.start)).collect();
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
                path_and_geometry(&ccw)
            }
        }
    }
}

pub fn path(pieces: &[Piece]) -> String {
    path_and_geometry(pieces).0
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

fn path_and_geometry(pieces: &[Piece]) -> (String, EmittedOutline) {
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
    let fine = pieces.iter().enumerate().any(|(i, q)| {
        let Some(b) = q.bow else { return false };
        let j = (i + 1) % n;
        err(
            rounded(verts[i], false),
            rounded(verts[j], false),
            rounded(b.centre, false),
        ) > 1e-9
    });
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
fn format_path(start: &str, steps: &[String]) -> String {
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
fn format_point_list(kind: &str, points: &[String]) -> String {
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

/// Format a `fillet(...)` or `chamfer(...)` call, wrapping 3+ long `edges(...)` terms onto lines.
fn write_edge_call(body: &mut String, name: &str, op: &str, terms: &[String], tail: &str) {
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

fn edges(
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

/// When 6-decimal rounding would push a fillet radius slightly above an emitted corner
/// arc of the same nominal radius on the treated cap, cap it at the emitted arc's radius
/// (floored to 10 decimals) so the kernel does not reject the fillet as wider than the corner.
fn capped_fillet_radius(e: &Edges, emitted: &[(&Prism, EmittedOutline)]) -> Option<f64> {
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
fn capped(b: &Block, r: &Run) -> Vec<usize> {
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
fn closest_on_piece(piece: &Piece, p: P2) -> (f64, P2, bool) {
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
fn snap_to_emitted(chain: &[&Piece], best: &Piece, relevant: &[&EmittedOutline]) -> P2 {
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
fn chain_middles(r: &Run, emitted: &[(&Prism, EmittedOutline)]) -> Vec<P2> {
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

fn end_word(axis: Axis, up: bool) -> &'static str {
    if up == (axis != Axis::Y) {
        "end"
    } else {
        "start"
    }
}

/// What a cut's flat end is called. Where it opens at the other end, the flat one is where
/// its sketch is.
fn floor_word(b: &Block, of: usize, at: f64) -> &'static str {
    let Some(cut) = b.solids.iter().chain(&b.cuts).nth(of) else {
        return "floor";
    };
    let from = if cut.axis == Axis::Y { cut.lo } else { cut.hi };
    if (at - from).abs() < JOIN {
        "start"
    } else {
        "floor"
    }
}

fn holes(sheet: &mut Sheet, b: &Block, h: &Holes, n: &str, names: &[String]) {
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
        (Mouth::Floor { of }, Some((axis, up))) => (
            format!("{}.{}", names[of], floor_word(b, of, h.at[0][axis.index()])),
            h.at.iter().map(|p| on_face(axis, up, *p)).collect(),
        ),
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
fn places(sheet: &mut Sheet, at: &[P2], n: &str) -> String {
    places_with_coords(sheet, at, n).0
}

/// Like [`places`], also returning the exact 2D coordinates implied by the emitted pattern
/// (in the same order as `at`) so edge snapping aligns with what PartUp actually builds.
fn places_with_coords(sheet: &mut Sheet, at: &[P2], n: &str) -> (String, Vec<P2>) {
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

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_4;

    /// Parse every `arc([x, y], center: [cx, cy], ...)` in an emitted `path(...)` and verify
    /// that each arc's start and end points are equidistant from its emitted center.
    fn assert_arcs_equidistant(emitted: &str) {
        let extract_pair = |s: &str| -> P2 {
            let open = s.find('[').expect("opening bracket");
            let close = s[open..].find(']').expect("closing bracket") + open;
            let mut parts = s[open + 1..close].split(',');
            let x: f64 = parts.next().unwrap().trim().parse().unwrap();
            let y: f64 = parts.next().unwrap().trim().parse().unwrap();
            [x, y]
        };
        assert!(emitted.starts_with("path("), "unexpected path: {emitted}");
        let inner = &emitted["path(".len()..emitted.len() - 1];
        let mut cursor = extract_pair(inner);
        let mut rest = &inner[inner.find(']').unwrap() + 1..];
        let mut arcs = 0;
        while let Some(step_pos) = rest.find(|c: char| c.is_ascii_alphabetic()) {
            rest = &rest[step_pos..];
            if let Some(after) = rest.strip_prefix("arc(") {
                let end = extract_pair(after);
                let c_pos = after.find("center:").expect("arc center");
                let center = extract_pair(&after[c_pos..]);
                let r1 = crate::flat::dist(cursor, center);
                let r2 = crate::flat::dist(end, center);
                assert!(
                    (r1 - r2).abs() < 1e-6,
                    "arc radii mismatch: r1={r1}, r2={r2}, diff={}, emitted={emitted}",
                    (r1 - r2).abs()
                );
                arcs += 1;
                cursor = end;
                let close = after.find(')').unwrap();
                rest = &after[close + 1..];
            } else if let Some(after) = rest.strip_prefix("line(") {
                cursor = extract_pair(after);
                let close = after.find(')').unwrap();
                rest = &after[close + 1..];
            } else if let Some(after) = rest.strip_prefix("spline([") {
                let close = after.find("])").unwrap();
                let list = &after[..close];
                let last_open = list.rfind('[').unwrap();
                cursor = extract_pair(&list[last_open..]);
                rest = &after[close + 2..];
            } else {
                break;
            }
        }
        assert!(arcs > 0, "expected at least one arc in {emitted}");
    }

    #[test]
    fn path_propagates_precision_across_chained_arcs() {
        // Two chained arcs meeting at an irrational point where 6-decimal rounding breaks radii.
        let c1 = [0.123_456_789, 0.234_567_891];
        let r1 = 10.0;
        let p0 = [c1[0] + r1, c1[1]];
        let p1 = [c1[0] + r1 * FRAC_PI_4.cos(), c1[1] + r1 * FRAC_PI_4.sin()];
        let c2 = [p1[0] + 6.0 * FRAC_PI_4.cos(), p1[1] + 6.0 * FRAC_PI_4.sin()];
        let p2 = [c2[0] + 6.0, c2[1]];
        let pieces = vec![
            Piece {
                start: p0,
                end: p1,
                bow: Some(Bow {
                    centre: c1,
                    ccw: true,
                }),
                curve: 0,
            },
            Piece {
                start: p1,
                end: p2,
                bow: Some(Bow {
                    centre: c2,
                    ccw: false,
                }),
                curve: 0,
            },
            Piece::line(p2, p0),
        ];
        let out = path(&pieces);
        assert_arcs_equidistant(&out);
    }

    #[test]
    fn path_handles_180_degree_arc_and_closed_360_arc() {
        // 180-degree semicircle closed by a line.
        let c = [0.123_456_789, 0.987_654_321];
        let r = 5.0;
        let a = [c[0] + r * 0.3_f64.cos(), c[1] + r * 0.3_f64.sin()];
        let b = [c[0] - r * 0.3_f64.cos(), c[1] - r * 0.3_f64.sin()];
        let semi = vec![
            Piece {
                start: a,
                end: b,
                bow: Some(Bow {
                    centre: c,
                    ccw: true,
                }),
                curve: 0,
            },
            Piece::line(b, a),
        ];
        assert_arcs_equidistant(&path(&semi));

        // Single-piece closed 360-degree arc (start == end).
        let full = vec![Piece {
            start: a,
            end: a,
            bow: Some(Bow {
                centre: c,
                ccw: true,
            }),
            curve: 0,
        }];
        assert_arcs_equidistant(&path(&full));
    }

    #[test]
    fn path_matches_precision_at_spline_arc_transitions() {
        let c = [0.123_456_789, 0.234_567_891];
        let r = 8.0;
        let p0 = [c[0] + r * 0.2_f64.cos(), c[1] + r * 0.2_f64.sin()];
        let p1 = [c[0] + r * 1.1_f64.cos(), c[1] + r * 1.1_f64.sin()];
        let mid = [(p0[0] + p1[0]) * 0.5 - 2.0, (p0[1] + p1[1]) * 0.5 + 1.5];
        // Spline (curve = 1) runs p1 -> mid -> p0, followed by an arc p0 -> p1.
        let pieces = vec![
            Piece {
                start: p1,
                end: mid,
                bow: None,
                curve: 1,
            },
            Piece {
                start: mid,
                end: p0,
                bow: None,
                curve: 1,
            },
            Piece {
                start: p0,
                end: p1,
                bow: Some(Bow {
                    centre: c,
                    ccw: true,
                }),
                curve: 0,
            },
        ];
        let out = path(&pieces);
        assert!(out.contains("spline(["), "expected spline in {out}");
        assert_arcs_equidistant(&out);
    }

    fn emitted_for(s: &Prism) -> EmittedOutline {
        let mut sheet = Sheet::default();
        shape_and_geometry(&mut sheet, s, "test", true).1
    }

    #[test]
    fn snap_to_emitted_projects_onto_rounded_circle_rect_slot_and_polygon() {
        use crate::flat::Loop;

        // 1. Circle: diameter 5.7077854 rounds to 5.707785, center [5.5763643, 7.5159754]
        //    rounds to [5.576364, 7.515975] -> bottom point is y = 4.6620825.
        let bore = Prism {
            adds: false,
            axis: Axis::Z,
            lo: 0.,
            hi: 4.,
            outline: Loop { pieces: Vec::new() },
            voids: Vec::new(),
            named: Some(Named::Circle {
                centre: [5.576_364_308_2, 7.515_975_412_3],
                diameter: 5.707_785_411_2,
            }),
        };
        let emitted = vec![(&bore, emitted_for(&bore))];
        let r = Run {
            axis: Axis::Z,
            height: 4.,
            up: true,
            pieces: vec![Piece {
                start: [5.576_364_308_2, 4.662_082_706_7],
                end: [5.576_364_308_2, 4.662_082_706_7],
                bow: Some(Bow {
                    centre: [5.576_364_308_2, 7.515_975_412_3],
                    ccw: true,
                }),
                curve: 0,
            }],
            rim_of: None,
        };
        let pts = chain_middles(&r, &emitted);
        assert_eq!(pts.len(), 1);
        let d_circle = (crate::flat::dist(pts[0], [5.576_364, 7.515_975]) - 5.707_785 / 2.).abs();
        assert!(
            d_circle < 1e-12,
            "snapped point not on emitted circle: dist={d_circle}"
        );

        // 2. Rounded Rect: verify snapping onto both a straight side and a corner arc, plus
        //    sharp rect (corner == 0) and stadium (corner == hx).
        let rect = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 10.,
            outline: Loop { pieces: Vec::new() },
            voids: Vec::new(),
            named: Some(Named::Rect {
                centre: [16.335_095_4, 11.107_356_4],
                width: 21.792_756_4,
                height: 13.090_889_4,
                corner: 1.500_000_4,
                turn: 0.,
            }),
        };
        let rect_emitted = vec![(&rect, emitted_for(&rect))];
        let left_x = 16.335_095_4 - 21.792_756_4 / 2.;
        let r_rect = Run {
            axis: Axis::Z,
            height: 10.,
            up: true,
            pieces: vec![Piece::line([left_x, 8.], [left_x, 14.])],
            rim_of: None,
        };
        let pts = chain_middles(&r_rect, &rect_emitted);
        let expected_left_x = 16.335_095 - 21.792_756 / 2.;
        assert!(
            (pts[0][0] - expected_left_x).abs() < 1e-12,
            "expected x={expected_left_x}, got {}",
            pts[0][0]
        );
        // Bottom-right corner arc of the rounded rect.
        let br_c_raw = [
            16.335_095_4 + 21.792_756_4 / 2. - 1.500_000_4,
            11.107_356_4 - 13.090_889_4 / 2. + 1.500_000_4,
        ];
        let br_c_emit = [
            16.335_095 + 21.792_756 / 2. - 1.5,
            11.107_356 - 13.090_889 / 2. + 1.5,
        ];
        let r_corner = Run {
            axis: Axis::Z,
            height: 10.,
            up: true,
            pieces: vec![Piece {
                start: [br_c_raw[0], br_c_raw[1] - 1.500_000_4],
                end: [br_c_raw[0] + 1.500_000_4, br_c_raw[1]],
                bow: Some(Bow {
                    centre: br_c_raw,
                    ccw: true,
                }),
                curve: 0,
            }],
            rim_of: None,
        };
        let corner_pts = chain_middles(&r_corner, &rect_emitted);
        let d_corner = (crate::flat::dist(corner_pts[0], br_c_emit) - 1.5).abs();
        assert!(
            d_corner < 1e-12,
            "snapped corner point off emitted arc: dist={d_corner}"
        );
        // Stadium (corner == hx) omits zero-length top/bottom lines cleanly.
        let stadium = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 5.,
            outline: Loop { pieces: Vec::new() },
            voids: Vec::new(),
            named: Some(Named::Rect {
                centre: [0., 0.],
                width: 4.,
                height: 10.,
                corner: 2.,
                turn: 0.,
            }),
        };
        assert_eq!(emitted_for(&stadium).pieces.len(), 6); // 2 sides + 4 quarter arcs

        // 3. Slot: straight side, semicircular end, angled slot, and zero-length slot.
        let slot = Prism {
            adds: false,
            axis: Axis::Z,
            lo: 0.,
            hi: 5.,
            outline: Loop { pieces: Vec::new() },
            voids: Vec::new(),
            named: Some(Named::Slot {
                from: [0.000_000_4, 0.000_000_4],
                to: [10.000_000_4, 0.000_000_4],
                width: 4.000_000_4,
            }),
        };
        let slot_emitted = vec![(&slot, emitted_for(&slot))];
        let r_slot = Run {
            axis: Axis::Z,
            height: 5.,
            up: true,
            pieces: vec![
                Piece::line([10.000_000_4, 2.000_000_6], [0.000_000_4, 2.000_000_6]),
                Piece {
                    start: [10.000_000_4, -2.000_000_2],
                    end: [10.000_000_4, 2.000_000_6],
                    bow: Some(Bow {
                        centre: [10.000_000_4, 0.000_000_4],
                        ccw: true,
                    }),
                    curve: 0,
                },
            ],
            rim_of: None,
        };
        let pts = chain_middles(&r_slot, &slot_emitted);
        assert_eq!(pts.len(), 1); // tangent line + semicircle form one smooth chain
        assert!((pts[0][1] - 2.0).abs() < 1e-12);
        // Semicircle end on its own.
        let r_slot_end = Run {
            axis: Axis::Z,
            height: 5.,
            up: true,
            pieces: vec![Piece {
                start: [10.000_000_4, -2.000_000_2],
                end: [10.000_000_4, 2.000_000_6],
                bow: Some(Bow {
                    centre: [10.000_000_4, 0.000_000_4],
                    ccw: true,
                }),
                curve: 0,
            }],
            rim_of: None,
        };
        let end_pts = chain_middles(&r_slot_end, &slot_emitted);
        assert!((crate::flat::dist(end_pts[0], [10., 0.]) - 2.0).abs() < 1e-12);
        // Degenerate zero-length slot produces a circle.
        let deg_slot = Prism {
            adds: false,
            axis: Axis::Z,
            lo: 0.,
            hi: 5.,
            outline: Loop { pieces: Vec::new() },
            voids: Vec::new(),
            named: Some(Named::Slot {
                from: [1., 2.],
                to: [1., 2.],
                width: 4.,
            }),
        };
        assert_eq!(emitted_for(&deg_slot).pieces.len(), 1);

        // 4. Polygon with large coordinates: snapped midpoint lies exactly on rounded edge.
        let a = [44_623.218_554_4, 22_987.243_515_4];
        let b = [42_535.330_360_4, 22_022.503_710_4];
        let c = [44_338.974_342_4, 18_119.060_565_4];
        let poly = Prism {
            adds: true,
            axis: Axis::Y,
            lo: -1500.,
            hi: 1500.,
            outline: Loop {
                pieces: vec![Piece::line(a, b), Piece::line(b, c), Piece::line(c, a)],
            },
            voids: Vec::new(),
            named: None,
        };
        let poly_emitted = vec![(&poly, emitted_for(&poly))];
        let r_poly = Run {
            axis: Axis::Y,
            height: 1500.,
            up: true,
            pieces: vec![Piece::line(a, b)],
            rim_of: None,
        };
        let pts = chain_middles(&r_poly, &poly_emitted);
        let seg = Piece::line(a.map(tidy), b.map(tidy));
        assert!(
            seg.distance(pts[0]).0 < 1e-10,
            "snapped polygon point off emitted edge: {}",
            seg.distance(pts[0]).0
        );
    }

    #[test]
    fn snap_to_emitted_rejects_perpendicular_crossing_edge_and_checks_cw_arcs() {
        use crate::flat::Loop;

        // Vertical edge on prism A crossing a horizontal query edge right at its midpoint.
        let crossing = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 5.,
            outline: Loop {
                pieces: vec![
                    Piece::line([5., 0.], [5., 10.]),
                    Piece::line([5., 10.], [10., 10.]),
                    Piece::line([10., 10.], [10., 0.]),
                    Piece::line([10., 0.], [5., 0.]),
                ],
            },
            voids: Vec::new(),
            named: None,
        };
        // Actual horizontal edge offset slightly by rounding (3e-7) so crossing edge is closer!
        let target = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 5.,
            outline: Loop {
                pieces: vec![
                    Piece::line([0., 5.000_000_3], [10., 5.000_000_3]),
                    Piece::line([10., 5.000_000_3], [10., 0.]),
                    Piece::line([10., 0.], [0., 0.]),
                    Piece::line([0., 0.], [0., 5.000_000_3]),
                ],
            },
            voids: Vec::new(),
            named: None,
        };
        let emitted = vec![
            (&crossing, emitted_for(&crossing)),
            (&target, emitted_for(&target)),
        ];
        let r = Run {
            axis: Axis::Z,
            height: 5.,
            up: true,
            pieces: vec![Piece::line([0., 5.000_000_3], [10., 5.000_000_3])],
            rim_of: None,
        };
        let pts = chain_middles(&r, &emitted);
        // Must snap to target's rounded horizontal line (y = 5.0), not stay at y = 5.0000003 on crossing.
        assert!((pts[0][1] - 5.0).abs() < 1e-12, "got {:?}", pts[0]);

        // If ONLY the perpendicular crossing prism is present, raw point must not be altered.
        let only_crossing = vec![(&crossing, emitted_for(&crossing))];
        let r_unmatched = Run {
            axis: Axis::Z,
            height: 5.,
            up: true,
            pieces: vec![Piece::line([0., 5.000_000_3], [10.000_000_4, 5.000_000_3])],
            rim_of: None,
        };
        let raw_mid = r_unmatched.pieces[0].at(0.5);
        assert_eq!(chain_middles(&r_unmatched, &only_crossing), vec![raw_mid]);

        // closest_on_piece on CW arc (ccw: false): interior, outside sweep, center, zero-len line.
        let cw_arc = Piece {
            start: [0., 5.],
            end: [5., 0.],
            bow: Some(Bow {
                centre: [0., 0.],
                ccw: false,
            }),
            curve: 0,
        };
        let (d_in, proj_in, int_in) = closest_on_piece(&cw_arc, [4., 4.]);
        assert!(int_in);
        assert!((crate::flat::dist(proj_in, [0., 0.]) - 5.).abs() < 1e-12);
        assert!((d_in - (32_f64.sqrt() - 5.)).abs() < 1e-12);
        let (_, _, int_out) = closest_on_piece(&cw_arc, [-4., -4.]);
        assert!(!int_out);
        let (_, _, int_ctr) = closest_on_piece(&cw_arc, [0., 0.]);
        assert!(!int_ctr);
        let (_, _, int_deg) = closest_on_piece(&Piece::line([1., 1.], [1., 1.]), [1., 1.]);
        assert!(!int_deg);
    }

    #[test]
    fn snap_to_emitted_picks_interior_spline_knot_and_excludes_closed_seam() {
        use crate::flat::Loop;

        // 1. Open spline run (curve = 1) with a tiny stub piece (< JOIN) at the open start.
        let pts: Vec<P2> = (0..=16)
            .map(|k| {
                let a = f64::from(k) * std::f64::consts::FRAC_PI_2 / 16.;
                [10. * a.cos(), 10. * a.sin()]
            })
            .collect();
        let mut pieces: Vec<Piece> = pts
            .windows(2)
            .map(|w| Piece {
                start: w[0],
                end: w[1],
                bow: None,
                curve: 1,
            })
            .collect();
        let mut spline_pieces = vec![Piece {
            start: [pts[0][0], pts[0][1] - 1e-5],
            end: pts[0],
            bow: None,
            curve: 1,
        }];
        spline_pieces.extend(pieces.clone());
        pieces.push(Piece::line(*pts.last().unwrap(), [0., 0.]));
        pieces.push(Piece::line([0., 0.], pts[0]));

        let prism = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 5.,
            outline: Loop { pieces },
            voids: Vec::new(),
            named: None,
        };
        let eo = emitted_for(&prism);
        assert!(!eo.spline_knots.is_empty());
        let emitted = vec![(&prism, eo)];
        let r = Run {
            axis: Axis::Z,
            height: 5.,
            up: true,
            pieces: spline_pieces,
            rim_of: None,
        };
        let picked = chain_middles(&r, &emitted);
        assert_eq!(picked.len(), 1);
        assert!(
            emitted[0].1.spline_knots.contains(&picked[0]),
            "expected an interior spline knot, got {:?}",
            picked[0]
        );
        assert!(!crate::flat::near(picked[0], pts[0]));
        assert!(!crate::flat::near(picked[0], *pts.last().unwrap()));

        // 2. Closed all-spline loop excludes knots[0] (the closed-wire seam).
        let loop_pts: Vec<P2> = (0..24)
            .map(|k| {
                let a = f64::from(k) * std::f64::consts::TAU / 24.;
                [8. * a.cos(), 4. * a.sin()]
            })
            .collect();
        let loop_pieces: Vec<Piece> = (0..loop_pts.len())
            .map(|i| Piece {
                start: loop_pts[i],
                end: loop_pts[(i + 1) % loop_pts.len()],
                bow: None,
                curve: 1,
            })
            .collect();
        let (text, closed_eo) = path_and_geometry(&loop_pieces);
        assert!(
            text.starts_with("spline(["),
            "unexpected closed spline: {text}"
        );
        let seam = loop_pts[0].map(tidy);
        assert!(
            !closed_eo
                .spline_knots
                .iter()
                .any(|k| crate::flat::near(*k, seam)),
            "closed spline_knots should exclude seam {seam:?}"
        );

        // 3. Empty path guard does not panic.
        assert_eq!(path(&[]), "spline([])");

        // 4. A distant run (no prism within JOIN) keeps its raw midpoint unchanged.
        let far = Run {
            axis: Axis::Z,
            height: 5.,
            up: true,
            pieces: vec![Piece::line([100., 100.], [110., 100.])],
            rim_of: None,
        };
        let far_pts = chain_middles(&far, &emitted);
        assert_eq!(far_pts, vec![[105., 100.]]);
    }

    #[test]
    fn path_upgrades_uniformly_to_prevent_tangent_tilt_and_sub_1e8_arc_gap() {
        // Vertical tangent line meeting a tangent arc: if the line's bottom vertex stayed
        // at 6 decimals while the top vertex used 10 decimals, the line would tilt into the arc.
        let x = 17.697_701_438_5;
        let y_arc = 14.568_545_843_4;
        let r = x / 2.;
        let c = [x - r, y_arc];
        let a_end = [c[0] - r * 0.7_f64.cos(), c[1] - r * 0.7_f64.sin()];
        let pieces = vec![
            Piece::line([0., 0.], [x, 0.]),
            Piece::line([x, 0.], [x, y_arc]),
            Piece {
                start: [x, y_arc],
                end: a_end,
                bow: Some(Bow {
                    centre: c,
                    ccw: false,
                }),
                curve: 0,
            },
            Piece::line(a_end, [0., 0.]),
        ];
        let out = path(&pieces);
        let fine_x = number_fine(x);
        assert_eq!(
            out.matches(&fine_x).count(),
            2,
            "tangent line endpoints must share fine x coordinate:\n{out}"
        );
        assert_arcs_equidistant(&out);

        // Closing arc whose 6-decimal radii differ by ~3e-8 (between 1e-8 and 5e-8):
        // must still upgrade so start/end radii match within 1e-9.
        let r0 = 26.586_100_585;
        let p0 = [1.322_499_1, -(r0 * r0 - 1.322_499_1_f64.powi(2)).sqrt()];
        let p1 = [-7.638_663_1, -(r0 * r0 - 7.638_663_1_f64.powi(2)).sqrt()];
        let closing = vec![
            Piece::line(p0, [0., 0.]),
            Piece::line([0., 0.], p1),
            Piece {
                start: p1,
                end: p0,
                bow: Some(Bow {
                    centre: [0., 0.],
                    ccw: true,
                }),
                curve: 0,
            },
        ];
        let (_, eo) = path_and_geometry(&closing);
        let arc_piece = eo.pieces.iter().find(|p| p.bow.is_some()).unwrap();
        let b = arc_piece.bow.unwrap();
        let r_start = crate::flat::dist(arc_piece.start, b.centre);
        let r_end = crate::flat::dist(arc_piece.end, b.centre);
        assert!(
            (r_start - r_end).abs() < 1e-9,
            "closing arc radii mismatch: diff={}",
            (r_start - r_end).abs()
        );

        // An exact curved path whose 6-decimal radii already match within 1e-9 stays at 6 decimals.
        let clean = vec![
            Piece::line([0., 0.], [5., 0.]),
            Piece {
                start: [5., 0.],
                end: [0., 5.],
                bow: Some(Bow {
                    centre: [0., 0.],
                    ccw: true,
                }),
                curve: 0,
            },
            Piece::line([0., 5.], [0., 0.]),
        ];
        assert_eq!(
            path(&clean),
            "path([0, 0], line([5, 0]), arc([0, 5], center: [0, 0], way: ccw), line([0, 0]))"
        );
    }

    #[test]
    fn emits_axis_aligned_and_rotated_ellipses_with_snappable_geometry() {
        let mut sheet = Sheet::default();
        let aligned = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 10.,
            outline: crate::flat::Loop { pieces: Vec::new() },
            voids: Vec::new(),
            named: Some(Named::Ellipse {
                centre: [0., 0.],
                width: 20.,
                height: 12.,
                turn: 0.,
            }),
        };
        let (text, geom) = shape_and_geometry(&mut sheet, &aligned, "base", true);
        assert_eq!(text, "ellipse(base_x, base_y)");
        assert!(sheet.params.contains("param base_x: length = 20"));
        assert!(sheet.params.contains("param base_y: length = 12"));
        assert_eq!(geom.ellipses.len(), 1);
        let ell = geom.ellipses[0];
        let pt = ell.eval(0.7);
        assert!(((pt[0] / 10.).powi(2) + (pt[1] / 6.).powi(2) - 1.).abs() < 1e-12);

        // Non-Z axes use their plane's local axis labels (`y`/`z` and `z`/`x`).
        let mut sheet_x = Sheet::default();
        let aligned_x = Prism {
            axis: Axis::X,
            ..aligned.clone()
        };
        let (text_x, _) = shape_and_geometry(&mut sheet_x, &aligned_x, "side", false);
        assert_eq!(text_x, "ellipse(side_y, side_z)");
        let mut sheet_y = Sheet::default();
        let aligned_y = Prism {
            axis: Axis::Y,
            ..aligned
        };
        let (text_y, _) = shape_and_geometry(&mut sheet_y, &aligned_y, "front", false);
        assert_eq!(text_y, "ellipse(front_x, front_z)");

        // Origin-centered rotated ellipse omits `move(...)`.
        let mut sheet_rot0 = Sheet::default();
        let rotated_origin = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 10.,
            outline: crate::flat::Loop { pieces: Vec::new() },
            voids: Vec::new(),
            named: Some(Named::Ellipse {
                centre: [0., 0.],
                width: 16.,
                height: 8.,
                turn: -30.,
            }),
        };
        let (text_rot0, _) = shape_and_geometry(&mut sheet_rot0, &rotated_origin, "hub", false);
        assert_eq!(text_rot0, "turn(ellipse(hub_major, hub_minor), hub_turn)");
        assert!(sheet_rot0.params.contains("param hub_turn: angle = -30"));

        // Off-center rotated ellipse wraps in `move(..., by: [...])`.
        let mut sheet2 = Sheet::default();
        let rotated = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 10.,
            outline: crate::flat::Loop { pieces: Vec::new() },
            voids: Vec::new(),
            named: Some(Named::Ellipse {
                centre: [3., -4.],
                width: 16.,
                height: 8.,
                turn: 25.,
            }),
        };
        let (text2, geom2) = shape_and_geometry(&mut sheet2, &rotated, "boss", true);
        assert_eq!(
            text2,
            "move(turn(ellipse(boss_major, boss_minor), boss_turn), by: [3, -4])"
        );
        assert!(sheet2.params.contains("param boss_turn: angle = 25"));
        assert_eq!(geom2.ellipses.len(), 1);

        // Analytic snapping on a large 100 mm ellipse lands on the exact curve and nudges
        // off the `th = 0` seam when a chord straddles it.
        let mut sheet_big = Sheet::default();
        let big = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 10.,
            outline: crate::flat::Loop { pieces: Vec::new() },
            voids: Vec::new(),
            named: Some(Named::Ellipse {
                centre: [0., 0.],
                width: 100.,
                height: 60.,
                turn: 0.,
            }),
        };
        let (_, big_geom) = shape_and_geometry(&mut sheet_big, &big, "drum", true);
        let seam_chord = Piece {
            start: [50. * (-0.01_f64).cos(), 30. * (-0.01_f64).sin()],
            end: [50. * 0.01_f64.cos(), 30. * 0.01_f64.sin()],
            bow: None,
            curve: 1,
        };
        let mut loop_pieces = Vec::new();
        for k in 0..64 {
            let a0 = (f64::from(k) - 0.5) * std::f64::consts::TAU / 64.;
            let a1 = (f64::from(k) + 0.5) * std::f64::consts::TAU / 64.;
            loop_pieces.push(Piece {
                start: [50. * a0.cos(), 30. * a0.sin()],
                end: [50. * a1.cos(), 30. * a1.sin()],
                bow: None,
                curve: 1,
            });
        }
        let chain_refs: Vec<&Piece> = loop_pieces.iter().collect();
        let snapped = snap_to_emitted(&chain_refs, &seam_chord, &[&big_geom]);
        assert!(
            ((snapped[0] / 50.).powi(2) + (snapped[1] / 30.).powi(2) - 1.).abs() < 1e-11,
            "snapped point {snapped:?} should lie analytically on the ellipse"
        );
        assert!(
            snapped[1].abs() > 1e-2,
            "snapped point {snapped:?} should nudge off the th=0 seam"
        );
    }

    #[test]
    fn capped_fillet_radius_avoids_six_decimal_overshoot_past_corner_arc() {
        let r_exact = 1.197_028_752_9;
        let arc = Piece {
            start: [0., r_exact],
            end: [r_exact, 0.],
            bow: Some(Bow {
                centre: [r_exact, r_exact],
                ccw: true,
            }),
            curve: 0,
        };
        let base = Prism {
            adds: true,
            axis: Axis::Y,
            lo: 0.,
            hi: 9.,
            outline: crate::flat::Loop { pieces: vec![arc] },
            voids: Vec::new(),
            named: None,
        };
        let eo = EmittedOutline {
            pieces: vec![arc],
            spline_knots: Vec::new(),
            ellipses: Vec::new(),
        };
        let e_same = Edges {
            convex: true,
            round: true,
            along: tidy(r_exact),
            across: tidy(r_exact),
            runs: vec![Run {
                axis: Axis::Y,
                height: 0.,
                up: false,
                pieces: vec![arc],
                rim_of: None,
            }],
        };
        let capped = capped_fillet_radius(&e_same, &[(&base, eo)]);
        assert_eq!(capped, Some(1.197_028_752_9));

        // A genuinely larger fillet radius (not a 6-decimal rounding artefact) is untouched.
        let eo2 = EmittedOutline {
            pieces: vec![arc],
            spline_knots: Vec::new(),
            ellipses: Vec::new(),
        };
        let e_bigger = Edges {
            along: 1.5,
            across: 1.5,
            ..e_same.clone()
        };
        assert_eq!(capped_fillet_radius(&e_bigger, &[(&base, eo2)]), None);

        // An arc radius >= rounded_r is untouched.
        let eo3 = EmittedOutline {
            pieces: vec![arc],
            spline_knots: Vec::new(),
            ellipses: Vec::new(),
        };
        let e_smaller = Edges {
            along: 1.197028,
            across: 1.197028,
            ..e_same
        };
        assert_eq!(capped_fillet_radius(&e_smaller, &[(&base, eo3)]), None);

        // Clean `Named::Rect { corner: 1.2 }` at a non-zero centre where `10.0 - 8.8` loses 1 ULP
        // must keep clean `1.2` rather than capping to `1.1999999999`.
        let mut rect_sheet = Sheet::default();
        let rect_prism = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 5.,
            outline: crate::flat::Loop { pieces: Vec::new() },
            voids: Vec::new(),
            named: Some(Named::Rect {
                centre: [0., 0.],
                width: 20.,
                height: 20.,
                corner: 1.2,
                turn: 0.,
            }),
        };
        let (_, rect_eo) = shape_and_geometry(&mut rect_sheet, &rect_prism, "base", true);
        let rect_arc = rect_eo
            .pieces
            .iter()
            .find(|p| p.bow.is_some())
            .copied()
            .unwrap();
        let e_clean = Edges {
            convex: true,
            round: true,
            along: 1.2,
            across: 1.2,
            runs: vec![Run {
                axis: Axis::Z,
                height: 5.,
                up: true,
                pieces: vec![rect_arc],
                rim_of: Some(0),
            }],
        };
        assert_eq!(
            capped_fillet_radius(&e_clean, &[(&rect_prism, rect_eo)]),
            None
        );

        // End-to-end `block()` with a whole-rim fillet (`rim_of: Some(0)`) still populates
        // `emitted_prisms` and caps the rounded radius at the 10-decimal corner arc radius
        // when a tilted edge forces 10-decimal `path_and_geometry` output.
        let r0 = 1.197_028_752_9;
        let tilt = 0.062_652_577_4_f64;
        let (st, ct) = (tilt, (1. - tilt * tilt).sqrt());
        let c_r = [11.169_534_465_4, 1.900_562_725_7];
        let c_l = [r0, 1.274_529_633_7];
        let p_fl = [c_l[0] + r0 * st, c_l[1] - r0 * ct];
        let p_fr = [c_r[0] + r0 * st, c_r[1] - r0 * ct];
        let full_outline = crate::flat::Loop {
            pieces: vec![
                Piece::line(p_fl, p_fr),
                Piece {
                    start: p_fr,
                    end: [c_r[0] + r0, c_r[1]],
                    bow: Some(Bow {
                        centre: c_r,
                        ccw: true,
                    }),
                    curve: 0,
                },
                Piece::line([c_r[0] + r0, c_r[1]], [c_r[0] + r0, 6.666]),
                Piece::line([c_r[0] + r0, 6.666], [0., 6.666]),
                Piece::line([0., 6.666], [0., c_l[1]]),
                Piece {
                    start: [0., c_l[1]],
                    end: p_fl,
                    bow: Some(Bow {
                        centre: c_l,
                        ccw: true,
                    }),
                    curve: 0,
                },
            ],
        };
        let b = Block {
            solids: vec![Prism {
                adds: true,
                axis: Axis::Z,
                lo: 0.,
                hi: 5.,
                outline: full_outline.clone(),
                voids: Vec::new(),
                named: None,
            }],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: vec![Edges {
                convex: true,
                round: true,
                along: tidy(r0),
                across: tidy(r0),
                runs: vec![Run {
                    axis: Axis::Z,
                    height: 5.,
                    up: true,
                    pieces: full_outline.pieces,
                    rim_of: Some(0),
                }],
            }],
            cuts: Vec::new(),
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [0., 0., 0.],
            hi: [10., 10., 5.],
        };
        let mut out = String::new();
        block(&mut out, &b);
        assert!(
            out.contains("param rounds_r: length = 1.1970287528") && !out.contains("1.197029"),
            "whole-rim fillet should cap radius past 10-decimal corner arc:\n{out}"
        );
    }

    #[test]
    fn emits_trim_outline_and_avoids_undefined_rect_params_with_polygon_base() {
        let poly = crate::flat::Loop {
            pieces: vec![
                Piece::line([0., 0.], [10., 0.]),
                Piece::line([10., 0.], [8., 6.]),
                Piece::line([8., 6.], [0., 6.]),
                Piece::line([0., 6.], [0., 0.]),
            ],
        };
        // 1. Polygon base + Trim::Cylinder touching a bbox side must not emit undefined
        //    `base_x` / `base_y` formulas.
        let b_mixed = Block {
            solids: vec![Prism {
                adds: true,
                axis: Axis::Z,
                lo: 0.,
                hi: 10.,
                outline: poly.clone(),
                voids: Vec::new(),
                named: None,
            }],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: vec![
                Trim::Cylinder {
                    axis: Axis::Z,
                    centre: [5., 3.],
                    diameter: 10.,
                },
                Trim::Outline {
                    axis: Axis::Y,
                    outline: poly.clone(),
                },
            ],
            edges: Vec::new(),
            cuts: Vec::new(),
            cut_edges: Vec::new(),
            crowns: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [0., 0., 0.],
            hi: [10., 6., 10.],
        };
        let mut out_mixed = String::new();
        block(&mut out_mixed, &b_mixed);
        assert!(
            !out_mixed.contains("base_x") && !out_mixed.contains("base_y"),
            "polygon base must not produce base_x/base_y formulas:\n{out_mixed}"
        );
        assert!(
            out_mixed.contains("sketch trim_plan on xz(0) { outline = polygon(")
                && out_mixed.contains("trim = cut(trim_plan, outside: true)"),
            "expected Trim::Outline emission:\n{out_mixed}"
        );

        // 2. Rounded box + two Trim::Outlines emits `base_edges` fillet before `trim_1`/`trim_2`.
        let rect = crate::flat::Loop {
            pieces: vec![
                Piece::line([0., 0.], [10., 0.]),
                Piece::line([10., 0.], [10., 10.]),
                Piece::line([10., 10.], [0., 10.]),
                Piece::line([0., 10.], [0., 0.]),
            ],
        };
        let b_rounded = Block {
            solids: vec![Prism {
                adds: true,
                axis: Axis::Z,
                lo: 0.,
                hi: 10.,
                outline: rect,
                voids: Vec::new(),
                named: Some(Named::Rect {
                    centre: [5., 5.],
                    width: 10.,
                    height: 10.,
                    corner: 0.,
                    turn: 0.,
                }),
            }],
            rounded: Some(1.),
            trims: vec![
                Trim::Outline {
                    axis: Axis::X,
                    outline: poly.clone(),
                },
                Trim::Outline {
                    axis: Axis::Y,
                    outline: poly,
                },
            ],
            ..b_mixed
        };
        let mut out_rounded = String::new();
        block(&mut out_rounded, &b_rounded);
        let pos_edges = out_rounded.find("base_edges = fillet").unwrap();
        let pos_trim1 = out_rounded
            .find("trim_1 = cut(trim_1_plan, outside: true)")
            .unwrap();
        let pos_trim2 = out_rounded
            .find("trim_2 = cut(trim_2_plan, outside: true)")
            .unwrap();
        assert!(pos_edges < pos_trim1 && pos_trim1 < pos_trim2);
    }

    #[test]
    fn emits_stacked_lofts_reusing_shared_sections_and_names_cuts_cleanly() {
        let s0 = vec![[-10., -10.], [10., -10.], [10., 10.], [-10., 10.]];
        let s1 = vec![
            [-12.1234567891, -12.],
            [12.1234567891, -12.],
            [12., 12.],
            [-12., 12.],
        ];
        let s2 = vec![[-8., -8.], [8., -8.], [8., 8.], [-8., 8.]];
        let cut_outline = crate::flat::Loop {
            pieces: vec![
                Piece::line([-2., 5.], [2., 5.]),
                Piece::line([2., 5.], [2., 15.]),
                Piece::line([2., 15.], [-2., 15.]),
                Piece::line([-2., 15.], [-2., 5.]),
            ],
        };
        let b = Block {
            solids: Vec::new(),
            lofts: vec![
                crate::loft::Loft {
                    axis: Axis::Z,
                    lo: 0.,
                    hi: 10.,
                    bottom: s0,
                    top: s1.clone(),
                },
                crate::loft::Loft {
                    axis: Axis::Z,
                    lo: 10.,
                    hi: 20.,
                    bottom: s1,
                    top: s2,
                },
            ],
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts: vec![Prism {
                adds: false,
                axis: Axis::Y,
                lo: -12.,
                hi: 4.,
                outline: cut_outline,
                voids: Vec::new(),
                named: None,
            }],
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [-12.1234567891, -12., 0.],
            hi: [12.1234567891, 12., 20.],
        };
        let mut out = String::new();
        block(&mut out, &b);
        assert!(
            out.contains("sketch loft_section_0 on xy(0)")
                && out.contains("sketch loft_section_1 on xy(10)")
                && out.contains("sketch loft_section_2 on xy(20)")
                && !out.contains("loft_section_3"),
            "expected 3 shared loft sections:\n{out}"
        );
        assert!(
            out.contains("loft_1 = loft([loft_section_0, loft_section_1])")
                && out.contains("loft_2 = loft([loft_section_1, loft_section_2])"),
            "expected chained pairwise loft calls:\n{out}"
        );
        assert!(
            out.contains("-12.1234567891"),
            "expected 10-decimal precision for planar loft vertices:\n{out}"
        );
        assert!(
            !out.contains("base = cut("),
            "cut on loft-only block must not be named `base`:\n{out}"
        );
        assert!(
            out.contains("param pocket_y: length = 16 \"Pocket depth\"\n\n  sketch loft_section_0"),
            "expected blank line between params and first loft sketch:\n{out}"
        );

        // Single-band Y-axis loft emits `body = loft(...)` with negated `xz(...)` planes.
        let b_y = Block {
            solids: Vec::new(),
            lofts: vec![crate::loft::Loft {
                axis: Axis::Y,
                lo: -10.,
                hi: 15.,
                bottom: vec![[-5., -5.], [5., -5.], [5., 5.], [-5., 5.]],
                top: vec![[-3., -3.], [3., -3.], [3., 3.], [-3., 3.]],
            }],
            cuts: Vec::new(),
            lo: [-5., -10., -5.],
            hi: [5., 15., 5.],
            ..b
        };
        let mut out_y = String::new();
        block(&mut out_y, &b_y);
        assert!(
            out_y.contains("sketch loft_section_0 on xz(10)")
                && out_y.contains("sketch loft_section_1 on xz(-15)")
                && out_y.contains("body = loft([loft_section_0, loft_section_1])")
                && !out_y.starts_with("\n\n"),
            "expected clean single-band Y-axis loft with xz sign flip:\n{out_y}"
        );
    }

    #[test]
    fn emits_hollow_prism_as_subtracted_sketch_shapes() {
        let sq = |half: f64| Loop {
            pieces: vec![
                Piece::line([-half, -half], [half, -half]),
                Piece::line([half, -half], [half, half]),
                Piece::line([half, half], [-half, half]),
                Piece::line([-half, half], [-half, -half]),
            ],
        };
        let outer = sq(10.);
        let inner = sq(6.);
        let b = Block {
            solids: vec![Prism {
                adds: true,
                axis: Axis::Z,
                lo: 0.,
                hi: 8.,
                named: outer.named(),
                outline: outer.clone(),
                voids: vec![inner.clone()],
            }],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts: vec![Prism {
                adds: false,
                axis: Axis::Z,
                lo: 5.,
                hi: 9.,
                named: outer.named(),
                outline: outer,
                voids: vec![inner],
            }],
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [-10., -10., 0.],
            hi: [10., 10., 8.],
        };
        let mut out = String::new();
        block(&mut out, &b);
        assert!(
            out.contains("outline = rect(base_x, base_y) - rect(base_inner_x, base_inner_y)")
                && out.contains("base = extrude(base_plan, base_z)"),
            "expected hollow extrude emission:\n{out}"
        );
        assert!(
            out.contains(
                "outline = rect(pocket_x, pocket_y) - rect(pocket_inner_x, pocket_inner_y)"
            ) && out.contains("pocket = cut(pocket_plan, depth: pocket_z)"),
            "expected annular pocket cut emission:\n{out}"
        );

        // Multi-void (`a - b - c`) and CW-wound unnamed triangle void normalized to CCW.
        let cw_tri = Loop {
            pieces: vec![
                Piece::line([-7., -7.], [-7., -3.]),
                Piece::line([-7., -3.], [-3., -7.]),
                Piece::line([-3., -7.], [-7., -7.]),
            ],
        };
        assert!(cw_tri.area() < 0.);
        let mut b_multi = b;
        b_multi.cuts.clear();
        b_multi.solids[0].voids = vec![cw_tri, sq(2.)];
        let mut out_m = String::new();
        block(&mut out_m, &b_multi);
        assert!(
            out_m.contains(
                "outline = rect(base_x, base_y) - polygon([[-7, -7], [-3, -7], [-7, -3]]) - rect(base_inner_2_x, base_inner_2_y)"
            ),
            "expected CCW-normalized polygon and indexed multi-void subtraction:\n{out_m}"
        );
    }

    #[test]
    fn emits_turned_with_voids_as_subtracted_paths() {
        let rect = |r0: f64, t0: f64, r1: f64, t1: f64| Loop {
            pieces: vec![
                Piece::line([r0, t0], [r1, t0]),
                Piece::line([r1, t0], [r1, t1]),
                Piece::line([r1, t1], [r0, t1]),
                Piece::line([r0, t1], [r0, t0]),
            ],
        };
        let cw_void = Loop {
            pieces: vec![
                Piece::line([15., 10.], [15., 30.]),
                Piece::line([15., 30.], [25., 30.]),
                Piece::line([25., 30.], [25., 10.]),
                Piece::line([25., 10.], [15., 10.]),
            ],
        };
        assert!(cw_void.area() < 0.);
        let b = Block {
            solids: Vec::new(),
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts: Vec::new(),
            cut_edges: Vec::new(),
            turned: vec![Turned {
                adds: true,
                axis: Axis::Z,
                centre: [0., 0.],
                outline: rect(10., 0., 30., 40.),
                voids: vec![cw_void],
            }],
            holes: Vec::new(),
            lo: [-30., -30., 0.],
            hi: [30., 30., 40.],
        };
        let mut out = String::new();
        block(&mut out, &b);
        assert!(
            out.contains("outline = path([10, 0], line([30, 0]), line([30, 40]), line([10, 40]), line([10, 0])) - path([15, 10], line([25, 10]), line([25, 30]), line([15, 30]), line([15, 10]))"),
            "expected CCW-normalized turned void subtraction:\n{out}"
        );
        assert!(out.contains("knob = revolve(knob_half, axis: y)"));

        // Axis::X with offset centre (`at: 5`), void, and curved arc: `place` reflects
        // `(r, t) -> (t, shift + r)`, so `to_2d` must reverse to keep both emitted paths CCW
        // and preserve the arc's midpoint curvature.
        let x_dome = Loop {
            pieces: vec![
                Piece::line([0., 0.], [10., 0.]),
                Piece {
                    curve: 0,
                    start: [10., 0.],
                    end: [0., 10.],
                    bow: Some(Bow {
                        centre: [0., 0.],
                        ccw: true,
                    }),
                },
                Piece::line([0., 10.], [0., 0.]),
            ],
        };
        let x_void = rect(2., 1., 6., 4.);
        let bx = Block {
            turned: vec![Turned {
                adds: true,
                axis: Axis::X,
                centre: [3., 5.],
                outline: x_dome,
                voids: vec![x_void],
            }],
            ..b
        };
        let mut out_x = String::new();
        block(&mut out_x, &bx);
        // Emitted X-axis outer dome and void are both CCW in `(t, shift + r)`.
        assert!(
            out_x.contains("sketch knob_half on xz(-3) { outline = path([0, 5], line([10, 5]), arc([0, 15], center: [0, 5], way: ccw), line([0, 5])) - path([1, 7], line([4, 7]), line([4, 11]), line([1, 11]), line([1, 7])) }"),
            "expected CCW Axis::X revolved dome with void and offset:\n{out_x}"
        );
        assert!(out_x.contains("knob = revolve(knob_half, axis: x, at: 5)"));
    }

    #[test]
    fn emits_block_tubes_with_diameter_wall_and_bend_params() {
        let b = Block {
            solids: Vec::new(),
            lofts: Vec::new(),
            tubes: vec![
                crate::tube::Tube::new(
                    vec![[0., 0., 0.], [20., 0., 0.], [20., 15., 0.]],
                    8.,
                    None,
                    6.,
                ),
                crate::tube::Tube::new(
                    vec![[0., 40., 0.], [20., 40., 0.], [20., 55., 0.]],
                    10.,
                    Some(2.),
                    7.,
                ),
            ],
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts: Vec::new(),
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [0., -5., -5.],
            hi: [25., 60., 5.],
        };
        let mut out = String::new();
        block(&mut out, &b);
        assert!(out.contains("param tube_1_d: length = 8"));
        assert!(out.contains("param tube_1_bend: length = 6"));
        assert!(out.contains("tube_1 = tube(along: [[0, 0, 0], [20, 0, 0], [20, 15, 0]], d: tube_1_d, bend: tube_1_bend)"));
        assert!(out.contains("param tube_2_d: length = 10"));
        assert!(out.contains("param tube_2_wall: length = 2"));
        assert!(out.contains("param tube_2_bend: length = 7"));
        assert!(out.contains("tube_2 = tube(along: [[0, 40, 0], [20, 40, 0], [20, 55, 0]], d: tube_2_d, bend: tube_2_bend, wall: tube_2_wall)"));

        // Single tube uses unnumbered `tube` identifier.
        let b_one = Block {
            tubes: vec![crate::tube::Tube::new(
                vec![[0., 0., 0.], [20., 0., 0.], [20., 15., 0.]],
                8.,
                None,
                6.,
            )],
            ..b
        };
        let mut out_one = String::new();
        block(&mut out_one, &b_one);
        assert!(out_one.contains("param tube_d: length = 8"));
        assert!(out_one.contains("param tube_bend: length = 6"));
        assert!(out_one.contains(
            "tube = tube(along: [[0, 0, 0], [20, 0, 0], [20, 15, 0]], d: tube_d, bend: tube_bend)"
        ));
    }

    #[test]
    fn prune_unused_lets_drops_dead_bindings_and_inlines_single_use_literals() {
        let raw = "\
  let base_lo = -190
  let base_hi = base_lo + base_x
  sketch base_plan on yz(base_lo) { outline = circle(d: base_d) }
  base = extrude(base_plan, base_x)

  sketch bore_plan on yz(base_hi) { outline = circle(d: bore_d) }
  bore = cut(bore_plan)

  let pocket_lo = -85
  let pocket_hi = pocket_lo + pocket_y
  sketch pocket_plan on xz(-pocket_lo) { outline = rect(pocket_x, pocket_z) }
  pocket = cut(pocket_plan, depth: pocket_y)

  let boss_lo = 79
  let boss_hi = boss_lo + boss_z
  sketch boss_plan on xy(boss_lo) { outline = circle(d: boss_d) }
  boss = extrude(boss_plan, boss_z)

  let zero_lo = 0
  sketch zero_plan on xz(-zero_lo) { outline = circle(d: zero_d) }

  let dead_a = 12
  let dead_b = dead_a + 4
  // comment mentioning dead_b must not keep it alive
";
        let pruned = prune_unused_lets(raw);
        // `base_lo` and `base_hi` stay because `base_lo` is referenced twice and `base_hi` once.
        assert!(pruned.contains("let base_lo = -190"));
        assert!(pruned.contains("let base_hi = base_lo + base_x"));
        // Unused `pocket_hi`, `boss_hi`, `dead_a`, `dead_b` are dropped.
        assert!(!pruned.contains("pocket_hi"));
        assert!(!pruned.contains("boss_hi"));
        assert!(!pruned.contains("dead_a"));
        assert!(!pruned.contains("let dead_b"));
        // Single-use bare literals are inlined cleanly, including negated `xz(-pocket_lo)`.
        assert!(!pruned.contains("let pocket_lo"));
        assert!(pruned.contains("sketch pocket_plan on xz(85)"));
        assert!(!pruned.contains("let boss_lo"));
        assert!(pruned.contains("sketch boss_plan on xy(79)"));
        assert!(!pruned.contains("let zero_lo"));
        assert!(pruned.contains("sketch zero_plan on xz(0)"));
        // Non-Partdown floats (`+5`, `NaN`) and negative rhs after `+`/`-` are NOT inlined.
        let edge_raw = "\
  let pos_plus = +5
  sketch p1 on xz(-pos_plus) { outline = circle(d: 2) }
  let neg_v = -10
  foo = extrude(p1, base_hi - neg_v)
  let zero_let = 0
  let next_hi = zero_let + base_y
  bar = extrude(p1, next_hi)
";
        let edge_pruned = prune_unused_lets(edge_raw);
        assert!(edge_pruned.contains("let pos_plus = +5"));
        assert!(edge_pruned.contains("let neg_v = -10"));
        assert!(edge_pruned.contains("let zero_let = 0"));
    }

    #[test]
    fn places_emits_row_for_collinear_holes_and_list_for_pairs() {
        let mut sheet = Sheet::default();
        // Horizontal 4-hole row -> `row(...)`.
        assert_eq!(
            places(
                &mut sheet,
                &[[30., 5.], [0., 5.], [20., 5.], [10., 5.]],
                "holes"
            ),
            "row(from: [0, 5], to: [30, 5], count: 4)"
        );
        // Diagonal 3-hole row -> `row(...)`.
        assert_eq!(
            places(&mut sheet, &[[20., 15.], [0., 5.], [10., 10.]], "holes"),
            "row(from: [0, 5], to: [20, 15], count: 3)"
        );
        // Long row with cumulative drift > JOIN at middle hole must NOT collapse into `row(...)`.
        let drifting: Vec<P2> = (0..11)
            .map(|k| {
                // First 5 gaps are 10.0006, last 5 gaps are 9.9994 -> middle drifts by 0.003 > JOIN.
                let x = if k <= 5 {
                    k as f64 * 10.0006
                } else {
                    5. * 10.0006 + (k - 5) as f64 * 9.9994
                };
                [x, 0.]
            })
            .collect();
        let drifted = places(&mut sheet, &drifting, "holes");
        assert!(
            !drifted.starts_with("row("),
            "cumulative drift should reject row(): {drifted}"
        );
        // 2-hole pair -> plain list (no dummy `step: 1` grid).
        assert_eq!(
            places(&mut sheet, &[[0., 0.], [20., 0.]], "holes"),
            "[[0, 0], [20, 0]]"
        );
        assert!(sheet.params.is_empty());
        // 2x2 grid -> `grid(...)`.
        let g = places(
            &mut sheet,
            &[[0., 0.], [10., 0.], [0., 20.], [10., 20.]],
            "bolts",
        );
        assert_eq!(
            g,
            "grid(center: [5, 10], count: [2, 2], step: [bolts_across_step, bolts_up_step])"
        );
    }

    #[test]
    fn wraps_long_paths_polygons_and_edge_calls() {
        // Short 4-step path stays on one line.
        let short_steps: Vec<String> = vec![
            "line([10, 0])".into(),
            "line([10, 10])".into(),
            "line([0, 10])".into(),
            "line([0, 0])".into(),
        ];
        let short_p = format_path("[0, 0]", &short_steps);
        assert!(!short_p.contains('\n'));

        // Long 6-step path wraps cleanly onto indented lines with no trailing comma.
        let long_steps: Vec<String> = (1..=6)
            .map(|k| format!("arc([{k}0.123456, 0], center: [{k}0.123456, 5], way: ccw)"))
            .collect();
        let long_p = format_path("[0, 0]", &long_steps);
        assert!(long_p.starts_with("path(\n      [0, 0],\n      arc("));
        assert!(long_p.ends_with("\n    )"));
        assert!(!long_p.contains(",\n    )"));

        // Long 8-point polygon wraps 4 points per line.
        let pts: Vec<String> = (0..8)
            .map(|k| format!("[{k}0.123456, {k}0.654321]"))
            .collect();
        let poly = format_point_list("polygon", &pts);
        assert!(poly.starts_with("polygon([\n      "));
        assert_eq!(poly.lines().count(), 4);

        // 4 long edge terms wrap onto continuation `+` lines.
        let terms: Vec<String> = (1..=4)
            .map(|k| format!("edges(near: [{k}0.123456, 90.9, base_hi])"))
            .collect();
        let mut body = String::new();
        write_edge_call(&mut body, "chamfers", "chamfer", &terms, "chamfers_size");
        assert!(body.contains("chamfers = chamfer(\n    edges(near: [10.123456"));
        assert!(body.contains("\n      + edges(near: [20.123456"));
        assert!(body.contains(",\n    chamfers_size\n  )"));
    }

    #[test]
    fn emits_repeat_for_congruent_prisms_and_respects_order_and_rim_guards() {
        let circle_prism = |cx: f64, cy: f64, d: f64, lo: f64, hi: f64, adds: bool| {
            let r = d / 2.;
            let start = [cx + r, cy];
            let outline = Loop {
                pieces: vec![Piece {
                    start,
                    end: start,
                    bow: Some(Bow {
                        centre: [cx, cy],
                        ccw: adds,
                    }),
                    curve: 0,
                }],
            };
            Prism {
                adds,
                axis: Axis::Z,
                lo,
                hi,
                outline,
                voids: Vec::new(),
                named: Some(Named::Circle {
                    centre: [cx, cy],
                    diameter: d,
                }),
            }
        };
        let rect_prism = |cx: f64, cy: f64, w: f64, h: f64, lo: f64, hi: f64, adds: bool| {
            let (hx, hy) = (w / 2., h / 2.);
            let pts = [
                [cx - hx, cy - hy],
                [cx + hx, cy - hy],
                [cx + hx, cy + hy],
                [cx - hx, cy + hy],
            ];
            let outline = Loop {
                pieces: (0..4)
                    .map(|i| Piece::line(pts[i], pts[(i + 1) % 4]))
                    .collect(),
            };
            Prism {
                adds,
                axis: Axis::Z,
                lo,
                hi,
                outline,
                voids: Vec::new(),
                named: Some(Named::Rect {
                    centre: [cx, cy],
                    width: w,
                    height: h,
                    corner: 0.,
                    turn: 0.,
                }),
            }
        };

        // 3 identical circular bosses in a row -> one `repeat(circle(...), at: row(...))`
        // + 6 identical circular pockets in a ring -> `repeat(circle(...), at: ring(...))` (not spin).
        let base = rect_prism(0., 0., 140., 80., 0., 10., true);
        let mut cuts = vec![
            circle_prism(-46., 0., 34., 10., 27., true),
            circle_prism(0., 0., 34., 10., 27., true),
            circle_prism(46., 0., 34., 10., 27., true),
        ];
        for k in 0..6 {
            let a = (k as f64) * std::f64::consts::TAU / 6.;
            cuts.push(circle_prism(
                25. * a.cos(),
                25. * a.sin(),
                6.,
                5.,
                10.,
                false,
            ));
        }
        let b = Block {
            solids: vec![base.clone()],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts,
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [-70., -40., 0.],
            hi: [70., 40., 27.],
        };
        let mut out = String::new();
        block(&mut out, &b);
        assert!(
            out.contains(
                "repeat(circle(d: bosses_d), at: row(from: [-46, 0], to: [46, 0], count: 3))"
            ),
            "expected row repeat:\n{out}"
        );
        assert!(
            out.contains("repeat(circle(d: bores_d), at: ring(center: [0, 0], d: bores_ring_d, count: 6, start: 0 deg))"),
            "expected ring repeat for circles:\n{out}"
        );

        // Order safety: an overlapping opposite-sign cut between two identical bosses blocks grouping.
        let blocked = Block {
            cuts: vec![
                circle_prism(-20., 0., 10., 10., 20., true),
                rect_prism(20., 0., 12., 12., 10., 20., false), // overlaps second boss!
                circle_prism(20., 0., 10., 10., 20., true),
            ],
            ..b.clone()
        };
        let mut out_blocked = String::new();
        block(&mut out_blocked, &blocked);
        assert!(
            !out_blocked.contains("repeat("),
            "overlapping opposite-sign cut must block grouping:\n{out_blocked}"
        );

        // `rim_of` protection: a boss referenced by `cut_edges` must not be merged into a pattern.
        let protected_block = Block {
            cuts: vec![
                circle_prism(-20., 0., 10., 10., 20., true),
                circle_prism(20., 0., 10., 10., 20., true),
            ],
            cut_edges: vec![Edges {
                convex: true,
                round: false,
                along: 1.,
                across: 1.,
                runs: vec![Run {
                    axis: Axis::Z,
                    height: 20.,
                    up: true,
                    pieces: Vec::new(),
                    rim_of: Some(1), // refers to cuts[0] (offset by solids.len() = 1)
                }],
            }],
            ..b
        };
        let mut out_prot = String::new();
        block(&mut out_prot, &protected_block);
        assert!(
            !out_prot.contains("repeat("),
            "rim_of-referenced prism must not be grouped:\n{out_prot}"
        );
    }

    #[test]
    fn emits_spin_for_radial_rotated_pockets_including_turned_and_offset() {
        let make_rect = |cx: f64, cy: f64, w: f64, h: f64| {
            let (hx, hy) = (w / 2., h / 2.);
            let pts = [
                [cx - hx, cy - hy],
                [cx + hx, cy - hy],
                [cx + hx, cy + hy],
                [cx - hx, cy + hy],
            ];
            Loop {
                pieces: (0..4)
                    .map(|i| Piece::line(pts[i], pts[(i + 1) % 4]))
                    .collect(),
            }
        };
        let base_outline = make_rect(0., 0., 200., 200.);
        let base = Prism {
            adds: true,
            axis: Axis::Z,
            lo: 0.,
            hi: 10.,
            outline: base_outline,
            voids: Vec::new(),
            named: Some(Named::Rect {
                centre: [0., 0.],
                width: 200.,
                height: 200.,
                corner: 0.,
                turn: 0.,
            }),
        };

        // 1. 10 radial 38x9 pockets at r=46 around [0, 0] + 1 unrelated square pocket at same depth.
        let seed_rect = make_rect(46., 0., 38., 9.);
        let mut cuts: Vec<Prism> = (0..10)
            .map(|k| {
                let ang = (k as f64) * std::f64::consts::TAU / 10.;
                let l = rotate_loop(&seed_rect, [0., 0.], ang);
                let named = l.named();
                Prism {
                    adds: false,
                    axis: Axis::Z,
                    lo: 5.,
                    hi: 10.,
                    outline: l,
                    voids: Vec::new(),
                    named,
                }
            })
            .collect();
        let extra = make_rect(0., 0., 12., 12.);
        let extra_named = extra.named();
        cuts.push(Prism {
            adds: false,
            axis: Axis::Z,
            lo: 5.,
            hi: 10.,
            outline: extra,
            voids: Vec::new(),
            named: extra_named,
        });
        let b = Block {
            solids: vec![base.clone()],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            rounded: None,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts,
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [-100., -100., 0.],
            hi: [100., 100., 10.],
        };
        let mut out = String::new();
        block(&mut out, &b);
        assert!(
            out.contains("spin(rect(pockets_x, pockets_y, center: [46, 0]), count: 10)"),
            "expected spin(rect, count: 10):\n{out}"
        );
        assert!(
            out.contains("rect(pocket_x, pocket_y)"),
            "unrelated pocket should remain separate:\n{out}"
        );

        // 2. 6 radial 10x4 pockets starting at 30 deg around offset center [10, -5]:
        // the 90 deg member is axis-aligned, so it avoids `turn(...)` altogether!
        let off = [10., -5.];
        let seed2 = make_rect(off[0] + 20., off[1], 10., 4.);
        let cuts2: Vec<Prism> = (0..6)
            .map(|k| {
                let ang = (30.0 + (k as f64) * 60.0).to_radians();
                let l = rotate_loop(&seed2, off, ang);
                let named = l.named();
                Prism {
                    adds: false,
                    axis: Axis::Z,
                    lo: 6.,
                    hi: 10.,
                    outline: l,
                    voids: Vec::new(),
                    named,
                }
            })
            .collect();
        let b2 = Block {
            cuts: cuts2,
            ..b.clone()
        };
        let mut out2 = String::new();
        block(&mut out2, &b2);
        assert!(
            out2.contains(
                "move(spin(rect(pockets_x, pockets_y, center: [0, 20]), count: 6), by: [10, -5])"
            ),
            "expected axis-aligned 90-deg member without turn:\n{out2}"
        );

        // 3. 6 radial 10x4 pockets starting at 15 deg around [10, -5] (no axis-aligned member)
        // recovers `turn(rect(..., center: [20, 0]), 15 deg)` inside `spin`.
        let cuts3: Vec<Prism> = (0..6)
            .map(|k| {
                let ang = (15.0 + (k as f64) * 60.0).to_radians();
                let l = rotate_loop(&seed2, off, ang);
                let named = l.named();
                Prism {
                    adds: false,
                    axis: Axis::Z,
                    lo: 6.,
                    hi: 10.,
                    outline: l,
                    voids: Vec::new(),
                    named,
                }
            })
            .collect();
        let b3 = Block { cuts: cuts3, ..b };
        let mut out3 = String::new();
        block(&mut out3, &b3);
        assert!(
            out3.contains(
                "move(spin(turn(rect(pockets_x, pockets_y, center: [20, 0]), 15 deg), count: 6), by: [10, -5])"
            ),
            "expected offset turned spin:\n{out3}"
        );
    }

    #[test]
    fn grouped_prism_holes_lower_to_frame_and_asym_chamfer_protects_capped_prism() {
        let make_rect = |cx: f64, cy: f64, w: f64, h: f64| -> Loop {
            let (x0, x1) = (cx - w / 2., cx + w / 2.);
            let (y0, y1) = (cy - h / 2., cy + h / 2.);
            Loop {
                pieces: vec![
                    Piece {
                        start: [x0, y0],
                        end: [x1, y0],
                        bow: None,
                        curve: 0,
                    },
                    Piece {
                        start: [x1, y0],
                        end: [x1, y1],
                        bow: None,
                        curve: 0,
                    },
                    Piece {
                        start: [x1, y1],
                        end: [x0, y1],
                        bow: None,
                        curve: 0,
                    },
                    Piece {
                        start: [x0, y1],
                        end: [x0, y0],
                        bow: None,
                        curve: 0,
                    },
                ],
            }
        };
        let mk_prism = |adds: bool, cx: f64, cy: f64, w: f64, h: f64, lo: f64, hi: f64| {
            let l = make_rect(cx, cy, w, h);
            let named = l.named();
            Prism {
                adds,
                axis: Axis::Z,
                lo,
                hi,
                outline: l,
                voids: Vec::new(),
                named,
            }
        };
        // 1. Two identical pockets with identical holes on their floors: pockets fold into
        // `repeat(...)`, and the two holes lower from `Mouth::Floor` to `Mouth::Open` and
        // merge into one `holes = hole(holes_mouth, at: [[...], [...]], ...)` without
        // emitting an ambiguous `pockets.floor` selector.
        let b = Block {
            solids: vec![mk_prism(true, 40., 20., 80., 40., 0., 20.)],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            trims: Vec::new(),
            crowns: Vec::new(),
            rounded: None,
            edges: Vec::new(),
            cuts: vec![
                mk_prism(false, 20., 20., 24., 24., 14., 20.),
                mk_prism(false, 60., 20., 24., 24., 14., 20.),
            ],
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: vec![
                Holes {
                    mouth: Mouth::Floor { of: 1 },
                    into: [0., 0., -1.],
                    at: vec![[20., 20., 14.]],
                    diameter: 8.,
                    depth: None,
                    counterbore: None,
                    countersink: None,
                    point: None,
                },
                Holes {
                    mouth: Mouth::Floor { of: 2 },
                    into: [0., 0., -1.],
                    at: vec![[60., 20., 14.]],
                    diameter: 8.,
                    depth: None,
                    counterbore: None,
                    countersink: None,
                    point: None,
                },
            ],
            lo: [0., 0., 0.],
            hi: [80., 40., 20.],
        };
        let mut out = String::new();
        block(&mut out, &b);
        assert!(
            out.contains("repeat(rect(pockets_x, pockets_y), at: [[20, 20], [60, 20]])"),
            "expected grouped pockets:\n{out}"
        );
        assert!(
            !out.contains("pockets.floor") && !out.contains("pockets.start"),
            "grouped pocket floor must not be referenced by face selector:\n{out}"
        );
        assert!(
            out.contains("frame holes_mouth = place(origin: [0, 0, pockets_lo]")
                && out.contains("holes = hole(holes_mouth, at: [[20, 20], [60, 20]], d: holes_d)"),
            "expected merged frame-based holes referencing pockets_lo:\n{out}"
        );

        // 2. Two identical bosses where boss 1's top cap is referenced by an asymmetric
        // chamfer (`along: block_1.end`): boss 1 is protected from grouping so `along:`
        // never hits an ambiguous multi-fragment face.
        let b2 = Block {
            solids: vec![
                mk_prism(true, 40., 20., 80., 40., 0., 10.),
                mk_prism(true, 20., 20., 12., 12., 10., 20.),
                mk_prism(true, 60., 20., 12., 12., 10., 20.),
            ],
            edges: vec![Edges {
                round: false,
                convex: true,
                across: 1.,
                along: 2.,
                runs: vec![Run {
                    axis: Axis::Z,
                    height: 20.,
                    up: true,
                    pieces: vec![Piece {
                        start: [14., 14.],
                        end: [26., 14.],
                        bow: None,
                        curve: 0,
                    }],
                    rim_of: None,
                }],
            }],
            cuts: Vec::new(),
            holes: Vec::new(),
            ..b
        };
        let mut out2 = String::new();
        block(&mut out2, &b2);
        assert!(
            !out2.contains("repeat("),
            "asymmetric chamfer capped boss must not be grouped:\n{out2}"
        );
        assert!(
            out2.contains("along: block_1.end"),
            "expected unambiguous along: block_1.end:\n{out2}"
        );
    }

    #[test]
    fn loops_disjoint_2d_rejects_overlaps_crossings_coincident_and_touching() {
        let make_circle = |cx: f64, cy: f64, r: f64| Loop {
            pieces: vec![Piece {
                start: [cx + r, cy],
                end: [cx + r, cy],
                bow: Some(Bow {
                    centre: [cx, cy],
                    ccw: true,
                }),
                curve: 0,
            }],
        };
        let make_rect = |cx: f64, cy: f64, w: f64, h: f64| Loop {
            pieces: vec![
                Piece::line([cx - w / 2., cy - h / 2.], [cx + w / 2., cy - h / 2.]),
                Piece::line([cx + w / 2., cy - h / 2.], [cx + w / 2., cy + h / 2.]),
                Piece::line([cx + w / 2., cy + h / 2.], [cx - w / 2., cy + h / 2.]),
                Piece::line([cx - w / 2., cy + h / 2.], [cx - w / 2., cy - h / 2.]),
            ],
        };
        // 1. Overlapping vertical circles (start/midpoints of each are outside the other).
        assert!(!loops_disjoint_2d(
            &make_circle(0., 0., 5.),
            &make_circle(0., 1., 5.)
        ));
        assert!(!loops_disjoint_2d(
            &make_circle(0., 0., 5.),
            &make_circle(0., 8., 5.)
        ));
        // 2. Crossing 90-degree rotated rects (all corners & edge midpoints outside the other).
        let bar = make_rect(5., 0., 14., 2.);
        let bar90 = rotate_loop(&bar, [0., 0.], std::f64::consts::FRAC_PI_2);
        assert!(!loops_disjoint_2d(&bar, &bar90));
        // 3. Coincident / identical loops.
        let sq = make_rect(0., 0., 10., 10.);
        assert!(!loops_disjoint_2d(&sq, &sq));
        // 4. Touching / edge-sharing squares and tangent circles.
        assert!(!loops_disjoint_2d(&sq, &make_rect(10., 0., 10., 10.)));
        assert!(!loops_disjoint_2d(
            &make_circle(0., 0., 5.),
            &make_circle(10., 0., 5.)
        ));
        // 5. Strict containment (small circle strictly inside larger circle).
        assert!(!loops_disjoint_2d(
            &make_circle(0., 0., 10.),
            &make_circle(1., 1., 2.)
        ));
        // 6. Disjoint circles and disjoint squares.
        assert!(loops_disjoint_2d(
            &make_circle(0., 0., 5.),
            &make_circle(0., 12., 5.)
        ));
        assert!(loops_disjoint_2d(&sq, &make_rect(12., 0., 10., 10.)));
    }

    #[test]
    fn pattern_grouping_review_edge_cases_sheet_coords_spin_angles_and_holes() {
        let make_rect = |cx: f64, cy: f64, w: f64, h: f64| Loop {
            pieces: vec![
                Piece::line([cx - w / 2., cy - h / 2.], [cx + w / 2., cy - h / 2.]),
                Piece::line([cx + w / 2., cy - h / 2.], [cx + w / 2., cy + h / 2.]),
                Piece::line([cx + w / 2., cy + h / 2.], [cx - w / 2., cy + h / 2.]),
                Piece::line([cx - w / 2., cy + h / 2.], [cx - w / 2., cy - h / 2.]),
            ],
        };
        let mk_prism =
            |adds: bool, axis: Axis, cx: f64, cy: f64, w: f64, h: f64, lo: f64, hi: f64| {
                let l = make_rect(cx, cy, w, h);
                let named = l.named();
                Prism {
                    adds,
                    axis,
                    lo,
                    hi,
                    outline: l,
                    voids: Vec::new(),
                    named,
                }
            };

        // 1. `places_with_coords` snaps `edges(near: ...)` onto the emitted `row(...)` lattice
        // rather than raw unrounded centroids (e.g. middle boss offset by 4e-5 mm within JOIN).
        let base = mk_prism(true, Axis::Z, 0., 0., 100., 40., 0., 10.);
        let b_row = Block {
            solids: vec![
                base.clone(),
                mk_prism(true, Axis::Z, -20., 0., 6., 6., 10., 20.),
                mk_prism(true, Axis::Z, 0.00004, 0., 6., 6., 10., 20.),
                mk_prism(true, Axis::Z, 20., 0., 6., 6., 10., 20.),
            ],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            trims: Vec::new(),
            crowns: Vec::new(),
            rounded: None,
            edges: vec![Edges {
                round: true,
                convex: true,
                across: 1.,
                along: 1.,
                runs: vec![Run {
                    axis: Axis::Z,
                    height: 20.,
                    up: true,
                    pieces: vec![Piece::line([3.00004, -3.], [3.00004, 3.])],
                    rim_of: None,
                }],
            }],
            cuts: Vec::new(),
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [-50., -20., 0.],
            hi: [50., 20., 20.],
        };
        let mut out_row = String::new();
        block(&mut out_row, &b_row);
        assert!(
            out_row.contains("row(from: [-20, 0], to: [20, 0], count: 3)"),
            "expected row repeat:\n{out_row}"
        );
        // The middle boss on `row(from: [-20, 0], to: [20, 0], count: 3)` is built at x=0,
        // so its right edge lies at x=3, NOT x=3.0004.
        assert!(
            out_row.contains("edges(near: [3, 0, blocks_hi])"),
            "expected edge snapped to emitted row lattice x=3:\n{out_row}"
        );

        // 2. `try_spin_group` reduces `turn_deg` modulo `360 / k`: 3-fold ring with -2e-6 rad
        // noise at 0 deg must NOT emit a redundant `turn(..., 120 deg)`.
        let seed_tri = make_rect(20., 0., 8., 4.);
        let spin_cuts: Vec<Prism> = [
            -2e-6_f64,
            std::f64::consts::TAU / 3. - 2e-6,
            2. * std::f64::consts::TAU / 3. - 2e-6,
        ]
        .into_iter()
        .map(|ang| {
            let l = rotate_loop(&seed_tri, [0., 0.], ang);
            let named = l.named();
            Prism {
                adds: false,
                axis: Axis::Z,
                lo: 5.,
                hi: 10.,
                outline: l,
                voids: Vec::new(),
                named,
            }
        })
        .collect();
        let b_spin = Block {
            solids: vec![base.clone()],
            edges: Vec::new(),
            cuts: spin_cuts,
            ..b_row.clone()
        };
        let mut out_spin = String::new();
        block(&mut out_spin, &b_spin);
        assert!(
            out_spin.contains("spin(rect(pockets_x, pockets_y, center: [20,")
                && out_spin.contains("count: 3)")
                && !out_spin.contains("turn("),
            "expected spin without redundant 120 deg turn:\n{out_spin}"
        );

        // 3. `try_spin_group` prefers axis-aligned `Named::Ellipse` (90 deg) over turned 30 deg.
        let ell_cuts: Vec<Prism> = (0..6)
            .map(|k| {
                let ang = (30.0 + k as f64 * 60.0).to_radians();
                let (s, c) = ang.sin_cos();
                let centre = [20. * c, 20. * s];
                // Sample a 24-segment ellipse along radial direction `ang`.
                let n = 24usize;
                let pts: Vec<P2> = (0..n)
                    .map(|i| {
                        let t = i as f64 * std::f64::consts::TAU / n as f64;
                        let lx = 5. * t.cos();
                        let ly = 2.5 * t.sin();
                        [centre[0] + lx * c - ly * s, centre[1] + lx * s + ly * c]
                    })
                    .collect();
                let pieces: Vec<Piece> = (0..n)
                    .map(|i| Piece {
                        start: pts[i],
                        end: pts[(i + 1) % n],
                        bow: None,
                        curve: 1,
                    })
                    .collect();
                let l = Loop { pieces };
                let named = l.named();
                Prism {
                    adds: false,
                    axis: Axis::Z,
                    lo: 5.,
                    hi: 10.,
                    outline: l,
                    voids: Vec::new(),
                    named,
                }
            })
            .collect();
        let b_ell = Block {
            cuts: ell_cuts,
            ..b_spin.clone()
        };
        let mut out_ell = String::new();
        block(&mut out_ell, &b_ell);
        assert!(
            out_ell.contains("spin(ellipse(") && !out_ell.contains("turn("),
            "expected axis-aligned 90-deg ellipse in spin without turn:\n{out_ell}"
        );

        // 4. Order-independent hole merging (`Mouth::End` lowered before existing `Mouth::Open`
        // AND vice versa), while keeping `Mouth::Covered` and differing-depth holes separate.
        let b_holes = Block {
            solids: vec![
                base.clone(),
                mk_prism(true, Axis::Z, -20., 0., 12., 12., 10., 20.),
                mk_prism(true, Axis::Z, 20., 0., 12., 12., 10., 20.),
            ],
            cuts: Vec::new(),
            holes: vec![
                Holes {
                    mouth: Mouth::End { of: 1, up: true },
                    into: [0., 0., -1.],
                    at: vec![[-20., 0., 20.]],
                    diameter: 5.,
                    depth: None,
                    counterbore: None,
                    countersink: None,
                    point: None,
                },
                Holes {
                    mouth: Mouth::Open,
                    into: [0., 0., -1.],
                    at: vec![[0., 0., 20.]],
                    diameter: 5.,
                    depth: None,
                    counterbore: None,
                    countersink: None,
                    point: None,
                },
                Holes {
                    mouth: Mouth::End { of: 2, up: true },
                    into: [0., 0., -1.],
                    at: vec![[20., 0., 20.]],
                    diameter: 5.,
                    depth: None,
                    counterbore: None,
                    countersink: None,
                    point: None,
                },
                Holes {
                    mouth: Mouth::Covered,
                    into: [0., 0., -1.],
                    at: vec![[0., 10., 20.]],
                    diameter: 5.,
                    depth: Some(5.),
                    counterbore: None,
                    countersink: None,
                    point: None,
                },
            ],
            ..b_spin.clone()
        };
        let mut out_holes = String::new();
        block(&mut out_holes, &b_holes);
        assert!(
            out_holes.contains("row(from: [-20, 0], to: [20, 0], count: 3)"),
            "expected lowered Mouth::End and subsequent Mouth::Open to merge into one 3-hole row:\n{out_holes}"
        );
        assert!(
            !out_holes.contains("blocks.end"),
            "grouped boss end face must not be referenced:\n{out_holes}"
        );

        // 5. Non-Axis::Z (`Axis::Y` with `xz(-y)`), `grid`, hollow protection, and `base` protection.
        let mut hollow = mk_prism(true, Axis::Y, 0., 0., 10., 10., 10., 20.);
        hollow.voids.push(make_rect(0., 0., 4., 4.));
        let b_y = Block {
            solids: vec![
                mk_prism(true, Axis::Y, -10., 0., 6., 6., 0., 10.), // base (protected!)
                mk_prism(true, Axis::Y, 10., 0., 6., 6., 0., 10.), // congruent to base -> stays single
                hollow.clone(),
                hollow,
            ],
            cuts: vec![
                mk_prism(false, Axis::Y, -10., -10., 4., 4., 0., 10.),
                mk_prism(false, Axis::Y, 10., -10., 4., 4., 0., 10.),
                mk_prism(false, Axis::Y, -10., 10., 4., 4., 0., 10.),
                mk_prism(false, Axis::Y, 10., 10., 4., 4., 0., 10.),
            ],
            holes: Vec::new(),
            lo: [-20., 0., -20.],
            hi: [20., 20., 20.],
            ..b_spin
        };
        let mut out_y = String::new();
        block(&mut out_y, &b_y);
        assert!(
            out_y.contains("sketch base_plan on xz(-base_hi)")
                && out_y.contains("sketch pockets_plan on xz(-base_lo)")
                && out_y.contains("grid(center: [0, 0], count: [2, 2]"),
            "expected Axis::Y grid cut and protected base:\n{out_y}"
        );
        assert!(
            out_y.contains("block_2_plan") && out_y.contains("block_3_plan"),
            "hollow prisms must stay ungrouped:\n{out_y}"
        );

        // 6. Folded sheet (`sheet_emitted == true`) + additive prisms in `b.cuts` must share
        // one collision-free namespace (`panel_1` vs `panel_2`, no duplicate `panel_1`).
        let mk_bend = || {
            let l = Loop {
                pieces: vec![
                    Piece {
                        start: [10., 2.],
                        end: [8., 4.],
                        bow: Some(Bow {
                            centre: [8., 2.],
                            ccw: true,
                        }),
                        curve: 0,
                    },
                    Piece::line([8., 4.], [8., 6.]),
                    Piece {
                        start: [8., 6.],
                        end: [12., 2.],
                        bow: Some(Bow {
                            centre: [8., 2.],
                            ccw: false,
                        }),
                        curve: 0,
                    },
                    Piece::line([12., 2.], [10., 2.]),
                ],
            };
            Prism {
                adds: true,
                axis: Axis::Y,
                lo: 0.,
                hi: 20.,
                outline: l,
                voids: Vec::new(),
                named: None,
            }
        };
        let b_sheet = Block {
            solids: vec![
                mk_prism(true, Axis::Z, 4., 10., 8., 20., 4., 6.), // base (flat panel, z in 4..6, x in 0..8)
                mk_bend(), // bend joining z=4..6 (x=8) to x=10..12 (z=2)
                mk_prism(true, Axis::X, 10., -4., 20., 12., 10., 12.), // upright panel (x in 10..12, z in -10..2)
            ],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            trims: Vec::new(),
            crowns: Vec::new(),
            rounded: None,
            edges: Vec::new(),
            cuts: vec![
                mk_prism(true, Axis::Z, 2., 5., 2., 2., 6., 8.),
                mk_prism(true, Axis::Z, 6., 15., 3., 2., 6., 8.),
            ],
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [0., 0., -10.],
            hi: [12., 20., 8.],
        };
        let mut out_sheet = String::new();
        block(&mut out_sheet, &b_sheet);
        assert!(
            out_sheet.contains("panel_1 = extrude(panel_1_plan")
                && out_sheet.contains("panel_2 = extrude(panel_2_plan")
                && out_sheet.contains("panel_3 = extrude(panel_3_plan"),
            "expected collision-free panel_1/panel_2/panel_3 across sheet solids and additive cuts:\n{out_sheet}"
        );
        assert_eq!(
            out_sheet.matches("panel_1 = extrude(").count(),
            1,
            "panel_1 must not be defined twice:\n{out_sheet}"
        );
    }

    #[test]
    fn emits_ngon_and_rotated_rect_with_snappable_geometry_and_touching_guard() {
        // 1. Rounded turned hexagon + rotated rounded rectangle emit clean primitives with
        // snappable `EmittedOutline` pieces (including fillet edge snapping on a rotated edge).
        let hex_loop = crate::flat::ngon_loop(6, 12., [0., 0.], 30., 1.);
        let rect_loop = crate::flat::rect_loop([30., 5.], 14., 6., 1., -30.);
        let b = Block {
            solids: vec![
                Prism {
                    adds: true,
                    axis: Axis::Z,
                    lo: 0.,
                    hi: 6.,
                    named: hex_loop.named(),
                    outline: hex_loop.clone(),
                    voids: Vec::new(),
                },
                Prism {
                    adds: true,
                    axis: Axis::Z,
                    lo: 6.,
                    hi: 10.,
                    named: rect_loop.named(),
                    outline: rect_loop.clone(),
                    voids: Vec::new(),
                },
            ],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            trims: Vec::new(),
            crowns: Vec::new(),
            rounded: None,
            edges: vec![Edges {
                round: true,
                convex: true,
                across: 0.5,
                along: 0.5,
                runs: vec![Run {
                    axis: Axis::Z,
                    height: 10.,
                    up: true,
                    // Perturb the edge slightly (4e-5 mm) to verify `snap_to_emitted` projects
                    // onto the exact emitted rotated `rect` boundary.
                    pieces: vec![Piece::line(
                        [
                            rect_loop.pieces[0].start[0],
                            rect_loop.pieces[0].start[1] + 4e-5,
                        ],
                        [
                            rect_loop.pieces[0].end[0],
                            rect_loop.pieces[0].end[1] + 4e-5,
                        ],
                    )],
                    rim_of: None,
                }],
            }],
            cuts: Vec::new(),
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [-10., -10., 0.],
            hi: [40., 15., 10.],
        };
        let mut out = String::new();
        block(&mut out, &b);
        assert!(
            out.contains("param base_across: length = 12")
                && out.contains("param base_turn: angle = 30")
                && out.contains("param base_corner: length = 1")
                && out
                    .contains("ngon(6, across: base_across, turn: base_turn, corner: base_corner)"),
            "expected rounded turned hex:\n{out}"
        );
        assert!(
            out.contains("param block_width: length = 14")
                && out.contains("param block_height: length = 6")
                && out.contains("param block_turn: angle = -30")
                && out.contains(
                    "rect(block_width, block_height, center: [30, 5], turn: block_turn, corner: block_corner)"
                ),
            "expected rotated rounded rect:\n{out}"
        );
        // The perturbed run midpoint (shifted +4e-5 in Y) must project perpendicularly onto the
        // rotated bottom edge (normal [-0.5, -sqrt(3)/2]), landing cleanly on the emitted edge
        // rather than keeping the unprojected perturbed y = 2.4019637886.
        assert!(
            out.contains("rounds = fillet(edges(near: [")
                && !out.contains("2.4019637886")
                && out.contains("2.4019337886"),
            "expected fillet edge snapped onto emitted rotated rect edge:\n{out}"
        );

        // 2. A rotated `base` rectangle does NOT emit `base_x`/`base_y`, so `touching()` must
        // fall back to a literal coordinate rather than referencing an undefined `base_x`.
        let rot_base = crate::flat::rect_loop([0., 0.], 20., 10., 0., 30.);
        let b_rot = Block {
            solids: vec![Prism {
                adds: true,
                axis: Axis::Z,
                lo: 0.,
                hi: 10.,
                named: rot_base.named(),
                outline: rot_base,
                voids: Vec::new(),
            }],
            edges: Vec::new(),
            ..b
        };
        assert_eq!(touching(&b_rot, 0, 5., 5., "r"), "5");

        // 3. Repeated hexagons around a ring fold into `repeat(ngon(...), at: ring(...))`.
        let hex_cuts: Vec<Prism> = (0..6)
            .map(|k| {
                let ang = (k as f64 * 60.0).to_radians();
                let c = [25. * ang.cos(), 25. * ang.sin()];
                let l = crate::flat::ngon_loop(6, 6., c, 0., 0.);
                let named = l.named();
                Prism {
                    adds: false,
                    axis: Axis::Z,
                    lo: 2.,
                    hi: 10.,
                    outline: l,
                    voids: Vec::new(),
                    named,
                }
            })
            .collect();
        let b_hex_ring = Block {
            solids: vec![Prism {
                adds: true,
                axis: Axis::Z,
                lo: 0.,
                hi: 10.,
                outline: crate::flat::rect_loop([0., 0.], 80., 80., 0., 0.),
                voids: Vec::new(),
                named: Some(Named::Rect {
                    centre: [0., 0.],
                    width: 80.,
                    height: 80.,
                    corner: 0.,
                    turn: 0.,
                }),
            }],
            cuts: hex_cuts,
            lo: [-40., -40., 0.],
            hi: [40., 40., 10.],
            ..b_rot
        };
        let mut out_ring = String::new();
        block(&mut out_ring, &b_hex_ring);
        assert!(
            out_ring.contains("repeat(ngon(6, across: pockets_across), at: ring("),
            "expected repeat(ngon, at: ring):\n{out_ring}"
        );

        // 4. 4-fold ring of rotated hexagons (90 deg != 60 deg symmetry) folds into
        // `spin(ngon(...), count: 4)`, and 3 identical rotated rectangles in a row fold into
        // `repeat(rect(..., turn: ...), at: row(...))`.
        let spin_hex_cuts: Vec<Prism> = (0..4)
            .map(|k| {
                let deg = k as f64 * 90.;
                let ang = deg.to_radians();
                let l = crate::flat::ngon_loop(6, 6., [25. * ang.cos(), 25. * ang.sin()], deg, 0.);
                let named = l.named();
                Prism {
                    adds: false,
                    axis: Axis::Z,
                    lo: 2.,
                    hi: 10.,
                    outline: l,
                    voids: Vec::new(),
                    named,
                }
            })
            .collect();
        let b_hex_spin = Block {
            cuts: spin_hex_cuts,
            ..b_hex_ring.clone()
        };
        let mut out_hex_spin = String::new();
        block(&mut out_hex_spin, &b_hex_spin);
        assert!(
            out_hex_spin
                .contains("spin(ngon(6, across: pockets_across, center: [25, 0]), count: 4)"),
            "expected spin(ngon, count: 4):\n{out_hex_spin}"
        );

        let rot_row_cuts: Vec<Prism> = [-20., 0., 20.]
            .into_iter()
            .map(|cx| {
                let l = crate::flat::rect_loop([cx, 0.], 10., 4., 0., 30.);
                let named = l.named();
                Prism {
                    adds: false,
                    axis: Axis::Z,
                    lo: 2.,
                    hi: 10.,
                    outline: l,
                    voids: Vec::new(),
                    named,
                }
            })
            .collect();
        let b_rot_row = Block {
            cuts: rot_row_cuts,
            ..b_hex_ring
        };
        let mut out_rot_row = String::new();
        block(&mut out_rot_row, &b_rot_row);
        assert!(
            out_rot_row.contains(
                "repeat(rect(pockets_width, pockets_height, turn: pockets_turn), at: row(from: [-20, 0], to: [20, 0], count: 3))"
            ),
            "expected repeat(rect with turn, at: row):\n{out_rot_row}"
        );
    }

    #[test]
    fn emits_radial_hubs_with_snappable_geometry_and_parenthesizes_voids() {
        let outer = crate::flat::radial_loop(&crate::flat::Radial {
            centre: [0., 0.],
            diameter: 150.,
            adds: true,
            count: 24,
            turn: 0.,
            feature: crate::flat::RadialFeature::Rect {
                len: 16.,
                width: 4.,
                offset: 78.,
            },
        });
        let inner_void = crate::flat::radial_loop(&crate::flat::Radial {
            centre: [0., 0.],
            diameter: 40.,
            adds: false,
            count: 6,
            turn: 15.,
            feature: crate::flat::RadialFeature::Rect {
                len: 10.,
                width: 4.,
                offset: 21.,
            },
        });
        // Perturb a fin tip edge slightly (4e-5 mm) to confirm `snap_to_emitted` snaps onto
        // the exact emitted `radial_loop` boundary.
        let fin_tip = outer.pieces[1];
        let b = Block {
            solids: vec![Prism {
                adds: true,
                axis: Axis::Z,
                lo: 0.,
                hi: 10.,
                outline: outer,
                voids: vec![inner_void],
                named: None,
            }],
            lofts: Vec::new(),
            tubes: Vec::new(),
            slants: Vec::new(),
            trims: Vec::new(),
            crowns: Vec::new(),
            rounded: None,
            edges: vec![Edges {
                round: true,
                convex: true,
                across: 0.5,
                along: 0.5,
                runs: vec![Run {
                    axis: Axis::Z,
                    height: 10.,
                    up: true,
                    pieces: vec![Piece::line(
                        [fin_tip.start[0] + 4e-5, fin_tip.start[1]],
                        [fin_tip.end[0] + 4e-5, fin_tip.end[1]],
                    )],
                    rim_of: None,
                }],
            }],
            cuts: Vec::new(),
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [-86., -86., 0.],
            hi: [86., 86., 10.],
        };
        let mut out = String::new();
        block(&mut out, &b);
        assert!(
            out.contains(
                "circle(d: base_d) + spin(rect(base_fin_len, base_fin_w, center: [78, 0]), count: 24) \
                 - (circle(d: base_inner_d) - spin(turn(rect(base_inner_notch_len, base_inner_notch_w, center: [20, 0]), base_inner_turn), count: 6))"
            ),
            "expected finned outer minus parenthesized notched void:\n{out}"
        );
        assert!(
            out.contains("rounds = fillet(edges(near: [86, 0, base_hi]), rounds_r)"),
            "expected fin tip fillet edge snapped cleanly to x=86:\n{out}"
        );

        // 2. Off-center circular lobes (`move(...)`) minus CW off-center scalloped void
        // (`move(...)` needs no redundant outer parens), plus repeated radial pockets (`repeat`).
        let lobed_outer = crate::flat::radial_loop(&crate::flat::Radial {
            centre: [10., -5.],
            diameter: 40.,
            adds: true,
            count: 8,
            turn: 22.5,
            feature: crate::flat::RadialFeature::Circle {
                diameter: 8.,
                offset: 20.,
            },
        });
        let scalloped_void_ccw = crate::flat::radial_loop(&crate::flat::Radial {
            centre: [12., -5.],
            diameter: 20.,
            adds: false,
            count: 6,
            turn: 0.,
            feature: crate::flat::RadialFeature::Circle {
                diameter: 4.,
                offset: 10.,
            },
        });
        let scalloped_void_cw = Loop {
            pieces: scalloped_void_ccw
                .pieces
                .iter()
                .rev()
                .map(|p| p.reversed())
                .collect(),
        };
        let rep_cut_1 = crate::flat::radial_loop(&crate::flat::Radial {
            centre: [-20., 0.],
            diameter: 10.,
            adds: false,
            count: 4,
            turn: 0.,
            feature: crate::flat::RadialFeature::Circle {
                diameter: 3.,
                offset: 5.,
            },
        });
        let rep_cut_2 = crate::flat::radial_loop(&crate::flat::Radial {
            centre: [20., 0.],
            diameter: 10.,
            adds: false,
            count: 4,
            turn: 0.,
            feature: crate::flat::RadialFeature::Circle {
                diameter: 3.,
                offset: 5.,
            },
        });
        let b2 = Block {
            solids: vec![Prism {
                adds: true,
                axis: Axis::Z,
                lo: 0.,
                hi: 10.,
                outline: lobed_outer,
                voids: vec![scalloped_void_cw],
                named: None,
            }],
            edges: Vec::new(),
            cuts: vec![
                Prism {
                    adds: false,
                    axis: Axis::Z,
                    lo: 4.,
                    hi: 10.,
                    outline: rep_cut_1,
                    voids: Vec::new(),
                    named: None,
                },
                Prism {
                    adds: false,
                    axis: Axis::Z,
                    lo: 4.,
                    hi: 10.,
                    outline: rep_cut_2,
                    voids: Vec::new(),
                    named: None,
                },
            ],
            ..b
        };
        let mut out2 = String::new();
        block(&mut out2, &b2);
        assert!(
            out2.contains(
                "move(circle(d: base_d) + spin(turn(circle(d: base_lobe_d, center: [20, 0]), base_turn), count: 8), by: [10, -5]) \
                 - move(circle(d: base_inner_d) - spin(circle(d: base_inner_scallop_d, center: [10, 0]), count: 6), by: [12, -5])"
            ),
            "expected off-center lobed outer minus move(...) scalloped void without redundant parens:\n{out2}"
        );
        assert!(
            out2.contains(
                "repeat(circle(d: pockets_d) - spin(circle(d: pockets_scallop_d, center: [5, 0]), count: 4), at: [[-20, 0], [20, 0]])"
            ),
            "expected repeat over radial scalloped pockets:\n{out2}"
        );
    }

    #[test]
    fn snap_to_emitted_nudges_open_arc_off_full_circle_seam() {
        let full_circle = Piece {
            start: [19., 0.],
            end: [19., 0.],
            bow: Some(crate::flat::Bow {
                centre: [0., 0.],
                ccw: true,
            }),
            curve: 0,
        };
        let outline = EmittedOutline {
            pieces: vec![full_circle],
            spline_knots: Vec::new(),
            ellipses: Vec::new(),
        };
        let semi = Piece {
            start: [0., -19.],
            end: [0., 19.],
            bow: Some(crate::flat::Bow {
                centre: [0., 0.],
                ccw: true,
            }),
            curve: 0,
        };
        let picked = snap_to_emitted(&[&semi], &semi, &[&outline]);
        // Must stay on the +X semicircle of radius 19, strictly off the `0°` seam `[19, 0]`.
        assert!((picked[0].hypot(picked[1]) - 19.).abs() < 1e-6);
        assert!(picked[0] > 0.);
        assert!(picked[1].abs() > 1.);

        // A 180°-rotated full circle whose midpoint lands on `[19, 0]` is nudged off-seam too.
        let rot_full = Piece {
            start: [-19., 0.],
            end: [-19., 0.],
            bow: Some(crate::flat::Bow {
                centre: [0., 0.],
                ccw: true,
            }),
            curve: 0,
        };
        let picked_full = snap_to_emitted(&[&rot_full], &rot_full, &[&outline]);
        assert!((picked_full[0].hypot(picked_full[1]) - 19.).abs() < 1e-6);
        assert!(crate::flat::dist(picked_full, [19., 0.]) > 1.);
    }
}
