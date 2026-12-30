//! Extrudes, cuts, lofts, tubes and turned shapes as features.

use super::*;
use crate::solid::lift;

pub(super) fn loft_name(b: &Block, i: usize) -> String {
    if b.solids.is_empty() && b.lofts.len() == 1 {
        "body".to_string()
    } else {
        format!("loft_{}", i + 1)
    }
}

/// Stacked planar-sided ruled lofts along a principal axis.
pub(super) fn lofts(sheet: &mut Sheet, b: &Block) {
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
        pairs.push((loft_name(b, i), bot_name, top_name.clone()));
        prev = Some((l.axis, l.hi, l.top.clone(), top_name));
    }
    for (feat_name, bot_name, top_name) in pairs {
        let _ = writeln!(sheet.body, "  {feat_name} = loft([{bot_name}, {top_name}])");
    }
}

/// Cuts whose section changes evenly from one end to the other.
pub(super) fn tapered(sheet: &mut Sheet, b: &Block) {
    let names = numbered(b.tapered.iter().map(|_| "tapered"));
    for (l, n) in b.tapered.iter().zip(&names) {
        sheet.body.push('\n');
        for (end, at, section) in [("from", l.lo, &l.bottom), ("to", l.hi, &l.top)] {
            let corners: Vec<String> = section.iter().map(|p| point_fine(*p)).collect();
            write_sketch(
                &mut sheet.body,
                &format!("{n}_{end}"),
                &plane(l.axis, &number_fine(at)),
                &format_point_list("polygon", &corners),
            );
        }
        let _ = writeln!(sheet.body, "  {n} = cut(loft: [{n}_from, {n}_to])");
    }
}

/// Whether a drafted boss is best drawn before the main bodies: its end can only be rounded while
/// none of them is in the way or stands on it.
fn drawn_first(b: &Block, i: usize) -> bool {
    let d = &b.drafted[i];
    let room = |axis: Axis, l: &Loop, lo: f64, hi: f64| {
        let (from, to) = l.bounds();
        (lift(axis, from, lo), lift(axis, to, hi))
    };
    let (lo, hi) = room(d.axis, &d.outline, d.span().0, d.span().1);
    d.edged()
        && b.drafted[..=i].iter().all(|d| d.adds)
        && b.solids.iter().any(|s| {
            let (from, to) = room(s.axis, &s.outline, s.lo, s.hi);
            (0..3).all(|k| from[k] < hi[k] + JOIN && lo[k] < to[k] + JOIN)
        })
}

/// Extrudes and cuts with draft, and the round where each ends: those that come before the main
/// bodies, or the others.
pub(super) fn drafted(sheet: &mut Sheet, b: &Block, first: bool) {
    let word = |(i, d): (usize, &Drafted)| match (d.adds, i) {
        (true, 0) if b.solids.is_empty() => "body",
        (true, _) if d.rolled.is_some() && d.at == b.drafted[0].at => "other_half",
        (true, _) => "drafted_boss",
        (false, _) => "drafted_pocket",
    };
    let names = numbered(b.drafted.iter().enumerate().map(word));
    for (i, (d, n)) in b.drafted.iter().zip(&names).enumerate() {
        if drawn_first(b, i) != first {
            continue;
        }
        let prism = Prism {
            adds: d.adds,
            axis: d.axis,
            lo: d.span().0,
            hi: d.span().1,
            outline: d.outline.clone(),
            voids: Vec::new(),
            named: d.outline.named(),
        };
        let l = label(n);
        let shape = shape(sheet, &prism, n);
        let size = format!("{n}_{}", LETTERS[d.axis.index()]);
        let what = if d.adds { "thickness" } else { "depth" };
        param(&mut sheet.params, &size, d.height, &format!("{l} {what}"));
        let lean = d.slope.atan().to_degrees();
        angle(
            &mut sheet.params,
            &format!("{n}_draft"),
            lean,
            &format!("{l} draft"),
        );
        let at = sheet.height_or_number(d.axis, d.at);
        sheet.body.push('\n');
        write_sketch(
            &mut sheet.body,
            &format!("{n}_plan"),
            &plane(d.axis, &at),
            &shape,
        );
        // An extrude goes up from its sketch but for `xz`, and a cut goes the other way.
        let usual = (d.axis == Axis::Y) != d.adds;
        let down = if d.up == usual { "" } else { ", down: true" };
        let deep = if d.adds { "" } else { "depth: " };
        let how = if d.adds { "extrude" } else { "cut" };
        let _ = writeln!(
            sheet.body,
            "  {n} = {how}({n}_plan, {deep}{size}{down}, draft: {n}_draft)"
        );
        let [end, sides] = if d.adds {
            ["end", "sides"]
        } else {
            ["floor", "walls"]
        };
        if let (Some(r), None) = (d.rolled, d.round) {
            param(
                &mut sheet.params,
                &format!("{n}_corner"),
                r,
                &format!("{l} corner radius"),
            );
            let _ = writeln!(
                sheet.body,
                "  {n}_corners = fillet(edges({n}.{sides}, {n}.{sides}), {n}_corner)"
            );
        }
        let edge = [
            (d.round, "round", "fillet", "edge radius"),
            (d.bevel, "chamfer", "chamfer", "chamfer size"),
        ];
        for (by, word, how, what) in edge {
            let Some(by) = by else {
                continue;
            };
            param(
                &mut sheet.params,
                &format!("{n}_{word}"),
                by,
                &format!("{l} {what}"),
            );
            let corners = match d.rolled {
                Some(_) => format!(" + edges({n}.{sides}, {n}.{sides})"),
                None => String::new(),
            };
            let _ = writeln!(
                sheet.body,
                "  {n}_{word}s = {how}(edges({n}.{end}, {n}.{sides}){corners}, {n}_{word})"
            );
        }
    }
}

/// Bent rods or hollow tubes forming part of the stock.
pub(super) fn tubes(sheet: &mut Sheet, b: &Block) {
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

/// Sections swept along straight runs, whose corners Partdown mitres where there is no `bend:`.
pub(super) fn mouldings(sheet: &mut Sheet, b: &Block) {
    let names = numbered(b.mouldings.iter().map(|_| "moulding"));
    for (m, n) in b.mouldings.iter().zip(&names) {
        // A closed path starts and ends halfway along its last run, where it's square.
        let mut along = m.along.clone();
        if m.closed {
            let (a, z) = (along[0], along[along.len() - 1]);
            let middle = [(a[0] + z[0]) / 2., (a[1] + z[1]) / 2.];
            along.insert(0, middle);
            along.push(middle);
        }
        let (from, to) = (along[0], along[1]);
        let long = crate::flat::dist(from, to);
        let way = [(to[0] - from[0]) / long, (to[1] - from[1]) / long];
        let runs = across(m.axis);
        let run = [Axis::X, Axis::Y, Axis::Z][runs[usize::from(way[1].abs() > 0.5)]];
        let level = m.section.bounds().0[1];
        let place = |s: P2| {
            let q = [from[0] - s[0] * way[1], from[1] + s[0] * way[0]];
            crate::solid::flatten(run, crate::solid::lift(m.axis, q, s[1]))
        };
        // Which way round that takes it.
        let [o, x, y] = [[0., 0.], [1., 0.], [0., 1.]].map(place);
        let mirrored = (x[0] - o[0]) * (y[1] - o[1]) - (x[1] - o[1]) * (y[0] - o[0]) < 0.;
        let pieces = crate::moulding::turned_over(&m.section.pieces, mirrored, place);
        let start = crate::solid::lift(m.axis, from, level);
        sheet
            .body
            .push_str("\n  // One section carried round square corners, with a mitre at each.\n");
        write_sketch(
            &mut sheet.body,
            &format!("{n}_section"),
            &plane(run, &number_fine(start[run.index()])),
            &path(&pieces),
        );
        let stations: Vec<String> = along
            .iter()
            .map(|q| {
                let p = crate::solid::lift(m.axis, *q, level).map(number_fine);
                format!("[{}]", p.join(", "))
            })
            .collect();
        let _ = writeln!(
            sheet.body,
            "  {n} = sweep({n}_section, along: [{}])",
            stations.join(", ")
        );
    }
}

/// Panels that lean, each on a frame of its own.
pub(super) fn slanted(sheet: &mut Sheet, b: &Block) {
    let names = numbered(b.slants.iter().map(|_| "leaning_panel"));
    for (s, n) in b.slants.iter().zip(&names) {
        param(
            &mut sheet.params,
            &format!("{n}_thickness"),
            s.thickness,
            &format!("{} thickness", label(n)),
        );
        let shape = path(&s.outline.pieces);
        let _ = writeln!(
            sheet.body,
            "\n  frame {n}_base = place(origin: {}, z: {}, x: {})",
            place(s.origin),
            heading(s.out),
            heading(s.x),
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

/// Cuts on frames of their own, and the walls that they go into, put back.
pub(super) fn skews(sheet: &mut Sheet, b: &Block) {
    let names = numbered(b.skews.iter().map(|_| "slope"));
    let write_param: Param = if sheet.fine { param_fine } else { param };
    for (s, n) in b.skews.iter().zip(&names) {
        let c = &s.cut;
        write_param(
            &mut sheet.params,
            &format!("{n}_width"),
            c.thickness,
            &format!("{} width", label(n)),
        );
        // Rounded any more than this, an arc on such a frame is off the face it lies on.
        let fine = |outline: &Loop| {
            let pieces = &outline.pieces;
            if pieces.iter().any(|p| p.bow.is_some()) {
                // Each piece is drawn from where the last one ended, which may be a hair away.
                let mut pieces = pieces.clone();
                let n = pieces.len();
                for i in 0..n {
                    pieces[i].start = pieces[(i + n - 1) % n].end.map(round10);
                    let (a, b) = (pieces[i].start, pieces[i].end.map(round10));
                    if let Some(bow) = &mut pieces[i].bow {
                        bow.centre = snap_arc_centre(a, b, bow.centre);
                    }
                }
                return path_with(&pieces, &mut point_fine);
            }
            let points: Vec<String> = pieces.iter().map(|p| point_fine(p.start)).collect();
            format_point_list("polygon", &points)
        };
        let shape = fine(&c.outline);
        // A cut goes against its frame's z, so the frame is at the far side.
        let far = along(c.origin, c.out, c.thickness);
        let _ = writeln!(
            sheet.body,
            "\n  frame {n}_side = place(origin: [{}], z: {}, x: {})",
            far.map(number_fine).join(", "),
            heading(c.out),
            heading(c.x),
        );
        write_sketch(
            &mut sheet.body,
            &format!("{n}_plan"),
            &format!("{n}_side"),
            &shape,
        );
        let _ = writeln!(sheet.body, "  {n} = cut({n}_plan, depth: {n}_width)");
        let walls = numbered(s.walls.iter().map(|_| "wall"));
        for (w, wall) in s.walls.iter().zip(&walls) {
            let shape = fine(&w.outline);
            sheet.body.push_str(
                "\n  // The wall that the slope ends on, put back where the cut went into it.",
            );
            prism_with_shape(sheet, b, w, &format!("{n}_{wall}"), &shape);
        }
    }
}

fn place(p: V3) -> String {
    format!("[{}]", p.map(number).join(", "))
}

fn heading(p: V3) -> String {
    format!("[{}]", p.map(|v| format!("{}", v + 0.)).join(", "))
}

/// Knobs or hollows, each as half of its section turned about its axis.
pub(super) fn turned(sheet: &mut Sheet, all: &[Turned], adds: bool, word: &str, trims: bool) {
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
pub(super) fn touching(b: &Block, i: usize, centre: f64, reach: f64, name: &str) -> String {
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

pub(super) fn numbered<'a>(words: impl Iterator<Item = &'a str>) -> Vec<String> {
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

pub(super) fn through(b: &Block, s: &Prism) -> bool {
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

pub(super) fn prism_with_shape(sheet: &mut Sheet, b: &Block, s: &Prism, n: &str, shape: &str) {
    let letter = LETTERS[s.axis.index()];
    let gone = through(b, s);
    let (lo, hi) = (sheet.height(s.axis, s.lo), sheet.height(s.axis, s.hi));
    sheet.body.push('\n');
    let size = format!("{n}_{letter}");
    let mut deep = size.clone();
    let param: Param = if sheet.fine { param_fine } else { param };
    let round: fn(f64) -> f64 = if sheet.fine { round10 } else { tidy };
    if !gone {
        let what = if s.adds { "thickness" } else { "depth" };
        if lo.is_none() || hi.is_none() {
            param(
                &mut sheet.params,
                &size,
                // Between rounded ends, or this may stop short of what it reaches.
                round(s.hi) - round(s.lo),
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
                let at = sheet.number(s.lo);
                sheet.name_height(s.axis, s.lo, &from, &at);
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
