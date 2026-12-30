//! A plan written as Partdown.

use crate::plan::{Axis, Body, Bore, Edge, EdgeKind, End, Features, Outline, Plan, Reach, tidy};
use crate::tube::Tube;
use crate::upright::Upright;
use std::fmt::Write;

pub fn part(plan: &Plan) -> String {
    let mut out = String::from("partdown 2\n");
    let _ = writeln!(out, "part \"{}\" {{", title(&plan.name));
    let _ = writeln!(
        out,
        "  // Converted from {}.step by downpart {}, from features found by quiddity {}.",
        comment(&plan.name),
        env!("CARGO_PKG_VERSION"),
        comment(&plan.quiddity)
    );
    match &plan.body {
        Body::Features(f) => features(&mut out, f),
        Body::Block(b) => crate::emit_block::block(&mut out, b),
        Body::Tube(t) => tube(&mut out, t),
        Body::Outline(o) => {
            let why = plan.outline_because.as_deref().unwrap_or_default();
            let _ = writeln!(out, "  // Drawn as one turned outline: {}.", comment(why));
            outline(&mut out, o);
        }
    }
    crate::emit_thread::threads(&mut out, &plan.threads);
    out.push_str("}\n");
    out
}

/// A name of letters, digits and underscores, as Partdown's files need.
pub fn identifier(name: &str) -> String {
    name.chars()
        .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
        .collect()
}

/// The part with a frame at the file's origin, for an assembly to place it by.
pub fn with_seat(source: &str, upright: Option<&Upright>) -> String {
    let why = if upright.is_some() {
        "The part lay at an angle in the file. This is where the file's own axes are."
    } else {
        "Where the assembly holds the part."
    };
    seat(source, upright, why)
}

/// The same for a part that is drawn as another one is, though it's somewhere else in the file.
pub fn with_copy_seat(source: &str, upright: Option<&Upright>, first: &str) -> String {
    let why = format!(
        "The same shape as {}, elsewhere. This is where the file's own axes are.",
        comment(first)
    );
    seat(source, upright, &why)
}

fn seat(source: &str, upright: Option<&Upright>, why: &str) -> String {
    let body = source.strip_suffix("}\n").unwrap_or(source);
    let list = |p: [f64; 3], digits: f64| {
        p.map(|v| format!("{}", (v * digits).round() / digits + 0.))
            .join(", ")
    };
    let (origin, z, x) = upright.map_or(([0.; 3], [0., 0., 1.], [1., 0., 0.]), |u| {
        (u.origin, u.z, u.x)
    });
    format!(
        "{body}\n  // {why}\n  frame seat = place(origin: [{}], z: [{}], x: [{}])\n}}\n",
        list(origin, 1e6),
        list(z, 1e14),
        list(x, 1e14)
    )
}

/// Parts that are each drawn in place, held there.
pub fn assembly(name: &str, parts: &[&str]) -> String {
    let mut out = format!("partdown 2\nassembly \"{}\" {{\n", title(name));
    for (i, p) in parts.iter().enumerate() {
        let _ = writeln!(out, "  use part_{} = part(\"{p}.part\")", i + 1);
    }
    out.push('\n');
    for i in 1..=parts.len() {
        let _ = writeln!(
            out,
            "  joint hold_{i} = fixed(world, part_{i}.seat, same_way: true)"
        );
    }
    out.push_str("}\n");
    out
}

/// File names are not ours, so only plain characters reach a string or a comment.
fn title(name: &str) -> String {
    let words = comment(name).replace(['_', '-'], " ");
    let words = words.split_whitespace().collect::<Vec<_>>().join(" ");
    let mut letters = words.chars();
    match letters.next() {
        Some(c) => c.to_uppercase().chain(letters).collect(),
        None => "Part".into(),
    }
}

fn comment(text: &str) -> String {
    text.chars()
        .map(|c| {
            if c.is_alphanumeric() || " _-.,'".contains(c) {
                c
            } else {
                ' '
            }
        })
        .collect()
}

pub fn number(v: f64) -> String {
    let text = format!("{:.6}", tidy(v));
    text.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// Higher-precision decimal (up to 10 places, trailing zeros trimmed) for arc endpoints,
/// centres and `near:` edge witnesses where 6 places would drift past `1e-7` mm.
pub fn number_fine(v: f64) -> String {
    let r = round10(v);
    let text = format!("{r:.10}");
    text.trim_end_matches('0').trim_end_matches('.').to_string()
}

pub fn round10(v: f64) -> f64 {
    let r = (v * 1e10).round() / 1e10;
    if r == 0. { 0. } else { r }
}

/// Closest point to `c` on the perpendicular bisector of `(a, b)`, so both radii match.
pub fn snap_arc_centre(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> [f64; 2] {
    let mid = [(a[0] + b[0]) / 2., (a[1] + b[1]) / 2.];
    let d = [b[0] - a[0], b[1] - a[1]];
    let l = d[0].hypot(d[1]);
    if l <= crate::profile::JOIN {
        return c;
    }
    let perp = [-d[1] / l, d[0] / l];
    let proj = (c[0] - mid[0]) * perp[0] + (c[1] - mid[1]) * perp[1];
    let snapped = [mid[0] + proj * perp[0], mid[1] + proj * perp[1]];
    let ra_old = (a[0] - c[0]).hypot(a[1] - c[1]);
    let rb_old = (b[0] - c[0]).hypot(b[1] - c[1]);
    let r_new = (a[0] - snapped[0]).hypot(a[1] - snapped[1]);
    let shift = (snapped[0] - c[0]).hypot(snapped[1] - c[1]);
    if (r_new - ra_old).abs() < crate::profile::JOIN
        && (r_new - rb_old).abs() < crate::profile::JOIN
        && shift < 100. * crate::profile::JOIN
    {
        snapped
    } else {
        c
    }
}

pub fn param(out: &mut String, name: &str, value: f64, label: &str) {
    let _ = writeln!(
        out,
        "  param {name}: length = {} \"{label}\"",
        number(value)
    );
}

pub fn param_fine(out: &mut String, name: &str, value: f64, label: &str) {
    let _ = writeln!(
        out,
        "  param {name}: length = {} \"{label}\"",
        number_fine(value)
    );
}

pub fn angle(out: &mut String, name: &str, value: f64, label: &str) {
    let _ = writeln!(out, "  param {name}: angle = {} \"{label}\"", number(value));
}

fn tube(out: &mut String, t: &Tube) {
    out.push('\n');
    param(out, "tube_d", t.diameter, "Tube diameter");
    if let Some(wall) = t.wall {
        param(out, "tube_wall", wall, "Tube wall thickness");
    }
    param(out, "tube_bend", t.bend, "Tube bend radius");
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
        ", wall: tube_wall"
    } else {
        ""
    };
    let _ = writeln!(
        out,
        "\n  body = tube(along: [{}], d: tube_d, bend: tube_bend{wall})",
        stations.join(", ")
    );
}

fn features(out: &mut String, f: &Features) {
    let many = f.steps.len() > 1;
    let step = |i: usize| {
        if many {
            format!("step_{}", i + 1)
        } else {
            "body".into()
        }
    };
    let label = |i: usize| {
        if many {
            format!("Step {}", i + 1)
        } else {
            "Body".into()
        }
    };
    let bore = |i: usize| {
        if f.bores.len() > 1 {
            format!("bore_{}", i + 1)
        } else {
            "bore".into()
        }
    };
    let bore_label = |i: usize| {
        if f.bores.len() > 1 {
            format!("Bore {}", i + 1)
        } else {
            "Bore".into()
        }
    };
    let diameter = |i: usize| format!("{}_d", step(f.steps[i].continues.unwrap_or(i)));

    out.push('\n');
    for (i, s) in f.steps.iter().enumerate() {
        if s.continues.is_none() {
            param(
                out,
                &diameter(i),
                s.diameter,
                &format!("{} diameter", label(i)),
            );
        }
        param(
            out,
            &format!("{}_len", step(i)),
            s.length,
            &format!("{} length", label(i)),
        );
    }
    for (i, b) in f.bores.iter().enumerate() {
        let (n, l) = (bore(i), bore_label(i));
        param(out, &format!("{n}_d"), b.diameter, &format!("{l} diameter"));
        if let Some(d) = b.depth {
            param(out, &format!("{n}_depth"), d, &format!("{l} depth"));
        }
        if let Some(a) = b.point {
            angle(out, &format!("{n}_point"), a, &format!("{l} drill point"));
        }
        if let Some([d, depth]) = b.counterbore {
            param(
                out,
                &format!("{n}_cbore_d"),
                d,
                &format!("{l} counterbore diameter"),
            );
            param(
                out,
                &format!("{n}_cbore_depth"),
                depth,
                &format!("{l} counterbore depth"),
            );
        }
        if let Some([d, a]) = b.countersink {
            param(
                out,
                &format!("{n}_csink_d"),
                d,
                &format!("{l} countersink diameter"),
            );
            angle(
                out,
                &format!("{n}_csink_angle"),
                a,
                &format!("{l} countersink angle"),
            );
        }
    }
    let groups = grouped(&f.edges);
    let names: Vec<String> = groups
        .iter()
        .map(|g| edge_name(g, &groups, &step))
        .collect();
    for (g, n) in groups.iter().zip(&names) {
        let l = title(n);
        match g.kind {
            EdgeKind::Chamfer { face, side } if face != side => {
                param(
                    out,
                    &format!("{n}_across"),
                    face,
                    &format!("{l} across the face"),
                );
                param(
                    out,
                    &format!("{n}_along"),
                    side,
                    &format!("{l} along the side"),
                );
            }
            EdgeKind::Chamfer { face, .. } => param(out, &format!("{n}_size"), face, &l),
            EdgeKind::Round { radius } | EdgeKind::Root { radius } => {
                param(out, &format!("{n}_r"), radius, &format!("{l} radius"));
            }
        }
    }

    let _ = writeln!(
        out,
        "\n  // Where each step ends, along {}.",
        letter(f.axis)
    );
    let _ = writeln!(out, "  let at_0 = {}", number(f.start));
    for i in 0..f.steps.len() {
        let _ = writeln!(out, "  let at_{} = at_{i} + {}_len", i + 1, step(i));
    }

    let _ = writeln!(out, "\n  // The turned bar, from its {} end.", low(f.axis));
    for i in 0..f.steps.len() {
        let n = step(i);
        // An extrude from `xz` goes toward -Y, so there each step starts at its high end.
        let plane = match f.axis {
            Axis::X => format!("yz(at_{i})"),
            Axis::Y => format!("xz(-at_{})", i + 1),
            Axis::Z => format!("xy(at_{i})"),
        };
        let _ = writeln!(
            out,
            "  sketch {n}_plan on {plane} {{ outline = circle(d: {}{}) }}",
            diameter(i),
            centre(f)
        );
        let _ = writeln!(out, "  {n} = extrude({n}_plan, {n}_len)");
    }

    if !f.bores.is_empty() {
        out.push('\n');
    }
    for (i, b) in f.bores.iter().enumerate() {
        write_bore(out, f, b, &bore(i), &step);
    }

    if !groups.is_empty() {
        out.push('\n');
    }
    for (g, n) in groups.iter().zip(&names) {
        write_edge(out, f, g, n, &step);
    }
}

fn letter(axis: Axis) -> &'static str {
    ["x", "y", "z"][axis.index()]
}

fn low(axis: Axis) -> &'static str {
    ["left", "front", "bottom"][axis.index()]
}

fn centre(f: &Features) -> String {
    let c: Vec<f64> = (0..3)
        .filter(|i| *i != f.axis.index())
        .map(|i| f.centre[i])
        .collect();
    if c == [0., 0.] {
        String::new()
    } else {
        format!(", center: [{}, {}]", number(c[0]), number(c[1]))
    }
}

/// The name an extrude gives the face at one end of its step.
fn face(axis: Axis, end: End) -> &'static str {
    if (end == End::Low) == (axis != Axis::Y) {
        "start"
    } else {
        "end"
    }
}

fn write_bore(out: &mut String, f: &Features, b: &Bore, n: &str, step: &dyn Fn(usize) -> String) {
    let (i, at) = match b.from {
        End::Low => (0, 0),
        End::High => (f.steps.len() - 1, f.steps.len()),
    };
    // Three numbers place a hole in the part's own axes, whichever way the face looks.
    let mut p = f.centre.map(number);
    p[f.axis.index()] = format!("at_{at}");
    let _ = write!(
        out,
        "  {n} = hole({}.{}, at: [{}], d: {n}_d",
        step(i),
        face(f.axis, b.from),
        p.join(", ")
    );
    if b.depth.is_some() {
        let _ = write!(out, ", depth: {n}_depth");
    }
    if b.point.is_some() {
        let _ = write!(out, ", point: {n}_point");
    }
    if b.counterbore.is_some() {
        let _ = write!(
            out,
            ", counterbore_d: {n}_cbore_d, counterbore_depth: {n}_cbore_depth"
        );
    }
    if b.countersink.is_some() {
        let _ = write!(
            out,
            ", countersink_d: {n}_csink_d, countersink_angle: {n}_csink_angle"
        );
    }
    out.push_str(")\n");
}

/// Treatments of one step that share a size, and so one line.
struct Group {
    step: usize,
    ends: Vec<End>,
    kind: EdgeKind,
}

fn grouped(edges: &[Edge]) -> Vec<Group> {
    let mut out: Vec<Group> = Vec::new();
    for e in edges {
        // An uneven chamfer is measured from its face, and a root names its neighbor.
        let joins = match e.kind {
            EdgeKind::Chamfer { face, side } => face == side,
            EdgeKind::Round { .. } => true,
            EdgeKind::Root { .. } => false,
        };
        match out
            .iter_mut()
            .find(|g| joins && g.step == e.step && g.kind == e.kind)
        {
            Some(g) => g.ends.push(e.end),
            None => out.push(Group {
                step: e.step,
                ends: vec![e.end],
                kind: e.kind,
            }),
        }
    }
    out
}

fn edge_name(g: &Group, all: &[Group], step: &dyn Fn(usize) -> String) -> String {
    let word = |k: &EdgeKind| match k {
        EdgeKind::Chamfer { .. } => "chamfer",
        EdgeKind::Round { .. } => "round",
        EdgeKind::Root { .. } => "root",
    };
    let n = format!("{}_{}", step(g.step), word(&g.kind));
    let twins = all
        .iter()
        .filter(|o| o.step == g.step && word(&o.kind) == word(&g.kind))
        .count();
    match (twins, g.ends[0]) {
        (1, _) => n,
        (_, End::Low) => format!("{n}_low"),
        (_, End::High) => format!("{n}_high"),
    }
}

fn write_edge(out: &mut String, f: &Features, g: &Group, n: &str, step: &dyn Fn(usize) -> String) {
    let s = step(g.step);
    let faces: Vec<String> = g
        .ends
        .iter()
        .map(|e| format!("{s}.{}", face(f.axis, *e)))
        .collect();
    let rim = format!("edges({}, {s}.sides)", faces.join(" + "));
    let _ = match g.kind {
        EdgeKind::Chamfer { face, side } if face != side => writeln!(
            out,
            "  {n} = chamfer({rim}, [{n}_across, {n}_along], along: {})",
            faces[0]
        ),
        EdgeKind::Chamfer { .. } => writeln!(out, "  {n} = chamfer({rim}, {n}_size)"),
        EdgeKind::Round { .. } => writeln!(out, "  {n} = fillet({rim}, {n}_r)"),
        EdgeKind::Root { .. } => {
            let (beside, its_end) = match g.ends[0] {
                End::Low => (g.step.wrapping_sub(1), End::High),
                End::High => (g.step + 1, End::Low),
            };
            writeln!(
                out,
                "  {n} = fillet(edges({s}.sides, {}.{}, concave), {n}_r)",
                step(beside),
                face(f.axis, its_end)
            )
        }
    };
}

fn outline(out: &mut String, o: &Outline) {
    // (axial, radius) to the sketch's own x and y.
    let on_x = o.axis == Some(Axis::X);
    let shift = match o.axis {
        Some(Axis::X) => o.origin[2],
        Some(_) => o.origin[0],
        None => 0.,
    };
    let straight = o.path.iter().all(|r| matches!(r, Reach::Line { .. }));
    let sizes = straight.then(|| Sizes::new(out, o));
    // For curved outlines, raise the outline uniformly to 10 decimals whenever 6 decimals
    // leave any arc's start and end radii more than 1e-9 mm apart (below PartUp's 1e-8
    // closing threshold), so tangent lines and neighboring arcs stay consistent.
    let mut fine = false;
    let mut centres: Vec<[f64; 2]> = o
        .path
        .iter()
        .map(|r| match *r {
            Reach::Arc { centre, .. } => centre,
            Reach::Line { .. } => [0., 0.],
        })
        .collect();
    if !straight {
        let mut pts = Vec::with_capacity(o.path.len() + 1);
        pts.push([o.start[0], o.start[1] + shift]);
        for r in &o.path {
            let p = r.to();
            pts.push([p[0], p[1] + shift]);
        }
        let shifted_c: Vec<[f64; 2]> = centres.iter().map(|c| [c[0], c[1] + shift]).collect();
        let rounded = |p: [f64; 2], f: bool| if f { p.map(round10) } else { p.map(tidy) };
        let err = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| {
            ((a[0] - c[0]).hypot(a[1] - c[1]) - (b[0] - c[0]).hypot(b[1] - c[1])).abs()
        };
        fine = o.path.iter().enumerate().any(|(i, r)| {
            matches!(r, Reach::Arc { .. })
                && err(
                    rounded(pts[i], false),
                    rounded(pts[i + 1], false),
                    rounded(shifted_c[i], false),
                ) > 1e-9
        });
        if fine {
            for (i, r) in o.path.iter().enumerate() {
                if !matches!(r, Reach::Arc { .. }) {
                    continue;
                }
                let a = rounded(pts[i], true);
                let b = rounded(pts[i + 1], true);
                let c = rounded(shifted_c[i], true);
                if err(a, b, c) > 1e-9 {
                    let snapped = snap_arc_centre(a, b, shifted_c[i]);
                    centres[i] = [snapped[0], snapped[1] - shift];
                }
            }
        }
    }
    let fmt = |p: [f64; 2]| {
        let (t, r) = match &sizes {
            Some(s) => (s.axial(p[0]), s.radial(p[1], shift)),
            None if fine => (number_fine(p[0]), number_fine(p[1] + shift)),
            None => (number(p[0]), number(p[1] + shift)),
        };
        if on_x {
            format!("[{t}, {r}]")
        } else {
            format!("[{r}, {t}]")
        }
    };

    out.push('\n');
    let plane = match o.axis {
        Some(Axis::X | Axis::Z) => format!("xz({})", number(-o.origin[1])),
        Some(Axis::Y) => format!("xy({})", number(o.origin[2])),
        None => {
            let (x, z) = across(o.direction);
            // A frame's directions need more digits than a size does.
            let fine = |v: [f64; 3]| v.map(|c| format!("{c:.12}")).join(", ");
            let _ = writeln!(
                out,
                "  // The axis is tilted, so the outline has a frame with y along it.\n  \
                 frame tilt = place(origin: [{}], z: [{}], x: [{}])",
                fine(o.origin),
                fine(z),
                fine(x)
            );
            "tilt".into()
        }
    };
    let _ = writeln!(out, "  // Half of the part, cut through its axis.");
    let _ = writeln!(
        out,
        "  sketch half on {plane} {{\n    outline = path(\n      {},",
        fmt(o.start)
    );
    let mut lines: Vec<String> = Vec::new();
    // A path closes by itself, along the axis or the last side of a bore.
    let closing = usize::from(straight && o.path.last().is_some_and(|r| r.to() == o.start));
    for (i, r) in o.path[..o.path.len() - closing].iter().enumerate() {
        lines.push(match *r {
            Reach::Line { to } => format!("      line({})", fmt(to)),
            Reach::Arc { to, sweep, .. } => {
                // Swapping the two coordinates mirrors the turn.
                let ccw = (sweep > 0.) == on_x;
                format!(
                    "      arc({}, center: {}, way: {})",
                    fmt(to),
                    fmt(centres[i]),
                    if ccw { "ccw" } else { "cw" }
                )
            }
        });
    }
    let _ = writeln!(out, "{}\n    )\n  }}", lines.join(",\n"));
    let at = if shift == 0. {
        String::new()
    } else if fine {
        format!(", at: {}", number_fine(shift))
    } else {
        format!(", at: {}", number(shift))
    };
    let _ = writeln!(
        out,
        "  body = revolve(half, axis: {}{at})",
        if on_x { "x" } else { "y" }
    );
}

/// Two directions square to an axis: x, and z such that y runs along the axis.
fn across(d: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let cross = |a: [f64; 3], b: [f64; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let least = (0..3)
        .min_by(|a, b| d[*a].abs().total_cmp(&d[*b].abs()))
        .unwrap_or(0);
    let mut helper = [0.; 3];
    helper[least] = 1.;
    let x = cross(helper, d);
    let size = x.iter().map(|v| v * v).sum::<f64>().sqrt();
    let x = x.map(|v| v / size);
    (x, cross(x, d))
}

/// Named sizes for an outline with only straight lines, where moving one keeps the rest true.
struct Sizes {
    positions: Vec<f64>,
    diameters: Vec<f64>,
}

impl Sizes {
    fn new(out: &mut String, o: &Outline) -> Self {
        let corners = || std::iter::once(o.start).chain(o.path.iter().map(|r| r.to()));
        let distinct = |mut v: Vec<f64>| {
            v.sort_by(f64::total_cmp);
            v.dedup();
            v
        };
        let positions = distinct(corners().map(|p| p[0]).collect());
        let diameters = distinct(
            corners()
                .map(|p| tidy(2. * p[1]))
                .filter(|d| *d > 0.)
                .collect(),
        );
        out.push('\n');
        for (i, d) in diameters.iter().enumerate() {
            param(
                out,
                &format!("d_{}", i + 1),
                *d,
                &format!("Diameter {}", i + 1),
            );
        }
        for (i, w) in positions.windows(2).enumerate() {
            param(
                out,
                &format!("len_{}", i + 1),
                w[1] - w[0],
                &format!("Length {}", i + 1),
            );
        }
        let _ = writeln!(
            out,
            "\n  // Where the outline turns a corner, along the axis."
        );
        let _ = writeln!(out, "  let at_0 = {}", number(positions[0]));
        for i in 1..positions.len() {
            let _ = writeln!(out, "  let at_{i} = at_{} + len_{i}", i - 1);
        }
        Sizes {
            positions,
            diameters,
        }
    }

    fn axial(&self, t: f64) -> String {
        match self.positions.iter().position(|p| *p == t) {
            Some(i) => format!("at_{i}"),
            None => number(t),
        }
    }

    fn radial(&self, r: f64, shift: f64) -> String {
        match self.diameters.iter().position(|d| *d == tidy(2. * r)) {
            Some(i) if shift == 0. => format!("d_{} / 2", i + 1),
            Some(i) => format!("{} + d_{} / 2", number(shift), i + 1),
            None => number(r + shift),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn snap_arc_centre_equalises_radii_within_tolerance() {
        let a = [3.708_099_243_5, -1.5];
        let b = [3.977_777_681_9, 0.421_052_631_6];
        let c = [0.000_002, -0.000_001];
        let snapped = snap_arc_centre(a, b, c).map(round10);
        let ra = (a[0] - snapped[0]).hypot(a[1] - snapped[1]);
        let rb = (b[0] - snapped[0]).hypot(b[1] - snapped[1]);
        assert!((ra - rb).abs() < 1e-8, "ra={ra} rb={rb}");
        assert_eq!(number_fine(4.0), "4");
        assert_eq!(number_fine(-1.5), "-1.5");
    }

    #[test]
    fn snap_arc_centre_handles_shallow_arc() {
        // Radius ~50 mm, chord ~2 mm, tiny 5e-6 mm radial discrepancy needs >1e-4 centre shift.
        let r = 50.0_f64;
        let a = [-1.0, (r * r - 1.0).sqrt()];
        let b = [1.0, (r * r - 1.0).sqrt() + 5e-6];
        let snapped = snap_arc_centre(a, b, [0.0, 0.0]).map(round10);
        let ra = (a[0] - snapped[0]).hypot(a[1] - snapped[1]);
        let rb = (b[0] - snapped[0]).hypot(b[1] - snapped[1]);
        assert!((ra - rb).abs() < 1e-8, "ra={ra} rb={rb}");
    }

    #[test]
    fn closed_curved_outline_matches_start_and_closing_precision() {
        let start = [0.421_052_631_6, 3.977_777_681_9];
        let mid = [-1.5, 3.708_099_243_5];
        let inner = [-1.5, 1.0];
        let o = Outline {
            direction: [0., 0., 1.],
            origin: [0., 0., 0.],
            axis: Some(Axis::Z),
            start,
            path: vec![
                Reach::Arc {
                    to: mid,
                    centre: [0., 0.],
                    sweep: -0.5,
                },
                Reach::Line { to: inner },
                Reach::Line { to: start },
            ],
        };
        let mut out = String::new();
        outline(&mut out, &o);
        let expected = format!("[{}, {}]", number_fine(start[1]), number_fine(start[0]));
        assert_eq!(
            out.matches(&expected).count(),
            2,
            "start and closing line must share precision:\n{out}"
        );
        // All vertices in a fine curved outline upgrade uniformly so tangent lines do not tilt.
        let r0 = 26.586_100_585_f64;
        let t_a = 1.322_499_1;
        let r_a = (r0 * r0 - t_a * t_a).sqrt();
        let t_b = -7.638_663_1;
        let r_b = (r0 * r0 - t_b * t_b).sqrt();
        let tight = Outline {
            direction: [0., 0., 1.],
            origin: [0., 0., 0.],
            axis: Some(Axis::Z),
            start: [t_a, r_a],
            path: vec![
                Reach::Line { to: [t_a, 0.] },
                Reach::Line { to: [t_b, 0.] },
                Reach::Line { to: [t_b, r_b] },
                Reach::Arc {
                    to: [t_a, r_a],
                    centre: [0., 0.],
                    sweep: 0.34,
                },
            ],
        };
        let mut out2 = String::new();
        outline(&mut out2, &tight);
        let fine_t_a = number_fine(t_a);
        assert!(
            out2.matches(&fine_t_a).count() >= 3,
            "tangent line vertices should share fine coordinate:\n{out2}"
        );
    }
}
