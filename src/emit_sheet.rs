//! Folded sheet metal as Partdown, with one thickness for all of it. Each bend takes its
//! place from the panels that it joins, and each panel ends where its bends begin, so the
//! rest follows when the thickness changes or a panel moves.

use crate::block::{Block, Holes, Prism};
use crate::emit::{number, number_fine, param, round10, snap_arc_centre};
use crate::emit_block::{LETTERS, Sheet, label, path, path_with, plane, shape, write_sketch};
use crate::flat::{Piece, near};
use crate::plan::Axis;
use crate::profile::{JOIN, P2};
use crate::recognised::V3;
use crate::sheet::Slant;
use crate::solid::{across, flatten};
use quiddity::kernel::geom::{cross, dot, sub};
use std::fmt::Write;

struct Bend<'a> {
    prism: &'a Prism,
    name: String,
    centre: P2,
    inner: f64,
    thick: f64,
    /// Its ends, each as the points on the inside and the outside of the sheet.
    ends: [[P2; 2]; 2],
    radius: String,
    /// Its centre as formulas.
    at: [String; 2],
}

/// A panel that a bend runs into, and where on it.
struct Joint {
    panel: usize,
    /// The inside of the bend is on the panel's high side.
    high: bool,
    /// Which of the bend's two coordinates runs along the panel's thickness.
    k: usize,
}

fn read<'a>(prism: &'a Prism, name: &str) -> Option<Bend<'a>> {
    let arcs: Vec<&Piece> = prism
        .outline
        .pieces
        .iter()
        .filter(|p| p.bow.is_some())
        .collect();
    let [mut inner, mut outer] = arcs[..] else {
        return None;
    };
    if inner.radius()? > outer.radius()? {
        std::mem::swap(&mut inner, &mut outer);
    }
    // The outline goes round, so one arc runs the other way.
    let ends = [[inner.end, outer.start], [inner.start, outer.end]];
    Some(Bend {
        prism,
        name: name.to_string(),
        centre: inner.bow?.centre,
        inner: inner.radius()?,
        thick: outer.radius()? - inner.radius()?,
        ends,
        radius: String::new(),
        at: [String::new(), String::new()],
    })
}

/// The panel square to the axes that a bend's end lies against.
fn joint(b: &Block, bend: &Bend, end: [P2; 2]) -> Option<Joint> {
    let way = across(bend.prism.axis);
    let k = (0..2).find(|k| (end[0][1 - k] - end[1][1 - k]).abs() < JOIN)?;
    let (inside, outside) = (end[0][k], end[1][k]);
    let middle = (bend.prism.lo + bend.prism.hi) / 2.;
    let panel = b.solids.iter().position(|s| {
        let touches = || {
            let mut p = [0.; 3];
            p[way[1 - k]] = end[0][1 - k];
            p[bend.prism.axis.index()] = middle;
            s.outline.distance(flatten(s.axis, p)) < JOIN
        };
        !s.is_bend()
            && s.axis.index() == way[k]
            && (s.lo - inside.min(outside)).abs() < JOIN
            && (s.hi - inside.max(outside)).abs() < JOIN
            && touches()
    })?;
    Some(Joint {
        panel,
        high: inside > outside,
        k,
    })
}

/// Everything that adds material, or nothing if the parts don't fit together as a sheet.
/// Holes that are drawn with their panel are added to `drawn`.
pub fn sheet(sheet: &mut Sheet, b: &Block, names: &[String], drawn: &mut Vec<usize>) -> bool {
    let mut bends: Vec<Bend> = Vec::new();
    for (s, n) in b.solids.iter().zip(names).filter(|(s, _)| s.is_bend()) {
        match read(s, n) {
            Some(b) => bends.push(b),
            None => return false,
        }
    }
    let Some(thick) = b.solids.iter().find(|s| !s.is_bend()).map(|s| s.hi - s.lo) else {
        return false;
    };
    if bends.is_empty()
        || !b.lofts.is_empty()
        || !b.tubes.is_empty()
        || !b.mouldings.is_empty()
        || !b.tapered.is_empty()
        || b.solids.iter().any(|s| !s.adds || !s.voids.is_empty())
        || b.solids
            .iter()
            .filter(|s| !s.is_bend())
            .any(|s| (s.hi - s.lo - thick).abs() > JOIN)
        || bends.iter().any(|b| (b.thick - thick).abs() > JOIN)
        || b.slants.iter().any(|s| (s.thickness - thick).abs() > JOIN)
    {
        return false;
    }
    param(&mut sheet.params, "thickness", thick, "Sheet thickness");
    sheet.thickness = Some(thick);
    let mut radii: Vec<f64> = Vec::new();
    for b in &bends {
        if !radii.iter().any(|r| (r - b.inner).abs() < JOIN) {
            radii.push(b.inner);
        }
    }
    let radius = |r: f64| {
        let i = radii.iter().position(|q| (q - r).abs() < JOIN).unwrap_or(0);
        if radii.len() == 1 {
            "bend_r".into()
        } else {
            format!("bend_r_{}", i + 1)
        }
    };
    for r in &radii {
        param(
            &mut sheet.params,
            &radius(*r),
            *r,
            "Radius inside the bends",
        );
    }

    // Where each panel is.
    let mut lows: Vec<(Axis, f64, String)> = Vec::new();
    for (s, n) in b.solids.iter().zip(names).filter(|(s, _)| !s.is_bend()) {
        let letter = LETTERS[s.axis.index()];
        let same = |l: &&(Axis, f64, String)| l.0 == s.axis && (l.1 - s.lo).abs() < JOIN;
        if lows.iter().any(|l| same(&l)) {
            continue;
        }
        let low = format!("{n}_{letter}");
        let what = format!("{} place along {letter}", label(n));
        param(&mut sheet.params, &low, s.lo, &what);
        sheet.heights.push((s.axis, s.lo, low.clone()));
        let _ = writeln!(sheet.body, "  let {n}_hi = {low} + thickness");
        sheet.heights.push((s.axis, s.hi, format!("{n}_hi")));
        lows.push((s.axis, s.lo, low));
    }
    let place = |panel: &Prism| {
        let same = |l: &&(Axis, f64, String)| l.0 == panel.axis && (l.1 - panel.lo).abs() < JOIN;
        lows.iter()
            .find(same)
            .map(|l| l.2.clone())
            .unwrap_or_default()
    };

    // Each bend's centre, from the inside of each panel.
    let mut joints: Vec<(usize, Joint)> = Vec::new();
    for (i, bend) in bends.iter_mut().enumerate() {
        bend.radius = radius(bend.inner);
        let way = across(bend.prism.axis);
        let mut at = [None, None];
        for end in bend.ends {
            let Some(j) = joint(b, bend, end) else {
                continue;
            };
            let low = place(&b.solids[j.panel]);
            let face = if j.high {
                format!("{low} + thickness")
            } else {
                low
            };
            let sign = if bend.centre[j.k] > end[0][j.k] {
                "+"
            } else {
                "-"
            };
            at[j.k] = Some(format!("{face} {sign} {}", bend.radius));
            joints.push((i, j));
        }
        for k in 0..2 {
            let name = format!("{}_{}", bend.name, LETTERS[way[k]]);
            let from = at[k].clone().unwrap_or_else(|| number(bend.centre[k]));
            let _ = writeln!(sheet.body, "  let {name} = {from}");
            bend.at[k] = name;
        }
    }

    for (i, (s, n)) in b.solids.iter().zip(names).enumerate() {
        sheet.body.push('\n');
        let from = if s.axis == Axis::Y { s.hi } else { s.lo };
        if let Some(bend) = bends.iter().find(|b| b.name == *n) {
            let length = format!("{n}_length");
            param(
                &mut sheet.params,
                &length,
                s.hi - s.lo,
                &format!("{} length", label(n)),
            );
            let on = plane(s.axis, &number(from));
            let bend_outline = arcs(bend);
            write_sketch(&mut sheet.body, &format!("{n}_plan"), &on, &bend_outline);
            let _ = writeln!(sheet.body, "  {n} = extrude({n}_plan, {length})");
            continue;
        }
        // Ends that a bend runs into are where that bend's centre is.
        let mut tied = false;
        let mine: Vec<&(usize, Joint)> = joints.iter().filter(|j| j.1.panel == i).collect();
        let mut pieces = s.outline.pieces.clone();
        let m = pieces.len();
        let verts: Vec<P2> = pieces.iter().map(|p| p.start).collect();
        for k in 0..m {
            pieces[k].end = verts[(k + 1) % m];
        }
        for k in 0..m {
            if let Some(b) = &mut pieces[k].bow {
                let a = verts[k].map(round10);
                let end = verts[(k + 1) % m].map(round10);
                let c = b.centre.map(round10);
                if (crate::flat::dist(a, c) - crate::flat::dist(end, c)).abs() > 1e-9 {
                    b.centre = snap_arc_centre(a, end, b.centre);
                }
            }
        }
        let outline = path_with(&pieces, &mut |p: P2| {
            let mut out = p.map(number_fine);
            for (at, j) in &mine {
                let bend = &bends[*at];
                let (along, other) = (bend.prism.axis.index(), across(bend.prism.axis)[1 - j.k]);
                let [u, v] = across(s.axis);
                let (a, o) = if u == along { (p[0], 1) } else { (p[1], 0) };
                debug_assert!([u, v][o] == other);
                if (p[o] - bend.centre[1 - j.k]).abs() < JOIN
                    && a > bend.prism.lo - JOIN
                    && a < bend.prism.hi + JOIN
                {
                    out[o].clone_from(&bend.at[1 - j.k]);
                    tied = true;
                }
            }
            format!("[{}, {}]", out[0], out[1])
        });
        let outline = if tied { outline } else { shape(sheet, s, n) };
        let at = sheet.height_or_number(s.axis, from);
        write_sketch(
            &mut sheet.body,
            &format!("{n}_plan"),
            &plane(s.axis, &at),
            &outline,
        );
        let _ = writeln!(sheet.body, "  {n} = extrude({n}_plan, thickness)");
    }
    for (i, s) in b.slants.iter().enumerate() {
        let n = if b.slants.len() == 1 {
            "leaning_panel".to_string()
        } else {
            format!("leaning_panel_{}", i + 1)
        };
        let rest = Block {
            drafted: Vec::new(),
            slants: Vec::new(),
            skews: Vec::new(),
            ..b.clone()
        };
        let mine: Vec<usize> = (0..b.holes.len())
            .filter(|i| through(&b.holes[*i], s, &rest))
            .collect();
        let holes: Vec<&Holes> = mine.iter().map(|i| &b.holes[*i]).collect();
        slanted(sheet, s, &n, &bends, &holes);
        drawn.extend(mine);
    }
    true
}

/// A bend's section, from its centre outward.
fn arcs(bend: &Bend) -> String {
    let point = |p: P2, reach: &str| {
        let l = crate::flat::dist(p, bend.centre);
        let each = |k: usize| {
            let d = (p[k] - bend.centre[k]) / l;
            let c = &bend.at[k];
            let sign = if d < 0. { "-" } else { "+" };
            match d.abs() {
                d if d < 1e-9 => c.clone(),
                d if d > 1. - 1e-9 => format!("{c} {sign} {reach}"),
                d => format!("{c} {sign} {} * {reach}", number_long(d)),
            }
        };
        format!("[{}, {}]", each(0), each(1))
    };
    let (inner, outer) = (
        bend.radius.clone(),
        format!("({} + thickness)", bend.radius),
    );
    path_with(&bend.prism.outline.pieces, &mut |p| {
        if near(p, bend.centre) {
            format!("[{}, {}]", bend.at[0], bend.at[1])
        } else if crate::flat::dist(p, bend.centre) < bend.inner + JOIN {
            point(p, &inner)
        } else {
            point(p, &outer)
        }
    })
}

/// Enough digits that a direction doesn't shift what is far along it.
fn number_long(v: f64) -> String {
    format!("{}", (v * 1e14).round() / 1e14 + 0.)
}

/// Whether holes go plainly through a leaning panel and nothing else.
fn through(h: &Holes, s: &Slant, rest: &Block) -> bool {
    let plain = h.depth.is_none()
        && h.point.is_none()
        && h.counterbore.is_none()
        && h.countersink.is_none();
    let back = h.into.map(|v| -v);
    plain
        && dot(h.into, s.out).abs() > 1. - 1e-9
        && h.at.iter().all(|p| {
            s.outline.contains(s.flat(*p))
                && !rest.meets(*p, h.into, h.diameter / 2.)
                && !rest.meets(*p, back, h.diameter / 2.)
        })
}

fn slanted(sheet: &mut Sheet, s: &Slant, n: &str, bends: &[Bend], holes: &[&Holes]) {
    let y = cross(s.out, s.x);
    let mut origin = s.origin.map(number);
    let mut shift = 0.;
    for bend in bends {
        let i = bend.prism.axis.index();
        let mut centre = s.origin;
        let way = across(bend.prism.axis);
        (centre[way[0]], centre[way[1]]) = (bend.centre[0], bend.centre[1]);
        if s.x[i].abs() < 1. - 1e-9 {
            continue;
        }
        let from = sub(s.origin, centre);
        let deep = dot(from, s.out);
        // The bend is inside the panel's back, or inside its front.
        let (sign, reach) = if (deep - bend.inner).abs() < JOIN {
            (1., bend.radius.clone())
        } else if (deep + bend.inner + s.thickness).abs() < JOIN {
            (-1., format!("({} + thickness)", bend.radius))
        } else {
            continue;
        };
        let start = dot(from, y);
        let ends_here = s
            .outline
            .pieces
            .iter()
            .any(|p| (p.start[1] + start).abs() < JOIN && (p.end[1] + start).abs() < JOIN);
        if !ends_here {
            continue;
        }
        shift = start;
        for k in 0..2 {
            let d = s.out[way[k]] * sign;
            let sign = if d < 0. { "-" } else { "+" };
            origin[way[k]] = format!("{} {sign} {} * {reach}", bend.at[k], number_long(d.abs()));
        }
        break;
    }
    let direction = |p: V3| format!("[{}]", p.map(number_long).join(", "));
    let shifted: Vec<Piece> = s
        .outline
        .pieces
        .iter()
        .map(|p| Piece {
            start: [p.start[0], p.start[1] + shift],
            end: [p.end[0], p.end[1] + shift],
            bow: p.bow.map(|b| crate::flat::Bow {
                centre: [b.centre[0], b.centre[1] + shift],
                ccw: b.ccw,
            }),
            curve: p.curve,
        })
        .collect();
    let mut rhs = path(&shifted);
    for (i, h) in holes.iter().enumerate() {
        let size = format!(
            "{n}_hole_{}d",
            if holes.len() == 1 {
                String::new()
            } else {
                format!("{}_", i + 1)
            }
        );
        param(
            &mut sheet.params,
            &size,
            h.diameter,
            &format!("{} hole diameter", label(n)),
        );
        for p in &h.at {
            let q = s.flat(*p);
            let at = [q[0], q[1] + shift].map(number).join(", ");
            let _ = write!(rhs, " - circle(d: {size}, center: [{at}])");
        }
    }
    let _ = writeln!(
        sheet.body,
        "\n  frame {n}_base = place(origin: [{}], z: {}, x: {})",
        origin.join(", "),
        direction(s.out),
        direction(s.x),
    );
    write_sketch(
        &mut sheet.body,
        &format!("{n}_plan"),
        &format!("{n}_base"),
        &rhs,
    );
    let _ = writeln!(sheet.body, "  {n} = extrude({n}_plan, thickness)");
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::flat::{Bow, Loop};

    #[test]
    fn skips_arc_band_whose_radial_thickness_differs_from_slabs() {
        let disc = Loop {
            pieces: vec![Piece {
                start: [6., 0.],
                end: [6., 0.],
                bow: Some(Bow {
                    centre: [0., 0.],
                    ccw: true,
                }),
                curve: 0,
            }],
        };
        let band = Loop {
            pieces: vec![
                Piece {
                    start: [5., 0.],
                    end: [-5., 0.],
                    bow: Some(Bow {
                        centre: [0., 0.],
                        ccw: true,
                    }),
                    curve: 0,
                },
                Piece::line([-5., 0.], [-6., 0.]),
                Piece {
                    start: [-6., 0.],
                    end: [6., 0.],
                    bow: Some(Bow {
                        centre: [0., 0.],
                        ccw: false,
                    }),
                    curve: 0,
                },
                Piece::line([6., 0.], [5., 0.]),
            ],
        };
        let b = Block {
            solids: vec![
                Prism {
                    adds: true,
                    axis: Axis::Z,
                    lo: -4.,
                    hi: -1.,
                    outline: disc,
                    voids: Vec::new(),
                    named: None,
                },
                Prism {
                    adds: true,
                    axis: Axis::Z,
                    lo: -1.,
                    hi: 1.,
                    outline: band,
                    voids: Vec::new(),
                    named: None,
                },
            ],
            lofts: Vec::new(),
            tubes: Vec::new(),
            mouldings: Vec::new(),
            tapered: Vec::new(),
            drafted: Vec::new(),
            slants: Vec::new(),
            skews: Vec::new(),
            rounded: None,
            flush: false,
            trims: Vec::new(),
            crowns: Vec::new(),
            edges: Vec::new(),
            cuts: Vec::new(),
            cut_edges: Vec::new(),
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [-6., -6., -4.],
            hi: [6., 6., 4.],
        };
        let mut s = Sheet::default();
        let names = vec!["base".into(), "bend".into()];
        let mut drawn = Vec::new();
        assert!(!sheet(&mut s, &b, &names, &mut drawn));
    }
}
