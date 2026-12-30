//! Parts whose plain faces and edges are stored as rational B-splines, as some exporters write
//! them, come out as they do when they're stored plainly. Those that are only nearly plain don't.

use super::*;
use crate::decompile;
use crate::plan::Style;
use crate::pointed::pole;
use quiddity::kernel::brep_write::{WriteOptions, write_step};
use std::collections::BTreeSet;
use std::f64::consts::FRAC_PI_2;
use std::path::PathBuf;

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(format!("tests/fixtures/{name}.step"))
}

/// Circle arcs from `a` to `b` of a quarter turn at most, as angles, how far out each control
/// point is and its weight, with the knots of a quadratic through them.
fn arcs(a: f64, b: f64) -> (Vec<(f64, f64, f64)>, Vec<f64>) {
    let n = ((b - a).abs() / FRAC_PI_2 - 1e-9).ceil().max(1.);
    let half = (b - a) / n / 2.;
    let (mut points, mut knots) = (vec![(a, 1., 1.)], vec![0.; 3]);
    let mut k = 0.;
    while k < n {
        let mid = a + (2. * k + 1.) * half;
        points.push((mid, 1. / half.cos(), half.cos()));
        points.push((mid + half, 1., 1.));
        k += 1.;
        knots.extend([k, k]);
    }
    knots.push(k);
    (points, knots)
}

/// Any plain surface over a range of its parameters, as a spline. Its control points are moved
/// by `bend`, which is given how far along each is from 0 to 1.
fn spline(
    surface: &Surface,
    (u0, u1, v0, v1): (f64, f64, f64, f64),
    bend: &dyn Fn(f64) -> f64,
) -> Option<NurbsSurface> {
    let straight = |a: f64, b: f64| (vec![(a, 1., 1.), (b, 1., 1.)], vec![0., 0., 1., 1.]);
    // A quadratic that is straight has room for a bend.
    let line = |a: f64, b: f64| {
        (
            vec![(a, 1., 1.), ((a + b) / 2., 1., 1.), (b, 1., 1.)],
            vec![0., 0., 0., 1., 1., 1.],
        )
    };
    let ((us, ku), (vs, kv)) = match surface {
        Surface::Plane { .. } => (straight(u0, u1), line(v0, v1)),
        Surface::Cylinder { .. } | Surface::Cone { .. } => (arcs(u0, u1), line(v0, v1)),
        _ => (arcs(u0, u1), arcs(v0, v1)),
    };
    let last = vs.len() - 1;
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for (u, out_u, w_u) in &us {
        let mut row = Vec::new();
        for (j, (v, out_v, _)) in vs.iter().enumerate() {
            #[allow(clippy::cast_precision_loss)]
            let bent = bend(j as f64 / last as f64);
            let (s, c) = u.sin_cos();
            let round = |frame: &Frame, r: f64, h: f64| {
                let r = (r + bent) * out_u;
                frame.to_world([r * c, r * s, h])
            };
            row.push(match surface {
                Surface::Plane { frame } => frame.to_world([*u, *v, bent]),
                Surface::Cylinder { frame, radius } => round(frame, *radius, *v),
                Surface::Cone {
                    frame,
                    radius,
                    semi_angle,
                } => round(frame, radius + v * semi_angle.sin(), v * semi_angle.cos()),
                Surface::Sphere { frame, radius } => {
                    let r = radius * out_v;
                    round(frame, r * v.cos(), r * v.sin())
                }
                Surface::Torus {
                    frame,
                    major,
                    minor,
                } => {
                    let r = minor * out_v;
                    round(frame, major + r * v.cos(), r * v.sin())
                }
                _ => return None,
            });
        }
        points.push(row);
        weights.push(vs.iter().map(|(_, _, w_v)| w_u * w_v).collect());
    }
    let (du, dv) = (ku.len() - us.len() - 1, kv.len() - vs.len() - 1);
    NurbsSurface::new(du, dv, points, weights, ku, kv)
}

fn spline_curve(curve: &Curve, a: V3, b: V3, closed: bool, forward: bool) -> Option<NurbsCurve> {
    let (a, b) = if forward { (a, b) } else { (b, a) };
    match curve {
        Curve::Line { .. } => NurbsCurve::new(1, vec![a, b], vec![1.; 2], vec![0., 0., 1., 1.]),
        Curve::Circle { frame, radius } => {
            let (from, mut to) = (curve.parameter(a), curve.parameter(b));
            if closed || to <= from {
                to += TAU;
            }
            let to = if closed { from + TAU } else { to };
            let (points, knots) = arcs(from, to);
            let at = |(t, out, _): &(f64, f64, f64)| {
                let r = radius * out;
                frame.to_world([r * t.cos(), r * t.sin(), 0.])
            };
            let weights = points.iter().map(|p| p.2).collect();
            NurbsCurve::new(2, points.iter().map(at).collect(), weights, knots)
        }
        _ => None,
    }
}

/// A part with all its plain faces and edges as splines, and how many of its faces are. Every
/// other face is turned over, with its own sense the other way to make up for it.
fn disguised(part: &Part, bend: &dyn Fn(f64) -> f64) -> (Vec<u8>, usize) {
    let (mut faces, mut edges) = (part.faces.clone(), part.edges.clone());
    let mut count = 0;
    for (f, face) in faces.iter_mut().enumerate() {
        let Some(range) = part.uv_bounds(f) else {
            continue;
        };
        if let Some(mut surface) = spline(&part.faces[f].surface, range, bend) {
            if f % 2 == 1 {
                surface.control_points.reverse();
                surface.weights.reverse();
                let last = surface.knots_u[surface.knots_u.len() - 1];
                surface.knots_u = surface.knots_u.iter().rev().map(|k| last - k).collect();
                face.reversed = !face.reversed;
            }
            face.surface = Surface::Freeform {
                kind: "BSPLINE",
                surface: Box::new(surface),
            };
            face.pcurves.clear();
            count += 1;
        }
    }
    for edge in &mut edges {
        let closed = edge.vertices.0 == edge.vertices.1;
        if let Some(c) = spline_curve(&edge.curve, edge.start, edge.end, closed, edge.same_sense) {
            edge.curve = Curve::Nurbs(c);
        }
    }
    let part = Part::new(faces, edges, part.solids.clone());
    let bytes = write_step(&part, &WriteOptions::new("solid")).unwrap().0;
    (bytes, count)
}

fn read(name: &str) -> Part {
    quiddity::read_step(&std::fs::read(fixture(name)).unwrap()).unwrap()
}

fn convert(name: &str, bytes: &[u8]) -> Result<String, String> {
    let dir = std::env::temp_dir().join(format!("downpart-plain-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join(format!("{name}.step"));
    std::fs::write(&path, bytes).unwrap();
    let done = decompile(&path, Style::Auto).map(|d| d.source);
    std::fs::remove_file(&path).unwrap();
    done
}

/// Not here: `drill_point`, whose drill leaves a flat 0.0001 mm across that hides its tip, and
/// parts drawn from their other side or with a last decimal changed.
const SAME: [&str; 30] = [
    "angle_bracket",
    "balls",
    "blind_from_top_y",
    "bosses",
    "bush_cbore_y",
    "clipped_bracket",
    "cone_on_block",
    "countersunk",
    "crossed_channels",
    "face_groove",
    "filleted_stepped_shaft",
    "flat",
    "gramil_blade_retainer",
    "gramil_drive_plate",
    "gramil_shaft",
    "gramil_shank",
    "grooved_peg",
    "hex_nut",
    "hollow_elbow",
    "internal_void",
    "keyed_shaft",
    "offcentre_hole",
    "plate",
    "ribbed",
    "steps_x_offset",
    "steps_y_offset",
    "taper",
    "tapered_post",
    "thumbwheel_screw",
    "turned_rot37",
];

#[test]
fn parts_stored_as_splines_convert_as_they_do_when_stored_plainly() {
    for name in SAME {
        let part = read(name);
        let (bytes, count) = disguised(&part, &|_| 0.);
        assert_eq!(count, part.faces.len(), "{name}");
        let hidden = quiddity::read_step(&bytes).unwrap();
        let (_, shown) = plain(&hidden).unwrap_or_else(|| panic!("{name} stays as splines"));
        for (f, face) in shown.faces.iter().enumerate() {
            assert_eq!(
                face.surface.kind(),
                part.faces[f].surface.kind(),
                "{name} face {f}"
            );
        }
        let stored = decompile(&fixture(name), Style::Auto).unwrap().source;
        assert_eq!(convert(name, &bytes).unwrap(), stored, "{name}");
    }
}

#[test]
fn faces_that_are_only_nearly_plain_stay_as_they_are() {
    for name in [
        "bush_cbore_y",
        "filleted_stepped_shaft",
        "countersunk",
        "plate",
    ] {
        let part = read(name);
        for (f, face) in part.faces.iter().enumerate() {
            let range = part.uv_bounds(f).unwrap();
            // Bulged by some part of a millimetre halfway along.
            let bulged = |by: f64| {
                let bend = move |t: f64| if (0.4..0.6).contains(&t) { 2. * by } else { 0. };
                spline(&face.surface, range, &bend).unwrap()
            };
            let what = format!("{name} face {f}");
            assert!(plain_surface(&bulged(0.), REACH).is_some(), "{what}");
            for by in [2.5e-5, 1e-3, 0.1] {
                let shape = plain_surface(&bulged(by), REACH).map(|s| s.0);
                // A flat one bulged may be part of a large round, and a round part of another.
                if let Some(shape) = &shape {
                    let all = samples(&bulged(by), 50);
                    assert!(
                        all.iter().all(|p| close(p.0, shape, REACH)),
                        "{what} by {by}"
                    );
                }
                let straight = matches!(
                    face.surface,
                    Surface::Cylinder { .. } | Surface::Cone { .. }
                );
                // One bulged by enough to tell is the side of a barrel, which was looked at above.
                let barrel = by >= 0.1 && matches!(&shape, Some(s) if crate::pointed::crosses(s));
                assert!(
                    !straight || barrel || shape.is_none(),
                    "{what} by {by}: {shape:?}"
                );
            }
        }
    }
}

#[test]
fn a_part_that_bulges_is_not_drawn_plain() {
    let part = read("bush_cbore_y");
    let (bytes, _) = disguised(&part, &|t| if t == 0.5 { 0.1 } else { 0. });
    let stored = decompile(&fixture("bush_cbore_y"), Style::Auto).unwrap();
    assert_ne!(convert("bulged", &bytes), Ok(stored.source));
}

#[test]
fn a_part_without_splines_is_left_alone() {
    for name in ["plate", "gramil_shank", "ball"] {
        assert!(plain(&read(name)).is_none(), "{name}");
    }
    // One wall of this follows a curve that is no circle.
    let shell = plain(&read("spline_shell"));
    assert!(shell.is_none());
}

#[test]
fn every_kind_is_found_at_an_angle_and_facing_either_way() {
    let z = unit([0.3, -0.5, 0.8]).unwrap();
    let frame = turned([12.5, -7.25, 3.125], z, [1., 0., 0.]).unwrap();
    let shapes = [
        (Surface::Plane { frame }, (-3., 9., 2., 5.)),
        (
            Surface::Cylinder { frame, radius: 6.5 },
            (0.4, 1.1, -2., 9.),
        ),
        (
            Surface::Cone {
                frame,
                radius: 4.,
                semi_angle: 0.6,
            },
            // Up to its tip.
            (-1., 3., -4. / 0.6f64.sin(), 3.),
        ),
        (
            Surface::Sphere { frame, radius: 8. },
            (0., 2., 0.2, FRAC_PI_2),
        ),
        (Surface::Sphere { frame, radius: 8. }, (0., TAU, -0.4, 0.9)),
        (
            Surface::Torus {
                frame,
                major: 20.,
                minor: 1.5,
            },
            (0.2, 1.3, 1., 2.5),
        ),
        (
            Surface::Torus {
                frame,
                major: 9.,
                minor: 8.,
            },
            (0., TAU, 0., TAU),
        ),
        // Up to a point on the axis, with the arc's centre beyond it and short of it.
        (pointed(frame, -5.), (0., TAU, 0.3, pole(-5., 8.))),
        (pointed(frame, 2.), (0.2, 1.3, -1., pole(2., 8.))),
    ];
    for (shape, range) in shapes {
        let there = spline(&shape, range, &|_| 0.).unwrap();
        let mut back = there.clone();
        back.control_points.reverse();
        back.weights.reverse();
        let (a, flipped_a) = plain_surface(&there, REACH).unwrap_or_else(|| panic!("{shape:?}"));
        let (b, flipped_b) = plain_surface(&back, REACH).unwrap_or_else(|| panic!("{shape:?}"));
        assert_eq!(a.kind(), shape.kind());
        assert_eq!(b.kind(), shape.kind());
        // Their normals are opposite, whether by the surface or by the flag.
        let (u, v) = (0.3 * range.0 + 0.7 * range.1, 0.6 * range.2 + 0.4 * range.3);
        let p = shape.value(u, v);
        let facing = |s: &Surface, flipped: bool| {
            let (u, v) = s.parameters(p, None).unwrap();
            assert!(norm(sub(s.value(u, v), p)) < 1e-6, "{shape:?} {s:?}");
            scale(s.normal(u, v).unwrap(), if flipped { -1. } else { 1. })
        };
        let true_way = shape.normal(u, v).unwrap();
        assert!(dot(facing(&a, flipped_a), true_way) > 0.999, "{shape:?}");
        assert!(dot(facing(&b, flipped_b), true_way) < -0.999, "{shape:?}");
    }
}

fn pointed(frame: Frame, major: f64) -> Surface {
    Surface::Torus {
        frame,
        major,
        minor: 8.,
    }
}

/// The part of such a torus past the axis is inside a solid, so no face is on it.
#[test]
fn only_the_outside_of_a_torus_that_crosses_its_axis_counts() {
    let frame = Frame::new([1., 2., 3.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
    for major in [-5., -0.5, 0.5, 2., 7.] {
        let (shape, end) = (pointed(frame, major), pole(major, 8.));
        let on = |range, by: f64| {
            let bend = move |t: f64| if (0.4..0.6).contains(&t) { 2. * by } else { 0. };
            let spline = spline(&shape, range, &bend).unwrap();
            patches(&spline).iter().all(|p| lies_on(p, &shape, REACH))
        };
        for (from, to) in [(-end, end), (0.1 * end, 0.7 * end), (0.5 * end, end)] {
            assert!(on((0., 1.5, from, to), 0.), "{major} {from}");
            for by in [2.5e-5, 1e-3, 0.1, -2.5e-5, -0.1] {
                assert!(!on((0., 1.5, from, to), by), "{major} {from} {by}");
            }
        }
        for (from, to) in [(end + 0.05, end + 0.4), (end - 0.2, end + 0.2)] {
            assert!(!on((0., 1.5, from, to), 0.), "{major} {from}");
        }
    }
}

#[test]
fn a_crowned_pin_stored_as_splines_converts() {
    let part = read("crowned_pin");
    let (bytes, _) = disguised(&part, &|_| 0.);
    let (_, shown) = plain(&quiddity::read_step(&bytes).unwrap()).unwrap();
    let pointed = |p: &Part| {
        let faces = p.faces.iter();
        faces
            .filter(|f| crate::pointed::crosses(&f.surface))
            .count()
    };
    // The slot leaves two pieces of one end, which are arcs turned about an axis in the file.
    assert_eq!((pointed(&part), pointed(&shown)), (2, 3));
    let source = convert("crowned_pin", &bytes).unwrap();
    assert_eq!(source.matches("arc(").count(), 2, "{source}");
}

fn weightless(points: Vec<V3>, degree: usize, knots: Vec<f64>) -> NurbsCurve {
    let weights = vec![1.; points.len()];
    NurbsCurve::new(degree, points, weights, knots).unwrap()
}

/// The usual cubics that stand for a circle of radius 10, some number to the turn.
fn cubics(n: u32) -> NurbsCurve {
    let turn = TAU / f64::from(n);
    let k = 4. / 3. * (turn / 4.).tan();
    let mut points = vec![[10., 0., 0.]];
    let mut knots = vec![0.; 4];
    for i in 0..n {
        let (a, b) = (f64::from(i) * turn, f64::from(i + 1) * turn);
        let at = |t: f64, k: f64| {
            [
                10. * (t.cos() - k * t.sin()),
                10. * (t.sin() + k * t.cos()),
                0.,
            ]
        };
        points.extend([at(a, k), at(b, -k), at(b, 0.)]);
        knots.extend([f64::from(i + 1); 3]);
    }
    knots.push(f64::from(n));
    weightless(points, 3, knots)
}

#[test]
fn a_circle_drawn_with_cubics_counts_when_they_are_close_enough() {
    let Some(Curve::Circle { frame, radius }) = plain_curve(&cubics(16), REACH) else {
        panic!("16 to the turn is close enough");
    };
    assert!((radius - 10.).abs() < 1e-12 && norm(frame.origin) < 1e-12);
    assert!(frame.z[2] > 0.999);
    // These are 0.0027 and 0.00003 mm out.
    assert!(plain_curve(&cubics(4), REACH).is_none());
    assert!(plain_curve(&cubics(9), REACH).is_none());
}

#[test]
fn curves_that_turn_back_or_go_round_twice_stay_as_they_are() {
    let line = |along: [f64; 3]| {
        let points = along.map(|x| [x, 2. * x, 0.]).to_vec();
        plain_curve(&weightless(points, 2, vec![0., 0., 0., 1., 1., 1.]), REACH)
    };
    assert!(matches!(line([0., 1., 3.]), Some(Curve::Line { .. })));
    assert!(line([0., 5., 3.]).is_none());

    let frame = turned([0.; 3], [0., 0., 1.], [1., 0., 0.]).unwrap();
    let round = |turns: f64| {
        let (points, knots) = arcs(0., turns * TAU);
        let at = |(t, out, _): &(f64, f64, f64)| {
            frame.to_world([5. * out * t.cos(), 5. * out * t.sin(), 0.])
        };
        let weights = points.iter().map(|p| p.2).collect();
        plain_curve(
            &NurbsCurve::new(2, points.iter().map(at).collect(), weights, knots).unwrap(),
            REACH,
        )
    };
    assert!(matches!(round(1.), Some(Curve::Circle { .. })));
    assert!(matches!(round(0.1), Some(Curve::Circle { .. })));
    assert!(round(1.25).is_none());
}

#[test]
fn a_spline_is_the_same_cut_into_pieces() {
    // Its knots neither end it nor are evenly spaced, and one is double.
    let knots = [0., 1., 2., 3., 4.5, 4.5, 5., 7., 8., 9., 11.];
    let points = [
        [0., 0., 0.],
        [1., 3., 0.],
        [4., 4., 1.],
        [6., 1., 2.],
        [7., -2., 1.],
        [9., 0., 0.],
        [11., 2., -1.],
    ];
    let weights = [1., 0.5, 2., 1., 0.7, 1.3, 1.];
    let curve = NurbsCurve::new(3, points.to_vec(), weights.to_vec(), knots.to_vec()).unwrap();
    let row: Vec<_> = points
        .iter()
        .zip(weights)
        .map(|(p, w)| weighted(*p, w))
        .collect();
    let stops = curve.breaks();
    let cut = pieces(&row, &knots, 3);
    assert_eq!(cut.len(), stops.len() - 1);
    for (piece, ends) in cut.iter().zip(stops.windows(2)) {
        for t in [0., 0.2, 0.5, 0.9, 1.] {
            let mut left = piece.clone();
            while left.len() > 1 {
                left = left
                    .windows(2)
                    .map(|w| std::array::from_fn(|c| (1. - t) * w[0][c] + t * w[1][c]))
                    .collect();
            }
            let [x, y, z, w] = left[0];
            let want = curve.value(ends[0] + t * (ends[1] - ends[0]));
            assert!(norm(sub(scale([x, y, z], 1. / w), want)) < 1e-12, "{t}");
        }
    }
}

/// A cap cut from a ball of radius 10 at a height of 6, whose rim runs one way or the other.
/// Its round face is stored as a spline of no more than the cap. All of it may be of another size.
fn cap(anticlockwise: bool, size: f64, bend: &dyn Fn(f64) -> f64) -> Part {
    use quiddity::kernel::brep::{Edge, Face, Loop, Solid};
    let frame = |z: f64| Frame::new([0., 0., z], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
    let curve = Curve::Circle {
        frame: frame(6. * size),
        radius: 8. * size,
    };
    let samples = (0..=64).map(|k| curve.value(f64::from(k) / 64. * TAU));
    let start = [8. * size, 0., 6. * size];
    let rim = Edge::new(curve.clone(), start, start, (0, 0), true, samples.collect());
    let ball = Surface::Sphere {
        frame: frame(0.),
        radius: 10. * size,
    };
    let range = (0., TAU, 0.6f64.asin(), FRAC_PI_2);
    let round = Surface::Freeform {
        kind: "BSPLINE",
        surface: Box::new(spline(&ball, range, bend).unwrap()),
    };
    let mut round = Face::new(round, vec![Loop::new(vec![(0, anticlockwise)])]);
    let mut flat = Face::new(
        Surface::Plane {
            frame: frame(6. * size),
        },
        vec![Loop::new(vec![(0, !anticlockwise)])],
    );
    flat.reversed = true;
    round.solid = Some(0);
    flat.solid = Some(0);
    Part::new(vec![round, flat], vec![rim], vec![Solid::new(vec![0, 1])])
}

fn written(part: &Part) -> Part {
    let options = WriteOptions::new("solid");
    quiddity::read_step(&write_step(part, &options).unwrap().0).unwrap()
}

#[test]
fn a_rim_that_runs_the_wrong_way_does_not_give_the_rest_of_the_ball() {
    let good = written(&cap(true, 1., &|_| 0.));
    let (_, shown) = plain(&good).unwrap();
    assert!(matches!(shown.faces[0].surface, Surface::Sphere { .. }));
    assert!((shown.bounds().min[2] - 6.).abs() < 1e-6);

    // The spline ends at the rim, so it can only be the cap, but a whole ball has both.
    let bad = cap(false, 1., &|_| 0.);
    let mut faces = bad.faces.clone();
    faces[0].surface = shown.faces[0].surface.clone();
    let rest = Part::new(faces, bad.edges.clone(), bad.solids.clone());
    assert!(!same_faces(&good, &rest, &[0]));
    assert!(same_faces(&good, &shown, &[0]));
    assert!(plain(&written(&bad)).is_none());

    // Nor may a face be turned inside out.
    let mut faces = shown.faces.clone();
    faces[0].reversed = !faces[0].reversed;
    let inside_out = Part::new(faces, shown.edges.clone(), shown.solids.clone());
    assert!(!same_faces(&good, &inside_out, &[0]));
}

#[test]
fn curves_in_a_splines_own_parameters_go_with_it() {
    use quiddity::kernel::brep::Pcurve;
    let part = read("bush_cbore_y");
    let hidden = quiddity::read_step(&disguised(&part, &|_| 0.).0).unwrap();
    let mut faces = hidden.faces.clone();
    // One face is plain already, and only its edges change.
    let own = (0..faces.len())
        .find(|f| matches!(part.faces[*f].surface, Surface::Plane { .. }))
        .unwrap();
    faces[own].surface = part.faces[own].surface.clone();
    faces[own].reversed = part.faces[own].reversed;
    for face in &mut faces {
        let edges: BTreeSet<usize> = face
            .loops
            .iter()
            .flat_map(|l| &l.edges)
            .map(|e| e.0)
            .collect();
        // Along the spline from 0 to 1, which on a cylinder is a part of a turn and of 1 mm.
        let line = Pcurve::Line {
            point: (0., 1.),
            dir: (1., 0.),
        };
        face.pcurves = edges.into_iter().map(|e| (e, line.clone())).collect();
    }
    // Some of the edges are plain already, so only their faces' change can make those go.
    let mut edges = hidden.edges.clone();
    for edge in edges.iter_mut().step_by(2) {
        if let Curve::Nurbs(c) = &edge.curve {
            edge.curve = plain_curve(c, REACH).unwrap();
        }
    }
    let marked = Part::new(faces, edges, hidden.solids.clone());
    let (_, shown) = plain(&marked).unwrap();
    for (f, face) in shown.faces.iter().enumerate() {
        assert_eq!(face.surface.kind(), part.faces[f].surface.kind());
        let stale = |e: usize| f != own || matches!(marked.edges[e].curve, Curve::Nurbs(_));
        // The part read back has its edges in another order, so these are only counted.
        let kept = marked.faces[f]
            .pcurves
            .iter()
            .filter(|p| !stale(p.0))
            .count();
        assert!(face.pcurves.len() <= kept, "face {f}: {:?}", face.pcurves);
    }
}

#[test]
fn a_circle_is_held_to_its_reach_out_and_up_together() {
    let (points, knots) = arcs(0., TAU);
    let weights: Vec<f64> = points.iter().map(|p| p.2).collect();
    // One point of a whole circle is moved out and up by as much.
    let moved = |by: f64| {
        let mut places: Vec<V3> = points
            .iter()
            .map(|(t, out, _)| [5. * out * t.cos(), 5. * out * t.sin(), 0.])
            .collect();
        places[2] = add(places[2], [0., by, by]);
        NurbsCurve::new(2, places, weights.clone(), knots.clone()).unwrap()
    };
    for k in 1..=60 {
        let curve = moved(f64::from(k) * 5e-7);
        if let Some(Curve::Circle { frame, radius }) = plain_curve(&curve, REACH) {
            let (lo, hi) = curve.domain();
            for i in 0..=2000 {
                let q = frame.to_local(curve.value(lo + f64::from(i) / 2000. * (hi - lo)));
                let off = (q[0].hypot(q[1]) - radius).hypot(q[2]);
                assert!(off <= REACH, "{k}: {off}");
            }
        }
    }
    assert!(plain_curve(&moved(1e-6), REACH).is_some());
    assert!(plain_curve(&moved(3e-5), REACH).is_none());
}

#[test]
fn a_small_part_is_held_to_less() {
    let found = |size: f64, by: f64| {
        let bend = move |t: f64| if t > 0.4 && t < 0.6 { by } else { 0. };
        plain(&written(&cap(true, size, &bend))).is_some()
    };
    assert!(found(1., 0.) && found(1., 2e-6));
    assert!(found(0.01, 0.) && !found(0.01, 2e-6));
}

/// A spline of no degree jumps from point to point, so all of it can be on a shape that it
/// doesn't draw.
#[test]
fn splines_of_no_degree_are_left_alone() {
    let round = |k: u32| f64::from(k) / 16. * TAU;
    let steps: Vec<f64> = (0..=16).map(f64::from).collect();
    let on: Vec<V3> = (0..16)
        .map(|k| [5. * round(k).cos(), 5. * round(k).sin(), 0.])
        .collect();
    let curve = NurbsCurve::new(0, on.clone(), vec![1.; 16], steps.clone()).unwrap();
    assert!(plain_curve(&curve, REACH).is_none());

    let line = vec![0., 0., 1., 1.];
    let up: Vec<Vec<V3>> = on
        .iter()
        .map(|p| vec![*p, add(*p, [0., 0., 10.])])
        .collect();
    let along = (0..2).map(|j| up.iter().map(|r| r[j]).collect()).collect();
    for (degrees, points, knots) in [
        ((0, 1), up, (steps.clone(), line.clone())),
        ((1, 0), along, (line, steps)),
    ] {
        let points: Vec<Vec<V3>> = points;
        let weights = points.iter().map(|r| vec![1.; r.len()]).collect();
        let (du, dv) = degrees;
        let surface = NurbsSurface::new(du, dv, points, weights, knots.0, knots.1).unwrap();
        assert!(plain_surface(&surface, REACH).is_none());
    }
}
