use super::*;
use crate::plan::{Body, Style};
use std::path::PathBuf;

fn load_fixture(name: &str) -> Solid {
    let path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(format!("tests/fixtures/{name}.step"));
    let bytes = std::fs::read(path).unwrap();
    Solid::new(quiddity::read_step(&bytes).unwrap())
}

#[test]
fn cancel_backtracks_removes_adjacent_and_wraparound_spurs() {
    let mut loop_edges = vec![(0, true), (1, true), (1, false), (2, true), (0, false)];
    crate::block::rims::cancel_backtracks(&mut loop_edges);
    assert_eq!(loop_edges, vec![(2, true)]);
}

#[test]
fn unrimmed_converts_rimmed_corners_and_refuses_tangent_stop() {
    let solid = load_fixture("rimmed_corners");
    let done = crate::block::rims::unrimmed("rimmed_corners", &solid, Style::Auto, None)
        .expect("rimmed_corners should convert via unrimmed");
    let Body::Block(b) = done.plan.body else {
        panic!("expected block body");
    };
    assert!(b.flush);
    let rounds: Vec<_> = b.edges.iter().chain(&b.cut_edges).collect();
    assert_eq!(rounds.len(), 1);
    assert!(rounds[0].round && rounds[0].convex);
    assert!((rounds[0].across - 1.5).abs() < 1e-6);

    let tangent = load_fixture("rimmed_tangent_stop");
    assert!(
        crate::block::rims::unrimmed("rimmed_tangent_stop", &tangent, Style::Auto, None).is_none()
    );

    // A plain multi-axis part without rims or bevels is skipped immediately by the quick gate.
    let plain = load_fixture("crossed_channels");
    assert!(crate::block::rims::unrimmed("crossed_channels", &plain, Style::Auto, None).is_none());
}

#[test]
fn promote_rimmed_holes_cuts_plain_rimmed_bores_before_cut_edges() {
    let mut blk = Block {
        solids: vec![box_prism(Axis::Z, 0., 10., 20.)],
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
        holes: vec![
            Holes {
                into: [0., 0., -1.],
                diameter: 6.,
                depth: None,
                counterbore: None,
                countersink: None,
                point: None,
                mouth: Mouth::Open,
                at: vec![[6., 10., 10.], [14., 10., 10.]],
            },
            Holes {
                into: [0., 0., -1.],
                diameter: 4.,
                depth: Some(5.),
                counterbore: None,
                countersink: Some([6., 90.]),
                point: None,
                mouth: Mouth::Open,
                at: vec![[10., 4., 10.]],
            },
        ],
        lo: [0., 0., 0.],
        hi: [20., 20., 10.],
    };

    let circle_run = |cx: f64, cy: f64, r: f64, height: f64, up: bool| RimRun {
        rim: Rim {
            up,
            convex: true,
            round: false,
            height,
            across: 0.5,
            along: 0.5,
            wall: 0,
        },
        axis: Axis::Z,
        pieces: vec![Piece {
            start: [cx + r, cy],
            end: [cx + r, cy],
            bow: Some(Bow {
                centre: [cx, cy],
                ccw: true,
            }),
            curve: 0,
        }],
        rim_of: None,
    };

    // Double-chamfered through bore at (6, 10); untouched plain hole at (14, 10); countersunk hole
    // at (10, 4).
    let runs = vec![
        circle_run(6., 10., 3., 10., true),
        circle_run(6., 10., 3., 0., false),
        circle_run(10., 4., 2., 10., true),
    ];
    crate::block::rims::promote_rimmed_holes(&mut blk, &runs);

    assert_eq!(blk.cuts.len(), 1);
    assert!(!blk.cuts[0].adds);
    assert_eq!(blk.cuts[0].axis, Axis::Z);
    assert!(blk.cuts[0].lo < 0. && blk.cuts[0].hi > 10.);
    // Untouched hole at (14, 10) and countersunk hole at (10, 4) remain in `blk.holes`.
    assert_eq!(blk.holes.len(), 2);
    assert_eq!(blk.holes[0].at, vec![[14., 10., 10.]]);
    assert_eq!(blk.holes[1].at, vec![[10., 4., 10.]]);
}

#[test]
fn accept_restored_preserves_skew_open_arc_guard() {
    // Finding 1 + Note 6(c): a restored skewed plan must run `slopes_hold` with `skews = true`,
    // rejecting open arcs even when geometry (`Checker::proved`) matches exactly.
    // `foot_in_a_plate` has a genuine open semicircular fillet arc on the boss base that passes
    // `Checker::proved` (and `accept_restored` when `from_skewed == false`), so refusing when
    // `from_skewed == true` is caused solely by `checker.skews = true` enabling `slopes_hold`.
    let solid = load_fixture("foot_in_a_plate");
    let done = crate::decompile(
        &PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/foot_in_a_plate.step"),
        Style::Auto,
    )
    .unwrap();
    let Body::Block(blk) = done.plan.body else {
        panic!("expected block");
    };
    assert!(blk.skews.is_empty());
    let plain_checker = Checker::new(&solid);
    assert!(plain_checker.proved(&blk).is_ok());
    assert!(plain_checker.slopes_hold(&blk));
    assert!(
        crate::block::rims::accept_restored(&solid, &blk, &[], false, false).is_some(),
        "geometry and non-skew guards must pass so only the skew slope guard rejects below"
    );
    assert!(
        crate::block::rims::accept_restored(&solid, &blk, &[], false, true).is_none(),
        "from_skewed must enable checker.skews so slopes_hold rejects the open arc"
    );
}

#[test]
fn split_semicircle_selector_lands_on_edge_middle_not_shared_vertex() {
    // Finding 2: two adjacent prisms forming two semicircular arcs meeting at (-2, 2) and (2, 2)
    // must not emit an ambiguous selector at the shared endpoint (-2, 2) for a full-circle rim.
    let bot_half = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 0.,
        hi: 10.,
        outline: Loop {
            pieces: vec![
                Piece::line([-10., -10.], [10., -10.]),
                Piece::line([10., -10.], [10., 2.]),
                Piece::line([10., 2.], [2., 2.]),
                Piece {
                    start: [2., 2.],
                    end: [-2., 2.],
                    bow: Some(Bow {
                        centre: [0., 2.],
                        ccw: false,
                    }),
                    curve: 0,
                },
                Piece::line([-2., 2.], [-10., 2.]),
                Piece::line([-10., 2.], [-10., -10.]),
            ],
        },
        voids: Vec::new(),
        named: None,
    };
    let top_half = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 0.,
        hi: 10.,
        outline: Loop {
            pieces: vec![
                Piece::line([-10., 2.], [-2., 2.]),
                Piece {
                    start: [-2., 2.],
                    end: [2., 2.],
                    bow: Some(Bow {
                        centre: [0., 2.],
                        ccw: false,
                    }),
                    curve: 0,
                },
                Piece::line([2., 2.], [10., 2.]),
                Piece::line([10., 2.], [10., 10.]),
                Piece::line([10., 10.], [-10., 10.]),
                Piece::line([-10., 10.], [-10., 2.]),
            ],
        },
        voids: Vec::new(),
        named: None,
    };
    let blk = Block {
        solids: vec![bot_half, top_half],
        lofts: Vec::new(),
        tubes: Vec::new(),
        mouldings: Vec::new(),
        tapered: Vec::new(),
        drafted: Vec::new(),
        slants: Vec::new(),
        skews: Vec::new(),
        rounded: None,
        flush: true,
        trims: Vec::new(),
        crowns: Vec::new(),
        edges: vec![Edges {
            convex: true,
            round: true,
            across: 0.75,
            along: 0.75,
            runs: vec![Run {
                axis: Axis::Z,
                height: 10.,
                up: true,
                pieces: vec![Piece {
                    start: [2., 2.],
                    end: [2., 2.],
                    bow: Some(Bow {
                        centre: [0., 2.],
                        ccw: true,
                    }),
                    curve: 0,
                }],
                rim_of: None,
            }],
        }],
        cuts: Vec::new(),
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo: [-10., -10., 0.],
        hi: [10., 10., 10.],
    };
    let plan = crate::plan::Plan {
        name: "split_circle".into(),
        source_sha256: String::new(),
        quiddity: String::new(),
        body: Body::Block(Box::new(blk)),
        threads: Vec::new(),
        check: crate::plan::Check::Points(1),
        outline_because: None,
    };
    let src = crate::emit::part(&plan);
    assert!(
        !src.contains("edges(near: [-2, 2,") && !src.contains("edges(near: [2, 2,"),
        "selector landed on shared semicircle vertex:\n{src}"
    );
    assert!(
        src.contains("edges(near: [0, 0,") || src.contains("edges(near: [0, 4,"),
        "selector did not land on semicircle midpoint:\n{src}"
    );
}

#[test]
fn notched_restored_rim_is_refused() {
    // Finding 3 + Note 6(a): an oblique narrow slot across a rounded corner forces the blend's
    // inward strip across air onto the far side of the slot (failing in PartUp) and must be
    // refused, while a deep perpendicular slot (even narrower than 1.2 * across, e.g. 1.91 mm
    // across a 1.6 mm fillet) leaves full room along `n_in` and must pass.
    let r = 5.0_f64;
    let cx = 5.0_f64;
    let cy = 15.0_f64;
    // Quarter-circle corner arc from (0, 15) to (5, 20), sliced by a horizontal 0.02 mm slot at
    // y in [15.09, 15.11], depth 4 mm into the stock.
    let y_lo = 15.09_f64;
    let y_hi = 15.11_f64;
    let x_lo = cx - (r * r - (y_lo - cy) * (y_lo - cy)).sqrt();
    let x_hi = cx - (r * r - (y_hi - cy) * (y_hi - cy)).sqrt();
    let arc_lo = Piece {
        start: [x_lo, y_lo],
        end: [0., cy],
        bow: Some(Bow {
            centre: [cx, cy],
            ccw: true,
        }),
        curve: 0,
    };
    let arc_hi = Piece {
        start: [cx, 20.],
        end: [x_hi, y_hi],
        bow: Some(Bow {
            centre: [cx, cy],
            ccw: true,
        }),
        curve: 0,
    };
    let oblique_notched = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 0.,
        hi: 10.,
        outline: Loop {
            pieces: vec![
                Piece::line([0., 0.], [20., 0.]),
                Piece::line([20., 0.], [20., 20.]),
                Piece::line([20., 20.], [cx, 20.]),
                arc_hi,
                Piece::line([x_hi, y_hi], [4., y_hi]),
                Piece::line([4., y_hi], [4., y_lo]),
                Piece::line([4., y_lo], [x_lo, y_lo]),
                arc_lo,
                Piece::line([0., cy], [0., 0.]),
            ],
        },
        voids: Vec::new(),
        named: None,
    };
    let mut blk = Block {
        solids: vec![oblique_notched],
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
        lo: [0., 0., 0.],
        hi: [20., 20., 10.],
    };
    let oblique_restored = vec![Edges {
        convex: true,
        round: true,
        across: 1.6,
        along: 1.6,
        runs: vec![
            Run {
                axis: Axis::Z,
                height: 10.,
                up: true,
                pieces: vec![arc_hi],
                rim_of: None,
            },
            Run {
                axis: Axis::Z,
                height: 10.,
                up: true,
                pieces: vec![arc_lo, Piece::line([0., cy], [0., 0.])],
                rim_of: None,
            },
        ],
    }];
    assert!(crate::block::rims::has_notched_restored_rim(
        &blk,
        &oblique_restored,
        false
    ));

    // A deep perpendicular 1.91 mm slot across a 1.6 mm fillet on a straight edge does not cross
    // air into solid along `n_in` and rebuilds cleanly in PartUp, so the guard must allow it.
    let perp_slot = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 0.,
        hi: 10.,
        outline: Loop {
            pieces: vec![
                Piece::line([0., 0.], [20., 0.]),
                Piece::line([20., 0.], [20., 20.]),
                Piece::line([20., 20.], [0., 20.]),
                Piece::line([0., 20.], [0., 10.955]),
                Piece::line([0., 10.955], [4., 10.955]),
                Piece::line([4., 10.955], [4., 9.045]),
                Piece::line([4., 9.045], [0., 9.045]),
                Piece::line([0., 9.045], [0., 0.]),
            ],
        },
        voids: Vec::new(),
        named: None,
    };
    blk.solids = vec![perp_slot];
    let perp_restored = vec![Edges {
        convex: true,
        round: true,
        across: 1.6,
        along: 1.6,
        runs: vec![
            Run {
                axis: Axis::Z,
                height: 10.,
                up: true,
                pieces: vec![Piece::line([0., 20.], [0., 10.955])],
                rim_of: None,
            },
            Run {
                axis: Axis::Z,
                height: 10.,
                up: true,
                pieces: vec![Piece::line([0., 9.045], [0., 0.])],
                rim_of: None,
            },
        ],
    }];
    assert!(!crate::block::rims::has_notched_restored_rim(
        &blk,
        &perp_restored,
        false
    ));
}

#[test]
fn peel_work_budget_is_bounded() {
    // Finding 4 + Note 6(b): verify the deterministic work cap is checked before work starts,
    // `strip_batch` refuses immediately when work would exceed `MAX_PEEL_WORK`, and
    // `deep::shifted` translates lines, circles, and ellipses consistently.
    const {
        assert!(crate::block::rims::MAX_PEEL_WORK <= 4_000);
    }
    let solid = load_fixture("rimmed_corners");
    let cands = crate::block::rims::candidate_chains(&solid, &BTreeSet::new(), true);
    assert!(!cands.is_empty());
    let two = vec![cands[0].clone(), cands[0].clone()];
    let cost = solid.part.faces.len();
    let mut work = crate::block::rims::MAX_PEEL_WORK - cost + 1;
    let mut hit = false;
    assert!(crate::block::rims::strip_batch(&solid, &two, 4, &mut work, &mut hit).is_none());
    assert!(hit, "must flag hit_budget before starting work");
    assert_eq!(
        work,
        crate::block::rims::MAX_PEEL_WORK - cost + 1,
        "must not charge work when refused before starting"
    );

    use quiddity::kernel::brep::Edge;
    use quiddity::kernel::geom::{Curve, Frame};
    let ell = Edge::new(
        Curve::Ellipse {
            frame: Frame::new([1., 2., 3.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]),
            major: 5.,
            minor: 3.,
        },
        [6., 2., 3.],
        [1., 5., 3.],
        (0, 1),
        true,
        vec![[6., 2., 3.], [1., 5., 3.]],
    );
    let moved = crate::deep::shifted(&ell, [0., 0., 4.]).expect("ellipse shifts");
    assert_eq!(moved.start, [6., 2., 7.]);
    assert_eq!(moved.end, [1., 5., 7.]);
}

/// Build an exact closed planar B-rep from a list of vertex coordinates and outward-wound polygons.
fn brep_polyhedron(verts: &[V3], face_loops: &[&[usize]]) -> quiddity::Part {
    use quiddity::Part;
    use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Solid as BrepSolid};
    use quiddity::kernel::geom::{Curve, Frame, Surface};

    let mut edges = Vec::new();
    let mut edge_map = HashMap::<(usize, usize), usize>::new();
    let mut get_edge = |a: usize, b: usize| -> (usize, bool) {
        if let Some(&id) = edge_map.get(&(a, b)) {
            return (id, true);
        }
        if let Some(&id) = edge_map.get(&(b, a)) {
            return (id, false);
        }
        let id = edges.len();
        let d = sub(verts[b], verts[a]);
        let l = norm(d);
        edges.push(Edge::new(
            Curve::Line {
                origin: verts[a],
                dir: scale(d, 1. / l),
            },
            verts[a],
            verts[b],
            (a, b),
            true,
            vec![verts[a], verts[b]],
        ));
        edge_map.insert((a, b), id);
        (id, true)
    };
    let mut faces = Vec::new();
    for poly in face_loops {
        let p0 = verts[poly[0]];
        let e1 = sub(verts[poly[1]], p0);
        let e2 = sub(verts[*poly.last().unwrap()], p0);
        let x = scale(e1, 1. / norm(e1));
        let n = cross(e1, e2);
        let z = scale(n, 1. / norm(n));
        let y = cross(z, x);
        let lp: Vec<(usize, bool)> = (0..poly.len())
            .map(|k| get_edge(poly[k], poly[(k + 1) % poly.len()]))
            .collect();
        faces.push(Face::new(
            Surface::Plane {
                frame: Frame::new(p0, x, y, z),
            },
            vec![BrepLoop::new(lp)],
        ));
    }
    let solid = BrepSolid::new((0..faces.len()).collect());
    let part = Part::new(faces, edges, vec![solid]);
    let bytes = crate::solid::extract(&part, 0).unwrap();
    quiddity::read_step(&bytes).unwrap()
}

#[test]
fn stage2_peels_two_axis_bevels_without_other3_faces() {
    // A 10x10x10 cube with two non-adjacent perpendicular edges bevelled by 1 mm:
    //  - top-front edge (y=0, z=10, along X)
    //  - bottom-right edge (x=10, z=0, along Y)
    // Neither bevel is `other3` (each is a Wall along one axis), so Stage 1 skips it and Stage 2
    // must peel both 2-axis bevels, plan the cube, and restore both chamfers.
    let verts: &[V3] = &[
        [0., 0., 0.],    // 0
        [9., 0., 0.],    // 1  (bottom-right bevel foot on z=0)
        [10., 0., 1.],   // 2  (bottom-right bevel foot on x=10)
        [10., 10., 1.],  // 3
        [9., 10., 0.],   // 4
        [0., 10., 0.],   // 5
        [0., 0., 9.],    // 6  (top-front bevel foot on y=0)
        [10., 0., 9.],   // 7
        [10., 1., 10.],  // 8  (top-front bevel foot on z=10)
        [0., 1., 10.],   // 9
        [10., 10., 10.], // 10
        [0., 10., 10.],  // 11
    ];
    let faces: &[&[usize]] = &[
        &[0, 5, 4, 1],      // bottom (z=0)
        &[9, 8, 10, 11],    // top (z=10)
        &[0, 1, 2, 7, 6],   // front (y=0)
        &[5, 11, 10, 3, 4], // back (y=10)
        &[0, 6, 9, 11, 5],  // left (x=0)
        &[2, 3, 10, 8, 7],  // right (x=10)
        &[6, 7, 8, 9],      // top-front 45 deg bevel (along X)
        &[1, 4, 3, 2],      // bottom-right 45 deg bevel (along Y)
    ];
    let solid = Solid::new(brep_polyhedron(verts, faces));
    let done = crate::block::rims::unrimmed("two_axis_bevels", &solid, Style::Auto, None)
        .expect("Stage 2 should strip both 2-axis bevels and restore them");
    let Body::Block(b) = done.plan.body else {
        panic!("expected block body");
    };
    let bevels: Vec<_> = b
        .edges
        .iter()
        .chain(&b.cut_edges)
        .filter(|e| !e.round && e.convex)
        .collect();
    let total_runs: usize = bevels.iter().map(|e| e.runs.len()).sum();
    assert_eq!(total_runs, 2, "{bevels:?}");
}

#[test]
fn cheap_precheck_rejects_unplannable_other3_faces_immediately() {
    // A solid containing an off-axis cone (not aligned with X, Y, or Z) is rejected up front by
    // `has_unplannable_other3` before any rim peeling runs.
    use quiddity::kernel::brep::{Face, Solid as BrepSolid};
    use quiddity::kernel::geom::{Frame, Surface};
    let k = 1. / 3f64.sqrt();
    let z = [k, k, k];
    let x = [1. / 2f64.sqrt(), -1. / 2f64.sqrt(), 0.];
    let y = cross(z, x);
    let tilted_cone = Face::new(
        Surface::Cone {
            frame: Frame::new([0., 0., 0.], x, y, z),
            radius: 2.,
            semi_angle: 0.5,
        },
        Vec::new(),
    );
    let solid = Solid::new(quiddity::Part::new(
        vec![tilted_cone],
        Vec::new(),
        vec![BrepSolid::new(vec![0])],
    ));
    assert!(crate::block::rims::has_unplannable_other3(&solid));
    assert!(crate::block::rims::unrimmed("tilted_cone", &solid, Style::Auto, None).is_none());

    // An analytic rimmed part passes the precheck.
    let rimmed = load_fixture("rimmed_corners");
    assert!(!crate::block::rims::has_unplannable_other3(&rimmed));
}

#[test]
fn fine_oblique_slot_on_large_blend_is_refused() {
    // v3 finding 1: a 0.0089 mm slit at ~9 degrees across an 80 mm round crosses the inward ray
    // at ~0.056 mm (< 0.002 * 80 = 0.16 mm), so fixed-fraction probing stepped right over it.
    // Exact ray-outline crossings (`lines::marks`) must detect the air-then-solid crossing.
    let plate = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 0.,
        hi: 500.,
        outline: Loop {
            pieces: vec![
                Piece::line([-1100., -700.], [1100., -700.]),
                Piece::line([1100., -700.], [1100., 700.]),
                Piece::line([1100., 700.], [-1100., 700.]),
                Piece::line([-1100., 700.], [-1100., 100.00443476]),
                Piece::line([-1100., 100.00443476], [-853.0786, 139.1129425]),
                Piece::line([-853.0786, 139.1129425], [-853.07723, 139.10429]),
                Piece::line([-853.07723, 139.10429], [-1100., 99.99556524]),
                Piece::line([-1100., 99.99556524], [-1100., -700.]),
            ],
        },
        voids: Vec::new(),
        named: None,
    };
    let blk = Block {
        solids: vec![plate],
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
        lo: [-1100., -700., 0.],
        hi: [1100., 700., 500.],
    };
    let restored = vec![Edges {
        convex: true,
        round: true,
        across: 80.,
        along: 80.,
        runs: vec![
            Run {
                axis: Axis::Z,
                height: 500.,
                up: true,
                pieces: vec![Piece::line([-1100., 700.], [-1100., 100.00443476])],
                rim_of: None,
            },
            Run {
                axis: Axis::Z,
                height: 500.,
                up: true,
                pieces: vec![Piece::line([-1100., 99.99556524], [-1100., -700.])],
                rim_of: None,
            },
        ],
    }];
    assert!(crate::block::rims::has_notched_restored_rim(
        &blk, &restored, false
    ));
}

#[test]
fn two_distance_chamfer_on_thin_rib_emits_along() {
    // v3 finding 2: when one run of a two-distance chamfer lies on a thin rib whose extrusion axis
    // is perpendicular to the chamfered cap (so `capped()` returns empty) alongside capped runs,
    // `emit_block::edges` must still resolve `along:` via `face_beside` instead of omitting it.
    let plate = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 0.,
        hi: 10.,
        outline: Loop::path(&[[-20., -14.], [20., -14.], [20., 14.], [-20., 14.]]),
        voids: Vec::new(),
        named: None,
    };
    // Thin 1.03 mm rib extruded along Y (across(Y) = [X, Z] -> x in [2.485, 3.515], z in [10, 16]).
    let thin_rib = Prism {
        adds: true,
        axis: Axis::Y,
        lo: -7.5,
        hi: 7.5,
        outline: Loop::path(&[[2.485, 10.], [3.515, 10.], [3.515, 16.], [2.485, 16.]]),
        voids: Vec::new(),
        named: None,
    };
    let blk = Block {
        solids: vec![plate, thin_rib],
        lofts: Vec::new(),
        tubes: Vec::new(),
        mouldings: Vec::new(),
        tapered: Vec::new(),
        drafted: Vec::new(),
        slants: Vec::new(),
        skews: Vec::new(),
        rounded: None,
        flush: true,
        trims: Vec::new(),
        crowns: Vec::new(),
        edges: vec![Edges {
            convex: true,
            round: false,
            across: 1.,
            along: 3.,
            runs: vec![
                Run {
                    axis: Axis::Z,
                    height: 10.,
                    up: true,
                    pieces: vec![Piece::line([-20., -14.], [20., -14.])],
                    rim_of: None,
                },
                Run {
                    axis: Axis::Z,
                    height: 0.,
                    up: false,
                    pieces: vec![Piece::line([20., -14.], [20., 14.])],
                    rim_of: None,
                },
                Run {
                    axis: Axis::Z,
                    height: 16.,
                    up: true,
                    pieces: vec![Piece::line([3.515, -7.5], [3.515, 7.5])],
                    rim_of: None,
                },
            ],
        }],
        cuts: Vec::new(),
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo: [-20., -14., 0.],
        hi: [20., 14., 16.],
    };
    let plan = crate::plan::Plan {
        name: "thin_rib_bevel".into(),
        source_sha256: String::new(),
        quiddity: String::new(),
        body: Body::Block(Box::new(blk)),
        threads: Vec::new(),
        check: crate::plan::Check::Points(1),
        outline_because: None,
    };
    let src = crate::emit::part(&plan);
    assert!(
        !crate::block::rims::missing_chamfer_along(&src),
        "emitted two-distance chamfer without `along:`:\n{src}"
    );
    assert!(src.contains("along: block.near(["), "{src}");
    assert!(crate::block::rims::missing_chamfer_along(
        "  c = chamfer(edges(near: [1, 2, 3]), [c_across, c_along])"
    ));
}
