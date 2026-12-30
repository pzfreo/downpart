use super::*;

#[test]
fn trimmed_returns_none_in_tight_corner_blend_zone() {
    let tight_arc = Piece {
        start: [19.5, 0.],
        end: [20., 0.5],
        bow: Some(Bow {
            centre: [19.5, 0.5],
            ccw: true,
        }),
        curve: 0,
    };
    let edges = vec![Edges {
        convex: true,
        round: true,
        along: 1.5,
        across: 1.5,
        runs: vec![Run {
            axis: Axis::Z,
            height: 10.,
            up: true,
            pieces: vec![
                Piece::line([6., 0.], [19.5, 0.]),
                tight_arc,
                Piece::line([20., 0.5], [20., 19.5]),
            ],
            rim_of: None,
        }],
    }];
    // Inside the tight-corner blend zone -> None (both inside sector and behind center).
    assert_eq!(trimmed(&edges, [19.75, 0.25, 9.5], true, |_| true), None);
    assert_eq!(trimmed(&edges, [19.4, 0.6, 9.5], true, |_| true), None);
    assert_eq!(trimmed(&edges, [18.63, 1.37, 9.99], true, |_| true), None);
    // Point clearly on the adjacent straight fillet near the corner -> still trimmed!
    assert_eq!(
        trimmed(&edges, [19.0, 0.1, 9.9], true, |_| true),
        Some(false)
    );
    // Near the fillet bottom (t = 1.4, tiny reach) away from the corner -> stays verified.
    assert_eq!(
        trimmed(&edges, [18.2, 0.05, 8.6], true, |_| true),
        Some(true)
    );
    // Away from the tight corner along the straight side -> cleanly trimmed to false.
    assert_eq!(
        trimmed(&edges, [10., 0.1, 9.9], true, |_| true),
        Some(false)
    );
    // Deep interior well clear of the fillet -> stays true.
    assert_eq!(trimmed(&edges, [10., 10., 9.5], true, |_| true), Some(true));

    // Expanding small arc (b.ccw != e.convex: convex fillet on re-entrant arc) must NOT
    // return None; it offsets outward without collapsing.
    let reentrant = Piece {
        start: [20., 0.5],
        end: [19.5, 0.],
        bow: Some(Bow {
            centre: [19.5, 0.5],
            ccw: false,
        }),
        curve: 0,
    };
    let expanding = vec![Edges {
        convex: true,
        round: true,
        along: 1.5,
        across: 1.5,
        runs: vec![Run {
            axis: Axis::Z,
            height: 10.,
            up: true,
            pieces: vec![reentrant],
            rim_of: None,
        }],
    }];
    // Point on the material (outer, r > 0.5) side of the re-entrant CW arc is trimmed
    // to `Some(false)`, while a point on the air (inner, r < 0.5) side is untouched.
    assert_eq!(
        trimmed(&expanding, [19.95, 0.05, 9.5], true, |_| true),
        Some(false)
    );
    assert_eq!(
        trimmed(&expanding, [19.75, 0.25, 9.5], true, |_| true),
        Some(true)
    );

    // Full 360-degree circle and chamfer must NOT trigger tight_corner.
    let full_circle = vec![Edges {
        convex: true,
        round: true,
        along: 1.5,
        across: 1.5,
        runs: vec![Run {
            axis: Axis::Z,
            height: 10.,
            up: true,
            pieces: vec![Piece {
                start: [0.5, 0.],
                end: [0.5, 0.],
                bow: Some(Bow {
                    centre: [0., 0.],
                    ccw: true,
                }),
                curve: 0,
            }],
            rim_of: None,
        }],
    }];
    assert_eq!(
        trimmed(&full_circle, [0.3, 0., 9.5], true, |_| true),
        Some(false)
    );
    let chamfer = vec![Edges {
        convex: true,
        round: false,
        along: 1.5,
        across: 1.5,
        runs: vec![Run {
            axis: Axis::Z,
            height: 10.,
            up: true,
            pieces: vec![tight_arc],
            rim_of: None,
        }],
    }];
    assert_eq!(
        trimmed(&chamfer, [19.75, 0.25, 9.5], true, |_| true),
        Some(false)
    );
}

#[test]
fn trimmed_skips_concave_edge_where_no_cap_exists() {
    let edges = vec![Edges {
        convex: false,
        round: true,
        along: 5.,
        across: 5.,
        runs: vec![Run {
            axis: Axis::X,
            height: 0.,
            up: true,
            pieces: vec![Piece::line([-10., 0.], [-10., 10.])],
            rim_of: None,
        }],
    }];
    let has_cap = |q: V3| q[0] < 0. && q[2] < 5.;
    // Below z = 5, supporting cap exists -> concave fillet adds material.
    assert_eq!(
        trimmed(&edges, [0.5, -10.5, 2.5], false, has_cap),
        Some(true)
    );
    // Above z = 5, no supporting cap exists -> no concave fillet in mid-air.
    assert_eq!(
        trimmed(&edges, [0.5, -10.5, 7.5], false, has_cap),
        Some(false)
    );
}

#[test]
fn holds_checks_edges_when_evaluating_concave_cut_edges_cap() {
    // Base box [0..20, 0..20, 0..10] with a 4 mm chamfer along x = 20 on z = 10,
    // and a concave cut_edge along x = 18 at z = 10: at x = 19, the chamfer removed the cap,
    // so the concave cut_edge must NOT add material above x = 19.
    let base = box_prism(Axis::Z, 0., 10., 20.);
    let block = Block {
        solids: vec![base.clone()],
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
        edges: vec![Edges {
            convex: true,
            round: false,
            along: 4.,
            across: 4.,
            runs: vec![Run {
                axis: Axis::Z,
                height: 10.,
                up: true,
                pieces: base.outline.pieces,
                rim_of: Some(0),
            }],
        }],
        cuts: Vec::new(),
        cut_edges: vec![Edges {
            convex: false,
            round: true,
            along: 2.,
            across: 2.,
            runs: vec![Run {
                axis: Axis::Z,
                height: 10.,
                up: true,
                pieces: vec![Piece::line([18., 0.], [18., 20.])],
                rim_of: None,
            }],
        }],
        turned: Vec::new(),
        holes: Vec::new(),
        lo: [0., 0., 0.],
        hi: [20., 20., 12.],
    };
    assert_eq!(block.holds([19., 10., 10.2]), Some(false));
}

#[test]
fn trimmed_convex_edge_ignores_point_on_air_side() {
    // Straight convex chamfer along y = 10 with material on the left (y > 10)
    // and air on the right (y < 10), such as a bar wall facing a nearby protruding arm.
    let line_edges = vec![Edges {
        convex: true,
        round: false,
        along: 0.5,
        across: 0.5,
        runs: vec![Run {
            axis: Axis::Z,
            height: 6.,
            up: true,
            pieces: vec![Piece::line([0., 10.], [10., 10.])],
            rim_of: None,
        }],
    }];
    // Point on the material side (y = 10.2) within reach -> chamfered away.
    assert_eq!(
        trimmed(&line_edges, [5., 10.2, 5.99], true, |_| true),
        Some(false)
    );
    // Point on the air side (y = 9.7, e.g. on an adjacent solid arm across a 0.3 mm gap)
    // must NOT be chamfered away by the opposing wall's convex edge.
    assert_eq!(
        trimmed(&line_edges, [5., 9.7, 5.99], true, |_| true),
        Some(true)
    );

    // Convex CCW arc of radius 10 centred at [0, 0] (material inside r < 10, air r > 10).
    let arc_edges = vec![Edges {
        convex: true,
        round: false,
        along: 1.,
        across: 1.,
        runs: vec![Run {
            axis: Axis::Z,
            height: 6.,
            up: true,
            pieces: vec![Piece {
                start: [10., 0.],
                end: [0., 10.],
                bow: Some(Bow {
                    centre: [0., 0.],
                    ccw: true,
                }),
                curve: 0,
            }],
            rim_of: None,
        }],
    }];
    // Inside the arc (r = 9.6) within reach -> chamfered away.
    let inner = 9.6 / std::f64::consts::SQRT_2;
    assert_eq!(
        trimmed(&arc_edges, [inner, inner, 5.99], true, |_| true),
        Some(false)
    );
    // Outside the arc (r = 10.4, on the air side) -> untouched.
    let outer = 10.4 / std::f64::consts::SQRT_2;
    assert_eq!(
        trimmed(&arc_edges, [outer, outer, 5.99], true, |_| true),
        Some(true)
    );
}

#[test]
fn trimmed_convex_cw_hole_arc_ignores_point_inside_bore() {
    // CW hole arc of radius 10 centred at [0, 0] (material outside r > 10, air inside r < 10).
    let hole_edges = vec![Edges {
        convex: true,
        round: false,
        along: 1.,
        across: 1.,
        runs: vec![Run {
            axis: Axis::Z,
            height: 6.,
            up: true,
            pieces: vec![Piece {
                start: [0., 10.],
                end: [10., 0.],
                bow: Some(Bow {
                    centre: [0., 0.],
                    ccw: false,
                }),
                curve: 0,
            }],
            rim_of: None,
        }],
    }];
    // Outside the hole (r = 10.4, material side) -> chamfered away.
    let outer = 10.4 / std::f64::consts::SQRT_2;
    assert_eq!(
        trimmed(&hole_edges, [outer, outer, 5.99], true, |_| true),
        Some(false)
    );
    // Inside the hole (r = 9.6, air side, e.g. a coaxial pin) -> untouched.
    let inner = 9.6 / std::f64::consts::SQRT_2;
    assert_eq!(
        trimmed(&hole_edges, [inner, inner, 5.99], true, |_| true),
        Some(true)
    );
}

#[test]
fn a_plan_with_an_outline_that_touches_itself_is_refused() {
    let v = |x: f64, y: f64, z: f64| [x, y, z];
    let cube = [
        v(0., 0., 0.),
        v(9., 0., 0.),
        v(9., 9., 0.),
        v(0., 9., 0.),
        v(0., 0., 9.),
        v(9., 0., 9.),
        v(9., 9., 9.),
        v(0., 9., 9.),
    ];
    let part = brep_hexahedra(&[cube]);
    let solid = Solid::new(part);
    let checker = Checker::new(&solid);
    let mut b = Block {
        solids: vec![box_prism(Axis::Z, 0., 9., 9.)],
        lofts: Vec::new(),
        tubes: Vec::new(),
        mouldings: Vec::new(),
        tapered: Vec::new(),
        drafted: Vec::new(),
        skews: Vec::new(),
        slants: Vec::new(),
        rounded: None,
        flush: false,
        trims: Vec::new(),
        crowns: Vec::new(),
        edges: Vec::new(),
        cuts: Vec::new(),
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo: [0.; 3],
        hi: [9.; 3],
    };
    assert!(checker.check(&b).is_ok());
    // A slit of no width from the middle of one side: the region is right, the outline is not.
    b.solids[0].outline = Loop::path(&[
        [0., 0.],
        [4., 0.],
        [4., 5.],
        [4., 0.],
        [9., 0.],
        [9., 9.],
        [0., 9.],
    ]);
    assert_eq!(checker.check(&b).unwrap_err(), "an outline touches itself");
}
