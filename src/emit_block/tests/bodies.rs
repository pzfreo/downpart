use super::*;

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
        mouldings: Vec::new(),
        tapered: Vec::new(),
        drafted: Vec::new(),
        slants: Vec::new(),
        skews: Vec::new(),
        rounded: None,
        flush: false,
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
        flush: false,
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
        out.contains("outline = rect(pocket_x, pocket_y) - rect(pocket_inner_x, pocket_inner_y)")
            && out.contains("pocket = cut(pocket_plan, depth: pocket_z)"),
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
        lo: [0., -5., -5.],
        hi: [25., 60., 5.],
    };
    let mut out = String::new();
    block(&mut out, &b);
    assert!(out.contains("param tube_1_d: length = 8"));
    assert!(out.contains("param tube_1_bend: length = 6"));
    assert!(out.contains(
        "tube_1 = tube(along: [[0, 0, 0], [20, 0, 0], [20, 15, 0]], d: tube_1_d, bend: tube_1_bend)"
    ));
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
