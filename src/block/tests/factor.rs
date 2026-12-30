use super::*;

#[test]
fn dedup_cuts_remaps_hole_mouth_indices() {
    let mut block = Block {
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
        cuts: vec![
            box_prism(Axis::X, -5., 25., 8.),
            box_prism(Axis::X, -5., 25., 8.), // duplicate of cuts[0]
            box_prism(Axis::Y, -5., 25., 6.),
        ],
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: vec![Holes {
            mouth: Mouth::End { of: 3, up: true }, // pointed at cuts[2]
            into: [0., -1., 0.],
            at: vec![[3., 25., 3.]],
            diameter: 2.,
            depth: None,
            counterbore: None,
            countersink: None,
            point: None,
        }],
        lo: [-5., -5., 0.],
        hi: [25., 25., 10.],
    };
    dedup_cuts(&mut block).unwrap();
    assert_eq!(block.cuts.len(), 2);
    assert_eq!(block.holes[0].mouth, Mouth::End { of: 2, up: true });
}

#[test]
fn dedup_cuts_remaps_cut_edges_rim_of() {
    let cut_a = box_prism(Axis::X, -5., 25., 8.);
    let cut_b = box_prism(Axis::Y, -5., 25., 6.);
    let mut block = Block {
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
        cuts: vec![cut_a.clone(), cut_a, cut_b.clone()],
        cut_edges: vec![Edges {
            convex: true,
            round: true,
            along: 1.,
            across: 1.,
            runs: vec![Run {
                axis: Axis::Y,
                height: 25.,
                up: true,
                pieces: cut_b.outline.pieces,
                rim_of: Some(3),
            }],
        }],
        turned: Vec::new(),
        holes: Vec::new(),
        lo: [-5., -5., 0.],
        hi: [25., 25., 10.],
    };
    dedup_cuts(&mut block).unwrap();
    assert_eq!(block.cuts.len(), 2);
    assert_eq!(block.cut_edges[0].runs[0].rim_of, Some(2));
}

#[test]
fn factor_slabs_extracts_additive_tabs_subtractive_notches_and_respects_guards() {
    // 1. L-shaped 6-edge base outline (complexity 6) vs 10-edge tabbed superset (complexity 10):
    // additive factoring extracts the single rectangular tab `[10..14, 0..-3]` cleanly.
    let core = Loop {
        pieces: vec![
            Piece::line([0., 0.], [20., 0.]),
            Piece::line([20., 0.], [20., 10.]),
            Piece::line([20., 10.], [10., 10.]),
            Piece::line([10., 10.], [10., 20.]),
            Piece::line([10., 20.], [0., 20.]),
            Piece::line([0., 20.], [0., 0.]),
        ],
    };
    let tabbed = Loop {
        pieces: vec![
            Piece::line([0., 0.], [10., 0.]),
            Piece::line([10., 0.], [10., -3.]),
            Piece::line([10., -3.], [14., -3.]),
            Piece::line([14., -3.], [14., 0.]),
            Piece::line([14., 0.], [20., 0.]),
            Piece::line([20., 0.], [20., 10.]),
            Piece::line([20., 10.], [10., 10.]),
            Piece::line([10., 10.], [10., 20.]),
            Piece::line([10., 20.], [0., 20.]),
            Piece::line([0., 20.], [0., 0.]),
        ],
    };
    assert!(loop_contained_in(&core, &tabbed));
    let tabs = extract_additive_protrusions(&tabbed, &core).expect("additive tab");
    assert_eq!(tabs.len(), 1);
    assert!(matches!(
        tabs[0].named(),
        Some(Named::Rect { width, height, .. })
            if (width - 4.).abs() < JOIN && (height - 3.).abs() < JOIN
    ));

    // 2. Same 6-edge core vs 10-edge notched subset (indent `[10..14, 0..3]`):
    // subtractive factoring extracts the single rectangular notch `[10..14, 0..3]` cleanly.
    let notched = Loop {
        pieces: vec![
            Piece::line([0., 0.], [10., 0.]),
            Piece::line([10., 0.], [10., 3.]),
            Piece::line([10., 3.], [14., 3.]),
            Piece::line([14., 3.], [14., 0.]),
            Piece::line([14., 0.], [20., 0.]),
            Piece::line([20., 0.], [20., 10.]),
            Piece::line([20., 10.], [10., 10.]),
            Piece::line([10., 10.], [10., 20.]),
            Piece::line([10., 20.], [0., 20.]),
            Piece::line([0., 20.], [0., 0.]),
        ],
    };
    assert!(loop_contained_in(&notched, &core));
    let notches = extract_subtractive_notches(&notched, &core).expect("subtractive notch");
    assert_eq!(notches.len(), 1);
    assert!(matches!(
        notches[0].named(),
        Some(Named::Rect { width, height, .. })
            if (width - 4.).abs() < JOIN && (height - 3.).abs() < JOIN
    ));

    // 3. `try_apply_additive_factor` with `drop_idx == 0` promotes `keep_idx` into slot 0
    // and remaps solid `rim_of` + cut `Mouth::Floor` indices cleanly.
    let mk = |l: Loop, lo: f64, hi: f64| Prism {
        adds: true,
        axis: Axis::Z,
        lo,
        hi,
        named: l.named(),
        outline: l,
        voids: Vec::new(),
    };
    let tab_prism = mk(tabs[0].clone(), 0., 5.);
    let cut_prism = Prism {
        adds: false,
        axis: Axis::Z,
        lo: 8.,
        hi: 10.,
        outline: box_prism(Axis::Z, 8., 10., 4.).outline,
        voids: Vec::new(),
        named: box_prism(Axis::Z, 8., 10., 4.).named,
    };
    let b = Block {
        solids: vec![mk(tabbed.clone(), 0., 5.), mk(core.clone(), 5., 10.)],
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
            round: true,
            convex: true,
            across: 0.5,
            along: 0.5,
            runs: vec![Run {
                axis: Axis::Z,
                height: 10.,
                up: true,
                pieces: vec![Piece::line([0., 0.], [20., 0.])],
                rim_of: Some(1), // stationary top end of `core`
            }],
        }],
        cuts: vec![cut_prism],
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: vec![Holes {
            mouth: Mouth::Floor { of: 2 }, // points to `cuts[0]`
            into: [0., 0., -1.],
            at: vec![[2., 2., 8.]],
            diameter: 2.,
            depth: None,
            counterbore: None,
            countersink: None,
            point: None,
        }],
        lo: [0., -3., 0.],
        hi: [20., 20., 10.],
    };
    assert!(!solid_protected_for_drop(&b, 0));
    assert!(solid_protected_for_drop(&b, 1));
    assert!(!solid_moving_end_protected(&b, 1, false)); // moving bottom end is free
    assert!(solid_moving_end_protected(&b, 1, true)); // top end has rim_of

    let cand = try_apply_additive_factor(&b, 1, 0, vec![tab_prism]).expect("apply additive");
    assert_eq!(cand.solids.len(), 2);
    assert!((cand.solids[0].lo - 0.).abs() < 1e-9 && (cand.solids[0].hi - 10.).abs() < 1e-9);
    assert_eq!(cand.edges[0].runs[0].rim_of, Some(0)); // promoted core -> slot 0
    assert_eq!(cand.holes[0].mouth, Mouth::Floor { of: 2 }); // cuts[0] still at index 2

    // 4. `try_apply_subtractive_factor` removes `drop_idx`, extends `keep_idx`, appends cut,
    // and shifts existing cut mouth indices down by 1.
    let b_sub = Block {
        solids: vec![mk(core, 5., 10.), mk(notched, 0., 5.)],
        edges: Vec::new(),
        ..b
    };
    let notch_cut = Prism {
        adds: false,
        axis: Axis::Z,
        lo: 0.,
        hi: 5.,
        named: notches[0].named(),
        outline: notches[0].clone(),
        voids: Vec::new(),
    };
    let cand_sub =
        try_apply_subtractive_factor(&b_sub, 0, 1, vec![notch_cut]).expect("apply subtractive");
    assert_eq!(cand_sub.solids.len(), 1);
    assert!(
        (cand_sub.solids[0].lo - 0.).abs() < 1e-9 && (cand_sub.solids[0].hi - 10.).abs() < 1e-9
    );
    assert_eq!(cand_sub.cuts.len(), 2);
    assert_eq!(cand_sub.holes[0].mouth, Mouth::Floor { of: 1 }); // shifted from 2 -> 1
}

#[test]
fn factor_slabs_handles_arcs_wraparound_rejections_and_end_to_end() {
    use std::f64::consts::FRAC_1_SQRT_2;
    let arc = |start: P2, end: P2, centre: P2, ccw: bool| Piece {
        start,
        end,
        bow: Some(crate::flat::Bow { centre, ccw }),
        curve: 0,
    };

    // 1. `split_loop_at_points`: CCW arc crossing ±π, CW arc with multiple splits, full circle.
    let ccw_cross_pi = arc(
        [-10. * FRAC_1_SQRT_2, 10. * FRAC_1_SQRT_2],
        [-10. * FRAC_1_SQRT_2, -10. * FRAC_1_SQRT_2],
        [0., 0.],
        true,
    );
    let split_pi = split_loop_at_points(&[ccw_cross_pi], &[[-10., 0.]]);
    assert_eq!(split_pi.len(), 2);
    assert!(dist(split_pi[0].end, [-10., 0.]) < 1e-9);
    assert!(dist(split_pi[1].start, [-10., 0.]) < 1e-9);

    let cw_arc = arc([0., 10.], [0., -10.], [0., 0.], false);
    let p_hi = [10. * 0.5_f64, 10. * 0.75_f64.sqrt()]; // 60 deg
    let p_lo = [10. * 0.5_f64, -10. * 0.75_f64.sqrt()]; // -60 deg
    let split_cw = split_loop_at_points(&[cw_arc], &[p_lo, p_hi]);
    assert_eq!(split_cw.len(), 3);
    assert!(dist(split_cw[0].end, p_hi) < 1e-6);
    assert!(dist(split_cw[1].end, p_lo) < 1e-6);

    let full = arc([10., 0.], [10., 0.], [0., 0.], true);
    let split_full = split_loop_at_points(&[full], &[[0., 10.], [-10., 0.]]);
    assert_eq!(split_full.len(), 3);
    assert!(dist(split_full[0].end, [0., 10.]) < 1e-9);
    assert!(dist(split_full[1].end, [-10., 0.]) < 1e-9);

    // 2. `chord_crosses_chain`: transverse arc crossing, long end-piece foldback, arc end-piece.
    let arc_mid = arc([0., 10.], [10., 0.], [0., 0.], false);
    assert!(chord_crosses_chain(
        [1., 1.],
        [12., 12.],
        &[
            Piece::line([12., 12.], [0., 10.]),
            arc_mid,
            Piece::line([10., 0.], [1., 1.]),
        ]
    ));
    // Long collinear end-piece folding back past chord `[2, 0] -> [0, 0]`.
    assert!(chord_crosses_chain(
        [2., 0.],
        [0., 0.],
        &[
            Piece::line([0., 0.], [10., 0.]),
            Piece::line([10., 0.], [2., 5.]),
            Piece::line([2., 5.], [2., 0.]),
        ]
    ));
    // Chord crossing an arc end-piece's interior (enters circle at [0, 10], exits right arc before [12, 0]).
    let long_end_arc = arc([0., 10.], [0., -10.], [0., 0.], false);
    assert!(chord_crosses_chain(
        [12., 0.],
        [0., 10.],
        &[long_end_arc, Piece::line([0., -10.], [12., 0.])]
    ));

    // 3. `edges_touch_span`: same-axis `e.along` reach and cross-axis spanning line + arc.
    let base_box = box_prism(Axis::Z, 0., 20., 20.);
    let mk_block = |edges: Vec<Edges>| Block {
        solids: vec![base_box.clone()],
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
        edges,
        cuts: Vec::new(),
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo: [-10., -10., 0.],
        hi: [10., 10., 20.],
    };
    let reaching_z = mk_block(vec![Edges {
        round: true,
        convex: true,
        across: 4.,
        along: 4.,
        runs: vec![Run {
            axis: Axis::Z,
            height: 12.,
            up: true,
            pieces: vec![Piece::line([-10., -10.], [10., -10.])],
            rim_of: None,
        }],
    }]);
    assert!(edges_touch_span(&reaching_z, Axis::Z, 5., 10.));
    assert!(!edges_touch_span(&reaching_z, Axis::Z, 0., 4.));

    // Vertical edge on Axis::X plane (`lift(X, [y, z], x) = [x, y, z]`) spanning z ∈ [0, 20].
    let spanning_x = mk_block(vec![Edges {
        round: true,
        convex: true,
        across: 1.,
        along: 1.,
        runs: vec![Run {
            axis: Axis::X,
            height: 10.,
            up: true,
            pieces: vec![Piece::line([0., 0.], [0., 20.])],
            rim_of: None,
        }],
    }]);
    assert!(edges_touch_span(&spanning_x, Axis::Z, 5., 10.));

    // Cross-axis arc whose endpoints are at z = 0, but arc bulges up to z = 6 into [5, 10].
    let bulging_arc = mk_block(vec![Edges {
        round: true,
        convex: true,
        across: 0.5,
        along: 0.5,
        runs: vec![Run {
            axis: Axis::X,
            height: 10.,
            up: true,
            pieces: vec![arc([-6., 0.], [6., 0.], [0., 0.], false)],
            rim_of: None,
        }],
    }]);
    assert!(edges_touch_span(&bulging_arc, Axis::Z, 5., 10.));

    // Asymmetric chamfer protection on `solid_protected_for_drop` / `solid_moving_end_protected`.
    let asym_block = mk_block(vec![Edges {
        round: false,
        convex: true,
        across: 1.,
        along: 3.,
        runs: vec![Run {
            axis: Axis::Z,
            height: 20.,
            up: true,
            pieces: vec![Piece::line([-10., -10.], [10., -10.])],
            rim_of: None,
        }],
    }]);
    assert!(solid_protected_for_drop(&asym_block, 0));
    assert!(solid_moving_end_protected(&asym_block, 0, true));
    assert!(!solid_moving_end_protected(&asym_block, 0, false));

    // 4. `loop_contained_in` rejects non-convex `big` with an intruding notch.
    let square = Loop {
        pieces: vec![
            Piece::line([0., 0.], [20., 0.]),
            Piece::line([20., 0.], [20., 20.]),
            Piece::line([20., 20.], [0., 20.]),
            Piece::line([0., 20.], [0., 0.]),
        ],
    };
    let notched_big = Loop {
        pieces: vec![
            Piece::line([0., 0.], [2., 0.]),
            Piece::line([2., 0.], [2., 5.]),
            Piece::line([2., 5.], [4., 5.]),
            Piece::line([4., 5.], [4., 0.]),
            Piece::line([4., 0.], [20., 0.]),
            Piece::line([20., 0.], [20., 20.]),
            Piece::line([20., 20.], [0., 20.]),
            Piece::line([0., 20.], [0., 0.]),
        ],
    };
    assert!(!loop_contained_in(&square, &notched_big));

    // 5. `extract_subtractive_notches` rejects chord cutting strictly inside circular `big`
    // and rejects narrow peninsula of `small` crossing chord.
    let circle_big = Loop {
        pieces: vec![arc([10., 0.], [10., 0.], [0., 0.], true)],
    };
    let clipped_circle = Loop {
        pieces: vec![
            arc([0., 10.], [0., -10.], [0., 0.], true),
            Piece::line([0., -10.], [0., -4.]),
            Piece::line([0., -4.], [5., -4.]),
            Piece::line([5., -4.], [5., 4.]),
            Piece::line([5., 4.], [0., 4.]),
            Piece::line([0., 4.], [0., 10.]),
        ],
    };
    assert!(extract_subtractive_notches(&clipped_circle, &circle_big).is_none());

    let peninsula_small = Loop {
        pieces: vec![
            Piece::line([0., 0.], [4., 0.]),
            Piece::line([4., 0.], [4., 8.]),
            Piece::line([4., 8.], [6., 8.]),
            Piece::line([6., 8.], [6., -0.5]),
            Piece::line([6., -0.5], [7., -0.5]),
            Piece::line([7., -0.5], [7., 8.]),
            Piece::line([7., 8.], [16., 8.]),
            Piece::line([16., 8.], [16., 0.]),
            Piece::line([16., 0.], [20., 0.]),
            Piece::line([20., 0.], [20., 20.]),
            Piece::line([20., 20.], [0., 20.]),
            Piece::line([0., 20.], [0., 0.]),
        ],
    };
    assert!(extract_subtractive_notches(&peninsula_small, &square).is_none());

    // 6. Cyclic wrap-around + two disconnected additive tabs on a circular hub + rotated lug.
    let big_two_tabs = Loop {
        pieces: vec![
            Piece::line([14., -3.], [14., 0.]),
            Piece::line([14., 0.], [20., 0.]),
            Piece::line([20., 0.], [20., 6.]),
            Piece::line([20., 6.], [23., 6.]),
            Piece::line([23., 6.], [23., 10.]),
            Piece::line([23., 10.], [20., 10.]),
            Piece::line([20., 10.], [20., 20.]),
            Piece::line([20., 20.], [0., 20.]),
            Piece::line([0., 20.], [0., 0.]),
            Piece::line([0., 0.], [10., 0.]),
            Piece::line([10., 0.], [10., -3.]),
            Piece::line([10., -3.], [14., -3.]),
        ],
    };
    let two_tabs = extract_additive_protrusions(&big_two_tabs, &square).expect("two tabs");
    assert_eq!(two_tabs.len(), 2);

    // Circular hub `r = 10` with a 45°-rotated rectangular lug protruding cleanly past the circle.
    let ang = std::f64::consts::FRAC_PI_4;
    let (ca, sa) = (ang.cos(), ang.sin());
    let rot = |u: f64, v: f64| [u * ca - v * sa, u * sa + v * ca];
    let x_hit = (100.0_f64 - 4.0).sqrt(); // circle radius 10 at v = ±2
    let p_top = rot(x_hit, 2.);
    let p_bot = rot(x_hit, -2.);
    let hub_with_lug = Loop {
        pieces: vec![
            arc(p_top, p_bot, [0., 0.], true),
            Piece::line(p_bot, rot(15., -2.)),
            Piece::line(rot(15., -2.), rot(15., 2.)),
            Piece::line(rot(15., 2.), p_top),
        ],
    };
    let lug = extract_additive_protrusions(&hub_with_lug, &circle_big).expect("oblique lug");
    assert_eq!(lug.len(), 1);
    assert!(
        matches!(lug[0].named(), Some(Named::Rect { turn, .. }) if (turn.abs() - 45.).abs() < 1e-4)
    );

    // 7. End-to-end `Checker::factor_slabs` on a stepped 2-box solid (base [0..20]x[0..20]x[0..10]
    // plus tab [10..14]x[-3..0]x[0..5]), verifying both factoring and the `rounded` guard.
    let hex_box = |x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| {
        [
            [x0, y0, z0],
            [x1, y0, z0],
            [x1, y1, z0],
            [x0, y1, z0],
            [x0, y0, z1],
            [x1, y0, z1],
            [x1, y1, z1],
            [x0, y1, z1],
        ]
    };
    let part = brep_hexahedra(&[
        hex_box(0., 20., 0., 20., 0., 10.),
        hex_box(10., 14., -3., 0., 0., 5.),
    ]);
    let solid = Solid::new(part);
    let checker = Checker::new(&solid);
    let bottom_tabbed = Loop {
        pieces: vec![
            Piece::line([0., 0.], [10., 0.]),
            Piece::line([10., 0.], [10., -3.]),
            Piece::line([10., -3.], [14., -3.]),
            Piece::line([14., -3.], [14., 0.]),
            Piece::line([14., 0.], [20., 0.]),
            Piece::line([20., 0.], [20., 20.]),
            Piece::line([20., 20.], [0., 20.]),
            Piece::line([0., 20.], [0., 0.]),
        ],
    };
    let e2e_block = Block {
        solids: vec![
            Prism {
                adds: true,
                axis: Axis::Z,
                lo: 0.,
                hi: 5.,
                named: bottom_tabbed.named(),
                outline: bottom_tabbed,
                voids: Vec::new(),
            },
            Prism {
                adds: true,
                axis: Axis::Z,
                lo: 5.,
                hi: 10.,
                named: square.named(),
                outline: square,
                voids: Vec::new(),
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
        lo: [0., -3., 0.],
        hi: [20., 20., 10.],
    };
    let (factored, did_factor) = checker.factor_slabs(e2e_block.clone());
    assert!(did_factor);
    assert_eq!(factored.solids.len(), 2);
    assert!(factored.solids[0].named.is_some());
    assert!(
        (factored.solids[0].lo - 0.).abs() < 1e-9 && (factored.solids[0].hi - 10.).abs() < 1e-9
    );
    assert!(factored.solids[1].named.is_some());
    assert!((factored.solids[1].lo - 0.).abs() < 1e-9 && (factored.solids[1].hi - 5.).abs() < 1e-9);

    let mut guarded = e2e_block;
    guarded.rounded = Some(1.);
    let (_, did_guard) = checker.factor_slabs(guarded);
    assert!(!did_guard);
}
