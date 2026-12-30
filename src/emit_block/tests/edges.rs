use super::*;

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
    let (text, closed_eo) = path_and_geometry(&loop_pieces, false);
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
