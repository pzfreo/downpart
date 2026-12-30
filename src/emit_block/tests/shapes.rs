use super::*;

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
    let (_, eo) = path_and_geometry(&closing, false);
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
        mouldings: Vec::new(),
        tapered: Vec::new(),
        drafted: Vec::new(),
        slants: Vec::new(),
        skews: Vec::new(),
        trims: Vec::new(),
        crowns: Vec::new(),
        rounded: None,
        flush: false,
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
            && out.contains("ngon(6, across: base_across, turn: base_turn, corner: base_corner)"),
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
        out_hex_spin.contains("spin(ngon(6, across: pockets_across, center: [25, 0]), count: 4)"),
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
        mouldings: Vec::new(),
        tapered: Vec::new(),
        drafted: Vec::new(),
        slants: Vec::new(),
        skews: Vec::new(),
        trims: Vec::new(),
        crowns: Vec::new(),
        rounded: None,
        flush: false,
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
