use super::*;

#[test]
fn emits_repeat_for_congruent_prisms_and_respects_order_and_rim_guards() {
    let circle_prism = |cx: f64, cy: f64, d: f64, lo: f64, hi: f64, adds: bool| {
        let r = d / 2.;
        let start = [cx + r, cy];
        let outline = Loop {
            pieces: vec![Piece {
                start,
                end: start,
                bow: Some(Bow {
                    centre: [cx, cy],
                    ccw: adds,
                }),
                curve: 0,
            }],
        };
        Prism {
            adds,
            axis: Axis::Z,
            lo,
            hi,
            outline,
            voids: Vec::new(),
            named: Some(Named::Circle {
                centre: [cx, cy],
                diameter: d,
            }),
        }
    };
    let rect_prism = |cx: f64, cy: f64, w: f64, h: f64, lo: f64, hi: f64, adds: bool| {
        let (hx, hy) = (w / 2., h / 2.);
        let pts = [
            [cx - hx, cy - hy],
            [cx + hx, cy - hy],
            [cx + hx, cy + hy],
            [cx - hx, cy + hy],
        ];
        let outline = Loop {
            pieces: (0..4)
                .map(|i| Piece::line(pts[i], pts[(i + 1) % 4]))
                .collect(),
        };
        Prism {
            adds,
            axis: Axis::Z,
            lo,
            hi,
            outline,
            voids: Vec::new(),
            named: Some(Named::Rect {
                centre: [cx, cy],
                width: w,
                height: h,
                corner: 0.,
                turn: 0.,
            }),
        }
    };

    // 3 identical circular bosses in a row -> one `repeat(circle(...), at: row(...))`
    // + 6 identical circular pockets in a ring -> `repeat(circle(...), at: ring(...))` (not spin).
    let base = rect_prism(0., 0., 140., 80., 0., 10., true);
    let mut cuts = vec![
        circle_prism(-46., 0., 34., 10., 27., true),
        circle_prism(0., 0., 34., 10., 27., true),
        circle_prism(46., 0., 34., 10., 27., true),
    ];
    for k in 0..6 {
        let a = (k as f64) * std::f64::consts::TAU / 6.;
        cuts.push(circle_prism(
            25. * a.cos(),
            25. * a.sin(),
            6.,
            5.,
            10.,
            false,
        ));
    }
    let b = Block {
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
        edges: Vec::new(),
        cuts,
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo: [-70., -40., 0.],
        hi: [70., 40., 27.],
    };
    let mut out = String::new();
    block(&mut out, &b);
    assert!(
        out.contains("repeat(circle(d: bosses_d), at: row(from: [-46, 0], to: [46, 0], count: 3))"),
        "expected row repeat:\n{out}"
    );
    assert!(
            out.contains("repeat(circle(d: bores_d), at: ring(center: [0, 0], d: bores_ring_d, count: 6, start: 0 deg))"),
            "expected ring repeat for circles:\n{out}"
        );

    // Order safety: an overlapping opposite-sign cut between two identical bosses blocks grouping.
    let blocked = Block {
        cuts: vec![
            circle_prism(-20., 0., 10., 10., 20., true),
            rect_prism(20., 0., 12., 12., 10., 20., false), // overlaps second boss!
            circle_prism(20., 0., 10., 10., 20., true),
        ],
        ..b.clone()
    };
    let mut out_blocked = String::new();
    block(&mut out_blocked, &blocked);
    assert!(
        !out_blocked.contains("repeat("),
        "overlapping opposite-sign cut must block grouping:\n{out_blocked}"
    );

    // `rim_of` protection: a boss referenced by `cut_edges` must not be merged into a pattern.
    let protected_block = Block {
        cuts: vec![
            circle_prism(-20., 0., 10., 10., 20., true),
            circle_prism(20., 0., 10., 10., 20., true),
        ],
        cut_edges: vec![Edges {
            convex: true,
            round: false,
            along: 1.,
            across: 1.,
            runs: vec![Run {
                axis: Axis::Z,
                height: 20.,
                up: true,
                pieces: Vec::new(),
                rim_of: Some(1), // refers to cuts[0] (offset by solids.len() = 1)
            }],
        }],
        ..b
    };
    let mut out_prot = String::new();
    block(&mut out_prot, &protected_block);
    assert!(
        !out_prot.contains("repeat("),
        "rim_of-referenced prism must not be grouped:\n{out_prot}"
    );
}

#[test]
fn emits_spin_for_radial_rotated_pockets_including_turned_and_offset() {
    let make_rect = |cx: f64, cy: f64, w: f64, h: f64| {
        let (hx, hy) = (w / 2., h / 2.);
        let pts = [
            [cx - hx, cy - hy],
            [cx + hx, cy - hy],
            [cx + hx, cy + hy],
            [cx - hx, cy + hy],
        ];
        Loop {
            pieces: (0..4)
                .map(|i| Piece::line(pts[i], pts[(i + 1) % 4]))
                .collect(),
        }
    };
    let base_outline = make_rect(0., 0., 200., 200.);
    let base = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 0.,
        hi: 10.,
        outline: base_outline,
        voids: Vec::new(),
        named: Some(Named::Rect {
            centre: [0., 0.],
            width: 200.,
            height: 200.,
            corner: 0.,
            turn: 0.,
        }),
    };

    // 1. 10 radial 38x9 pockets at r=46 around [0, 0] + 1 unrelated square pocket at same depth.
    let seed_rect = make_rect(46., 0., 38., 9.);
    let mut cuts: Vec<Prism> = (0..10)
        .map(|k| {
            let ang = (k as f64) * std::f64::consts::TAU / 10.;
            let l = rotate_loop(&seed_rect, [0., 0.], ang);
            let named = l.named();
            Prism {
                adds: false,
                axis: Axis::Z,
                lo: 5.,
                hi: 10.,
                outline: l,
                voids: Vec::new(),
                named,
            }
        })
        .collect();
    let extra = make_rect(0., 0., 12., 12.);
    let extra_named = extra.named();
    cuts.push(Prism {
        adds: false,
        axis: Axis::Z,
        lo: 5.,
        hi: 10.,
        outline: extra,
        voids: Vec::new(),
        named: extra_named,
    });
    let b = Block {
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
        edges: Vec::new(),
        cuts,
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo: [-100., -100., 0.],
        hi: [100., 100., 10.],
    };
    let mut out = String::new();
    block(&mut out, &b);
    assert!(
        out.contains("spin(rect(pockets_x, pockets_y, center: [46, 0]), count: 10)"),
        "expected spin(rect, count: 10):\n{out}"
    );
    assert!(
        out.contains("rect(pocket_x, pocket_y)"),
        "unrelated pocket should remain separate:\n{out}"
    );

    // 2. 6 radial 10x4 pockets starting at 30 deg around offset center [10, -5]:
    // the 90 deg member is axis-aligned, so it avoids `turn(...)` altogether!
    let off = [10., -5.];
    let seed2 = make_rect(off[0] + 20., off[1], 10., 4.);
    let cuts2: Vec<Prism> = (0..6)
        .map(|k| {
            let ang = (30.0 + (k as f64) * 60.0).to_radians();
            let l = rotate_loop(&seed2, off, ang);
            let named = l.named();
            Prism {
                adds: false,
                axis: Axis::Z,
                lo: 6.,
                hi: 10.,
                outline: l,
                voids: Vec::new(),
                named,
            }
        })
        .collect();
    let b2 = Block {
        cuts: cuts2,
        ..b.clone()
    };
    let mut out2 = String::new();
    block(&mut out2, &b2);
    assert!(
        out2.contains(
            "move(spin(rect(pockets_x, pockets_y, center: [0, 20]), count: 6), by: [10, -5])"
        ),
        "expected axis-aligned 90-deg member without turn:\n{out2}"
    );

    // 3. 6 radial 10x4 pockets starting at 15 deg around [10, -5] (no axis-aligned member)
    // recovers `turn(rect(..., center: [20, 0]), 15 deg)` inside `spin`.
    let cuts3: Vec<Prism> = (0..6)
        .map(|k| {
            let ang = (15.0 + (k as f64) * 60.0).to_radians();
            let l = rotate_loop(&seed2, off, ang);
            let named = l.named();
            Prism {
                adds: false,
                axis: Axis::Z,
                lo: 6.,
                hi: 10.,
                outline: l,
                voids: Vec::new(),
                named,
            }
        })
        .collect();
    let b3 = Block { cuts: cuts3, ..b };
    let mut out3 = String::new();
    block(&mut out3, &b3);
    assert!(
            out3.contains(
                "move(spin(turn(rect(pockets_x, pockets_y, center: [20, 0]), 15 deg), count: 6), by: [10, -5])"
            ),
            "expected offset turned spin:\n{out3}"
        );
}

#[test]
fn grouped_prism_holes_lower_to_frame_and_asym_chamfer_protects_capped_prism() {
    let make_rect = |cx: f64, cy: f64, w: f64, h: f64| -> Loop {
        let (x0, x1) = (cx - w / 2., cx + w / 2.);
        let (y0, y1) = (cy - h / 2., cy + h / 2.);
        Loop {
            pieces: vec![
                Piece {
                    start: [x0, y0],
                    end: [x1, y0],
                    bow: None,
                    curve: 0,
                },
                Piece {
                    start: [x1, y0],
                    end: [x1, y1],
                    bow: None,
                    curve: 0,
                },
                Piece {
                    start: [x1, y1],
                    end: [x0, y1],
                    bow: None,
                    curve: 0,
                },
                Piece {
                    start: [x0, y1],
                    end: [x0, y0],
                    bow: None,
                    curve: 0,
                },
            ],
        }
    };
    let mk_prism = |adds: bool, cx: f64, cy: f64, w: f64, h: f64, lo: f64, hi: f64| {
        let l = make_rect(cx, cy, w, h);
        let named = l.named();
        Prism {
            adds,
            axis: Axis::Z,
            lo,
            hi,
            outline: l,
            voids: Vec::new(),
            named,
        }
    };
    // 1. Two identical pockets with identical holes on their floors: pockets fold into
    // `repeat(...)`, and the two holes lower from `Mouth::Floor` to `Mouth::Open` and
    // merge into one `holes = hole(holes_mouth, at: [[...], [...]], ...)` without
    // emitting an ambiguous `pockets.floor` selector.
    let b = Block {
        solids: vec![mk_prism(true, 40., 20., 80., 40., 0., 20.)],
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
        edges: Vec::new(),
        cuts: vec![
            mk_prism(false, 20., 20., 24., 24., 14., 20.),
            mk_prism(false, 60., 20., 24., 24., 14., 20.),
        ],
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: vec![
            Holes {
                mouth: Mouth::Floor { of: 1 },
                into: [0., 0., -1.],
                at: vec![[20., 20., 14.]],
                diameter: 8.,
                depth: None,
                counterbore: None,
                countersink: None,
                point: None,
            },
            Holes {
                mouth: Mouth::Floor { of: 2 },
                into: [0., 0., -1.],
                at: vec![[60., 20., 14.]],
                diameter: 8.,
                depth: None,
                counterbore: None,
                countersink: None,
                point: None,
            },
        ],
        lo: [0., 0., 0.],
        hi: [80., 40., 20.],
    };
    let mut out = String::new();
    block(&mut out, &b);
    assert!(
        out.contains("repeat(rect(pockets_x, pockets_y), at: [[20, 20], [60, 20]])"),
        "expected grouped pockets:\n{out}"
    );
    assert!(
        !out.contains("pockets.floor") && !out.contains("pockets.start"),
        "grouped pocket floor must not be referenced by face selector:\n{out}"
    );
    assert!(
        out.contains("frame holes_mouth = place(origin: [0, 0, pockets_lo]")
            && out.contains("holes = hole(holes_mouth, at: [[20, 20], [60, 20]], d: holes_d)"),
        "expected merged frame-based holes referencing pockets_lo:\n{out}"
    );

    // 2. Two identical bosses where boss 1's top cap is referenced by an asymmetric
    // chamfer (`along: block_1.end`): boss 1 is protected from grouping so `along:`
    // never hits an ambiguous multi-fragment face.
    let b2 = Block {
        solids: vec![
            mk_prism(true, 40., 20., 80., 40., 0., 10.),
            mk_prism(true, 20., 20., 12., 12., 10., 20.),
            mk_prism(true, 60., 20., 12., 12., 10., 20.),
        ],
        edges: vec![Edges {
            round: false,
            convex: true,
            across: 1.,
            along: 2.,
            runs: vec![Run {
                axis: Axis::Z,
                height: 20.,
                up: true,
                pieces: vec![Piece {
                    start: [14., 14.],
                    end: [26., 14.],
                    bow: None,
                    curve: 0,
                }],
                rim_of: None,
            }],
        }],
        cuts: Vec::new(),
        holes: Vec::new(),
        ..b
    };
    let mut out2 = String::new();
    block(&mut out2, &b2);
    assert!(
        !out2.contains("repeat("),
        "asymmetric chamfer capped boss must not be grouped:\n{out2}"
    );
    assert!(
        out2.contains("along: block_1.end"),
        "expected unambiguous along: block_1.end:\n{out2}"
    );
}

#[test]
fn loops_disjoint_2d_rejects_overlaps_crossings_coincident_and_touching() {
    let make_circle = |cx: f64, cy: f64, r: f64| Loop {
        pieces: vec![Piece {
            start: [cx + r, cy],
            end: [cx + r, cy],
            bow: Some(Bow {
                centre: [cx, cy],
                ccw: true,
            }),
            curve: 0,
        }],
    };
    let make_rect = |cx: f64, cy: f64, w: f64, h: f64| Loop {
        pieces: vec![
            Piece::line([cx - w / 2., cy - h / 2.], [cx + w / 2., cy - h / 2.]),
            Piece::line([cx + w / 2., cy - h / 2.], [cx + w / 2., cy + h / 2.]),
            Piece::line([cx + w / 2., cy + h / 2.], [cx - w / 2., cy + h / 2.]),
            Piece::line([cx - w / 2., cy + h / 2.], [cx - w / 2., cy - h / 2.]),
        ],
    };
    // 1. Overlapping vertical circles (start/midpoints of each are outside the other).
    assert!(!loops_disjoint_2d(
        &make_circle(0., 0., 5.),
        &make_circle(0., 1., 5.)
    ));
    assert!(!loops_disjoint_2d(
        &make_circle(0., 0., 5.),
        &make_circle(0., 8., 5.)
    ));
    // 2. Crossing 90-degree rotated rects (all corners & edge midpoints outside the other).
    let bar = make_rect(5., 0., 14., 2.);
    let bar90 = rotate_loop(&bar, [0., 0.], std::f64::consts::FRAC_PI_2);
    assert!(!loops_disjoint_2d(&bar, &bar90));
    // 3. Coincident / identical loops.
    let sq = make_rect(0., 0., 10., 10.);
    assert!(!loops_disjoint_2d(&sq, &sq));
    // 4. Touching / edge-sharing squares and tangent circles.
    assert!(!loops_disjoint_2d(&sq, &make_rect(10., 0., 10., 10.)));
    assert!(!loops_disjoint_2d(
        &make_circle(0., 0., 5.),
        &make_circle(10., 0., 5.)
    ));
    // 5. Strict containment (small circle strictly inside larger circle).
    assert!(!loops_disjoint_2d(
        &make_circle(0., 0., 10.),
        &make_circle(1., 1., 2.)
    ));
    // 6. Disjoint circles and disjoint squares.
    assert!(loops_disjoint_2d(
        &make_circle(0., 0., 5.),
        &make_circle(0., 12., 5.)
    ));
    assert!(loops_disjoint_2d(&sq, &make_rect(12., 0., 10., 10.)));
}

#[test]
fn pattern_grouping_review_edge_cases_sheet_coords_spin_angles_and_holes() {
    let make_rect = |cx: f64, cy: f64, w: f64, h: f64| Loop {
        pieces: vec![
            Piece::line([cx - w / 2., cy - h / 2.], [cx + w / 2., cy - h / 2.]),
            Piece::line([cx + w / 2., cy - h / 2.], [cx + w / 2., cy + h / 2.]),
            Piece::line([cx + w / 2., cy + h / 2.], [cx - w / 2., cy + h / 2.]),
            Piece::line([cx - w / 2., cy + h / 2.], [cx - w / 2., cy - h / 2.]),
        ],
    };
    let mk_prism = |adds: bool, axis: Axis, cx: f64, cy: f64, w: f64, h: f64, lo: f64, hi: f64| {
        let l = make_rect(cx, cy, w, h);
        let named = l.named();
        Prism {
            adds,
            axis,
            lo,
            hi,
            outline: l,
            voids: Vec::new(),
            named,
        }
    };

    // 1. `places_with_coords` snaps `edges(near: ...)` onto the emitted `row(...)` lattice
    // rather than raw unrounded centroids (e.g. middle boss offset by 4e-5 mm within JOIN).
    let base = mk_prism(true, Axis::Z, 0., 0., 100., 40., 0., 10.);
    let b_row = Block {
        solids: vec![
            base.clone(),
            mk_prism(true, Axis::Z, -20., 0., 6., 6., 10., 20.),
            mk_prism(true, Axis::Z, 0.00004, 0., 6., 6., 10., 20.),
            mk_prism(true, Axis::Z, 20., 0., 6., 6., 10., 20.),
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
            across: 1.,
            along: 1.,
            runs: vec![Run {
                axis: Axis::Z,
                height: 20.,
                up: true,
                pieces: vec![Piece::line([3.00004, -3.], [3.00004, 3.])],
                rim_of: None,
            }],
        }],
        cuts: Vec::new(),
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo: [-50., -20., 0.],
        hi: [50., 20., 20.],
    };
    let mut out_row = String::new();
    block(&mut out_row, &b_row);
    assert!(
        out_row.contains("row(from: [-20, 0], to: [20, 0], count: 3)"),
        "expected row repeat:\n{out_row}"
    );
    // The middle boss on `row(from: [-20, 0], to: [20, 0], count: 3)` is built at x=0,
    // so its right edge lies at x=3, NOT x=3.0004.
    assert!(
        out_row.contains("edges(near: [3, 0, blocks_hi])"),
        "expected edge snapped to emitted row lattice x=3:\n{out_row}"
    );

    // 2. `try_spin_group` reduces `turn_deg` modulo `360 / k`: 3-fold ring with -2e-6 rad
    // noise at 0 deg must NOT emit a redundant `turn(..., 120 deg)`.
    let seed_tri = make_rect(20., 0., 8., 4.);
    let spin_cuts: Vec<Prism> = [
        -2e-6_f64,
        std::f64::consts::TAU / 3. - 2e-6,
        2. * std::f64::consts::TAU / 3. - 2e-6,
    ]
    .into_iter()
    .map(|ang| {
        let l = rotate_loop(&seed_tri, [0., 0.], ang);
        let named = l.named();
        Prism {
            adds: false,
            axis: Axis::Z,
            lo: 5.,
            hi: 10.,
            outline: l,
            voids: Vec::new(),
            named,
        }
    })
    .collect();
    let b_spin = Block {
        solids: vec![base.clone()],
        edges: Vec::new(),
        cuts: spin_cuts,
        ..b_row.clone()
    };
    let mut out_spin = String::new();
    block(&mut out_spin, &b_spin);
    assert!(
        out_spin.contains("spin(rect(pockets_x, pockets_y, center: [20,")
            && out_spin.contains("count: 3)")
            && !out_spin.contains("turn("),
        "expected spin without redundant 120 deg turn:\n{out_spin}"
    );

    // 3. `try_spin_group` prefers axis-aligned `Named::Ellipse` (90 deg) over turned 30 deg.
    let ell_cuts: Vec<Prism> = (0..6)
        .map(|k| {
            let ang = (30.0 + k as f64 * 60.0).to_radians();
            let (s, c) = ang.sin_cos();
            let centre = [20. * c, 20. * s];
            // Sample a 24-segment ellipse along radial direction `ang`.
            let n = 24usize;
            let pts: Vec<P2> = (0..n)
                .map(|i| {
                    let t = i as f64 * std::f64::consts::TAU / n as f64;
                    let lx = 5. * t.cos();
                    let ly = 2.5 * t.sin();
                    [centre[0] + lx * c - ly * s, centre[1] + lx * s + ly * c]
                })
                .collect();
            let pieces: Vec<Piece> = (0..n)
                .map(|i| Piece {
                    start: pts[i],
                    end: pts[(i + 1) % n],
                    bow: None,
                    curve: 1,
                })
                .collect();
            let l = Loop { pieces };
            let named = l.named();
            Prism {
                adds: false,
                axis: Axis::Z,
                lo: 5.,
                hi: 10.,
                outline: l,
                voids: Vec::new(),
                named,
            }
        })
        .collect();
    let b_ell = Block {
        cuts: ell_cuts,
        ..b_spin.clone()
    };
    let mut out_ell = String::new();
    block(&mut out_ell, &b_ell);
    assert!(
        out_ell.contains("spin(ellipse(") && !out_ell.contains("turn("),
        "expected axis-aligned 90-deg ellipse in spin without turn:\n{out_ell}"
    );

    // 4. Order-independent hole merging (`Mouth::End` lowered before existing `Mouth::Open`
    // AND vice versa), while keeping `Mouth::Covered` and differing-depth holes separate.
    let b_holes = Block {
        solids: vec![
            base.clone(),
            mk_prism(true, Axis::Z, -20., 0., 12., 12., 10., 20.),
            mk_prism(true, Axis::Z, 20., 0., 12., 12., 10., 20.),
        ],
        cuts: Vec::new(),
        holes: vec![
            Holes {
                mouth: Mouth::End { of: 1, up: true },
                into: [0., 0., -1.],
                at: vec![[-20., 0., 20.]],
                diameter: 5.,
                depth: None,
                counterbore: None,
                countersink: None,
                point: None,
            },
            Holes {
                mouth: Mouth::Open,
                into: [0., 0., -1.],
                at: vec![[0., 0., 20.]],
                diameter: 5.,
                depth: None,
                counterbore: None,
                countersink: None,
                point: None,
            },
            Holes {
                mouth: Mouth::End { of: 2, up: true },
                into: [0., 0., -1.],
                at: vec![[20., 0., 20.]],
                diameter: 5.,
                depth: None,
                counterbore: None,
                countersink: None,
                point: None,
            },
            Holes {
                mouth: Mouth::Covered,
                into: [0., 0., -1.],
                at: vec![[0., 10., 20.]],
                diameter: 5.,
                depth: Some(5.),
                counterbore: None,
                countersink: None,
                point: None,
            },
        ],
        ..b_spin.clone()
    };
    let mut out_holes = String::new();
    block(&mut out_holes, &b_holes);
    assert!(
        out_holes.contains("row(from: [-20, 0], to: [20, 0], count: 3)"),
        "expected lowered Mouth::End and subsequent Mouth::Open to merge into one 3-hole row:\n{out_holes}"
    );
    assert!(
        !out_holes.contains("blocks.end"),
        "grouped boss end face must not be referenced:\n{out_holes}"
    );

    // 5. Non-Axis::Z (`Axis::Y` with `xz(-y)`), `grid`, hollow protection, and `base` protection.
    let mut hollow = mk_prism(true, Axis::Y, 0., 0., 10., 10., 10., 20.);
    hollow.voids.push(make_rect(0., 0., 4., 4.));
    let b_y = Block {
        solids: vec![
            mk_prism(true, Axis::Y, -10., 0., 6., 6., 0., 10.), // base (protected!)
            mk_prism(true, Axis::Y, 10., 0., 6., 6., 0., 10.),  // congruent to base -> stays single
            hollow.clone(),
            hollow,
        ],
        cuts: vec![
            mk_prism(false, Axis::Y, -10., -10., 4., 4., 0., 10.),
            mk_prism(false, Axis::Y, 10., -10., 4., 4., 0., 10.),
            mk_prism(false, Axis::Y, -10., 10., 4., 4., 0., 10.),
            mk_prism(false, Axis::Y, 10., 10., 4., 4., 0., 10.),
        ],
        holes: Vec::new(),
        lo: [-20., 0., -20.],
        hi: [20., 20., 20.],
        ..b_spin
    };
    let mut out_y = String::new();
    block(&mut out_y, &b_y);
    assert!(
        out_y.contains("sketch base_plan on xz(-base_hi)")
            && out_y.contains("sketch pockets_plan on xz(-base_lo)")
            && out_y.contains("grid(center: [0, 0], count: [2, 2]"),
        "expected Axis::Y grid cut and protected base:\n{out_y}"
    );
    assert!(
        out_y.contains("block_2_plan") && out_y.contains("block_3_plan"),
        "hollow prisms must stay ungrouped:\n{out_y}"
    );

    // 6. Folded sheet (`sheet_emitted == true`) + additive prisms in `b.cuts` must share
    // one collision-free namespace (`panel_1` vs `panel_2`, no duplicate `panel_1`).
    let mk_bend = || {
        let l = Loop {
            pieces: vec![
                Piece {
                    start: [10., 2.],
                    end: [8., 4.],
                    bow: Some(Bow {
                        centre: [8., 2.],
                        ccw: true,
                    }),
                    curve: 0,
                },
                Piece::line([8., 4.], [8., 6.]),
                Piece {
                    start: [8., 6.],
                    end: [12., 2.],
                    bow: Some(Bow {
                        centre: [8., 2.],
                        ccw: false,
                    }),
                    curve: 0,
                },
                Piece::line([12., 2.], [10., 2.]),
            ],
        };
        Prism {
            adds: true,
            axis: Axis::Y,
            lo: 0.,
            hi: 20.,
            outline: l,
            voids: Vec::new(),
            named: None,
        }
    };
    let b_sheet = Block {
        solids: vec![
            mk_prism(true, Axis::Z, 4., 10., 8., 20., 4., 6.), // base (flat panel, z in 4..6, x in 0..8)
            mk_bend(), // bend joining z=4..6 (x=8) to x=10..12 (z=2)
            mk_prism(true, Axis::X, 10., -4., 20., 12., 10., 12.), // upright panel (x in 10..12, z in -10..2)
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
        edges: Vec::new(),
        cuts: vec![
            mk_prism(true, Axis::Z, 2., 5., 2., 2., 6., 8.),
            mk_prism(true, Axis::Z, 6., 15., 3., 2., 6., 8.),
        ],
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo: [0., 0., -10.],
        hi: [12., 20., 8.],
    };
    let mut out_sheet = String::new();
    block(&mut out_sheet, &b_sheet);
    assert!(
        out_sheet.contains("panel_1 = extrude(panel_1_plan")
            && out_sheet.contains("panel_2 = extrude(panel_2_plan")
            && out_sheet.contains("panel_3 = extrude(panel_3_plan"),
        "expected collision-free panel_1/panel_2/panel_3 across sheet solids and additive cuts:\n{out_sheet}"
    );
    assert_eq!(
        out_sheet.matches("panel_1 = extrude(").count(),
        1,
        "panel_1 must not be defined twice:\n{out_sheet}"
    );
}
