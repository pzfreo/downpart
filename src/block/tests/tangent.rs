use super::*;

#[test]
fn cut_pins_protects_hole_mouth_faces() {
    let block = Block {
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
            box_prism(Axis::Z, 4., 10., 8.), // idx 1: Floor hole
            box_prism(Axis::Z, 0., 6., 8.),  // idx 2: End { up: true } hole
            box_prism(Axis::Z, 0., 6., 8.),  // idx 3: unreferenced
        ],
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: vec![
            Holes {
                mouth: Mouth::Floor { of: 1 },
                into: [0., 0., -1.],
                at: vec![[4., 4., 4.]],
                diameter: 2.,
                depth: None,
                counterbore: None,
                countersink: None,
                point: None,
            },
            Holes {
                mouth: Mouth::End { of: 2, up: true },
                into: [0., 0., -1.],
                at: vec![[4., 4., 6.]],
                diameter: 2.,
                depth: None,
                counterbore: None,
                countersink: None,
                point: None,
            },
            Holes {
                mouth: Mouth::End { of: 0, up: true }, // solid, not a cut
                into: [0., 0., -1.],
                at: vec![[15., 15., 10.]],
                diameter: 2.,
                depth: None,
                counterbore: None,
                countersink: None,
                point: None,
            },
        ],
        lo: [0., 0., 0.],
        hi: [20., 20., 10.],
    };
    assert_eq!(cut_pins(&block, 0), (true, true));
    assert_eq!(cut_pins(&block, 1), (false, true));
    assert_eq!(cut_pins(&block, 2), (false, false));
}

#[test]
fn has_tangent_edge_conflict_detects_direct_and_bridged_chains() {
    let side = Piece::line([25., 0.], [25., 29.]);
    let corner = Piece {
        start: [25., 29.],
        end: [22.5, 31.5],
        bow: Some(Bow {
            centre: [22.5, 29.],
            ccw: true,
        }),
        curve: 0,
    };
    let top = Piece::line([22.5, 31.5], [-22.5, 31.5]);
    let prism = Prism {
        adds: true,
        axis: Axis::Y,
        lo: -62.5,
        hi: 62.5,
        outline: Loop {
            pieces: vec![
                side,
                corner,
                top,
                Piece::line([-22.5, 31.5], [-22.5, 0.]),
                Piece::line([-22.5, 0.], [25., 0.]),
            ],
        },
        voids: Vec::new(),
        named: None,
    };
    let make_edge = |convex: bool, r: f64, height: f64, up: bool, pieces: Vec<Piece>| Edges {
        convex,
        round: true,
        along: r,
        across: r,
        runs: vec![Run {
            axis: Axis::Y,
            height,
            up,
            pieces,
            rim_of: None,
        }],
    };
    // Bridged through `corner` arc on `prism`: conflict.
    assert!(has_tangent_edge_conflict(
        &[
            make_edge(true, 5., -62.5, false, vec![side]),
            make_edge(true, 2.5, -62.5, false, vec![top]),
        ],
        std::slice::from_ref(&prism),
    ));
    // Partial coverage on `side` (only lower half) bridged through `corner`: still conflict.
    let side_half = Piece::line([25., 0.], [25., 10.]);
    assert!(has_tangent_edge_conflict(
        &[
            make_edge(true, 5., -62.5, false, vec![side_half]),
            make_edge(true, 2.5, -62.5, false, vec![top]),
        ],
        std::slice::from_ref(&prism),
    ));
    // Direct tangent join (`corner` in e1, `top` in e2): conflict even without prism.
    assert!(has_tangent_edge_conflict(
        &[
            make_edge(true, 5., -62.5, false, vec![side, corner]),
            make_edge(true, 2.5, -62.5, false, vec![top]),
        ],
        &[],
    ));
    // Opposite convexity (concave vs convex) at the same cap: no conflict.
    assert!(!has_tangent_edge_conflict(
        &[
            make_edge(false, 5., -62.5, false, vec![side, corner]),
            make_edge(true, 2.5, -62.5, false, vec![top]),
        ],
        std::slice::from_ref(&prism),
    ));
    // Different height or opposite `up`: no conflict.
    assert!(!has_tangent_edge_conflict(
        &[
            make_edge(true, 5., -62.5, false, vec![side]),
            make_edge(true, 2.5, 62.5, true, vec![top]),
        ],
        std::slice::from_ref(&prism),
    ));
    // Perpendicular edge crossing `top`'s midpoint: must NOT hijack `top`'s ownership.
    let perp = Piece::line([0., 20.], [0., 40.]);
    assert!(!has_tangent_edge_conflict(
        &[
            make_edge(true, 5., -62.5, false, vec![perp]),
            make_edge(true, 2.5, -62.5, false, vec![side]),
        ],
        std::slice::from_ref(&prism),
    ));
    // Sharp 90-degree corner between two different radii: no conflict.
    let bottom = Piece::line([0., 0.], [25., 0.]);
    assert!(!has_tangent_edge_conflict(
        &[
            make_edge(true, 5., -62.5, false, vec![side]),
            make_edge(true, 2.5, -62.5, false, vec![bottom]),
        ],
        std::slice::from_ref(&prism),
    ));
    // Spline-bridged chain (curve != 0 with >2.56 deg chord bend): conflict.
    let s1 = Piece {
        start: [0., 0.],
        end: [1., 0.],
        bow: None,
        curve: 7,
    };
    let s2 = Piece {
        start: [1., 0.],
        end: [2., 0.2],
        bow: None,
        curve: 7,
    };
    assert!(has_tangent_edge_conflict(
        &[
            make_edge(true, 5., 0., true, vec![s1]),
            make_edge(true, 2.5, 0., true, vec![s2]),
        ],
        &[],
    ));
}

#[test]
fn has_untreated_tangent_chain_catches_same_axis_and_cross_axis_continuations() {
    let rect_loop = |lo: P2, hi: P2| Loop {
        pieces: vec![
            Piece::line([lo[0], lo[1]], [hi[0], lo[1]]),
            Piece::line([hi[0], lo[1]], [hi[0], hi[1]]),
            Piece::line([hi[0], hi[1]], [lo[0], hi[1]]),
            Piece::line([lo[0], hi[1]], [lo[0], lo[1]]),
        ],
    };
    let make_block =
        |solids: Vec<Prism>, cuts: Vec<Prism>, edges: Vec<Edges>, cut_edges: Vec<Edges>| Block {
            solids,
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
            cuts,
            cut_edges,
            turned: Vec::new(),
            holes: Vec::new(),
            lo: [0., -2., 0.],
            hi: [14., 10., 10.],
        };

    // 1. Same-axis G1 chain: rounded-corner prism where only the bottom line + arcs are
    //    treated and the tangent vertical walls are untreated -> conflict.
    let r = 1.;
    let p_bot = Piece::line([1., 0.], [9., 0.]);
    let p_arc_r = Piece {
        start: [9., 0.],
        end: [10., 1.],
        bow: Some(Bow {
            centre: [9., 1.],
            ccw: true,
        }),
        curve: 0,
    };
    let p_right = Piece::line([10., 1.], [10., 6.]);
    let p_top = Piece::line([10., 6.], [0., 6.]);
    let p_left = Piece::line([0., 6.], [0., 1.]);
    let p_arc_l = Piece {
        start: [0., 1.],
        end: [1., 0.],
        bow: Some(Bow {
            centre: [1., 1.],
            ccw: true,
        }),
        curve: 0,
    };
    let prism = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 0.,
        hi: 5.,
        outline: Loop {
            pieces: vec![p_bot, p_arc_r, p_right, p_top, p_left, p_arc_l],
        },
        voids: Vec::new(),
        named: None,
    };
    let partial_edge = Edges {
        convex: true,
        round: true,
        along: r,
        across: r,
        runs: vec![Run {
            axis: Axis::Z,
            height: 5.,
            up: true,
            pieces: vec![p_bot, p_arc_r, p_arc_l],
            rim_of: None,
        }],
    };
    let block = make_block(
        vec![prism.clone()],
        Vec::new(),
        vec![partial_edge.clone()],
        Vec::new(),
    );
    assert!(has_untreated_tangent_chain(&block, &block.edges, false));

    // Treating the entire smooth chain (including both tangent vertical walls) is clean.
    let full_chain = Edges {
        runs: vec![Run {
            axis: Axis::Z,
            height: 5.,
            up: true,
            pieces: vec![p_bot, p_arc_r, p_right, p_left, p_arc_l],
            rim_of: None,
        }],
        ..partial_edge.clone()
    };
    let block_full = make_block(
        vec![prism.clone()],
        Vec::new(),
        vec![full_chain],
        Vec::new(),
    );
    assert!(!has_untreated_tangent_chain(
        &block_full,
        &block_full.edges,
        false
    ));

    // If a later cut removes the untreated tangent walls, chaining during `edges` is harmless.
    let notch_cut = Prism {
        adds: false,
        axis: Axis::Z,
        lo: 0.,
        hi: 5.,
        outline: rect_loop([-1., 1.], [11., 7.]),
        voids: Vec::new(),
        named: None,
    };
    let block_cut = make_block(vec![prism], vec![notch_cut], vec![partial_edge], Vec::new());
    assert!(!has_untreated_tangent_chain(
        &block_cut,
        &block_cut.edges,
        false
    ));

    // 2. Cross-axis tangent continuation: bar along Z cut along X so the top-side arc is
    //    tangent to the vertical wall `y = ±1.5` at `z = 4.5`. Filleting only the X-cut arc
    //    at `x = 14` would chain down the untreated vertical walls.
    let bar = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 0.,
        hi: 5.5,
        outline: rect_loop([0., -1.5], [14., 1.5]),
        voids: Vec::new(),
        named: None,
    };
    let arc_r = Piece {
        start: [1.5, 4.5],
        end: [0.8, 5.2],
        bow: Some(Bow {
            centre: [0.8, 4.5],
            ccw: true,
        }),
        curve: 0,
    };
    let top_cut = Piece::line([0.8, 5.2], [-0.8, 5.2]);
    let arc_l = Piece {
        start: [-0.8, 5.2],
        end: [-1.5, 4.5],
        bow: Some(Bow {
            centre: [-0.8, 4.5],
            ccw: true,
        }),
        curve: 0,
    };
    let x_cut = Prism {
        adds: false,
        axis: Axis::X,
        lo: 0.,
        hi: 14.,
        outline: Loop {
            pieces: vec![
                Piece::line([-1.5, 4.5], [-1.5, 6.5]),
                Piece::line([-1.5, 6.5], [1.5, 6.5]),
                Piece::line([1.5, 6.5], [1.5, 4.5]),
                arc_r,
                top_cut,
                arc_l,
            ],
        },
        voids: Vec::new(),
        named: None,
    };
    let end_fillet = Edges {
        convex: true,
        round: true,
        along: 0.7,
        across: 0.7,
        runs: vec![Run {
            axis: Axis::X,
            height: 14.,
            up: true,
            pieces: vec![arc_r, top_cut, arc_l],
            rim_of: None,
        }],
    };
    let block_cross = make_block(
        vec![bar.clone()],
        vec![x_cut.clone()],
        Vec::new(),
        vec![end_fillet],
    );
    assert!(has_untreated_tangent_chain(
        &block_cross,
        &block_cross.cut_edges,
        true
    ));

    // 3. Flipped cross-axis case: straight Z-bar wall edge is filleted, while the tight
    //    R = 0.7 mm tangent arc on `x_cut` is untreated -> still caught despite R <= 2.5 mm.
    let wall_fillet = Edges {
        convex: true,
        round: true,
        along: 0.7,
        across: 0.7,
        runs: vec![Run {
            axis: Axis::X,
            height: 14.,
            up: true,
            pieces: vec![Piece::line([1.5, 0.], [1.5, 4.5])],
            rim_of: None,
        }],
    };
    let block_flipped = make_block(vec![bar], vec![x_cut], Vec::new(), vec![wall_fillet]);
    assert!(has_untreated_tangent_chain(
        &block_flipped,
        &block_flipped.cut_edges,
        true
    ));

    // 4. Interrupted G1 chain: a central boss splits the rounded-corner top cap so the left
    //    and right edges cannot chain across the boss -> NOT a conflict.
    let boss_split = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 5.,
        hi: 8.,
        outline: rect_loop([3., -1.], [7., 7.]),
        voids: Vec::new(),
        named: None,
    };
    let left_only = Edges {
        convex: true,
        round: true,
        along: r,
        across: r,
        runs: vec![Run {
            axis: Axis::Z,
            height: 5.,
            up: true,
            pieces: vec![Piece::line([1., 0.], [3., 0.]), p_arc_l, p_left],
            rim_of: None,
        }],
    };
    let split_prism = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 0.,
        hi: 5.,
        outline: Loop {
            pieces: vec![p_bot, p_arc_r, p_right, p_top, p_left, p_arc_l],
        },
        voids: Vec::new(),
        named: None,
    };
    let block_split = make_block(
        vec![split_prism, boss_split],
        Vec::new(),
        vec![left_only],
        Vec::new(),
    );
    assert!(
        !has_untreated_tangent_chain(&block_split, &block_split.edges, false),
        "a boss splitting a G1 outline must break the chain"
    );

    // 5. Partially-treated single tight arc (R = 0.7 mm) on a same-axis prism -> conflict.
    let half_arc = Piece {
        start: [1.5, 4.5],
        end: [
            0.8 + 0.7 * std::f64::consts::FRAC_1_SQRT_2,
            4.5 + 0.7 * std::f64::consts::FRAC_1_SQRT_2,
        ],
        bow: Some(Bow {
            centre: [0.8, 4.5],
            ccw: true,
        }),
        curve: 0,
    };
    let tight_prism = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 0.,
        hi: 5.,
        outline: Loop {
            pieces: vec![
                Piece::line([0., 0.], [1.5, 0.]),
                Piece::line([1.5, 0.], [1.5, 4.5]),
                arc_r,
                Piece::line([0.8, 5.2], [0., 5.2]),
                Piece::line([0., 5.2], [0., 0.]),
            ],
        },
        voids: Vec::new(),
        named: None,
    };
    let partial_arc_edge = Edges {
        convex: true,
        round: true,
        along: 0.3,
        across: 0.3,
        runs: vec![Run {
            axis: Axis::Z,
            height: 5.,
            up: true,
            pieces: vec![half_arc],
            rim_of: None,
        }],
    };
    let block_partial_arc = make_block(
        vec![tight_prism],
        Vec::new(),
        vec![partial_arc_edge],
        Vec::new(),
    );
    assert!(has_untreated_tangent_chain(
        &block_partial_arc,
        &block_partial_arc.edges,
        false
    ));

    // 6. Concave untreated tangent chain: rounded-corner boss sitting on a wider base plate
    //    with a concave fillet along the bottom line + arcs but not the tangent vertical walls.
    let wide_base = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 0.,
        hi: 2.,
        outline: rect_loop([-5., -5.], [15., 15.]),
        voids: Vec::new(),
        named: None,
    };
    let rounded_boss = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 2.,
        hi: 6.,
        outline: Loop {
            pieces: vec![p_bot, p_arc_r, p_right, p_top, p_left, p_arc_l],
        },
        voids: Vec::new(),
        named: None,
    };
    let concave_partial = Edges {
        convex: false,
        round: true,
        along: 0.5,
        across: 0.5,
        runs: vec![Run {
            axis: Axis::Z,
            height: 2.,
            up: true,
            pieces: vec![p_bot, p_arc_r, p_arc_l],
            rim_of: None,
        }],
    };
    let block_concave = make_block(
        vec![wide_base, rounded_boss],
        Vec::new(),
        vec![concave_partial],
        Vec::new(),
    );
    assert!(has_untreated_tangent_chain(
        &block_concave,
        &block_concave.edges,
        false
    ));
}

#[test]
fn an_edge_that_is_partly_covered_is_not_treated() {
    let path = format!(
        "{}/tests/fixtures/knob_over_bevel.step",
        env!("CARGO_MANIFEST_DIR")
    );
    let bytes = std::fs::read(path).unwrap();
    let solid = Solid::new(quiddity::read_step(&bytes).unwrap());
    let found = crate::recognised::read_bytes("knob_over_bevel", bytes).unwrap();
    let (mut b, _) = plan(&found, &solid).unwrap();
    assert!(!has_covered_edge(&b, &b.edges, false, |_| None));
    // With the block added to the knob, instead of the other way about, the knob is there when
    // the block's edges are treated.
    b.cuts = std::mem::take(&mut b.solids);
    b.cut_edges = std::mem::take(&mut b.edges);
    assert!(has_covered_edge(&b, &b.cut_edges, true, |_| Some(true)));
}

/// A block with one side of its top chamfered, as far as these pieces go.
fn part_chamfered(body: Prism, pieces: Vec<Piece>) -> Block {
    let solid = Solid::new(brep_hexahedra(&[box_corners([0.; 3], [20., 20., 10.])]));
    let mut b = Block::empty(&solid);
    b.solids.push(body);
    b.edges.push(Edges {
        convex: true,
        round: false,
        along: 5.,
        across: 5.,
        runs: vec![Run {
            axis: Axis::Z,
            height: 10.,
            up: true,
            pieces,
            rim_of: None,
        }],
    });
    b
}

/// A notch that isn't as deep as the chamfer is wide. What is behind it is left, though it is
/// close to where the chamfer ends.
#[test]
fn a_chamfer_stops_at_a_notch() {
    let mut body = box_prism(Axis::Z, 0., 10., 20.);
    let corners = [
        [0., 0.],
        [8., 0.],
        [8., 3.],
        [12., 3.],
        [12., 0.],
        [20., 0.],
        [20., 20.],
        [0., 20.],
    ];
    body.outline = Loop::path(&corners);
    let sides = [[0., 8.], [12., 20.]].map(|[a, b]| Piece::line([a, 0.], [b, 0.]));
    let b = part_chamfered(body, sides.to_vec());
    assert_eq!(b.holds([7., 3.5, 9.8]), Some(false));
    assert_eq!(b.holds([9., 3.5, 9.8]), Some(true));
}

/// A wall that the edge runs into at a slant is carried on into the material, and the chamfer
/// stops there.
#[test]
fn a_chamfer_stops_at_a_slanted_wall() {
    for lean in [1., -1.] {
        let mut body = box_prism(Axis::Z, 0., 10., 20.);
        let corners = [
            [0., 0.],
            [8., 0.],
            [8. + lean, -4.],
            [20., -4.],
            [20., 20.],
            [0., 20.],
        ];
        body.outline = Loop::path(&corners);
        let b = part_chamfered(body, vec![Piece::line([0., 0.], [8., 0.])]);
        // The wall's line is at 7.75 or 8.25 there.
        let wall = 8. - lean / 4.;
        assert_eq!(b.holds([wall - 0.1, 1., 9.8]), Some(false), "{lean}");
        assert_eq!(b.holds([wall + 0.1, 1., 9.8]), Some(true), "{lean}");
    }
}

/// A boss that is put on after the chamfer doesn't stop it, so it must cover all the rest.
#[test]
fn a_chamfer_goes_on_to_the_end_of_its_edge() {
    let boss = |far: f64| Prism {
        outline: rect_loop(8., far, -4., 12.),
        ..box_prism(Axis::Z, 2., 14., 1.)
    };
    for (far, short) in [(21., false), (15., true)] {
        let body = box_prism(Axis::Z, 0., 10., 20.);
        let mut b = part_chamfered(body, vec![Piece::line([0., 0.], [8., 0.])]);
        b.cuts.push(boss(far));
        // The original has its edge sharp beyond the boss.
        let was = |p: V3| {
            let taken = p[0] < 8. && p[1] + 10. - p[2] < 5.;
            Some(b.cuts[0].holds(p) || b.solids[0].holds(p) && !taken)
        };
        assert_eq!(has_short_edge(&b, &b.edges, false, was), short, "{far}");
    }
}

/// The same for a notch that is cut after the chamfer. The chamfer goes right along the edge, so
/// a notch that isn't as deep has to take off all that the original lacks behind it.
#[test]
fn a_chamfer_goes_on_under_a_shallow_notch_that_is_cut_later() {
    for (across_wall, deep, short) in [
        (false, 1., true),
        (false, 4.9, true),
        (false, 6., false),
        (true, 1., true),
        (true, 6., false),
    ] {
        let sides = [[0., 8.], [12., 20.]].map(|[a, b]| Piece::line([a, 0.], [b, 0.]));
        let mut b = part_chamfered(box_prism(Axis::Z, 0., 10., 20.), sides.to_vec());
        let (outline, lo) = if across_wall {
            (rect_loop(8., 12., -1., deep), -1.)
        } else {
            (rect_loop(8., 12., -1., 21.), 10. - deep)
        };
        b.cuts.push(Prism {
            outline,
            adds: false,
            ..box_prism(Axis::Z, lo, 11., 1.)
        });
        // The original has the rest of the edge as the notch left it.
        let was = |p: V3| {
            let beside = p[0] < 8. || p[0] > 12.;
            let taken = beside && p[1] + 10. - p[2] < 5.;
            Some(b.solids[0].holds(p) && !b.cuts[0].holds(p) && !taken)
        };
        let found = has_short_edge(&b, &b.edges, false, was);
        assert_eq!(found, short, "{across_wall} {deep}");
    }
}

/// A gap in the block's own outline leaves two edges, however narrow it is, and one place on the
/// line that they share picks only one of them.
#[test]
fn an_edge_that_a_gap_breaks_is_not_treated_as_one() {
    for (wide, broken) in [(4., true), (0.1, true), (0., false)] {
        let mut body = box_prism(Axis::Z, 0., 10., 20.);
        let corners = [
            [0., 0.],
            [13.1, 0.],
            [13.1, 3.],
            [13.1 + wide, 3.],
            [13.1 + wide, 0.],
            [20., 0.],
            [20., 20.],
            [0., 20.],
        ];
        if wide > 0. {
            body.outline = Loop::path(&corners);
        }
        let b = part_chamfered(body, vec![Piece::line([0., 0.], [20., 0.])]);
        let found = has_covered_edge(&b, &b.edges, false, |_| None);
        assert_eq!(found, broken, "{wide}");
    }
}
