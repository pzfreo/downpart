use super::*;

#[test]
fn promote_post_edge_bosses_moves_intruding_boss_and_remaps_rims() {
    let base = box_prism(Axis::Z, 0., 20., 40.);
    // Interior boss at [15..25, 15..25] stays well outside the 5 mm chamfer rim zone.
    let safe_boss = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 20.,
        hi: 30.,
        outline: Loop {
            pieces: vec![
                Piece::line([15., 15.], [25., 15.]),
                Piece::line([25., 15.], [25., 25.]),
                Piece::line([25., 25.], [15., 25.]),
                Piece::line([15., 25.], [15., 15.]),
            ],
        },
        voids: Vec::new(),
        named: None,
    };
    // Intruding boss at [2..12, 15..25] enters the 5 mm chamfer zone along x = 0.
    let intruding_boss = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 20.,
        hi: 35.,
        outline: Loop {
            pieces: vec![
                Piece::line([2., 15.], [12., 15.]),
                Piece::line([12., 15.], [12., 25.]),
                Piece::line([12., 25.], [2., 25.]),
                Piece::line([2., 25.], [2., 15.]),
            ],
        },
        voids: Vec::new(),
        named: None,
    };
    let mut block = Block {
        solids: vec![base.clone(), safe_boss, intruding_boss.clone()],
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
        edges: vec![
            Edges {
                convex: true,
                round: false,
                along: 5.,
                across: 5.,
                runs: vec![Run {
                    axis: Axis::Z,
                    height: 20.,
                    up: true,
                    pieces: base.outline.pieces.clone(),
                    rim_of: Some(0),
                }],
            },
            Edges {
                convex: true,
                round: true,
                along: 1.,
                across: 1.,
                runs: vec![Run {
                    axis: Axis::Z,
                    height: 35.,
                    up: true,
                    pieces: intruding_boss.outline.pieces.clone(),
                    rim_of: Some(2),
                }],
            },
        ],
        cuts: Vec::new(),
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo: [0., 0., 0.],
        hi: [40., 40., 35.],
    };
    promote_post_edge_bosses(&mut block);
    // base + safe_boss stay in solids; intruding_boss moves to cuts with lo extended by 5 mm.
    assert_eq!(block.solids.len(), 2);
    assert_eq!(block.cuts.len(), 1);
    assert!((block.cuts[0].lo - 15.).abs() < 1e-9);
    assert!((block.cuts[0].hi - 35.).abs() < 1e-9);
    // Base's chamfer stays in edges[0] (rim_of Some(0)); intruding_boss's round moves to
    // cut_edges[0] with remapped rim_of Some(2) (= solids.len() + 0).
    assert_eq!(block.edges.len(), 1);
    assert_eq!(block.edges[0].runs[0].rim_of, Some(0));
    assert_eq!(block.cut_edges.len(), 1);
    assert_eq!(block.cut_edges[0].runs[0].rim_of, Some(2));
    // Point inside the chamfer zone [z=19] AND inside intruding_boss [x=3, y=20] is solid!
    assert_eq!(block.holds([3., 20., 19.]), Some(true));
    // Point inside the chamfer zone [z=19] OUTSIDE intruding_boss [x=3, y=5] is chamfered!
    assert_eq!(block.holds([3., 5., 19.]), Some(false));
}

#[test]
fn promote_post_edge_bosses_handles_flush_boss_solids0_shared_run_and_concave_base() {
    let base = box_prism(Axis::Z, 0., 10., 40.);
    // Tall boss at x in [30, 40], y in [10, 30] flush with base's +x boundary on a 1 mm
    // chamfer, placed at `solids[0]` (as happens when a boss has larger volume than a thin
    // base plate).
    let flush_boss = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 10.,
        hi: 60.,
        outline: Loop {
            pieces: vec![
                Piece::line([30., 10.], [40., 10.]),
                Piece::line([40., 10.], [40., 30.]),
                Piece::line([40., 30.], [30., 30.]),
                Piece::line([30., 30.], [30., 10.]),
            ],
        },
        voids: Vec::new(),
        named: None,
    };
    let safe_boss = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 10.,
        hi: 60.,
        outline: Loop {
            pieces: vec![
                Piece::line([10., 10.], [20., 10.]),
                Piece::line([20., 10.], [20., 20.]),
                Piece::line([20., 20.], [10., 20.]),
                Piece::line([10., 20.], [10., 10.]),
            ],
        },
        voids: Vec::new(),
        named: None,
    };
    let mut block = Block {
        solids: vec![flush_boss.clone(), base.clone(), safe_boss.clone()],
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
        edges: vec![
            // Concave base fillet at z = 10 on flush_boss's inner x = 30 edge.
            Edges {
                convex: false,
                round: true,
                along: 1.,
                across: 1.,
                runs: vec![Run {
                    axis: Axis::Z,
                    height: 10.,
                    up: true,
                    pieces: vec![Piece::line([30., 30.], [30., 10.])],
                    rim_of: None,
                }],
            },
            // 1 mm convex chamfer on base's top cap (rim_of = Some(1)).
            Edges {
                convex: true,
                round: false,
                along: 1.,
                across: 1.,
                runs: vec![Run {
                    axis: Axis::Z,
                    height: 10.,
                    up: true,
                    pieces: base.outline.pieces.clone(),
                    rim_of: Some(1),
                }],
            },
            // Shared partial `rim_of: None` run at z = 60 covering one edge of flush_boss
            // and one edge of safe_boss.
            Edges {
                convex: true,
                round: true,
                along: 1.,
                across: 1.,
                runs: vec![Run {
                    axis: Axis::Z,
                    height: 60.,
                    up: true,
                    pieces: vec![
                        Piece::line([30., 10.], [40., 10.]),
                        Piece::line([10., 10.], [20., 10.]),
                    ],
                    rim_of: None,
                }],
            },
        ],
        cuts: Vec::new(),
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo: [0., 0., 0.],
        hi: [40., 40., 60.],
    };
    promote_post_edge_bosses(&mut block);
    // flush_boss (originally solids[0]) moved to cuts[0]; base + safe_boss stayed.
    assert_eq!(block.solids.len(), 2);
    assert_eq!(block.cuts.len(), 1);
    assert!((block.cuts[0].lo - 9.).abs() < 1e-9);
    // Base's chamfer remapped from Some(1) -> Some(0); shared z=60 run split so safe_boss's
    // piece stayed in edges and flush_boss's piece moved to cut_edges; concave base fillet
    // at z=10 also moved to cut_edges and is sorted before convex cut_edges.
    assert_eq!(block.edges.len(), 2);
    assert_eq!(block.edges[0].runs[0].rim_of, Some(0));
    assert_eq!(block.edges[1].runs[0].pieces.len(), 1);
    assert_eq!(block.edges[1].runs[0].pieces[0].start, [10., 10.]);
    assert_eq!(block.cut_edges.len(), 2);
    assert!(!block.cut_edges[0].convex);
    assert!(block.cut_edges[1].convex);
    assert_eq!(block.cut_edges[1].runs[0].pieces.len(), 1);
    assert_eq!(block.cut_edges[1].runs[0].pieces[0].start, [30., 10.]);
    // Merging additional cut_edges preserves promoted-boss cut_edges and concave-first order.
    merge_edges(
        &mut block.cut_edges,
        vec![Edges {
            convex: true,
            round: true,
            along: 1.,
            across: 1.,
            runs: vec![Run {
                axis: Axis::Z,
                height: 60.,
                up: true,
                pieces: vec![Piece::line([40., 10.], [40., 30.])],
                rim_of: None,
            }],
        }],
    );
    assert_eq!(block.cut_edges.len(), 2);
    assert!(!block.cut_edges[0].convex);
    assert_eq!(block.cut_edges[1].runs.len(), 2);
}

#[test]
fn clip_straight_rim_piece_clips_short_fillet_and_preserves_disjoint_collinear_piece() {
    // Short 20 mm concave fillet on a 100 mm wall: midpoint moves from 50 -> 10.
    let tall = Piece::line([0., 0.], [0., 100.]);
    let clipped = clip_straight_rim_piece(tall, &[[0., 0.], [0., 20.]], |_| false);
    assert_eq!(clipped.start, [0., 0.]);
    assert_eq!(clipped.end, [0., 20.]);
    // Disjoint collinear piece [50, 70] must NOT collapse to zero length.
    let disjoint = Piece::line([0., 50.], [0., 70.]);
    let kept = clip_straight_rim_piece(disjoint, &[[0., 0.], [0., 20.]], |_| false);
    assert_eq!(kept.start, [0., 50.]);
    assert_eq!(kept.end, [0., 70.]);
    // Adjacent rim at y = 20 suppresses clipping at that end.
    let mitered =
        clip_straight_rim_piece(tall, &[[0., 0.], [0., 20.]], |q| (q[1] - 20.).abs() < 1.);
    assert_eq!(mitered.end, [0., 100.]);
}

#[test]
fn clip_arc_rim_piece_and_dedup_runs_work() {
    let full = Piece {
        start: [19., 0.],
        end: [19., 0.],
        bow: Some(crate::flat::Bow {
            centre: [0., 0.],
            ccw: true,
        }),
        curve: 0,
    };
    // Semicircular foot arc on the +X half of `r = 19` clips the full circle cleanly.
    let clipped = clip_arc_rim_piece(full, &[([0., -19.], [0., 19.], [19., 0.])]);
    assert_eq!(clipped.len(), 1);
    assert!(dist(clipped[0].at(0.5), [19., 0.]) < JOIN);
    assert!((clipped[0].sweep() - std::f64::consts::PI).abs() < 1e-6);

    // CW full circle clipped to -X semicircle preserves CW orientation.
    let cw_full = Piece {
        start: [19., 0.],
        end: [19., 0.],
        bow: Some(crate::flat::Bow {
            centre: [0., 0.],
            ccw: false,
        }),
        curve: 0,
    };
    let cw_clip = clip_arc_rim_piece(cw_full, &[([0., -19.], [0., 19.], [-19., 0.])]);
    assert_eq!(cw_clip.len(), 1);
    assert!(dist(cw_clip[0].at(0.5), [-19., 0.]) < JOIN);
    assert!((cw_clip[0].sweep() + std::f64::consts::PI).abs() < 1e-6);

    // Two split quarter-arcs on +X merge into one semicircle.
    let s = 19. * std::f64::consts::FRAC_1_SQRT_2;
    let q1 = ([0., -19.], [19., 0.], [s, -s]);
    let q2 = ([19., 0.], [0., 19.], [s, s]);
    let merged = clip_arc_rim_piece(full, &[q2, q1]);
    assert_eq!(merged.len(), 1);
    assert!(dist(merged[0].at(0.5), [19., 0.]) < JOIN);

    // Two opposing semicircles closing 360° keep the original full circle.
    let full_back = clip_arc_rim_piece(
        full,
        &[
            ([0., -19.], [0., 19.], [19., 0.]),
            ([0., 19.], [0., -19.], [-19., 0.]),
        ],
    );
    assert_eq!(full_back.len(), 1);
    assert!(crate::flat::near(full_back[0].start, full_back[0].end));

    // `push_dedup_run` merges identical un-named runs while preserving disjoint runs.
    let mut runs = Vec::new();
    let r1 = Run {
        axis: Axis::Z,
        height: 7.,
        up: true,
        pieces: clipped.clone(),
        rim_of: None,
    };
    let r2 = Run {
        axis: Axis::Z,
        height: 7.,
        up: true,
        pieces: vec![Piece::line([0., 0.], [10., 0.])],
        rim_of: None,
    };
    push_dedup_run(&mut runs, r1.clone());
    push_dedup_run(&mut runs, r1);
    push_dedup_run(&mut runs, r2);
    assert_eq!(runs.len(), 2);
    assert_eq!(runs[0].pieces.len(), 1);
}
