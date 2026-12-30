use super::*;

#[test]
fn fold_hollow_and_drawn_handle_hollow_bosses_annular_cuts_and_nested_islands() {
    let sq = |half: f64| Loop {
        pieces: vec![
            Piece::line([-half, -half], [half, -half]),
            Piece::line([half, -half], [half, half]),
            Piece::line([half, half], [-half, half]),
            Piece::line([-half, half], [-half, -half]),
        ],
    };
    let mk = |adds: bool, lo: f64, hi: f64, half: f64| Prism {
        adds,
        axis: Axis::Z,
        lo,
        hi,
        outline: sq(half),
        voids: Vec::new(),
        named: None,
    };

    // 1. Hollow additive boss with shallower bore on curved base folds into one Prism with 1 void.
    let boss = vec![mk(true, 0., 20., 10.), mk(false, 3., 20., 5.)];
    let folded = fold_hollow(&boss).expect("hollow boss should fold");
    assert_eq!(folded.len(), 1);
    assert!(folded[0].adds);
    assert_eq!(folded[0].voids.len(), 1);
    assert!(!folded[0].is_bend());
    // Material already present inside the void (before = true) is preserved, while the
    // ring wall adds material (before = false -> true).
    assert!(drawn(&folded, [0., 0., 10.], true));
    assert!(!drawn(&folded, [0., 0., 10.], false));
    assert!(drawn(&folded, [8., 0., 10.], false));
    assert!(!folded[0].same(&boss[0]));

    // 2. Annular subtractive cut (outer cut + inner island) folds into one hollow cut
    //    that leaves existing material inside the island untouched.
    let groove = vec![mk(false, 10., 15., 10.), mk(true, 10., 15., 6.)];
    let folded_g = fold_hollow(&groove).expect("annular groove should fold");
    assert_eq!(folded_g.len(), 1);
    assert!(!folded_g[0].adds);
    assert_eq!(folded_g[0].voids.len(), 1);
    assert!(drawn(&folded_g, [0., 0., 12.], true));
    assert!(!drawn(&folded_g, [8., 0., 12.], true));

    // 3. Concentric 3-ring nesting (outer + bore + inner pin) must NOT fold and drop the pin.
    let rings3 = vec![
        mk(true, 0., 10., 12.),
        mk(false, 0., 10., 8.),
        mk(true, 0., 10., 3.),
    ];
    assert!(fold_hollow(&rings3).is_none());

    // 4. Duplicate inner bore slabs (split across an intersecting feature) deduplicate cleanly.
    let split_bore = vec![
        mk(true, 0., 20., 10.),
        mk(false, 0., 4., 5.),
        mk(false, 16., 20., 5.),
    ];
    let folded_s = fold_hollow(&split_bore).expect("split bore should fold");
    assert_eq!(folded_s.len(), 1);
    assert_eq!(folded_s[0].voids.len(), 1);

    // 5. Partial overlap / boundary-crossing inner loop must NOT fold into `voids`.
    let crossing = Loop {
        pieces: vec![
            Piece::line([5., -2.], [15., -2.]),
            Piece::line([15., -2.], [15., 2.]),
            Piece::line([15., 2.], [5., 2.]),
            Piece::line([5., 2.], [5., -2.]),
        ],
    };
    let cross_boss = vec![
        mk(true, 0., 10., 10.),
        Prism {
            adds: false,
            axis: Axis::Z,
            lo: 0.,
            hi: 10.,
            outline: crossing,
            voids: Vec::new(),
            named: None,
        },
    ];
    assert!(fold_hollow(&cross_boss).is_none());

    // 6. Reversed order (inner before outer) must NOT fold.
    let reversed = vec![mk(false, 0., 10., 5.), mk(true, 0., 10., 10.)];
    assert!(fold_hollow(&reversed).is_none());

    // 7. Coaxial different-size bores (counterbore + bore) must NOT merge nested voids.
    let cbore = vec![
        mk(true, 0., 20., 10.),
        mk(false, 16., 20., 7.),
        mk(false, 0., 20., 4.),
    ];
    assert!(fold_hollow(&cbore).is_none());

    // 8. `Prism::same` enforces 1-to-1 multiset equality on `voids`.
    let mut p_aa = mk(true, 0., 10., 10.);
    p_aa.voids = vec![sq(3.), sq(3.)];
    let mut p_ab = mk(true, 0., 10., 10.);
    p_ab.voids = vec![sq(3.), sq(4.)];
    assert!(!p_aa.same(&p_ab));
    assert!(!p_ab.same(&p_aa));

    // 9. `settle` accepts a hole on an annular end face and rejects one inside or grazing the void.
    let mut hollow_blk = Block {
        solids: folded.clone(),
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
        lo: [-10., -10., 0.],
        hi: [10., 10., 20.],
    };
    let mk_hole = |at: V3| Holes {
        mouth: Mouth::Open,
        into: [0., 0., -1.],
        at: vec![at],
        diameter: 2.,
        depth: Some(5.),
        counterbore: None,
        countersink: None,
        point: None,
    };
    let mut on_ring = mk_hole([7.5, 0., 20.]);
    settle(&mut on_ring, &hollow_blk);
    assert_eq!(on_ring.mouth, Mouth::End { of: 0, up: true });

    let mut in_void = mk_hole([0., 0., 20.]);
    settle(&mut in_void, &hollow_blk);
    assert_eq!(in_void.mouth, Mouth::Open);

    let mut grazing_void = mk_hole([5.2, 0., 20.]);
    settle(&mut grazing_void, &hollow_blk);
    assert_eq!(grazing_void.mouth, Mouth::Open);

    // 10. `has_tangent_edge_conflict` inspects `Prism::voids` rims (rounded-rect void).
    let void_rounded = Loop {
        pieces: vec![
            Piece::line([-2., -3.], [2., -3.]),
            Piece {
                start: [2., -3.],
                end: [3., -2.],
                bow: Some(Bow {
                    centre: [2., -2.],
                    ccw: true,
                }),
                curve: 0,
            },
            Piece::line([3., -2.], [3., 2.]),
            Piece {
                start: [3., 2.],
                end: [2., 3.],
                bow: Some(Bow {
                    centre: [2., 2.],
                    ccw: true,
                }),
                curve: 0,
            },
            Piece::line([2., 3.], [-2., 3.]),
            Piece {
                start: [-2., 3.],
                end: [-3., 2.],
                bow: Some(Bow {
                    centre: [-2., 2.],
                    ccw: true,
                }),
                curve: 0,
            },
            Piece::line([-3., 2.], [-3., -2.]),
            Piece {
                start: [-3., -2.],
                end: [-2., -3.],
                bow: Some(Bow {
                    centre: [-2., -2.],
                    ccw: true,
                }),
                curve: 0,
            },
        ],
    };
    hollow_blk.solids[0].voids = vec![void_rounded.clone()];
    let conflict_edges = vec![
        Edges {
            convex: true,
            round: true,
            along: 0.5,
            across: 0.5,
            runs: vec![Run {
                axis: Axis::Z,
                height: 20.,
                up: true,
                pieces: vec![void_rounded.pieces[0]],
                rim_of: None,
            }],
        },
        Edges {
            convex: true,
            round: true,
            along: 1.0,
            across: 1.0,
            runs: vec![Run {
                axis: Axis::Z,
                height: 20.,
                up: true,
                pieces: vec![void_rounded.pieces[2]],
                rim_of: None,
            }],
        },
    ];
    assert!(
        has_tangent_edge_conflict(&conflict_edges, hollow_blk.solids.iter()),
        "distinct edge sizes bridged by a G1 corner arc on a void rim must conflict"
    );

    // 7. Axially disjoint overlapping voids (e.g. lip + deck stacked on one outer outline)
    //    split the outer additive prism into one hollow prism per axial band.
    let stacked = vec![
        mk(true, -34., 0., 20.),
        mk(false, -34., -6., 18.),
        mk(false, -6., 0., 12.),
    ];
    let bands = fold_hollow(&stacked).expect("axially disjoint voids should split bands");
    assert_eq!(bands.len(), 2);
    assert!((bands[0].lo + 34.).abs() < 1e-9 && (bands[0].hi + 6.).abs() < 1e-9);
    assert_eq!(bands[0].voids.len(), 1);
    assert!((bands[1].lo + 6.).abs() < 1e-9 && bands[1].hi.abs() < 1e-9);
    assert_eq!(bands[1].voids.len(), 1);
    // Existing material inside the inner void (r < 12) is preserved across both bands.
    assert!(drawn(&bands, [0., 0., -3.], true));
    assert!(!drawn(&bands, [0., 0., -3.], false));
    assert!(drawn(&bands, [15., 0., -3.], false));
    assert!(!drawn(&bands, [15., 0., -20.], false));
    assert!(drawn(&bands, [19., 0., -20.], false));

    // 8. Pre-existing `outer.voids` overlapping a child prism must NOT produce overlapping
    //    voids in any split band.
    let mut pre_voided = mk(true, 0., 20., 20.);
    pre_voided.voids = vec![sq(10.)];
    assert!(fold_hollow(&[pre_voided, mk(false, 0., 10., 14.)]).is_none());
}

#[test]
fn fold_hollow_leaves_out_what_touches() {
    let mk = |adds: bool, lo: f64, outline: Loop| Prism {
        adds,
        axis: Axis::Z,
        lo,
        hi: 10.,
        outline,
        voids: Vec::new(),
        named: None,
    };
    let round = |x: f64, y: f64, r: f64| Loop {
        pieces: vec![Piece {
            start: [x, y + r],
            end: [x, y + r],
            bow: Some(Bow {
                centre: [x, y],
                ccw: true,
            }),
            curve: 0,
        }],
    };
    let pocket = |lo: f64| {
        let p = [[-20., -10.], [-20., 10.], [20., 10.], [20., -10.]];
        let pieces = (0..4).map(|i| Piece::line(p[i], p[(i + 1) % 4])).collect();
        mk(false, lo, Loop { pieces })
    };
    let post = |x: f64, y: f64, r: f64| mk(true, 0., round(x, y, r));
    // How many outlines are folded in, and how many stay on their own.
    let folded = |posts: &[Prism]| {
        let all = [&[pocket(0.)], posts].concat();
        let out = fold_hollow(&all).unwrap_or(all);
        assert!(!out.iter().any(Prism::pinched));
        (out[0].voids.len(), out.len() - 1)
    };
    let free = post(0., 0., 3.);
    assert_eq!(folded(std::slice::from_ref(&free)), (1, 0));
    // Only the one on the wall stays out, in either order, since the next then touches nothing
    // that is folded in.
    let (wall, next) = (post(-17., 2., 3.), post(-9., 2., 5.));
    assert_eq!(folded(&[wall.clone(), next.clone(), free]), (2, 1));
    let far = post(12., 0., 3.);
    assert_eq!(folded(&[wall.clone(), next.clone(), far.clone()]), (2, 1));
    assert_eq!(folded(&[far, next, wall]), (2, 1));
    // A gap that is wider than a join is no touch.
    for (gap, want) in [(-5e-5, 0), (0., 0), (5e-5, 0), (1e-3, 2), (1e-2, 2)] {
        let pair = [post(-3., 0., 3.), post(3. + gap, 0., 3.)];
        assert_eq!(folded(&pair), (want, 2 - want), "{gap}");
        assert_eq!(folded(&[post(17. - gap, 0., 3.)]).0, want / 2, "{gap}");
    }
    // Nor does it matter where the touch is: here it's far from where either circle starts.
    for (gap, want) in [(0., 0), (5e-5, 0), (1e-3, 1)] {
        let c = (17. - gap) * 0.5f64.sqrt();
        let all = [mk(false, 0., round(0., 0., 20.)), post(c, c, 3.)];
        let out = fold_hollow(&all).unwrap_or(all.to_vec());
        assert_eq!(out[0].voids.len(), want, "{gap}");
    }
    // Voids that touch are no problem at different heights, where each has its own band.
    let mut low = mk(false, 0., round(-3., 0., 3.));
    low.hi = 5.;
    let mut body = pocket(0.);
    body.adds = true;
    let bands = fold_hollow(&[body, low, mk(false, 5., round(3., 0., 3.))]).unwrap();
    assert_eq!(bands.len(), 2);
    assert!(!bands.iter().any(Prism::pinched));
}
