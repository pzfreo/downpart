use super::*;

#[test]
fn loosened_guards_inset_walls_slanted_walls_and_curved_hair_extensions() {
    // 1. Thin inset wall x in [-92, -91] inside a full [-100, 100] × [0, 100] × [0, 100]
    //    part (with small corner anchors so solid.lo..hi spans the full 200 × 100 × 100 box).
    let part = brep_hexahedra(&[
        box_corners([-92., 0., 0.], [-91., 100., 100.]),
        box_corners([-100., 0., 0.], [-99., 2., 2.]),
        box_corners([99., 98., 98.], [100., 100., 100.]),
    ]);
    let solid = Solid::new(part);
    let checker = Checker::new(&solid);

    let wall = Prism {
        adds: true,
        axis: Axis::X,
        lo: -92.,
        hi: -91.,
        outline: rect_loop(0., 100., 0., 100.),
        voids: Vec::new(),
        named: None,
    };
    let anchor_lo = Prism {
        adds: true,
        axis: Axis::X,
        lo: -100.,
        hi: -99.,
        outline: rect_loop(0., 2., 0., 2.),
        voids: Vec::new(),
        named: None,
    };
    let anchor_hi = Prism {
        adds: true,
        axis: Axis::X,
        lo: 99.,
        hi: 100.,
        outline: rect_loop(98., 100., 98., 100.),
        voids: Vec::new(),
        named: None,
    };
    // Cut 0 starts at [50, 60] directly opposite the thin inset wall [-92, -91] (away from
    // the corner anchors). Extending lo -> -100 punches through the wall, while extending
    // hi -> 100 goes purely into open air (one-sided fallback).
    let one_sided_cut = Prism {
        adds: false,
        axis: Axis::X,
        lo: 50.,
        hi: 60.,
        outline: rect_loop(15., 19., 75., 79.),
        voids: Vec::new(),
        named: None,
    };
    // Cut 1 sits outside the wall's y range so extending both ends to [-100, 100] is valid.
    let open_cut = Prism {
        adds: false,
        axis: Axis::X,
        lo: 50.,
        hi: 60.,
        outline: rect_loop(110., 120., 75., 79.),
        voids: Vec::new(),
        named: None,
    };
    let block = Block {
        solids: vec![wall, anchor_lo, anchor_hi],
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
        cuts: vec![one_sided_cut, open_cut],
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo: [-100., 0., 0.],
        hi: [100., 100., 100.],
    };

    // Prove Checker::check alone misses the thin-wall punch-through on this geometry,
    // confirming this test genuinely exercises `extension_hits_material`.
    let mut punched = block.clone();
    punched.cuts[0].lo = -100.;
    punched.cuts[0].hi = 100.;
    assert!(
        checker.check(&punched).is_ok(),
        "sparse points should miss the 1 mm inset wall so loosened's guard is tested"
    );

    let out = checker.loosened(block);
    // One-sided fallback: lo stays at 50 (blocked by inset wall), hi extends to 100.
    assert!(
        (out.cuts[0].lo - 50.).abs() < JOIN,
        "lo={} hi={} at={:?} solid={:?}..{:?}",
        out.cuts[0].lo,
        out.cuts[0].hi,
        checker.at([-91.5, 17., 77.]),
        solid.lo,
        solid.hi
    );
    assert!((out.cuts[0].hi - 100.).abs() < JOIN);
    assert_eq!(out.holds([-91.5, 17., 77.]), Some(true));

    // Open-air cut still extends across [-100, 100].
    assert!((out.cuts[1].lo - (-100.)).abs() < JOIN);
    assert!((out.cuts[1].hi - 100.).abs() < JOIN);

    // 2. Slanted 45-degree diagonal wall (x - y in [-1, 1], spanning x,y in [0, 100]):
    //    its AABB covers the whole [0, 100] span so fixed axial fractions miss it.
    let slant_hex = [
        [1., 0., 0.],
        [100., 99., 0.],
        [99., 100., 0.],
        [0., 1., 0.],
        [1., 0., 100.],
        [100., 99., 100.],
        [99., 100., 100.],
        [0., 1., 100.],
    ];
    let slant_part = brep_hexahedra(&[slant_hex]);
    let slant_solid = Solid::new(slant_part);
    let slant_checker = Checker::new(&slant_solid);
    let slant_prism = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 0.,
        hi: 100.,
        outline: Loop {
            pieces: vec![
                Piece::line([1., 0.], [100., 99.]),
                Piece::line([100., 99.], [99., 100.]),
                Piece::line([99., 100.], [0., 1.]),
                Piece::line([0., 1.], [1., 0.]),
            ],
        },
        voids: Vec::new(),
        named: None,
    };
    // X-cut at x in [90, 100], y in [34.5, 36.5], z in [11, 13] misses the diagonal at
    // [90, 100], while extending lo -> 0 punches through the 45-degree wall near x = 35.5.
    let slant_cut = Prism {
        adds: false,
        axis: Axis::X,
        lo: 90.,
        hi: 100.,
        outline: rect_loop(34.5, 36.5, 11., 13.),
        voids: Vec::new(),
        named: None,
    };
    let slant_block = Block {
        solids: vec![slant_prism],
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
        cuts: vec![slant_cut],
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo: [0., 0., 0.],
        hi: [100., 100., 100.],
    };
    let mut slant_punched = slant_block.clone();
    slant_punched.cuts[0].lo = 0.;
    assert!(
        slant_checker.check(&slant_punched).is_ok(),
        "sparse points should miss the narrow 45-degree wall intersection"
    );
    let slant_out = slant_checker.loosened(slant_block);
    // It goes on a little into the open, and nowhere near the wall.
    assert!((slant_out.cuts[0].lo - 89.).abs() < JOIN);
    assert_eq!(slant_out.holds([35.5, 35.5, 12.]), Some(true));

    // 3. Loop 2 (`hair > 1e-6`, ±1 mm extension): a thin 0.4 mm wall at x in [49.2, 49.6]
    //    sits inside the -1.0 mm step from lo = 50.0, while hi = 100.0 is open.
    let hair_part = brep_hexahedra(&[
        box_corners([49.2, 0., 0.], [49.6, 100., 100.]),
        box_corners([0., 0., 0.], [1., 2., 2.]),
        box_corners([99., 98., 98.], [100., 100., 100.]),
    ]);
    let hair_solid = Solid::new(hair_part);
    let mut hair_checker = Checker::new(&hair_solid);
    hair_checker.hair = 0.005;
    let hair_block = Block {
        solids: vec![
            Prism {
                adds: true,
                axis: Axis::X,
                lo: 49.2,
                hi: 49.6,
                outline: rect_loop(0., 100., 0., 100.),
                voids: Vec::new(),
                named: None,
            },
            Prism {
                adds: true,
                axis: Axis::X,
                lo: 0.,
                hi: 1.,
                outline: rect_loop(0., 2., 0., 2.),
                voids: Vec::new(),
                named: None,
            },
            Prism {
                adds: true,
                axis: Axis::X,
                lo: 99.,
                hi: 100.,
                outline: rect_loop(98., 100., 98., 100.),
                voids: Vec::new(),
                named: None,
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
        cuts: vec![Prism {
            adds: false,
            axis: Axis::X,
            lo: 50.,
            hi: 100.,
            outline: rect_loop(15., 19., 75., 79.),
            voids: Vec::new(),
            named: None,
        }],
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo: [0., 0., 0.],
        hi: [100., 100., 100.],
    };
    let mut hair_punched = hair_block.clone();
    hair_punched.cuts[0].lo = 49.;
    assert!(
        hair_checker.check(&hair_punched).is_ok(),
        "sparse points should miss the 0.4 mm wall inside the 1 mm hair step"
    );
    let hair_out = hair_checker.loosened(hair_block);
    // Loop 2 must NOT step lo from 50 -> 49 through the 0.4 mm wall, but DOES step hi 100 -> 101.
    assert!((hair_out.cuts[0].lo - 50.).abs() < JOIN);
    assert!((hair_out.cuts[0].hi - 101.).abs() < JOIN);
    assert_eq!(hair_out.holds([49.4, 17., 77.]), Some(true));
}

#[test]
fn wrong_opening_catches_phantom_protrusion_and_try_extend_boss_guards_cuts() {
    // Build a real 20x20x10 solid box `[0..20, 0..20, 0..10]` so `Checker` classifies exact
    // inside/outside points.
    let part = brep_hexahedra(&[[
        [0., 0., 0.],
        [20., 0., 0.],
        [20., 20., 0.],
        [0., 20., 0.],
        [0., 0., 10.],
        [20., 0., 10.],
        [20., 20., 10.],
        [0., 20., 10.],
    ]]);
    let solid = Solid::new(part);
    let checker = Checker::new(&solid);
    let base = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 0.,
        hi: 10.,
        outline: rect_loop(0., 20., 0., 20.),
        voids: Vec::new(),
        named: None,
    };
    let make_block = |cuts: Vec<Prism>| Block {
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
        lo: [0., 0., 0.],
        hi: [20., 20., 10.],
    };

    // Candidate A (clean buried boss) vs Candidate B (protrudes out to z = 14).
    let clean_boss = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 5.,
        hi: 10.,
        outline: rect_loop(6., 14., 6., 14.),
        voids: Vec::new(),
        named: None,
    };
    let phantom_boss = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 5.,
        hi: 14.,
        outline: rect_loop(6., 14., 6., 14.),
        voids: Vec::new(),
        named: None,
    };
    let b_clean = make_block(vec![clean_boss.clone()]);
    let b_phantom = make_block(vec![phantom_boss.clone()]);
    assert_eq!(
        checker.wrong_opening(
            &checker.marked(b_clean.clone(), None),
            std::slice::from_ref(&clean_boss),
            100
        ),
        0
    );
    // `wrong_opening` detects the protrusion above z = 10 and honors early-exit `limit = 0`.
    assert!(
        checker.wrong_opening(
            &checker.marked(b_phantom.clone(), None),
            std::slice::from_ref(&phantom_boss),
            100
        ) > 0
    );
    assert_eq!(
        checker.wrong_opening(&checker.marked(b_phantom.clone(), None), &[phantom_boss], 0),
        1
    );

    // `try_extend_boss` extends `clean_boss.lo` from 5 -> 4 (buried inside the 0..10 box),
    // even when a coaxial hole exists in `block.holes`, because buriedness checks pre-`cuts[i]`.
    let mut b_ext = make_block(vec![clean_boss.clone()]);
    assert!(checker.try_extend_boss(&mut b_ext, 0, false, 1.0));
    assert!((b_ext.cuts[0].lo - 4.0).abs() < JOIN);

    // Extending `hi` from 10 -> 11 pokes outside the box and MUST be rejected.
    assert!(!checker.try_extend_boss(&mut b_ext, 0, true, 1.0));
    assert!((b_ext.cuts[0].hi - 10.0).abs() < JOIN);

    // If an earlier subtractive cut removes `z in [3, 5]`, `try_extend_boss` MUST NOT extend
    // `lo` from 5 -> 4 into that earlier cut (pre-`cuts[i]` is empty there).
    let earlier_cut = Prism {
        adds: false,
        axis: Axis::Z,
        lo: 3.,
        hi: 5.,
        outline: rect_loop(8., 12., 8., 12.),
        voids: Vec::new(),
        named: None,
    };
    let mut b_cut = make_block(vec![earlier_cut, clean_boss]);
    assert!(!checker.try_extend_boss(&mut b_cut, 1, false, 1.0));
    assert!((b_cut.cuts[1].lo - 5.0).abs() < JOIN);
}

#[test]
fn loosened_snaps_buried_cut_and_boss_ends_to_clean_integers() {
    // 1. Cut snapping: a 20x20x10 box `[0..20, 0..20, 0..10]` with a through-cut slot
    // `[8..12, 8..12]` starting slightly off-integer at `lo = 0.00002`, `hi = 10.4`
    // (and a thin sibling box at z in [-1.2..-0.8] for fallback testing).
    let rect_loop = |x0: f64, x1: f64, y0: f64, y1: f64| Loop {
        pieces: vec![
            Piece::line([x0, y0], [x1, y0]),
            Piece::line([x1, y0], [x1, y1]),
            Piece::line([x1, y1], [x0, y1]),
            Piece::line([x0, y1], [x0, y0]),
        ],
    };
    let box_part = brep_hexahedra(&[[
        [0., 0., 0.],
        [20., 0., 0.],
        [20., 20., 0.],
        [0., 20., 0.],
        [0., 0., 10.],
        [20., 0., 10.],
        [20., 20., 10.],
        [0., 20., 10.],
    ]]);
    let solid = Solid::new(box_part);
    let mut checker = Checker::new(&solid);
    checker.hair = 1e-4; // enable cut loosening on planar box
    let base = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 0.,
        hi: 10.,
        outline: rect_loop(0., 20., 0., 20.),
        voids: Vec::new(),
        named: None,
    };
    let make_block = |cuts: Vec<Prism>| Block {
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
        lo: [0., 0., 0.],
        hi: [20., 20., 10.],
    };
    // Non-integer cut outside the box (`x in [22..26], z in [-0.4..10.5]`) snaps cleanly to
    // integers `lo = -1.0` (from `-0.4`, delta -0.6) and `hi = 11.0` (from `10.5`, delta +0.5).
    let free_cut = Prism {
        adds: false,
        axis: Axis::Z,
        lo: -0.4,
        hi: 10.5,
        outline: rect_loop(22., 26., 8., 12.),
        voids: Vec::new(),
        named: None,
    };
    let loosened = checker.loosened(make_block(vec![free_cut]));
    assert!((loosened.cuts[0].lo - (-1.0)).abs() < 1e-9);
    assert!((loosened.cuts[0].hi - 11.0).abs() < 1e-9);

    // Cut at `lo = 10.4` above the box (z in [0..10]): integer snap `(10.4 - 0.5).floor() = 9.0`
    // would cut into the box [0..10], so it must NOT snap to 9.0 (falls back cleanly, and
    // `plain = 9.4` also hits the box, leaving `lo = 10.4` intact while `hi = 15.4` snaps to `16.0`).
    let above_cut = Prism {
        adds: false,
        axis: Axis::Z,
        lo: 10.4,
        hi: 15.4,
        outline: rect_loop(8., 12., 8., 12.),
        voids: Vec::new(),
        named: None,
    };
    let above_out = checker.loosened(make_block(vec![above_cut]));
    assert!((above_out.cuts[0].lo - 10.4).abs() < 1e-9);
    assert!((above_out.cuts[0].hi - 16.0).abs() < 1e-9);

    // 2. Boss snapping on a curved-surface solid: buried `lo = 5.4` inside `[0..10]` snaps
    // cleanly to `lo = 4.0` (step 1.4 <= 0.5 * deep) when `deep = 4.6`, and falls back to
    // small step when `deep = 0.8` (`0.5 * deep = 0.4 < snap_step`).
    use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Part, Solid as BrepSolid};
    use quiddity::kernel::geom::{Curve, Frame, Surface};
    // Clone the 20x20x10 box and attach a tiny non-planar face outside `[8..12]` so
    // `has_curved_surface` is true while `lo = 5.4` has no planar cap.
    let mut curved_part = brep_hexahedra(&[[
        [0., 0., 0.],
        [20., 0., 0.],
        [20., 20., 0.],
        [0., 20., 0.],
        [0., 0., 10.],
        [20., 0., 10.],
        [20., 20., 10.],
        [0., 20., 10.],
    ]]);
    let e_dummy = curved_part.edges.len();
    let cf = Frame::new([0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
    curved_part.edges.push(Edge::new(
        Curve::Line {
            origin: [0., 0., 0.],
            dir: [0., 0., 1.],
        },
        [0., 0., 0.],
        [0., 0., 1.],
        (0, 1),
        true,
        vec![[0., 0., 0.], [0., 0., 1.]],
    ));
    curved_part.faces.push(Face::new(
        Surface::Cylinder {
            frame: cf,
            radius: 0.1,
        },
        vec![BrepLoop::new(vec![(e_dummy, true)])],
    ));
    let curved_solid = Solid::new(Part::new(
        curved_part.faces,
        curved_part.edges,
        vec![BrepSolid::new(vec![0, 1, 2, 3, 4, 5])],
    ));
    let curved_checker = Checker::new(&curved_solid);

    let tall_boss = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 5.4,
        hi: 10.0,
        outline: rect_loop(8., 12., 8., 12.),
        voids: Vec::new(),
        named: None,
    };
    let out_tall = curved_checker.loosened(make_block(vec![tall_boss]));
    assert!((out_tall.cuts[0].lo - 4.0).abs() < 1e-9);

    let thin_boss = Prism {
        adds: true,
        axis: Axis::Z,
        lo: 9.2,
        hi: 10.0,
        outline: rect_loop(8., 12., 8., 12.),
        voids: Vec::new(),
        named: None,
    };
    let out_thin = curved_checker.loosened(make_block(vec![thin_boss]));
    // `deep = 0.8`, `0.5 * deep = 0.4 < snap_step = 1.2` -> falls back to `0.4` (`lo = 8.8`).
    assert!((out_thin.cuts[0].lo - 8.8).abs() < 1e-9);
}
