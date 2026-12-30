use super::*;
use crate::plan::{Body, Style};
use std::path::PathBuf;

fn load_fixture(name: &str) -> Solid {
    let path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(format!("tests/fixtures/{name}.step"));
    let bytes = std::fs::read(path).unwrap();
    Solid::new(quiddity::read_step(&bytes).unwrap())
}

#[test]
fn cancel_backtracks_removes_adjacent_and_wraparound_spurs() {
    let mut loop_edges = vec![(0, true), (1, true), (1, false), (2, true), (0, false)];
    crate::block::rims::cancel_backtracks(&mut loop_edges);
    assert_eq!(loop_edges, vec![(2, true)]);
}

#[test]
fn unrimmed_converts_rimmed_corners_and_refuses_tangent_stop() {
    let solid = load_fixture("rimmed_corners");
    let done = crate::block::rims::unrimmed("rimmed_corners", &solid, Style::Auto, None)
        .expect("rimmed_corners should convert via unrimmed");
    let Body::Block(b) = done.plan.body else {
        panic!("expected block body");
    };
    assert!(b.flush);
    let rounds: Vec<_> = b.edges.iter().chain(&b.cut_edges).collect();
    assert_eq!(rounds.len(), 1);
    assert!(rounds[0].round && rounds[0].convex);
    assert!((rounds[0].across - 1.5).abs() < 1e-6);

    let tangent = load_fixture("rimmed_tangent_stop");
    assert!(
        crate::block::rims::unrimmed("rimmed_tangent_stop", &tangent, Style::Auto, None).is_none()
    );

    // A plain multi-axis part without rims is skipped immediately by the quick gate.
    let plain = load_fixture("three_ways");
    assert!(crate::block::rims::unrimmed("three_ways", &plain, Style::Auto, None).is_none());
}

#[test]
fn promote_rimmed_holes_cuts_plain_rimmed_bores_before_cut_edges() {
    let mut blk = Block {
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
        cuts: Vec::new(),
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: vec![
            Holes {
                into: [0., 0., -1.],
                diameter: 6.,
                depth: None,
                counterbore: None,
                countersink: None,
                point: None,
                mouth: Mouth::Open,
                at: vec![[6., 10., 10.], [14., 10., 10.]],
            },
            Holes {
                into: [0., 0., -1.],
                diameter: 4.,
                depth: Some(5.),
                counterbore: None,
                countersink: Some([6., 90.]),
                point: None,
                mouth: Mouth::Open,
                at: vec![[10., 4., 10.]],
            },
        ],
        lo: [0., 0., 0.],
        hi: [20., 20., 10.],
    };

    let circle_run = |cx: f64, cy: f64, r: f64, height: f64, up: bool| RimRun {
        rim: Rim {
            up,
            convex: true,
            round: false,
            height,
            across: 0.5,
            along: 0.5,
            wall: 0,
        },
        axis: Axis::Z,
        pieces: vec![Piece {
            start: [cx + r, cy],
            end: [cx + r, cy],
            bow: Some(Bow {
                centre: [cx, cy],
                ccw: true,
            }),
            curve: 0,
        }],
        rim_of: None,
    };

    // Double-chamfered through bore at (6, 10); untouched plain hole at (14, 10); countersunk hole
    // at (10, 4).
    let runs = vec![
        circle_run(6., 10., 3., 10., true),
        circle_run(6., 10., 3., 0., false),
        circle_run(10., 4., 2., 10., true),
    ];
    crate::block::rims::promote_rimmed_holes(&mut blk, &runs);

    assert_eq!(blk.cuts.len(), 1);
    assert!(!blk.cuts[0].adds);
    assert_eq!(blk.cuts[0].axis, Axis::Z);
    assert!(blk.cuts[0].lo < 0. && blk.cuts[0].hi > 10.);
    // Untouched hole at (14, 10) and countersunk hole at (10, 4) remain in `blk.holes`.
    assert_eq!(blk.holes.len(), 2);
    assert_eq!(blk.holes[0].at, vec![[14., 10., 10.]]);
    assert_eq!(blk.holes[1].at, vec![[10., 4., 10.]]);
}
