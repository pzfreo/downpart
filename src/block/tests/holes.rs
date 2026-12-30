use super::*;

#[test]
fn settle_marks_hole_covered_when_material_stands_above_prism_end() {
    let sq = |half: f64| Loop {
        pieces: vec![
            Piece::line([-half, -half], [half, -half]),
            Piece::line([half, -half], [half, half]),
            Piece::line([half, half], [-half, half]),
            Piece::line([-half, half], [-half, -half]),
        ],
    };
    // Lower plate at z = [0, 6] underneath an upper roof at z = [50, 58].
    let b = Block {
        solids: vec![
            Prism {
                adds: true,
                axis: Axis::Z,
                lo: 0.,
                hi: 6.,
                outline: sq(30.),
                voids: Vec::new(),
                named: None,
            },
            Prism {
                adds: true,
                axis: Axis::Z,
                lo: 50.,
                hi: 58.,
                outline: sq(30.),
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
        cuts: Vec::new(),
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo: [-30., -30., 0.],
        hi: [30., 30., 58.],
    };
    let mut h = Holes {
        mouth: Mouth::Open,
        into: [0., 0., -1.],
        at: vec![[0., 0., 6.]],
        diameter: 10.,
        depth: Some(-6.),
        counterbore: None,
        countersink: None,
        point: None,
    };
    settle(&mut h, &b);
    assert_eq!(
        h.mouth,
        Mouth::Covered,
        "a through-hole on a prism face underneath overhanging material must be Covered"
    );
    assert!(h.depth.is_some());

    // When countersink/point is present under an overhang, preserve `Mouth::End` with an
    // explicit depth rather than dropping countersink/point via `Mouth::Covered`.
    let mut h_cs = Holes {
        mouth: Mouth::Open,
        into: [0., 0., -1.],
        at: vec![[0., 0., 6.]],
        diameter: 10.,
        depth: Some(-6.),
        counterbore: None,
        countersink: Some([16., 90.]),
        point: None,
    };
    settle(&mut h_cs, &b);
    assert_eq!(h_cs.mouth, Mouth::End { of: 0, up: true });
    assert_eq!(h_cs.depth, Some(6.));
}
