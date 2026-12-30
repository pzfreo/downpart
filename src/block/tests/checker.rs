use super::*;

#[test]
fn checker_rejects_phantom_material_outside_solid_bbox() {
    let cube = brep_hexahedra(&[[
        [0., 0., 0.],
        [10., 0., 0.],
        [10., 10., 0.],
        [0., 10., 0.],
        [0., 0., 10.],
        [10., 0., 10.],
        [10., 10., 10.],
        [0., 10., 10.],
    ]]);
    let solid = Solid::new(cube);
    let checker = Checker::new(&solid);
    // Loft matches [0, 10]^3 inside the box but extends a phantom nose out to x = 25,
    // cut only on x = [10, 15] so a floating piece stays at x = [15, 25] (> 1 mm outside).
    let phantom = Block {
        solids: Vec::new(),
        lofts: vec![Loft {
            axis: Axis::Z,
            lo: 0.,
            hi: 10.,
            bottom: vec![[0., 0.], [25., 0.], [25., 10.], [0., 10.]],
            top: vec![[0., 0.], [25., 0.], [25., 10.], [0., 10.]],
        }],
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
            axis: Axis::Z,
            lo: -1.,
            hi: 11.,
            outline: Loop {
                pieces: vec![
                    Piece::line([10., -1.], [15., -1.]),
                    Piece::line([15., -1.], [15., 11.]),
                    Piece::line([15., 11.], [10., 11.]),
                    Piece::line([10., 11.], [10., -1.]),
                ],
            },
            voids: Vec::new(),
            named: None,
        }],
        cut_edges: Vec::new(),
        turned: Vec::new(),
        holes: Vec::new(),
        lo: [0., 0., 0.],
        hi: [10., 10., 10.],
    };
    assert!(
        checker.check(&phantom).is_err(),
        "Checker::check must reject phantom additive material beyond solid.lo..hi + 1 mm"
    );
}

/// Near a ball's pole the original's answer can be wrong, and a difference mustn't rest on that.
#[test]
fn a_difference_beside_a_pole_is_asked_about_twice() {
    let path = format!(
        "{}/tests/fixtures/leaning_ball.step",
        env!("CARGO_MANIFEST_DIR")
    );
    let solid = Solid::new(quiddity::read_step(&std::fs::read(path).unwrap()).unwrap());
    let checker = Checker::new(&solid);
    let (centre, z, radius) = solid
        .part
        .faces
        .iter()
        .find_map(|f| match &f.surface {
            Surface::Sphere { frame, radius } => Some((frame.origin, frame.z, *radius)),
            _ => None,
        })
        .unwrap();
    let (x, y) = square_to(z);
    let (mut hasty, mut careful, mut sure) = (0, 0, 0);
    for k in 0..6000 {
        let (s, c) = (f64::from(k) * 2.399_963).sin_cos();
        let lean = 0.05 * f64::from(k % 97 + 1) / 97. / radius;
        let off = if k % 2 == 0 { 2e-4 } else { -2e-4 };
        let d = add(
            scale(z, lean.cos()),
            scale(add(scale(x, c), scale(y, s)), lean.sin()),
        );
        let p = along(centre, d, radius + off);
        let inside = Some(off < 0.);
        hasty += usize::from(checker.at(p).is_some_and(|i| Some(i) != inside));
        let answer = checker.surely_at(p);
        careful += usize::from(answer.is_some() && answer != inside);
        sure += usize::from(answer == inside);
    }
    assert!(hasty > 0, "the workaround isn't needed any more");
    assert_eq!(careful, 0);
    assert!(sure > 5000, "{sure}");
}

/// A cone's tip can't be asked about, but the rest of it still says when a plan is wrong.
#[test]
fn a_turned_outline_that_is_a_little_off_is_refused() {
    use crate::profile::{Profile, Segment, Shape, Side};
    let path = format!(
        "{}/tests/fixtures/sharp_cone.step",
        env!("CARGO_MANIFEST_DIR")
    );
    let solid = Solid::new(quiddity::read_step(&std::fs::read(path).unwrap()).unwrap());
    let checker = Checker::new(&solid);
    let (end, way, wide, lean) = solid
        .part
        .faces
        .iter()
        .find_map(|f| match &f.surface {
            Surface::Cone {
                frame,
                radius,
                semi_angle,
            } => Some((frame.origin, frame.z, *radius, *semi_angle)),
            _ => None,
        })
        .unwrap();
    let long = wide / lean.tan();
    let cone = |tip: f64, wide: f64| {
        let side = |shape, side, start, end| Segment {
            shape,
            side,
            start,
            end,
            face: 0,
        };
        Profile {
            segments: vec![
                side(Shape::Cone, Side::Outside, [-long + tip, 0.], [0., wide]),
                side(Shape::Shoulder, Side::Shoulder, [0., wide], [0., 0.]),
            ],
        }
    };
    let right = |tip: f64, by: f64| checker.is_turned(way, end, &cone(tip, wide + by)).is_ok();
    assert!(right(0., 0.));
    for (tip, by) in [(0.01, 0.), (-0.01, 0.), (0., 0.002), (0., -0.002)] {
        assert!(!right(tip, by), "{tip} {by}");
    }
}

/// What is remembered from one point to the next changes no answer, and the quick answer is only
/// another where there is none.
#[test]
fn what_is_known_of_edges_changes_no_answer() {
    let (mut doubted, mut sure) = (0, 0);
    for name in ["shell_window", "touching_posts", "side_bevel", "plate"] {
        let file = format!("{}/tests/fixtures/{name}.step", env!("CARGO_MANIFEST_DIR"));
        let bytes = std::fs::read(file).unwrap();
        let solid = Solid::new(quiddity::read_step(&bytes).unwrap());
        let found = crate::recognised::read_bytes(name, bytes).unwrap();
        let (block, _) = crate::block::plan(&found, &solid).unwrap();
        let ends = Ends::default();
        for e in block.edges.iter().chain(&block.cut_edges) {
            for r in &e.runs {
                for at in r.pieces.iter().flat_map(|p| [p.start, p.end]) {
                    for k in 0..216 {
                        // At a few heights, so that much is asked again.
                        let by = [k % 6, k / 6 % 6, k / 36].map(|i| f64::from(i) * 0.37 - 0.93);
                        let q = [at[0] + by[0] * e.across, at[1] + by[1] * e.across];
                        let p = lift(r.axis, q, r.height + by[2] * e.along);
                        let fresh = block.holds(p);
                        assert_eq!(block.holds_by(p, &ends), fresh, "{name} {p:?}");
                        match fresh {
                            Some(_) => assert_eq!(block.guess(p, &ends).0, fresh, "{name} {p:?}"),
                            None => {
                                doubted += 1;
                                let (guess, sure) = block.guess(p, &ends);
                                assert!(guess.is_none() || !sure, "{name} {p:?}");
                            }
                        }
                        sure += usize::from(fresh.is_some());
                    }
                }
            }
        }
    }
    assert!(doubted > 100 && sure > 1000, "{doubted} {sure}");
}
