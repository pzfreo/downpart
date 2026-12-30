use super::*;

fn polygon(points: &[P2]) -> Loop {
    let n = points.len();
    let pieces = (0..n).map(|i| Piece::line(points[i], points[(i + 1) % n]));
    Loop {
        pieces: pieces.collect(),
    }
}

#[test]
fn an_outline_that_crosses_itself_is_not_offered() {
    let l = [[0., 0.], [9., 0.], [9., 4.], [4., 4.], [4., 9.], [0., 9.]];
    assert!(!crosses(&polygon(&l)));
    assert!(crosses(&polygon(&[[0., 0.], [9., 9.], [9., 0.], [0., 9.]])));
    // It goes out along a line and comes back over it.
    let spike = [[0., 0.], [9., 0.], [5., 0.], [5., 5.], [0., 5.]];
    assert!(crosses(&polygon(&spike)));
    // Two stretches of one line apart from each other, and pieces listed backwards, are fine.
    let notched = [
        [0., 0.],
        [2., 0.],
        [2., 3.],
        [5., 3.],
        [5., 0.],
        [9., 0.],
        [9., 9.],
        [0., 9.],
    ];
    let mut notched = polygon(&notched);
    assert!(!crosses(&notched));
    notched.pieces.reverse();
    assert!(!crosses(&notched));
}

#[test]
fn a_wall_has_its_material_behind_it() {
    let line = Piece::line([0., 0.], [9., 0.]);
    assert_eq!(behind(&line, [3., 2.]), 2.);
    assert_eq!(behind(&line, [3., -2.]), -2.);
    let mut arc = Piece::line([5., 0.], [0., 5.]);
    arc.bow = Some(Bow {
        centre: [0., 0.],
        ccw: true,
    });
    assert_eq!(behind(&arc, [3., 0.]), 2.);
    assert_eq!(behind(&arc.reversed(), [3., 0.]), -2.);
}

#[test]
fn a_cut_square_to_the_axes_is_the_same_cut_as_a_prism() {
    let outline = polygon(&[[0., 0.], [6.3, 1.1], [2.2, 5.4]]);
    let unit = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    let mut seen = 0;
    for x in unit {
        for out in unit {
            for s in [1., -1.] {
                if dot(x, out) != 0. {
                    continue;
                }
                let cut = Slant {
                    origin: [1., 2., 3.],
                    x,
                    out: scale(out, s),
                    thickness: 4.,
                    outline: outline.clone(),
                };
                let prism = squared(&cut).unwrap();
                assert!(prism.outline.area() > 0.);
                for k in 0..17_u32.pow(3) {
                    let at = |i: u32| f64::from(i % 17) - 7.713;
                    let p = [at(k), at(k / 17), at(k / 289)];
                    assert_eq!(
                        drawn(std::slice::from_ref(&prism), p, true),
                        !cut.holds(p),
                        "{p:?} {cut:?}"
                    );
                    seen += usize::from(cut.holds(p));
                }
            }
        }
    }
    assert!(seen > 100);
    let leaning = Slant {
        origin: [0.; 3],
        x: [0.6, 0.8, 0.],
        out: [0.8, -0.6, 0.],
        thickness: 4.,
        outline,
    };
    assert!(squared(&leaning).is_none());
}

fn fixture(name: &str) -> (Recognised, Solid) {
    let path = format!("{}/tests/fixtures/{name}.step", env!("CARGO_MANIFEST_DIR"));
    let bytes = std::fs::read(path).unwrap();
    let solid = Solid::new(quiddity::read_step(&bytes).unwrap());
    (crate::recognised::read_bytes(name, bytes).unwrap(), solid)
}

#[test]
fn a_cut_is_proved_to_take_nothing_by_the_faces_themselves() {
    let (found, solid) = fixture("faced_post");
    let (plan, _) = skewed_plan(&found, &solid).unwrap();
    assert_eq!(plan.skews.len(), 2);
    let checker = Checker::new(&solid);
    // The same post with a pin 0.05 across on the flat that ends in a round.
    let (_, hairy) = fixture("hairy_post");
    let hairy = Checker::new(&hairy);
    let mut spoilt = 0;
    for s in &plan.skews {
        assert!(checker.takes_only_walls(s));
        spoilt += usize::from(!hairy.takes_only_walls(s));
        // This much deeper is within rounding, or isn't.
        for (by, fine) in [(1e-8, true), (1e-4, false)] {
            // The post is round the z axis, and the cut is all on one side of it.
            let (lo, hi) = s.cut.outline.bounds();
            let side = (lo[0] + hi[0]).signum();
            assert!(lo[0] * side > 0. && hi[0] * side > 0.);
            let mut moved = s.clone();
            moved.cut.origin = along(s.cut.origin, s.cut.x, -by * side);
            assert_eq!(checker.takes_only_walls(&moved), fine, "{by}");
        }
    }
    assert_eq!(spoilt, 1);
}

#[test]
fn a_wall_that_a_cut_goes_into_has_to_be_put_back_whole() {
    let (found, solid) = fixture("corner_boss");
    let (plan, _) = skewed_plan(&found, &solid).unwrap();
    let checker = Checker::new(&solid);
    let walled: Vec<&Skew> = plan.skews.iter().filter(|s| !s.walls.is_empty()).collect();
    assert!(!walled.is_empty());
    for s in walled {
        assert!(checker.takes_only_walls(s));
        let mut without = s.clone();
        without.walls.clear();
        assert!(!checker.takes_only_walls(&without));
        // Its top is lower than the cut goes.
        let mut low = s.clone();
        for w in &mut low.walls {
            w.hi = (w.lo + w.hi) / 2.;
        }
        assert!(!checker.takes_only_walls(&low));
        // It goes up past the top of the wall that is there.
        let mut thick = s.clone();
        for w in &mut thick.walls {
            w.hi += 100.;
        }
        assert!(!checker.takes_only_walls(&thick));
    }
}

#[test]
fn a_film_over_the_middle_of_a_pocket_is_seen() {
    // The bevel goes right across the rim, and takes all of a film that is beside the pocket's
    // walls.
    let (found, solid) = fixture("bevelled_rim");
    let checker = Checker::new(&solid);
    let (mut b, _) = skewed_plan(&found, &solid).unwrap();
    assert!(checker.proved(&b).is_ok());
    let pocket = b.solids.iter_mut().find(|s| !s.adds).unwrap();
    pocket.hi -= 0.2;
    assert!(pocket.hi > solid.hi[2]);
    assert!(checker.proved(&b).is_err());
}

#[test]
fn a_draft_slot_may_stop_just_inside_a_round_side() {
    let (found, solid) = fixture("slotted_ring");
    let circle = |d: f64| Loop {
        pieces: vec![Piece {
            bow: Some(Bow {
                centre: [0., 0.],
                ccw: true,
            }),
            ..Piece::line([d / 2., 0.], [d / 2., 0.])
        }],
    };
    let prism = |adds, axis, lo, hi, outline| Prism {
        adds,
        axis,
        lo,
        hi,
        outline,
        voids: Vec::new(),
        named: None,
    };
    let slot = polygon(&[[-2., -1.], [2., -1.], [2., 15.], [-2., 15.]]);
    // What is left of the ring stops short of where its round side was.
    let end = solid.hi[0];
    assert!(end < 26. - 0.05);
    let mut draft = plan(&found, &solid).unwrap().0;
    draft.solids = vec![
        prism(true, Axis::Z, 0., 14., circle(52.)),
        prism(false, Axis::Z, 0., 14., circle(34.)),
    ];
    draft.cuts = vec![prism(false, Axis::X, 17., end, slot)];
    draft.holes.clear();
    let checker = Checker::new(&solid);
    assert!(checker.proved(&draft).is_err());
    let (done, _) = checker.finish(draft).unwrap();
    assert!(done.cuts[0].hi > 26., "{:?}", done.cuts);
}
