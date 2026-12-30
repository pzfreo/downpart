use super::*;

/// The plan of a fixture, and the solid, unless it's one that isn't planned where it lies.
fn planned(name: &str) -> Option<(Block, Solid)> {
    let path = format!("{}/tests/fixtures/{name}.step", env!("CARGO_MANIFEST_DIR"));
    let bytes = std::fs::read(path).unwrap();
    let solid = Solid::new(quiddity::read_step(&bytes).unwrap());
    let found = crate::recognised::read_bytes(name, bytes).unwrap();
    let (block, _) = plan(&found, &solid).ok()?;
    Some((block, solid))
}

const PARTS: [&str; 14] = [
    "crowded_pocket",
    "side_bevel",
    "stopped_bevel",
    "notched_corner",
    "touching_holes",
    "gapped_edge",
    "shallow_channel",
    "slotted_ring",
    "sloped_block",
    "pocket_through_ridge",
    "touching_posts",
    "corner_groove",
    "hole_to_channel",
    "linked_recesses",
];

/// What is wrong with a plan has to be the same whether it's asked at once or cut by cut.
#[test]
fn marks_kept_from_cut_to_cut_are_those_of_the_whole_plan() {
    let mut cuts = 0;
    for name in PARTS {
        let Some((block, solid)) = planned(name) else {
            continue;
        };
        let checker = Checker::new(&solid);
        let mut last: Option<Marked> = None;
        for n in 0..=block.cuts.len() {
            let mut some = block.clone();
            some.cuts.truncate(n);
            if n < block.cuts.len() {
                // Edges are treated as soon as there are any to treat.
                some.cut_edges.truncate(n);
            }
            some.holes = settled(&block.holes, &some, last.as_ref());
            assert_eq!(some.holes, settled(&block.holes, &some, None), "{name}");
            let whole = checker.marked(some.clone(), None);
            let kept = checker.marked(some, last.as_ref());
            assert_eq!(whole.wrong(), kept.wrong(), "{name} with {n} cuts");
            assert_eq!(
                checker.wrong_opening(&whole, &block.cuts, usize::MAX),
                checker.wrong_opening(&kept, &block.cuts, usize::MAX),
                "{name} with {n} cuts"
            );
            last = Some(kept);
            cuts += 1;
        }
    }
    assert!(cuts >= 20, "{cuts}");
}

/// A cut that is made longer is right or wrong in the same way if only what it changes is asked.
#[test]
fn a_longer_cut_is_right_only_if_the_whole_plan_is() {
    let mut answers = BTreeSet::new();
    for name in PARTS {
        let Some((block, solid)) = planned(name) else {
            continue;
        };
        let checker = Checker::new(&solid);
        assert!(checker.check(&block).is_ok(), "{name}");
        for i in 0..block.cuts.len() {
            let was = (block.cuts[i].lo, block.cuts[i].hi);
            for by in [0.05, 0.5, 2., 20.] {
                for (a, b) in [(by, 0.), (0., by), (by, by)] {
                    let mut longer = block.clone();
                    (longer.cuts[i].lo, longer.cuts[i].hi) = (was.0 - a, was.1 + b);
                    let whole = Checker::new(&solid).check(&longer).is_ok();
                    let grown = checker.grown_at_points(&longer, i, was);
                    assert_eq!(whole, grown, "{name}: cut {i} by {a}, {b}");
                    answers.insert(whole);
                }
            }
        }
    }
    assert_eq!(answers.len(), 2);
}
