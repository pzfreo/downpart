//! STEP in, Partdown out, on parts whose sizes are known. No other program is needed,
//! except by `shapekit_agrees`, which runs only when SHAPEKIT_CLI is set.

use downpart::plan::{Body, EdgeKind, End, Features, Style, TOLERANCE};
use downpart::{Decompiled, decompile, shapekit};
use std::path::PathBuf;

const AS_FEATURES: [&str; 11] = [
    "thumbwheel_screw",
    "steps_x_offset",
    "steps_y_offset",
    "bush_cbore_y",
    "blind_from_top_y",
    "two_blind_bores",
    "uneven_chamfer",
    "countersunk",
    "drill_point",
    "grooved_peg",
    "filleted_stepped_shaft",
];
const AS_OUTLINE: [&str; 3] = ["taper", "face_groove", "turned_rot37"];

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(format!("tests/fixtures/{name}.step"))
}

fn convert(name: &str) -> Decompiled {
    decompile(&fixture(name), Style::Auto).unwrap_or_else(|e| panic!("{name}: {e}"))
}

fn features(name: &str) -> Features {
    let plan = convert(name).plan;
    assert!(
        plan.deviation_mm <= TOLERANCE,
        "{name}: {}",
        plan.deviation_mm
    );
    match plan.body {
        Body::Features(f) => f,
        Body::Outline(_) => panic!("{name}: {:?}", plan.outline_because),
    }
}

fn sizes(f: &Features) -> Vec<[f64; 2]> {
    f.steps.iter().map(|s| [s.diameter, s.length]).collect()
}

#[test]
fn thumbwheel_screw() {
    let f = features("thumbwheel_screw");
    assert_eq!(f.start, -3.2);
    assert_eq!(
        sizes(&f),
        [[4., 3.2], [6., 0.5], [10., 2.], [5., 3.], [3., 20.]]
    );
    assert_eq!(
        (f.bores[0].from, f.bores[0].diameter, f.bores[0].depth),
        (End::Low, 1.6, Some(8.))
    );
    let edges: Vec<_> = f.edges.iter().map(|e| (e.step, e.end, e.kind)).collect();
    let chamfer = |s| EdgeKind::Chamfer { face: s, side: s };
    assert_eq!(
        edges,
        [
            (2, End::Low, chamfer(0.3)),
            (2, End::High, chamfer(0.3)),
            (4, End::High, chamfer(0.5))
        ]
    );
}

#[test]
fn steps_keep_their_order_and_place_on_every_axis() {
    for name in ["steps_x_offset", "steps_y_offset"] {
        assert_eq!(
            sizes(&features(name)),
            [[20., 5.], [12., 13.], [8., 12.]],
            "{name}"
        );
    }
    assert_eq!(features("steps_x_offset").centre, [0., 6., -9.]);
    assert_eq!(features("steps_y_offset").centre, [7., 0., 11.]);
}

#[test]
fn bores() {
    let f = features("bush_cbore_y");
    assert_eq!((f.bores[0].from, f.bores[0].depth), (End::High, None));
    assert_eq!(f.bores[0].counterbore, Some([10., 4.]));
    let f = features("countersunk");
    assert_eq!(
        (f.bores[0].depth, f.bores[0].countersink),
        (None, Some([8., 90.]))
    );
    let f = features("drill_point");
    assert_eq!(
        (f.bores[0].depth, f.bores[0].point),
        (Some(12.), Some(118.))
    );
    assert_eq!(features("two_blind_bores").bores.len(), 2);
}

#[test]
fn edges() {
    let f = features("uneven_chamfer");
    assert_eq!(f.edges[0].kind, EdgeKind::Chamfer { face: 2., side: 1. });
    let kinds: Vec<_> = features("filleted_stepped_shaft")
        .edges
        .iter()
        .map(|e| e.kind)
        .collect();
    let round = EdgeKind::Round { radius: 0.8 };
    assert_eq!(kinds, [round, round, EdgeKind::Root { radius: 0.8 }, round]);
}

#[test]
fn draws_an_outline_where_features_would_not_do() {
    for name in AS_OUTLINE {
        let done = convert(name);
        assert!(matches!(done.plan.body, Body::Outline(_)), "{name}");
        assert!(done.source.contains("revolve("), "{name}");
        assert!(
            decompile(&fixture(name), Style::Features).is_err(),
            "{name}"
        );
    }
}

#[test]
fn refuses_what_it_would_get_wrong() {
    for name in ["offcentre_hole", "two_solids", "flat", "internal_void"] {
        assert!(decompile(&fixture(name), Style::Auto).is_err(), "{name}");
    }
}

#[test]
fn gives_the_same_text_every_time() {
    for name in AS_FEATURES.iter().chain(&AS_OUTLINE) {
        assert_eq!(convert(name).source, convert(name).source, "{name}");
    }
}

#[test]
fn shapekit_agrees() {
    let Some(cli) = std::env::var_os("SHAPEKIT_CLI") else {
        eprintln!("skipped: SHAPEKIT_CLI is not set");
        return;
    };
    let dir = std::env::temp_dir().join(format!("downpart-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mut failed = Vec::new();
    for name in AS_FEATURES.iter().chain(&AS_OUTLINE) {
        let part = dir.join(format!("{name}.part"));
        std::fs::write(&part, convert(name).source).unwrap();
        let verdict = shapekit::compare(cli.as_ref(), &fixture(name), &part).unwrap();
        if !verdict.matches {
            failed.push(format!("{name}: {}", verdict.report));
        }
    }
    std::fs::remove_dir_all(&dir).ok();
    assert!(failed.is_empty(), "{}", failed.join("\n\n"));
}
