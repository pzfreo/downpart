//! STEP in, Partdown out, on parts whose sizes are known. No other program is needed,
//! except by `shapekit_agrees`, which runs only when SHAPEKIT_CLI is set.

use downpart::block::{Block, Mouth};
use downpart::boxed::Trim;
use downpart::flat::Named;
use downpart::plan::{Axis, Body, Check, EdgeKind, End, Features, Style, TOLERANCE};
use downpart::{Decompiled, decompile, partup, shapekit};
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
const AS_BLOCK: [&str; 25] = [
    "internal_void",
    "offcentre_hole",
    "flat",
    "plate",
    "angle_bracket",
    "keyed_shaft",
    "face_groove",
    "domed_block",
    "crossed_channels",
    "balls",
    "clipped_bracket",
    "ribbed",
    "keyhole_panel",
    "folded_sheet",
    "bosses",
    "hex_nut",
    "tapered_post",
    "cone_on_block",
    "spline_shell",
    "ball",
    "gramil_shank",
    "gramil_shaft",
    "gramil_blade",
    "gramil_drive_plate",
    "gramil_blade_retainer",
];
const AS_TUBE: [&str; 1] = ["hollow_elbow"];
const AS_OUTLINE: [&str; 2] = ["taper", "turned_rot37"];

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(format!("tests/fixtures/{name}.step"))
}

fn convert(name: &str) -> Decompiled {
    decompile(&fixture(name), Style::Auto).unwrap_or_else(|e| panic!("{name}: {e}"))
}

fn features(name: &str) -> Features {
    let plan = convert(name).plan;
    assert!(
        matches!(plan.check, Check::Radius(d) if d <= TOLERANCE),
        "{name}: {:?}",
        plan.check
    );
    match plan.body {
        Body::Features(f) => f,
        other => panic!("{name}: {other:?}"),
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

fn block(name: &str) -> Block {
    match convert(name).plan.body {
        Body::Block(b) => *b,
        other => panic!("{name}: {other:?}"),
    }
}

#[test]
fn plate_with_a_pattern_a_slot_and_a_pocket() {
    let b = block("plate");
    let base = b.solids[0].named;
    assert!(
        matches!(base, Some(Named::Rect { width, height, corner, .. })
            if (width - 80.).abs() < 1e-6 && (height - 50.).abs() < 1e-6 && (corner - 6.).abs() < 1e-6),
        "{base:?}"
    );
    assert_eq!(b.solids.iter().filter(|s| s.adds).count(), 1);
    assert!(
        b.solids
            .iter()
            .any(|s| !s.adds && matches!(s.named, Some(Named::Slot { .. })))
    );
    assert_eq!(b.edges.len(), 1);
    assert_eq!((b.holes.len(), b.holes[0].at.len()), (1, 4));
    assert_eq!(b.holes[0].counterbore, Some([9.5, 4.]));
    let source = convert("plate").source;
    assert!(
        source.contains("grid(") && source.contains("corner: base_corner"),
        "{source}"
    );
}

#[test]
fn a_shaft_is_a_bar_with_cuts_in_it() {
    let b = block("gramil_shaft");
    assert!(matches!(b.solids[0].named, Some(Named::Circle { .. })) && b.solids.len() == 1);
    assert_eq!((b.cuts.len(), b.holes.len(), b.edges.len()), (3, 2, 1));
    assert!(b.holes.iter().all(|h| h.mouth != Mouth::Covered));
}

#[test]
fn several_solids_make_an_assembly() {
    let all = downpart::convert(&fixture("two_solids"), Style::Auto).unwrap();
    assert_eq!(all.parts.len(), 2);
    assert!(all.parts.iter().all(|p| p.1.is_ok()));
    let assembly = all.assembly.unwrap();
    assert!(assembly.contains("two_solids_1.part") && assembly.contains("two_solids_2.part"));
    assert!(decompile(&fixture("two_solids"), Style::Auto).is_err());
}

#[test]
fn draws_an_outline_where_features_would_not_do() {
    for name in AS_OUTLINE {
        let done = convert(name);
        assert!(matches!(done.plan.body, Body::Outline(_)), "{name}");
        assert!(done.source.contains("revolve("), "{name}");
    }
    assert!(decompile(&fixture("taper"), Style::Features).is_err());
    // Asked for features, a turned part that leans is set square first.
    let square = decompile(&fixture("turned_rot37"), Style::Features).unwrap();
    assert!(square.upright.is_some() && matches!(square.plan.body, Body::Features(_)));
}

#[test]
fn refuses_what_it_would_get_wrong() {
    assert!(decompile(&fixture("wavy_block"), Style::Auto).is_err());
}

#[test]
fn gives_the_same_text_every_time() {
    for name in AS_FEATURES
        .iter()
        .chain(&AS_BLOCK)
        .chain(&AS_TUBE)
        .chain(&AS_OUTLINE)
    {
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
    for name in AS_FEATURES
        .iter()
        .chain(&AS_BLOCK)
        .chain(&AS_TUBE)
        .chain(&AS_OUTLINE)
    {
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

#[test]
fn partup_agrees() {
    let Some(cli) = std::env::var_os("PARTUP_CLI") else {
        eprintln!("skipped: PARTUP_CLI is not set");
        return;
    };
    // Fixtures whose emitted Partdown uses constructs or tolerances PartUp 0.2.14 does not
    // yet build (countersink_angle, drill point, closed literal spline, or a springrep
    // boolean edge gap). If PartUp does build one, it must still match.
    const KNOWN_BUILD_ERRORS: [&str; 5] = [
        "countersunk",
        "drill_point",
        "keyhole_panel",
        "ribbed",
        "spline_shell",
    ];
    let dir = std::env::temp_dir().join(format!("downpart-partup-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mut failed = Vec::new();
    for name in AS_FEATURES
        .iter()
        .chain(&AS_BLOCK)
        .chain(&AS_TUBE)
        .chain(&AS_OUTLINE)
    {
        let part = dir.join(format!("{name}.part"));
        std::fs::write(&part, convert(name).source).unwrap();
        // `keyhole_panel.step` carries an intentional loose open surface beside its solid
        // (tested by `a_keyhole_is_cut_and_a_loose_surface_is_left_out`); compare against the
        // solid alone so `partup diff` checks the decompiled body without the dropped sheet.
        let reference = if *name == "keyhole_panel" {
            let bytes = std::fs::read(fixture(name)).unwrap();
            let loaded = quiddity::read_step(&bytes).unwrap();
            let solid_step = dir.join("keyhole_panel_solid.step");
            std::fs::write(&solid_step, downpart::solid::extract(&loaded, 0).unwrap()).unwrap();
            solid_step
        } else {
            fixture(name)
        };
        let verdict = partup::compare(cli.as_ref(), &reference, &part).unwrap();
        if !verdict.matches {
            let known_err =
                KNOWN_BUILD_ERRORS.contains(name) && verdict.report.starts_with("ERROR (partup):");
            if !known_err {
                failed.push(format!("{name}: {}", verdict.report));
            }
        }
    }
    std::fs::remove_dir_all(&dir).ok();
    assert!(failed.is_empty(), "{}", failed.join("\n\n"));
}

#[test]
fn curved_sides_and_domes() {
    let b = block("domed_block");
    let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|i| (a[i] - b[i]).abs() < 1e-9);
    assert!(near(b.lo, [2., -3., -3.]) && near(b.hi, [42., 9., 11.]));
    assert_eq!(b.rounded, Some(1.));
    assert!(b.trims.contains(&Trim::Dome {
        axis: Axis::X,
        up: true,
        centre: [12., 3., 4.],
        radius: 30.
    }));
    assert!(
        b.trims.iter().any(
            |t| matches!(t, Trim::Cylinder { axis: Axis::X, diameter, .. } if *diameter == 17.)
        )
    );
    assert_eq!((b.trims.len(), b.holes.len()), (2, 1));

    let b = block("gramil_shank");
    assert_eq!((b.trims.len(), b.cuts.len(), b.holes.len()), (2, 1, 3));
    let text = convert("gramil_shank").source;
    assert_eq!(text.matches("outside: true").count(), 2, "{text}");
}

#[test]
fn channels_that_cross() {
    let b = block("crossed_channels");
    assert_eq!((b.solids.len(), b.cuts.len()), (1, 2));
    let ways: Vec<Axis> = b.cuts.iter().map(|c| c.axis).collect();
    assert!(ways.contains(&Axis::X) && ways.contains(&Axis::Y));
    let text = convert("crossed_channels").source;
    assert!(text.contains("channel_1 = cut(channel_1_plan)"), "{text}");
}

#[test]
fn balls_are_turned() {
    let b = block("balls");
    let adds: Vec<bool> = b.turned.iter().map(|t| t.adds).collect();
    assert_eq!(adds.iter().filter(|a| **a).count(), 1);
    assert_eq!(adds.len(), 3);
    assert!(b.turned.iter().all(|t| t.axis == Axis::Y));
    let text = convert("balls").source;
    assert!(text.contains("knob = revolve(") && text.contains("hollow_2 = cut("));
}

#[test]
fn a_slope_is_cut_across_a_rib_and_its_rounds() {
    let b = block("ribbed");
    assert!(b.edges.is_empty() && !b.cuts.iter().all(|c| c.adds));
    assert_eq!(b.cuts.iter().filter(|c| !c.adds).count(), 1);
    // The boss is a whole cylinder where it stands clear of the wall.
    assert!(
        b.cuts
            .iter()
            .any(|c| c.adds && matches!(c.named, Some(Named::Circle { .. })))
    );
}

#[test]
fn a_keyhole_is_cut_and_a_loose_surface_is_left_out() {
    let b = block("keyhole_panel");
    let cuts = b.solids.iter().filter(|s| !s.adds).count() + b.cuts.len();
    assert_eq!(cuts, 1);
    assert_eq!((b.holes.len(), b.holes[0].at.len()), (1, 2));
    assert_eq!(b.holes[0].countersink, Some([7., 90.]));
}

#[test]
fn folded_sheet_is_panels_and_bends() {
    let b = block("folded_sheet");
    let bends = b.solids.iter().filter(|s| s.is_bend()).count();
    assert_eq!((bends, b.solids.len(), b.slants.len()), (3, 6, 1));
    assert_eq!(b.slants[0].thickness, 2.);
    let text = convert("folded_sheet").source;
    assert!(
        text.contains("leaning_panel = extrude(leaning_panel_plan,"),
        "{text}"
    );
}

#[test]
fn a_nut_is_trimmed_to_a_turned_shape() {
    let b = block("hex_nut");
    assert_eq!((b.solids.len(), b.crowns.len(), b.holes.len()), (1, 1, 1));
    assert_eq!(b.solids[0].outline.pieces.len(), 6);
}

#[test]
fn a_part_at_an_angle_is_drawn_square_and_put_back() {
    let all = downpart::convert(&fixture("leaning_plate"), Style::Auto).unwrap();
    let done = all.parts[0].1.as_ref().unwrap();
    let Body::Block(b) = &done.plan.body else {
        panic!("{:?}", done.plan.body);
    };
    let size: Vec<f64> = (0..3).map(|i| b.hi[i] - b.lo[i]).collect();
    assert!((size[2] - 6.).abs() < 1e-9 && (size[0] + size[1] - 64.).abs() < 1e-9);
    assert_eq!((b.solids.len() + b.cuts.len(), b.holes.len()), (2, 1));

    // The seat is where the file's own axes lie, so what the file has at a point is found
    // by going there from the seat.
    let way = done.upright.as_ref().unwrap();
    let y: [f64; 3] = std::array::from_fn(|i| {
        let (j, k) = ((i + 1) % 3, (i + 2) % 3);
        way.z[j] * way.x[k] - way.z[k] * way.x[j]
    });
    let part = downpart::solid::Solid::new(
        quiddity::read_step(&std::fs::read(fixture("leaning_plate")).unwrap()).unwrap(),
    );
    for v in part.part.edges.iter().flat_map(|e| [e.start, e.end]) {
        let p: [f64; 3] = std::array::from_fn(|i| {
            way.origin[i] + v[0] * way.x[i] + v[1] * y[i] + v[2] * way.z[i]
        });
        assert!(
            (0..3).all(|i| p[i] > b.lo[i] - 1e-6 && p[i] < b.hi[i] + 1e-6),
            "{p:?}"
        );
    }
    assert!(
        all.assembly
            .unwrap()
            .contains("fixed(world, part_1.seat, same_way: true)")
    );
}

#[test]
fn a_cavity_tapers_and_notches_end_on_a_flange() {
    let b = block("tapered_post");
    assert_eq!((b.solids.len(), b.cuts.len()), (2, 2));
    assert!(b.turned.len() == 1 && !b.turned[0].adds);
    // The cross hole goes on past the sloping wall, and stops in the cavity.
    let deep = b.holes[0].depth.unwrap();
    assert!(deep > 7. && deep < 20., "{deep}");
}

#[test]
fn bent_hollow_tube_is_planned_as_tube() {
    let done = convert("hollow_elbow");
    let Body::Tube(t) = &done.plan.body else {
        panic!("{:?}", done.plan.body);
    };
    assert_eq!((t.diameter, t.wall, t.bend), (8., Some(1.5), 6.));
    assert_eq!(t.along.len(), 4);
    assert!(
        done.source.contains("body = tube(along:"),
        "{}",
        done.source
    );
    assert!(done.source.contains("wall: tube_wall"), "{}", done.source);
}
