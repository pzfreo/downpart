//! STEP in, Partdown out, on parts whose sizes are known. No other program is needed,
//! except by `shapekit_agrees`, which runs only when SHAPEKIT_CLI is set.

use downpart::block::{Block, Mouth};
use downpart::boxed::Trim;
use downpart::flat::Named;
use downpart::plan::{Axis, Body, Check, EdgeKind, End, Features, Style, TOLERANCE};
use downpart::{Decompiled, decompile, partup, shapekit};
use std::path::PathBuf;

const AS_FEATURES: [&str; 14] = [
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
    "threaded_stud",
    "threaded_twice",
    "threaded_neck",
];
const AS_BLOCK: [&str; 70] = [
    "three_ways",
    "corner_flats",
    "sloped_block",
    "bevelled_rim",
    "slotted_ring",
    "knob_over_rim",
    "knob_over_bevel",
    "foot_in_a_plate",
    "corner_boss",
    "corner_groove",
    "faced_post",
    "tilted_post",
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
    "touching_posts",
    "touching_horn",
    "touching_pair",
    "pin_by_slope",
    "slope_to_rim",
    "touching_holes",
    "hole_to_channel",
    "leaning_tray",
    "leaning_case",
    "shallow_lid",
    "threaded_bolt",
    "threaded_plate",
    "drafted_chamfer",
    "drafted_cover",
    "drafted_overhang",
    "pocket_through_ridge",
    "shallow_channel",
    "gapped_edge",
    "notched_corner",
    "cusped_shelf",
    "drafted_slots",
    "drafted_step",
    "drafted_tray",
    "linked_recesses",
    "ogive_slotted",
    "crowned_pin",
    "uneven_counterbores",
    "moulded_body",
    "moulded_halves",
    "bent_leads",
    "rounded_bore",
    "rimmed_corners",
    "slit_bevels",
];
const AS_TUBE: [&str; 1] = ["hollow_elbow"];
const AS_OUTLINE: [&str; 5] = [
    "taper",
    "turned_rot37",
    "ogive",
    "sharp_cone",
    "leaning_ball",
];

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

/// PartUp must agree about this too, since a chamfer takes one face to measure from.
#[test]
fn uneven_chamfers_on_several_bodies_have_a_call_for_each() {
    let source = convert("bevelled_feet").source;
    let calls: Vec<&str> = source.lines().filter(|l| l.contains("chamfer(")).collect();
    assert_eq!(calls.len(), 3, "{source}");
    for (k, call) in calls.iter().enumerate() {
        assert!(call.ends_with(&format!("along: block_{}.start)", k + 1)));
    }
    partup_agrees_at_its_angle("bevelled_feet");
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
    // A straight cut goes right through the thin round wall that this slope ends on.
    assert!(decompile(&fixture("thin_corner"), Style::Auto).is_err());
    // Drawn on past its end, the cut for one of these flats goes through the edge of the rim.
    assert!(decompile(&fixture("rimmed_shaft"), Style::Auto).is_err());
    // Filled out, this is a loft that is larger than the part, and its cuts leave a wedge of it.
    assert!(decompile(&fixture("cut_corner"), Style::Auto).is_err());
    // As a loft, this has no edge round the corners for the bevel there to be cut from.
    assert!(decompile(&fixture("bevelled_stand"), Style::Auto).is_err());
    // Two cuts that only just meet on a slanted wall would leave a film between them.
    assert!(decompile(&fixture("cuts_that_touch"), Style::Auto).is_err());
    // A kernel stops the bevel at the notch, and this one goes on behind it.
    assert!(decompile(&fixture("shallow_notch"), Style::Auto).is_err());
    // The wall between these pockets is thinner than the check can see, and was once left out.
    assert!(decompile(&fixture("hair_wall"), Style::Auto).is_err());
    // A partial round meets a tangent edge that the original leaves sharp, so a fillet would run on.
    assert!(decompile(&fixture("rimmed_tangent_stop"), Style::Auto).is_err());
}

/// The check once misread points beside such a torus, and passed the first without its nose.
#[test]
fn parts_with_a_point_keep_it_when_they_are_cut() {
    for (name, arcs) in [("ogive_slotted", 1), ("crowned_pin", 2)] {
        let source = convert(name).source;
        let mut lines = source.lines();
        let turned = lines.position(|l| l.contains("knob = revolve(")).unwrap();
        let before: Vec<&str> = source.lines().take(turned).collect();
        assert_eq!(before.join("").matches("arc(").count(), arcs, "{source}");
    }
}

#[test]
fn an_uneven_bevel_on_a_floor_is_measured_on_that_floor() {
    let source = convert("uneven_counterbores").source;
    // One chamfer is along one face, and here are two.
    let along = source.matches("[chamfers_across, chamfers_along], along: bores_1.near([");
    assert_eq!(along.count(), 2, "{source}");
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
    const KNOWN_BUILD_ERRORS: [&str; 6] = [
        "countersunk",
        "drill_point",
        "keyhole_panel",
        "ribbed",
        "rounded_bore",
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
fn a_rim_is_treated_before_a_knob_covers_it() {
    for (name, how) in [
        ("knob_over_rim", "fillet("),
        ("knob_over_bevel", "chamfer("),
    ] {
        let source = convert(name).source;
        let (rim, knob) = (source.find(how), source.find("knob = revolve("));
        assert!(rim.is_some() && rim < knob, "{source}");
    }
}

#[test]
fn a_pocket_stays_open_where_only_a_slopes_tip_is_left_of_the_top() {
    let b = block("bevelled_rim");
    let pocket = b.solids.iter().find(|s| !s.adds).unwrap();
    // The block is planned a little taller than what is left of it, and so is its pocket.
    assert!(b.solids[0].hi > b.hi[2], "{:?}", b.solids);
    assert_eq!(pocket.hi, b.solids[0].hi);
}

#[test]
fn a_slope_toward_a_corner_leaves_the_wall_it_ends_on() {
    let b = block("corner_boss");
    // The slope of one boss is square to no axis. The other's runs along x, and is as wide as
    // the boss, which takes it into the round corner beside the wall that it ends on.
    assert_eq!((b.skews.len(), b.skews[0].walls.len()), (1, 1));
    assert!(
        b.skews[0].walls[0].adds && b.cuts.iter().any(|c| c.adds),
        "{:?}",
        b.cuts
    );
    // The chamfer goes on over the recess in the front.
    let rim = &b.edges[0].runs[0];
    let round: f64 = rim.pieces.iter().map(|p| p.length()).sum();
    let whole = 2. * (40. + 24.) + std::f64::consts::TAU * 10.;
    assert!((round - whole).abs() < 1e-3, "{round}");
    let text = convert("corner_boss").source;
    assert!(text.contains("slope = cut(slope_plan, depth:"), "{text}");
    assert!(text.contains("slope_wall = extrude("), "{text}");
}

#[test]
fn a_slope_that_can_be_set_along_an_axis_is() {
    let done = convert("tilted_post");
    assert!(done.upright.is_some());
    let Body::Block(b) = &done.plan.body else {
        panic!("{:?}", done.plan.body);
    };
    assert!(b.skews.is_empty() && b.cuts.len() == 1, "{b:?}");
    partup_agrees_at_its_angle("tilted_post");
}

/// Has PartUp compare a part that lay at an angle, by the assembly that puts it back at it.
fn partup_agrees_at_its_angle(name: &str) {
    let Some(cli) = std::env::var_os("PARTUP_CLI") else {
        eprintln!("skipped: PARTUP_CLI is not set");
        return;
    };
    let dir = std::env::temp_dir().join(format!("downpart-{name}-{}", std::process::id()));
    let out = std::process::Command::new(env!("CARGO_BIN_EXE_downpart"))
        .arg("--partup")
        .arg(&cli)
        .arg("-d")
        .arg(&dir)
        .arg(fixture(name))
        .output()
        .unwrap();
    std::fs::remove_dir_all(&dir).ok();
    let said = [out.stdout, out.stderr].concat();
    let said = String::from_utf8_lossy(&said);
    assert!(said.contains("MATCH (partup"), "{said}");
}

#[test]
fn a_thread_at_an_angle_is_cut_along_an_axis() {
    // Cut at an angle, the thread and its run-out would leave a film where they meet.
    let done = convert("threaded_aslant");
    assert!(done.upright.is_some());
    assert_eq!(done.plan.threads.len(), 2);
    let about = "thread_1_axis = place(origin: [0, 0, ";
    assert!(done.source.contains(about), "{}", done.source);
    // Not a hair more or less than the turns that it has.
    assert!(done.source.contains("turns: 8.25,"), "{}", done.source);
    partup_agrees_at_its_angle("threaded_aslant");
}

/// PartUp must agree about these too, which `partup_agrees` asks it.
#[test]
fn a_slope_is_cut_clear_of_what_it_ends_beside() {
    // The groove ends at the corners of the block, and the cut goes on past them.
    let b = block("corner_groove");
    assert_eq!(b.skews.len(), 1);
    let reach = 44. * 0.5 + 30. * 0.866_025_403_784;
    assert!(b.skews[0].cut.thickness > reach + 0.19, "{:?}", b.skews[0]);
}

#[test]
fn a_slope_between_rounds_is_a_cut_and_no_chamfer() {
    // As a chamfer after the rounds, it would follow them round the bend and down the sides.
    let b = block("sloped_block");
    let bevels = b.edges.iter().chain(&b.cut_edges).filter(|e| !e.round);
    assert_eq!(bevels.count(), 0, "{b:?}");
}

#[test]
fn flats_that_lean_and_face_no_axis_are_cut_from_a_post() {
    let b = block("faced_post");
    assert_eq!((b.solids.len(), b.cuts.len(), b.skews.len()), (2, 0, 2));
    assert!(b.skews.iter().all(|s| s.walls.is_empty()));
    let bows = |s: &downpart::block::Skew| {
        let pieces = &s.cut.outline.pieces;
        pieces.iter().filter(|p| p.bow.is_some()).count()
    };
    assert_eq!(b.skews.iter().map(bows).sum::<usize>(), 1);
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

#[test]
fn posts_that_touch_a_wall_with_a_window_below() {
    // One post is a single face and the other is split where it touches the wall.
    let b = block("touching_posts");
    let posts: Vec<_> = b
        .solids
        .iter()
        .filter(|s| s.adds)
        .filter_map(|s| match s.named {
            Some(Named::Circle { centre, diameter }) => Some((centre, diameter)),
            _ => None,
        })
        .collect();
    for at in [[-20.5, 2.], [20.5, -3.]] {
        assert!(
            posts
                .iter()
                .any(|(c, d)| (d - 5.).abs() < 1e-6 && (c[0] - at[0]).hypot(c[1] - at[1]) < 1e-6),
            "{posts:?}"
        );
    }
    assert_eq!((b.edges.len(), b.edges[0].convex), (1, true));
}

#[test]
fn a_rib_whose_tip_touches_a_wall_keeps_its_own_outline() {
    let b = block("touching_horn");
    // Two arcs and a line, so the wall isn't part of it.
    let rib = |s: &downpart::block::Prism| s.adds && s.outline.parts() == 3;
    assert_eq!(b.solids.iter().chain(&b.cuts).filter(|s| rib(s)).count(), 1);
}

#[test]
fn posts_that_touch_are_not_islands_in_one_sketch() {
    let b = block("touching_pair");
    let posts = b
        .solids
        .iter()
        .chain(&b.cuts)
        .filter(|s| s.adds && matches!(s.named, Some(Named::Circle { .. })));
    // The free one may be an island in the pocket.
    assert!(posts.count() >= 2);
}

#[test]
fn a_thin_pin_is_not_cut_with_the_slope_beside_it() {
    // The slope takes 0.6 mm out of a pin 21 mm long, which no point near the pin's faces shows.
    let b = block("pin_by_slope");
    let pin = b
        .solids
        .iter()
        .chain(&b.cuts)
        .find(|p| matches!(p.named, Some(Named::Circle { diameter, .. }) if diameter < 1.))
        .expect("the pin");
    assert_eq!((pin.lo, pin.hi), (4., 25.4));
    for z in [23.5, 24.1, 24.4, 25.] {
        assert_eq!(b.holds([10.8, 0.01, z]), Some(true), "at {z}");
    }
}

#[test]
fn a_cut_runs_on_past_a_round_side_but_not_into_a_pin_beside_it() {
    let b = block("slope_to_rim");
    let cut = b.cuts.iter().find(|c| !c.adds).expect("the slope");
    assert!(cut.hi > 15.005 && cut.hi < 15.095, "{}", cut.hi);
    assert_eq!(b.holds([15.2, 0., 18.5]), Some(true));
}

#[test]
fn holes_that_touch_or_overlap_are_not_one_pattern() {
    // Two of the row of three stand clear of each other, so they can share a pattern.
    let b = block("touching_holes");
    let mut sizes: Vec<usize> = b.holes.iter().map(|h| h.at.len()).collect();
    sizes.sort_unstable();
    assert_eq!(sizes, [1, 1, 1, 2]);
}

#[test]
fn a_hole_is_as_deep_as_its_edges_say() {
    // Quiddity gives 1.46, which would leave a skin 0.002 mm thick across the hole.
    let b = block("hole_to_channel");
    let depths: Vec<Option<f64>> = b.holes.iter().map(|h| h.depth).collect();
    assert_eq!(depths, [Some(1.462034)]);
    assert_eq!(b.holds([6., 4., 18.539]), Some(false));
}

#[test]
fn a_section_carried_round_mitred_corners_is_a_sweep() {
    let done = convert("mitred_tray");
    let Body::Block(b) = &done.plan.body else {
        panic!("{:?}", done.plan.body);
    };
    let [m] = &b.mouldings[..] else {
        panic!("{:?}", b.mouldings);
    };
    assert_eq!((m.along.len(), m.closed, m.section.parts()), (4, true, 10));
    // Two pads, a window in one wall whose floor is the channel's, and a hole in a pad.
    let pads = b.cuts.iter().filter(|c| c.adds).count();
    assert_eq!((pads, b.cuts.len(), b.holes.len()), (2, 3, 1));
    assert!(done.source.contains("sweep(moulding_section, along: [["));
}

#[test]
fn a_bevel_round_an_oval_window_has_equal_legs() {
    let b = block("oval_window");
    let e = &b.cut_edges[0];
    assert_eq!((e.across, e.along), (0.7, 0.7));
    let source = convert("oval_window").source;
    assert!(source.contains(", chamfers_size)"), "{source}");
}

#[test]
fn an_uneven_bevel_on_a_side_names_its_face_by_a_point() {
    let source = convert("side_bevel").source;
    assert!(source.contains("along: base.near(["), "{source}");
}

#[test]
fn a_moulding_is_read_where_no_pocket_is_in_its_section() {
    // A long chamber, a keyhole into another, and a hole over a taper that breaks out of a slope.
    let b = block("mitred_rail");
    let m = &b.mouldings[0];
    assert_eq!((m.along.len(), m.closed, m.section.parts()), (3, false, 6));
    assert_eq!((b.cuts.len(), b.turned.len(), b.holes.len()), (4, 1, 1));
    assert!(b.cuts.iter().all(|c| !c.adds));
    assert!(!b.turned[0].adds);
}

#[test]
fn a_hole_sunk_where_it_comes_out_is_drilled_from_there() {
    let b = block("sunk_from_below");
    let h = &b.holes[0];
    assert_eq!((h.into, h.at[0]), ([0., 0., 1.], [4., -6., 0.]));
    assert_eq!((h.diameter, h.countersink), (3.4, Some([6.4, 90.])));
}

#[test]
fn a_bevel_that_stops_in_mitres_is_a_tapered_cut() {
    let b = block("stopped_bevel");
    assert_eq!((b.solids.len(), b.cuts.len(), b.tapered.len()), (1, 0, 2));
    let bevel = &b.tapered[0];
    assert_eq!((bevel.lo, bevel.hi), (9., 13.));
    assert_eq!(bevel.bottom[2..], [[22., -15.], [-18., -15.]]);
    assert_eq!(b.tapered[1].lo, 5.);
}

#[test]
fn a_tapered_cut_goes_on_past_a_ridge_that_it_opens_through() {
    let b = block("pocket_through_ridge");
    // The ridge is where the slopes meet, half the depth of the roof above its foot.
    let ridge = 25.123457 / 2.;
    assert_eq!(b.tapered.len(), 1);
    assert!(b.tapered[0].hi > ridge + 0.009);
}

#[test]
fn a_window_through_the_rounds_at_a_walls_foot_is_cut_after_them() {
    let b = block("shell_window");
    // The room and the window, and both rounds go all the way round.
    assert_eq!((b.solids.len(), b.cuts.len(), b.edges.len()), (2, 1, 2));
    assert!(b.cut_edges.is_empty());
    assert_eq!(b.cuts[0].axis, Axis::Y);
    let (lo, hi) = b.cuts[0].outline.bounds();
    assert_eq!((lo, hi), ([-15., 3.], [-1., 11.]));
    assert!(b.edges.iter().all(|e| e.runs[0].pieces.len() == 8));
}

#[test]
fn a_pocket_that_reaches_into_a_round_is_cut_after_it() {
    let b = block("crowded_pocket");
    assert_eq!((b.solids.len(), b.edges.len(), b.cuts.len()), (2, 1, 1));
    assert!(!b.cuts[0].adds);
}

#[test]
fn a_round_runs_on_past_its_edge_to_a_leaning_wall() {
    let done = convert("leaning_end");
    let Body::Block(b) = &done.plan.body else {
        panic!("{:?}", done.plan.body);
    };
    // Its end was taken for a wrong plan, and the round for a wedge cut off.
    assert!(b.edges.iter().any(|e| e.round && e.convex), "{:?}", b.edges);
}

#[test]
fn a_round_does_not_run_on_where_the_next_wall_ends_too_soon() {
    // PartUp would make another shape of a round on the sliver that is left of the side.
    let b = block("barely_leaning");
    assert!(b.edges.iter().all(|e| !e.round), "{:?}", b.edges);
}

#[test]
fn a_flat_that_took_a_side_off_trims_the_part_last() {
    for name in ["leaning_tray", "leaning_case"] {
        let b = block(name);
        // The plate and its two pockets are as they were before the foot was cut.
        assert_eq!(b.solids.len() + b.cuts.len(), 3, "{name}");
        let flats = b.trims.iter().filter(|t| matches!(t, Trim::Flat { .. }));
        assert_eq!(flats.count(), 1, "{name}");
        let source = convert(name).source;
        let (last, foot) = (source.rfind("cut("), source.find("slope = cut("));
        assert_eq!(last, foot.map(|at| at + "slope = ".len()), "{name}");
    }
}

#[test]
fn a_round_may_be_as_deep_as_the_part() {
    let b = block("shallow_lid");
    assert_eq!((b.lo[2], b.hi[2]), (0., 6.));
    assert_eq!((b.solids.len() + b.cuts.len(), b.holes.len()), (2, 1));
    // The hole goes up from the floor of a pocket that opens downwards, and PartUp drills the
    // other way from the face where that pocket's sketch is.
    assert!(!convert("shallow_lid").source.contains("hole(pocket.start"));
}

#[test]
fn threads_are_grooves_along_a_helix() {
    // How many grooves, the pitch, whether it is left-handed, and how many sweeps are a run-out.
    for (name, count, pitch, left, runouts) in [
        ("threaded_bolt", 1, 1.6, false, 1),
        ("threaded_plate", 1, 2., true, 0),
        ("threaded_stud", 2, 1.75, false, 2),
    ] {
        let done = convert(name);
        let threads = &done.plan.threads;
        assert_eq!(threads.len(), count, "{name}");
        for t in threads {
            assert!((t.pitch - pitch).abs() < 1e-6, "{name}: {}", t.pitch);
            assert_eq!(t.left, left, "{name}");
        }
        let aside = threads.iter().flat_map(|t| &t.sweeps);
        assert_eq!(aside.filter(|s| s.aside != 0.).count(), runouts, "{name}");
        assert!(done.source.contains("along: helix("), "{name}");
        assert_eq!(done.source.contains("hand: left"), left, "{name}");
    }
}

fn without_threads(name: &str) -> Option<downpart::thread::Plain> {
    let bytes = std::fs::read(fixture(name)).unwrap();
    downpart::thread::unthreaded(&downpart::solid::Solid::new(
        quiddity::read_step(&bytes).unwrap(),
    ))
}

/// The flat goes across the thread, so the round can't be made whole. Without the flat it can.
#[test]
fn a_thread_with_a_flat_across_it_is_left_on() {
    assert!(without_threads("threaded_stud").is_some());
    assert!(without_threads("threaded_flat").is_none());
    assert!(decompile(&fixture("threaded_flat"), Style::Auto).is_err());
}

/// The head was put on over the thread, which stops dead at it. All of it can be read, but any
/// groove long enough to cut it goes into the head, and only comparing the two shows that.
#[test]
fn refuses_a_thread_that_stops_dead_at_a_head() {
    assert!(without_threads("threaded_to_head").is_none());
    assert!(decompile(&fixture("threaded_to_head"), Style::Auto).is_err());
}

#[test]
fn threads_that_share_a_crest_come_off_together() {
    let done = convert("threaded_twice");
    let pitches: Vec<f64> = done.plan.threads.iter().map(|t| t.pitch).collect();
    assert_eq!(pitches.len(), 4, "{pitches:?}");
    for pitch in [1.75, 1.25] {
        let of = pitches.iter().filter(|p| (**p - pitch).abs() < 1e-6);
        assert_eq!(of.count(), 2, "{pitches:?}");
    }
}

/// Two cuts of it would share faces in the neck.
#[test]
fn a_thread_across_a_neck_is_one_cut() {
    assert_eq!(convert("threaded_neck").plan.threads.len(), 1);
}

/// What stands in the way is in the rest of the part, and the message says so.
#[test]
fn says_when_a_thread_was_read_but_not_the_rest() {
    let why = decompile(&fixture("threaded_wavy"), Style::Auto)
        .err()
        .unwrap();
    assert!(why.contains("has a thread that could be read"), "{why}");
}

#[test]
fn a_body_whose_walls_all_lean_is_an_extrude_with_draft() {
    let done = convert("drafted_tray");
    let Body::Block(b) = &done.plan.body else {
        panic!("{:?}", done.plan.body);
    };
    // The base, the lip on it, the well in that and a pin, then the corner that is cut off.
    let kinds: Vec<(bool, bool, f64, Option<f64>)> = b
        .drafted
        .iter()
        .map(|d| (d.adds, d.up, d.height, d.round))
        .collect();
    assert_eq!(
        kinds,
        [
            (true, false, 4., Some(1.5)),
            (true, true, 5., None),
            (false, false, 5., None),
            (true, true, 9., None)
        ]
    );
    assert_eq!((b.solids.len(), b.cuts.len(), b.holes.len()), (0, 1, 0));
    for d in &b.drafted {
        assert!((d.slope.atan().to_degrees() - 2.).abs() < 1e-6);
    }
    assert!(done.source.contains(", down: true, draft: body_draft)"));
    assert!(
        done.source
            .contains("fillet(edges(body.end, body.sides), body_round)")
    );
}

#[test]
fn a_corner_that_is_filled_in_a_drafted_room_is_a_rib_in_the_wall() {
    let b = block("drafted_cover");
    let shape: Vec<(bool, Option<f64>)> = b.drafted.iter().map(|d| (d.adds, d.round)).collect();
    assert_eq!(shape, [(true, Some(2.5)), (false, Some(1.)), (true, None)]);
    let [rib] = &b.cuts[..] else {
        panic!("{:?}", b.cuts);
    };
    assert_eq!((rib.adds, rib.lo, rib.hi), (true, 0., 11.));
    // It ends inside the wall, which is from 22 to 25.
    let (_, hi) = rib.outline.bounds();
    assert!(hi[0] > 22. && hi[0] < 25., "{hi:?}");
}

#[test]
fn round_walls_that_lean_belong_to_their_drafted_feature_alone() {
    let b = block("drafted_slots");
    // The lug and the boss, and neither of them again as knobs.
    assert_eq!((b.drafted.len(), b.turned.len()), (2, 0));
    let source = convert("drafted_slots").source;
    assert!(!source.contains("revolve("), "{source}");
}

#[test]
fn a_cut_through_a_leaning_side_is_not_partly_filled_in_again() {
    let done = convert("drafted_overhang");
    let Body::Block(b) = &done.plan.body else {
        panic!("{:?}", done.plan.body);
    };
    assert!(b.drafted.is_empty() || b.cuts.iter().all(|c| !c.adds));
}

#[test]
fn an_even_chamfer_on_a_drafted_body_is_not_a_boss() {
    let b = block("drafted_chamfer");
    let [body] = &b.drafted[..] else {
        panic!("{:?}", b.drafted);
    };
    assert_eq!((body.height, body.round, body.bevel), (9., None, Some(1.2)));
    let source = convert("drafted_chamfer").source;
    let edge = "body_chamfers = chamfer(edges(body.end, body.sides), body_chamfer)";
    assert!(source.contains(edge), "{source}");
}

#[test]
fn a_drafted_body_is_rounded_before_anything_stands_on_it() {
    let source = convert("drafted_step").source;
    let place = |what: &str| source.find(what).unwrap_or_else(|| panic!("{source}"));
    assert!(
        place("_rounds = fillet(") < place("base = extrude("),
        "{source}"
    );
}

#[test]
fn a_moulded_body_is_two_halves_trimmed_to_the_band_between_them() {
    let b = block("moulded_body");
    let halves: Vec<_> = b
        .drafted
        .iter()
        .map(|d| (d.at, d.up, d.round, d.rolled))
        .collect();
    let round = Some(0.05);
    assert_eq!(
        halves,
        [(0.6, true, round, round), (0.6, false, round, round)]
    );
    // The legs stand out from it, and stop inside it rather than come out behind.
    assert_eq!((b.trims.len(), b.cuts.len()), (1, 3));
    assert!(b.cuts.iter().all(|c| c.adds));
    let source = convert("moulded_body").source;
    for part in [
        "edges(body.end, body.sides) + edges(body.sides, body.sides), body_round)",
        "rect(trim_x, trim_y, corner: trim_corner)",
        "trim = cut(trim_plan, outside: true)",
    ] {
        assert!(source.contains(part), "{part}: {source}");
    }
}

#[test]
fn moulded_halves_that_meet_need_no_trim() {
    let b = block("moulded_halves");
    let halves: Vec<_> = b.drafted.iter().map(|d| (d.round, d.rolled)).collect();
    assert_eq!(halves, [(Some(2.), Some(2.)), (None, Some(2.))]);
    assert_eq!((b.trims.len(), b.cuts.len() + b.holes.len()), (0, 1));
}

#[test]
fn a_lead_bent_at_both_ends_runs_through_the_body_turned_round_it() {
    let b = block("bent_leads");
    assert_eq!((b.tubes.len(), b.turned.len()), (1, 2));
    assert_eq!(b.tubes[0].along.len(), 4);
    // The body and the tip are each closed across the lead.
    let axes: Vec<_> = b.turned.iter().map(|t| t.axis).collect();
    assert_eq!(axes, [Axis::X, Axis::Z]);
    assert!(b.solids.is_empty() && b.cuts.is_empty());
}

#[test]
fn a_bore_with_a_round_is_cut_and_the_pointed_holes_beside_it_are_drilled() {
    let b = block("rounded_bore");
    let adds: Vec<_> = b.solids.iter().map(|p| p.adds).collect();
    assert_eq!(adds, [true, false, false]);
    let rounds: Vec<_> = b.edges.iter().chain(&b.cut_edges).collect();
    assert_eq!(rounds.len(), 1);
    assert!(!rounds[0].convex && rounds[0].round);
    let [holes] = &b.holes[..] else { panic!() };
    assert_eq!((holes.at.len(), holes.point.is_some()), (2, true));
}

#[test]
fn a_channel_from_one_recess_to_another_is_closed_across_its_ends() {
    let b = block("linked_recesses");
    assert_eq!((b.drafted.len(), b.cuts.len(), b.holes.len()), (1, 1, 2));
    let link = &b.cuts[0];
    assert_eq!((link.adds, link.lo, link.hi), (false, 0., 4.));
    assert_eq!(link.outline.pieces.len(), 4);
}

#[test]
fn regions_that_run_along_different_axes_are_extrudes_of_their_own() {
    let b = block("three_ways");
    assert!(b.flush);
    let ways: std::collections::HashSet<_> = b.solids.iter().map(|s| s.axis.index()).collect();
    assert_eq!((ways.len(), b.holes.len()), (3, 1));
    assert!(b.solids.len() + b.cuts.len() <= 16, "{:?}", b.solids);
}

#[test]
fn a_flat_where_three_bevels_meet_is_cut_on_a_frame_of_its_own() {
    let b = block("corner_flats");
    assert!(b.flush);
    assert_eq!(b.skews.len(), 1);
    let out = b.skews[0].cut.out.map(f64::abs);
    let way = [1., 1., 2.].map(|v: f64| v / 6f64.sqrt());
    assert!((0..3).all(|i| (out[i] - way[i]).abs() < 1e-6), "{out:?}");
}

#[test]
fn downpart_why_exposes_every_planner_without_changing_normal_output() {
    let bin = env!("CARGO_BIN_EXE_downpart");
    let step = fixture("wavy_block");
    // When tracing is off, public API error strings remain unchanged ("a part of it is no prism").
    let bytes = std::fs::read(&step).unwrap();
    let part = quiddity::read_step(&bytes).unwrap();
    let found = downpart::recognised::read_bytes("wavy_block", bytes).unwrap();
    let solid = downpart::solid::Solid::new(part);
    assert_eq!(
        downpart::plan::pieced(&found, &solid).unwrap_err(),
        "a part of it is no prism"
    );

    let plain = std::process::Command::new(bin)
        .args(["-o", "-"])
        .arg(&step)
        .env_remove("DOWNPART_WHY")
        .output()
        .unwrap();
    let traced = std::process::Command::new(bin)
        .args(["-o", "-"])
        .arg(&step)
        .env("DOWNPART_WHY", "1")
        .output()
        .unwrap();
    assert!(!plain.status.success() && !traced.status.success());
    let plain_err = String::from_utf8_lossy(&plain.stderr);
    let traced_err = String::from_utf8_lossy(&traced.stderr);
    assert!(!plain_err.contains("why["), "{plain_err}");
    for tag in [
        "why:solid",
        "why[block]:",
        "why[boxed]:",
        "why[loft]:",
        "why[turned]:",
        "why[sheet]:",
        "why[moulding]:",
        "why[cells]:",
    ] {
        assert!(traced_err.contains(tag), "missing {tag} in:\n{traced_err}");
    }
    let last_plain = plain_err.lines().rev().find(|l| !l.ends_with(" ms"));
    let last_traced = traced_err.lines().rev().find(|l| !l.ends_with(" ms"));
    assert_eq!(last_plain, last_traced);
}

#[test]
fn mixed_unit_placements_are_refused_and_same_unit_ones_convert() {
    let mm = features("placed_mm_in_mm");
    assert_eq!(sizes(&mm), [[4., 4.]]);
    assert_eq!(mm.centre, [15., 0., 0.]);

    let inch = features("placed_in_in_in");
    assert_eq!(sizes(&inch), [[101.6, 101.6]]);
    assert!((inch.centre[0] - 50.8).abs() < 1e-6, "{:?}", inch.centre);

    let err = decompile(&fixture("placed_mm_in_in"), Style::Auto)
        .err()
        .expect("mm part placed in inch assembly must be refused");
    assert!(err.contains("length unit"), "{err}");

    // This one's offset is listed with the part, in mm, and the part would end up elsewhere.
    let astray = decompile(&fixture("placed_mm_in_in_astray"), Style::Auto).err();
    assert!(astray.is_some_and(|e| e.contains("length unit")));

    // Without an offset, the unit that a placement is in makes no difference.
    let unmoved = features("placed_mm_in_in_unmoved");
    assert_eq!(sizes(&unmoved), [[4., 4.]]);
    assert_eq!(unmoved.centre, [0., 0., 0.]);
}

#[test]
fn a_solid_in_another_unit_than_the_file_is_read_in_is_refused() {
    // The whole file is read in the unit of its first context, though nothing uses that one here,
    // which makes the 4 mm pin one of 4 in.
    let err = decompile(&fixture("unused_inch_first"), Style::Auto)
        .err()
        .expect("a 4 mm pin must not come out as one of 101.6 mm");
    assert!(err.contains("length unit"), "{err}");
    // The first context is left out, as a unit that it names isn't there, and the next is in inches.
    // One whose unit is there but isn't known isn't left out, and the file is read in mm.
    for name in ["broken_context_first", "unknown_unit_first"] {
        let err = decompile(&fixture(name), Style::Auto).err();
        assert!(err.is_some_and(|e| e.contains("length unit")), "{name}");
    }
}

#[test]
fn bevels_on_both_sides_of_a_narrow_slit_are_two() {
    let source = convert("slit_bevels").source;
    let picked = source.matches("edges(near:").count();
    assert_eq!(picked, 6, "each half needs its own point:\n{source}");
}

#[test]
fn mapped_item_geometry_is_refused_and_presentation_mapped_item_converts() {
    // The last two aren't moved. One is a part as well, and one stands beside another part.
    for name in [
        "mapped_one_offset",
        "mapped_two_copies",
        "mapped_unmoved_twice",
        "mapped_unmoved_beside_part",
    ] {
        let err = decompile(&fixture(name), Style::Auto)
            .err()
            .unwrap_or_else(|| panic!("{name} must be refused"));
        assert!(err.contains("MAPPED_ITEM"), "{name}: {err}");
    }

    for name in ["mapped_presentation_only", "mapped_unmoved"] {
        let pin = features(name);
        assert_eq!(sizes(&pin), [[4., 4.]], "{name}");
        assert_eq!(pin.centre, [0., 0., 0.], "{name}");
    }
}

#[test]
fn rims_on_a_multi_axis_part_are_stripped_planned_and_restored() {
    let b = block("rimmed_corners");
    assert!(b.flush);
    let ways: std::collections::HashSet<_> = b.solids.iter().map(|s| s.axis.index()).collect();
    assert!(ways.len() >= 2, "{ways:?}");
    let rounds: Vec<_> = b.edges.iter().chain(&b.cut_edges).collect();
    assert_eq!(rounds.len(), 1, "{rounds:?}");
    assert!(rounds[0].round && rounds[0].convex);
    assert!((rounds[0].across - 1.5).abs() < 1e-6, "{rounds:?}");
}
