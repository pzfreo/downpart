//! STEP to Partdown, for turned and prismatic parts.
//!
//! ```text
//! STEP -> recognised (quiddity) -> profile -> plan -> check -> emit
//! ```
//!
//! The plan holds typed sizes and no source text, so it can be checked against the
//! original here, without a modelling kernel, and written out by `emit`.

pub mod block;
pub mod boxed;
mod copies;
pub mod curve;
mod deep;
pub mod draft;
pub mod emit;
mod emit_block;
mod emit_sheet;
mod emit_thread;
pub mod flat;
mod lean;
pub mod loft;
pub mod moulding;
pub mod partup;
mod plain;
pub mod plan;
mod pointed;
pub mod profile;
pub mod recognised;
pub mod shapekit;
pub mod sheet;
pub mod solid;
pub mod thread;
pub mod tube;
pub mod turned;
mod units;
pub mod upright;

use plan::{Plan, Style};
use solid::Solid;
use std::path::Path;
use std::sync::OnceLock;
use upright::Upright;

/// Whether per-planner refusal tracing (`DOWNPART_WHY=1`) is enabled.
pub(crate) fn trace_why() -> bool {
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("DOWNPART_WHY").is_some_and(|v| !v.is_empty()))
}

pub(crate) fn note_why(planner: &str, err: &str) {
    if trace_why() {
        eprintln!("  why[{planner}]: {err}");
    }
}

/// One finished conversion.
pub struct Decompiled {
    pub plan: Plan,
    pub source: String,
    /// Set if the part lay at an angle and was made square to the axes.
    pub upright: Option<Upright>,
    /// The solid that this is a copy of, whose plan it has, for a part of a large file.
    pub copy_of: Option<String>,
}

/// A STEP file's solids, each as a part.
pub struct Conversion {
    /// Each solid's name, and its part or why it has none.
    pub parts: Vec<(String, Result<Decompiled, String>)>,
    /// How the parts stand together, when there are several and all were converted.
    pub assembly: Option<String>,
}

/// Read, recognise, plan, check and write a STEP file.
pub fn convert(path: &Path, style: Style) -> Result<Conversion, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    units::check(&bytes)?;
    let part = quiddity::read_step(&bytes).map_err(|e| e.to_string())?;
    let name = path.file_stem().unwrap_or_default().to_string_lossy();
    match part.solids.len() {
        0 => Err("the file has no solid, only surfaces".into()),
        1 => {
            // Loose surfaces, such as those that mark where to measure, aren't the part's.
            let done = if is_tessellated_solid(&part, 0) {
                let err = tessellated_error(part.solids[0].faces.len());
                if trace_why() {
                    eprintln!("why:solid {name}");
                    note_why("mesh", &err);
                }
                Err(err)
            } else if part.solids[0].faces.len() < part.faces.len() {
                alone(&part, 0).and_then(|(bytes, part)| one(&name, bytes, part, style))
            } else {
                one(&name, bytes, part, style)
            };
            // A part that lay at an angle is put back there by an assembly.
            match done {
                Ok(mut done) if done.upright.is_some() => {
                    let stem = emit::identifier(&name);
                    done.source = emit::with_seat(&done.source, done.upright.as_ref());
                    let assembly = Some(emit::assembly(&name, &[&stem]));
                    Ok(Conversion {
                        parts: vec![(stem, Ok(done))],
                        assembly,
                    })
                }
                done => Ok(Conversion {
                    parts: vec![(name.to_string(), done)],
                    assembly: None,
                }),
            }
        }
        many => {
            // Partdown takes file names of letters, digits and underscores.
            let stem = emit::identifier(&name);
            let mut shapes = copies::worthwhile(&part).then(Vec::new);
            let parts: Vec<_> = (0..many)
                .map(|i| {
                    let name = format!("{stem}_{}", i + 1);
                    let done = if is_tessellated_solid(&part, i) {
                        let err = tessellated_error(part.solids[i].faces.len());
                        if trace_why() {
                            eprintln!("why:solid {name}");
                            note_why("mesh", &err);
                        }
                        Err(err)
                    } else {
                        alone(&part, i)
                            .and_then(|(bytes, part)| {
                                planned_once(&name, bytes, part, style, &mut shapes)
                            })
                            .map(|mut d| {
                                d.source = match &d.copy_of {
                                    Some(first) => {
                                        emit::with_copy_seat(&d.source, d.upright.as_ref(), first)
                                    }
                                    None => emit::with_seat(&d.source, d.upright.as_ref()),
                                };
                                d
                            })
                    };
                    (name, done)
                })
                .collect();
            let whole = parts.iter().all(|p| p.1.is_ok());
            let names: Vec<&str> = parts.iter().map(|p| p.0.as_str()).collect();
            let assembly = whole.then(|| emit::assembly(&name, &names));
            Ok(Conversion { parts, assembly })
        }
    }
}

/// Convert a file of one solid.
pub fn decompile(path: &Path, style: Style) -> Result<Decompiled, String> {
    let mut all = convert(path, style)?;
    if all.parts.len() != 1 {
        return Err(format!("the file has {} solids", all.parts.len()));
    }
    all.parts.remove(0).1
}

/// One solid of a file, as a file of its own.
fn alone(part: &quiddity::Part, solid: usize) -> Result<(Vec<u8>, quiddity::Part), String> {
    let bytes = solid::extract(part, solid)?;
    let part = quiddity::read_step(&bytes).map_err(|e| e.to_string())?;
    Ok((bytes, part))
}

/// A solid's shape, and its plan.
struct Shape {
    part: quiddity::Part,
    name: String,
    plan: Plan,
    upright: Option<Upright>,
}

/// Convert one solid of a file. If it's one of the `shapes` that were converted before, moved or
/// turned, it's that one's plan with a seat of its own.
fn planned_once(
    name: &str,
    bytes: Vec<u8>,
    part: quiddity::Part,
    style: Style,
    shapes: &mut Option<Vec<Shape>>,
) -> Result<Decompiled, String> {
    let Some(shapes) = shapes else {
        return one(name, bytes, part, style);
    };
    for s in shapes.iter() {
        if let Some(m) = copies::motion(&s.part, &part) {
            let plan = Plan {
                name: name.to_string(),
                ..s.plan.clone()
            };
            return Ok(Decompiled {
                source: emit::part(&plan),
                plan,
                upright: Some(m.seat(s.upright.as_ref())),
                copy_of: Some(s.name.clone()),
            });
        }
    }
    let again = bytes.clone();
    let done = one(name, bytes, part, style)?;
    shapes.push(Shape {
        part: quiddity::read_step(&again).map_err(|e| e.to_string())?,
        name: name.to_string(),
        plan: done.plan.clone(),
        upright: done.upright.clone(),
    });
    Ok(done)
}

fn tessellated_error(faces: usize) -> String {
    format!("it is a tessellated mesh of {faces} faces, not a feature B-rep")
}

/// Checks whether a solid's face count and planar-triangle normals match a dense triangulated
/// mesh. Non-unit or non-finite normals are normalized/ignored safely.
fn is_tessellated_tri_mesh(total: usize, tri_normals: impl Iterator<Item = [f64; 3]>) -> bool {
    if total < 500 {
        return false;
    }
    let mut tri_planes = 0usize;
    let mut dirs: Vec<[f64; 3]> = Vec::new();
    for raw in tri_normals {
        tri_planes += 1;
        if dirs.len() < 64
            && let Some(n) = quiddity::kernel::geom::unit(raw)
            && !dirs
                .iter()
                .any(|d| quiddity::kernel::geom::dot(*d, n).abs() > 1. - 1e-4)
        {
            dirs.push(n);
        }
    }
    tri_planes * 10 >= total * 9 && dirs.len() >= 64
}

/// Reject dense triangulated meshes (such as sculpt or STL-to-STEP exports) before running
/// feature recognition or extracting solids, which otherwise spends a long time searching
/// thousands of triangles.
fn is_tessellated_solid(part: &quiddity::Part, solid: usize) -> bool {
    let faces = &part.solids[solid].faces;
    let tri_normals = faces.iter().filter_map(|&f| {
        let face = &part.faces[f];
        let quiddity::kernel::geom::Surface::Plane { frame } = &face.surface else {
            return None;
        };
        (face.loops.len() == 1 && face.loops[0].edges.len() == 3).then_some(frame.z)
    });
    is_tessellated_tri_mesh(faces.len(), tri_normals)
}

/// Convert one solid, setting it square to the axes only if it can't be done as it lies.
fn one(
    name: &str,
    bytes: Vec<u8>,
    part: quiddity::Part,
    style: Style,
) -> Result<Decompiled, String> {
    if trace_why() {
        eprintln!("why:solid {name}");
    }
    let res = one_inner(name, bytes, part, style);
    if res.is_ok() && trace_why() {
        eprintln!("why:ok {name}");
    }
    res
}

fn one_inner(
    name: &str,
    bytes: Vec<u8>,
    part: quiddity::Part,
    style: Style,
) -> Result<Decompiled, String> {
    if !part.solids.is_empty() && is_tessellated_solid(&part, 0) {
        let err = tessellated_error(part.solids[0].faces.len());
        note_why("mesh", &err);
        return Err(err);
    }
    // Faces stored as splines that are planes, cylinders and the like are read as those first,
    // and as they are stored if that doesn't do.
    let mut failed = Vec::new();
    let plain_opt = plain::plain(&part);
    let has_plain = plain_opt.is_some();
    for (idx, (bytes, part)) in plain_opt.into_iter().chain([(bytes, part)]).enumerate() {
        match as_it_lies(name, bytes, Solid::new(part), style) {
            Ok(done) => return Ok(done),
            Err(err) => {
                let tag = if has_plain && idx == 0 {
                    "plain"
                } else {
                    "raw"
                };
                note_why(tag, &err.0);
                failed.push(*err);
            }
        }
    }
    let mut square = Vec::new();
    for (_, _, solid) in &failed {
        let read = solid.as_read();
        for way in upright::uprights(read.as_ref().unwrap_or(&solid.part)) {
            let Ok(part) = quiddity::read_step(&way.bytes) else {
                continue;
            };
            match as_it_lies(name, way.bytes.clone(), Solid::new(part), style) {
                Ok(mut done) => {
                    done.upright = Some(way);
                    return Ok(done);
                }
                Err(err) => {
                    note_why("upright", &err.0);
                    square.push((way, err.1, err.2));
                }
            }
        }
    }
    // A flat that lies at an angle may have taken a whole side off, or a round may be as deep as
    // the part is thick. Either leaves no wall to read an outline from.
    // Why the plain faces wouldn't do says more than why the splines wouldn't.
    let why = failed[0].0.clone();
    // Cuts that run along no axis come before that, since they need no part made up.
    for (_, recognised, solid) in &failed {
        let Some(found) = recognised.as_ref().filter(|_| style != Style::Outline) else {
            continue;
        };
        match plan::skewed(found, solid) {
            Ok(plan) => {
                return Ok(Decompiled {
                    source: emit::part(&plan),
                    plan,
                    upright: None,
                    copy_of: None,
                });
            }
            Err(e) => note_why("skewed", &e),
        }
    }
    let ways = failed.into_iter().map(|f| (None, f.1, f.2));
    let ways = ways.chain(
        square
            .into_iter()
            .map(|(way, r, solid)| (Some(way), r, solid)),
    );
    let mut ways: Vec<_> = ways.collect();
    for (way, _, solid) in &mut ways {
        let done = deep::raised(name, solid, style);
        if let Some(mut done) = done.or_else(|| lean::trimmed(name, solid, style)) {
            done.upright = way.take();
            return Ok(done);
        }
    }
    // What is left may still be pieces that run along different axes.
    for (way, recognised, solid) in &mut ways {
        let Some(found) = recognised.as_ref().filter(|_| style != Style::Outline) else {
            continue;
        };
        match plan::pieced(found, solid) {
            Ok(plan) => {
                return Ok(Decompiled {
                    source: emit::part(&plan),
                    plan,
                    upright: way.take(),
                    copy_of: None,
                });
            }
            Err(e) => note_why(
                if way.is_some() {
                    "cells(upright)"
                } else {
                    "cells"
                },
                &e,
            ),
        }
    }
    // Recognised rims taken off, the plain part planned, and the rims put back.
    for (way, recognised, solid) in &mut ways {
        let sha = recognised.as_ref().map(|r| r.sha256.as_str());
        if let Some(mut done) = block::unrimmed(name, solid, style, sha) {
            done.upright = way.take();
            return Ok(done);
        }
    }
    Err(why)
}

/// Why a part has no plan, and what was read of it.
type Refused = (String, Option<recognised::Recognised>, Solid);

fn as_it_lies(
    name: &str,
    bytes: Vec<u8>,
    solid: Solid,
    style: Style,
) -> Result<Decompiled, Box<Refused>> {
    // Threads are cut into what the rest of the part is planned as.
    if let Some(plain) = thread::unthreaded(&solid) {
        let mut done = match as_it_lies(name, plain.bytes, plain.solid, style) {
            Ok(done) => done,
            Err(err) => {
                let why = format!(
                    "it has a thread that could be read, but not the rest: {}",
                    err.0
                );
                return Err(Box::new((why, None, solid)));
            }
        };
        done.plan.threads = plain.grooves;
        if let plan::Check::Points(n) = &mut done.plan.check {
            *n += plain.points;
        }
        done.source = emit::part(&done.plan);
        return Ok(done);
    }
    let recognised = match recognised::read_bytes(name, bytes) {
        Ok(r) => r,
        Err(e) => return Err(Box::new((e, None, solid))),
    };
    let plan = match plan::build(&recognised, &solid, style) {
        Ok(p) => p,
        Err(e) => return Err(Box::new((e, Some(recognised), solid))),
    };
    let source = emit::part(&plan);
    Ok(Decompiled {
        plan,
        source,
        upright: None,
        copy_of: None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn clips() -> quiddity::Part {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/tests/fixtures/three_clips.step"
        );
        quiddity::read_step(&std::fs::read(path).unwrap()).unwrap()
    }

    /// Three of one shape, of which the second is turned as well as moved.
    #[test]
    fn a_shape_is_planned_once_and_held_in_every_place_it_has() {
        let part = clips();
        assert!(!copies::worthwhile(&part));
        let mut shapes = Some(Vec::new());
        let done: Vec<Decompiled> = (0..3)
            .map(|i| {
                let (bytes, part) = alone(&part, i).unwrap();
                planned_once(&format!("clip_{i}"), bytes, part, Style::Auto, &mut shapes).unwrap()
            })
            .collect();
        assert_eq!(shapes.unwrap().len(), 1);
        assert!(done[0].copy_of.is_none() && done[0].upright.is_none());
        let first = alone(&part, 0).unwrap().1;
        for (i, d) in done.iter().enumerate().skip(1) {
            assert_eq!(d.copy_of.as_deref(), Some("clip_0"));
            assert!(
                d.source.contains(&format!("part \"Clip {i}\"")),
                "{}",
                d.source
            );
            // Its seat takes every corner of the first one to where the copy has it.
            let seat = d.upright.as_ref().unwrap();
            let y = quiddity::kernel::geom::cross(seat.z, seat.x);
            let copy = alone(&part, i).unwrap().1;
            for (e, f) in first.edges.iter().zip(&copy.edges) {
                let p: [f64; 3] = std::array::from_fn(|k| e.start[k] - seat.origin[k]);
                let there = [seat.x, y, seat.z].map(|d| (0..3).map(|k| d[k] * p[k]).sum::<f64>());
                let off = (0..3).map(|k| (there[k] - f.start[k]).abs());
                assert!(off.fold(0., f64::max) < 1e-6, "{there:?} {:?}", f.start);
            }
        }
    }

    #[test]
    fn a_solid_that_is_not_quite_the_same_is_no_copy() {
        let part = clips();
        let (first, copy) = (alone(&part, 0).unwrap().1, alone(&part, 1).unwrap().1);
        assert!(copies::motion(&first, &copy).is_some());
        let changed = |change: &dyn Fn(&mut quiddity::kernel::brep::Face)| {
            let mut faces = copy.faces.clone();
            faces.iter_mut().for_each(change);
            let solids = vec![quiddity::kernel::brep::Solid::new(
                (0..faces.len()).collect(),
            )];
            quiddity::Part::new(faces, copy.edges.clone(), solids)
        };
        assert!(copies::motion(&first, &changed(&|_| ())).is_some());
        let wider = changed(&|f| {
            if let quiddity::kernel::geom::Surface::Cylinder { radius, .. } = &mut f.surface {
                *radius += 1e-4;
            }
        });
        assert!(copies::motion(&first, &wider).is_none());
        let inside_out = changed(&|f| f.reversed = !f.reversed);
        assert!(copies::motion(&first, &inside_out).is_none());
        let mut edges = copy.edges.clone();
        edges[3].end[1] += 1e-4;
        let solids = vec![quiddity::kernel::brep::Solid::new(
            (0..copy.faces.len()).collect(),
        )];
        let moved = quiddity::Part::new(copy.faces.clone(), edges, solids);
        assert!(copies::motion(&first, &moved).is_none());
        // A mirror image has all the same sizes.
        let flip = first.transformed(&[[-1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.]]);
        assert!(flip.map_or(true, |flip| copies::motion(&first, &flip).is_none()));
    }

    fn unit_normal(v: [f64; 3]) -> [f64; 3] {
        let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        v.map(|c| c / l)
    }

    #[test]
    fn detects_dense_triangulated_meshes_without_flagging_prisms() {
        // 600 planar triangles spread over >64 distinct directions -> tessellated mesh.
        let spread = (0..600).map(|i| {
            let a = f64::from(i) * 0.73;
            let b = f64::from(i) * 0.41;
            unit_normal([a.cos() * b.cos(), a.sin() * b.cos(), b.sin()])
        });
        assert!(is_tessellated_tri_mesh(600, spread));

        // 600 planar triangles sharing only 6 axis-aligned directions -> NOT a sculpt mesh.
        let dirs = [
            [1., 0., 0.],
            [-1., 0., 0.],
            [0., 1., 0.],
            [0., -1., 0.],
            [0., 0., 1.],
            [0., 0., -1.],
        ];
        assert!(!is_tessellated_tri_mesh(
            600,
            (0..600).map(|i| dirs[i % dirs.len()])
        ));

        // Fewer than 500 faces -> NOT flagged even with distinct directions.
        let small = (0..200).map(|i| {
            let a = f64::from(i) * 0.73;
            let b = f64::from(i) * 0.41;
            unit_normal([a.cos() * b.cos(), a.sin() * b.cos(), b.sin()])
        });
        assert!(!is_tessellated_tri_mesh(200, small));

        // Below 90% planar triangles (e.g. mixed analytic + triangles) -> NOT flagged.
        let partial = (0..450).map(|i| {
            let a = f64::from(i) * 0.73;
            let b = f64::from(i) * 0.41;
            unit_normal([a.cos() * b.cos(), a.sin() * b.cos(), b.sin()])
        });
        assert!(!is_tessellated_tri_mesh(600, partial));

        // Exact boundary checks: 499 vs 500 faces, 449/500 vs 450/500 ratio, 63 vs 64 dirs.
        let distinct_dirs = |k: usize| -> Vec<[f64; 3]> {
            (0..k)
                .map(|i| {
                    let a = (i as f64) * std::f64::consts::PI / (k as f64);
                    [a.cos(), a.sin(), 0.]
                })
                .collect()
        };
        let d64 = distinct_dirs(64);
        let d63 = distinct_dirs(63);
        assert!(!is_tessellated_tri_mesh(499, (0..499).map(|i| d64[i % 64])));
        assert!(is_tessellated_tri_mesh(500, (0..450).map(|i| d64[i % 64])));
        assert!(!is_tessellated_tri_mesh(500, (0..449).map(|i| d64[i % 64])));
        assert!(!is_tessellated_tri_mesh(500, (0..500).map(|i| d63[i % 63])));
        // Antiparallel pairs (32 pairs = 64 oriented vectors, only 32 undirected directions).
        let d32 = distinct_dirs(32);
        let antiparallel = (0..500).map(|i| {
            let v = d32[(i / 2) % 32];
            if i % 2 == 0 { v } else { v.map(|c| -c) }
        });
        assert!(!is_tessellated_tri_mesh(500, antiparallel));
    }
}
