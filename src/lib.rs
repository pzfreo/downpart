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
pub mod profile;
pub mod recognised;
pub mod shapekit;
pub mod sheet;
pub mod solid;
pub mod thread;
pub mod tube;
pub mod turned;
pub mod upright;

use plan::{Plan, Style};
use solid::Solid;
use std::path::Path;
use upright::Upright;

/// One finished conversion.
pub struct Decompiled {
    pub plan: Plan,
    pub source: String,
    /// Set if the part lay at an angle and was made square to the axes.
    pub upright: Option<Upright>,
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
    let part = quiddity::read_step(&bytes).map_err(|e| e.to_string())?;
    let name = path.file_stem().unwrap_or_default().to_string_lossy();
    match part.solids.len() {
        0 => Err("the file has no solid, only surfaces".into()),
        1 => {
            // Loose surfaces, such as those that mark where to measure, aren't the part's.
            let done = if is_tessellated_solid(&part, 0) {
                Err(tessellated_error(part.solids[0].faces.len()))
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
            let parts: Vec<_> = (0..many)
                .map(|i| {
                    let name = format!("{stem}_{}", i + 1);
                    let done = if is_tessellated_solid(&part, i) {
                        Err(tessellated_error(part.solids[i].faces.len()))
                    } else {
                        alone(&part, i)
                            .and_then(|(bytes, part)| one(&name, bytes, part, style))
                            .map(|mut d| {
                                d.source = emit::with_seat(&d.source, d.upright.as_ref());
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
    if !part.solids.is_empty() && is_tessellated_solid(&part, 0) {
        return Err(tessellated_error(part.solids[0].faces.len()));
    }
    // Faces stored as splines that are planes, cylinders and the like are read as those first,
    // and as they are stored if that doesn't do.
    let mut failed = Vec::new();
    for (bytes, part) in plain::plain(&part).into_iter().chain([(bytes, part)]) {
        match as_it_lies(name, bytes, Solid::new(part), style) {
            Ok(done) => return Ok(done),
            Err(err) => failed.push(*err),
        }
    }
    let mut square = Vec::new();
    for (_, _, Solid { part, .. }) in &failed {
        for way in upright::uprights(part) {
            let Ok(part) = quiddity::read_step(&way.bytes) else {
                continue;
            };
            match as_it_lies(name, way.bytes.clone(), Solid::new(part), style) {
                Ok(mut done) => {
                    done.upright = Some(way);
                    return Ok(done);
                }
                Err(err) => square.push((way, err.2)),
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
        if let Ok(plan) = plan::skewed(found, solid) {
            return Ok(Decompiled {
                source: emit::part(&plan),
                plan,
                upright: None,
            });
        }
    }
    let ways = failed.into_iter().map(|f| (None, f.2));
    let ways = ways.chain(square.into_iter().map(|(way, solid)| (Some(way), solid)));
    for (way, Solid { part, .. }) in ways {
        let done = deep::raised(name, part, style);
        let done = done.or_else(|part| lean::trimmed(name, *part, style).ok_or(()));
        if let Ok(mut done) = done {
            done.upright = way;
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
    })
}

#[cfg(test)]
mod tests {
    use super::*;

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
