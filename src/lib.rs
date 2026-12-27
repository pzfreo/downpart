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
pub mod emit;
mod emit_block;
mod emit_sheet;
pub mod flat;
pub mod partup;
pub mod plan;
pub mod profile;
pub mod recognised;
pub mod shapekit;
pub mod sheet;
pub mod solid;
pub mod turned;
pub mod upright;

use plan::{Plan, Style};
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
            let done = if part.solids[0].faces.len() < part.faces.len() {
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
                    let done = alone(&part, i)
                        .and_then(|(bytes, part)| one(&name, bytes, part, style))
                        .map(|mut d| {
                            d.source = emit::with_seat(&d.source, d.upright.as_ref());
                            d
                        });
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

/// Convert one solid, setting it square to the axes only if it can't be done as it lies.
fn one(
    name: &str,
    bytes: Vec<u8>,
    part: quiddity::Part,
    style: Style,
) -> Result<Decompiled, String> {
    let ways = upright::uprights(&part);
    let why = match as_it_lies(name, bytes, part, style) {
        Ok(done) => return Ok(done),
        Err(e) => e,
    };
    for way in ways {
        let Ok(part) = quiddity::read_step(&way.bytes) else {
            continue;
        };
        if let Ok(mut done) = as_it_lies(name, way.bytes.clone(), part, style) {
            done.upright = Some(way);
            return Ok(done);
        }
    }
    Err(why)
}

fn as_it_lies(
    name: &str,
    bytes: Vec<u8>,
    part: quiddity::Part,
    style: Style,
) -> Result<Decompiled, String> {
    let recognised = recognised::read_bytes(name, bytes)?;
    let plan = plan::build(&recognised, &solid::Solid::new(part), style)?;
    let source = emit::part(&plan);
    Ok(Decompiled {
        plan,
        source,
        upright: None,
    })
}
