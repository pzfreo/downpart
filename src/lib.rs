//! STEP to Partdown, for turned parts.
//!
//! ```text
//! STEP -> recognised (quiddity) -> profile -> plan -> check -> emit
//! ```
//!
//! The plan holds typed sizes and no source text, so it can be checked against the
//! original outline here, without a modelling kernel, and written out by `emit`.

pub mod emit;
pub mod plan;
pub mod profile;
pub mod recognised;
pub mod shapekit;

use plan::{Plan, Style};
use std::path::Path;

/// One finished conversion.
pub struct Decompiled {
    pub plan: Plan,
    pub source: String,
}

/// Read, recognise, plan, check and write one STEP file.
pub fn decompile(path: &Path, style: Style) -> Result<Decompiled, String> {
    let recognised = recognised::read(path)?;
    let plan = plan::build(&recognised, style)?;
    let source = emit::part(&plan);
    Ok(Decompiled { plan, source })
}
