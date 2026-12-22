//! An optional check by the user's own copy of 3D Builds' command, which is not part of
//! this project. It has no stable interface, so only its verdict line is read.

use std::path::Path;
use std::process::Command;

pub struct Verdict {
    pub matches: bool,
    pub report: String,
}

/// Build the Partdown file and compare it with the STEP file.
pub fn compare(cli: &Path, step: &Path, part: &Path) -> Result<Verdict, String> {
    let run = Command::new("node")
        .arg(cli)
        .arg("compare")
        .args([step, part])
        .arg("--in-place")
        .output()
        .map_err(|e| format!("cannot run node: {e}"))?;
    let report = [&run.stdout[..], &run.stderr[..]]
        .map(|b| String::from_utf8_lossy(b).trim().to_string())
        .join("\n");
    Ok(Verdict {
        matches: report.lines().any(|l| l.starts_with("MATCH")),
        report,
    })
}
