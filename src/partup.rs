//! An optional check by PartUp, the independent local Partdown compiler.
//!
//! Runs `partup diff <step> <part> --json` and checks that the compiled Partdown matches
//! the STEP solid in place (same solid count, bounding box, and bidirectional surface
//! deviation), regardless of how faces are split.

use serde_json::Value;
use std::path::Path;
use std::process::Command;

/// Largest allowed bounding-box or surface deviation for a geometric match, in mm.
const MAX_DEV_MM: f64 = 0.05;

pub struct Verdict {
    pub matches: bool,
    pub report: String,
}

/// Build the Partdown file with PartUp and compare it with the STEP file.
pub fn compare(cli: &Path, step: &Path, part: &Path) -> Result<Verdict, String> {
    let run = Command::new(cli)
        .arg("diff")
        .args([step, part])
        .arg("--json")
        .output()
        .map_err(|e| format!("cannot run {}: {e}", cli.display()))?;
    let stdout = String::from_utf8_lossy(&run.stdout);
    let stderr = String::from_utf8_lossy(&run.stderr);
    Ok(parse_verdict(&stdout, &stderr))
}

fn max_bbox_delta(val: &Value) -> Option<f64> {
    let mut best = 0.0_f64;
    for key in ["delta_bbox_min_mm", "delta_bbox_max_mm"] {
        let arr = val[key].as_array()?;
        if arr.len() != 3 {
            return None;
        }
        for elem in arr {
            let v = elem.as_f64().filter(|x| x.is_finite())?;
            best = best.max(v.abs());
        }
    }
    Some(best)
}

fn parse_verdict(stdout: &str, stderr: &str) -> Verdict {
    let Ok(val) = serde_json::from_str::<Value>(stdout) else {
        let msg = [stdout.trim(), stderr.trim()]
            .into_iter()
            .filter(|s| !s.is_empty())
            .collect::<Vec<_>>()
            .join("\n");
        return Verdict {
            matches: false,
            report: format!("ERROR (partup): {msg}"),
        };
    };
    if !val["ok"].as_bool().unwrap_or(false) {
        let errs: Vec<String> = val["errors"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|e| {
                let msg = e["message"].as_str()?;
                match (e["line"].as_u64(), e["column"].as_u64()) {
                    (Some(l), Some(c)) => Some(format!("{l}:{c}: {msg}")),
                    _ => Some(msg.to_string()),
                }
            })
            .collect();
        let detail = if errs.is_empty() {
            stderr.trim().to_string()
        } else {
            errs.join("; ")
        };
        return Verdict {
            matches: false,
            report: format!("ERROR (partup): {detail}"),
        };
    }
    let unchanged = val["unchanged"].as_bool().unwrap_or(false);
    let delta_solids = val["delta_solids"].as_i64().unwrap_or(1);
    let delta_volume = val["delta_volume_mm3"].as_f64().unwrap_or(f64::INFINITY);
    let max_bbox = max_bbox_delta(&val).unwrap_or(f64::INFINITY);
    let surface_dev = val["analysis"]["max_surface_deviation_mm"]
        .as_f64()
        .filter(|x| x.is_finite());
    let matches = unchanged
        || (delta_solids == 0
            && max_bbox <= MAX_DEV_MM
            && surface_dev.is_some_and(|dev| dev <= MAX_DEV_MM));
    let tag = if matches { "MATCH" } else { "DIFF" };
    let dev_note = match surface_dev {
        Some(dev) => format!(", dev={dev:.4} mm"),
        None => String::new(),
    };
    let report = format!(
        "{tag} (partup: solids={delta_solids:+}, dV={delta_volume:+.4} mm³, dB={max_bbox:.4} mm{dev_note})"
    );
    Verdict { matches, report }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_missing_bbox_and_missing_surface_dev() {
        let missing_bbox = r#"{"ok":true,"unchanged":false,"delta_solids":0,"delta_volume_mm3":0.0,"analysis":{"max_surface_deviation_mm":0.0}}"#;
        assert!(!parse_verdict(missing_bbox, "").matches);

        let missing_dev = r#"{"ok":true,"unchanged":false,"delta_solids":0,"delta_volume_mm3":0.0,"delta_bbox_min_mm":[0,0,0],"delta_bbox_max_mm":[0,0,0]}"#;
        assert!(!parse_verdict(missing_dev, "").matches);

        let unchanged = r#"{"ok":true,"unchanged":true,"delta_solids":0,"delta_volume_mm3":0.0,"delta_bbox_min_mm":[0,0,0],"delta_bbox_max_mm":[0,0,0]}"#;
        assert!(parse_verdict(unchanged, "").matches);

        let geom_match = r#"{"ok":true,"unchanged":false,"delta_solids":0,"delta_volume_mm3":0.0,"delta_bbox_min_mm":[0,0,0],"delta_bbox_max_mm":[0,0,0],"analysis":{"max_surface_deviation_mm":0.001}}"#;
        assert!(parse_verdict(geom_match, "").matches);

        let err = r#"{"ok":false,"errors":[{"line":4,"column":2,"message":"bad arc"}]}"#;
        let v = parse_verdict(err, "");
        assert!(!v.matches && v.report.contains("4:2: bad arc"));

        let non_json = parse_verdict("", "crash");
        assert!(!non_json.matches && non_json.report.contains("crash"));
    }
}
