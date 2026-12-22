//! What this tool uses of quiddity's recognition document, read through its versioned JSON.

use crate::profile::{Profile, Segment, Shape, Side};
use serde::Deserialize;
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

pub type V3 = [f64; 3];

/// The document versions whose turned-body, hole, chamfer and fillet records this reads.
/// Version 7 differs from 6 only in how freeform faces are listed.
const SCHEMAS: [&str; 2] = ["quiddity-rust/recognition/6", "quiddity-rust/recognition/7"];

#[derive(Clone, Debug)]
pub struct Recognised {
    pub name: String,
    pub sha256: String,
    pub quiddity: String,
    /// Unit direction of the axis.
    pub axis: V3,
    /// A point on the axis, where the profile's axial coordinate is 0.
    pub origin: V3,
    pub profile: Profile,
    pub holes: Vec<Hole>,
    /// Face index to the record that calls it a chamfer or a fillet.
    pub chamfer_faces: BTreeMap<usize, String>,
    pub fillet_faces: BTreeMap<usize, String>,
}

#[derive(Clone, Debug, Deserialize)]
pub struct Hole {
    pub axis: V3,
    pub location: V3,
    pub diameter: f64,
    pub depth: f64,
    pub bottom: String,
    pub cbore: Option<Counterbore>,
    pub spotface: Option<Counterbore>,
    pub csink: Option<Countersink>,
}

#[derive(Clone, Debug, Deserialize)]
pub struct Counterbore {
    pub diameter: f64,
    pub depth: f64,
}

#[derive(Clone, Debug, Deserialize)]
pub struct Countersink {
    pub location: V3,
    pub major_diameter: f64,
    pub included_angle: f64,
}

#[derive(Deserialize)]
struct Document {
    schema_version: String,
    package: Value,
    face_count: usize,
    records: Vec<Record>,
    source_sha256: String,
}

#[derive(Deserialize)]
struct Record {
    id: String,
    family: String,
    faces: Vec<usize>,
    parameters: Value,
}

#[derive(Deserialize)]
struct Body {
    axis: Value,
    axis_point: Option<V3>,
    profile: Vec<RawSegment>,
}

#[derive(Deserialize)]
struct RawSegment {
    kind: String,
    side: String,
    start: [f64; 2],
    end: [f64; 2],
    arc_center: Option<[f64; 2]>,
    arc_sweep: Option<f64>,
    face: usize,
}

pub fn read(path: &Path) -> Result<Recognised, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    let name = path.file_stem().unwrap_or_default().to_string_lossy();
    read_bytes(&name, bytes)
}

pub fn read_bytes(name: &str, bytes: Vec<u8>) -> Result<Recognised, String> {
    let text = quiddity::file_api::recognise_bytes(bytes)?;
    let mut root: Value = serde_json::from_str(&text).map_err(|e| e.to_string())?;
    let document: Document =
        serde_json::from_value(root["document"].take()).map_err(|e| format!("quiddity: {e}"))?;
    if !SCHEMAS.contains(&document.schema_version.as_str()) {
        return Err(format!(
            "quiddity wrote {}, but this tool reads {}",
            document.schema_version,
            SCHEMAS.join(" and ")
        ));
    }

    let bodies: Vec<&Record> = family(&document, "turned_bodies").collect();
    let body: Body = match bodies.as_slice() {
        [one] => serde_json::from_value(one.parameters.clone()).map_err(|e| e.to_string())?,
        [] => return Err(not_turned(&document)),
        many => {
            return Err(format!(
                "{} turned bodies; one per file is supported",
                many.len()
            ));
        }
    };
    // Quiddity lets a turned body have machined flats, which its outline leaves out. Every
    // other face of the body is in the outline, so faces left over belong to another solid.
    if family(&document, "flats").next().is_some() {
        return Err("it has a machined flat, which this version would lose".into());
    }
    let turned: BTreeSet<usize> = bodies[0].faces.iter().copied().collect();
    if turned.len() != document.face_count {
        return Err(format!(
            "only {} of its {} faces are on the turned solid, and this version would lose the rest",
            turned.len(),
            document.face_count
        ));
    }
    let axis = direction(&body.axis).ok_or("quiddity gave the turned body no usable axis")?;
    let origin = body
        .axis_point
        .ok_or("quiddity gave the turned body no axis point")?;
    let profile = Profile::new(body.profile.iter().map(segment).collect::<Result<_, _>>()?)?;

    let holes = family(&document, "holes")
        .map(|r| serde_json::from_value(r.parameters.clone()).map_err(|e| format!("{}: {e}", r.id)))
        .collect::<Result<_, _>>()?;
    let faces = |name| {
        family(&document, name)
            .flat_map(|r| r.faces.iter().map(|f| (*f, r.id.clone())))
            .collect()
    };
    Ok(Recognised {
        name: name.to_string(),
        sha256: document.source_sha256.clone(),
        quiddity: document.package["version"]
            .as_str()
            .unwrap_or("unknown")
            .to_string(),
        axis,
        origin,
        profile,
        holes,
        chamfer_faces: faces("chamfers"),
        fillet_faces: faces("fillets"),
    })
}

fn family<'a>(document: &'a Document, name: &'a str) -> impl Iterator<Item = &'a Record> {
    document.records.iter().filter(move |r| r.family == name)
}

fn not_turned(document: &Document) -> String {
    let mut counts = BTreeMap::new();
    for r in &document.records {
        *counts.entry(r.family.as_str()).or_insert(0) += 1;
    }
    let found: Vec<_> = counts.iter().map(|(f, n)| format!("{f} x{n}")).collect();
    format!(
        "not a fully turned part, which is all this version converts. Quiddity found: {}",
        if found.is_empty() {
            "nothing".into()
        } else {
            found.join(", ")
        }
    )
}

fn direction(axis: &Value) -> Option<V3> {
    match axis.as_str() {
        Some("x") => Some([1., 0., 0.]),
        Some("y") => Some([0., 1., 0.]),
        Some("z") => Some([0., 0., 1.]),
        Some(_) => None,
        None => serde_json::from_value(axis.clone()).ok(),
    }
}

fn segment(raw: &RawSegment) -> Result<Segment, String> {
    let shape = match (raw.arc_center, raw.arc_sweep) {
        (Some(centre), Some(sweep)) => Shape::Arc { centre, sweep },
        _ => match raw.kind.as_str() {
            "cylinder" => Shape::Cylinder,
            "plane_shoulder" => Shape::Shoulder,
            "cone" => Shape::Cone,
            other => return Err(format!("the outline has a {other}, which isn't supported")),
        },
    };
    let side = match raw.side.as_str() {
        "external" => Side::Outside,
        "internal" => Side::Inside,
        _ => Side::Shoulder,
    };
    Ok(Segment {
        shape,
        side,
        start: raw.start,
        end: raw.end,
        face: raw.face,
    })
}
