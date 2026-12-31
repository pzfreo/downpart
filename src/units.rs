//! Pre-read STEP checks for what Quiddity 0.7.4 does not read safely.
//!
//! 1. **One unit for the whole file**: Quiddity 0.7.4 takes every length, and every placement's
//!    offset, to be in the unit of the file's first unit context. A solid in another unit comes
//!    out at the wrong size, and an offset in another unit puts a part in the wrong place.
//! 2. **Geometry placed by `MAPPED_ITEM`**: Quiddity 0.7.4 ignores `MAPPED_ITEM` transforms when
//!    reading shape representations, silently leaving mapped copies out or at the origin.
//!
//! Until Quiddity handles both, Downpart refuses any file where either would change the shape.

use quiddity::kernel::p21::{Attribute, Document, RawEntity, streaming};
use std::collections::{BTreeMap, BTreeSet};

const MAPPED_ITEM_ERR: &str =
    "a MAPPED_ITEM places a copy of geometry that Downpart can't read yet";
/// An offset this small, in its own unit, is where it is in any unit.
const NO_OFFSET: f64 = 1e-9;

#[derive(Clone, Copy, Debug)]
enum LengthUnit {
    /// Millimetres per representation length unit (mm = 1.0, cm = 10.0, in = 25.4, m = 1000.0).
    Millimetres(f64),
    /// The representation context declares no length unit, which is read as millimetres.
    Missing,
    /// A length unit is declared, but its scale in millimetres could not be determined.
    Unknown,
}

impl LengthUnit {
    fn mm(self) -> Option<f64> {
        match self {
            Self::Millimetres(mm) => Some(mm),
            Self::Missing => Some(1.),
            Self::Unknown => None,
        }
    }
}

/// Checks `bytes` for what Quiddity 0.7.4 would silently misplace, resize or drop:
/// - solid, shell or surface geometry in another unit than the file's first;
/// - a placement whose offset is in another unit than that, unless there is no offset;
/// - a shape representation holding a `MAPPED_ITEM` whose mapped representation reaches any
///   geometry, or cannot be followed cleanly, unless it's all there is and isn't moved.
///
/// Uses Quiddity's streaming Part 21 scanner in a single pass for normal files, copying only the
/// handful of unit, context, representation, and placement records. Malformed STEP input is
/// ignored here so `quiddity::read_step` reports its own parse error unchanged.
pub(crate) fn check(bytes: &[u8]) -> Result<(), String> {
    let mut kept: Vec<u8> = Vec::new();
    let scan = streaming::scan_structure(bytes, 64 * 1024, |event| {
        if let streaming::Event::Instance(inst, text) = event {
            let only = inst.types.iter().count() == 1;
            let keep = |ty: &str| {
                is_context_type(ty)
                    || is_unit_or_rep_type(ty)
                    || (only && eq_ci(ty, "REPRESENTATION"))
            };
            if inst.types.iter().any(keep) {
                kept.extend_from_slice(text);
                kept.push(b'\n');
            }
        }
        Ok(())
    });
    if scan.is_err() {
        return Ok(());
    }
    let Some(doc) = document(&kept) else {
        return Ok(());
    };
    check_document(bytes, &doc)
}

/// Some records of a file, as a file of their own.
fn document(records: &[u8]) -> Option<Document> {
    let mut mini = Vec::with_capacity(records.len() + 192);
    mini.extend_from_slice(
        b"ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\n\
          FILE_NAME('','',(''),(''),'','','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\n\
          ENDSEC;\nDATA;\n",
    );
    mini.extend_from_slice(records);
    mini.extend_from_slice(b"ENDSEC;\nEND-ISO-10303-21;\n");
    Document::parse(mini).ok()
}

fn eq_ci(a: &str, b: &str) -> bool {
    a.eq_ignore_ascii_case(b)
}

fn any_eq_ci(s: &str, list: &[&str]) -> bool {
    list.iter().any(|&w| eq_ci(s, w))
}

fn ends_with_ci(s: &str, suffix: &str) -> bool {
    s.len() >= suffix.len()
        && s.as_bytes()[s.len() - suffix.len()..].eq_ignore_ascii_case(suffix.as_bytes())
}

fn contains_ci(s: &str, needle: &str) -> bool {
    s.len() >= needle.len()
        && s.as_bytes()
            .windows(needle.len())
            .any(|w| w.eq_ignore_ascii_case(needle.as_bytes()))
}

fn is_context_type(ty: &str) -> bool {
    eq_ci(ty, "REPRESENTATION_CONTEXT")
        || ends_with_ci(ty, "_REPRESENTATION_CONTEXT")
        || ends_with_ci(ty, "_ASSIGNED_CONTEXT")
}

fn is_shape_rep_type(ty: &str) -> bool {
    contains_ci(ty, "SHAPE_REPRESENTATION")
        && !any_eq_ci(
            ty,
            &[
                "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION",
                "SHAPE_DEFINITION_REPRESENTATION",
                "SHAPE_REPRESENTATION_RELATIONSHIP",
            ],
        )
}

fn is_candidate_rep(entity: &RawEntity) -> bool {
    has_type(entity, is_shape_rep_type)
        || match entity {
            RawEntity::Simple { name, .. } => eq_ci(name, "REPRESENTATION"),
            RawEntity::Complex { parts, .. } => {
                parts.len() == 1 && eq_ci(&parts[0].name, "REPRESENTATION")
            }
        }
}

fn is_unit_or_rep_type(ty: &str) -> bool {
    is_shape_rep_type(ty)
        || any_eq_ci(
            ty,
            &[
                "SI_UNIT",
                "CONVERSION_BASED_UNIT",
                "LENGTH_UNIT",
                "LENGTH_MEASURE_WITH_UNIT",
                "MEASURE_WITH_UNIT",
                "REPRESENTATION_RELATIONSHIP",
                "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION",
                "SHAPE_REPRESENTATION_RELATIONSHIP",
                "SHAPE_DEFINITION_REPRESENTATION",
                "ITEM_DEFINED_TRANSFORMATION",
                "REPRESENTATION_MAP",
                "MAPPED_ITEM",
                "GEOMETRIC_SET",
            ],
        )
}

/// Faces and what is made of them. A surface or a plane by itself is no part of a shape.
fn is_geometry_type(ty: &str) -> bool {
    ends_with_ci(ty, "_FACE")
        || ends_with_ci(ty, "_SOLID")
        || ends_with_ci(ty, "_SHELL")
        || any_eq_ci(
            ty,
            &[
                "MANIFOLD_SOLID_BREP",
                "BREP_WITH_VOIDS",
                "FACETED_BREP",
                "SOLID_MODEL",
                "SOLID_REPLICA",
                "BOOLEAN_RESULT",
                "BOXED_HALF_SPACE",
                "BLOCK",
                "RIGHT_ANGULAR_WEDGE",
                "SPHERE",
                "RIGHT_CIRCULAR_CONE",
                "RIGHT_CIRCULAR_CYLINDER",
                "TORUS",
                "ELLIPSOID",
                "SHELL_BASED_SURFACE_MODEL",
                "FACE_BASED_SURFACE_MODEL",
                "CONNECTED_FACE_SET",
                "CONNECTED_FACE_SUB_SET",
                "TESSELLATED_SURFACE_SET",
                "TRIANGULATED_SURFACE_SET",
                "FACE",
                "FACE_SURFACE",
            ],
        )
}

fn check_document(bytes: &[u8], doc: &Document) -> Result<(), String> {
    let mut rep_ctx: BTreeMap<u64, u64> = BTreeMap::new();
    let mut rep_items: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut geom_sets: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    // Each REPRESENTATION_MAP's origin and mapped representation, and each MAPPED_ITEM's map and
    // target.
    let mut rep_maps: BTreeMap<u64, (Option<u64>, u64)> = BTreeMap::new();
    let mut mapped_items: BTreeMap<u64, Option<(u64, Option<u64>)>> = BTreeMap::new();

    for (id, entity) in doc.iter() {
        if is_candidate_rep(entity)
            && let Some((items, ctx)) = representation_items_and_ctx(entity)
        {
            rep_ctx.insert(id, ctx);
            rep_items.insert(id, items);
        }
        if let Some(elems) = geometric_set_elements(entity) {
            geom_sets.insert(id, elems);
        }
        if let Some(map) = representation_map(entity) {
            rep_maps.insert(id, map);
        }
        if has_exact_type(entity, "MAPPED_ITEM") {
            mapped_items.insert(id, mapped_item(entity));
        }
    }
    // Representations whose unit isn't the one that the whole file is read in.
    let unit = |ctx| resolve_context_unit(doc, ctx);
    let file_unit = file_context(bytes, doc).map_or(LengthUnit::Missing, unit);
    let mut same: BTreeMap<u64, bool> = BTreeMap::new();
    let mut read_right = |ctx: u64| {
        *same.entry(ctx).or_insert_with(|| {
            let both = file_unit.mm().zip(unit(ctx).mm());
            both.is_some_and(|(a, b)| same_unit(a, b))
        })
    };
    let odd = rep_ctx.iter().filter(|(_, ctx)| !read_right(**ctx));
    let other_unit: BTreeSet<u64> = odd.map(|(rep, _)| *rep).collect();
    let clash = |what: &str, rep: u64| {
        format!(
            "the file has different length units ({} and {}), and {what} in the first",
            unit_name(unit(rep_ctx[&rep])),
            unit_name(file_unit)
        )
    };
    let inner = |rep: &u64| {
        let items = rep_items.get(rep).into_iter().flatten();
        items.flat_map(|i| {
            geom_sets
                .get(i)
                .map_or(std::slice::from_ref(i), Vec::as_slice)
        })
    };
    for rep in &other_unit {
        if has_any_geometry(bytes, &inner(rep).copied().collect()) {
            return Err(clash("geometry is", *rep));
        }
    }

    // Links between representations (for mapped geometry), and the frames of placements that are in
    // another unit.
    let mut links: BTreeMap<u64, BTreeSet<u64>> = BTreeMap::new();
    let mut placed = false;
    let mut parts: BTreeSet<u64> = BTreeSet::new();
    let mut offsets: BTreeMap<u64, u64> = BTreeMap::new();
    for (_, entity) in doc.iter() {
        let defines = find_attrs(entity, |n| eq_ci(n, "SHAPE_DEFINITION_REPRESENTATION"));
        parts.extend(defines.and_then(<[Attribute]>::last).and_then(entity_ref));
        let Some((r1, r2)) = relationship_reps(entity) else {
            continue;
        };
        if !rep_ctx.contains_key(&r1) || !rep_ctx.contains_key(&r2) {
            continue;
        }
        links.entry(r1).or_default().insert(r2);
        links.entry(r2).or_default().insert(r1);
        if !has_exact_type(entity, "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION") {
            continue;
        }
        placed = true;
        let Some(&odd) = [r1, r2].iter().find(|r| other_unit.contains(r)) else {
            continue;
        };
        let Some(frames) = transformation_frames(doc, entity) else {
            return Err(clash("an offset is", odd));
        };
        // The first is in the first representation and the second in the second, and in its unit.
        let pairs = [(r1, frames[0]), (r2, frames[1])];
        let known = pairs.iter().all(|(r, f)| rep_items[r].contains(f));
        for (rep, frame) in pairs {
            if !known || other_unit.contains(&rep) {
                offsets.insert(frame, odd);
            }
        }
    }

    // What the MAPPED_ITEMs of shape representations reach.
    let mut maps: Vec<(u64, u64)> = Vec::new();
    let mut copied: BTreeSet<u64> = BTreeSet::new();
    let mut once = !placed;
    let mut reached: BTreeSet<u64> = BTreeSet::new();
    let mut stack: Vec<u64> = Vec::new();
    for (rep, items) in &rep_items {
        for item in items {
            let Some(mapped) = mapped_items.get(item) else {
                continue;
            };
            let (map, target) = mapped.ok_or(MAPPED_ITEM_ERR)?;
            let (origin, child) = *rep_maps.get(&map).ok_or(MAPPED_ITEM_ERR)?;
            if !rep_items.contains_key(&child) {
                return Err(MAPPED_ITEM_ERR.into());
            }
            once &= copied.insert(child);
            once &= !other_unit.contains(rep) && !other_unit.contains(&child);
            match (origin, target) {
                (Some(a), Some(b)) => maps.push((a, b)),
                _ => once = false,
            }
            stack.push(child);
        }
    }
    while let Some(rep) = stack.pop() {
        if reached.insert(rep) {
            stack.extend(links.get(&rep).into_iter().flatten());
        }
    }
    let items: BTreeSet<u64> = reached.iter().flat_map(inner).copied().collect();
    let copies = !items.is_empty() && has_any_geometry(bytes, &items);
    if copies {
        // A copy is only read where there is nothing else, and a copy of a part stands there twice.
        let others = rep_items.keys().filter(|r| !reached.contains(r));
        let others: BTreeSet<u64> = others.flat_map(inner).copied().collect();
        if !once
            || !reached.is_disjoint(&parts)
            || has_any_geometry(bytes, &others)
            || has_solid_beside(bytes, &items)
        {
            return Err(MAPPED_ITEM_ERR.into());
        }
    }

    let mut wanted: BTreeSet<u64> = offsets.keys().copied().collect();
    if copies {
        wanted.extend(maps.iter().flat_map(|(a, b)| [*a, *b]));
    }
    if wanted.is_empty() {
        return Ok(());
    }
    let frames = read_frames(bytes, &wanted);
    for (frame, rep) in &offsets {
        let still = |f: &Frame| f[0].iter().all(|c| c.abs() <= NO_OFFSET);
        if !frames.get(frame).is_some_and(still) {
            return Err(clash("an offset is", *rep));
        }
    }
    let stays = |(a, b): &(u64, u64)| frames.contains_key(a) && frames.get(a) == frames.get(b);
    if copies && !maps.iter().all(stays) {
        return Err(MAPPED_ITEM_ERR.into());
    }
    Ok(())
}

/// The unit context that Quiddity reads the whole file in: the lowest numbered complex one, or
/// else the lowest numbered simple one, without those that name a unit that isn't there.
fn file_context(bytes: &[u8], doc: &Document) -> Option<u64> {
    let mut all: Vec<(bool, u64, Vec<u64>)> = doc
        .iter()
        .filter_map(|(id, e)| Some((matches!(e, RawEntity::Simple { .. }), id, context_units(e)?)))
        .collect();
    all.sort_unstable();
    let mut absent: BTreeSet<u64> = all.iter().flat_map(|c| c.2.iter().copied()).collect();
    absent.retain(|u| doc.get(*u).is_none());
    if !absent.is_empty() {
        // Most of these are units of something else, which weren't kept.
        for (id, _) in records(bytes, &absent).iter().flat_map(Document::iter) {
            absent.remove(&id);
        }
    }
    let whole = |c: &&(bool, u64, Vec<u64>)| !c.2.iter().any(|u| absent.contains(u));
    all.iter().find(whole).map(|c| c.1)
}

/// The units that a context names.
fn context_units(entity: &RawEntity) -> Option<Vec<u64>> {
    let attrs = find_attrs(entity, |n| eq_ci(n, "GLOBAL_UNIT_ASSIGNED_CONTEXT"))?;
    // Complex: GLOBAL_UNIT_ASSIGNED_CONTEXT((units)); simple: (id, type, (units)).
    attrs.iter().find_map(list_entity_refs)
}

/// The two frames of a placement's ITEM_DEFINED_TRANSFORMATION.
fn transformation_frames(doc: &Document, placement: &RawEntity) -> Option<[u64; 2]> {
    let attrs = find_attrs(placement, |n| {
        eq_ci(n, "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION")
    })?;
    let Attribute::EntityRef(by) = attrs.last()? else {
        return None;
    };
    let attrs = find_attrs(doc.get(*by)?, |n| eq_ci(n, "ITEM_DEFINED_TRANSFORMATION"))?;
    match attrs.get(attrs.len().checked_sub(2)?..)? {
        [Attribute::EntityRef(a), Attribute::EntityRef(b)] => Some([*a, *b]),
        _ => None,
    }
}

/// A placement's origin, axis and reference direction, as written.
type Frame = [[f64; 3]; 3];

/// The AXIS2_PLACEMENT_3Ds of these numbers, without those that can't be read.
fn read_frames(bytes: &[u8], ids: &BTreeSet<u64>) -> BTreeMap<u64, Frame> {
    let mut parts: BTreeMap<u64, [Option<u64>; 3]> = BTreeMap::new();
    for (id, entity) in records(bytes, ids).iter().flat_map(Document::iter) {
        let attrs = find_attrs(entity, |n| eq_ci(n, "AXIS2_PLACEMENT_3D"));
        if let Some([_, Attribute::EntityRef(at), axis, reference]) = attrs {
            let part = |a: &Attribute| match a {
                Attribute::EntityRef(id) => Some(Some(*id)),
                Attribute::Unset => Some(None),
                _ => None,
            };
            if let (Some(axis), Some(reference)) = (part(axis), part(reference)) {
                parts.insert(id, [Some(*at), axis, reference]);
            }
        }
    }
    let wanted: BTreeSet<u64> = parts.values().flatten().flatten().copied().collect();
    let mut triples: BTreeMap<u64, [f64; 3]> = BTreeMap::new();
    for (id, entity) in records(bytes, &wanted).iter().flat_map(Document::iter) {
        let attrs = find_attrs(entity, |n| any_eq_ci(n, &["CARTESIAN_POINT", "DIRECTION"]));
        if let Some(Attribute::List(c)) = attrs.and_then(<[Attribute]>::last)
            && let [Some(x), Some(y), Some(z)] = [0, 1, 2].map(|i| c.get(i).and_then(numeric_value))
        {
            triples.insert(id, [x, y, z]);
        }
    }
    // An axis that isn't given is along z, and a reference direction along x.
    let left_out = [[0.; 3], [0., 0., 1.], [1., 0., 0.]];
    let frame = |refs: [Option<u64>; 3]| -> Option<Frame> {
        let mut out = left_out;
        for (slot, id) in out.iter_mut().zip(refs) {
            if let Some(id) = id {
                *slot = *triples.get(&id)?;
            }
        }
        Some(out)
    };
    let read = parts.iter().filter_map(|(id, r)| Some((*id, frame(*r)?)));
    read.collect()
}

/// The records of these numbers.
fn records(bytes: &[u8], ids: &BTreeSet<u64>) -> Option<Document> {
    let mut kept = Vec::new();
    let _ = streaming::scan_structure(bytes, 64 * 1024, |event| {
        if let streaming::Event::Instance(inst, text) = event
            && ids.contains(&inst.id)
        {
            kept.extend_from_slice(text);
            kept.push(b'\n');
        }
        Ok(())
    });
    document(&kept)
}

/// Whether the file has a solid that isn't one of these, wherever it's listed.
fn has_solid_beside(bytes: &[u8], ids: &BTreeSet<u64>) -> bool {
    let is_solid = |ty: &str| {
        let solids = ["BREP_WITH_VOIDS", "FACETED_BREP", "MANIFOLD_SOLID_BREP"];
        any_eq_ci(ty, &solids) || ends_with_ci(ty, "_SOLID")
    };
    let mut found = false;
    let _ = streaming::scan_structure(bytes, 64 * 1024, |event| {
        if let streaming::Event::Instance(inst, _) = event {
            found |= !ids.contains(&inst.id) && inst.types.iter().any(is_solid);
        }
        Ok(())
    });
    found
}

fn has_any_geometry(bytes: &[u8], ids: &BTreeSet<u64>) -> bool {
    let mut found = false;
    let _ = streaming::scan_structure(bytes, 64 * 1024, |event| {
        if !found
            && let streaming::Event::Instance(inst, _) = event
            && ids.contains(&inst.id)
            && inst.types.iter().any(is_geometry_type)
        {
            found = true;
        }
        Ok(())
    });
    found
}

fn same_unit(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-9 * a.max(b)
}

fn unit_name(unit: LengthUnit) -> String {
    let Some(mm) = unit.mm() else {
        return "an unknown unit".into();
    };
    if same_unit(mm, 1.0) {
        "mm".into()
    } else if same_unit(mm, 10.0) {
        "cm".into()
    } else if same_unit(mm, 1000.0) {
        "m".into()
    } else if same_unit(mm, 25.4) {
        "in".into()
    } else if same_unit(mm, 304.8) {
        "ft".into()
    } else {
        format!("{mm} mm")
    }
}

fn has_type(entity: &RawEntity, pred: impl Fn(&str) -> bool) -> bool {
    match entity {
        RawEntity::Simple { name, .. } => pred(name),
        RawEntity::Complex { parts, .. } => parts.iter().any(|p| pred(&p.name)),
    }
}

fn has_exact_type(entity: &RawEntity, want: &str) -> bool {
    has_type(entity, |name| eq_ci(name, want))
}

fn find_attrs(entity: &RawEntity, pred: impl Fn(&str) -> bool) -> Option<&[Attribute]> {
    match entity {
        RawEntity::Simple {
            name, attributes, ..
        } if pred(name) => Some(attributes),
        RawEntity::Complex { parts, .. } => parts
            .iter()
            .find(|p| pred(&p.name))
            .map(|p| p.attributes.as_slice()),
        _ => None,
    }
}

fn list_entity_refs(attr: &Attribute) -> Option<Vec<u64>> {
    let Attribute::List(list) = attr else {
        return None;
    };
    Some(
        list.iter()
            .filter_map(|a| match a {
                Attribute::EntityRef(id) => Some(*id),
                _ => None,
            })
            .collect(),
    )
}

fn representation_items_and_ctx(entity: &RawEntity) -> Option<(Vec<u64>, u64)> {
    // REPRESENTATION(name, items, context_of_items) — on a complex entity the attributes live on
    // the REPRESENTATION leaf even when a subtype leaf sorts earlier alphabetically.
    let attrs = find_attrs(entity, |n| eq_ci(n, "REPRESENTATION"))
        .filter(|a| a.len() >= 3)
        .or_else(|| find_attrs(entity, is_shape_rep_type))?;
    let Attribute::EntityRef(ctx) = attrs.get(2)? else {
        return None;
    };
    let items = attrs.get(1).and_then(list_entity_refs).unwrap_or_default();
    Some((items, *ctx))
}

fn relationship_reps(entity: &RawEntity) -> Option<(u64, u64)> {
    // REPRESENTATION_RELATIONSHIP(name, description, rep_1, rep_2), either on the base leaf of a
    // complex entity or directly on a simple subtype instance.
    let attrs = find_attrs(entity, |n| eq_ci(n, "REPRESENTATION_RELATIONSHIP"))
        .filter(|a| a.len() >= 4)
        .or_else(|| {
            find_attrs(entity, |n| {
                any_eq_ci(
                    n,
                    &[
                        "SHAPE_REPRESENTATION_RELATIONSHIP",
                        "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION",
                    ],
                )
            })
        })?;
    let (Attribute::EntityRef(r1), Attribute::EntityRef(r2)) = (attrs.get(2)?, attrs.get(3)?)
    else {
        return None;
    };
    Some((*r1, *r2))
}

fn entity_ref(attr: &Attribute) -> Option<u64> {
    match attr {
        Attribute::EntityRef(id) => Some(*id),
        _ => None,
    }
}

/// A REPRESENTATION_MAP's origin and what it maps.
fn representation_map(entity: &RawEntity) -> Option<(Option<u64>, u64)> {
    let attrs = find_attrs(entity, |n| eq_ci(n, "REPRESENTATION_MAP"))?;
    Some((
        attrs.first().and_then(entity_ref),
        entity_ref(attrs.get(1)?)?,
    ))
}

/// A MAPPED_ITEM's map and target, which are the last two whether or not its name comes first.
fn mapped_item(entity: &RawEntity) -> Option<(u64, Option<u64>)> {
    let attrs = find_attrs(entity, |n| eq_ci(n, "MAPPED_ITEM"))?;
    let map = attrs.get(attrs.len().checked_sub(2)?)?;
    Some((entity_ref(map)?, attrs.last().and_then(entity_ref)))
}

fn geometric_set_elements(entity: &RawEntity) -> Option<Vec<u64>> {
    let attrs = find_attrs(entity, |n| eq_ci(n, "GEOMETRIC_SET"))?;
    attrs.iter().find_map(list_entity_refs)
}

fn resolve_context_unit(doc: &Document, ctx_id: u64) -> LengthUnit {
    let Some(ctx) = doc.get(ctx_id) else {
        return LengthUnit::Unknown;
    };
    let Some(units) = context_units(ctx) else {
        return LengthUnit::Missing;
    };
    let mut found: Option<f64> = None;
    let mut found_unknown = false;
    for uid in units {
        match resolve_length_unit(doc, uid, 0) {
            Some(LengthUnit::Millimetres(mm)) => match found {
                None => found = Some(mm),
                Some(prev) if !same_unit(prev, mm) => return LengthUnit::Unknown,
                Some(_) => {}
            },
            Some(LengthUnit::Unknown) => found_unknown = true,
            Some(LengthUnit::Missing) | None => {}
        }
    }
    if found_unknown {
        LengthUnit::Unknown
    } else if let Some(mm) = found {
        LengthUnit::Millimetres(mm)
    } else {
        LengthUnit::Missing
    }
}

/// Returns `Some(LengthUnit)` if `uid` is a length unit (known or unknown), or `None` if it is a
/// non-length unit such as an angle or solid-angle unit.
fn resolve_length_unit(doc: &Document, uid: u64, depth: u8) -> Option<LengthUnit> {
    if depth > 8 {
        return Some(LengthUnit::Unknown);
    }
    let entity = doc.get(uid)?;
    let has_length_tag = has_exact_type(entity, "LENGTH_UNIT");
    let has_non_length_tag = has_type(entity, |n| {
        any_eq_ci(
            n,
            &[
                "AREA_UNIT",
                "VOLUME_UNIT",
                "PLANE_ANGLE_UNIT",
                "SOLID_ANGLE_UNIT",
                "MASS_UNIT",
                "TIME_UNIT",
            ],
        )
    });
    if has_non_length_tag && !has_length_tag {
        return None;
    }

    if let Some(cbu) = find_attrs(entity, |n| eq_ci(n, "CONVERSION_BASED_UNIT")) {
        // Complex: (name, conversion_factor); simple: (dimensions, name, conversion_factor).
        let Some(Attribute::EntityRef(mw_id)) = (cbu.len() >= 2).then(|| cbu.last()).flatten()
        else {
            return has_length_tag.then_some(LengthUnit::Unknown);
        };
        return resolve_measure_with_unit(doc, *mw_id, has_length_tag, depth + 1);
    }

    if let Some(si) = find_attrs(entity, |n| eq_ci(n, "SI_UNIT")) {
        // Complex: SI_UNIT(prefix, name); simple: SI_UNIT(dimensions, prefix, name).
        if si.len() < 2 {
            return has_length_tag.then_some(LengthUnit::Unknown);
        }
        let is_metre = matches!(si.last(), Some(Attribute::Enum(n)) if eq_ci(n, "METRE"));
        if !is_metre {
            return has_length_tag.then_some(LengthUnit::Unknown);
        }
        let mult = match si.get(si.len() - 2) {
            Some(Attribute::Unset) => 1.0,
            Some(Attribute::Enum(p)) => match si_prefix_scale(p) {
                Some(s) => s,
                None => return Some(LengthUnit::Unknown),
            },
            _ => return Some(LengthUnit::Unknown),
        };
        return Some(LengthUnit::Millimetres(mult * 1000.0));
    }

    has_length_tag.then_some(LengthUnit::Unknown)
}

fn resolve_measure_with_unit(
    doc: &Document,
    mw_id: u64,
    known_length: bool,
    depth: u8,
) -> Option<LengthUnit> {
    let Some(mw) = doc.get(mw_id) else {
        return known_length.then_some(LengthUnit::Unknown);
    };
    let Some(attrs) = find_attrs(mw, |n| eq_ci(n, "MEASURE_WITH_UNIT"))
        .filter(|a| a.len() >= 2)
        .or_else(|| find_attrs(mw, |n| eq_ci(n, "LENGTH_MEASURE_WITH_UNIT")))
    else {
        return known_length.then_some(LengthUnit::Unknown);
    };
    let is_length = known_length || has_exact_type(mw, "LENGTH_MEASURE_WITH_UNIT");
    let Some(factor) = attrs.first().and_then(numeric_value) else {
        return is_length.then_some(LengthUnit::Unknown);
    };
    if !factor.is_finite() || factor <= 0.0 {
        return is_length.then_some(LengthUnit::Unknown);
    }
    let Some(Attribute::EntityRef(base_uid)) = attrs.get(1) else {
        return is_length.then_some(LengthUnit::Unknown);
    };
    match resolve_length_unit(doc, *base_uid, depth + 1) {
        Some(LengthUnit::Millimetres(base_mm)) => Some(LengthUnit::Millimetres(factor * base_mm)),
        Some(_) => Some(LengthUnit::Unknown),
        None => known_length.then_some(LengthUnit::Unknown),
    }
}

fn numeric_value(attr: &Attribute) -> Option<f64> {
    match attr {
        Attribute::Real(v) => Some(*v),
        Attribute::Integer(v) => Some(*v as f64),
        Attribute::Typed { value, .. } => numeric_value(value),
        _ => None,
    }
}

fn si_prefix_scale(prefix: &str) -> Option<f64> {
    const PREFIXES: [(&str, f64); 16] = [
        ("EXA", 1e18),
        ("PETA", 1e15),
        ("TERA", 1e12),
        ("GIGA", 1e9),
        ("MEGA", 1e6),
        ("KILO", 1e3),
        ("HECTO", 1e2),
        ("DECA", 1e1),
        ("DECI", 1e-1),
        ("CENTI", 1e-2),
        ("MILLI", 1e-3),
        ("MICRO", 1e-6),
        ("NANO", 1e-9),
        ("PICO", 1e-12),
        ("FEMTO", 1e-15),
        ("ATTO", 1e-18),
    ];
    PREFIXES
        .iter()
        .find(|&&(p, _)| eq_ci(prefix, p))
        .map(|&(_, s)| s)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wrap(data: &str) -> Vec<u8> {
        format!(
            "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\n\
             FILE_NAME('','',(''),(''),'','','');\n\
             FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n{data}\nENDSEC;\nEND-ISO-10303-21;\n"
        )
        .into_bytes()
    }

    fn ctx_si(base: u64, prefix: &str, with_unc: bool) -> (u64, String) {
        let u = base;
        let unc = base + 1;
        let c = base + 2;
        let unc_line = if with_unc {
            format!("#{unc}=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-6),#{u},'d','t');\n")
        } else {
            String::new()
        };
        let unc_part = if with_unc {
            format!(" GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc}))")
        } else {
            String::new()
        };
        (
            c,
            format!(
                "#{u}=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT({prefix},.METRE.));\n\
                 {unc_line}\
                 #{c}=(GEOMETRIC_REPRESENTATION_CONTEXT(3){unc_part} GLOBAL_UNIT_ASSIGNED_CONTEXT((#{u})) REPRESENTATION_CONTEXT('','3D'));\n"
            ),
        )
    }

    fn ctx_inch(base: u64, si_prefix: &str, factor: &str) -> (u64, String) {
        let si = base;
        let exp = base + 1;
        let mw = base + 2;
        let cbu = base + 3;
        let c = base + 4;
        (
            c,
            format!(
                "#{si}=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT({si_prefix},.METRE.));\n\
                 #{exp}=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);\n\
                 #{mw}=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({factor}),#{si});\n\
                 #{cbu}=(CONVERSION_BASED_UNIT('INCH',#{mw}) LENGTH_UNIT() NAMED_UNIT(#{exp}));\n\
                 #{c}=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#{cbu})) REPRESENTATION_CONTEXT('','3D'));\n"
            ),
        )
    }

    #[test]
    fn equivalent_unit_forms_are_accepted() {
        // 25.4 mm vs 2.54 cm vs 0.0254 m are all inches; mm with uncertainty vs without are both mm.
        let (c1, s1) = ctx_inch(10, ".MILLI.", "25.4");
        let (c2, s2) = ctx_inch(20, ".CENTI.", "2.54");
        let (c3, s3) = ctx_inch(30, "$", "0.0254");
        let data = format!(
            "{s1}{s2}{s3}\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(),#{c1});\n\
             #101=SHAPE_REPRESENTATION('s',(),#{c2});\n\
             #102=SHAPE_REPRESENTATION('a',(),#{c3});\n\
             #200=ITEM_DEFINED_TRANSFORMATION('','',#1,#2);\n\
             #201=(REPRESENTATION_RELATIONSHIP('','',#100,#101) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#200) SHAPE_REPRESENTATION_RELATIONSHIP());\n\
             #202=(REPRESENTATION_RELATIONSHIP('','',#101,#102) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#200) SHAPE_REPRESENTATION_RELATIONSHIP());\n"
        );
        assert!(check(&wrap(&data)).is_ok());

        let (m1, ms1) = ctx_si(10, ".MILLI.", true);
        let (m2, ms2) = ctx_si(20, ".MILLI.", false);
        let mm_data = format!(
            "{ms1}{ms2}\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(),#{m1});\n\
             #101=SHAPE_REPRESENTATION('a',(),#{m2});\n\
             #200=ITEM_DEFINED_TRANSFORMATION('','',#1,#2);\n\
             #201=(REPRESENTATION_RELATIONSHIP('','',#100,#101) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#200) SHAPE_REPRESENTATION_RELATIONSHIP());\n"
        );
        assert!(check(&wrap(&mm_data)).is_ok());
    }

    #[test]
    fn mixed_si_and_conversion_units_are_refused() {
        let (c_mm, s_mm) = ctx_si(10, ".MILLI.", true);
        let (c_cm, s_cm) = ctx_si(20, ".CENTI.", false);
        let (c_in, s_in) = ctx_inch(30, ".MILLI.", "25.4");

        for (ca, sa, cb, sb, want_a, want_b) in [
            (c_mm, &s_mm, c_in, &s_in, "mm", "in"),
            (c_in, &s_in, c_mm, &s_mm, "in", "mm"),
            (c_mm, &s_mm, c_cm, &s_cm, "mm", "cm"),
        ] {
            let data = format!(
                "{sa}{sb}\
                 #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(),#{ca});\n\
                 #101=SHAPE_REPRESENTATION('a',(),#{cb});\n\
                 #200=ITEM_DEFINED_TRANSFORMATION('','',#1,#2);\n\
                 #201=(REPRESENTATION_RELATIONSHIP('','',#100,#101) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#200) SHAPE_REPRESENTATION_RELATIONSHIP());\n"
            );
            let err = check(&wrap(&data)).unwrap_err();
            assert!(err.contains(want_a) && err.contains(want_b), "{err}");
        }
    }

    #[test]
    fn indirect_srr_bridge_into_placement_is_refused() {
        // ABSR (mm) --SRR--> SR (in) --IDT--> Asm (in): Quiddity scales the IDT by the ABSR's mm.
        let (c_mm, s_mm) = ctx_si(10, ".MILLI.", false);
        let (c_in, s_in) = ctx_inch(20, ".MILLI.", "25.4");
        let data = format!(
            "{s_mm}{s_in}\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(),#{c_mm});\n\
             #101=SHAPE_REPRESENTATION('ps',(),#{c_in});\n\
             #102=SHAPE_REPRESENTATION('a',(),#{c_in});\n\
             #150=SHAPE_REPRESENTATION_RELATIONSHIP('','',#100,#101);\n\
             #200=ITEM_DEFINED_TRANSFORMATION('','',#1,#2);\n\
             #201=(REPRESENTATION_RELATIONSHIP('','',#101,#102) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#200) SHAPE_REPRESENTATION_RELATIONSHIP());\n"
        );
        let err = check(&wrap(&data)).unwrap_err();
        assert!(err.contains("different length units"), "{err}");
    }

    #[test]
    fn mapped_item_across_shape_reps_checks_units_but_ignores_draughting() {
        let (c_mm, s_mm) = ctx_si(10, ".MILLI.", false);
        let (c_in, s_in) = ctx_inch(20, ".MILLI.", "25.4");

        // Mixed-unit MAPPED_ITEM between shape reps -> refused.
        let bad = format!(
            "{s_mm}{s_in}\
             #50=MANIFOLD_SOLID_BREP('p',#49);\n\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(#50),#{c_mm});\n\
             #101=REPRESENTATION_MAP(#1,#100);\n\
             #102=MAPPED_ITEM('',#101,#2);\n\
             #103=SHAPE_REPRESENTATION('a',(#102),#{c_in});\n"
        );
        assert!(check(&wrap(&bad)).is_err());

        // MAPPED_ITEM inside DRAUGHTING_MODEL (non-shape rep, unitless context) -> allowed.
        let ok = format!(
            "{s_mm}\
             #50=REPRESENTATION_CONTEXT('2D','drafting');\n\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(),#{c_mm});\n\
             #101=REPRESENTATION_MAP(#1,#100);\n\
             #102=MAPPED_ITEM('',#101,#2);\n\
             #103=DRAUGHTING_MODEL('d',(#102),#50);\n"
        );
        assert!(check(&wrap(&ok)).is_ok());
    }

    #[test]
    fn orphan_or_presentation_context_in_other_unit_is_allowed() {
        let (c_in, s_in) = ctx_inch(10, ".CENTI.", "2.54");
        let (c_mm, s_mm) = ctx_si(20, ".MILLI.", false);
        let data = format!(
            "{s_in}{s_mm}\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(),#{c_in});\n\
             #101=SHAPE_REPRESENTATION('a',(),#{c_in});\n\
             #102=MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',(),#{c_mm});\n\
             #200=ITEM_DEFINED_TRANSFORMATION('','',#1,#2);\n\
             #201=(REPRESENTATION_RELATIONSHIP('','',#100,#101) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#200) SHAPE_REPRESENTATION_RELATIONSHIP());\n"
        );
        assert!(check(&wrap(&data)).is_ok());
    }

    #[test]
    fn missing_or_unknown_unit_on_one_side_is_refused_but_both_missing_is_allowed() {
        let (c_in, s_in) = ctx_inch(10, ".MILLI.", "25.4");
        let one_missing = format!(
            "{s_in}\
             #50=(GEOMETRIC_REPRESENTATION_CONTEXT(3) REPRESENTATION_CONTEXT('','3D'));\n\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(),#{c_in});\n\
             #101=SHAPE_REPRESENTATION('a',(),#50);\n\
             #200=ITEM_DEFINED_TRANSFORMATION('','',#1,#2);\n\
             #201=(REPRESENTATION_RELATIONSHIP('','',#100,#101) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#200) SHAPE_REPRESENTATION_RELATIONSHIP());\n"
        );
        assert!(check(&wrap(&one_missing)).is_err());

        let unknown = format!(
            "{s_in}\
             #50=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);\n\
             #51=(CONVERSION_BASED_UNIT('SMOOT',#999) LENGTH_UNIT() NAMED_UNIT(#50));\n\
             #52=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#51)) REPRESENTATION_CONTEXT('','3D'));\n\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(),#{c_in});\n\
             #101=SHAPE_REPRESENTATION('a',(),#52);\n\
             #200=ITEM_DEFINED_TRANSFORMATION('','',#1,#2);\n\
             #201=(REPRESENTATION_RELATIONSHIP('','',#100,#101) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#200) SHAPE_REPRESENTATION_RELATIONSHIP());\n"
        );
        assert!(check(&wrap(&unknown)).is_err());

        let both_missing = "\
             #50=(GEOMETRIC_REPRESENTATION_CONTEXT(3) REPRESENTATION_CONTEXT('','3D'));\n\
             #51=(GEOMETRIC_REPRESENTATION_CONTEXT(3) REPRESENTATION_CONTEXT('','3D'));\n\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(),#50);\n\
             #101=SHAPE_REPRESENTATION('a',(),#51);\n\
             #200=ITEM_DEFINED_TRANSFORMATION('','',#1,#2);\n\
             #201=(REPRESENTATION_RELATIONSHIP('','',#100,#101) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#200) SHAPE_REPRESENTATION_RELATIONSHIP());\n";
        assert!(check(&wrap(both_missing)).is_ok());
    }

    #[test]
    fn complex_measure_with_unit_and_simple_rrwt_are_handled() {
        let data = "\
            #10=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));\n\
            #11=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);\n\
            #12=(LENGTH_MEASURE_WITH_UNIT() MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#10));\n\
            #13=(CONVERSION_BASED_UNIT('INCH',#12) LENGTH_UNIT() NAMED_UNIT(#11));\n\
            #14=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#13)) REPRESENTATION_CONTEXT('','3D'));\n\
            #20=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#10)) REPRESENTATION_CONTEXT('','3D'));\n\
            #100=(ADVANCED_BREP_SHAPE_REPRESENTATION() REPRESENTATION('p',(),#14) SHAPE_REPRESENTATION());\n\
            #101=SHAPE_REPRESENTATION('a',(),#20);\n\
            #200=ITEM_DEFINED_TRANSFORMATION('','',#1,#2);\n\
            #201=REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION('','',#100,#101,#200);\n";
        let err = check(&wrap(data)).unwrap_err();
        assert!(err.contains("in") && err.contains("mm"), "{err}");
    }

    #[test]
    fn mapped_item_with_geometry_is_refused_even_with_one_context() {
        let (c_mm, s_mm) = ctx_si(10, ".MILLI.", false);

        // Direct MANIFOLD_SOLID_BREP inside mapped shape rep (single context).
        let direct = format!(
            "{s_mm}\
             #50=MANIFOLD_SOLID_BREP('p',#49);\n\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(#1,#50),#{c_mm});\n\
             #101=REPRESENTATION_MAP(#1,#100);\n\
             #102=MAPPED_ITEM('',#101,#2);\n\
             #103=SHAPE_REPRESENTATION('a',(#1,#102),#{c_mm});\n"
        );
        let err = check(&wrap(&direct)).unwrap_err();
        assert!(err.contains("MAPPED_ITEM"), "{err}");

        // Surface model inside mapped shape rep (single context).
        let surface = format!(
            "{s_mm}\
             #50=SHELL_BASED_SURFACE_MODEL('s',(#49));\n\
             #100=MANIFOLD_SURFACE_SHAPE_REPRESENTATION('s',(#50),#{c_mm});\n\
             #101=REPRESENTATION_MAP(#1,#100);\n\
             #102=MAPPED_ITEM('',#101,#2);\n\
             #103=SHAPE_REPRESENTATION('a',(#102),#{c_mm});\n"
        );
        assert!(check(&wrap(&surface)).is_err());

        // Chained MAPPED_ITEM -> MAPPED_ITEM -> solid (single context).
        let chained = format!(
            "{s_mm}\
             #50=MANIFOLD_SOLID_BREP('p',#49);\n\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(#50),#{c_mm});\n\
             #101=REPRESENTATION_MAP(#1,#100);\n\
             #102=MAPPED_ITEM('',#101,#2);\n\
             #103=SHAPE_REPRESENTATION('sub',(#102),#{c_mm});\n\
             #104=REPRESENTATION_MAP(#1,#103);\n\
             #105=MAPPED_ITEM('',#104,#3);\n\
             #106=SHAPE_REPRESENTATION('top',(#105),#{c_mm});\n"
        );
        assert!(check(&wrap(&chained)).is_err());

        // Indirect via plain SHAPE_REPRESENTATION_RELATIONSHIP from mapped rep to geometry rep.
        let indirect_srr = format!(
            "{s_mm}\
             #50=MANIFOLD_SOLID_BREP('p',#49);\n\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(#50),#{c_mm});\n\
             #101=SHAPE_REPRESENTATION('ps',(#1),#{c_mm});\n\
             #102=SHAPE_REPRESENTATION_RELATIONSHIP('','',#100,#101);\n\
             #103=REPRESENTATION_MAP(#1,#101);\n\
             #104=MAPPED_ITEM('',#103,#2);\n\
             #105=SHAPE_REPRESENTATION('top',(#104),#{c_mm});\n"
        );
        assert!(check(&wrap(&indirect_srr)).is_err());
    }

    #[test]
    fn mapped_item_without_geometry_or_in_presentation_is_allowed() {
        let (c_mm, s_mm) = ctx_si(10, ".MILLI.", false);

        // Shape rep holding MAPPED_ITEM of an axis-only (no geometry) shape rep -> allowed.
        let no_geom = format!(
            "{s_mm}\
             #1=AXIS2_PLACEMENT_3D('',#2,#3,#4);\n\
             #100=SHAPE_REPRESENTATION('empty',(#1),#{c_mm});\n\
             #101=REPRESENTATION_MAP(#1,#100);\n\
             #102=MAPPED_ITEM('',#101,#1);\n\
             #103=SHAPE_REPRESENTATION('a',(#102),#{c_mm});\n"
        );
        assert!(check(&wrap(&no_geom)).is_ok());

        // MAPPED_ITEM held only by DRAUGHTING_MODEL, PRESENTATION_AREA, or STYLED_ITEM -> allowed.
        let presentation = format!(
            "{s_mm}\
             #50=MANIFOLD_SOLID_BREP('p',#49);\n\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(#50),#{c_mm});\n\
             #101=REPRESENTATION_MAP(#1,#100);\n\
             #102=MAPPED_ITEM('',#101,#2);\n\
             #200=DRAUGHTING_MODEL('d',(#102),#{c_mm});\n\
             #201=PRESENTATION_AREA('pa',(#102),#{c_mm});\n\
             #202=STYLED_ITEM('s',(),#102);\n"
        );
        assert!(check(&wrap(&presentation)).is_ok());
    }

    #[test]
    fn nanometre_vs_picometre_and_near_equal_units_are_refused() {
        let (c_nm, s_nm) = ctx_si(10, ".NANO.", false);
        let (c_pm, s_pm) = ctx_si(20, ".PICO.", false);
        let nm_pm = format!(
            "{s_nm}{s_pm}\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(),#{c_nm});\n\
             #101=SHAPE_REPRESENTATION('a',(),#{c_pm});\n\
             #200=ITEM_DEFINED_TRANSFORMATION('','',#1,#2);\n\
             #201=(REPRESENTATION_RELATIONSHIP('','',#100,#101) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#200) SHAPE_REPRESENTATION_RELATIONSHIP());\n"
        );
        assert!(check(&wrap(&nm_pm)).is_err(), "nm vs pm must be refused");

        let (c_nm2, s_nm2) = ctx_si(30, ".NANO.", false);
        let nm_nm = format!(
            "{s_nm}{s_nm2}\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(),#{c_nm});\n\
             #101=SHAPE_REPRESENTATION('a',(),#{c_nm2});\n\
             #200=ITEM_DEFINED_TRANSFORMATION('','',#1,#2);\n\
             #201=(REPRESENTATION_RELATIONSHIP('','',#100,#101) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#200) SHAPE_REPRESENTATION_RELATIONSHIP());\n"
        );
        assert!(check(&wrap(&nm_nm)).is_ok(), "nm vs nm must be allowed");

        let (c_mm, s_mm) = ctx_si(10, ".MILLI.", false);
        let (c_close, s_close) = ctx_inch(20, ".CENTI.", "0.10000009");
        let close = format!(
            "{s_mm}{s_close}\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(),#{c_mm});\n\
             #101=SHAPE_REPRESENTATION('a',(),#{c_close});\n\
             #200=ITEM_DEFINED_TRANSFORMATION('','',#1,#2);\n\
             #201=(REPRESENTATION_RELATIONSHIP('','',#100,#101) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#200) SHAPE_REPRESENTATION_RELATIONSHIP());\n"
        );
        assert!(
            check(&wrap(&close)).is_err(),
            "1.0 vs 1.0000009 mm must be refused"
        );

        // Single defined context joined to a dangling/missing context must still be refused.
        let dangling_ctx = format!(
            "{s_mm}\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(),#{c_mm});\n\
             #101=SHAPE_REPRESENTATION('a',(),#999);\n\
             #200=ITEM_DEFINED_TRANSFORMATION('','',#1,#2);\n\
             #201=(REPRESENTATION_RELATIONSHIP('','',#100,#101) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#200) SHAPE_REPRESENTATION_RELATIONSHIP());\n"
        );
        assert!(
            check(&wrap(&dangling_ctx)).is_err(),
            "defined unit joined to missing context must be refused"
        );
    }

    #[test]
    fn case_insensitive_names_enums_and_simple_units_are_checked() {
        let lower_units = "\
            #10=si_unit(*,.milli.,.metre.);\n\
            #14=global_unit_assigned_context('','3D',(#10));\n\
            #30=(length_unit() named_unit(*) si_unit(.centi.,.metre.));\n\
            #31=dimensional_exponents(1.,0.,0.,0.,0.,0.,0.);\n\
            #32=length_measure_with_unit(length_measure(2.54),#30);\n\
            #33=conversion_based_unit(#31,'INCH',#32);\n\
            #37=global_unit_assigned_context('','3D',(#33));\n\
            #100=advanced_brep_shape_representation('p',(),#14);\n\
            #101=Shape_Representation('a',(),#37);\n\
            #200=item_defined_transformation('','',#1,#2);\n\
            #201=(representation_relationship('','',#100,#101) representation_relationship_with_transformation(#200) shape_representation_relationship());\n";
        assert!(
            check(&wrap(lower_units)).is_err(),
            "lowercase mixed-unit placement must be refused"
        );

        let lower_mapped = "\
            #10=(length_unit() named_unit(*) si_unit(.milli.,.metre.));\n\
            #14=(geometric_representation_context(3) global_unit_assigned_context((#10)) representation_context('','3D'));\n\
            #50=manifold_solid_brep('p',#49);\n\
            #100=advanced_brep_shape_representation('p',(#50),#14);\n\
            #101=representation_map(#1,#100);\n\
            #102=mapped_item('',#101,#2);\n\
            #103=Shape_Representation('a',(#102),#14);\n";
        assert!(
            check(&wrap(lower_mapped)).is_err(),
            "lowercase MAPPED_ITEM must be refused"
        );
    }

    #[test]
    fn complex_mapped_item_nested_rrwt_params_bare_and_unfollowable_are_refused() {
        let (c_mm, s_mm) = ctx_si(10, ".MILLI.", false);
        let (c_in, s_in) = ctx_inch(20, ".MILLI.", "25.4");

        // Complex MAPPED_ITEM (source is attr 0, not attr 1).
        let complex_mi = format!(
            "{s_mm}\
             #50=MANIFOLD_SOLID_BREP('p',#49);\n\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(#50),#{c_mm});\n\
             #101=REPRESENTATION_MAP(#1,#100);\n\
             #102=(GEOMETRIC_REPRESENTATION_ITEM() MAPPED_ITEM(#101,#2) REPRESENTATION_ITEM(''));\n\
             #103=SHAPE_REPRESENTATION('a',(#102),#{c_mm});\n"
        );
        assert!(
            check(&wrap(&complex_mi)).is_err(),
            "complex MAPPED_ITEM must be refused"
        );

        // Mapped sub-assembly whose solid is linked via RRWT.
        let nested_rrwt = format!(
            "{s_mm}\
             #50=MANIFOLD_SOLID_BREP('p',#49);\n\
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(#50),#{c_mm});\n\
             #101=SHAPE_REPRESENTATION('sub',(#1),#{c_mm});\n\
             #102=ITEM_DEFINED_TRANSFORMATION('','',#1,#2);\n\
             #103=(REPRESENTATION_RELATIONSHIP('','',#100,#101) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#102) SHAPE_REPRESENTATION_RELATIONSHIP());\n\
             #104=REPRESENTATION_MAP(#1,#101);\n\
             #105=MAPPED_ITEM('',#104,#3);\n\
             #106=SHAPE_REPRESENTATION('top',(#105),#{c_mm});\n"
        );
        assert!(
            check(&wrap(&nested_rrwt)).is_err(),
            "mapped sub-assembly via RRWT must be refused"
        );

        // SHAPE_REPRESENTATION_WITH_PARAMETERS and bare REPRESENTATION.
        for rep_ty in ["SHAPE_REPRESENTATION_WITH_PARAMETERS", "REPRESENTATION"] {
            let mixed = format!(
                "{s_mm}{s_in}\
                 #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(),#{c_mm});\n\
                 #101={rep_ty}('a',(),#{c_in});\n\
                 #200=ITEM_DEFINED_TRANSFORMATION('','',#1,#2);\n\
                 #201=(REPRESENTATION_RELATIONSHIP('','',#100,#101) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#200) SHAPE_REPRESENTATION_RELATIONSHIP());\n"
            );
            assert!(check(&wrap(&mixed)).is_err(), "{rep_ty} mixed units");

            let mapped = format!(
                "{s_mm}\
                 #50=MANIFOLD_SOLID_BREP('p',#49);\n\
                 #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(#50),#{c_mm});\n\
                 #101=REPRESENTATION_MAP(#1,#100);\n\
                 #102=MAPPED_ITEM('',#101,#2);\n\
                 #103={rep_ty}('a',(#102),#{c_mm});\n"
            );
            assert!(check(&wrap(&mapped)).is_err(), "{rep_ty} mapped item");
        }

        // Unfollowable MAPPED_ITEM in a shape rep (dangling map ref) -> refused.
        let dangling = format!(
            "{s_mm}\
             #102=MAPPED_ITEM('',#999,#2);\n\
             #103=SHAPE_REPRESENTATION('a',(#102),#{c_mm});\n"
        );
        assert!(
            check(&wrap(&dangling)).is_err(),
            "unfollowable MAPPED_ITEM in shape rep must be refused"
        );

        // Cyclic axes-only MAPPED_ITEM -> allowed.
        let cycle = format!(
            "{s_mm}\
             #1=AXIS2_PLACEMENT_3D('',#2,#3,#4);\n\
             #100=SHAPE_REPRESENTATION('axes',(#1,#102),#{c_mm});\n\
             #101=REPRESENTATION_MAP(#1,#100);\n\
             #102=MAPPED_ITEM('',#101,#1);\n\
             #103=SHAPE_REPRESENTATION('a',(#102),#{c_mm});\n"
        );
        assert!(
            check(&wrap(&cycle)).is_ok(),
            "cyclic axes-only MAPPED_ITEM must be allowed"
        );
    }

    #[test]
    fn refusal_wording_is_deterministic_and_nested_maps_are_linear() {
        let (c_mm, s_mm) = ctx_si(10, ".MILLI.", false);
        let (c_cm, s_cm) = ctx_si(20, ".CENTI.", false);
        let (c_in, s_in) = ctx_inch(30, ".MILLI.", "25.4");
        let multi = format!(
            "{s_mm}{s_cm}{s_in}\
             #50=MANIFOLD_SOLID_BREP('p',#49);\n\
             #51=MANIFOLD_SOLID_BREP('q',#49);\n\
             #100=SHAPE_REPRESENTATION('in',(#50),#{c_in});\n\
             #101=SHAPE_REPRESENTATION('cm',(#51),#{c_cm});\n\
             #102=REPRESENTATION_MAP(#1,#100);\n\
             #103=MAPPED_ITEM('',#102,#2);\n\
             #104=REPRESENTATION_MAP(#1,#101);\n\
             #105=MAPPED_ITEM('',#104,#2);\n\
             #106=SHAPE_REPRESENTATION('top',(#103,#105),#{c_mm});\n"
        );
        let bytes = wrap(&multi);
        let first = check(&bytes).unwrap_err();
        for _ in 0..20 {
            assert_eq!(check(&bytes).unwrap_err(), first);
        }

        // Chain of 4,000 nested maps without geometry must stay fast (no O(n^2) re-walks).
        let mut chain = format!(
            "{s_mm}#1=AXIS2_PLACEMENT_3D('',#2,#3,#4);\n#1000=SHAPE_REPRESENTATION('r0',(#1),#{c_mm});\n"
        );
        for i in 0..4000u64 {
            let prev = 1000 + i * 3;
            let rmap = prev + 1;
            let mi = prev + 2;
            let cur = prev + 3;
            chain.push_str(&format!(
                "#{rmap}=REPRESENTATION_MAP(#1,#{prev});\n\
                 #{mi}=MAPPED_ITEM('',#{rmap},#1);\n\
                 #{cur}=SHAPE_REPRESENTATION('r',(#{mi}),#{c_mm});\n"
            ));
        }
        let chain_bytes = wrap(&chain);
        let t0 = std::time::Instant::now();
        assert!(check(&chain_bytes).is_ok());
        assert!(
            t0.elapsed().as_millis() < 250,
            "4,000 nested maps took {:?}",
            t0.elapsed()
        );
    }
}
