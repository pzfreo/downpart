//! Refuse STEP files whose placements join representations with different length units.
//!
//! Quiddity 0.7.4 applies `ITEM_DEFINED_TRANSFORMATION` offsets without converting between the
//! two representations' length units, so a part in millimetres placed in an inch assembly lands at
//! the wrong coordinates. Until Quiddity converts offsets across units, Downpart refuses any file
//! where a placement joins shape representations whose length units do not match.

use quiddity::kernel::p21::{Attribute, Document, RawEntity, streaming};
use std::collections::{HashMap, HashSet};

#[derive(Clone, Copy, Debug)]
enum LengthUnit {
    /// Millimetres per representation length unit (mm = 1.0, cm = 10.0, in = 25.4, m = 1000.0).
    Millimetres(f64),
    /// The representation context declares no length unit.
    Missing,
    /// A length unit is declared, but its scale in millimetres could not be determined.
    Unknown,
}

/// Checks whether `bytes` contains any placement joining two shape representations with different
/// (or unmatched missing/unknown) length units.
///
/// Uses Quiddity's streaming Part 21 scanner in a single pass, copying only the handful of
/// unit, context, shape-representation, and placement records. Malformed STEP input is ignored
/// here so `quiddity::read_step` reports its own parse error unchanged.
pub(crate) fn check(bytes: &[u8]) -> Result<(), String> {
    let mut kept: Vec<u8> = Vec::new();
    let mut has_placement = false;
    let mut context_count = 0usize;

    let scan = streaming::scan_structure(bytes, 64 * 1024, |event| {
        if let streaming::Event::Instance(inst, text) = event {
            let mut keep = false;
            let mut is_ctx = false;
            for ty in inst.types.iter() {
                if is_placement_type(ty) {
                    has_placement = true;
                    keep = true;
                } else if is_context_type(ty) {
                    is_ctx = true;
                    keep = true;
                } else if is_unit_or_rep_type(ty) {
                    keep = true;
                }
            }
            if is_ctx {
                context_count += 1;
            }
            if keep {
                kept.extend_from_slice(text);
                kept.push(b'\n');
            }
        }
        Ok(())
    });
    if scan.is_err() || !has_placement || context_count <= 1 {
        return Ok(());
    }

    let mut mini = Vec::with_capacity(kept.len() + 192);
    mini.extend_from_slice(
        b"ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\n\
          FILE_NAME('','',(''),(''),'','','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\n\
          ENDSEC;\nDATA;\n",
    );
    mini.extend_from_slice(&kept);
    mini.extend_from_slice(b"ENDSEC;\nEND-ISO-10303-21;\n");

    let Ok(doc) = Document::parse(mini) else {
        return Ok(());
    };
    check_document(&doc)
}

fn is_placement_type(ty: &str) -> bool {
    matches!(
        ty,
        "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION" | "MAPPED_ITEM"
    )
}

fn is_context_type(ty: &str) -> bool {
    matches!(
        ty,
        "REPRESENTATION_CONTEXT"
            | "GEOMETRIC_REPRESENTATION_CONTEXT"
            | "GLOBAL_UNIT_ASSIGNED_CONTEXT"
            | "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT"
    )
}

fn is_shape_rep(ty: &str) -> bool {
    ty.ends_with("SHAPE_REPRESENTATION")
        && ty != "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION"
        && ty != "SHAPE_DEFINITION_REPRESENTATION"
}

fn is_unit_or_rep_type(ty: &str) -> bool {
    is_shape_rep(ty)
        || matches!(
            ty,
            "SI_UNIT"
                | "CONVERSION_BASED_UNIT"
                | "LENGTH_UNIT"
                | "LENGTH_MEASURE_WITH_UNIT"
                | "MEASURE_WITH_UNIT"
                | "REPRESENTATION_RELATIONSHIP"
                | "SHAPE_REPRESENTATION_RELATIONSHIP"
                | "REPRESENTATION_MAP"
        )
}

fn check_document(doc: &Document) -> Result<(), String> {
    // Shape representations: id -> (context_id, item_refs).
    let mut rep_ctx: HashMap<u64, u64> = HashMap::new();
    let mut item_to_reps: HashMap<u64, Vec<u64>> = HashMap::new();
    // Plain (untransformed) SHAPE_REPRESENTATION_RELATIONSHIP links between shape reps.
    let mut srr_links: HashMap<u64, Vec<u64>> = HashMap::new();
    // Direct placement joins (r1, r2) via RRWT or MAPPED_ITEM.
    let mut placements: Vec<(u64, u64)> = Vec::new();
    // REPRESENTATION_MAP: id -> mapped_representation id.
    let mut rep_maps: HashMap<u64, u64> = HashMap::new();
    // MAPPED_ITEM: id -> mapping_source (REPRESENTATION_MAP) id.
    let mut mapped_items: Vec<(u64, u64)> = Vec::new();

    for (id, entity) in doc.iter() {
        if has_type(entity, is_shape_rep)
            && let Some((items, ctx)) = representation_items_and_ctx(entity)
        {
            rep_ctx.insert(id, ctx);
            for item in items {
                item_to_reps.entry(item).or_default().push(id);
            }
        }
        if let Some(mapped_rep) = representation_map_target(entity) {
            rep_maps.insert(id, mapped_rep);
        }
        if let Some(source) = mapped_item_source(entity) {
            mapped_items.push((id, source));
        }
    }

    for (_, entity) in doc.iter() {
        let Some((r1, r2)) = relationship_reps(entity) else {
            continue;
        };
        if !rep_ctx.contains_key(&r1) || !rep_ctx.contains_key(&r2) {
            continue;
        }
        if has_exact_type(entity, "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION") {
            placements.push((r1, r2));
        } else {
            srr_links.entry(r1).or_default().push(r2);
            srr_links.entry(r2).or_default().push(r1);
        }
    }

    for (mi_id, rmap_id) in mapped_items {
        let Some(&child_rep) = rep_maps.get(&rmap_id) else {
            continue;
        };
        if !rep_ctx.contains_key(&child_rep) {
            continue;
        }
        if let Some(parents) = item_to_reps.get(&mi_id) {
            for &parent_rep in parents {
                placements.push((parent_rep, child_rep));
            }
        }
    }

    if placements.is_empty() {
        return Ok(());
    }

    let mut unit_cache: HashMap<u64, LengthUnit> = HashMap::new();
    for (r1, r2) in placements {
        let mut group = Vec::new();
        let mut seen = HashSet::new();
        collect_srr_group(r1, &srr_links, &mut seen, &mut group);
        collect_srr_group(r2, &srr_links, &mut seen, &mut group);

        let first_ctx = rep_ctx[&group[0]];
        if group.iter().all(|r| rep_ctx[r] == first_ctx) {
            continue;
        }

        let mut known_mm: Option<f64> = None;
        let mut saw_missing = false;
        for rep in group {
            let ctx = rep_ctx[&rep];
            let unit = *unit_cache
                .entry(ctx)
                .or_insert_with(|| resolve_context_unit(doc, ctx));
            match unit {
                LengthUnit::Unknown => {
                    return Err(
                        "a placement joins representations whose length units cannot be matched \
                         (unknown length unit)"
                            .into(),
                    );
                }
                LengthUnit::Missing => saw_missing = true,
                LengthUnit::Millimetres(mm) => match known_mm {
                    None => known_mm = Some(mm),
                    Some(prev) if !same_unit(prev, mm) => {
                        return Err(format!(
                            "a placement joins representations in different length units \
                             ({} and {})",
                            format_unit(prev),
                            format_unit(mm),
                        ));
                    }
                    Some(_) => {}
                },
            }
        }
        if saw_missing && let Some(mm) = known_mm {
            return Err(format!(
                "a placement joins representations with mismatched length units \
                 ({} and an unspecified length unit)",
                format_unit(mm),
            ));
        }
    }
    Ok(())
}

fn collect_srr_group(
    start: u64,
    links: &HashMap<u64, Vec<u64>>,
    seen: &mut HashSet<u64>,
    out: &mut Vec<u64>,
) {
    let mut stack = vec![start];
    while let Some(node) = stack.pop() {
        if !seen.insert(node) {
            continue;
        }
        out.push(node);
        if let Some(next) = links.get(&node) {
            for &n in next {
                if !seen.contains(&n) {
                    stack.push(n);
                }
            }
        }
    }
}

fn same_unit(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-6 * a.max(b).max(1.0)
}

fn format_unit(mm: f64) -> String {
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
    has_type(entity, |name| name == want)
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

fn representation_items_and_ctx(entity: &RawEntity) -> Option<(Vec<u64>, u64)> {
    // REPRESENTATION(name, items, context_of_items) — on a complex entity the attributes live on
    // the REPRESENTATION leaf even when a subtype leaf sorts earlier alphabetically.
    let attrs = find_attrs(entity, |n| n == "REPRESENTATION")
        .filter(|a| a.len() >= 3)
        .or_else(|| find_attrs(entity, is_shape_rep))?;
    let ctx = match attrs.get(2)? {
        Attribute::EntityRef(id) => *id,
        _ => return None,
    };
    let mut items = Vec::new();
    if let Some(Attribute::List(list)) = attrs.get(1) {
        for attr in list {
            if let Attribute::EntityRef(id) = attr {
                items.push(*id);
            }
        }
    }
    Some((items, ctx))
}

fn relationship_reps(entity: &RawEntity) -> Option<(u64, u64)> {
    // REPRESENTATION_RELATIONSHIP(name, description, rep_1, rep_2), either on the base leaf of a
    // complex entity or directly on a simple subtype instance.
    let attrs = find_attrs(entity, |n| n == "REPRESENTATION_RELATIONSHIP")
        .filter(|a| a.len() >= 4)
        .or_else(|| {
            find_attrs(entity, |n| {
                matches!(
                    n,
                    "SHAPE_REPRESENTATION_RELATIONSHIP"
                        | "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION"
                )
            })
        })?;
    let (Attribute::EntityRef(r1), Attribute::EntityRef(r2)) = (attrs.get(2)?, attrs.get(3)?)
    else {
        return None;
    };
    Some((*r1, *r2))
}

fn representation_map_target(entity: &RawEntity) -> Option<u64> {
    let attrs = find_attrs(entity, |n| n == "REPRESENTATION_MAP")?;
    match attrs.get(1)? {
        Attribute::EntityRef(id) => Some(*id),
        _ => None,
    }
}

fn mapped_item_source(entity: &RawEntity) -> Option<u64> {
    let attrs = find_attrs(entity, |n| n == "MAPPED_ITEM")?;
    match attrs.get(1)? {
        Attribute::EntityRef(id) => Some(*id),
        _ => None,
    }
}

fn resolve_context_unit(doc: &Document, ctx_id: u64) -> LengthUnit {
    let Some(ctx) = doc.get(ctx_id) else {
        return LengthUnit::Missing;
    };
    let Some(attrs) = find_attrs(ctx, |n| n == "GLOBAL_UNIT_ASSIGNED_CONTEXT") else {
        return LengthUnit::Missing;
    };
    let Some(Attribute::List(units)) = attrs.first() else {
        return LengthUnit::Missing;
    };
    let mut found_unknown = false;
    for attr in units {
        let Attribute::EntityRef(uid) = attr else {
            continue;
        };
        match resolve_length_unit(doc, *uid, 0) {
            Some(LengthUnit::Millimetres(mm)) => return LengthUnit::Millimetres(mm),
            Some(LengthUnit::Unknown) => found_unknown = true,
            Some(LengthUnit::Missing) | None => {}
        }
    }
    if found_unknown {
        LengthUnit::Unknown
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
        matches!(
            n,
            "AREA_UNIT"
                | "VOLUME_UNIT"
                | "PLANE_ANGLE_UNIT"
                | "SOLID_ANGLE_UNIT"
                | "MASS_UNIT"
                | "TIME_UNIT"
        )
    });
    if has_non_length_tag && !has_length_tag {
        return None;
    }

    if let Some(cbu) = find_attrs(entity, |n| n == "CONVERSION_BASED_UNIT") {
        if !has_length_tag {
            return None;
        }
        let Some(Attribute::EntityRef(mw_id)) = cbu.get(1) else {
            return Some(LengthUnit::Unknown);
        };
        return Some(resolve_measure_with_unit(doc, *mw_id, depth + 1));
    }

    if let Some(si) = find_attrs(entity, |n| n == "SI_UNIT") {
        // SI_UNIT(prefix, name): length iff name == .METRE. (and not area/volume unit).
        let is_metre = matches!(si.get(1), Some(Attribute::Enum(n)) if n == "METRE");
        if !is_metre {
            return has_length_tag.then_some(LengthUnit::Unknown);
        }
        let mult = match si.first() {
            Some(Attribute::Unset) => 1.0,
            Some(Attribute::Enum(p)) => match si_prefix_scale(p) {
                Some(s) => s,
                None => return Some(LengthUnit::Unknown),
            },
            _ => return Some(LengthUnit::Unknown),
        };
        return Some(LengthUnit::Millimetres(mult * 1000.0));
    }

    if has_length_tag {
        return Some(LengthUnit::Unknown);
    }
    None
}

fn resolve_measure_with_unit(doc: &Document, mw_id: u64, depth: u8) -> LengthUnit {
    let Some(mw) = doc.get(mw_id) else {
        return LengthUnit::Unknown;
    };
    // On a complex ( LENGTH_MEASURE_WITH_UNIT() MEASURE_WITH_UNIT(...) ), the value and unit live
    // on MEASURE_WITH_UNIT even though LENGTH_MEASURE_WITH_UNIT sorts earlier.
    let Some(attrs) = find_attrs(mw, |n| n == "MEASURE_WITH_UNIT")
        .filter(|a| a.len() >= 2)
        .or_else(|| find_attrs(mw, |n| n == "LENGTH_MEASURE_WITH_UNIT"))
    else {
        return LengthUnit::Unknown;
    };
    let Some(factor) = attrs.first().and_then(numeric_value) else {
        return LengthUnit::Unknown;
    };
    if !factor.is_finite() || factor <= 0.0 {
        return LengthUnit::Unknown;
    }
    let Some(Attribute::EntityRef(base_uid)) = attrs.get(1) else {
        return LengthUnit::Unknown;
    };
    match resolve_length_unit(doc, *base_uid, depth + 1) {
        Some(LengthUnit::Millimetres(base_mm)) => LengthUnit::Millimetres(factor * base_mm),
        _ => LengthUnit::Unknown,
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
    match prefix {
        "EXA" => Some(1e18),
        "PETA" => Some(1e15),
        "TERA" => Some(1e12),
        "GIGA" => Some(1e9),
        "MEGA" => Some(1e6),
        "KILO" => Some(1e3),
        "HECTO" => Some(1e2),
        "DECA" => Some(1e1),
        "DECI" => Some(1e-1),
        "CENTI" => Some(1e-2),
        "MILLI" => Some(1e-3),
        "MICRO" => Some(1e-6),
        "NANO" => Some(1e-9),
        "PICO" => Some(1e-12),
        "FEMTO" => Some(1e-15),
        "ATTO" => Some(1e-18),
        _ => None,
    }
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
             #100=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(),#{c_mm});\n\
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
}
