use super::*;
use std::f64::consts::FRAC_PI_4;

mod bodies;
mod edges;
mod holes;
mod patterns;
mod shapes;

/// Parse every `arc([x, y], center: [cx, cy], ...)` in an emitted `path(...)` and verify
/// that each arc's start and end points are equidistant from its emitted center.
pub(super) fn assert_arcs_equidistant(emitted: &str) {
    let extract_pair = |s: &str| -> P2 {
        let open = s.find('[').expect("opening bracket");
        let close = s[open..].find(']').expect("closing bracket") + open;
        let mut parts = s[open + 1..close].split(',');
        let x: f64 = parts.next().unwrap().trim().parse().unwrap();
        let y: f64 = parts.next().unwrap().trim().parse().unwrap();
        [x, y]
    };
    assert!(emitted.starts_with("path("), "unexpected path: {emitted}");
    let inner = &emitted["path(".len()..emitted.len() - 1];
    let mut cursor = extract_pair(inner);
    let mut rest = &inner[inner.find(']').unwrap() + 1..];
    let mut arcs = 0;
    while let Some(step_pos) = rest.find(|c: char| c.is_ascii_alphabetic()) {
        rest = &rest[step_pos..];
        if let Some(after) = rest.strip_prefix("arc(") {
            let end = extract_pair(after);
            let c_pos = after.find("center:").expect("arc center");
            let center = extract_pair(&after[c_pos..]);
            let r1 = crate::flat::dist(cursor, center);
            let r2 = crate::flat::dist(end, center);
            assert!(
                (r1 - r2).abs() < 1e-6,
                "arc radii mismatch: r1={r1}, r2={r2}, diff={}, emitted={emitted}",
                (r1 - r2).abs()
            );
            arcs += 1;
            cursor = end;
            let close = after.find(')').unwrap();
            rest = &after[close + 1..];
        } else if let Some(after) = rest.strip_prefix("line(") {
            cursor = extract_pair(after);
            let close = after.find(')').unwrap();
            rest = &after[close + 1..];
        } else if let Some(after) = rest.strip_prefix("spline([") {
            let close = after.find("])").unwrap();
            let list = &after[..close];
            let last_open = list.rfind('[').unwrap();
            cursor = extract_pair(&list[last_open..]);
            rest = &after[close + 2..];
        } else {
            break;
        }
    }
    assert!(arcs > 0, "expected at least one arc in {emitted}");
}

pub(super) fn emitted_for(s: &Prism) -> EmittedOutline {
    let mut sheet = Sheet::default();
    shape_and_geometry(&mut sheet, s, "test", true).1
}
