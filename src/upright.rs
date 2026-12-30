//! Turns a part that lies at an angle in its file square to the axes, so that its plan is
//! one that a person can edit. An assembly puts it back where it was.

use crate::plan::tidy;
use crate::recognised::V3;
use quiddity::Part;
use quiddity::kernel::brep_write::{WriteOptions, write_step};
use quiddity::kernel::geom::{Curve, Surface, add, cross, dot, norm, scale, sub, unit};

/// A part set square, and how the file's own axes lie in it.
#[derive(Clone, Debug)]
pub struct Upright {
    pub bytes: Vec<u8>,
    pub origin: V3,
    pub z: V3,
    pub x: V3,
}

/// The ways of setting a part square that its faces suggest, and none if it is already.
pub fn uprights(part: &Part) -> Vec<Upright> {
    let area = |f: usize| {
        let b = part.face_bounds(f);
        let d = sub(b.max, b.min);
        d[0].hypot(d[1]).hypot(d[2])
    };
    let mut flats: Vec<(f64, V3)> = Vec::new();
    let mut rounds: Vec<(f64, V3, V3)> = Vec::new();
    for (f, face) in part.faces.iter().enumerate() {
        match &face.surface {
            Surface::Plane { frame } => flats.push((area(f), frame.z)),
            Surface::Cylinder { frame, radius } => rounds.push((*radius, frame.z, frame.origin)),
            _ => {}
        }
    }
    flats.sort_by(|a, b| b.0.total_cmp(&a.0));
    rounds.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut ups: Vec<V3> = Vec::new();
    for up in [flats.first().map(|f| f.1), rounds.first().map(|r| r.1)]
        .into_iter()
        .flatten()
    {
        if !ups.iter().any(|u| dot(*u, up).abs() > 1. - 1e-9) {
            ups.push(up);
        }
    }
    ups.into_iter()
        .filter_map(|up| {
            // The nearest of the file's axes stays the nearest one.
            let up = if dot(up, [1., 1.1, 1.2]) < 0. {
                scale(up, -1.)
            } else {
                up
            };
            let square = |d: V3| dot(d, up).abs() < 1e-6;
            let lines = part.edges.iter().filter_map(|e| match &e.curve {
                Curve::Line { dir, .. } => Some((norm(sub(e.end, e.start)), unit(*dir)?)),
                _ => None,
            });
            let longest = lines
                .filter(|l| square(l.1))
                .max_by(|a, b| a.0.total_cmp(&b.0));
            let side = flats.iter().find(|f| square(f.1)).map(|f| f.1);
            let x = side.or(longest.map(|l| l.1)).unwrap_or_else(|| {
                let least = if up[0].abs() < 0.7 {
                    [1., 0., 0.]
                } else {
                    [0., 1., 0.]
                };
                cross(least, up)
            });
            let x = unit(sub(x, scale(up, dot(x, up))))?;
            let y = cross(up, x);
            let rows = [x, y, up];
            let straight = |d: &V3| d.iter().any(|v| v.abs() > 1. - 1e-12);
            if rows.iter().all(straight) {
                return None;
            }
            let turn = |p: V3| rows.map(|r| dot(r, p));
            // Centred on its largest cylinder, or else on its middle, and standing on 0.
            let turned = part
                .transformed(&rows.map(|r| [r[0], r[1], r[2], 0.]))
                .ok()?;
            let b = turned.bounds();
            let along = rounds.iter().find(|r| dot(r.1, up).abs() > 1. - 1e-9);
            let middle = along.map_or_else(|| scale(add(b.min, b.max), 0.5), |r| turn(r.2));
            let origin = [-middle[0], -middle[1], -b.min[2]].map(tidy);
            let mut placed = rows.map(|r| [r[0], r[1], r[2], 0.]);
            for i in 0..3 {
                placed[i][3] = origin[i];
            }
            let moved = part.transformed(&placed).ok()?;
            let bytes = write_step(&moved, &WriteOptions::new("solid")).ok()?.0;
            Some(Upright {
                bytes,
                origin,
                z: turn([0., 0., 1.]),
                x: turn([1., 0., 0.]),
            })
        })
        .collect()
}
