//! Solids of one file that have the same shape, such as the screws of an assembly. In a large
//! file each shape is planned once, and its copies are that plan held in other places.

use crate::recognised::V3;
use crate::upright::Upright;
use quiddity::Part;
use quiddity::kernel::geom::{Curve, Frame, Surface, add, cross, dot, norm, scale, sub};

/// The number of faces from which a file is large. In a smaller one every solid is planned where
/// it lies, which takes no more than a few seconds.
const LARGE: usize = 1000;

/// How far any point of a copy may be from where it should be, in mm.
const SAME: f64 = 1e-6;

/// The same for directions, and for shares of sizes.
const STRAIGHT: f64 = 1e-9;

/// Whether to look for copies in a file.
pub fn worthwhile(part: &Part) -> bool {
    part.solids.len() > 1 && part.solids.iter().map(|s| s.faces.len()).sum::<usize>() >= LARGE
}

/// A turn and then a move, which take a point of one solid to that of its copy.
#[derive(Clone, Copy, Debug)]
pub struct Motion {
    rows: [V3; 3],
    by: V3,
}

impl Motion {
    fn turn(&self, d: V3) -> V3 {
        self.rows.map(|r| dot(r, d))
    }

    fn place(&self, p: V3) -> V3 {
        add(self.turn(p), self.by)
    }

    fn turn_back(&self, d: V3) -> V3 {
        std::array::from_fn(|k| (0..3).map(|i| self.rows[i][k] * d[i]).sum())
    }

    /// The motion that takes one frame to another, unless they are mirrored.
    fn between(a: &Frame, b: &Frame) -> Option<Self> {
        let rows: [V3; 3] = std::array::from_fn(|i| {
            std::array::from_fn(|k| a.x[k] * b.x[i] + a.y[k] * b.y[i] + a.z[k] * b.z[i])
        });
        let mut out = Motion { rows, by: [0.; 3] };
        out.by = sub(b.origin, out.turn(a.origin));
        let volume = dot(cross(rows[0], rows[1]), rows[2]);
        ((volume - 1.).abs() < STRAIGHT).then_some(out)
    }

    fn takes(&self, a: V3, b: V3) -> bool {
        norm(sub(self.place(a), b)) <= SAME
    }

    fn takes_all(&self, a: &[V3], b: &[V3]) -> bool {
        a.len() == b.len() && a.iter().zip(b).all(|(a, b)| self.takes(*a, *b))
    }

    fn takes_frame(&self, a: &Frame, b: &Frame) -> bool {
        let same = |a: V3, b: V3| norm(sub(self.turn(a), b)) <= STRAIGHT;
        self.takes(a.origin, b.origin) && same(a.x, b.x) && same(a.y, b.y) && same(a.z, b.z)
    }

    fn takes_curve(&self, a: &Curve, b: &Curve) -> bool {
        match (a, b) {
            (Curve::Line { .. }, Curve::Line { .. }) | (Curve::Nurbs(_), Curve::Nurbs(_)) => true,
            (
                Curve::Circle { frame, radius },
                Curve::Circle {
                    frame: other,
                    radius: r,
                },
            ) => self.takes_frame(frame, other) && (radius - r).abs() <= SAME,
            (
                Curve::Ellipse {
                    frame,
                    major,
                    minor,
                },
                Curve::Ellipse {
                    frame: other,
                    major: r,
                    minor: s,
                },
            ) => {
                self.takes_frame(frame, other)
                    && (major - r).abs() <= SAME
                    && (minor - s).abs() <= SAME
            }
            _ => false,
        }
    }

    fn takes_surface(&self, a: &Surface, b: &Surface) -> bool {
        let same = |a: f64, b: f64| (a - b).abs() <= SAME;
        let close = |a: &[f64], b: &[f64]| {
            let near = |(a, b): (&f64, &f64)| (a - b).abs() <= STRAIGHT * (1. + a.abs());
            a.len() == b.len() && a.iter().zip(b).all(near)
        };
        if let (Some(f), Some(g)) = (frame(a), frame(b))
            && !self.takes_frame(f, g)
        {
            return false;
        }
        match (a, b) {
            (Surface::Plane { .. }, Surface::Plane { .. }) => true,
            (Surface::Cylinder { radius: r, .. }, Surface::Cylinder { radius: s, .. })
            | (Surface::Sphere { radius: r, .. }, Surface::Sphere { radius: s, .. }) => {
                same(*r, *s)
            }
            (
                Surface::Cone {
                    radius: r,
                    semi_angle: a,
                    ..
                },
                Surface::Cone {
                    radius: s,
                    semi_angle: b,
                    ..
                },
            ) => same(*r, *s) && (a - b).abs() <= STRAIGHT,
            (
                Surface::Torus {
                    major: r, minor: m, ..
                },
                Surface::Torus {
                    major: s, minor: n, ..
                },
            ) => same(*r, *s) && same(*m, *n),
            (Surface::Freeform { surface: a, .. }, Surface::Freeform { surface: b, .. }) => {
                let (p, q) = (&a.control_points, &b.control_points);
                (a.degree_u, a.degree_v) == (b.degree_u, b.degree_v)
                    && close(&a.knots_u, &b.knots_u)
                    && close(&a.knots_v, &b.knots_v)
                    && a.weights.len() == b.weights.len()
                    && a.weights.iter().zip(&b.weights).all(|(a, b)| close(a, b))
                    && p.len() == q.len()
                    && p.iter().zip(q).all(|(a, b)| self.takes_all(a, b))
            }
            _ => false,
        }
    }

    /// The place of the file's own axes in a copy that is drawn as the first solid is.
    /// `first` is where they are in that one, if it was set square.
    pub fn seat(&self, first: Option<&Upright>) -> Upright {
        let (origin, z, x) = first.map_or(([0.; 3], [0., 0., 1.], [1., 0., 0.]), |u| {
            (u.origin, u.z, u.x)
        });
        let y = cross(z, x);
        let drawn = |d: V3| add(scale(x, d[0]), add(scale(y, d[1]), scale(z, d[2])));
        let back = self.turn_back(scale(self.by, -1.));
        Upright {
            bytes: Vec::new(),
            origin: add(origin, drawn(back)),
            z: drawn(self.turn_back([0., 0., 1.])),
            x: drawn(self.turn_back([1., 0., 0.])),
        }
    }
}

fn frame(s: &Surface) -> Option<&Frame> {
    match s {
        Surface::Plane { frame }
        | Surface::Cylinder { frame, .. }
        | Surface::Cone { frame, .. }
        | Surface::Sphere { frame, .. }
        | Surface::Torus { frame, .. } => Some(frame),
        _ => None,
    }
}

/// How a solid was moved to give another, if every face, edge and corner of the one is then where
/// that of the other is. Both list them in the same order if a file has one shape in two places.
pub fn motion(a: &Part, b: &Part) -> Option<Motion> {
    if a.faces.len() != b.faces.len() || a.edges.len() != b.edges.len() {
        return None;
    }
    let mut pairs = a.faces.iter().zip(&b.faces);
    let m = pairs.find_map(|(f, g)| Some((frame(&f.surface)?, frame(&g.surface)?)))?;
    let m = Motion::between(m.0, m.1)?;
    let edges = a.edges.iter().zip(&b.edges).all(|(e, f)| {
        e.vertices == f.vertices
            && e.same_sense == f.same_sense
            && m.takes(e.start, f.start)
            && m.takes(e.end, f.end)
            && m.takes_all(&e.samples, &f.samples)
            && m.takes_curve(&e.curve, &f.curve)
    });
    let faces = || {
        a.faces.iter().zip(&b.faces).all(|(f, g)| {
            let mut loops = f.loops.iter().zip(&g.loops);
            f.reversed == g.reversed
                && f.loops.len() == g.loops.len()
                && loops.all(|(l, m)| l.edges == m.edges)
                && m.takes_surface(&f.surface, &g.surface)
        })
    };
    (edges && faces()).then_some(m)
}
