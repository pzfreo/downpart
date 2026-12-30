//! Planes, cylinders, cones, spheres and tori that a file stores as splines, and lines and
//! circles stored so, put back as what they are.
//!
//! Some exporters write every face as a rational B-spline, which holds these shapes exactly.
//! One counts as plain only if its control points prove that the whole of it lies within
//! [`REACH`] of the plain one, so a face that is only nearly round stays free-form.

use crate::profile::P2;
use crate::recognised::V3;
use crate::solid;
use quiddity::Part;
use quiddity::kernel::geom::{
    Curve, Frame, Surface, add, cross, default_x_axis, dot, norm, scale, sub, unit,
};
use quiddity::kernel::mesh::FaceMesh;
use quiddity::kernel::nurbs::{NurbsCurve, NurbsSurface, breaks};
use std::f64::consts::{PI, TAU};

/// How many times the reach the side of a pointed shape bows out by, at least.
const BOW: f64 = 1000.;

/// The most that a spline may stand from the plain shape it is taken for, in mm: a hundredth
/// of what a plan may differ by. On a part less than 10 mm across it's less, by [`SHARE`].
const REACH: f64 = 1e-5;

/// The most that it may stand from it as a share of the part's size.
const SHARE: f64 = 1e-6;

/// How near to a short decimal a fitted size is that one's own, as a share of the reach. A
/// spline may be only an approximation to a circle, some 1e-6 mm from it.
const NOISE: f64 = 0.3;

/// How often a patch may be halved, each way, to prove where it lies.
const HALVINGS: usize = 5;

/// Points across a surface, each way, that a shape is fitted to before it is proved.
const GRID: usize = 12;

/// One solid with its disguised faces and edges made plain, as a STEP file and as it is read
/// back, or none if it has no such face.
pub fn plain(part: &Part) -> Option<(Vec<u8>, Part)> {
    let b = part.bounds();
    let reach = REACH.min(SHARE * norm(sub(b.max, b.min)));
    let found: Vec<(usize, Surface, bool)> = part
        .faces
        .iter()
        .enumerate()
        .filter_map(|(f, face)| match &face.surface {
            Surface::Freeform { surface, .. } => {
                plain_surface(surface, reach).map(|(shape, flipped)| (f, shape, flipped))
            }
            _ => None,
        })
        .collect();
    if found.is_empty() {
        return None;
    }
    let mut faces = part.faces.clone();
    let mut edges = part.edges.clone();
    // An outline on a plane has only one side to it.
    let closed = |s: &Surface| !matches!(s, Surface::Plane { .. });
    let round: Vec<usize> = found.iter().filter(|f| closed(&f.1)).map(|f| f.0).collect();
    for (f, shape, flipped) in found {
        faces[f].surface = shape;
        faces[f].reversed ^= flipped;
        // They were in the spline's own parameters.
        faces[f].pcurves.clear();
    }
    for (e, edge) in edges.iter_mut().enumerate() {
        let Curve::Nurbs(curve) = &edge.curve else {
            continue;
        };
        if let Some(shape) = plain_curve(curve, reach) {
            edge.curve = shape;
            for face in &mut faces {
                face.pcurves.retain(|p| p.0 != e);
            }
        }
    }
    let bytes = solid::extract(&Part::new(faces, edges, part.solids.clone()), 0).ok()?;
    let after = quiddity::read_step(&bytes).ok()?;
    same_faces(part, &after, &round).then_some((bytes, after))
}

/// Whether each face that changed still covers the same place and faces the same way. How it is
/// trimmed is what this is to catch, as the surfaces themselves have been proved the same: on a
/// surface that closes on itself, one outline has two sides to it.
fn same_faces(before: &Part, after: &Part, changed: &[usize]) -> bool {
    if changed.is_empty() {
        return true;
    }
    let b = before.bounds();
    let sag = norm(sub(b.max, b.min)) * 1e-3;
    let place = |f: &usize| before.solids[0].faces.iter().position(|g| g == f);
    let Some(places) = changed.iter().map(place).collect::<Option<Vec<_>>>() else {
        return false;
    };
    // Only those faces need a mesh.
    let meshed = |part: &Part, which: &[usize]| {
        let faces = which.iter().map(|f| part.faces[*f].clone()).collect();
        Part::new(faces, part.edges.clone(), Vec::new()).mesh(sag, 0.3)
    };
    let (old, new) = (meshed(before, changed), meshed(after, &places));
    old.iter().zip(&new).all(|(old, new)| {
        let Ok(new) = new else {
            return false;
        };
        let ([area2, _, out2], [middle2, facing2]) = extent(new);
        let Ok(old) = old else {
            // A spline that closes in a point may have no mesh.
            return norm(facing2) > 0.2 * area2 && closes(after, sag, norm(facing2));
        };
        let ([area, across, out], [middle, facing]) = extent(old);
        // The short lines that a mesh has for curves leave it well within this.
        let near = |d: f64, of: f64| d <= 0.03 * of;
        near((area - area2).abs(), area)
            && near(norm(sub(middle, middle2)), across)
            && near(norm(sub(facing, facing2)), area)
            && near((out - out2).abs(), area * across)
    })
}

/// Whether a solid's faces close on each other: what they face adds up to nothing. The two sides of
/// one outline face opposite ways, so with the wrong one it's out by twice what that face adds.
fn closes(part: &Part, sag: f64, one: f64) -> bool {
    let all = part.solids[0].faces.iter().map(|f| part.faces[*f].clone());
    let meshes = Part::new(all.collect(), part.edges.clone(), Vec::new()).mesh(sag, 0.3);
    let facing = meshes.iter().map(|m| Some(extent(m.as_ref().ok()?).1[1]));
    let sum = facing.collect::<Option<Vec<V3>>>();
    sum.is_some_and(|all| norm(all.into_iter().fold([0.; 3], add)) < 0.05 * one)
}

/// A mesh's area, how far across it is, and how much it faces away from its middle; and its
/// middle, and the way that it faces, as long as the area that faces so.
fn extent(mesh: &FaceMesh) -> ([f64; 3], [V3; 2]) {
    let corners = || mesh.triangles.iter().map(|t| t.map(|i| mesh.points[i]));
    let facing = |[a, b, c]: [V3; 3]| scale(cross(sub(b, a), sub(c, a)), 0.5);
    let centre = |[a, b, c]: [V3; 3]| scale(add(add(a, b), c), 1. / 3.);
    let area: f64 = corners().map(|t| norm(facing(t))).sum();
    let middle = corners().fold([0.; 3], |m, t| {
        add(m, scale(centre(t), norm(facing(t)) / area))
    });
    let way = corners().fold([0.; 3], |m, t| add(m, facing(t)));
    let out = corners()
        .map(|t| dot(facing(t), sub(centre(t), middle)))
        .sum();
    let across = mesh
        .points
        .iter()
        .map(|p| norm(sub(*p, middle)))
        .fold(0., f64::max);
    ([area, across, out], [middle, way])
}

/// Points spread over a whole surface, with the normal that its own directions give it.
pub(crate) fn samples(surface: &NurbsSurface, grid: usize) -> Vec<(V3, V3)> {
    let (u0, u1, v0, v1) = surface.domain();
    let mut out = Vec::new();
    for i in 0..grid {
        for j in 0..grid {
            // Clear of the ends, where a pole has no normal.
            #[allow(clippy::cast_precision_loss)]
            let [s, t] = [i, j].map(|k| (k as f64 + 0.5) / grid as f64);
            let (p, du, dv) = surface.value_and_partials(u0 + s * (u1 - u0), v0 + t * (v1 - v0));
            if let Some(n) = unit(cross(du, dv)) {
                out.push((p, n));
            }
        }
    }
    out
}

/// The plain surface that a spline is, and whether it faces the other way.
fn plain_surface(spline: &NurbsSurface, reach: f64) -> Option<(Surface, bool)> {
    if spline.degree_u == 0 || spline.degree_v == 0 {
        return None;
    }
    let points = samples(spline, GRID);
    if points.len() < GRID * GRID / 2 {
        return None;
    }
    let patches = patches(spline);
    let shape = [plane, sphere, cylinder, cone, torus]
        .into_iter()
        .filter_map(|fit| fit(spline, &points, reach))
        .find(|shape| {
            points.iter().all(|p| close(p.0, shape, reach))
                && patches.iter().all(|p| within(p, shape, reach, HALVINGS))
        })?;
    // A spline that doubles back faces both ways, and isn't one face of anything.
    let mut same = points.iter().map(|(p, n)| {
        let (u, v) = shape.parameters(*p, None)?;
        let along = dot(shape.normal(u, v)?, *n);
        (along.abs() > 0.5).then_some(along > 0.)
    });
    let first = same.next()??;
    same.all(|s| s == Some(first)).then_some((shape, !first))
}

/// A number without the rounding of a fit.
fn tidy(v: f64, reach: f64) -> f64 {
    let near = (v * 1e3).round() / 1e3;
    if (near - v).abs() < NOISE * reach {
        near + 0.
    } else {
        v
    }
}

/// A direction without the rounding of a fit.
fn clean(d: V3) -> Option<V3> {
    unit(d.map(|c| if c.abs() < 1e-8 { 0. } else { c }))
}

/// Of an axis's two directions, the one that a person would take.
fn forward(d: V3) -> V3 {
    if dot(d, [1., 1.1, 1.2]) < 0. {
        scale(d, -1.)
    } else {
        d
    }
}

fn turned(origin: V3, z: V3, x: V3) -> Option<Frame> {
    let x = clean(sub(x, scale(z, dot(x, z))))?;
    Some(Frame::new(origin, x, cross(z, x), z))
}

/// The way from an axis to where the spline starts, which is where a closed one has its seam.
fn seam(spline: &NurbsSurface, origin: V3, z: V3) -> V3 {
    let (u0, u1, v0, v1) = spline.domain();
    [(u0, v0), (u1, v1)]
        .into_iter()
        .map(|(u, v)| {
            let d = sub(spline.value(u, v), origin);
            sub(d, scale(z, dot(d, z)))
        })
        .find(|d| norm(*d) > crate::profile::JOIN)
        .unwrap_or_else(|| default_x_axis(z))
}

/// The way to the poles of a spline that is a sphere: square to the circles of latitude that
/// one of its directions runs round. One with none has its poles put clear of it.
fn poles(spline: &NurbsSurface, centre: V3) -> Option<V3> {
    let (u0, u1, v0, v1) = spline.domain();
    let at = |s: f64, t: f64| spline.value(u0 + s * (u1 - u0), v0 + t * (v1 - v0));
    let square = |p: [V3; 3]| unit(cross(sub(p[1], p[0]), sub(p[2], p[0])));
    let round = [0.1, 0.4, 0.7];
    for along_u in [true, false] {
        let circle = |t: f64| square(round.map(|s| if along_u { at(s, t) } else { at(t, s) }));
        if let (Some(a), Some(b), Some(c)) = (circle(0.3), circle(0.55), circle(0.8))
            && dot(a, b).abs().min(dot(a, c).abs()) > 1. - 1e-9
        {
            return Some(forward(clean(a)?));
        }
    }
    let middle = sub(at(0.5, 0.5), centre);
    [[0., 0., 1.], [0., 1., 0.], [1., 0., 0.]]
        .into_iter()
        .min_by(|a, b| dot(*a, middle).abs().total_cmp(&dot(*b, middle).abs()))
}

fn mean(all: impl ExactSizeIterator<Item = V3>) -> V3 {
    #[allow(clippy::cast_precision_loss)]
    let share = 1. / all.len() as f64;
    all.fold([0.; 3], |m, p| add(m, scale(p, share)))
}

fn plane(_: &NurbsSurface, points: &[(V3, V3)], reach: f64) -> Option<Surface> {
    let z = clean(mean(points.iter().map(|p| p.1)))?;
    let origin = mean(points.iter().map(|p| p.0)).map(|v| tidy(v, reach));
    Some(Surface::Plane {
        frame: turned(origin, z, default_x_axis(z))?,
    })
}

/// The point that every point is the same way from along its normal, and how far, looking only
/// across `axis` if there is one.
fn centre(points: &[(V3, V3)], axis: Option<V3>) -> Option<(V3, f64)> {
    let flat = |d: V3| axis.map_or(d, |a| sub(d, scale(a, dot(d, a))));
    let p = mean(points.iter().map(|p| p.0));
    let n = flat(mean(points.iter().map(|p| p.1)));
    let (mut both, mut own) = (0., 0.);
    for (q, m) in points {
        let m = sub(flat(*m), n);
        both += dot(sub(*q, p), m);
        own += dot(m, m);
    }
    (own > 1e-12).then(|| (sub(p, scale(n, both / own)), (both / own).abs()))
}

fn sphere(spline: &NurbsSurface, points: &[(V3, V3)], reach: f64) -> Option<Surface> {
    let (at, radius) = centre(points, None)?;
    let at = at.map(|v| tidy(v, reach));
    let z = poles(spline, at)?;
    Some(Surface::Sphere {
        frame: turned(at, z, seam(spline, at, z))?,
        radius: tidy(radius, reach),
    })
}

/// Every normal of a cylinder is square to its axis.
fn cylinder(spline: &NurbsSurface, points: &[(V3, V3)], reach: f64) -> Option<Surface> {
    let z = forward(clean(least(scatter(points.iter().map(|p| p.1))))?);
    let (at, radius) = centre(points, Some(z))?;
    let at = at.map(|v| tidy(v, reach));
    Some(Surface::Cylinder {
        frame: turned(at, z, seam(spline, at, z))?,
        radius: tidy(radius, reach),
    })
}

/// Every normal of a cone is at one angle to its axis, and every tangent plane passes through
/// its tip.
fn cone(spline: &NurbsSurface, points: &[(V3, V3)], reach: f64) -> Option<Surface> {
    let n = mean(points.iter().map(|p| p.1));
    let z = clean(least(scatter(points.iter().map(|p| sub(p.1, n)))))?;
    let middle = mean(points.iter().map(|p| p.0));
    let mut sums = [[0.; 4]; 3];
    for (p, n) in points {
        let d = dot(*n, sub(*p, middle));
        for i in 0..3 {
            for j in 0..3 {
                sums[i][j] += n[i] * n[j];
            }
            sums[i][3] += n[i] * d;
        }
    }
    let tip = solve(sums)?;
    // The axis runs from the tip into the cone.
    let z = if dot(tip, z) > 0. { scale(z, -1.) } else { z };
    let deep = -dot(tip, z);
    let semi_angle = dot(n, z).abs().clamp(0., 1.).asin();
    let at = add(add(middle, tip), scale(z, deep)).map(|v| tidy(v, reach));
    Some(Surface::Cone {
        frame: turned(at, z, seam(spline, at, z))?,
        radius: deep * semi_angle.tan(),
        semi_angle,
    })
}

fn scatter<const N: usize>(rows: impl Iterator<Item = [f64; N]>) -> [[f64; N]; N] {
    let mut m = [[0.; N]; N];
    for row in rows {
        for i in 0..N {
            for j in 0..N {
                m[i][j] += row[i] * row[j];
            }
        }
    }
    m
}

/// The torus through points with these normals. Every normal of a surface of revolution meets
/// its axis, which is one linear equation for each in the axis's direction and moment.
fn torus(spline: &NurbsSurface, points: &[(V3, V3)], reach: f64) -> Option<Surface> {
    let middle = mean(points.iter().map(|p| p.0));
    let size = points
        .iter()
        .map(|p| norm(sub(p.0, middle)))
        .fold(0., f64::max);
    if size <= 0. {
        return None;
    }
    let meets = scatter(points.iter().map(|(p, n)| {
        let m = cross(scale(sub(*p, middle), 1. / size), *n);
        [m[0], m[1], m[2], n[0], n[1], n[2]]
    }));
    let line = least(meets);
    let (d, m) = ([line[0], line[1], line[2]], [line[3], line[4], line[5]]);
    let long = norm(d);
    if long < 1e-6 {
        return None;
    }
    let z = forward(clean(scale(d, 1. / long))?);
    let on = add(middle, scale(cross(d, m), size / (long * long)));

    // Out from the axis and along it, the points are on one circle.
    let places = points.iter().map(|(p, _)| {
        let q = sub(*p, on);
        let h = dot(q, z);
        [norm(sub(q, scale(z, h))), h]
    });
    let ([major, height], minor) = circle(places.clone())?;
    let (major, minor) = (tidy(major, reach), tidy(minor, reach));
    // One that only just reaches its own axis is neither a ring nor a pointed shape.
    if !(minor > reach && (major.abs() - minor).abs() > reach && major > -minor) {
        return None;
    }
    if minor > major.abs() {
        // A straight side that is hardly bent is on a huge one, and nothing says which.
        let way = places.map(|[r, h]| (h - height).atan2(r - major));
        let (lo, hi) = way.fold((PI, -PI), |(lo, hi), a| (a.min(lo), a.max(hi)));
        if minor * (1. - ((hi - lo) / 2.).cos()) < BOW * reach {
            return None;
        }
    }
    let origin = add(on, scale(z, height)).map(|v| tidy(v, reach));
    Some(Surface::Torus {
        frame: turned(origin, z, seam(spline, origin, z))?,
        major,
        minor,
    })
}

/// The circle nearest to points on a plane.
fn circle(points: impl ExactSizeIterator<Item = P2> + Clone) -> Option<(P2, f64)> {
    let flat = |p: P2| [p[0], p[1], 0.];
    let middle = mean(points.clone().map(flat));
    let from = points.map(|p| sub(flat(p), middle));
    let size = from.clone().map(norm).fold(0., f64::max);
    if size <= 0. {
        return None;
    }
    let mut sums = [[0.; 4]; 3];
    for d in from {
        let [x, y, _] = scale(d, 1. / size);
        let row = [x, y, 1., x * x + y * y];
        for i in 0..3 {
            for j in 0..4 {
                sums[i][j] += row[i] * row[j];
            }
        }
    }
    let [a, b, c] = solve(sums)?;
    let radius = (c + (a * a + b * b) / 4.).sqrt() * size;
    let at = [middle[0] + a / 2. * size, middle[1] + b / 2. * size];
    radius.is_finite().then_some((at, radius))
}

/// The direction that a symmetric matrix shrinks most, by Jacobi's rotations.
fn least<const N: usize>(mut a: [[f64; N]; N]) -> [f64; N] {
    let mut v = [[0.; N]; N];
    for (i, row) in v.iter_mut().enumerate() {
        row[i] = 1.;
    }
    for _ in 0..30 {
        for p in 0..N {
            for q in p + 1..N {
                if a[p][q].abs() < 1e-300 {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (2. * a[p][q]);
                let t = 1f64.copysign(theta) / (theta.abs() + theta.hypot(1.));
                let c = 1. / t.hypot(1.);
                let s = t * c;
                for row in &mut a {
                    (row[p], row[q]) = (c * row[p] - s * row[q], s * row[p] + c * row[q]);
                }
                let (above, below) = a.split_at_mut(q);
                for (x, y) in above[p].iter_mut().zip(&mut below[0]) {
                    (*x, *y) = (c * *x - s * *y, s * *x + c * *y);
                }
                for row in &mut v {
                    (row[p], row[q]) = (c * row[p] - s * row[q], s * row[p] + c * row[q]);
                }
            }
        }
    }
    let k = (0..N)
        .min_by(|i, j| a[*i][*i].total_cmp(&a[*j][*j]))
        .unwrap_or(0);
    v.map(|row| row[k])
}

/// Three equations in three unknowns, with what each comes to last.
fn solve(m: [[f64; 4]; 3]) -> Option<V3> {
    let column = |k: usize| [m[0][k], m[1][k], m[2][k]];
    let [a, b, c, d] = [0, 1, 2, 3].map(column);
    let all = dot(a, cross(b, c));
    (all.abs() > 1e-15).then(|| {
        [
            dot(d, cross(b, c)) / all,
            dot(a, cross(d, c)) / all,
            dot(a, cross(b, d)) / all,
        ]
    })
}

/// A polynomial in two parameters from 0 to 1, in Bernstein's form: it lies between the least
/// and greatest of its coefficients. Each is kept times its binomials, so that polynomials
/// multiply as plain ones do.
#[derive(Clone)]
struct Poly {
    m: usize,
    n: usize,
    c: Vec<f64>,
}

fn choose(n: usize, k: usize) -> f64 {
    #[allow(clippy::cast_precision_loss)]
    (0..k).fold(1., |c, i| c * (n - i) as f64 / (i + 1) as f64)
}

impl Poly {
    fn times(&self, o: &Poly) -> Poly {
        let (m, n) = (self.m + o.m, self.n + o.n);
        let mut c = vec![0.; (m + 1) * (n + 1)];
        for i in 0..=self.m {
            for j in 0..=self.n {
                let a = self.c[i * (self.n + 1) + j];
                for k in 0..=o.m {
                    for l in 0..=o.n {
                        c[(i + k) * (n + 1) + j + l] += a * o.c[k * (o.n + 1) + l];
                    }
                }
            }
        }
        Poly { m, n, c }
    }

    fn squared(&self) -> Poly {
        self.times(self)
    }

    /// This and `k` times another of the same degrees.
    fn plus(&self, k: f64, o: &Poly) -> Poly {
        let c = self.c.iter().zip(&o.c).map(|(a, b)| a + k * b).collect();
        Poly { c, ..*self }
    }

    /// Bounds on what it comes to.
    fn range(&self) -> (f64, f64) {
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for i in 0..=self.m {
            for j in 0..=self.n {
                let c = self.c[i * (self.n + 1) + j] / (choose(self.m, i) * choose(self.n, j));
                (lo, hi) = (lo.min(c), hi.max(c));
            }
        }
        (lo, hi)
    }

    /// The most it's away from 0.
    fn most(&self) -> f64 {
        let (lo, hi) = self.range();
        if lo.is_finite() && hi.is_finite() {
            hi.max(-lo)
        } else {
            f64::INFINITY
        }
    }
}

/// A piece of a spline between knots: its place times its weight, and its weight.
type Patch = Vec<Vec<[f64; 4]>>;

fn weighted(p: V3, w: f64) -> [f64; 4] {
    [p[0] * w, p[1] * w, p[2] * w, w]
}

/// A row of control points cut at each knot, so that every piece has its own.
fn pieces(row: &[[f64; 4]], knots: &[f64], degree: usize) -> Vec<Vec<[f64; 4]>> {
    let (mut row, mut knots) = (row.to_vec(), knots.to_vec());
    let stops = breaks(&knots, degree);
    for t in &stops {
        while knots.iter().filter(|k| *k == t).count() < degree {
            // Boehm's insertion of one knot.
            let k = knots.partition_point(|k| k <= t) - 1;
            let mixed = (0..=row.len())
                .map(|i| {
                    if i + degree <= k {
                        row[i]
                    } else if i > k || i == row.len() {
                        row[i - 1]
                    } else {
                        let a = (t - knots[i]) / (knots[i + degree] - knots[i]);
                        std::array::from_fn(|c| (1. - a) * row[i - 1][c] + a * row[i][c])
                    }
                })
                .collect();
            row = mixed;
            knots.insert(k + 1, *t);
        }
    }
    stops[..stops.len() - 1]
        .iter()
        .map(|t| {
            let k = knots.partition_point(|k| k <= t) - 1;
            row[k - degree..=k].to_vec()
        })
        .collect()
}

fn patches(s: &NurbsSurface) -> Vec<Patch> {
    // Each row is cut one way, and then each piece's columns the other.
    let rows: Vec<Vec<Vec<[f64; 4]>>> = s
        .control_points
        .iter()
        .zip(&s.weights)
        .map(|(points, weights)| {
            let row: Vec<_> = points
                .iter()
                .zip(weights)
                .map(|(p, w)| weighted(*p, *w))
                .collect();
            pieces(&row, &s.knots_v, s.degree_v)
        })
        .collect();
    (0..rows[0].len())
        .flat_map(|k| {
            let columns: Vec<Vec<Vec<[f64; 4]>>> = (0..=s.degree_v)
                .map(|j| {
                    let column: Vec<_> = rows.iter().map(|r| r[k][j]).collect();
                    pieces(&column, &s.knots_u, s.degree_u)
                })
                .collect();
            (0..columns[0].len())
                .map(|p| columns.iter().map(|c| c[p].clone()).collect())
                .collect::<Vec<Patch>>()
        })
        .collect()
}

/// A patch's places in a frame, each times the weight, and the weight, with the least weight.
fn local(patch: &Patch, frame: &Frame) -> ([Poly; 4], f64) {
    let (m, n) = (patch.len() - 1, patch[0].len() - 1);
    let part = |of: &dyn Fn(&[f64; 4]) -> f64| {
        let mut c = Vec::with_capacity((m + 1) * (n + 1));
        for (i, row) in patch.iter().enumerate() {
            for (j, p) in row.iter().enumerate() {
                c.push(of(p) * choose(m, i) * choose(n, j));
            }
        }
        Poly { m, n, c }
    };
    let along = |d: V3| {
        part(&move |p: &[f64; 4]| dot(sub([p[0], p[1], p[2]], scale(frame.origin, p[3])), d))
    };
    let least = patch
        .iter()
        .flatten()
        .map(|p| p[3])
        .fold(f64::INFINITY, f64::min);
    (
        [
            along(frame.x),
            along(frame.y),
            along(frame.z),
            part(&|p| p[3]),
        ],
        least,
    )
}

/// Whether a point is within reach of a surface.
fn close(p: V3, surface: &Surface, reach: f64) -> bool {
    surface
        .parameters(p, None)
        .is_some_and(|(u, v)| norm(sub(surface.value(u, v), p)) <= reach)
}

/// Whether the whole of a patch is within reach of a surface, looking at its halves where
/// the bounds on all of it are too wide to tell.
fn within(patch: &Patch, surface: &Surface, reach: f64, halvings: usize) -> bool {
    if lies_on(patch, surface, reach) {
        return true;
    }
    let corners = [&patch[0], &patch[patch.len() - 1]]
        .into_iter()
        .flat_map(|row| [row[0], row[row.len() - 1]]);
    if halvings == 0
        || !corners
            .map(|p| scale([p[0], p[1], p[2]], 1. / p[3]))
            .all(|p| close(p, surface, reach))
    {
        return false;
    }
    let mut parts = vec![patch.clone()];
    if patch[0].len() > 1 {
        parts = parts.iter().flat_map(halves).collect();
    }
    if patch.len() > 1 {
        let over = parts.iter().map(turned_over);
        parts = over.flat_map(|p| halves(&p)).collect();
    }
    parts
        .iter()
        .all(|p| within(p, surface, reach, halvings - 1))
}

fn turned_over(patch: &Patch) -> Patch {
    (0..patch[0].len())
        .map(|j| patch.iter().map(|row| row[j]).collect())
        .collect()
}

/// A patch's two halves along its rows, by de Casteljau's construction.
fn halves(patch: &Patch) -> [Patch; 2] {
    let (mut low, mut high) = (Patch::new(), Patch::new());
    for row in patch {
        let (mut a, mut b, mut left) = (Vec::new(), Vec::new(), row.clone());
        while let (Some(first), Some(last)) = (left.first(), left.last()) {
            a.push(*first);
            b.push(*last);
            left = left
                .windows(2)
                .map(|w| std::array::from_fn(|c| 0.5 * (w[0][c] + w[1][c])))
                .collect();
        }
        b.reverse();
        low.push(a);
        high.push(b);
    }
    [low, high]
}

/// How far d² may be from r² for d to be within reach of r, whichever is the greater.
fn slack(r: f64, reach: f64) -> f64 {
    r * r - (r - reach) * (r - reach)
}

/// What [`within`] asks of a whole patch, if its own coefficients prove it. Each surface has an equation
/// that is a polynomial in the patch's own parameters, so its coefficients bound how far any
/// point is from it.
fn lies_on(patch: &Patch, surface: &Surface, reach: f64) -> bool {
    match surface {
        Surface::Plane { frame } => {
            let ([_, _, z, _], w) = local(patch, frame);
            z.most() / w <= reach
        }
        Surface::Cylinder { frame, radius } => {
            let ([x, y, _, one], w) = local(patch, frame);
            let off = x.squared().plus(1., &y.squared());
            let off = off.plus(-radius * radius, &one.squared());
            off.most() / (w * w) <= slack(*radius, reach)
        }
        Surface::Sphere { frame, radius } => {
            let ([x, y, z, one], w) = local(patch, frame);
            let off = x.squared().plus(1., &y.squared()).plus(1., &z.squared());
            let off = off.plus(-radius * radius, &one.squared());
            off.most() / (w * w) <= slack(*radius, reach)
        }
        Surface::Cone {
            frame,
            radius,
            semi_angle,
        } => {
            let ([x, y, z, one], w) = local(patch, frame);
            let wide = one.plus(radius - 1., &one).plus(semi_angle.tan(), &z);
            // The other side of the tip is another cone.
            if wide.range().0 / w < -reach {
                return false;
            }
            // Where out is d more or less than wide, out² - wide² is at least d times wide, or
            // d² if that's more. So it's held to a share of wide, for its bounds to close on the
            // tip as the cone does.
            let half = reach / 2.;
            let off = x.squared().plus(1., &y.squared());
            let off = off.plus(-1., &wide.squared());
            let room = wide.plus(half, &one).times(&one);
            off.plus(half, &room).range().0 >= 0. && off.plus(-half, &room).range().1 <= 0.
        }
        Surface::Torus {
            frame,
            major,
            minor,
        } => {
            let ([x, y, z, one], w) = local(patch, frame);
            let out = x.squared().plus(1., &y.squared());
            if crate::pointed::crosses(surface) {
                return on_sheet(&out, &z, &one, (*major, *minor), reach);
            }
            let gap = major * major - minor * minor;
            let all = out.plus(1., &z.squared()).plus(gap, &one.squared());
            let round = out.times(&one.squared());
            let off = all.squared().plus(-4. * major * major, &round);
            // This is (near² - minor²)(far² - minor²), of the distances to the two centres that
            // the torus has on a plane through its axis, and the far one is across the axis.
            let inmost = (out.range().0.max(0.)).sqrt() / one.range().1;
            let far = (inmost + major).powi(2) - minor * minor;
            off.most() / w.powi(4) <= slack(*minor, reach) * far
        }
        _ => false,
    }
}

/// The same for a torus that crosses its own axis, whose equation has a second sheet. With r out
/// from the axis, d from the arc's centre has d² = r² + z² + major² - 2·major·r, and is to be from
/// lo to hi. So one of r² + z² + major² - lo² and r² + z² + major² - hi² is to be past `turn`·r
/// from 0, and the other is not to be: `far` ≥ turn·r and `near` ≥ -turn·r, with signs to suit.
fn on_sheet(out: &Poly, z: &Poly, one: &Poly, (major, minor): (f64, f64), reach: f64) -> bool {
    let (lo, hi) = (minor - reach, minor + reach);
    let all = out.plus(1., &z.squared());
    let whole = one.squared();
    let less = |d: f64| all.plus(major * major - d * d, &whole);
    let nil = one.plus(-1., one).squared();
    let (far, near, room) = if major < 0. {
        (nil.plus(-1., &less(hi)), less(lo), minor * minor - lo * lo)
    } else {
        (less(lo), nil.plus(-1., &less(hi)), hi * hi - minor * minor)
    };
    let turned = out.times(&whole);
    let turn = 4. * major * major;
    // Where (near - a)² ≤ (turn·r)² + a², near is at least a - (turn·r + a).
    let a = 0.75 * room;
    let past = near.plus(-a, &whole).squared();
    let bound = whole.squared();
    far.range().0 >= 0.
        && far.squared().plus(-turn, &turned).range().0 >= 0.
        && past.plus(-turn, &turned).plus(-a * a, &bound).range().1 <= 0.
}

/// The line or the circle that a spline is, run the same way.
fn plain_curve(curve: &NurbsCurve, reach: f64) -> Option<Curve> {
    if curve.degree() == 0 {
        return None;
    }
    let points = curve.control_points();
    let (first, last) = (points[0], points[points.len() - 1]);
    let (lo, hi) = curve.domain();
    // A curve whose own knots don't end it starts and ends elsewhere than its control points.
    let ends = [curve.value(lo), curve.value(hi)];
    if let Some(dir) = unit(sub(ends[1], ends[0])).and_then(clean) {
        let along = |p: &V3| dot(sub(*p, first), dir);
        let off = |p: &V3| {
            norm(sub(
                sub(*p, ends[0]),
                scale(dir, dot(sub(*p, ends[0]), dir)),
            ))
        };
        if points.iter().all(|p| off(p) <= reach)
            && points.windows(2).all(|w| along(&w[0]) <= along(&w[1]))
            && along(&last) > 0.
        {
            return Some(Curve::Line {
                origin: ends[0],
                dir,
            });
        }
    }

    #[allow(clippy::cast_precision_loss)]
    let along: Vec<V3> = (0..GRID * GRID)
        .map(|k| curve.value(lo + (k as f64 + 0.5) / (GRID * GRID) as f64 * (hi - lo)))
        .collect();
    let middle = mean(along.iter().copied());
    let across = scatter(along.iter().map(|p| sub(*p, middle)));
    let z = clean(least(across))?;
    let flat = turned(middle, z, default_x_axis(z))?;
    let (at, radius) = circle(along.iter().map(|p| {
        let q = flat.to_local(*p);
        [q[0], q[1]]
    }))?;
    let centre = flat.to_world([at[0], at[1], 0.]).map(|v| tidy(v, reach));
    let radius = tidy(radius, reach);
    if radius <= reach {
        return None;
    }
    let start = sub(ends[0], centre);
    let z = if dot(z, cross(start, curve.derivative(lo))) < 0. {
        scale(z, -1.)
    } else {
        z
    };
    let frame = turned(centre, z, start)?;
    let round = Surface::Cylinder { frame, radius };
    let level = Surface::Plane { frame };
    // Out from the circle and off its plane are square to each other.
    let each = reach / 2f64.sqrt();
    let row: Vec<_> = points
        .iter()
        .zip(curve.weights())
        .map(|(p, w)| weighted(*p, *w))
        .collect();
    let proved = along
        .iter()
        .all(|p| close(*p, &round, each) && close(*p, &level, each))
        && pieces(&row, curve.knots(), curve.degree())
            .into_iter()
            .all(|piece| {
                let patch = vec![piece];
                let ([x, y, _, _], _) = local(&patch, &frame);
                // It never turns back: x·y' - y·x' has one sign.
                let turn = x.times(&slope(&y)).plus(-1., &y.times(&slope(&x)));
                turn.range().0 > 0.
                    && within(&patch, &round, each, HALVINGS)
                    && within(&patch, &level, each, HALVINGS)
            });
    (proved && sweep(curve, &frame) <= TAU + 1e-6).then_some(Curve::Circle { frame, radius })
}

/// The derivative of a polynomial that has only its second parameter.
fn slope(p: &Poly) -> Poly {
    let n = p.n - 1;
    let at = |i: usize| p.c[i] / choose(p.n, i);
    #[allow(clippy::cast_precision_loss)]
    let c = (0..=n)
        .map(|i| (at(i + 1) - at(i)) * p.n as f64 * choose(n, i))
        .collect();
    Poly { m: 0, n, c }
}

/// How far round a frame's axis a curve goes.
fn sweep(curve: &NurbsCurve, frame: &Frame) -> f64 {
    let angle = |t: f64| {
        let p = frame.to_local(curve.value(t));
        p[1].atan2(p[0])
    };
    let mut total = 0.;
    for w in curve.breaks().windows(2) {
        let mut last = angle(w[0]);
        for k in 1..=32 {
            let next = angle(w[0] + (w[1] - w[0]) * f64::from(k) / 32.);
            total += (next - last + PI).rem_euclid(TAU) - PI;
            last = next;
        }
    }
    total
}

#[cfg(test)]
mod tests;
