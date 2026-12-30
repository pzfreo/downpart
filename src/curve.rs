//! Free-form outlines: the curve that a wall follows when its surface is one curve carried
//! straight along an axis, and splines that come within reach of it through fewer points.

use crate::flat::dist;
use crate::profile::{JOIN, P2};
use crate::recognised::V3;
use quiddity::kernel::geom::{dot, norm, scale, sub};
use quiddity::kernel::nurbs::NurbsSurface;

/// How far the short lines that stand for a curve may be from it, on a part of some size.
pub fn sag(size: f64) -> f64 {
    (size * 1.5e-5).clamp(1e-4, 2e-3)
}

/// How far a written spline may be from its curve.
const FIT: f64 = 1e-3;

/// A curve, as points on it that are close enough together to be joined by lines.
#[derive(Clone, Debug)]
pub struct Curve {
    /// Tells the lines of one curve from those of another.
    pub id: u32,
    pub points: Vec<P2>,
    pub closed: bool,
}

impl Curve {
    /// The curve of a surface along `axis`, whose places across are at `uv`.
    pub fn of(
        surface: &NurbsSurface,
        id: u32,
        axis: V3,
        uv: [usize; 2],
        sag: f64,
    ) -> Option<Curve> {
        let (u0, u1, v0, v1) = surface.domain();
        let straight = |at: &dyn Fn(f64, f64) -> V3| {
            (0..=8).all(|k| {
                let s = f64::from(k) / 8.;
                let (a, m, b) = (at(s, 0.), at(s, 0.37), at(s, 1.));
                let (d, e) = (sub(b, a), sub(m, a));
                let off = |d: V3| norm(sub(d, scale(axis, dot(d, axis))));
                norm(d) > JOIN && off(d) < 1e-6 && off(e) < 1e-6
            })
        };
        let along_v = |s: f64, t: f64| surface.value(u0 + s * (u1 - u0), v0 + t * (v1 - v0));
        let along_u = |s: f64, t: f64| surface.value(u0 + t * (u1 - u0), v0 + s * (v1 - v0));
        let at: &dyn Fn(f64) -> V3 = if straight(&along_v) {
            &|s| along_v(s, 0.)
        } else if straight(&along_u) {
            &|s| along_u(s, 0.)
        } else {
            return None;
        };
        let flat = |s: f64| {
            let p = at(s);
            uv.map(|i| p[i])
        };
        let mut points = vec![flat(0.)];
        for k in 0..16 {
            let (a, b) = (f64::from(k) / 16., f64::from(k + 1) / 16.);
            between(&flat, a, b, &mut points, (sag, 0));
        }
        let closed = dist(points[0], points[points.len() - 1]) < JOIN;
        if closed {
            let last = points.len() - 1;
            points[last] = points[0];
        }
        // One that can't be written is left as a free-form face.
        fitted(&points, closed)?;
        Some(Curve { id, points, closed })
    }

    /// Where the curve is a straight line after all, its ends.
    pub fn line(&self) -> Option<(P2, P2)> {
        let (a, b) = (self.points[0], self.points[self.points.len() - 1]);
        let l = dist(a, b);
        let off =
            |p: &P2| ((b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])).abs() / l;
        (l > JOIN && self.points.iter().all(|p| off(p) < 1e-5)).then_some((a, b))
    }

    /// What one of its lines counts as on a wall unrolled flat, where a whole turn is as much
    /// as it is on a cylinder.
    pub fn scale(&self) -> f64 {
        #[allow(clippy::cast_precision_loss)]
        let n = (self.points.len() - 1) as f64;
        if self.closed {
            std::f64::consts::TAU / n
        } else {
            1.
        }
    }

    /// The point at a place from 0 to the number of lines.
    pub fn at(&self, s: f64) -> P2 {
        let n = self.points.len() - 1;
        #[allow(clippy::cast_precision_loss)]
        let s = if self.closed {
            s.rem_euclid(n as f64)
        } else {
            s.clamp(0., n as f64)
        };
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let k = (s.floor() as usize).min(n - 1);
        #[allow(clippy::cast_precision_loss)]
        let t = s - k as f64;
        // Between two points, by the cubic through them and the next one on either side.
        let around = |j: isize| -> Option<P2> {
            let len = isize::try_from(n).ok()?;
            let j = isize::try_from(k).ok()? + j;
            let j = if self.closed { j.rem_euclid(len) } else { j };
            self.points.get(usize::try_from(j).ok()?).copied()
        };
        let line =
            [0, 1].map(|i| self.points[k][i] + t * (self.points[k + 1][i] - self.points[k][i]));
        let (Some(a), Some(d)) = (around(-1), around(2)) else {
            return line;
        };
        let (b, c) = (self.points[k], self.points[k + 1]);
        let l = dist(b, c);
        let x = [-dist(a, b), 0., l, l + dist(c, d)];
        // A corner in the curve has no such cubic.
        if x[0] > -0.05 * l || x[3] - l < 0.05 * l {
            return line;
        }
        let at = t * l;
        let ways = [a, b, c, d];
        [0, 1].map(|i| {
            (0..4)
                .map(|j| {
                    let others = (0..4).filter(|m| *m != j);
                    ways[j][i] * others.map(|m| (at - x[m]) / (x[j] - x[m])).product::<f64>()
                })
                .sum()
        })
    }

    /// The place nearest to a point.
    pub fn place(&self, p: P2) -> f64 {
        let mut best = (f64::INFINITY, 0.);
        for (k, w) in self.points.windows(2).enumerate() {
            let d = [w[1][0] - w[0][0], w[1][1] - w[0][1]];
            let l = d[0] * d[0] + d[1] * d[1];
            let t = ((p[0] - w[0][0]) * d[0] + (p[1] - w[0][1]) * d[1]) / l.max(1e-30);
            let t = t.clamp(0., 1.);
            let off = dist(p, [w[0][0] + t * d[0], w[0][1] + t * d[1]]);
            if off < best.0 {
                #[allow(clippy::cast_precision_loss)]
                let s = k as f64 + t;
                best = (off, s);
            }
        }
        best.1
    }
}

fn between(flat: &dyn Fn(f64) -> P2, a: f64, b: f64, out: &mut Vec<P2>, (sag, deep): (f64, u8)) {
    let (p, q) = (flat(a), flat(b));
    let l = dist(p, q);
    let off = |s: f64| {
        let m = flat(a + s * (b - a));
        let d = [q[0] - p[0], q[1] - p[1]];
        if l < 1e-9 {
            dist(m, p)
        } else {
            (d[0] * (m[1] - p[1]) - d[1] * (m[0] - p[0])).abs() / l
        }
    };
    if deep < 9 && [0.25, 0.5, 0.75].into_iter().any(|s| off(s) > sag) {
        let m = (a + b) / 2.;
        between(flat, a, m, out, (sag, deep + 1));
        between(flat, m, b, out, (sag, deep + 1));
    } else if l > 2. * JOIN {
        out.push(q);
    }
}

/// The most points to write in one spline. Partdown takes 256.
const MOST: usize = 250;

/// A few of a curve's points, through which a smooth spline comes close to all of them.
/// None if that takes more than Partdown allows.
pub fn fitted(points: &[P2], closed: bool) -> Option<Vec<P2>> {
    let mut far = vec![0.];
    for w in points.windows(2) {
        far.push(far[far.len() - 1] + dist(w[0], w[1]));
    }
    let whole = far[far.len() - 1];
    if whole < JOIN {
        return None; // it shrinks to a point, and so has no spans
    }
    // Even spacing is smoothest, and rounds along the curve need that. So add points only
    // where the spline strays if no even spacing will do.
    let mut fewest: Option<Vec<P2>> = None;
    let even = [
        6_u32, 8, 10, 12, 16, 20, 24, 32, 40, 48, 64, 80, 96, 128, 192, 240,
    ];
    for (n, more) in even
        .map(|n| (n, false))
        .into_iter()
        .chain([(24, true), (48, true)])
    {
        if more && fewest.is_some() {
            break;
        }
        // Points that are on the curve itself, spread along it.
        let mut picked: Vec<usize> = (0..=n)
            .map(|k| {
                let want = whole * f64::from(k) / f64::from(n);
                far.partition_point(|f| *f < want - 1e-9)
                    .min(points.len() - 1)
            })
            .collect();
        picked.dedup();
        // Then more of them wherever the spline strays.
        loop {
            let knots: Vec<P2> = picked.iter().map(|i| points[*i]).collect();
            let end = if closed { knots.len() - 1 } else { knots.len() };
            if end > MOST || fewest.as_ref().is_some_and(|f| end >= f.len()) {
                break;
            }
            let astray = strays(&knots, &picked, points, closed);
            if astray.is_empty() {
                fewest = Some(knots[..end].to_vec());
                break;
            }
            if !more {
                break;
            }
            let halves: Vec<usize> = astray
                .iter()
                .map(|k| usize::midpoint(picked[*k], picked[*k + 1]))
                .collect();
            let had = picked.len();
            picked.extend(halves);
            picked.sort_unstable();
            picked.dedup();
            if picked.len() == had {
                break;
            }
        }
    }
    fewest
}

/// The spans in which a cubic spline through the knots isn't close to the points between them.
fn strays(knots: &[P2], picked: &[usize], points: &[P2], closed: bool) -> Vec<usize> {
    let n = knots.len() - 1;
    let h: Vec<f64> = knots.windows(2).map(|w| dist(w[0], w[1])).collect();
    // Slopes that make the second derivative continuous, by relaxation.
    let chord = |k: usize| [0, 1].map(|i| (knots[k + 1][i] - knots[k][i]) / h[k]);
    let mut m: Vec<P2> = (0..=n).map(|k| chord(k.min(n - 1))).collect();
    for _ in 0..60 {
        for k in 0..=n {
            let (a, b) = if closed {
                ((k + n - 1) % n, k % n)
            } else if k == 0 {
                m[0] = [0, 1].map(|i| (3. * chord(0)[i] - m[1][i]) / 2.);
                continue;
            } else if k == n {
                m[n] = [0, 1].map(|i| (3. * chord(n - 1)[i] - m[n - 1][i]) / 2.);
                continue;
            } else {
                (k - 1, k)
            };
            let (ha, hb) = (h[a], h[b]);
            let (before, after) = (m[a], m[b + 1]);
            m[k] = [0, 1].map(|i| {
                (3. * (hb * chord(a)[i] + ha * chord(b)[i]) - hb * before[i] - ha * after[i])
                    / (2. * (ha + hb))
            });
        }
    }
    let close = |k: usize| {
        let line: Vec<P2> = (0..=24)
            .map(|j| {
                let t = f64::from(j) / 24.;
                let (t2, t3) = (t * t, t * t * t);
                [0, 1].map(|i| {
                    (2. * t3 - 3. * t2 + 1.) * knots[k][i]
                        + (t3 - 2. * t2 + t) * h[k] * m[k][i]
                        + (3. * t2 - 2. * t3) * knots[k + 1][i]
                        + (t3 - t2) * h[k] * m[k + 1][i]
                })
            })
            .collect();
        points[picked[k]..=picked[k + 1]].iter().all(|p| {
            line.windows(2)
                .map(|w| crate::flat::Piece::line(w[0], w[1]).distance(*p).0)
                .fold(f64::INFINITY, f64::min)
                < FIT
        })
    };
    (0..n).filter(|k| !close(*k)).collect()
}

#[cfg(test)]
mod tests {
    #[test]
    fn a_curve_that_shrinks_to_a_point_has_no_spline() {
        assert!(super::fitted(&[[1., 2.]], false).is_none());
        assert!(super::fitted(&[[1., 2.]; 5], true).is_none());
    }
}
