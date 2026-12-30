//! A flat that runs along no axis, such as the facet where three chamfers meet: what it took off
//! the part, and the cut on a frame of its own that takes it off again.

use super::*;

/// A flat on a corner, and the corner that was there before it.
pub(super) struct Corner {
    pub face: usize,
    pub cut: Slant,
    /// Each flat beside it, by its way out and how far out it is, with the flat's own last. The
    /// corner is behind the others and in front of that.
    planes: Vec<(V3, f64)>,
    /// What each face beside it had more of, in triangles.
    pub more: Vec<(usize, Vec<[V3; 3]>)>,
}

impl Corner {
    /// Whether a point is in what was taken off.
    pub fn holds(&self, p: V3) -> bool {
        let (own, beside) = self.planes.split_at(1);
        beside.iter().all(|(n, d)| dot(*n, p) <= *d) && own.iter().all(|(n, d)| dot(*n, p) >= *d)
    }

    /// The corner that a flat took off, if the flats round it meet beyond it.
    pub fn of(solid: &Solid, face: usize) -> Option<Self> {
        /// Two places this close are one.
        const SAME: f64 = 1e-5;
        let part = &solid.part;
        let plane = |f: usize| {
            let Surface::Plane { .. } = &part.faces[f].surface else {
                return None;
            };
            let (p, n) = solid.outward(f)?;
            Some((n, dot(n, p)))
        };
        let leans = |f: usize| {
            [Axis::X, Axis::Y, Axis::Z].map(|a| solid.stance(f, a)) == [Stance::Other; 3]
        };
        let [edges] = &part.faces[face].loops[..] else {
            return None;
        };
        if !leans(face) {
            return None;
        }
        let mut planes = vec![plane(face)?];
        let beside: Vec<usize> = solid.neighbours(face).into_iter().collect();
        for f in &beside {
            planes.push(plane(*f).filter(|_| !leans(*f))?);
        }
        // Room that it should never fill, or there is no corner there.
        let own = planes.len();
        for i in 0..3 {
            for way in [1., -1.] {
                let mut n = [0.; 3];
                n[i] = way;
                let far = norm(sub(solid.hi, solid.lo));
                let end = if way > 0. { solid.hi[i] } else { solid.lo[i] };
                planes.push((n, end * way + far));
            }
        }
        let (out, level) = planes[0];
        let inside = |p: V3| {
            dot(out, p) > level - SAME && planes[1..].iter().all(|(n, d)| dot(*n, p) < d + SAME)
        };
        let mut corners: Vec<(V3, BTreeSet<usize>)> = Vec::new();
        for i in 0..planes.len() {
            for j in i + 1..planes.len() {
                for k in j + 1..planes.len() {
                    let Some(p) = meeting([planes[i], planes[j], planes[k]]).filter(|p| inside(*p))
                    else {
                        continue;
                    };
                    if k >= own {
                        return None;
                    }
                    match corners.iter_mut().find(|c| norm(sub(c.0, p)) < SAME) {
                        Some(c) => c.1.extend([i, j, k]),
                        None => corners.push((p, BTreeSet::from([i, j, k]))),
                    }
                }
            }
        }
        // It has the flat's own corners and no others there.
        let own: Vec<V3> = edges
            .edges
            .iter()
            .map(|(e, forward)| {
                let e = &part.edges[*e];
                if *forward { e.start } else { e.end }
            })
            .collect();
        let here = || corners.iter().filter(|c| c.1.contains(&0));
        let known = |p: &V3| own.iter().any(|q| norm(sub(*p, *q)) < JOIN);
        if here().count() != own.len() || !here().all(|c| known(&c.0)) {
            return None;
        }
        let high = corners
            .iter()
            .map(|c| dot(out, c.0) - level)
            .fold(0., f64::max);
        if high < JOIN {
            return None;
        }
        let share = 1. / own.len() as f64;
        let middle = own.iter().fold([0.; 3], |a, p| add(a, scale(*p, share)));
        let mut cut = Slant {
            origin: middle,
            x: square_to(out).0,
            out,
            thickness: 1.5 * high,
            outline: Loop::path(&[]),
        };
        // Past the flat's own edges is in the open, so the cut goes on there.
        let round: Vec<P2> = corners
            .iter()
            .map(|c| cut.flat(c.0).map(|v| 1.2 * v))
            .collect();
        cut.outline = Loop::path(&around(round));
        let more = beside.iter().enumerate().map(|(i, f)| {
            let (n, d) = planes[i + 1];
            let (x, y) = square_to(n);
            let on = corners.iter().filter(|c| c.1.contains(&(i + 1)));
            let on: Vec<P2> = on.map(|c| [dot(c.0, x), dot(c.0, y)]).collect();
            let place = |p: P2| add(scale(n, d), add(scale(x, p[0]), scale(y, p[1])));
            let rim: Vec<V3> = around(on).into_iter().map(place).collect();
            let fan = (2..rim.len()).map(|k| [rim[0], rim[k - 1], rim[k]]);
            (*f, fan.collect())
        });
        let more = more.collect();
        planes.truncate(beside.len() + 1);
        Some(Corner {
            face,
            cut,
            planes,
            more,
        })
    }

    pub fn skew(&self) -> Skew {
        Skew {
            cut: self.cut.clone(),
            free: Vec::new(),
            wide: None,
            walls: Vec::new(),
        }
    }
}

/// Where three planes meet.
fn meeting([a, b, c]: [(V3, f64); 3]) -> Option<V3> {
    let (bc, ca, ab) = (cross(b.0, c.0), cross(c.0, a.0), cross(a.0, b.0));
    let whole = dot(a.0, bc);
    let sum = add(scale(bc, a.1), add(scale(ca, b.1), scale(ab, c.1)));
    (whole.abs() > 1e-6).then(|| scale(sum, 1. / whole))
}

/// The outline round some places, anticlockwise.
fn around(mut points: Vec<P2>) -> Vec<P2> {
    points.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    let half = |points: &mut dyn Iterator<Item = &P2>| {
        let mut out: Vec<P2> = Vec::new();
        for p in points {
            while let [.., a, b] = out[..]
                && (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) < 1e-12
            {
                out.pop();
            }
            out.push(*p);
        }
        out.pop();
        out
    };
    let mut all = half(&mut points.iter());
    all.extend(half(&mut points.iter().rev()));
    all
}
