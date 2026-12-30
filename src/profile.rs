//! The half outline of a turned part, as points of (axial position, radius).

pub type P2 = [f64; 2];

/// Two outline points this close are the same corner. Far below any real feature,
/// and far above the noise in a STEP file's coordinates.
pub const JOIN: f64 = 1e-4;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    Cylinder,
    Shoulder,
    Cone,
    /// `sweep` is in radians, counterclockwise with the axis to the right and radius up.
    Arc {
        centre: P2,
        sweep: f64,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    Outside,
    Inside,
    Shoulder,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Segment {
    pub shape: Shape,
    pub side: Side,
    pub start: P2,
    pub end: P2,
    pub face: usize,
}

impl Segment {
    pub fn new(shape: Shape, side: Side, start: P2, end: P2) -> Self {
        Segment {
            shape,
            side,
            start,
            end,
            face: usize::MAX,
        }
    }

    fn reversed(mut self) -> Self {
        std::mem::swap(&mut self.start, &mut self.end);
        if let Shape::Arc { sweep, .. } = &mut self.shape {
            *sweep = -*sweep;
        }
        self
    }

    pub fn span(&self) -> (f64, f64) {
        (
            self.start[0].min(self.end[0]),
            self.start[0].max(self.end[0]),
        )
    }

    /// The point halfway along.
    pub fn middle(&self) -> P2 {
        match self.shape {
            Shape::Arc { centre, sweep } => {
                let (s, c) = (sweep / 2.).sin_cos();
                let d = [self.start[0] - centre[0], self.start[1] - centre[1]];
                [
                    centre[0] + d[0] * c - d[1] * s,
                    centre[1] + d[0] * s + d[1] * c,
                ]
            }
            _ => [
                (self.start[0] + self.end[0]) / 2.,
                (self.start[1] + self.end[1]) / 2.,
            ],
        }
    }

    /// Radius at an axial position inside the span.
    fn radius_at(&self, t: f64) -> f64 {
        match self.shape {
            Shape::Arc { centre, .. } => {
                let r2 = (self.start[0] - centre[0]).powi(2) + (self.start[1] - centre[1]).powi(2);
                let rise = (r2 - (t - centre[0]).powi(2)).max(0.).sqrt();
                centre[1] + rise.copysign(self.middle()[1] - centre[1])
            }
            _ => {
                let run = self.end[0] - self.start[0];
                if run == 0. {
                    return self.start[1].max(self.end[1]);
                }
                self.start[1] + (self.end[1] - self.start[1]) * (t - self.start[0]) / run
            }
        }
    }
}

/// Segments joined end to end. A part with a through bore gives a closed loop, and any
/// other a path that starts and ends on the axis. The outside runs toward +axis.
#[derive(Clone, Debug, PartialEq)]
pub struct Profile {
    pub segments: Vec<Segment>,
}

fn same(a: P2, b: P2) -> bool {
    (a[0] - b[0]).abs() < JOIN && (a[1] - b[1]).abs() < JOIN
}

impl Profile {
    pub fn new(mut loose: Vec<Segment>) -> Result<Self, String> {
        loose.retain(|s| !same(s.start, s.end));
        if loose.is_empty() {
            return Err("the outline is empty".into());
        }
        let first = loose
            .iter()
            .position(|s| s.start[1] < JOIN || s.end[1] < JOIN)
            .unwrap_or(0);
        let mut next = loose.swap_remove(first);
        if next.end[1] < JOIN && next.start[1] >= JOIN {
            next = next.reversed();
        }
        let mut chain = vec![next];
        while !loose.is_empty() {
            let tip = chain[chain.len() - 1].end;
            let mut found = loose
                .iter()
                .enumerate()
                .filter(|(_, s)| same(s.start, tip) || same(s.end, tip))
                .map(|(i, _)| i);
            let (one, more) = (found.next(), found.next());
            let (Some(i), None) = (one, more) else {
                return Err(
                    "the outline's pieces don't join into one line, as with a sealed hollow".into(),
                );
            };
            let s = loose.swap_remove(i);
            chain.push(if same(s.start, tip) { s } else { s.reversed() });
        }
        let (start, end) = (chain[0].start, chain[chain.len() - 1].end);
        if !(same(start, end) || (start[1] < JOIN && end[1] < JOIN)) {
            return Err("the outline doesn't close".into());
        }

        let mut profile = Profile { segments: chain };
        let run: f64 = profile.outside().map(|s| s.end[0] - s.start[0]).sum();
        if run < 0. {
            profile.segments.reverse();
            for s in &mut profile.segments {
                *s = s.reversed();
            }
        }
        // Start a closed loop inside the bore, so the outside is one unbroken run.
        if let Some(i) = profile.segments.iter().position(|s| s.side == Side::Inside)
            && profile.segments[0].start[1] >= JOIN
        {
            profile.segments.rotate_left(i);
        }
        Ok(profile)
    }

    pub fn is_loop(&self) -> bool {
        self.segments[0].start[1] >= JOIN
    }

    fn outside(&self) -> impl Iterator<Item = &Segment> {
        self.segments.iter().filter(|s| s.side == Side::Outside)
    }

    /// From the first outside surface to the last, with what lies between them.
    pub fn outside_run(&self) -> &[Segment] {
        let is = |s: &Segment| s.side == Side::Outside;
        match (
            self.segments.iter().position(is),
            self.segments.iter().rposition(is),
        ) {
            (Some(a), Some(b)) => &self.segments[a..=b],
            _ => &[],
        }
    }
}

fn radius(segments: &[Segment], side: Side, t: f64) -> f64 {
    segments
        .iter()
        .filter(|s| s.side == side && s.span().0 <= t && t <= s.span().1)
        .map(|s| s.radius_at(t))
        .fold(0., f64::max)
}

/// The largest difference in radius, outside or in the bore, between two outlines that
/// are each one radius at every axial position. Every stretch between two corners of
/// either one is sampled, so nothing can hide between samples but a bulge that both
/// ends of a stretch and seven points in it miss.
pub fn deviation(a: &[Segment], b: &[Segment]) -> f64 {
    let mut stops: Vec<f64> = a
        .iter()
        .chain(b)
        .flat_map(|s| [s.span().0, s.span().1])
        .collect();
    stops.sort_by(f64::total_cmp);
    let mut worst: f64 = 0.;
    for pair in stops.windows(2) {
        let (lo, hi) = (pair[0], pair[1]);
        // Corners that differ only by rounding leave slivers, which are not shape.
        if hi - lo < JOIN {
            continue;
        }
        for i in 0..=8 {
            let edge = 1e-6;
            let t = lo + edge + (hi - lo - 2. * edge) * f64::from(i) / 8.;
            for side in [Side::Outside, Side::Inside] {
                worst = worst.max((radius(a, side, t) - radius(b, side, t)).abs());
            }
        }
    }
    worst
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cylinder(r: f64, lo: f64, hi: f64) -> Segment {
        Segment::new(Shape::Cylinder, Side::Outside, [lo, r], [hi, r])
    }
    fn shoulder(t: f64, a: f64, b: f64) -> Segment {
        Segment::new(Shape::Shoulder, Side::Shoulder, [t, a], [t, b])
    }

    #[test]
    fn joins_pieces_in_any_order() {
        let p = Profile::new(vec![
            cylinder(3., 5., 9.),
            shoulder(9., 0., 3.),
            shoulder(5., 3., 5.),
            cylinder(5., 0., 5.),
            shoulder(0., 0., 5.),
        ])
        .unwrap();
        let radii: Vec<f64> = p.outside_run().iter().map(|s| s.end[1]).collect();
        assert_eq!(radii, [5., 3., 3.]);
        assert!(!p.is_loop());
    }

    #[test]
    fn refuses_a_gap() {
        assert!(Profile::new(vec![shoulder(0., 0., 5.), cylinder(4., 0., 5.)]).is_err());
    }

    #[test]
    fn deviation_sees_a_wrong_diameter_and_a_wrong_length() {
        let a = [cylinder(5., 0., 5.)];
        assert_eq!(deviation(&a, &a), 0.);
        assert!((deviation(&a, &[cylinder(4.9, 0., 5.)]) - 0.1).abs() < 1e-9);
        assert!((deviation(&a, &[cylinder(5., 0., 4.9)]) - 5.).abs() < 1e-9);
    }

    #[test]
    fn arc_radius_follows_the_side_it_bulges_to() {
        let q = std::f64::consts::FRAC_PI_2;
        let convex = Segment::new(
            Shape::Arc {
                centre: [1., 4.],
                sweep: -q,
            },
            Side::Outside,
            [0., 4.],
            [1., 5.],
        );
        assert!((convex.radius_at(0.5) - (4. + 0.75f64.sqrt())).abs() < 1e-12);
        let concave = Segment::new(
            Shape::Arc {
                centre: [1., 5.],
                sweep: q,
            },
            Side::Outside,
            [0., 5.],
            [1., 4.],
        );
        assert!((concave.radius_at(0.5) - (5. - 0.75f64.sqrt())).abs() < 1e-12);
    }
}
