//! The check of a plan against the original, at several thousand points.

use super::*;
use std::cell::Cell;

/// What a solid has said so far. Several checkers may ask the same solid the same things.
#[derive(Default)]
pub(crate) struct Asked {
    /// Points on both sides of every face and all through the box, and whether each is inside.
    points: OnceCell<Vec<(V3, bool)>>,
    /// What there is at the points of a plan's own faces, which plans share.
    known: RefCell<HashMap<[u64; 3], Option<bool>>>,
    /// The solid's own lines, surfaces, and where lines meet it.
    pub(super) lines: OnceCell<Result<(Vec<Line>, Seen), String>>,
    pub(super) patches: OnceCell<Vec<Patch>>,
    pub(super) met: RefCell<HashMap<[[u64; 3]; 2], Met>>,
}

/// Asks the original solid and a plan the same questions.
pub struct Checker<'a> {
    pub(super) solid: &'a Solid,
    /// Built lazily on the first check so solids that fail planning pay zero classification cost.
    classifier: OnceCell<Classifier<'a>>,
    /// How far the short lines that stand for a free-form wall may be from it, or nothing.
    pub(super) soft: f64,
    pub(super) size: f64,
    /// How close to a face a sample may be for either answer to do.
    pub(super) hair: f64,
    /// Whether to look for cuts that run along no axis.
    pub(super) skews: bool,
    /// The last plan that was right at every point, and the last along every line, since a plan
    /// is often finished just after it was found to do.
    right_at: LastRight,
    pub(super) right_along: LastRight,
    /// The last plan found right at every point by asking only about what had changed.
    pub(super) right_grown: RefCell<Option<Block>>,
}

/// A plan and how much was compared.
#[derive(Default)]
pub(super) struct LastRight(RefCell<Option<(Block, usize)>>);

impl LastRight {
    fn is(&self, block: &Block) -> bool {
        self.0
            .borrow()
            .as_ref()
            .is_some_and(|(last, _)| last == block)
    }

    /// The answer for a plan, which is worked out only if it isn't the one that is kept.
    pub(super) fn or_else(
        &self,
        block: &Block,
        check: impl FnOnce() -> Result<usize, String>,
    ) -> Result<usize, String> {
        if let Some((last, count)) = &*self.0.borrow()
            && last == block
        {
            return Ok(*count);
        }
        let count = check()?;
        *self.0.borrow_mut() = Some((block.clone(), count));
        Ok(count)
    }
}

impl<'a> Checker<'a> {
    pub fn new(solid: &'a Solid) -> Self {
        let size = norm(sub(solid.hi, solid.lo));
        Checker {
            solid,
            classifier: OnceCell::new(),
            size,
            skews: false,
            right_at: LastRight::default(),
            right_along: LastRight::default(),
            right_grown: RefCell::default(),
            soft: if solid.curved() {
                // Moved this far along each axis in turn, a point between the two leaves it.
                0.9 * crate::curve::sag(size)
            } else {
                0.
            },
            hair: if solid.curved() {
                (size * 5e-5).clamp(2e-4, 5e-3)
            } else {
                1e-6
            },
        }
    }

    pub(super) fn classifier(&self) -> &Classifier<'a> {
        self.classifier
            .get_or_init(|| Classifier::new(&self.solid.part))
    }

    /// The original's own points, and whether each is inside it.
    pub(super) fn own(&self) -> &'a [(V3, bool)] {
        self.solid.asked.points.get_or_init(|| {
            let classifier = self.classifier();
            let step = (self.size * 1e-4).clamp(2e-3, 0.05);
            let mut points = Vec::new();
            // Close on both sides of every face, so that no face can be missing from a plan.
            for m in self.solid.meshes.iter().flatten() {
                let n = m.triangles.len();
                for t in (0..n).step_by((n / 12).max(1)) {
                    let [a, b, c] = m.triangles[t].map(|i| m.points[i]);
                    let normal = cross(sub(b, a), sub(c, a));
                    let l = norm(normal);
                    if l < 1e-12 {
                        continue;
                    }
                    let centre: V3 = std::array::from_fn(|i| (a[i] + b[i] + c[i]) / 3.);
                    for d in [step, -step, 10. * step, -10. * step] {
                        points.push(along(centre, scale(normal, 1. / l), d));
                    }
                }
            }
            // And evenly through the box, by a sequence that fills space without repeating.
            for i in 1..=4000u32 {
                let at = |a: f64| (0.5 + f64::from(i) * a).fract();
                let s = [
                    at(0.819_172_513_396_164_4),
                    at(0.671_043_606_703_789_3),
                    at(0.549_700_477_901_970_3),
                ];
                points.push(std::array::from_fn(|k| {
                    self.solid.lo[k] + s[k] * (self.solid.hi[k] - self.solid.lo[k])
                }));
            }
            points
                .into_iter()
                .filter_map(|p| match classifier.classify(p) {
                    State::In => Some((p, true)),
                    State::Out => Some((p, false)),
                    _ => None,
                })
                .collect()
        })
    }

    /// Whether the original has material at a point, asked more carefully than by `at`, for a
    /// difference that would refuse a plan. Quiddity 0.7.4 takes the word of the first two rays
    /// that agree, and near a ball's pole those can be the two that are wrong, so this wants a
    /// majority of two among all of them. Just inside a cone's tip nearly all are wrong.
    pub(super) fn surely_at(&self, p: V3) -> Option<bool> {
        const BLIND: f64 = 0.02;
        let part = &self.solid.part;
        let beside_tip = |f: usize| {
            let Surface::Cone {
                frame,
                radius,
                semi_angle,
            } = &part.faces[f].surface
            else {
                return false;
            };
            let tip = along(frame.origin, frame.z, -radius / semi_angle.tan());
            norm(sub(p, tip)) < BLIND && part.face_bounds(f).contains(tip, JOIN)
        };
        if (0..part.faces.len()).any(beside_tip) {
            return None;
        }
        if part.solids.len() > 1 {
            // The rays count the walls of all solids, which say nothing where they overlap.
            return self.at(p);
        }
        let votes = self.classifier().explain(p).into_iter().flatten();
        let more: i32 = votes.map(|n| if n % 2 == 1 { 1 } else { -1 }).sum();
        (more.abs() >= 2).then_some(more > 0)
    }

    /// Whether the original has material at a point, unless it's on a face.
    pub(crate) fn at(&self, p: V3) -> Option<bool> {
        let key = p.map(f64::to_bits);
        *self
            .solid
            .asked
            .known
            .borrow_mut()
            .entry(key)
            .or_insert_with(|| match self.classifier().classify(p) {
                State::In => Some(true),
                State::Out => Some(false),
                _ => None,
            })
    }

    /// The number of the original's own points that a shape by itself gets wrong.
    pub(crate) fn misses(&self, holds: impl Fn(V3) -> bool) -> usize {
        let points = self.own().iter();
        points.filter(|(p, inside)| holds(*p) != *inside).count()
    }

    /// The number of points that these cuts wrongly take out of a plan. What pads wrongly fill
    /// isn't counted, as a later cut may open it.
    pub(super) fn broken(&self, before: &Block, after: &Block, prisms: &[Prism]) -> usize {
        let step = (self.size * 1e-4).clamp(2e-3, 0.05);
        let own = prisms.iter().flat_map(|pr| prism_points(pr, step));
        let (old, new) = (Ends::default(), Ends::default());
        let own = own.filter_map(|p| Some((p, self.at(p)?)));
        let points = self.own().iter().copied().chain(own);
        points
            .filter(|&(p, inside)| {
                inside
                    && before.is(p, true, &old)
                    && after.is(p, false, &new)
                    && !self.by_a_hair_with(after, p, &new)
            })
            .count()
    }

    /// The plan with its cuts run on, if it's right, and the number of places it's right at.
    /// A cut that stops at a curved side leaves slivers until it's run on, so the lines are
    /// only looked at after that.
    pub(crate) fn finish(&self, block: Block) -> Result<(Block, usize), String> {
        let points = self.check(&block)?;
        let before = (block.solids.clone(), block.cuts.clone());
        let mut block = self.loosened(block);
        // Cuts that were parts of one may now be the same.
        dedup_cuts(&mut block)?;
        // The points needn't be asked again if nothing changed.
        let count = if before.0 == block.solids && before.1 == block.cuts {
            points + self.along_lines(&block)?
        } else {
            self.proved(&block)?
        };
        Ok((block, count))
    }

    /// Whether a plan is right, or will be once its cuts are run on.
    pub(crate) fn will_do(&self, block: &Block) -> bool {
        self.points(block, true).is_ok()
            && (self.along_lines(block).is_ok() || self.finish(block.clone()).is_ok())
    }

    /// Whether a point that differs does so only by rounding, on a face or where two parts
    /// of the plan meet. A real difference is there on every side of it too.
    pub(super) fn by_a_hair(&self, block: &Block, p: V3) -> bool {
        self.by_a_hair_with(block, p, &Ends::default())
    }

    pub(super) fn by_a_hair_with(&self, block: &Block, p: V3, ends: &Ends) -> bool {
        let any = |right: &dyn Fn(V3, bool) -> bool| {
            (0..6).any(|k| {
                let mut q = p;
                q[k / 2] += if k % 2 == 0 { self.hair } else { -self.hair };
                self.at(q).is_none_or(|inside| right(q, inside))
            })
        };
        // The quick answers all round it first.
        let all_sure = Cell::new(true);
        any(&|q, inside| {
            let (guess, sure) = block.guess(q, ends);
            all_sure.set(all_sure.get() && sure);
            guess != Some(!inside)
        }) || !all_sure.get() && any(&|q, inside| !block.is(q, !inside, ends))
    }

    /// The check of a plan that is finished: the points, and then along the lines. Until its cuts
    /// are run on, one may stop just inside a curved side, so a draft isn't held to the lines.
    pub fn proved(&self, block: &Block) -> Result<usize, String> {
        Ok(self.check(block)? + self.along_lines(block)?)
    }

    /// The same, where only the answer matters.
    pub(super) fn is_right(&self, block: &Block) -> bool {
        self.points(block, true).is_ok() && self.along_lines(block).is_ok()
    }

    /// The check of a draft, at points only.
    pub fn check(&self, block: &Block) -> Result<usize, String> {
        self.points(block, false)
    }

    /// The number of points compared, or how many are wrong, unless the first is enough.
    pub(super) fn points(&self, block: &Block, first: bool) -> Result<usize, String> {
        self.right_at
            .or_else(block, || self.ask_points(block, first))
    }

    /// Whether a plan is known to be right at every point.
    pub(super) fn is_known_right(&self, block: &Block) -> bool {
        self.right_at.is(block) || self.right_grown.borrow().as_ref() == Some(block)
    }

    /// Whether a plan is right at every point, where it was before one of its cuts or bosses was
    /// made longer. Then only the points that this may change are asked about.
    pub(super) fn grown_at_points(&self, block: &Block, i: usize, was: (f64, f64)) -> bool {
        let ends = Ends::default();
        let step = (self.size * 1e-4).clamp(2e-3, 0.05);
        let new = &block.cuts[i];
        let parts = [(new.lo, was.0), (was.1, new.hi)]
            .into_iter()
            .filter(|(lo, hi)| lo < hi)
            .map(|(lo, hi)| Prism {
                lo,
                hi,
                ..new.clone()
            });
        let grown = Grown::by(parts, block, 2. * self.hair);
        let right = |p: V3, inside: bool| {
            !block.is(p, !inside, &ends) || self.by_a_hair_with(block, p, &ends)
        };
        let own_right = |p: V3| {
            if (0..3).any(|i| p[i] < self.solid.lo[i] - 1. || p[i] > self.solid.hi[i] + 1.) {
                return !block.is(p, true, &ends);
            }
            self.at(p).is_none_or(|inside| right(p, inside))
        };
        let changed = self.own().iter().filter(|(p, _)| grown.has(*p));
        // The quickest to ask comes first.
        changed.copied().all(|(p, inside)| right(p, inside))
            && self.refused(block, true).is_ok()
            && prism_points(new, step).into_iter().all(own_right)
            && block
                .solids
                .iter()
                .chain(&block.cuts)
                .filter(|s| !std::ptr::eq(*s, new) && grown.is_near(s, 2. * step))
                .flat_map(|s| prism_points(s, step))
                .chain(others_points(block, step))
                .filter(|p| grown.has(*p))
                .all(own_right)
    }

    /// Why a plan won't do whatever it has at any point. Its outlines may have been looked at.
    fn refused(&self, block: &Block, same_outlines: bool) -> Result<(), String> {
        if has_tangent_edge_conflict(&block.edges, &block.solids)
            || has_tangent_edge_conflict(&block.cut_edges, block.solids.iter().chain(&block.cuts))
            || has_rounded_corner_chain(block.edges.iter().chain(&block.cut_edges))
            || has_untreated_tangent_chain(block, &block.edges, false)
            || has_untreated_tangent_chain(block, &block.cut_edges, true)
        {
            return Err("an edge treatment meets a tangent edge in one chain".into());
        }
        if has_missing_edge(block, &block.edges, false)
            || has_missing_edge(block, &block.cut_edges, true)
            || has_covered_edge(block, &block.edges, false, |p| self.at(p))
            || has_covered_edge(block, &block.cut_edges, true, |p| self.at(p))
            || has_notched_end(block, &block.edges, false, |p| self.at(p))
            || has_notched_end(block, &block.cut_edges, true, |p| self.at(p))
            || has_short_edge(block, &block.edges, false, |p| self.at(p))
            || has_short_edge(block, &block.cut_edges, true, |p| self.at(p))
        {
            return Err("an edge to be treated isn't there".into());
        }
        if !same_outlines && block.solids.iter().chain(&block.cuts).any(Prism::pinched) {
            return Err("an outline touches itself".into());
        }
        if super::loosen::leaves_film(block) {
            return Err("two cuts only just meet on a slanted wall".into());
        }
        let trims = block.trims.iter().filter_map(|t| match t {
            Trim::Outline { outline, .. } => Some(outline),
            _ => None,
        });
        let turned = block.turned.iter().chain(&block.crowns);
        let skews = block.skews.iter().map(|s| &s.cut);
        let slants = block.slants.iter().chain(skews).map(|s| &s.outline);
        if slants
            .chain(trims)
            .chain(turned.flat_map(|t| std::iter::once(&t.outline).chain(&t.voids)))
            .any(Loop::crosses_itself)
            || block.mouldings.iter().any(|m| m.section.crosses_itself())
            || block.drafted.iter().any(|d| d.outline.crosses_itself())
            || block.lofts.iter().chain(&block.tapered).any(|l| {
                [&l.bottom, &l.top]
                    .into_iter()
                    .any(|points| Loop::path(points).crosses_itself())
            })
        {
            return Err("an outline touches itself".into());
        }
        Ok(())
    }

    fn ask_points(&self, block: &Block, first: bool) -> Result<usize, String> {
        self.refused(block, false)?;
        let points = self.own();
        let ends = Ends::default();
        let differs = |p: V3, inside: bool| block.is(p, !inside, &ends);
        let mut wrong: Vec<V3> = points
            .iter()
            .filter(|(p, i)| differs(*p, *i) && !self.by_a_hair_with(block, *p, &ends))
            .map(|(p, _)| *p)
            .take(if first { 1 } else { usize::MAX })
            .collect();
        // The plan's own faces too, so that it can't have one that the original lacks.
        let step = (self.size * 1e-4).clamp(2e-3, 0.05);
        let mut count = points.len();
        for p in own_points(block, step) {
            if first && !wrong.is_empty() {
                break;
            }
            if (0..3).any(|i| p[i] < self.solid.lo[i] - 1. || p[i] > self.solid.hi[i] + 1.) {
                if block.is(p, true, &ends) {
                    count += 1;
                    wrong.push(p);
                }
                continue;
            }
            let Some(inside) = self.at(p) else {
                continue;
            };
            count += 1;
            if differs(p, inside) && !self.by_a_hair_with(block, p, &ends) {
                wrong.push(p);
            }
        }
        match wrong.first() {
            None => Ok(count),
            Some(p) => Err(format!(
                "the plan is wrong at {} of {count} points, such as [{:.3}, {:.3}, {:.3}]",
                wrong.len(),
                p[0],
                p[1],
                p[2]
            )),
        }
    }
}

/// Whether a prism's 3D AABB overlaps the box `[u_lo, u_hi] × [s_lo, s_hi]` oriented along `axis`.
pub(super) fn prism_overlaps_box(
    p: &Prism,
    axis: Axis,
    u_lo: P2,
    u_hi: P2,
    s_lo: f64,
    s_hi: f64,
) -> bool {
    let mut plo3 = [0.; 3];
    let mut phi3 = [0.; 3];
    let pax = p.axis.index();
    let [pu, pv] = across(p.axis);
    let (po_lo, po_hi) = p.outline.bounds();
    plo3[pax] = p.lo;
    phi3[pax] = p.hi;
    plo3[pu] = po_lo[0];
    phi3[pu] = po_hi[0];
    plo3[pv] = po_lo[1];
    phi3[pv] = po_hi[1];

    let ax = axis.index();
    let [iu, iv] = across(axis);
    phi3[ax] >= s_lo - JOIN
        && plo3[ax] <= s_hi + JOIN
        && phi3[iu] >= u_lo[0] - JOIN
        && plo3[iu] <= u_hi[0] + JOIN
        && phi3[iv] >= u_lo[1] - JOIN
        && plo3[iv] <= u_hi[1] + JOIN
}

pub(super) fn prism_points(s: &Prism, step: f64) -> Vec<V3> {
    let mut out = Vec::new();
    let deep = s.hi - s.lo;
    for loop_ref in std::iter::once(&s.outline).chain(&s.voids) {
        // A curve has many short lines, and a few of them will do.
        let curved = loop_ref.pieces.iter().filter(|q| q.curve != 0).count();
        for (k, q) in loop_ref.pieces.iter().enumerate() {
            if q.curve != 0 && k % (curved / 40).max(1) != 0 {
                continue;
            }
            for share in [0.1, 0.35, 0.5, 0.65, 0.9] {
                let (a, b, m) = (q.at(share - 0.01), q.at(share + 0.01), q.at(share));
                let l = dist(a, b).max(1e-12);
                let n: P2 = [-(b[1] - a[1]) / l, (b[0] - a[0]) / l];
                for side in [step, -step] {
                    for t in [
                        step,
                        0.3 * deep,
                        0.5 * deep,
                        0.8 * deep,
                        deep - step,
                        -step,
                        deep + step,
                    ] {
                        out.push(lift(
                            s.axis,
                            [m[0] + n[0] * side, m[1] + n[1] * side],
                            s.lo + t,
                        ));
                    }
                }
            }
        }
    }
    out
}

fn own_points(block: &Block, step: f64) -> Vec<V3> {
    let mut out = Vec::new();
    for s in block.solids.iter().chain(&block.cuts) {
        out.extend(prism_points(s, step));
    }
    out.extend(others_points(block, step));
    out
}

/// Those of all but its extrudes and cuts.
fn others_points(block: &Block, step: f64) -> Vec<V3> {
    let mut out = Vec::new();
    for l in block.lofts.iter().chain(&block.tapered) {
        out.extend(l.points(step));
    }
    for t in &block.tubes {
        out.extend(t.points(step));
    }
    for m in &block.mouldings {
        out.extend(m.points(step));
    }
    for s in &block.slants {
        out.extend(s.points(step));
    }
    for s in &block.skews {
        out.extend(s.points(step));
    }
    for d in &block.drafted {
        out.extend(d.points(step));
    }
    for t in &block.trims {
        out.extend(t.points(block.lo, block.hi, step));
    }
    for h in block.turned.iter().chain(&block.crowns) {
        out.extend(h.points(step));
    }
    for h in &block.holes {
        let (x, y) = square_to(h.into);
        for a in &h.at {
            let deep = h.depth.unwrap_or(1.);
            for t in [step, 0.5 * deep, deep - step, deep + step] {
                for r in [0., h.diameter / 2. - step, h.diameter / 2. + step] {
                    for k in 0..4 {
                        let (s, c) = (f64::from(k) * 1.7 + 0.3).sin_cos();
                        let p = along(*a, h.into, t);
                        out.push(add(p, add(scale(x, r * c), scale(y, r * s))));
                    }
                }
            }
        }
    }
    out
}
