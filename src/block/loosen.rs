//! Moves the ends of cuts and bosses to where they are clear of the material.

use super::*;

impl<'a> Checker<'a> {
    /// Runs each side cut on past the part, where that changes nothing, so that it still
    /// goes through when the part is made larger.
    pub(super) fn loosened(&self, mut block: Block) -> Block {
        let reach = (0..3).map(|i| (block.lo[i], block.hi[i]));
        let reach: Vec<(f64, f64)> = reach.collect();
        for i in 0..block.cuts.len() {
            if block.cuts[i].adds {
                continue;
            }
            let (pin_lo, pin_hi) = cut_pins(&block, i);
            let (lo, hi) = reach[block.cuts[i].axis.index()];
            let was = (block.cuts[i].lo, block.cuts[i].hi);
            let can_lo = !pin_lo && lo < was.0 - JOIN;
            let can_hi = !pin_hi && hi > was.1 + JOIN;
            let mut tries = [(0., 0.); 3];
            let mut n = 0;
            if can_lo && can_hi {
                tries[n] = (lo, hi);
                n += 1;
            }
            if can_lo {
                tries[n] = (lo, was.1);
                n += 1;
            }
            if can_hi {
                tries[n] = (was.0, hi);
                n += 1;
            }
            for &(a, b) in &tries[..n] {
                if self.try_extend_cut(&mut block, i, a, b) {
                    break;
                }
            }
        }
        // Where a cut's end is in the open, such as beside a slanted wall or where a curved side
        // bulges right to it, or a hollow/annular cut grazes a coplanar wall, stopping flush leaves a sliver or a grazing boolean failure, so take
        // its open end 1 mm into the open.
        let has_planar_cap = |axis: Axis, h: f64, uv_bounds: (P2, P2)| {
            self.solid.part.faces.iter().enumerate().any(|(f, face)| {
                if !matches!(face.surface, Surface::Plane { .. })
                    || !matches!(self.solid.stance(f, axis), Stance::Cap { height, .. } if (height - h).abs() < JOIN)
                {
                    return false;
                }
                let (mut flo, mut fhi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
                for &(e, _) in face.loops.iter().flat_map(|l| &l.edges) {
                    let edge = &self.solid.part.edges[e];
                    for p in [edge.start, edge.end] {
                        let uv = flatten(axis, p);
                        for k in 0..2 {
                            flo[k] = flo[k].min(uv[k]);
                            fhi[k] = fhi[k].max(uv[k]);
                        }
                    }
                }
                flo[0].is_finite()
                    && fhi[0] >= uv_bounds.0[0] - JOIN
                    && flo[0] <= uv_bounds.1[0] + JOIN
                    && fhi[1] >= uv_bounds.0[1] - JOIN
                    && flo[1] <= uv_bounds.1[1] + JOIN
            })
        };
        let has_curved_surface = self
            .solid
            .part
            .faces
            .iter()
            .any(|f| !matches!(f.surface, Surface::Plane { .. }));
        // Only beside one of these can a cut end in the open and yet touch something there.
        let has_leaning_wall = has_curved_surface
            || (0..self.solid.part.faces.len()).any(|f| {
                let out = self.solid.outward(f);
                out.is_some_and(|(_, n)| n.iter().all(|c| c.abs() < 1. - 1e-9))
            });
        for i in 0..block.cuts.len() {
            if block.cuts[i].adds {
                continue;
            }
            let axis = block.cuts[i].axis;
            let uv_bounds = block.cuts[i].outline.bounds();
            let (pin_lo, pin_hi) = cut_pins(&block, i);
            for by in [[-1., 0.], [0., 1.]] {
                if (pin_lo && by[0] != 0.) || (pin_hi && by[1] != 0.) {
                    continue;
                }
                let was = (block.cuts[i].lo, block.cuts[i].hi);
                let is_hi = by[1] != 0.;
                let end = if is_hi { was.1 } else { was.0 };
                let open_end = has_leaning_wall && !has_planar_cap(axis, end, uv_bounds);
                if self.hair <= 1e-6 && block.cuts[i].voids.is_empty() && !open_end {
                    continue;
                }
                // Prefer snapping a buried/curved cut end to a clean integer with [0.5, 1.5) mm
                // clearance (also scrubbing sub-1e-4 B-rep chord noise), falling back to +/-1 mm.
                let (snap_a, snap_b) = if is_hi {
                    (was.0, (end + 0.5).ceil() + 0.0)
                } else {
                    ((end - 0.5).floor() + 0.0, was.1)
                };
                let plain = (was.0 + by[0], was.1 + by[1]);
                let extended = self.try_extend_cut(&mut block, i, snap_a, snap_b);
                let mut extended = extended
                    || ((snap_a - plain.0).abs() > 1e-9 || (snap_b - plain.1).abs() > 1e-9)
                        && self.try_extend_cut(&mut block, i, plain.0, plain.1);
                // Something may stand close by, and a little is enough to leave no sliver. It
                // stops halfway to that, as touching it would be no better.
                for by in [0.1, 0.01] {
                    if extended || !open_end {
                        break;
                    }
                    let to = |by: f64| {
                        if is_hi {
                            (was.0, tidy(was.1 + by))
                        } else {
                            (tidy(was.0 - by), was.1)
                        }
                    };
                    let ((a, b), (far_a, far_b)) = (to(by), to(2. * by));
                    extended = !self.extension_hits_material(&mut block, i, far_a, far_b)
                        && self.try_extend_cut(&mut block, i, a, b);
                }
            }
        }
        // Likewise, an additive boss meeting a curved surface (such as a circular saddle on a
        // cylinder) often terminates tangentially right on the curved skin, causing grazing
        // boolean degeneracies. Push any buried non-planar end gently into the supporting stock
        // when the entire extended band already lies inside existing material.
        if has_curved_surface {
            for i in 0..block.cuts.len() {
                if !block.cuts[i].adds {
                    continue;
                }
                let axis = block.cuts[i].axis;
                let uv_bounds = block.cuts[i].outline.bounds();
                let (pin_lo, pin_hi) = cut_pins(&block, i);
                let deep = block.cuts[i].hi - block.cuts[i].lo;
                if deep <= JOIN {
                    continue;
                }
                for (is_hi, pinned) in [(false, pin_lo), (true, pin_hi)] {
                    let end = if is_hi {
                        block.cuts[i].hi
                    } else {
                        block.cuts[i].lo
                    };
                    let has_cut_edge = block.cut_edges.iter().any(|e| {
                        e.runs
                            .iter()
                            .any(|r| r.axis == axis && (r.height - end).abs() < JOIN)
                    });
                    if pinned || has_cut_edge || has_planar_cap(axis, end, uv_bounds) {
                        continue;
                    }
                    // Try snapping a buried boss end to a clean integer within [0.5, 1.5) mm
                    // (and within half the boss's depth) before plain steps.
                    let snap_step = if is_hi {
                        (end + 0.5).ceil() - end
                    } else {
                        end - (end - 0.5).floor()
                    };
                    let mut extended = false;
                    if snap_step > JOIN && snap_step <= 0.5 * deep {
                        extended = self.try_extend_boss(&mut block, i, is_hi, snap_step);
                    }
                    if !extended {
                        for frac in [1.0_f64, 0.25] {
                            let step = frac.min(0.5 * deep);
                            if step <= JOIN {
                                continue;
                            }
                            if self.try_extend_boss(&mut block, i, is_hi, step) {
                                break;
                            }
                        }
                    }
                }
            }
        }
        block
    }

    /// Pushes an additive boss's `lo` or `hi` end inward by `step` only when the entire added
    /// band already lies inside pre-`cuts[i]` solid material (zero geometry change, avoids
    /// grazing tangential boolean joins on curved skins without filling earlier cuts/chamfers).
    pub(super) fn try_extend_boss(
        &self,
        block: &mut Block,
        i: usize,
        is_hi: bool,
        step: f64,
    ) -> bool {
        let pr = &block.cuts[i];
        let (band_lo, band_hi) = if is_hi {
            (pr.hi, pr.hi + step)
        } else {
            (pr.lo - step, pr.lo)
        };
        let eps = (step * 0.05).clamp(JOIN, 0.05);
        let levels = [band_lo + eps, 0.5 * (band_lo + band_hi), band_hi - eps];
        // Sample every perimeter piece proportionally to sweep/length, nudged slightly inward
        // into `pr`'s solid region so exact-boundary floating-point flips are avoided, plus a
        // 5x5 interior grid.
        let mut samples_uv: Vec<P2> = Vec::new();
        for (is_outer, loop_ref) in
            std::iter::once((true, &pr.outline)).chain(pr.voids.iter().map(|v| (false, v)))
        {
            let area_sign = if loop_ref.area() >= 0. { 1. } else { -1. };
            // Inward into `pr`'s solid region: left of a CCW outer loop, right of a CCW void.
            let inward_sign = if is_outer { area_sign } else { -area_sign };
            for p in &loop_ref.pieces {
                let steps = if p.bow.is_some() {
                    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                    let n = (p.sweep().abs() / (std::f64::consts::PI / 8.)).ceil() as usize;
                    n.clamp(4, 24)
                } else {
                    4
                };
                for k in 0..steps {
                    let q = p.at(k as f64 / steps as f64);
                    if let Some(t) = piece_tangent(p, q) {
                        let nudged = [
                            q[0] - inward_sign * t[1] * (2. * JOIN),
                            q[1] + inward_sign * t[0] * (2. * JOIN),
                        ];
                        if pr.contains_uv(nudged) {
                            samples_uv.push(nudged);
                            continue;
                        }
                    }
                    samples_uv.push(q);
                }
            }
        }
        let (u_lo, u_hi) = pr.outline.bounds();
        for ix in 1..=5 {
            for iy in 1..=5 {
                let uv = [
                    u_lo[0] + (u_hi[0] - u_lo[0]) * (f64::from(ix) / 6.),
                    u_lo[1] + (u_hi[1] - u_lo[1]) * (f64::from(iy) / 6.),
                ];
                if pr.contains_uv(uv) {
                    samples_uv.push(uv);
                }
            }
        }
        if samples_uv.is_empty() {
            return false;
        }
        // Check buriedness against the material state immediately BEFORE `cuts[i]` is unioned
        // (stock + `edges` + `skews` + `cuts[..i]`, excluding later cuts and drilled holes so coaxial
        // drilled bosses can still extend cleanly while earlier cuts/chamfers are protected).
        let pre_i_holds = |p: V3| -> bool {
            let Some(after_edges) = block.treated_stock_holds(p) else {
                return false;
            };
            drawn(&block.cuts[..i], p, block.skewed(p, after_edges))
        };
        let all_buried = levels.into_iter().all(|h| {
            samples_uv
                .iter()
                .all(|&uv| pre_i_holds(lift(pr.axis, uv, h)))
        });
        if !all_buried {
            return false;
        }
        let was = (block.cuts[i].lo, block.cuts[i].hi);
        let known = self.is_known_right(block);
        if is_hi {
            block.cuts[i].hi = tidy(was.1 + step);
        } else {
            block.cuts[i].lo = tidy(was.0 - step);
        }
        if self.still_right(known, block, i, was) {
            true
        } else {
            (block.cuts[i].lo, block.cuts[i].hi) = was;
            false
        }
    }

    /// Extends subtracting cut `i` to `[a, b]` only if doing so neither removes original
    /// material in the newly added axial spans nor fails the full plan check.
    fn try_extend_cut(&self, block: &mut Block, i: usize, a: f64, b: f64) -> bool {
        let was = (block.cuts[i].lo, block.cuts[i].hi);
        if a == was.0 && b == was.1 {
            return true;
        }
        if self.extension_hits_material(block, i, a, b) {
            return false;
        }
        let known = self.is_known_right(block);
        (block.cuts[i].lo, block.cuts[i].hi) = (a, b);
        if self.still_right(known, block, i, was) {
            true
        } else {
            (block.cuts[i].lo, block.cuts[i].hi) = was;
            false
        }
    }

    /// Whether the plan is right with a cut or boss that has been made longer. `known` says whether
    /// it was right before that.
    fn still_right(&self, known: bool, block: &Block, i: usize, was: (f64, f64)) -> bool {
        let at_points = if known {
            self.grown_at_points(block, i, was)
        } else {
            self.points(block, true).is_ok()
        };
        let right = at_points && self.grown_right(block, i, was);
        if right {
            *self.right_grown.borrow_mut() = Some(block.clone());
        }
        right
    }

    /// Whether the plan is right in all that a cut or boss reaches now and didn't before.
    fn grown_right(&self, block: &Block, i: usize, was: (f64, f64)) -> bool {
        let new = &block.cuts[i];
        [(new.lo, was.0), (was.1, new.hi)]
            .into_iter()
            .filter(|(lo, hi)| lo < hi)
            .all(|(lo, hi)| {
                let part = Prism {
                    lo,
                    hi,
                    ..new.clone()
                };
                self.right_within(block, &part)
            })
    }

    /// Tests a single point `p`: if the pre-extension plan does not already treat `p` as empty,
    /// checks whether extending `block.cuts[i]` to `next` removes real material from the
    /// original solid (restoring `was` before returning).
    fn hits_original_material(
        &self,
        block: &mut Block,
        i: usize,
        was: (f64, f64),
        next: (f64, f64),
        p: V3,
    ) -> bool {
        if block.holds(p) == Some(false) {
            return false;
        }
        (block.cuts[i].lo, block.cuts[i].hi) = next;
        let hit =
            block.holds(p) == Some(false) && self.at(p) == Some(true) && !self.by_a_hair(block, p);
        (block.cuts[i].lo, block.cuts[i].hi) = was;
        hit
    }

    /// Whether extending subtracting cut `i` to `[a, b]` removes real material from the
    /// original solid (catching thin opposite walls, slanted walls, curved shells, or small
    /// features that sparse global sampling can miss).
    pub(super) fn extension_hits_material(
        &self,
        block: &mut Block,
        i: usize,
        a: f64,
        b: f64,
    ) -> bool {
        let was = (block.cuts[i].lo, block.cuts[i].hi);
        let mut spans = [(0., 0.); 2];
        let mut span_count = 0;
        if a < was.0 {
            spans[span_count] = (a, was.0);
            span_count += 1;
        }
        if b > was.1 {
            spans[span_count] = (was.1, b);
            span_count += 1;
        }
        if span_count == 0 {
            return false;
        }

        let axis = block.cuts[i].axis;
        let ax = axis.index();
        let [iu, iv] = across(axis);
        let (u_lo, u_hi) = block.cuts[i].outline.bounds();
        let step = (self.size * 1e-4).clamp(2e-3, 0.05);
        let min_gap = (2.0 * self.hair).max(JOIN);
        let next = (a, b);
        let offsets = [2.0 * self.hair, step];

        // Quick 3D AABB rejection against the solid's overall bounds.
        if u_hi[0] < self.solid.lo[iu] - JOIN
            || u_lo[0] > self.solid.hi[iu] + JOIN
            || u_hi[1] < self.solid.lo[iv] - JOIN
            || u_lo[1] > self.solid.hi[iv] + JOIN
        {
            return false;
        }

        // Determine which extended spans can actually overlap additive geometry in `block`.
        let has_non_prism_stock = !block.lofts.is_empty()
            || !block.tubes.is_empty()
            || !block.mouldings.is_empty()
            || !block.slants.is_empty()
            || !block.skews.is_empty()
            || block.drafted.iter().any(|d| d.adds)
            || block.turned.iter().any(|t| t.adds);
        let span_overlaps_stock = |s_lo: f64, s_hi: f64| -> bool {
            if s_hi - s_lo <= min_gap
                || s_hi < self.solid.lo[ax] - JOIN
                || s_lo > self.solid.hi[ax] + JOIN
            {
                return false;
            }
            if has_non_prism_stock {
                return true;
            }
            block
                .solids
                .iter()
                .chain(block.cuts.iter().filter(|c| c.adds))
                .any(|p| prism_overlaps_box(p, axis, u_lo, u_hi, s_lo, s_hi))
        };

        let mut active_spans = [(0., 0.); 2];
        let mut active_count = 0;
        for &(s_lo, s_hi) in &spans[..span_count] {
            if span_overlaps_stock(s_lo, s_hi) {
                active_spans[active_count] = (s_lo, s_hi);
                active_count += 1;
            }
        }
        if active_count == 0 {
            return false;
        }

        // Collect a bounded, deduplicated set of 2D interior points of the cut's outline:
        // a 5x5 grid plus inward offsets along strided boundary pieces at 15%/50%/85% so
        // thin, curved, or non-convex (U/L/C-shaped) outlines are always covered.
        let uv_pts = {
            let outline = &block.cuts[i].outline;
            let cell = ((u_hi[0] - u_lo[0]).max(u_hi[1] - u_lo[1]) / 32.0).max(step);
            let mut seen = BTreeSet::<(i64, i64)>::new();
            let mut pts = Vec::new();
            let mut push_inside = |q: P2| -> bool {
                if block.cuts[i].contains_uv(q) && block.cuts[i].boundary_distance(q) > self.hair {
                    let key = ((q[0] / cell).round() as i64, (q[1] / cell).round() as i64);
                    if seen.insert(key) {
                        pts.push(q);
                    }
                    true
                } else {
                    false
                }
            };
            for gu in 0..5 {
                let u = u_lo[0] + (f64::from(gu) + 0.5) / 5.0 * (u_hi[0] - u_lo[0]);
                for gv in 0..5 {
                    let v = u_lo[1] + (f64::from(gv) + 0.5) / 5.0 * (u_hi[1] - u_lo[1]);
                    push_inside([u, v]);
                }
            }
            for loop_ref in std::iter::once(outline).chain(&block.cuts[i].voids) {
                let piece_stride = (loop_ref.pieces.len() / 32).max(1);
                for q in loop_ref.pieces.iter().step_by(piece_stride) {
                    let full_closed = crate::flat::near(q.start, q.end);
                    let share_count = if full_closed { 12usize } else { 3usize };
                    for si in 0..share_count {
                        let share = if full_closed {
                            (si as f64 + 0.5) / share_count as f64
                        } else {
                            [0.15, 0.5, 0.85][si]
                        };
                        let (p0, p1, m) = (q.at(share - 0.01), q.at(share + 0.01), q.at(share));
                        let l = dist(p0, p1);
                        if l <= 1e-12 {
                            continue;
                        }
                        let n: P2 = [-(p1[1] - p0[1]) / l, (p1[0] - p0[0]) / l];
                        'probe: for d in [5.0 * step, step, 2.0 * self.hair] {
                            for sign in [1.0, -1.0] {
                                if push_inside([m[0] + n[0] * sign * d, m[1] + n[1] * sign * d]) {
                                    break 'probe;
                                }
                            }
                        }
                    }
                }
            }
            if pts.is_empty() {
                if !block.cuts[i].voids.is_empty() {
                    // Thin hollow/annular cut too narrow to probe safely: refuse to extend.
                    return true;
                }
                pts.push(outline.inner_point());
            }
            pts
        };

        for &(s_lo, s_hi) in &active_spans[..active_count] {
            let mut cuts_t: Vec<f64> = vec![s_lo, s_hi];

            // Pass 1 (targeted & streaming): overlap-centered probes, mesh-triangle probes
            // (for curved shells/hollow rings/small features), and analytic plane intersections
            // (for slanted walls). Short-circuits immediately on the first hit.
            for f in 0..self.solid.part.faces.len() {
                let bb = self.solid.part.face_bounds(f);
                if !bb.min.iter().chain(&bb.max).all(|v| v.is_finite()) {
                    continue;
                }
                if bb.max[iu] < u_lo[0] - JOIN
                    || bb.min[iu] > u_hi[0] + JOIN
                    || bb.max[iv] < u_lo[1] - JOIN
                    || bb.min[iv] > u_hi[1] + JOIN
                    || bb.max[ax] < s_lo - JOIN
                    || bb.min[ax] > s_hi + JOIN
                {
                    continue;
                }
                let t0 = bb.min[ax].clamp(s_lo, s_hi);
                let t1 = bb.max[ax].clamp(s_lo, s_hi);
                cuts_t.push(t0);
                cuts_t.push(t1);

                // 1a. Overlap-box center probes (catches small pins/bosses between `uv_pts`).
                let ou0 = u_lo[0].max(bb.min[iu]);
                let ou1 = u_hi[0].min(bb.max[iu]);
                let ov0 = u_lo[1].max(bb.min[iv]);
                let ov1 = u_hi[1].min(bb.max[iv]);
                if ou0 <= ou1 && ov0 <= ov1 {
                    let uv = [0.5 * (ou0 + ou1), 0.5 * (ov0 + ov1)];
                    if block.cuts[i].contains_uv(uv)
                        && block.cuts[i].boundary_distance(uv) > self.hair
                    {
                        let mid = 0.5 * (t0 + t1);
                        if self.hits_original_material(block, i, was, next, lift(axis, uv, mid)) {
                            return true;
                        }
                        let ends_distinct = (t1 - t0).abs() > JOIN;
                        let end_count = if ends_distinct { 2 } else { 1 };
                        let ends = [t0, t1];
                        for &te in &ends[..end_count] {
                            for d in offsets {
                                for sign in [-1.0, 1.0] {
                                    let t = te + sign * d;
                                    if t > s_lo + self.hair
                                        && t < s_hi - self.hair
                                        && self.hits_original_material(
                                            block,
                                            i,
                                            was,
                                            next,
                                            lift(axis, uv, t),
                                        )
                                    {
                                        return true;
                                    }
                                }
                            }
                        }
                        if t1 - t0 > 4.0 * step {
                            for frac in [0.25, 0.75] {
                                let t = t0 + frac * (t1 - t0);
                                if self.hits_original_material(
                                    block,
                                    i,
                                    was,
                                    next,
                                    lift(axis, uv, t),
                                ) {
                                    return true;
                                }
                            }
                        }
                    }
                }

                // 1b. Analytic intersection for tilted planar faces (slanted walls/gussets
                // whose 2 large triangles may have centroids outside a small cut).
                if let Surface::Plane { frame } = &self.solid.part.faces[f].surface
                    && frame.z[ax].abs() > 1e-6
                    && frame.z[ax].abs() < 1.0 - 1e-6
                {
                    for &uv in &uv_pts {
                        let num = frame.z[iu] * (frame.origin[iu] - uv[0])
                            + frame.z[iv] * (frame.origin[iv] - uv[1]);
                        let t = frame.origin[ax] + num / frame.z[ax];
                        if t < s_lo - step || t > s_hi + step {
                            continue;
                        }
                        let on_plane = lift(axis, uv, t);
                        for d in offsets {
                            for sign in [-1.0, 1.0] {
                                let q = along(on_plane, frame.z, sign * d);
                                if q[ax] <= s_lo + self.hair || q[ax] >= s_hi - self.hair {
                                    continue;
                                }
                                let quv = [q[iu], q[iv]];
                                if block.cuts[i].contains_uv(quv)
                                    && block.cuts[i].boundary_distance(quv) > self.hair
                                    && self.hits_original_material(block, i, was, next, q)
                                {
                                    return true;
                                }
                            }
                        }
                    }
                }

                // 1c. Tessellated mesh-triangle probes (catches curved shells, hollow rings,
                // and features sitting inside non-convex legs of the cut).
                if let Some(Some(m)) = self.solid.meshes.get(f) {
                    let tri_stride = (m.triangles.len() / 256).max(1);
                    for tri in m.triangles.iter().step_by(tri_stride) {
                        let [p0, p1, p2] = tri.map(|idx| m.points[idx]);
                        let c: V3 = std::array::from_fn(|k| (p0[k] + p1[k] + p2[k]) / 3.0);
                        if c[ax] < s_lo - step
                            || c[ax] > s_hi + step
                            || c[iu] < u_lo[0] - step
                            || c[iu] > u_hi[0] + step
                            || c[iv] < u_lo[1] - step
                            || c[iv] > u_hi[1] + step
                        {
                            continue;
                        }
                        let normal = cross(sub(p1, p0), sub(p2, p0));
                        let l = norm(normal);
                        if l < 1e-12 {
                            continue;
                        }
                        let n = scale(normal, 1.0 / l);
                        for d in offsets {
                            for sign in [-1.0, 1.0] {
                                let q = along(c, n, sign * d);
                                if q[ax] <= s_lo + self.hair || q[ax] >= s_hi - self.hair {
                                    continue;
                                }
                                let quv = [q[iu], q[iv]];
                                if block.cuts[i].contains_uv(quv)
                                    && block.cuts[i].boundary_distance(quv) > self.hair
                                    && self.hits_original_material(block, i, was, next, q)
                                {
                                    return true;
                                }
                            }
                        }
                    }
                }
            }

            // Pass 2: axial breakpoints from all overlapping faces + block prisms so every
            // thin axis-normal wall (even with huge 2-triangle faces) is sampled dead-center.
            for p in block.solids.iter().chain(&block.cuts) {
                if p.axis == axis {
                    for t in [p.lo, p.hi] {
                        if (s_lo..=s_hi).contains(&t) {
                            cuts_t.push(t);
                        }
                    }
                } else {
                    let [pu, pv] = across(p.axis);
                    let (plo, phi) = p.outline.bounds();
                    if pu == ax {
                        for t in [plo[0], phi[0]] {
                            if (s_lo..=s_hi).contains(&t) {
                                cuts_t.push(t);
                            }
                        }
                    }
                    if pv == ax {
                        for t in [plo[1], phi[1]] {
                            if (s_lo..=s_hi).contains(&t) {
                                cuts_t.push(t);
                            }
                        }
                    }
                }
            }

            cuts_t.sort_by(f64::total_cmp);
            cuts_t.dedup_by(|x, y| (*x - *y).abs() < JOIN);

            for w in cuts_t.windows(2) {
                let (t0, t1) = (w[0], w[1]);
                if t1 - t0 <= min_gap {
                    continue;
                }
                let slices = [
                    0.5 * (t0 + t1),
                    t0 + 0.25 * (t1 - t0),
                    t0 + 0.75 * (t1 - t0),
                ];
                let slice_count = if t1 - t0 > 4.0 * step { 3 } else { 1 };
                for &t in &slices[..slice_count] {
                    for &uv in &uv_pts {
                        if self.hits_original_material(block, i, was, next, lift(axis, uv, t)) {
                            return true;
                        }
                    }
                }
            }
        }

        false
    }
}

/// Whether a tapered cut and another cut only just meet, on a wall that is square to no axis. The
/// two are written to different numbers of decimals, so a film could be left between them.
pub(super) fn leaves_film(block: &Block) -> bool {
    const BY: f64 = 1e-4;
    if block.tapered.is_empty() {
        return false;
    }
    block.cuts.iter().filter(|c| !c.adds).any(|c| {
        let slanted = |p: &&Piece| {
            let way = p.heading(false);
            p.curve == 0 && p.bow.is_none() && way.iter().all(|v| v.abs() > 1e-9)
        };
        c.outline.pieces.iter().filter(slanted).any(|p| {
            let way = p.heading(false);
            (0..320).any(|k| {
                let at = p.at((f64::from(k % 40) + 0.5) / 40.);
                let height = c.lo + (c.hi - c.lo) * (f64::from(k / 40) + 0.5) / 8.;
                let beside = |by: f64| {
                    let q = [at[0] - way[1] * by, at[1] + way[0] * by];
                    lift(c.axis, q, height)
                };
                let sides = [beside(BY), beside(-BY)];
                block.tapered.iter().any(|l| {
                    let [a, b] = sides.map(|q| (l.holds(q), c.holds(q)));
                    a.0 != b.0 && a.1 != b.1 && a.0 != a.1
                }) && block.treated_stock_holds(beside(0.)) != Some(false)
            })
        })
    })
}
