//! Plans a part whose regions run along different axes, such as a connector with bent leads or a
//! bracket. The box round it is split at planes of its own faces until what is in each cell is a
//! prism along one axis, and cells that carry on from each other are put together again.
//!
//! It's for parts that nothing else explains, and says less about them than the other plans do.

use super::*;
use crate::solid::Wall;
use std::rc::Rc;

/// A part that comes to more pieces than this is no easier to edit than its STEP file.
const MOST: usize = 400;
/// Each split leaves two cells for one, so this bounds the time.
const SPLITS: usize = 600;

const AXES: [Axis; 3] = [Axis::X, Axis::Y, Axis::Z];

/// A face, as the cells see it.
struct Side {
    face: usize,
    stance: [Stance; 3],
    lo: V3,
    hi: V3,
    triangles: Vec<[V3; 3]>,
}

/// A box, and the faces that pass through its inside, each with those of its triangles that do.
struct Cell {
    lo: V3,
    hi: V3,
    sides: Vec<(usize, Vec<usize>)>,
}

/// What the cells come to: extrudes, then cuts in cells of their own, then what stands in those.
#[derive(Default)]
struct Made {
    solids: Vec<Prism>,
    cuts: Vec<Prism>,
    late: Vec<Prism>,
}

/// Why a cell has no section.
enum Unread {
    /// Outlines meet at a corner there, which a split through it takes apart.
    Corner(V3),
    No(&'static str),
}

/// One outline with what is left out of it.
struct Region {
    outline: Loop,
    voids: Vec<Loop>,
}

impl Region {
    fn prism(self, adds: bool, axis: Axis, lo: f64, hi: f64) -> Prism {
        Prism {
            adds,
            axis,
            lo,
            hi,
            named: self.outline.named(),
            outline: self.outline,
            voids: self.voids,
        }
    }
}

/// A face unrolled along an axis, optionally extended by planar `Corner::more` triangles.
struct CellWall {
    wall: Wall,
    extra: Option<WallExtra>,
    lo: f64,
    hi: f64,
}

/// Planar triangles added to a wall by filled-back corners, projected into `(s, height)` along
/// the wall's own 2D line `(origin, dir)` (material on the left).
struct WallExtra {
    origin: P2,
    dir: P2,
    tris: Vec<[(f64, f64); 3]>,
}

impl CellWall {
    fn new(wall: Wall, solid: &Solid, face: usize, axis: Axis, corners: &[Corner]) -> Self {
        let (mut lo, mut hi) = (wall.lo, wall.hi);
        let extra = if matches!(solid.part.faces[face].surface, Surface::Plane { .. }) {
            let more: Vec<[V3; 3]> = corners
                .iter()
                .flat_map(|c| &c.more)
                .filter(|(m, _)| *m == face)
                .flat_map(|(_, ts)| ts.iter().copied())
                .collect();
            if more.is_empty() {
                None
            } else {
                wall.full_stretch()
                    .and_then(|ps| ps.into_iter().find(|p| p.bow.is_none()))
                    .and_then(|line| {
                        let origin = line.start;
                        let dir = line.heading(false);
                        let w = axis.index();
                        let mut tris = Vec::with_capacity(more.len());
                        for tri in more {
                            let mut pts = [(0., 0.); 3];
                            for (k, p) in tri.iter().enumerate() {
                                let q = flatten(axis, *p);
                                let d = [q[0] - origin[0], q[1] - origin[1]];
                                if (dir[0] * d[1] - dir[1] * d[0]).abs() > JOIN {
                                    return None;
                                }
                                let s = d[0] * dir[0] + d[1] * dir[1];
                                let z = p[w];
                                lo = lo.min(z);
                                hi = hi.max(z);
                                pts[k] = (s, z);
                            }
                            tris.push(pts);
                        }
                        Some(WallExtra { origin, dir, tris })
                    })
            }
        } else {
            None
        };
        CellWall {
            wall,
            extra,
            lo,
            hi,
        }
    }

    fn full_stretch(&self) -> Option<Vec<Piece>> {
        let base = self.wall.full_stretch()?;
        let Some(extra) = &self.extra else {
            return Some(base);
        };
        let mut spans = extra.spans_of(&base);
        for tri in &extra.tris {
            let s0 = tri[0].0.min(tri[1].0).min(tri[2].0);
            let s1 = tri[0].0.max(tri[1].0).max(tri[2].0);
            if s1 - s0 > JOIN {
                spans.push((s0, s1));
            }
        }
        Some(extra.pieces(spans))
    }

    fn cross(&self, height: f64) -> Option<Vec<Piece>> {
        let Some(extra) = &self.extra else {
            return self.wall.cross(height);
        };
        let mut spans = if self.wall.lo < height && height < self.wall.hi {
            extra.spans_of(&self.wall.cross(height)?)
        } else {
            Vec::new()
        };
        for tri in &extra.tris {
            let mut hits = Vec::with_capacity(2);
            for k in 0..3 {
                let (a, b) = (tri[k], tri[(k + 1) % 3]);
                if (a.1 <= height) != (b.1 <= height) {
                    hits.push(a.0 + (height - a.1) / (b.1 - a.1) * (b.0 - a.0));
                }
            }
            if hits.len() == 2 {
                let (s0, s1) = (hits[0].min(hits[1]), hits[0].max(hits[1]));
                if s1 - s0 > JOIN {
                    spans.push((s0, s1));
                }
            }
        }
        Some(extra.pieces(spans))
    }
}

impl WallExtra {
    fn spans_of(&self, pieces: &[Piece]) -> Vec<(f64, f64)> {
        let project =
            |p: P2| (p[0] - self.origin[0]) * self.dir[0] + (p[1] - self.origin[1]) * self.dir[1];
        pieces
            .iter()
            .filter_map(|p| {
                let (a, b) = (project(p.start), project(p.end));
                (b - a > JOIN).then_some((a, b))
            })
            .collect()
    }

    fn pieces(&self, mut spans: Vec<(f64, f64)>) -> Vec<Piece> {
        spans.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut merged: Vec<(f64, f64)> = Vec::new();
        for (a, b) in spans {
            if let Some(last) = merged.last_mut()
                && a <= last.1 + JOIN
            {
                last.1 = last.1.max(b);
            } else {
                merged.push((a, b));
            }
        }
        let place = |s: f64| {
            [
                self.origin[0] + s * self.dir[0],
                self.origin[1] + s * self.dir[1],
            ]
        };
        merged
            .into_iter()
            .filter(|(a, b)| b - a > JOIN)
            .map(|(a, b)| Piece::line(place(a), place(b)))
            .collect()
    }
}

/// Faces unrolled along an axis, once each.
type Walls = BTreeMap<(usize, usize), Option<Rc<CellWall>>>;

struct Cells<'a, 'b> {
    solid: &'a Solid,
    checker: &'a Checker<'b>,
    sides: Vec<Side>,
    /// Holes are drilled after, so their room counts as material.
    holes: Vec<Holes>,
    /// Corners that flats took off, which are cut off after, too.
    corners: &'a [Corner],
    /// The faces of the holes, and those flats.
    gone: BTreeSet<usize>,
    walls: RefCell<Walls>,
}

/// The part as extrudes along two or three axes, with its holes drilled if that will do.
pub(crate) fn plan(
    found: &Recognised,
    solid: &Solid,
    checker: &Checker,
) -> Result<(Block, usize), String> {
    if solid.part.solids.len() != 1 {
        return Err("it isn't one solid".into());
    }
    solid.checkable()?;
    let mut faces = BTreeSet::new();
    let mut holes = Vec::new();
    for h in &whole_holes(found, solid, false) {
        if h.faces.iter().any(|f| faces.contains(f)) {
            continue;
        }
        if let Some(d) = drilled(h, solid) {
            faces.extend(h.faces.iter().copied());
            holes.push(d);
        }
    }
    claim_steps(solid, &mut faces);
    let mut corners: Vec<Corner> = Vec::new();
    let mut corner_gone: BTreeSet<usize> = BTreeSet::new();
    for f in 0..solid.part.faces.len() {
        let Some(c) = Corner::of(solid, checker, f) else {
            continue;
        };
        if c.gone.iter().any(|g| corner_gone.contains(g))
            || c.more.iter().any(|(m, _)| corner_gone.contains(m))
            || corners
                .iter()
                .any(|prev| prev.more.iter().any(|(m, _)| c.gone.contains(m)))
        {
            continue;
        }
        corner_gone.extend(c.gone.iter().copied());
        corners.push(c);
    }
    let mut last = Err("no holes".into());
    if !holes.is_empty() {
        last = with_holes(solid, checker, &holes, faces, &corners);
        if let Err(ref e) = last {
            crate::note_why("cells(holes)", e);
        }
    }
    last.or_else(|_| with_holes(solid, checker, &[], BTreeSet::new(), &corners))
}

fn with_holes(
    solid: &Solid,
    checker: &Checker,
    holes: &[Holes],
    mut gone: BTreeSet<usize>,
    corners: &[Corner],
) -> Result<(Block, usize), String> {
    gone.extend(corners.iter().flat_map(|c| c.gone.iter().copied()));
    let cells = Cells::new(solid, checker, holes, corners, gone);
    if cells.has_sliver() {
        return Err("a step or a gap in it is too small to keep".into());
    }
    let mut block = Block::empty(solid);
    block.flush = true;
    let mut made = cells.split()?;
    even_out([&mut made.solids, &mut made.cuts, &mut made.late]);
    // Each cut stays in a cell of its own, so it only meets what is drawn there.
    block.solids = together(made.solids);
    // All that run one way are drawn before the next, so that few only touch what is there.
    let mut order: Vec<usize> = Vec::new();
    for p in &block.solids {
        if !order.contains(&p.axis.index()) {
            order.push(p.axis.index());
        }
    }
    let place = |p: &Prism| order.iter().position(|i| *i == p.axis.index());
    block.solids.sort_by_key(place);
    block.cuts = together(made.cuts);
    block.cuts.extend(together(made.late));
    if block.solids.len() + block.cuts.len() > MOST {
        return Err("it comes to too many pieces".into());
    }
    let mut holes = holes.to_vec();
    for h in &mut holes {
        settle(h, &block);
    }
    block.holes = collect_holes(holes);
    for c in corners {
        match &c.cut {
            corners::Cut::Skew(s) => block.skews.push(s.clone()),
            corners::Cut::Loft { cut, .. } => block.tapered.push(cut.clone()),
        }
    }
    let (block, points) = checker.finish(block)?;
    if !checker.skews_are_clear(&block, &block.skews)
        || corners.iter().any(|c| match &c.cut {
            corners::Cut::Loft { cut, probe } => !checker.loft_is_clear(&block, cut, probe),
            corners::Cut::Skew(_) => false,
        })
    {
        return Err("a slope isn't clear of what stands beside it".into());
    }
    Ok((block, points))
}

impl<'a, 'b> Cells<'a, 'b> {
    fn new(
        solid: &'a Solid,
        checker: &'a Checker<'b>,
        holes: &[Holes],
        corners: &'a [Corner],
        gone: BTreeSet<usize>,
    ) -> Self {
        let sides = (0..solid.part.faces.len())
            .filter(|f| !gone.contains(f))
            .map(|face| {
                let b = solid.part.face_bounds(face);
                let mut side = Side {
                    face,
                    stance: AXES.map(|a| solid.stance(face, a)),
                    lo: b.min,
                    hi: b.max,
                    triangles: solid.meshes[face].as_ref().map_or_else(Vec::new, |m| {
                        let corners = |t: &[usize; 3]| t.map(|i| m.points[i]);
                        m.triangles.iter().map(corners).collect()
                    }),
                };
                // It goes on over a corner that was cut off it.
                let more = corners.iter().flat_map(|c| &c.more);
                for (_, triangles) in more.filter(|m| m.0 == face) {
                    for p in triangles.iter().flatten() {
                        for (i, v) in p.iter().enumerate() {
                            side.lo[i] = side.lo[i].min(*v);
                            side.hi[i] = side.hi[i].max(*v);
                        }
                    }
                    side.triangles.extend(triangles);
                }
                side
            })
            .collect();
        let whole = |h: &Holes| Holes {
            depth: h.depth.map(f64::abs),
            ..h.clone()
        };
        Cells {
            solid,
            checker,
            sides,
            holes: holes.iter().map(whole).collect(),
            corners,
            gone,
            walls: RefCell::default(),
        }
    }

    /// Whether a face is so thin, as the side of a tiny step is, or two that face each other are
    /// so close, that no split would come between and what is there would be lost.
    fn has_sliver(&self) -> bool {
        /// Places closer than this are one, but for how they were rounded.
        const SAME: f64 = 1e-8;
        /// Up to here splits are taken for one, and the check can't see what is between them.
        const LOST: f64 = JOIN + SAME;
        let tiny = |t: f64| (SAME..LOST).contains(&t.abs());
        (0..3).any(|i| {
            let mut caps: Vec<(f64, bool, &Side)> = Vec::new();
            for s in &self.sides {
                match s.stance[i] {
                    Stance::Cap { height, up } => caps.push((height, up, s)),
                    _ if tiny(s.hi[i] - s.lo[i]) => return true,
                    _ => {}
                }
            }
            caps.sort_by(|a, b| a.0.total_cmp(&b.0));
            let faces = |a: &Side, b: &Side| {
                let meets = |k: usize| k == i || a.lo[k].max(b.lo[k]) < a.hi[k].min(b.hi[k]) - JOIN;
                (0..3).all(meets)
            };
            caps.iter().enumerate().any(|(n, a)| {
                let near = caps[n + 1..].iter().take_while(|b| b.0 - a.0 < LOST);
                near.into_iter()
                    .any(|b| tiny(b.0 - a.0) && a.1 != b.1 && faces(a.2, b.2))
            })
        })
    }

    /// Every piece of the part, as one prism for each stretch of each cell.
    fn split(&self) -> Result<Made, String> {
        let all = self.sides.iter().enumerate();
        let whole = Cell {
            lo: self.solid.lo,
            hi: self.solid.hi,
            sides: all
                .map(|(i, s)| (i, (0..s.triangles.len()).collect()))
                .collect(),
        };
        let mut todo = vec![whole];
        let mut out = Made::default();
        let mut splits = 0;
        while let Some(cell) = todo.pop() {
            let mut corner = None;
            let mut why_prism: Option<&'static str> = None;
            let mut best: Option<Vec<Prism>> = None;
            for axis in AXES {
                if self.others(&cell, axis) > 0 {
                    continue;
                }
                match self.prisms(&cell, axis) {
                    Ok(made) => {
                        let cost = |p: &[Prism]| -> f64 { p.iter().map(weight).sum() };
                        if best.as_ref().is_none_or(|b| cost(&made) < cost(b) - 1e-9) {
                            best = Some(made);
                        }
                    }
                    Err(Unread::Corner(p)) => corner = corner.or(Some(p)),
                    Err(Unread::No(r)) => why_prism = why_prism.or(Some(r)),
                }
            }
            if let Some(made) = best {
                out.solids.extend(made);
                continue;
            }
            let mut touch = None;
            let mut why_mixed: Option<&'static str> = None;
            if corner.is_none() {
                match self.mixed(&cell, &mut out) {
                    Ok(()) => continue,
                    Err(Unread::Corner(p)) => touch = Some(p),
                    Err(Unread::No(r)) => why_mixed = Some(r),
                }
            }
            splits += 1;
            if splits > SPLITS || out.solids.len() > 4 * MOST {
                return Err("it comes to too many pieces".into());
            }
            let through = |p: V3| (0..3).find(|i| within(&cell, *i, p[*i])).map(|i| (i, p[i]));
            let at = corner
                .and_then(through)
                .or_else(|| self.best_split(&cell))
                .or_else(|| touch.and_then(through));
            let (i, t) = at.ok_or_else(|| {
                if crate::trace_why() {
                    self.cell_why(&cell, corner.is_some(), why_prism, why_mixed)
                } else {
                    "a part of it is no prism".into()
                }
            })?;
            let (low, high) = self.halves(&cell, i, t);
            todo.extend([high, low]);
        }
        Ok(out)
    }

    fn cell_why(
        &self,
        cell: &Cell,
        dup_start: bool,
        why_prism: Option<&'static str>,
        why_mixed: Option<&'static str>,
    ) -> String {
        if dup_start {
            return "duplicate section starts".into();
        }
        if let Some(r) = why_prism {
            return r.into();
        }
        let mut kinds = BTreeSet::new();
        for &(s, _) in &cell.sides {
            let side = &self.sides[s];
            if !side.stance.iter().all(|st| *st == Stance::Other) {
                continue;
            }
            let is_rim = AXES.iter().any(|a| self.solid.rim(side.face, *a).is_some());
            let label = match &self.solid.part.faces[side.face].surface {
                Surface::Plane { .. } => "tilted plane",
                Surface::Cylinder { .. } => "off-axis cylinder",
                Surface::Cone { .. } if is_rim => "rim cone",
                Surface::Cone { .. } => "cone",
                Surface::Torus { .. } if is_rim => "rim torus",
                Surface::Torus { .. } => "torus",
                Surface::Sphere { .. } => "sphere",
                Surface::Freeform { .. } => "freeform",
                _ => "other",
            };
            kinds.insert(label);
        }
        if !kinds.is_empty() {
            return format!(
                "blocked by {}",
                kinds.into_iter().collect::<Vec<_>>().join("+")
            );
        }
        format!("mixed cell: {}", why_mixed.unwrap_or("unreadable"))
    }

    /// How many faces in a cell neither run along an axis nor lie square to it.
    fn others(&self, cell: &Cell, axis: Axis) -> usize {
        let other =
            |(s, _): &&(usize, Vec<usize>)| self.sides[*s].stance[axis.index()] == Stance::Other;
        cell.sides.iter().filter(other).count()
    }

    fn halves(&self, cell: &Cell, i: usize, t: f64) -> (Cell, Cell) {
        let (mut mid_hi, mut mid_lo) = (cell.hi, cell.lo);
        (mid_hi[i], mid_lo[i]) = (t, t);
        (
            self.part_of(cell, cell.lo, mid_hi),
            self.part_of(cell, mid_lo, cell.hi),
        )
    }

    fn part_of(&self, cell: &Cell, lo: V3, hi: V3) -> Cell {
        let sides = cell.sides.iter().filter_map(|(s, of)| {
            let side = &self.sides[*s];
            if (0..3).any(|i| side.lo[i] > hi[i] - JOIN || side.hi[i] < lo[i] + JOIN) {
                return None;
            }
            let through = |t: &&usize| passes(&side.triangles[**t], lo, hi);
            let left: Vec<usize> = of.iter().filter(through).copied().collect();
            (!left.is_empty()).then_some((*s, left))
        });
        Cell {
            lo,
            hi,
            sides: sides.collect(),
        }
    }

    /// The plane of a face, or one where a face starts or stops, that leaves the fewest faces
    /// in the way on its two sides, and of those the one that cuts through the fewest.
    fn best_split(&self, cell: &Cell) -> Option<(usize, f64)> {
        let least = |c: &Cell| {
            AXES.map(|a| self.others(c, a))
                .into_iter()
                .min()
                .unwrap_or(0)
        };
        let mut best: Option<((usize, usize), usize, f64)> = None;
        for i in 0..3 {
            let mut at: Vec<f64> = cell
                .sides
                .iter()
                .flat_map(|(s, _)| [self.sides[*s].lo[i], self.sides[*s].hi[i]])
                .filter(|t| within(cell, i, *t))
                .collect();
            at.sort_by(f64::total_cmp);
            at.dedup_by(|a, b| (*a - *b).abs() < JOIN);
            for t in at {
                let (low, high) = self.halves(cell, i, t);
                let left = least(&low) + least(&high);
                let through = (low.sides.len() + high.sides.len()).saturating_sub(cell.sides.len());
                let score = (left, through);
                if best.as_ref().is_none_or(|b| score < b.0) {
                    best = Some((score, i, t));
                }
            }
        }
        best.map(|(_, i, t)| (i, t))
    }

    /// What a cell holds whose faces run along two or three axes and none lies square to its
    /// own, such as the corner where two chamfers meet. Each axis has the prism that its faces
    /// bound, and the part is where they overlap, or all that is in any of them, or a mix.
    fn mixed(&self, cell: &Cell, out: &mut Made) -> Result<(), Unread> {
        let mut own: [Vec<usize>; 3] = Default::default();
        for (s, _) in &cell.sides {
            let along = |a: &&Axis| self.sides[*s].stance[a.index()] == Stance::Wall;
            let mut ways = AXES.iter().filter(along);
            let (Some(axis), None) = (ways.next(), ways.next()) else {
                return Err(Unread::No("multi-axis wall"));
            };
            own[axis.index()].push(self.sides[*s].face);
        }
        // For each axis, what its faces leave and what they take.
        let mut parts: Vec<[Vec<Prism>; 2]> = Vec::new();
        for axis in AXES {
            let faces = &own[axis.index()];
            if faces.is_empty() {
                continue;
            }
            let (lo, hi) = (flatten(axis, cell.lo), flatten(axis, cell.hi));
            let mut own = Vec::new();
            for f in faces {
                let wall = self.wall(*f, axis).ok_or(Unread::No("unusable wall"))?;
                for p in wall
                    .full_stretch()
                    .ok_or(Unread::No("wall stretch failed"))?
                {
                    clipped(&p, lo, hi, &mut own);
                }
            }
            let mut rest: Vec<Piece> = own.iter().map(|p| p.reversed()).collect();
            let mut left = own.clone();
            for (a, b) in stretches(&own, lo, hi) {
                let line = Piece::line(a, b);
                if on_left(&own, line.at(0.5)).ok_or(Unread::No("no wall for side"))? {
                    left.push(line);
                } else {
                    rest.push(line);
                }
            }
            let (from, to) = (cell.lo[axis.index()], cell.hi[axis.index()]);
            let prisms = |adds: bool, pieces: Vec<Piece>| -> Result<Vec<Prism>, Unread> {
                let found = regions(pieces).map_err(|(at, why)| unread(axis, from, at, why))?;
                let prism = |r: Region| r.prism(adds, axis, from, to);
                Ok(found.into_iter().map(prism).collect())
            };
            parts.push([prisms(true, left)?, prisms(false, rest)?]);
        }
        // Places all through the cell say which mix it is.
        let places: Vec<(V3, bool)> = (1..=200u32)
            .filter_map(|k| {
                let at = |a: f64| (0.5 + f64::from(k) * a).fract();
                let s = [
                    at(0.819_172_513_396_164_4),
                    at(0.671_043_606_703_789_3),
                    at(0.549_700_477_901_970_3),
                ];
                let p = std::array::from_fn(|i| cell.lo[i] + s[i] * (cell.hi[i] - cell.lo[i]));
                Some((p, self.holds(p)?))
            })
            .collect();
        let held: Vec<Vec<bool>> = parts
            .iter()
            .map(|[own, _]| {
                let holds = |p: V3| own.iter().any(|one| one.holds(p));
                places.iter().map(|(p, _)| holds(*p)).collect()
            })
            .collect();
        // Each is drawn, or what it takes is cut from those, or it's drawn after the cuts.
        let corners = |i: usize| -> usize { parts[i][0].iter().map(|p| p.outline.parts()).sum() };
        let n = parts.len();
        let mixes = (0..3usize.pow(n as u32))
            .map(|k| -> Vec<usize> { (0..n).map(|i| k / 3usize.pow(i as u32) % 3).collect() });
        let right = |roles: &Vec<usize>| {
            let with = |role: usize| (0..n).filter(move |i| roles[*i] == role);
            with(0).next().is_some()
                && places.iter().enumerate().all(|(k, (_, inside))| {
                    let drawn = with(0).any(|i| held[i][k]) && with(1).all(|i| held[i][k]);
                    *inside == (drawn || with(2).any(|i| held[i][k]))
                })
        };
        let roles = mixes.filter(right).min_by_key(|roles| {
            let of = |role: usize| (0..n).filter(move |i| roles[*i] == role);
            (
                of(2).count(),
                of(1).count(),
                of(1).map(corners).sum::<usize>(),
            )
        });
        let roles = roles.ok_or(Unread::No("no boolean mix matches"))?;
        for ([left, taken], role) in parts.into_iter().zip(roles) {
            match role {
                0 => out.solids.extend(left),
                1 => out.cuts.extend(taken),
                _ => out.late.extend(left),
            }
        }
        Ok(())
    }

    fn wall(&self, face: usize, axis: Axis) -> Option<Rc<CellWall>> {
        let known = self.walls.borrow().get(&(face, axis.index())).cloned();
        known.unwrap_or_else(|| {
            let extended = self
                .corners
                .iter()
                .any(|c| c.more.iter().any(|(m, _)| *m == face));
            let stock = if extended {
                Stock::Squared
            } else {
                Stock::Profile
            };
            let wall = self
                .solid
                .unroll(face, axis, &self.gone, stock)
                .map(|w| Rc::new(CellWall::new(w, self.solid, face, axis, self.corners)));
            self.walls
                .borrow_mut()
                .insert((face, axis.index()), wall.clone());
            wall
        })
    }

    /// Whether the part has material at a point before its holes are drilled and its corners cut.
    fn holds(&self, p: V3) -> Option<bool> {
        if self.holes.iter().any(|h| h.empties(sub(p, h.at[0])))
            || self.corners.iter().any(|c| c.holds(p))
        {
            return Some(true);
        }
        self.checker.at(p)
    }

    /// What a cell holds, whose faces all run along an axis or lie square to it.
    fn prisms(&self, cell: &Cell, axis: Axis) -> Result<Vec<Prism>, Unread> {
        let i = axis.index();
        let mut levels = vec![cell.lo[i], cell.hi[i]];
        for (s, _) in &cell.sides {
            if let Stance::Cap { height, .. } = self.sides[*s].stance[i]
                && within(cell, i, height)
            {
                levels.push(height);
            }
        }
        levels.sort_by(f64::total_cmp);
        levels.dedup_by(|a, b| (*a - *b).abs() < JOIN);
        let mut out: Vec<Prism> = Vec::new();
        for band in levels.windows(2) {
            for r in self.regions(cell, axis, f64::midpoint(band[0], band[1]))? {
                let made = r.prism(true, axis, band[0], band[1]);
                match out.iter_mut().find(|p| carries_on(p, &made)) {
                    Some(p) => p.hi = made.hi,
                    None => out.push(made),
                }
            }
        }
        Ok(out)
    }

    /// The part's section across an axis in a cell. The cell's own sides close it.
    fn regions(&self, cell: &Cell, axis: Axis, height: f64) -> Result<Vec<Region>, Unread> {
        let (lo, hi) = (flatten(axis, cell.lo), flatten(axis, cell.hi));
        let mut pieces: Vec<Piece> = Vec::new();
        for (s, _) in &cell.sides {
            let side = &self.sides[*s];
            if side.stance[axis.index()] != Stance::Wall {
                continue;
            }
            let wall = self
                .wall(side.face, axis)
                .ok_or(Unread::No("unusable wall"))?;
            if wall.lo < height && height < wall.hi {
                for p in wall.cross(height).ok_or(Unread::No("wall cross failed"))? {
                    clipped(&p, lo, hi, &mut pieces);
                }
            }
        }
        for (a, b) in stretches(&pieces, lo, hi) {
            let long = dist(a, b);
            let go: P2 = [(b[0] - a[0]) / long, (b[1] - a[1]) / long];
            // As close to the side as there is an answer, as a round face may touch it there.
            let near = [5e-6, 5e-5, 5e-4].into_iter();
            let mut places = near.flat_map(|deep| [0.5, 0.3, 0.7].map(|k| (k * long, deep)));
            let material = places.find_map(|(s, deep)| {
                let q = [
                    a[0] + go[0] * s - go[1] * deep,
                    a[1] + go[1] * s + go[0] * deep,
                ];
                self.holds(lift(axis, q, height))
            });
            if material.ok_or(Unread::No("classifier unsure"))? {
                pieces.push(Piece::line(a, b));
            }
        }
        if pieces.is_empty() {
            return Ok(Vec::new());
        }
        regions(pieces).map_err(|(at, why)| unread(axis, cell.lo[axis.index()], at, why))
    }
}

/// How far from a side of its cell a piece that ends there may be.
const ON: f64 = 1e-5;

/// The sides of a rectangle, from one place where a piece ends on them to the next.
fn stretches(pieces: &[Piece], lo: P2, hi: P2) -> Vec<(P2, P2)> {
    let corners = [lo, [hi[0], lo[1]], hi, [lo[0], hi[1]]];
    let mut out = Vec::new();
    for k in 0..4 {
        let (a, b) = (corners[k], corners[(k + 1) % 4]);
        let long = dist(a, b);
        let go: P2 = [(b[0] - a[0]) / long, (b[1] - a[1]) / long];
        let place = |s: f64| [a[0] + go[0] * s, a[1] + go[1] * s];
        let mut stops = vec![0., long];
        for p in pieces.iter().flat_map(|p| [p.start, p.end]) {
            let d = [p[0] - a[0], p[1] - a[1]];
            if (d[1] * go[0] - d[0] * go[1]).abs() < ON {
                stops.push((d[0] * go[0] + d[1] * go[1]).clamp(0., long));
            }
        }
        stops.sort_by(f64::total_cmp);
        stops.dedup_by(|a, b| (*a - *b).abs() < JOIN);
        out.extend(stops.windows(2).map(|w| (place(w[0]), place(w[1]))));
    }
    out
}

/// Whether a place is on the left of the piece that is nearest to it.
fn on_left(pieces: &[Piece], q: P2) -> Option<bool> {
    let near = pieces
        .iter()
        .min_by(|a, b| a.distance(q).0.total_cmp(&b.distance(q).0))?;
    if let (Some(b), Some(r)) = (near.bow, near.radius()) {
        return Some((dist(q, b.centre) < r) == b.ccw);
    }
    let go = near.heading(false);
    let d = [q[0] - near.start[0], q[1] - near.start[1]];
    Some(go[0] * d[1] - go[1] * d[0] > 0.)
}

/// The same place, in space, at the end of the cell, so that no split goes across the axis.
fn unread(axis: Axis, end: f64, at: Option<P2>, why: &'static str) -> Unread {
    at.map_or(Unread::No(why), |p| Unread::Corner(lift(axis, p, end)))
}

/// The outlines that pieces make, with the voids in them, or a place where two parts of them meet.
fn regions(pieces: Vec<Piece>) -> Result<Vec<Region>, (Option<P2>, &'static str)> {
    for (i, p) in pieces.iter().enumerate() {
        let again = |q: &Piece| crate::flat::near(p.start, q.start);
        if pieces[..i].iter().any(again) {
            return Err((Some(p.start), "duplicate section starts"));
        }
    }
    let loops = Loop::chain_tight(pieces).ok_or((None, "section won't chain"))?;
    let (outer, inner): (Vec<&Loop>, Vec<&Loop>) = loops.iter().partition(|l| l.area() > 0.);
    let mut out: Vec<Region> = outer
        .into_iter()
        .map(|l| Region {
            outline: l.clone(),
            voids: Vec::new(),
        })
        .collect();
    for v in inner {
        // The smallest outline round it is the one that it's in.
        let round = out
            .iter_mut()
            .filter(|r| r.outline.contains(v.pieces[0].at(0.5)))
            .min_by(|a, b| a.outline.area().total_cmp(&b.outline.area()));
        round.ok_or((None, "orphan void"))?.voids.push(v.clone());
    }
    let pinched = |r: &Region| {
        r.outline.crosses_itself()
            || r.voids
                .iter()
                .enumerate()
                .any(|(i, v)| v.touches(&r.outline) || r.voids[..i].iter().any(|w| v.touches(w)))
    };
    if out.iter().any(pinched) {
        return Err((None, "pinched section"));
    }
    Ok(out)
}

/// Whether a height is well inside a cell.
fn within(cell: &Cell, i: usize, t: f64) -> bool {
    t > cell.lo[i] + 2. * JOIN && t < cell.hi[i] - 2. * JOIN
}

fn weight(p: &Prism) -> f64 {
    let lines = if p.named.is_some() {
        0
    } else {
        p.outline.parts()
    };
    let voids: usize = p.voids.iter().map(Loop::parts).sum();
    1. + 0.1 * (lines + voids) as f64
}

/// Moves every flat side square to an axis, by less than half of `JOIN`, to a place that its size and
/// middle can both be written for, and those that lie closer together than that to the same one.
fn even_out(all: [&mut Vec<Prism>; 3]) {
    /// The last places that are written, and that a size in millimetres is likely to have.
    const FINE: f64 = 2e-10;
    const PLAIN: f64 = 2e-6;
    let level = |p: &Piece| -> Vec<usize> {
        let d = [p.end[0] - p.start[0], p.end[1] - p.start[1]];
        let level = |k: &usize| p.bow.is_none() && d[*k].abs() < 1e-9;
        (0..2).filter(level).collect()
    };
    let mut levels: [Vec<f64>; 3] = Default::default();
    for p in all.iter().flat_map(|a| a.iter()) {
        levels[p.axis.index()].extend([p.lo, p.hi]);
        for q in std::iter::once(&p.outline)
            .chain(&p.voids)
            .flat_map(|l| &l.pieces)
        {
            for k in level(q) {
                levels[across(p.axis)[k]].push(q.start[k]);
            }
        }
    }
    for l in &mut levels {
        l.sort_by(f64::total_cmp);
        l.dedup_by(|a, b| *a - *b < JOIN / 2.);
    }
    let even = |i: usize, t: f64| {
        let k = levels[i].partition_point(|l| *l <= t).max(1) - 1;
        let to = |grid: f64| (levels[i][k] / grid).round() * grid;
        let plain = to(PLAIN);
        let near = (plain - levels[i][k]).abs() < 10. * FINE;
        if near { plain } else { to(FINE) }
    };
    for p in all.into_iter().flatten() {
        let i = p.axis.index();
        (p.lo, p.hi) = (even(i, p.lo), even(i, p.hi));
        let uv = across(p.axis);
        for l in std::iter::once(&mut p.outline).chain(&mut p.voids) {
            let was = l.pieces.clone();
            let n = was.len();
            for j in 0..n {
                let before = &was[(j + n - 1) % n];
                let mut at = was[j].start;
                let (own, other) = (level(&was[j]), level(before));
                for (flat, ks) in [(before, &other), (&was[j], &own)] {
                    for k in ks {
                        at[*k] = even(uv[*k], flat.start[*k]);
                    }
                }
                // The end of a slope or an arc stays on it.
                match (&own[..], &other[..]) {
                    ([k], []) => at = slid(before, was[j].start, *k, at[*k]),
                    ([], [k]) => at = slid(&was[j], was[j].start, *k, at[*k]),
                    _ => {}
                }
                l.pieces[j].start = at;
                l.pieces[(j + n - 1) % n].end = at;
            }
        }
        p.named = p.outline.named();
    }
}

/// The place on a slope or an arc nearest to one of its ends, where one coordinate is another.
fn slid(on: &Piece, from: P2, k: usize, to: f64) -> P2 {
    let mut out = from;
    out[k] = to;
    let o = 1 - k;
    let moved = match on.bow {
        None => {
            let d = [on.end[0] - on.start[0], on.end[1] - on.start[1]];
            from[o] + (to - from[k]) * d[o] / d[k]
        }
        Some(b) => {
            let r = crate::flat::dist(from, b.centre);
            let side = r * r - (to - b.centre[k]).powi(2);
            b.centre[o] + side.max(0.).sqrt().copysign(from[o] - b.centre[o])
        }
    };
    // Where it runs almost along that side there's no such place near by.
    if (moved - from[o]).abs() <= 10. * (to - from[k]).abs() {
        out[o] = moved;
    }
    out
}

/// Whether one prism starts where another stops, with the same outline.
fn carries_on(p: &Prism, next: &Prism) -> bool {
    p.axis == next.axis
        && (p.hi - next.lo).abs() < JOIN
        && p.same(&Prism {
            lo: p.lo,
            hi: p.hi,
            ..next.clone()
        })
}

/// Prisms that carry on from each other, end to end or side by side, as one each.
fn together(mut all: Vec<Prism>) -> Vec<Prism> {
    let bulk = |p: &Prism| {
        let voids: f64 = p.voids.iter().map(Loop::area).sum();
        (p.outline.area() + voids) * (p.hi - p.lo)
    };
    loop {
        // The largest first, so that the main body is whole.
        all.sort_by(|a, b| bulk(b).total_cmp(&bulk(a)));
        let pair = (0..all.len()).find_map(|i| {
            (i + 1..all.len()).find_map(|j| both(&all[i], &all[j]).map(|made| (i, j, made)))
        });
        let Some((i, j, made)) = pair else {
            return all;
        };
        all.remove(j);
        all[i] = made;
    }
}

fn both(p: &Prism, q: &Prism) -> Option<Prism> {
    if carries_on(p, q) {
        return Some(Prism {
            hi: q.hi,
            ..p.clone()
        });
    }
    if carries_on(q, p) {
        return Some(Prism {
            lo: q.lo,
            ..p.clone()
        });
    }
    if p.axis != q.axis || (p.lo - q.lo).abs() > JOIN || (p.hi - q.hi).abs() > JOIN {
        return None;
    }
    // Beside each other, they run opposite ways along the line between them.
    let pieces = |p: &Prism| -> Vec<Piece> {
        let loops = std::iter::once(&p.outline).chain(&p.voids);
        loops.flat_map(|l| l.pieces.iter().copied()).collect()
    };
    let (mut own, mut other) = (pieces(p), pieces(q));
    if !cancel(&mut own, &mut other) {
        return None;
    }
    own.extend(other);
    let mut made = regions(own).ok()?;
    let (Some(r), true) = (made.pop(), made.is_empty()) else {
        return None;
    };
    Some(Prism {
        named: r.outline.named(),
        outline: r.outline,
        voids: r.voids,
        ..p.clone()
    })
}

/// Takes out what two sets of lines share where they run opposite ways, and says whether there
/// was any.
fn cancel(own: &mut Vec<Piece>, other: &mut Vec<Piece>) -> bool {
    let mut any = false;
    let mut i = 0;
    'own: while i < own.len() {
        for j in 0..other.len() {
            let (a, b) = (own[i], other[j]);
            if a.bow.is_some() || b.bow.is_some() || a.curve != 0 || b.curve != 0 {
                continue;
            }
            let long = a.length();
            let go = a.heading(false);
            let on = |p: P2| {
                let d = [p[0] - a.start[0], p[1] - a.start[1]];
                (d[0] * go[0] + d[1] * go[1], d[1] * go[0] - d[0] * go[1])
            };
            let ((from, off), (to, off2)) = (on(b.end), on(b.start));
            let (lo, hi) = (from.max(0.), to.min(long));
            if off.abs() > JOIN || off2.abs() > JOIN || hi - lo < JOIN {
                continue;
            }
            any = true;
            own.swap_remove(i);
            other.swap_remove(j);
            // Each keeps what is beyond the stretch that they share.
            let left = |to: &mut Vec<Piece>, p: P2, q: P2| {
                if dist(p, q) > JOIN {
                    to.push(Piece::line(p, q));
                }
            };
            let first = if from > 0. { b.end } else { a.start };
            let last = if to < long { b.start } else { a.end };
            left(own, a.start, first);
            left(own, last, a.end);
            left(other, b.start, last);
            left(other, first, b.end);
            continue 'own;
        }
        i += 1;
    }
    any
}

/// The parts of a line or arc that lie inside a rectangle, and not along its sides.
fn clipped(p: &Piece, lo: P2, hi: P2, out: &mut Vec<Piece>) {
    let whole = p.bow.is_some() && crate::flat::near(p.start, p.end);
    let mut cuts: Vec<f64> = Vec::new();
    let long = p.length();
    if long < 1e-9 {
        return;
    }
    if let (Some(b), Some(r)) = (p.bow, p.radius()) {
        let from = (p.start[1] - b.centre[1]).atan2(p.start[0] - b.centre[0]);
        let sweep = p.sweep();
        let mut add = |angle: f64| {
            let turn = (angle - from) * sweep.signum();
            let share = turn.rem_euclid(std::f64::consts::TAU) / sweep.abs();
            if share * long > JOIN && (whole || (1. - share) * long > JOIN) && share < 1. {
                cuts.push(share);
            } else if whole {
                cuts.push(0.);
            }
        };
        for i in 0..2 {
            for t in [lo[i], hi[i]] {
                let d = (t - b.centre[i]) / r;
                let grazes = (d.abs() - 1.).abs() * r < JOIN;
                if d.abs() > 1. && !grazes {
                    continue;
                }
                let a = d.clamp(-1., 1.).acos();
                // Just inside a side, it's taken to touch it once.
                let a = if grazes && d > 0. {
                    0.
                } else if grazes {
                    std::f64::consts::PI
                } else {
                    a
                };
                let turn = if i == 0 {
                    0.
                } else {
                    std::f64::consts::FRAC_PI_2
                };
                add(turn + a);
                if !grazes {
                    add(turn - a);
                }
            }
        }
    } else {
        for i in 0..2 {
            let d = p.end[i] - p.start[i];
            for t in [lo[i], hi[i]] {
                let share = (t - p.start[i]) / d;
                if d.abs() > 1e-9 && share * long > JOIN && (1. - share) * long > JOIN {
                    cuts.push(share);
                }
            }
        }
    }
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|a, b| (*a - *b).abs() * long < JOIN);
    let ends: Vec<(f64, f64)> = if whole {
        match cuts[..] {
            [] => vec![(0., 1.)],
            [first, ..] => {
                let next = cuts[1..].iter().copied().chain([first + 1.]);
                cuts.iter().copied().zip(next).collect()
            }
        }
    } else {
        let next = cuts.iter().copied().chain([1.]);
        std::iter::once(0.)
            .chain(cuts.iter().copied())
            .zip(next)
            .collect()
    };
    let inside = |q: P2, by: f64| (0..2).all(|i| q[i] > lo[i] + by && q[i] < hi[i] - by);
    for (a, b) in ends {
        let at = |k: f64| p.at(a + (b - a) * k);
        let shares = [0.5, 0.25, 0.75, 0.1, 0.9];
        if !shares.iter().any(|k| inside(at(*k), 0.5 * JOIN))
            || !shares.iter().all(|k| inside(at(*k), -JOIN))
        {
            continue;
        }
        // A whole circle stays one.
        let same = whole && b - a > 1. - 1e-12;
        let start = if a == 0. { p.start } else { p.at(a) };
        let end = if same {
            start
        } else if (b - 1.).abs() < 1e-12 {
            p.end
        } else {
            p.at(b)
        };
        out.push(Piece { start, end, ..*p });
    }
}

/// Whether a triangle passes through the inside of a box, by the planes that may keep them apart.
fn passes(t: &[V3; 3], lo: V3, hi: V3) -> bool {
    let middle = scale(add(lo, hi), 0.5);
    let half: V3 = std::array::from_fn(|i| (hi[i] - lo[i]) / 2. - JOIN);
    if half.iter().any(|h| *h <= 0.) {
        return false;
    }
    let t = t.map(|p| sub(p, middle));
    let apart = |n: V3| {
        let at = t.map(|p| dot(p, n));
        let r: f64 = (0..3).map(|i| half[i] * n[i].abs()).sum();
        at.iter().all(|v| *v >= r) || at.iter().all(|v| *v <= -r)
    };
    let sides = [sub(t[1], t[0]), sub(t[2], t[1]), sub(t[0], t[2])];
    let units = AXES.map(direction);
    let normal = cross(sides[0], sides[1]);
    !units.iter().any(|n| apart(*n))
        && !(norm(normal) > 1e-15 && apart(normal))
        && !sides.iter().any(|s| {
            units.iter().any(|u| {
                let n = cross(*u, *s);
                norm(n) > 1e-12 && apart(n)
            })
        })
}
