//! Channels that cross a part, and walls that slope.

use super::*;

/// Flat faces that look like chamfers but go on past the edge that one would treat, over
/// whatever stands beside it. Such a face was cut across the part.
pub(super) fn slopes(solid: &Solid, axis: Axis, rims: &BTreeMap<usize, Rim>) -> Vec<usize> {
    let i = axis.index();
    let flat = |f: usize| matches!(solid.part.faces[f].surface, Surface::Plane { .. });
    let lone = |f: usize| solid.neighbours(f).iter().all(|n| !rims.contains_key(n));
    let level = |f: usize, height: f64| -> f64 {
        let edges = solid.part.faces[f].loops.iter().flat_map(|l| &l.edges);
        edges
            .map(|(e, _)| &solid.part.edges[*e])
            .filter(|e| {
                [e.start, e.end]
                    .iter()
                    .all(|p| (p[i] - height).abs() < JOIN)
            })
            .map(|e| norm(sub(e.end, e.start)))
            .sum()
    };
    // A planar chamfer on a straight wall never slices obliquely across an adjacent curved
    // continuation wall on the same side of the cap (as opposed to a boss protruding past it).
    let cuts_curved_wall = |f: usize, r: &Rim| {
        let wall_neighbours = solid.neighbours(r.wall);
        solid.neighbours(f).into_iter().any(|n| {
            if n == r.wall
                || solid.stance(n, axis) != Stance::Wall
                || matches!(solid.part.faces[n].surface, Surface::Plane { .. })
                || !wall_neighbours.contains(&n)
            {
                return false;
            }
            let (n_lo, n_hi) = solid.span(n, axis);
            let same_side = if r.up {
                n_hi <= r.height + JOIN
            } else {
                n_lo >= r.height - JOIN
            };
            same_side
                && solid.part.shared_edges(f, n).iter().any(|e| {
                    let e = &solid.part.edges[*e];
                    let (lo_e, hi_e) = std::iter::once(e.start[i])
                        .chain(std::iter::once(e.end[i]))
                        .chain(e.samples.iter().map(|p| p[i]))
                        .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), v| {
                            (a.min(v), b.max(v))
                        });
                    hi_e - lo_e > JOIN
                })
        })
    };
    rims.iter()
        .filter(|(f, r)| {
            let foot = if r.up {
                r.height - r.along
            } else {
                r.height + r.along
            };
            r.convex
                && !r.round
                && flat(**f)
                && ((lone(**f) && level(**f, r.height) > level(**f, foot) + JOIN)
                    || cuts_curved_wall(**f, r))
        })
        .map(|(f, _)| *f)
        .collect()
}

/// The way that a round along a straight edge runs, if that's along an axis.
fn runs_along(solid: &Solid, face: usize) -> Option<Axis> {
    [Axis::X, Axis::Y, Axis::Z].into_iter().find(|a| {
        matches!(solid.part.faces[face].surface, Surface::Cylinder { .. })
            && solid.stance(face, *a) == Stance::Wall
    })
}

/// The faces of each channel with rounded corners that crosses one end of the part: its
/// rounds, its floor, and what is left of its sides. Channels that cross share a floor.
pub(super) fn channels(
    solid: &Solid,
    main: Axis,
    up: bool,
    rims: &BTreeMap<usize, Rim>,
    own: &BTreeSet<usize>,
) -> Vec<BTreeSet<usize>> {
    let mut by_way: BTreeMap<(usize, i64), BTreeSet<usize>> = BTreeMap::new();
    for (f, r) in rims {
        if r.up != up || r.convex || !r.round {
            continue;
        }
        let Some(way) = runs_along(solid, *f) else {
            continue;
        };
        #[allow(clippy::cast_possible_truncation)]
        let level = (r.height / JOIN).round() as i64;
        let group = by_way.entry((way.index(), level)).or_default();
        group.insert(*f);
        for n in solid.neighbours(*f).intersection(own) {
            let part = match solid.stance(*n, main) {
                Stance::Cap { height, .. } => (height - r.height).abs() < JOIN,
                // A wall that goes on past the round is also the part's own side there.
                _ => {
                    let (lo, hi) = solid.span(*n, main);
                    let foot = if up {
                        r.height + r.along
                    } else {
                        r.height - r.along
                    };
                    solid.stance(*n, way) == Stance::Wall
                        && *n == r.wall
                        && ((if up { lo } else { hi }) - foot).abs() < JOIN
                }
            };
            if part {
                group.insert(*n);
            }
        }
    }
    by_way.into_values().collect()
}

/// Channels at one level as cuts along them, each between the rounds in its two corners.
pub(super) fn channel(
    solid: &Solid,
    main: Axis,
    up: bool,
    group: &BTreeSet<usize>,
    around: (V3, V3),
) -> Result<Vec<Prism>, String> {
    struct Corner {
        /// Where the channel's side is, and whether that's its low side.
        side: f64,
        low: bool,
        radius: f64,
        floor: f64,
    }
    let way = group
        .iter()
        .find_map(|f| runs_along(solid, *f))
        .ok_or("a channel has no direction")?;
    let i = main.index();
    let c = 3 - i - way.index();
    let mut corners: Vec<Corner> = Vec::new();
    for f in group {
        let Surface::Cylinder { frame, radius } = &solid.part.faces[*f].surface else {
            continue;
        };
        let (_, out) = solid.outward(*f).ok_or("a round couldn't be read")?;
        // The way out of a corner is away from its side and its floor.
        let low = out[c] > 0.;
        let side = tidy(frame.origin[c] + if low { -radius } else { *radius });
        let floor = tidy(frame.origin[i] + if up { -radius } else { *radius });
        let same = |o: &Corner| {
            o.low == low && (o.side - side).abs() < JOIN && (o.radius - radius).abs() < JOIN
        };
        if !corners.iter().any(same) {
            corners.push(Corner {
                side,
                low,
                radius: tidy(*radius),
                floor,
            });
        }
    }
    corners.sort_by(|a, b| a.side.total_cmp(&b.side));
    let [u, _] = across(way);
    let at = |across: f64, height: f64| -> P2 {
        if u == c {
            [across, height]
        } else {
            [height, across]
        }
    };
    let mouth = if up {
        around.1[i] + 1.
    } else {
        around.0[i] - 1.
    };
    let down = if up { 1. } else { -1. };
    let mut out = Vec::new();
    let mut k = 0;
    while k < corners.len() {
        let first = &corners[k];
        // Without a round on its other side, it's a step that goes on past the part.
        let (left, right) = match corners.get(k + 1) {
            Some(next) if first.low && !next.low => (Some(first), Some(next)),
            _ if first.low => (Some(first), None),
            _ => (None, Some(first)),
        };
        k += usize::from(left.is_some()) + usize::from(right.is_some());
        let floor = first.floor;
        let mut points = Vec::new();
        for (corner, open, inward) in [(left, around.0[c] - 1., 1.), (right, around.1[c] + 1., -1.)]
        {
            let mut two = match corner {
                Some(q) => vec![
                    (at(q.side, mouth), None),
                    (
                        at(q.side, floor + down * q.radius),
                        Some(at(q.side + inward * q.radius, floor + down * q.radius)),
                    ),
                    (at(q.side + inward * q.radius, floor), None),
                ],
                None => vec![(at(open, mouth), None), (at(open, floor), None)],
            };
            if inward < 0. {
                // Round the other way, the arc starts at the floor.
                two.reverse();
                if two.len() == 3 {
                    two[0].1 = two[1].1.take();
                }
            }
            points.extend(two);
        }
        let turn = |a: P2, b: P2, m: P2| {
            (a[0] - m[0]) * (b[1] - m[1]) - (a[1] - m[1]) * (b[0] - m[0]) > 0.
        };
        let pieces: Vec<Piece> = (0..points.len())
            .map(|n| {
                let (start, end) = (points[n].0, points[(n + 1) % points.len()].0);
                let bow = points[n].1.map(|centre| Bow {
                    centre,
                    ccw: turn(start, end, centre),
                });
                Piece {
                    start,
                    end,
                    bow,
                    curve: 0,
                }
            })
            .collect();
        let loops = Loop { pieces };
        let outline = if loops.area() < 0. {
            Loop {
                pieces: loops.pieces.iter().rev().map(|p| p.reversed()).collect(),
            }
        } else {
            loops
        };
        let named = outline.named();
        out.push(Prism {
            adds: false,
            axis: way,
            lo: solid.lo[way.index()],
            hi: solid.hi[way.index()],
            outline,
            voids: Vec::new(),
            named,
        });
    }
    Ok(out)
}
