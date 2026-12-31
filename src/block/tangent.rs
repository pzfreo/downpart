//! Treated edges that run smoothly into others, which a kernel would treat too.

use super::model::past_end;
use super::*;
use crate::flat::near;

/// Whether a cut's low/high ends must stay put because a hole starts from its face.
pub(super) fn cut_pins(block: &Block, cut_index: usize) -> (bool, bool) {
    let target = block.solids.len() + cut_index;
    let mut pin_lo = false;
    let mut pin_hi = false;
    for h in &block.holes {
        match h.mouth {
            Mouth::Floor { of } if of == target => {
                pin_lo = true;
                pin_hi = true;
            }
            Mouth::End { of, up } if of == target => {
                if up {
                    pin_hi = true;
                } else {
                    pin_lo = true;
                }
            }
            _ => {}
        }
    }
    (pin_lo, pin_hi)
}

/// Analytical unit tangent of a line or arc at `p` along its oriented direction.
pub(super) fn piece_tangent(piece: &Piece, p: P2) -> Option<P2> {
    if let Some(b) = piece.bow {
        let rx = p[0] - b.centre[0];
        let ry = p[1] - b.centre[1];
        let l = rx.hypot(ry);
        if l < 1e-12 {
            return None;
        }
        return Some(if b.ccw {
            [-ry / l, rx / l]
        } else {
            [ry / l, -rx / l]
        });
    }
    let dx = piece.end[0] - piece.start[0];
    let dy = piece.end[1] - piece.start[1];
    let l = dx.hypot(dy);
    (l > 1e-12).then_some([dx / l, dy / l])
}

/// Unit vector pointing from a piece's endpoint back into the piece.
pub(super) fn into_piece(p: &Piece, at_end: bool) -> Option<P2> {
    let t = piece_tangent(p, if at_end { p.end } else { p.start })?;
    Some(if at_end { [-t[0], -t[1]] } else { t })
}

/// Shared smooth join point between two pieces, if any.
fn smooth_join_point(p1: &Piece, p2: &Piece) -> Option<P2> {
    for (pt1, end1) in [(p1.start, false), (p1.end, true)] {
        for (pt2, end2) in [(p2.start, false), (p2.end, true)] {
            if !crate::flat::near(pt1, pt2) {
                continue;
            }
            if p1.curve != 0 && p1.curve == p2.curve {
                return Some(pt1);
            }
            if let (Some(t1), Some(t2)) = (into_piece(p1, end1), into_piece(p2, end2))
                && t1[0] * t2[0] + t1[1] * t2[1] < -0.999
            {
                return Some(pt1);
            }
        }
    }
    None
}

/// Whether two pieces meet G1-smoothly at a shared endpoint.
fn pieces_join_smoothly(p1: &Piece, p2: &Piece) -> bool {
    smooth_join_point(p1, p2).is_some()
}

/// Whether outline piece `q` and edge-run piece `p` overlap with matching geometry.
fn piece_covers(q: &Piece, p: &Piece) -> bool {
    let tol = if q.curve != 0 || p.curve != 0 {
        5e-3
    } else {
        JOIN
    };
    if q.bow.is_some() != p.bow.is_some() && q.curve == 0 && p.curve == 0 {
        return false;
    }
    if let (Some(bq), Some(bp)) = (q.bow, p.bow) {
        if !crate::flat::near(bq.centre, bp.centre) {
            return false;
        }
        if let (Some(r1), Some(r2)) = (q.radius(), p.radius())
            && (r1 - r2).abs() >= JOIN
        {
            return false;
        }
    } else {
        // Cheap AABB pre-filter for straight / spline segments.
        let pad = tol + JOIN;
        for k in 0..2 {
            let (qlo, qhi) = (q.start[k].min(q.end[k]), q.start[k].max(q.end[k]));
            let (plo, phi) = (p.start[k].min(p.end[k]), p.start[k].max(p.end[k]));
            if qhi + pad < plo || phi + pad < qlo {
                return false;
            }
        }
    }
    let aligned = |m: P2| {
        let (Some(tq), Some(tp)) = (piece_tangent(q, m), piece_tangent(p, m)) else {
            return false;
        };
        (tq[0] * tp[0] + tq[1] * tp[1]).abs() > 0.99
    };
    let mq = q.at(0.5);
    let (dq, end_q) = p.distance(mq);
    if !end_q && dq < tol && aligned(mq) {
        return true;
    }
    let mp = p.at(0.5);
    let (dp, end_p) = q.distance(mp);
    !end_p && dp < tol && aligned(mp)
}

/// Whether two distinct edge treatments of the same convexity at the same cap meet smoothly
/// (G1 tangent) — either directly or bridged by tangent pieces of a prism outline — in which
/// case Partdown's fillet/chamfer would chain across the join and consume the second edge.
pub(super) fn has_tangent_edge_conflict<'a>(
    edges: &[Edges],
    prisms: impl IntoIterator<Item = &'a Prism>,
) -> bool {
    if edges.len() < 2 {
        return false;
    }
    for (i, e1) in edges.iter().enumerate() {
        for e2 in &edges[i + 1..] {
            if e1.convex != e2.convex {
                continue;
            }
            for r1 in &e1.runs {
                for r2 in &e2.runs {
                    if r1.axis == r2.axis
                        && r1.up == r2.up
                        && (r1.height - r2.height).abs() < JOIN
                        && r1
                            .pieces
                            .iter()
                            .any(|p1| r2.pieces.iter().any(|p2| pieces_join_smoothly(p1, p2)))
                    {
                        return true;
                    }
                }
            }
        }
    }
    // Also check smooth G1 chains on prism outlines at each cap where >= 2 same-convexity
    // edge sizes apply.
    for s in prisms {
        for loop_ref in std::iter::once(&s.outline).chain(&s.voids) {
            let n = loop_ref.pieces.len();
            if n < 2 {
                continue;
            }
            let mut caps: Vec<(bool, bool, f64)> = Vec::new();
            for e in edges {
                for r in &e.runs {
                    if r.axis == s.axis
                        && s.lo - JOIN <= r.height
                        && r.height <= s.hi + JOIN
                        && !caps.iter().any(|(c, u, h)| {
                            *c == e.convex && *u == r.up && (h - r.height).abs() < JOIN
                        })
                    {
                        caps.push((e.convex, r.up, r.height));
                    }
                }
            }
            for (convex, up, height) in caps {
                // Label each prism loop piece with the edge-group index that covers it.
                let mut owner: Vec<Option<usize>> = vec![None; n];
                let mut distinct = BTreeSet::new();
                for (k, q) in loop_ref.pieces.iter().enumerate() {
                    for (ei, e) in edges.iter().enumerate() {
                        if e.convex != convex {
                            continue;
                        }
                        let hit = e.runs.iter().any(|r| {
                            r.axis == s.axis
                                && r.up == up
                                && (r.height - height).abs() < JOIN
                                && r.pieces.iter().any(|p| piece_covers(q, p))
                        });
                        if hit {
                            if owner[k].is_some_and(|prev| prev != ei) {
                                return true;
                            }
                            owner[k] = Some(ei);
                            distinct.insert(ei);
                        }
                    }
                }
                if distinct.len() < 2 {
                    continue;
                }
                // Walk G1-smooth connected components around the closed loop.
                let mut visited = vec![false; n];
                for start in 0..n {
                    if visited[start] {
                        continue;
                    }
                    let mut stack = vec![start];
                    visited[start] = true;
                    let mut seen: Option<usize> = None;
                    while let Some(u) = stack.pop() {
                        if let Some(ei) = owner[u] {
                            if seen.is_some_and(|prev| prev != ei) {
                                return true;
                            }
                            seen = Some(ei);
                        }
                        for v in [(u + n - 1) % n, (u + 1) % n] {
                            if !visited[v]
                                && pieces_join_smoothly(&loop_ref.pieces[u], &loop_ref.pieces[v])
                            {
                                visited[v] = true;
                                stack.push(v);
                            }
                        }
                    }
                }
            }
        }
    }
    false
}

/// Whether an edge is treated after a round that ends at the same corner of the part. The round
/// makes the other two edges of that corner run smoothly into each other, so a kernel would carry
/// the later treatment round the bend and on along the third edge.
pub(super) fn has_rounded_corner_chain<'a>(edges: impl IntoIterator<Item = &'a Edges>) -> bool {
    let ends = |e: &'a Edges| {
        let ends = |r: &'a Run| {
            let lifted = |p: &Piece, at_end: bool| {
                let into = into_piece(p, at_end)?;
                let end = if at_end { p.end } else { p.start };
                let way = lift(r.axis, [-into[0], -into[1]], 0.);
                (!crate::flat::near(p.start, p.end)).then(|| (lift(r.axis, end, r.height), way))
            };
            let both = move |p| [lifted(p, false), lifted(p, true)];
            r.pieces.iter().flat_map(both).flatten()
        };
        e.runs.iter().flat_map(ends)
    };
    let edges: Vec<&Edges> = edges.into_iter().filter(|e| e.convex).collect();
    edges.iter().enumerate().any(|(i, round)| {
        // Each may be read short of the corner by as much as the other takes off there.
        let (short, later) = (round.across.max(round.along) + JOIN, &edges[i + 1..]);
        round.round
            && later.iter().any(|e| {
                let far = e.across.max(e.along) + JOIN;
                ends(round).any(|(p, d)| {
                    ends(e).any(|(q, t)| {
                        let (apart, c) = (sub(p, q), dot(t, d));
                        if c.abs() > 0.999 {
                            return false;
                        }
                        // Where the two run on into each other, if they do.
                        let on = (dot(apart, t) - c * dot(apart, d)) / (1. - c * c);
                        let back = (c * dot(apart, t) - dot(apart, d)) / (1. - c * c);
                        (-JOIN..short).contains(&on)
                            && (-JOIN..far).contains(&back)
                            && norm(sub(add(q, scale(t, on)), add(p, scale(d, back)))) < JOIN
                    })
                })
            })
    })
}

/// Cap plane and convexity for sharp-edge probing.
#[derive(Clone, Copy)]
struct CapProbe {
    axis: Axis,
    up: bool,
    height: f64,
    convex: bool,
}

impl CapProbe {
    /// Whether `(q, t)` on this cap is an exposed sharp edge under `holds`.
    fn is_sharp(
        self,
        q: P2,
        t: P2,
        eps_h: f64,
        eps_n: f64,
        holds: impl Fn(V3) -> Option<bool>,
    ) -> bool {
        let n = [-t[1], t[0]];
        let s_cap = if self.up { -1. } else { 1. };
        let h_behind = self.height + s_cap * eps_h;
        let h_front = self.height - s_cap * eps_h;
        let q_pos = [q[0] + n[0] * eps_n, q[1] + n[1] * eps_n];
        let q_neg = [q[0] - n[0] * eps_n, q[1] - n[1] * eps_n];
        let (Some(b_pos), Some(b_neg), Some(f_pos), Some(f_neg)) = (
            holds(lift(self.axis, q_pos, h_behind)),
            holds(lift(self.axis, q_neg, h_behind)),
            holds(lift(self.axis, q_pos, h_front)),
            holds(lift(self.axis, q_neg, h_front)),
        ) else {
            return false;
        };
        if self.convex {
            (b_pos != b_neg) && !f_pos && !f_neg
        } else {
            b_pos && b_neg && (f_pos != f_neg)
        }
    }

    /// What stands over `(q, t)` or against it, so that no sharp edge is left there.
    fn cover(self, q: P2, t: P2, eps: f64, holds: impl Fn(V3) -> Option<bool>) -> Cover {
        let s_cap = if self.up { -1. } else { 1. };
        let at = |side: f64, s: f64| {
            let q = [q[0] - t[1] * eps * side, q[1] + t[0] * eps * side];
            holds(lift(self.axis, q, self.height + s * s_cap * eps)) == Some(true)
        };
        let (behind, front) = ([at(1., 1.), at(-1., 1.)], [at(1., -1.), at(-1., -1.)]);
        if behind == [true; 2] && front == [true; 2] {
            Cover::Whole
        } else if behind == [true; 2] || behind.contains(&true) && front.contains(&true) {
            Cover::Part
        } else if behind == [false; 2] {
            Cover::Gone
        } else {
            Cover::None
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Cover {
    None,
    Part,
    /// The edge is inside the material.
    Whole,
    /// There is nothing there, so what is left on either side is an edge of its own.
    Gone,
}

/// Each stretch of a straight edge along which nothing in the plan changes, from its start.
fn stretches(block: &Block, r: &Run, p: &Piece, eps: f64) -> Vec<[f64; 2]> {
    let long = p.length();
    if p.bow.is_some() || long < 12. * eps {
        return Vec::new();
    }
    let go = [0, 1].map(|i| (p.end[i] - p.start[i]) / long);
    let from = [p.start[0] - go[1] * eps, p.start[1] + go[0] * eps];
    let line = lines::Line {
        from: lift(r.axis, from, r.height + if r.up { -eps } else { eps }),
        way: lift(r.axis, go, 0.),
        reach: long,
    };
    // Not at its very ends, where another side may lean in.
    let (first, last) = (5. * eps, long - 5. * eps);
    let mut at = vec![first, last];
    lines::marks(block, &line, &mut at);
    at.retain(|t| (first..=last).contains(t));
    at.sort_by(f64::total_cmp);
    let wide = at.windows(2).filter(|w| w[1] - w[0] > eps);
    wide.map(|w| [w[0], w[1]]).collect()
}

/// Whether an outward edge to be treated is covered somewhere along it, or broken by a gap. A
/// kernel's round stops there, and the model's goes on. Where the edge runs on inside the material, stopping is right
/// if the original has material there too.
pub(super) fn has_covered_edge(
    block: &Block,
    edges: &[Edges],
    cut_stage: bool,
    original: impl Fn(V3) -> Option<bool>,
) -> bool {
    const EPS: f64 = 2e-3;
    let memo = Ends::default();
    let holds = |p| before_edges(block, cut_stage, p, &memo);
    edges.iter().filter(|e| e.convex).any(|e| {
        // What a round takes off, and so a chamfer too.
        let taken = |r: &Run, m: P2, t: P2| {
            let [aside, deep] = [0.15 * e.across, 0.15 * e.along];
            let q = [m[0] - t[1] * aside, m[1] + t[0] * aside];
            let down = if r.up { -deep } else { deep };
            lift(r.axis, q, r.height + down)
        };
        e.runs.iter().any(|r| {
            let cap = CapProbe {
                axis: r.axis,
                up: r.up,
                height: r.height,
                convex: true,
            };
            r.pieces.iter().filter(|p| p.curve == 0).any(|p| {
                let near_end = (5. * EPS / p.length().max(EPS)).min(0.5);
                let even = (0..=24).map(|k| near_end + (1. - 2. * near_end) * f64::from(k) / 24.);
                let middles = stretches(block, r, p, EPS).into_iter();
                let middles = middles.map(|[a, b]| f64::midpoint(a, b) / p.length());
                let mut shares: Vec<f64> = even.chain(middles).collect();
                shares.sort_by(f64::total_cmp);
                let covers = shares.into_iter().filter_map(|share| {
                    let m = p.at(share);
                    let t = piece_tangent(p, m)?;
                    Some((cap.cover(m, t, EPS, holds), m, t))
                });
                // Gone at an end, the edge is only shorter.
                let (mut begun, mut gap) = (false, false);
                covers.into_iter().any(|(cover, m, t)| {
                    if cover == Cover::Gone {
                        gap = begun;
                        return false;
                    }
                    begun = true;
                    gap || match cover {
                        Cover::Part => true,
                        Cover::Whole => original(taken(r, m, t)) != Some(true),
                        Cover::None | Cover::Gone => false,
                    }
                })
            })
        })
    })
}

/// Places in what a treatment takes off an outward edge, as how far from the wall and from the cap,
/// near its corner and right up to where it ends on either face. Something shallower than the
/// treatment, such as a notch that is cut later, may have only some of them.
fn within_treated(e: &Edges) -> impl Iterator<Item = [f64; 2]> {
    const SHARES: [f64; 9] = [0.05, 0.15, 0.25, 0.5, 0.7, 0.85, 0.95, 0.99, 0.999];
    let round = e.round;
    SHARES.into_iter().flat_map(move |s| {
        let left = 1. - s;
        // Half of how wide it is there.
        let wide = if round {
            1. - (1. - left * left).max(0.).sqrt()
        } else {
            left
        };
        [[s, wide / 2.], [wide / 2., s]]
    })
}

/// Whether an outward edge is still there past the end of what is to be treated of it. A kernel
/// treats all of an edge, so the rest of it has to come out right that way too, as it does where
/// something that is put on later covers it.
pub(super) fn has_short_edge(
    block: &Block,
    edges: &[Edges],
    cut_stage: bool,
    original: impl Fn(V3) -> Option<bool>,
) -> bool {
    const EPS: f64 = 2e-3;
    let memo = Ends::default();
    let holds = |p| before_edges(block, cut_stage, p, &memo);
    let later = |p: V3| put_on_later(block, cut_stage, p, &memo).0;
    edges.iter().filter(|e| e.convex).any(|e| {
        e.runs.iter().any(|r| {
            let cap = CapProbe {
                axis: r.axis,
                up: r.up,
                height: r.height,
                convex: true,
            };
            let down = if r.up { -1. } else { 1. };
            let pieces = || r.pieces.iter().filter(|p| p.curve == 0);
            pieces().any(|p| {
                [p.start, p.end].into_iter().any(|end| {
                    let meets = |o: &Piece| [o.start, o.end].iter().any(|q| near(*q, end));
                    if pieces().any(|o| !std::ptr::eq(o, p) && meets(o)) || near(p.start, p.end) {
                        return false;
                    }
                    let Some(into) = into_piece(p, near(end, p.end)) else {
                        return false;
                    };
                    let past = [end[0] - into[0] * EPS, end[1] - into[1] * EPS];
                    let Some((_, _, place)) = past_end(p, past) else {
                        return false;
                    };
                    // Along the rest of the edge, for as long as there is any.
                    let step = (0.1 * e.across).max(5. * EPS);
                    (0..1000)
                        .map(|k| 5. * EPS + f64::from(k) * step)
                        .take_while(|s| {
                            let q = place(*s, 0.);
                            piece_tangent(p, q).is_some_and(|t| cap.is_sharp(q, t, EPS, EPS, holds))
                        })
                        .any(|s| {
                            within_treated(e).any(|[aside, deep]| {
                                let height = r.height + down * deep * e.along;
                                let p = lift(r.axis, place(s, aside * e.across), height);
                                holds(p) == Some(true)
                                    && original(p).is_some_and(|inside| inside != later(p))
                            })
                        })
                })
            })
        })
    })
}

/// Whether an outward edge to be treated ends early at an upright wall, such as that of a notch in
/// a corner, and the original is treated behind the notch as well. A kernel stops at the wall.
/// Where the end is gone because another treatment slopes across it, both run on to a mitre.
pub(super) fn has_notched_end(
    block: &Block,
    edges: &[Edges],
    cut_stage: bool,
    original: impl Fn(V3) -> Option<bool>,
) -> bool {
    const EPS: f64 = 2e-3;
    let memo = Ends::default();
    let holds = |p| before_edges(block, cut_stage, p, &memo);
    edges.iter().filter(|e| e.convex).any(|e| {
        e.runs.iter().any(|r| {
            let cap = CapProbe {
                axis: r.axis,
                up: r.up,
                height: r.height,
                convex: true,
            };
            let down = if r.up { -1. } else { 1. };
            let straight = |p: &&Piece| p.curve == 0 && p.bow.is_none();
            r.pieces.iter().filter(straight).any(|p| {
                let long = p.length();
                let parts = stretches(block, r, p, EPS);
                let gone = |[a, b]: [f64; 2]| {
                    let m = p.at(f64::midpoint(a, b) / long);
                    piece_tangent(p, m).is_some_and(|t| cap.cover(m, t, EPS, holds) == Cover::Gone)
                };
                let gone: Vec<bool> = parts.iter().map(|w| gone(*w)).collect();
                let (Some(first), Some(last)) =
                    (gone.iter().position(|g| !g), gone.iter().rposition(|g| !g))
                else {
                    return false;
                };
                let go = p.heading(false);
                let place = |s: f64, aside: f64, deep: f64| {
                    let q = [
                        p.start[0] + go[0] * s - go[1] * aside,
                        p.start[1] + go[1] * s + go[0] * aside,
                    ];
                    lift(r.axis, q, r.height + down * deep)
                };
                // From where the edge stops to where the piece does.
                let ends = [(parts[first][0], 0.), (parts[last][1], long)];
                ends.into_iter().any(|(from, to)| {
                    let far = to - from;
                    let near = from + (0.5 * EPS).copysign(far);
                    // A notch may be shallow, but what slopes across is there soon after its start.
                    let under = (2. * EPS).min(0.25 * e.along);
                    // Right beside the edge as well: a body that runs out in a cusp is still there.
                    let open = |k: f64| holds(place(near, k * EPS, under)) == Some(false);
                    if far.abs() < 12. * EPS || !open(1.) || !open(0.05) {
                        return false;
                    }
                    (0..8).any(|k| {
                        let s = from + far * (f64::from(k) + 0.5) / 8.;
                        within_treated(e).any(|[aside, deep]| {
                            let at = place(s, aside * e.across, deep * e.along);
                            holds(at) == Some(true)
                                && !put_on_later(block, cut_stage, at, &memo).1
                                && original(at) == Some(false)
                        })
                    })
                })
            })
        })
    })
}

/// Whether what comes after the edges puts material at a point, and whether it takes some away.
fn put_on_later(block: &Block, cut_stage: bool, p: V3, ends: &Ends) -> (bool, bool) {
    if cut_stage {
        return (
            false,
            !block.holes.is_empty() && block.holds(p) == Some(false),
        );
    }
    let on = block.cut_by(p, false, ends) || block.knobs_hold(p);
    let off = !block.cut_by(p, true, ends);
    (on, off)
}

/// Whether a treated arc ends where nothing of the same treatment goes on from it. What a kernel
/// makes of such an end depends on the faces there, and this doesn't work that out.
pub(super) fn has_open_arc(edges: &[Edges]) -> bool {
    edges.iter().flat_map(|e| &e.runs).any(|r| {
        let ends = |p: &Piece| [p.start, p.end];
        let goes_on = |at: P2, own: &Piece| {
            let mut others = r.pieces.iter().filter(|p| !std::ptr::eq(*p, own));
            others.any(|p| ends(p).iter().any(|q| crate::flat::near(at, *q)))
        };
        let mut arcs = r.pieces.iter().filter(|p| p.bow.is_some());
        arcs.any(|a| {
            !crate::flat::near(a.start, a.end) && ends(a).iter().any(|at| !goes_on(*at, a))
        })
    })
}

/// Whether the plan has material at a point just before the edges of a stage are treated.
pub(super) fn before_edges(block: &Block, cut_stage: bool, p: V3, ends: &Ends) -> Option<bool> {
    if !cut_stage {
        return Some(block.stock_by(p, ends));
    }
    // `drawn(&block.cuts, ...)` overwrites `base` inside a cut or promoted boss, so avoid
    // letting a `block.edges` unsure zone hide a live edge created by `block.cuts`.
    let after_t = block.cut_by(p, true, ends);
    let after_f = block.cut_by(p, false, ends);
    if after_t == after_f {
        return Some(after_t);
    }
    let base = block.treated_by(p, ends, true)?;
    Some(if base { after_t } else { after_f })
}

/// Whether an edge to be treated isn't there, such as one round a corner that a loft leaves out.
/// The model passes over such an edge, but a kernel has nothing to treat.
pub(super) fn has_missing_edge(block: &Block, edges: &[Edges], cut_stage: bool) -> bool {
    let memo = Ends::default();
    edges.iter().any(|e| {
        e.runs.iter().any(|r| {
            let cap = CapProbe {
                axis: r.axis,
                up: r.up,
                height: r.height,
                convex: e.convex,
            };
            r.pieces.iter().filter(|p| p.curve == 0).any(|p| {
                let m = p.at(0.5);
                piece_tangent(p, m).is_some_and(|t| {
                    let holds = |p| before_edges(block, cut_stage, p, &memo);
                    !cap.is_sharp(m, t, 2e-3, 2e-3, holds)
                })
            })
        })
    })
}

/// Whether any edge treatment stops at a vertex where it meets an untreated sharp cap edge
/// G1-tangentially (on either a same-axis prism outline or a cross-axis prism wall) that
/// survives in the finished solid. Partdown's `fillet`/`chamfer` chains smoothly across G1
/// joins and would silently round/bevel that untreated edge.
pub(super) fn has_untreated_tangent_chain(block: &Block, edges: &[Edges], cut_stage: bool) -> bool {
    if edges.is_empty() {
        return false;
    }
    let has_hollow = block.turned.iter().any(|t| !t.adds);
    // What a leaning cut takes off later is still there for a kernel to follow, or to fail at.
    let after_can_differ = block.skews.is_empty()
        && (!cut_stage && !block.cuts.is_empty() || !block.holes.is_empty() || has_hollow);
    let memo = Ends::default();
    let before_holds = |p: V3| before_edges(block, cut_stage, p, &memo);
    let after_holds = |p: V3| -> Option<bool> {
        let base = if !cut_stage {
            block.body_by(p, &memo)
        } else {
            before_holds(p)? && !block.turned.iter().any(|t| !t.adds && t.holds(p))
        };
        Some(
            base && !block
                .holes
                .iter()
                .any(|h| h.at.iter().any(|a| h.empties(sub(p, *a)))),
        )
    };
    let sharp_before_and_after = |cap: CapProbe, q: P2, t: P2, eps_h: f64, eps_n: f64| {
        cap.is_sharp(q, t, eps_h, eps_n, before_holds)
            && (!after_can_differ || cap.is_sharp(q, t, eps_h, eps_n, after_holds))
    };
    let prisms: Vec<&Prism> = if cut_stage {
        block.solids.iter().chain(&block.cuts).collect()
    } else {
        block.solids.iter().collect()
    };

    // 1. Same-axis prism outlines: start from treated pieces and walk G1-smooth neighbours
    //    only across live sharp edges in `before_holds` (so bosses, cuts, or flush walls
    //    that interrupt the cap edge stop the walk).
    for s in &prisms {
        for loop_ref in std::iter::once(&s.outline).chain(&s.voids) {
            let n = loop_ref.pieces.len();
            if n == 0 {
                continue;
            }
            for e in edges {
                let mut caps: Vec<(bool, f64)> = Vec::new();
                for r in &e.runs {
                    if r.axis == s.axis
                        && s.lo - JOIN <= r.height
                        && r.height <= s.hi + JOIN
                        && !caps
                            .iter()
                            .any(|(u, h)| *u == r.up && (h - r.height).abs() < JOIN)
                    {
                        caps.push((r.up, r.height));
                    }
                }
                for (up, height) in caps {
                    let cap = CapProbe {
                        axis: s.axis,
                        up,
                        height,
                        convex: e.convex,
                    };
                    let cap_pieces: Vec<&Piece> = e
                        .runs
                        .iter()
                        .filter(|r| {
                            r.axis == s.axis && r.up == up && (r.height - height).abs() < JOIN
                        })
                        .flat_map(|r| &r.pieces)
                        .collect();
                    let touched: Vec<bool> = loop_ref
                        .pieces
                        .iter()
                        .map(|q| cap_pieces.iter().any(|p| piece_covers(q, p)))
                        .collect();
                    if !touched.iter().any(|&c| c) {
                        continue;
                    }
                    let point_covered = |pt: P2| {
                        cap_pieces.iter().any(|p| {
                            let (d, end) = p.distance(pt);
                            !end && d < 5e-3
                        })
                    };
                    let probe_piece_at = |q: &Piece, share: f64| {
                        let pt = q.at(share);
                        piece_tangent(q, pt)
                            .is_some_and(|t| cap.is_sharp(pt, t, 2e-3, 2e-3, before_holds))
                    };
                    let mut visited = vec![false; n];
                    let mut stack = Vec::new();
                    for (k, &is_touched) in touched.iter().enumerate() {
                        if is_touched {
                            visited[k] = true;
                            stack.push(k);
                        }
                    }
                    while let Some(u) = stack.pop() {
                        let qu = &loop_ref.pieces[u];
                        // For untreated pieces reached via a live G1 join, check interior samples too;
                        // partially treated pieces are checked from their exact open endpoints in Part 2
                        // so an interruption (e.g. a boss splitting one straight wall) is never jumped over.
                        if !touched[u] {
                            for share in [0.1, 0.5, 0.9] {
                                let pt = qu.at(share);
                                if point_covered(pt) {
                                    continue;
                                }
                                if let Some(t) = piece_tangent(qu, pt)
                                    && sharp_before_and_after(cap, pt, t, 2e-3, 2e-3)
                                {
                                    return true;
                                }
                            }
                        }
                        if n < 2 {
                            continue;
                        }
                        // Walk across smooth joins only when `qu` is live/covered right up to the join
                        // and `qv` is live right past the join.
                        for v in [(u + n - 1) % n, (u + 1) % n] {
                            if visited[v] {
                                continue;
                            }
                            let qv = &loop_ref.pieces[v];
                            let Some(join_pt) = smooth_join_point(qu, qv) else {
                                continue;
                            };
                            let lu = qu.length();
                            let lv = qv.length();
                            if lu <= 1e-9 || lv <= 1e-9 {
                                continue;
                            }
                            // Ensure the chain actually reaches `join_pt` on `qu` (not cut off mid-piece).
                            let step_u = (0.02 / lu).clamp(1e-3, 0.25);
                            let near_u = if crate::flat::near(qu.start, join_pt) {
                                step_u
                            } else {
                                1. - step_u
                            };
                            let pt_u = qu.at(near_u);
                            if !point_covered(pt_u) && !probe_piece_at(qu, near_u) {
                                continue;
                            }
                            if touched[u] && !point_covered(pt_u) && !probe_piece_at(qu, 0.5) {
                                continue;
                            }
                            let step = (0.02 / lv).clamp(1e-3, 0.25);
                            let (near_s, far_s) = if crate::flat::near(qv.start, join_pt) {
                                (step, 1. - step)
                            } else {
                                (1. - step, step)
                            };
                            let pt_near = qv.at(near_s);
                            if !point_covered(pt_near) {
                                if let Some(t_near) = piece_tangent(qv, pt_near) {
                                    if !cap.is_sharp(pt_near, t_near, 2e-3, 2e-3, before_holds) {
                                        // Interrupted right at the join: Partdown cannot chain here.
                                        continue;
                                    }
                                    if !after_can_differ
                                        || cap.is_sharp(pt_near, t_near, 2e-3, 2e-3, after_holds)
                                    {
                                        return true;
                                    }
                                } else {
                                    continue;
                                }
                            }
                            // Only keep walking through `qv` if the bridge itself stays live to its
                            // far end (a central boss or slot cutting `qv` breaks the chain).
                            if probe_piece_at(qv, 0.5) && probe_piece_at(qv, far_s) {
                                visited[v] = true;
                                stack.push(v);
                            }
                        }
                    }
                }
            }
        }
    }

    // 2. Open endpoints of runs: catch tangent continuations onto cross-axis prism walls,
    //    same-axis curves (including tight arcs R <= 2.5 mm), partially treated pieces, or
    //    flush neighbouring solids.
    for e in edges {
        for r in &e.runs {
            let cap = CapProbe {
                axis: r.axis,
                up: r.up,
                height: r.height,
                convex: e.convex,
            };
            let cap_pieces: Vec<&Piece> = e
                .runs
                .iter()
                .filter(|o| o.axis == r.axis && o.up == r.up && (o.height - r.height).abs() < JOIN)
                .flat_map(|o| &o.pieces)
                .collect();
            let same_axis_prisms: Vec<&Prism> = prisms
                .iter()
                .copied()
                .filter(|s| s.axis == r.axis && s.lo - JOIN <= r.height && r.height <= s.hi + JOIN)
                .collect();
            let rlen = r.pieces.len();
            for (idx, p) in r.pieces.iter().enumerate() {
                if crate::flat::near(p.start, p.end) {
                    continue;
                }
                for (pt, at_end) in [(p.start, false), (p.end, true)] {
                    let Some(t_in) = into_piece(p, at_end) else {
                        continue;
                    };
                    let t_out = [-t_in[0], -t_in[1]];
                    let continues = |p2: &Piece| {
                        if std::ptr::eq(p, p2) {
                            return false;
                        }
                        [(p2.start, false), (p2.end, true)]
                            .into_iter()
                            .any(|(pt2, end2)| {
                                if !crate::flat::near(pt, pt2) {
                                    return false;
                                }
                                if p.curve != 0 && p.curve == p2.curve {
                                    return true;
                                }
                                into_piece(p2, end2)
                                    .is_some_and(|t2| t_out[0] * t2[0] + t_out[1] * t2[1] > 0.999)
                            })
                    };
                    // Check immediate neighbours in `r.pieces` first to avoid O(M^2) on splines.
                    let adj_continues = rlen > 1
                        && (continues(&r.pieces[(idx + rlen - 1) % rlen])
                            || continues(&r.pieces[(idx + 1) % rlen]));
                    if adj_continues || cap_pieces.iter().any(|&p2| continues(p2)) {
                        continue;
                    }
                    // First check curved or straight pieces of any same-axis prism meeting `pt`
                    // smoothly along `t_out` (at an endpoint OR in the interior of a partially
                    // treated piece — exact even for tight arcs R <= 2.5 mm).
                    for s in &same_axis_prisms {
                        for q in s
                            .outline
                            .pieces
                            .iter()
                            .chain(s.voids.iter().flat_map(|v| &v.pieces))
                        {
                            let lq = q.length();
                            if lq <= 1e-9 {
                                continue;
                            }
                            let step = (0.02 / lq).clamp(1e-3, 0.25);
                            let share = if crate::flat::near(pt, q.start)
                                && into_piece(q, false)
                                    .is_some_and(|tq| t_out[0] * tq[0] + t_out[1] * tq[1] > 0.999)
                            {
                                Some(step)
                            } else if crate::flat::near(pt, q.end)
                                && into_piece(q, true)
                                    .is_some_and(|tq| t_out[0] * tq[0] + t_out[1] * tq[1] > 0.999)
                            {
                                Some(1. - step)
                            } else {
                                let (dq, end_q) = q.distance(pt);
                                if !end_q && dq < JOIN {
                                    piece_tangent(q, pt).and_then(|tq| {
                                        let dir = t_out[0] * tq[0] + t_out[1] * tq[1];
                                        if dir.abs() <= 0.999 {
                                            return None;
                                        }
                                        // Find parameter `s0` of `pt` along `q` and step forward.
                                        let s0 = if let Some(b) = q.bow {
                                            let sweep = q.sweep();
                                            if sweep.abs() <= 1e-12 {
                                                return None;
                                            }
                                            let a0 = (q.start[1] - b.centre[1])
                                                .atan2(q.start[0] - b.centre[0]);
                                            let ap =
                                                (pt[1] - b.centre[1]).atan2(pt[0] - b.centre[0]);
                                            let mut turn =
                                                (ap - a0).rem_euclid(std::f64::consts::TAU);
                                            if sweep < 0. {
                                                turn = std::f64::consts::TAU - turn;
                                            }
                                            (turn / sweep.abs()).clamp(0., 1.)
                                        } else {
                                            let d = [q.end[0] - q.start[0], q.end[1] - q.start[1]];
                                            let l2 = d[0] * d[0] + d[1] * d[1];
                                            (((pt[0] - q.start[0]) * d[0]
                                                + (pt[1] - q.start[1]) * d[1])
                                                / l2)
                                                .clamp(0., 1.)
                                        };
                                        let next_s = if dir > 0. { s0 + step } else { s0 - step };
                                        (0.001..=0.999).contains(&next_s).then_some(next_s)
                                    })
                                } else {
                                    None
                                }
                            };
                            let Some(share) = share else {
                                continue;
                            };
                            let qpt = q.at(share);
                            let covered = cap_pieces.iter().any(|p2| {
                                let (d, end) = p2.distance(qpt);
                                !end && d < 5e-3
                            });
                            if !covered
                                && let Some(tq) = piece_tangent(q, qpt)
                                && sharp_before_and_after(cap, qpt, tq, 2e-3, 2e-3)
                            {
                                return true;
                            }
                        }
                    }
                    // Then check straight continuations (e.g. cross-axis prism walls, which
                    // always intersect a cap plane in straight lines).
                    let sharp_at = |d: f64| {
                        let q = [pt[0] + t_out[0] * d, pt[1] + t_out[1] * d];
                        !cap_pieces.iter().any(|p2| {
                            let (dist_p, end) = p2.distance(q);
                            !end && dist_p < 5e-3
                        }) && sharp_before_and_after(cap, q, t_out, 2e-3, 5e-4)
                    };
                    if sharp_at(0.02) && sharp_at(0.05) {
                        return true;
                    }
                }
            }
        }
    }
    false
}
