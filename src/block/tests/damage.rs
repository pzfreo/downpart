//! Right plans, each with one shape a little wrong, and every one of them has to be refused.

use super::*;
use crate::recognised;
use crate::thread::Groove;

fn moved(l: &Loop, d: P2) -> Loop {
    let to = |p: P2| [p[0] + d[0], p[1] + d[1]];
    let pieces = l.pieces.iter().map(|p| Piece {
        start: to(p.start),
        end: to(p.end),
        bow: p.bow.map(|b| Bow {
            centre: to(b.centre),
            ..b
        }),
        ..*p
    });
    Loop {
        pieces: pieces.collect(),
    }
}

/// Every shape in the plan moved, cut short or made larger by `d`, one at a time.
fn damaged(block: &Block, d: f64) -> Vec<(String, Block)> {
    let mut out = Vec::new();
    let mut with = |what: String, change: &dyn Fn(&mut Block)| {
        let mut b = block.clone();
        change(&mut b);
        out.push((what, b));
    };
    for i in 0..block.solids.len() + block.cuts.len() {
        let n = block.solids.len();
        let pick = |b: &mut Block, change: &dyn Fn(&mut Prism)| {
            change(if i < n {
                &mut b.solids[i]
            } else {
                &mut b.cuts[i - n]
            });
        };
        with(format!("prism {i} aside"), &|b| {
            pick(b, &|p| p.outline = moved(&p.outline, [d, 0.]));
        });
        with(format!("prism {i} up"), &|b| {
            pick(b, &|p| p.outline = moved(&p.outline, [0., -d]));
        });
        with(format!("prism {i} short above"), &|b| {
            pick(b, &|p| p.hi -= d)
        });
        with(format!("prism {i} short below"), &|b| {
            pick(b, &|p| p.lo += d)
        });
        with(format!("prism {i} long above"), &|b| {
            pick(b, &|p| p.hi += d)
        });
        with(format!("prism {i} long below"), &|b| {
            pick(b, &|p| p.lo -= d)
        });
    }
    for i in 0..block.holes.len() {
        with(format!("holes {i} aside"), &|b| {
            let h = &mut b.holes[i];
            let last = h.at.len() - 1;
            h.at[last] = along(h.at[last], square_to(h.into).0, d);
        });
        with(format!("holes {i} wide"), &|b| {
            b.holes[i].diameter += 2. * d
        });
        with(format!("holes {i} lost"), &|b| {
            b.holes[i].at.pop();
        });
        if let Some(deep) = block.holes[i].depth {
            with(format!("holes {i} shallow"), &|b| {
                b.holes[i].depth = Some(deep - d);
            });
        }
    }
    for i in 0..block.tapered.len() {
        with(format!("taper {i} corner"), &|b| {
            b.tapered[i].top[0][0] += d
        });
        with(format!("taper {i} end"), &|b| b.tapered[i].hi -= d);
        with(format!("taper {i} lost"), &|b| {
            b.tapered.remove(i);
        });
    }
    for i in 0..block.mouldings.len() {
        let again = |b: &mut Block, along: Vec<P2>, section: Loop| {
            let m = &b.mouldings[i];
            b.mouldings[i] = Moulding::new(m.axis, along, m.closed, section);
        };
        let m = &block.mouldings[i];
        for (what, by) in [("in", [d, 0.]), ("up", [0., d])] {
            with(format!("moulding {i} {what}"), &|b| {
                again(b, m.along.clone(), moved(&m.section, by));
            });
        }
        // Its first run, and so its first corners, a little to one side.
        let run = [0, 1].map(|k| (m.along[1][k] - m.along[0][k]).abs() > JOIN);
        with(format!("moulding {i} corner"), &|b| {
            let mut path = m.along.clone();
            for q in &mut path[..2] {
                q[usize::from(run[0])] += d;
            }
            again(b, path, m.section.clone());
        });
    }
    for (i, own) in block.drafted.iter().enumerate() {
        let mut change = |what: &str, change: &dyn Fn(&mut Drafted)| {
            with(format!("draft {i} {what}"), &|b| change(&mut b.drafted[i]));
        };
        change("aside", &|s| s.outline = moved(&s.outline, [d, 0.]));
        change("up", &|s| s.outline = moved(&s.outline, [0., d]));
        change("short", &|s| s.height -= d);
        change("long", &|s| s.height += d);
        change("moved", &|s| s.at += d);
        change("steep", &|s| s.slope += d / s.height);
        if own.round.is_some() {
            change("rounder", &|s| s.round = s.round.map(|r| r + d));
        }
        if own.bevel.is_some() {
            change("wider", &|s| s.bevel = s.bevel.map(|c| c + d));
        }
        if own.rolled.is_some() {
            change("tighter", &|s| s.rolled = s.rolled.map(|r| r - d));
            change("looser", &|s| s.rolled = s.rolled.map(|r| r + d));
        }
        with(format!("draft {i} lost"), &|b| {
            b.drafted.remove(i);
        });
    }
    for (i, t) in block.trims.iter().enumerate() {
        let Trim::Outline { axis, outline } = t else {
            continue;
        };
        for (what, by) in [("aside", [d, 0.]), ("up", [0., d])] {
            with(format!("trim {i} {what}"), &|b| {
                b.trims[i] = Trim::Outline {
                    axis: *axis,
                    outline: moved(outline, by),
                };
            });
        }
    }
    for i in 0..block.turned.len() {
        with(format!("turned {i} aside"), &|b| b.turned[i].centre[0] += d);
        with(format!("turned {i} up"), &|b| {
            b.turned[i].outline = moved(&b.turned[i].outline, [0., d]);
        });
    }
    out
}

/// Which damage of a fixture's plan passes the check, and how much was tried.
fn missed(name: &str, d: f64) -> (Vec<String>, usize) {
    let file = format!("{}/tests/fixtures/{name}.step", env!("CARGO_MANIFEST_DIR"));
    let bytes = std::fs::read(file).unwrap();
    let part = quiddity::read_step(&bytes).unwrap();
    let found = recognised::read_bytes(name, bytes).unwrap();
    let solid = Solid::new(part);
    let (block, _) = crate::block::plan(&found, &solid).unwrap();
    let checker = Checker::new(&solid);
    checker.along_lines(&block).unwrap();
    let all = damaged(&block, d);
    let count = all.len();
    let passed = all
        .into_iter()
        .filter(|(_, b)| checker.along_lines(b).is_ok());
    (passed.map(|(what, _)| what).collect(), count)
}

/// Every groove of a thread moved, turned further or drawn otherwise by `d`, one at a time.
fn worn(grooves: &[Groove], d: f64) -> Vec<(String, Vec<Groove>)> {
    let mut out = Vec::new();
    for i in 0..grooves.len() {
        let mut with = |what: String, change: &dyn Fn(&mut Groove)| {
            let mut g = grooves.to_vec();
            change(&mut g[i]);
            out.push((format!("groove {i} {what}"), g));
        };
        with("moved".into(), &|g| g.origin = along(g.origin, g.axis, d));
        with("aside".into(), &|g| g.origin = along(g.origin, g.out, d));
        with("deeper".into(), &|g| {
            g.outline = moved(&g.outline, [-d, 0.])
        });
        with("shallower".into(), &|g| {
            g.outline = moved(&g.outline, [d, 0.])
        });
        with("steeper".into(), &|g| {
            g.pitch += d / g.sweeps.iter().map(|s| s.turns).fold(0., f64::max);
        });
        for k in 0..grooves[i].sweeps.len() {
            // As far round as `d` is on the crest.
            let turn = d / (std::f64::consts::TAU * grooves[i].outline.bounds().1[0]);
            with(format!("sweep {k} short"), &|g| g.sweeps[k].turns -= turn);
            with(format!("sweep {k} long"), &|g| g.sweeps[k].turns += turn);
            with(format!("sweep {k} aside"), &|g| g.sweeps[k].aside += d);
        }
    }
    out
}

#[test]
fn no_damaged_thread_passes() {
    // The changes that make the same part: a sweep's end that is in the open or in another groove.
    for (name, same) in [
        (
            "threaded_plate",
            &["groove 0 sweep 0 short", "groove 0 sweep 0 long"] as &[&str],
        ),
        (
            "threaded_stud",
            &[
                "groove 0 sweep 0 long",
                "groove 0 sweep 1 short",
                "groove 0 sweep 1 long",
                "groove 1 sweep 0 short",
                "groove 1 sweep 0 long",
            ],
        ),
    ] {
        let file = format!("{}/tests/fixtures/{name}.step", env!("CARGO_MANIFEST_DIR"));
        let part = quiddity::read_step(&std::fs::read(file).unwrap()).unwrap();
        let solid = Solid::new(part);
        let made = crate::thread::unthreaded(&solid).unwrap();
        let (was, plain) = (Checker::new(&solid), Checker::new(&made.solid));
        // More than `unthreaded` allows for either of them.
        let hair = 0.005;
        was.is_threaded(&plain, &made.grooves, hair).unwrap();
        let passed: Vec<String> = worn(&made.grooves, 0.001)
            .into_iter()
            .filter(|(_, g)| was.is_threaded(&plain, g, hair).is_ok())
            .map(|(what, _)| what)
            .collect();
        assert_eq!(passed, same, "{name}");
    }
}

#[test]
fn no_damaged_plan_passes() {
    // The changes that make the same part, such as a cut that runs on into the open.
    for (name, d, same) in [
        (
            "gramil_shank",
            0.01,
            &[
                "prism 0 long above",
                "prism 0 long below",
                "prism 1 short above",
                "prism 1 long above",
                "prism 1 long below",
            ] as &[&str],
        ),
        ("touching_holes", 0.001, &[]),
        (
            "angle_bracket",
            0.001,
            &[
                "prism 1 long below",
                "prism 2 long above",
                "prism 3 short above",
                "prism 3 long above",
                "prism 3 long below",
            ],
        ),
        (
            "mitred_rail",
            0.01,
            &[
                "prism 2 long above",
                "prism 2 long below",
                "prism 3 long below",
            ],
        ),
        (
            "mitred_tray",
            0.01,
            &[
                "prism 0 long below",
                "prism 2 long above",
                "prism 2 long below",
            ],
        ),
        ("stopped_bevel", 0.01, &[]),
        (
            "crowded_pocket",
            0.01,
            &["prism 0 long above", "prism 2 long above"],
        ),
        (
            "keyhole_panel",
            0.01,
            &["prism 1 long above", "prism 1 long below"],
        ),
        ("drafted_chamfer", 0.001, &[]),
        ("drafted_step", 0.001, &[]),
        ("moulded_halves", 0.001, &[]),
        ("bent_leads", 0.001, &[]),
        (
            "rounded_bore",
            0.001,
            &[
                "prism 1 long above",
                "prism 2 long above",
                "prism 2 long below",
            ],
        ),
        ("moulded_body", 0.001, &[]),
        (
            "drafted_tray",
            0.001,
            &["prism 0 short above", "prism 0 long above"],
        ),
    ] {
        let (passed, count) = missed(name, d);
        assert_eq!(passed, same, "{name}, {d} mm");
        assert!(count > 2 * same.len(), "{name}: {count}");
    }
}
