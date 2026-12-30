//! Grooves cut along a helix, written as Partdown.

use crate::emit::{number_fine, param, round10};
use crate::emit_block::path;
use crate::flat::{Bow, Piece};
use crate::recognised::V3;
use crate::thread::Groove;
use quiddity::kernel::geom::cross;
use std::fmt::Write;

/// Lines for the grooves at the end of a part, and their params with its others.
pub fn threads(out: &mut String, grooves: &[Groove]) {
    let mut params = String::new();
    for (k, g) in grooves.iter().enumerate() {
        let n = if grooves.len() > 1 {
            format!("thread_{}", k + 1)
        } else {
            "thread".into()
        };
        let title = n.replace("thread", "Thread").replace('_', " ");
        param(
            &mut params,
            &format!("{n}_pitch"),
            g.pitch,
            &format!("{title} pitch"),
        );
        write(out, g, &n);
    }
    // After the last param, or before everything if there is none.
    let at = out
        .match_indices("\n  param ")
        .last()
        .map(|(i, _)| i + 1)
        .and_then(|i| out[i..].find('\n').map(|n| i + n + 1))
        .or_else(|| out.find("\n\n").map(|i| i + 2));
    if let Some(at) = at {
        out.insert_str(at, &params);
    }
}

/// A direction or a place, with no rounding to be seen in one along an axis.
fn list(p: V3) -> String {
    let all = p.map(|v| {
        let v = if (v - v.round()).abs() < 1e-10 {
            v.round()
        } else {
            v
        };
        number_fine(v)
    });
    format!("[{}]", all.join(", "))
}

fn write(out: &mut String, g: &Groove, n: &str) {
    // The sketch's y is along the axis, so it faces the other way from the axis's y.
    let facing = cross(g.out, g.axis);
    let pieces: Vec<Piece> = g
        .outline
        .pieces
        .iter()
        .map(|p| Piece {
            start: p.start.map(round10),
            end: p.end.map(round10),
            bow: p.bow.map(|b| Bow {
                centre: b.centre.map(round10),
                ..b
            }),
            ..*p
        })
        .collect();
    let _ = writeln!(
        out,
        "\n  // Across {}, a groove cut along a helix.\n  \
         sketch {n}_groove on place(origin: {}, z: {}, x: {}) {{\n    outline = {}\n  }}",
        n.replace('_', " "),
        list(g.origin),
        list(facing),
        list(g.out),
        path(&pieces)
    );
    let hand = if g.left { ", hand: left" } else { "" };
    for (k, s) in g.sweeps.iter().enumerate() {
        let n2 = match (s.aside == 0., k) {
            (true, _) => n.to_string(),
            (false, _) => {
                let _ = writeln!(
                    out,
                    "  // It runs out by turning about an axis to one side."
                );
                format!("{n}_runout")
            }
        };
        let at: V3 = std::array::from_fn(|i| g.origin[i] + g.out[i] * s.aside);
        let way = if s.onward { g.axis } else { g.axis.map(|v| -v) };
        let _ = writeln!(
            out,
            "  frame {n2}_axis = place(origin: {}, z: {}, x: {})\n  \
             {n2} = cut({n}_groove, along: helix(pitch: {n}_pitch, turns: {}, about: {n2}_axis{hand}))",
            list(at),
            list(way),
            list(g.out),
            number_fine(s.turns)
        );
    }
}
