use super::*;
use crate::flat::{ngon_loop, rect_loop as rounded};

/// Numbers from 0 to 1 that look random and are always the same.
struct Dice(u64);

impl Dice {
    fn roll(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 40) as f64 / (1u64 << 24) as f64
    }

    fn between(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.roll()
    }
}

/// An outline that goes round once, with some sides bowed in or out.
fn blob(dice: &mut Dice, sides: usize, size: f64, middle: P2) -> Loop {
    let points: Vec<P2> = (0..sides)
        .map(|k| {
            let a = std::f64::consts::TAU * k as f64 / sides as f64;
            let r = size * dice.between(0.6, 1.);
            [middle[0] + r * a.cos(), middle[1] + r * a.sin()]
        })
        .collect();
    let mut out = Loop::path(&points);
    for q in &mut out.pieces {
        if dice.roll() < 0.5 {
            // Centred on the line square to the side through its middle.
            let (m, by) = (q.at(0.5), dice.between(-3., 3.));
            let d = [q.end[0] - q.start[0], q.end[1] - q.start[1]];
            q.bow = Some(Bow {
                centre: [m[0] - d[1] * by, m[1] + d[0] * by],
                ccw: dice.roll() < 0.5,
            });
        }
    }
    out
}

fn prism(axis: Axis, outline: Loop, voids: Vec<Loop>, adds: bool) -> Prism {
    Prism {
        adds,
        axis,
        lo: -1.,
        hi: 2.,
        outline,
        voids,
        named: None,
    }
}

#[test]
fn the_index_says_what_the_prisms_do() {
    let mut dice = Dice(7);
    for round in 0..150 {
        let size = [0.05, 1., 40., 3000.][round % 4];
        let middle = [dice.between(-size, size), 3. * size];
        let axis = [Axis::X, Axis::Y, Axis::Z][round % 3];
        let outline = match round % 5 {
            0 => rounded(middle, size, 0.7 * size, 0.1 * size, 20.),
            1 => ngon_loop(6, size, middle, 10., 0.05 * size),
            2 => blob(&mut dice, 3, size, middle),
            3 => blob(&mut dice, 12, size, middle),
            _ => blob(&mut dice, 300, size, middle),
        };
        let hole = Piece {
            bow: Some(Bow {
                centre: middle,
                ccw: false,
            }),
            ..Piece::line(
                [middle[0] + 0.2 * size, middle[1]],
                [middle[0] + 0.2 * size, middle[1]],
            )
        };
        let levels: Vec<f64> = outline.pieces.iter().map(|p| p.start[1]).collect();
        let voids = vec![Loop { pieces: vec![hole] }];
        let mut block = Block::empty(&Solid::new(brep_hexahedra(&[box_corners(
            [0.; 3], [1.; 3],
        )])));
        block.solids = vec![prism(axis, outline.clone(), voids, true)];
        block.cuts = vec![
            prism(axis, blob(&mut dice, 9, size, middle), Vec::new(), false),
            prism(
                axis,
                blob(&mut dice, 5, 0.3 * size, middle),
                Vec::new(),
                true,
            ),
        ];
        let index = Index::new(&block);
        for k in 0..600 {
            let mut q = [0, 1].map(|i| middle[i] + dice.between(-1.3, 1.3) * size);
            if k % 3 == 0 {
                // Level with a corner, where a side must be counted once.
                q[1] = levels[k % levels.len()];
            }
            let p = lift(axis, q, dice.between(-1.5, 2.5));
            let stock = drawn(&block.solids, p, false);
            let room = |by: f64| p.map(|v| v + by * size);
            let some = index.within((room(-0.1), room(0.02)));
            assert_eq!(stock, drawn_quickly(&some.solids, p, false));
            assert_eq!(
                drawn(&block.cuts, p, stock),
                drawn_quickly(&some.cuts, p, stock)
            );
            assert_eq!(
                stock,
                drawn_quickly(&index.solids, p, false),
                "{round}: {p:?}"
            );
            assert_eq!(
                drawn(&block.cuts, p, stock),
                drawn_quickly(&index.cuts, p, stock),
                "{round}: {p:?}"
            );
        }
    }
}

#[test]
fn a_piece_that_is_beyond_a_distance_is_further_than_it() {
    let mut dice = Dice(3);
    for _ in 0..40 {
        for piece in blob(&mut dice, 7, 5., [1., 2.]).pieces {
            for _ in 0..50 {
                let q = [dice.between(-30., 30.), dice.between(-30., 30.)];
                let by = dice.between(0., 12.);
                assert!(!is_beyond(&piece, q, by) || piece.distance(q).0 > by);
            }
        }
    }
}
