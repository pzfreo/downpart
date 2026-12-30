use super::*;

#[test]
fn face_explained_by_prisms_snaps_curved_cylinder_centroid_onto_surface() {
    use quiddity::Part;
    use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Solid as BrepSolid};
    use quiddity::kernel::geom::{Curve, Frame, Surface};

    // Quarter-cylinder corner of a Y-axis rounded rect (`x in [-6, 6]`, `z in [98, 118]`,
    // `r = 2`, center at `(4, y, 100)`, `y in [-15, -11]`), tessellated coarsely so the
    // triangle centroid sags well over `5e-3` mm inside the analytical cylinder surface.
    let r = 2.0_f64;
    let p_a = [4., -15., 98.];
    let p_b = [6., -15., 100.];
    let p_c = [6., -11., 100.];
    let p_d = [4., -11., 98.];
    let e0 = Edge::new(
        Curve::Circle {
            frame: Frame::new([4., -15., 100.], [0., 0., -1.], [1., 0., 0.], [0., 1., 0.]),
            radius: r,
        },
        p_a,
        p_b,
        (0, 1),
        true,
        vec![
            p_a,
            [4. + r * 0.5_f64.sqrt(), -15., 100. - r * 0.5_f64.sqrt()],
            p_b,
        ],
    );
    let e1 = Edge::new(
        Curve::Line {
            origin: p_b,
            dir: [0., 1., 0.],
        },
        p_b,
        p_c,
        (1, 2),
        true,
        vec![p_b, [6., -13., 100.], p_c],
    );
    let e2 = Edge::new(
        Curve::Circle {
            frame: Frame::new([4., -11., 100.], [0., 0., -1.], [1., 0., 0.], [0., 1., 0.]),
            radius: r,
        },
        p_c,
        p_d,
        (2, 3),
        true,
        vec![
            p_c,
            [4. + r * 0.5_f64.sqrt(), -11., 100. - r * 0.5_f64.sqrt()],
            p_d,
        ],
    );
    let e3 = Edge::new(
        Curve::Line {
            origin: p_d,
            dir: [0., -1., 0.],
        },
        p_d,
        p_a,
        (3, 0),
        true,
        vec![p_d, [4., -13., 98.], p_a],
    );
    let face = Face::new(
        Surface::Cylinder {
            frame: Frame::new([4., -15., 100.], [0., 0., -1.], [1., 0., 0.], [0., 1., 0.]),
            radius: r,
        },
        vec![BrepLoop::new(vec![
            (0, true),
            (1, true),
            (2, true),
            (3, true),
        ])],
    );
    let solid = Solid::new(Part::new(
        vec![face],
        vec![e0, e1, e2, e3],
        vec![BrepSolid::new(vec![0])],
    ));
    let seg = |start, end| Piece {
        start,
        end,
        bow: None,
        curve: 0,
    };
    let arc = |start, end, centre| Piece {
        start,
        end,
        bow: Some(Bow { centre, ccw: true }),
        curve: 0,
    };
    let outline = Loop {
        pieces: vec![
            seg([-4., 98.], [4., 98.]),
            arc([4., 98.], [6., 100.], [4., 100.]),
            seg([6., 100.], [6., 116.]),
            arc([6., 116.], [4., 118.], [4., 116.]),
            seg([4., 118.], [-4., 118.]),
            arc([-4., 118.], [-6., 116.], [-4., 116.]),
            seg([-6., 116.], [-6., 100.]),
            arc([-6., 100.], [-4., 98.], [-4., 100.]),
        ],
    };
    let matching = Prism {
        adds: true,
        axis: Axis::Y,
        lo: -15.,
        hi: -11.,
        outline: outline.clone(),
        voids: Vec::new(),
        named: None,
    };
    assert!(face_explained_by_prisms(&solid, 0, &[matching]));

    let wrong_span = Prism {
        adds: true,
        axis: Axis::Y,
        lo: -15.,
        hi: -13.,
        outline,
        voids: Vec::new(),
        named: None,
    };
    assert!(!face_explained_by_prisms(&solid, 0, &[wrong_span]));
}
