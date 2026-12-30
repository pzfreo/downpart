use super::*;

#[test]
fn planar_cap_loop_and_merge_groove_groups_respect_guards() {
    use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Part, Solid as BrepSolid};
    use quiddity::kernel::geom::{Curve, Frame, Surface};

    // 1. `planar_cap_loop`: accepts a single-loop planar X-cap with a circular arc owned by
    // `group`, rejects when the arc belongs only to an external (`!group`) cylinder, and
    // rejects caps with an inner hole loop.
    let mut edges = Vec::new();
    let mk_line = |edges: &mut Vec<Edge>, a: V3, b: V3| -> usize {
        let id = edges.len();
        let d = sub(b, a);
        let l = norm(d).max(1e-12);
        edges.push(Edge::new(
            Curve::Line {
                origin: a,
                dir: scale(d, 1. / l),
            },
            a,
            b,
            (0, 0),
            true,
            vec![a, b],
        ));
        id
    };
    let e0 = mk_line(&mut edges, [0., 0., 0.], [0., 20., 0.]);
    let e1 = mk_line(&mut edges, [0., 20., 0.], [0., 20., 10.]);
    // Semicircular top arc in YZ plane centered at [0, 10, 10], radius 10, bulging to z = 20.
    let arc_samples: Vec<V3> = (0..=16)
        .map(|k| {
            let th = std::f64::consts::PI * (k as f64 / 16.);
            [0., 10. + 10. * th.cos(), 10. + 10. * th.sin()]
        })
        .collect();
    let e_arc = edges.len();
    edges.push(Edge::new(
        Curve::Circle {
            frame: Frame::new([0., 10., 10.], [0., 1., 0.], [0., 0., 1.], [1., 0., 0.]),
            radius: 10.,
        },
        [0., 20., 10.],
        [0., 0., 10.],
        (0, 0),
        true,
        arc_samples,
    ));
    let e3 = mk_line(&mut edges, [0., 0., 10.], [0., 0., 0.]);
    // Inner hole loop for the multi-loop rejection test.
    let h0 = mk_line(&mut edges, [0., 8., 2.], [0., 12., 2.]);
    let h1 = mk_line(&mut edges, [0., 12., 2.], [0., 12., 6.]);
    let h2 = mk_line(&mut edges, [0., 12., 6.], [0., 8., 6.]);
    let h3 = mk_line(&mut edges, [0., 8., 6.], [0., 8., 2.]);

    let cap_plane = Surface::Plane {
        frame: Frame::new([0., 0., 0.], [0., 1., 0.], [0., 0., 1.], [1., 0., 0.]),
    };
    let outer = BrepLoop::new(vec![(e0, true), (e1, true), (e_arc, true), (e3, true)]);
    let inner = BrepLoop::new(vec![(h0, true), (h1, true), (h2, true), (h3, true)]);
    let cyl_face = Face::new(
        Surface::Cylinder {
            frame: Frame::new([0., 10., 10.], [0., 1., 0.], [0., 0., 1.], [1., 0., 0.]),
            radius: 10.,
        },
        vec![BrepLoop::new(vec![(e_arc, false)])],
    );
    let solid = Solid::new(Part::new(
        vec![
            Face::new(cap_plane.clone(), vec![outer.clone()]), // f0: single-loop cap
            cyl_face,                                          // f1: curved wall sharing e_arc
            Face::new(cap_plane, vec![outer, inner]),          // f2: holed cap
        ],
        edges,
        vec![BrepSolid::new(vec![0, 1, 2])],
    ));
    // Owned arc (`f1` in `group`) succeeds with CCW area ≈ 20*10 + 0.5*pi*10^2.
    let l = planar_cap_loop(&solid, 0, Axis::X, &BTreeSet::from([0, 1])).expect("valid cap");
    let want_area = 200. + 0.5 * std::f64::consts::PI * 100.;
    assert!((l.area() - want_area).abs() < 1e-2);
    // External arc (`f1` not in `group`) is rejected so caps never kiss external curved bores.
    assert!(planar_cap_loop(&solid, 0, Axis::X, &BTreeSet::from([0])).is_none());
    // Multi-loop (holed) cap is rejected.
    assert!(planar_cap_loop(&solid, 2, Axis::X, &BTreeSet::from([2, 1])).is_none());

    // 2. `merge_groove_groups`: merges two disconnected X-walls sharing an unclaimed Z-cap,
    // and returns `None` when the shared Z-cap is claimed.
    let mut ge = Vec::new();
    let e_l = mk_line(&mut ge, [0., -10., 8.], [10., -10., 8.]);
    let e_r = mk_line(&mut ge, [0., 10., 8.], [10., 10., 8.]);
    let f_left = Face::new(
        Surface::Plane {
            frame: Frame::new(
                [0., -10., 8.],
                [1., 0., 0.],
                [0., 0.5, -0.866],
                [0., 0.866, 0.5],
            ),
        },
        vec![BrepLoop::new(vec![(e_l, true)])],
    );
    let f_right = Face::new(
        Surface::Plane {
            frame: Frame::new(
                [0., 10., 8.],
                [1., 0., 0.],
                [0., -0.5, -0.866],
                [0., -0.866, 0.5],
            ),
        },
        vec![BrepLoop::new(vec![(e_r, true)])],
    );
    let f_cap = Face::new(
        Surface::Plane {
            frame: Frame::new([0., 0., 8.], [1., 0., 0.], [0., 1., 0.], [0., 0., -1.]),
        },
        vec![BrepLoop::new(vec![(e_l, false), (e_r, false)])],
    );
    let gsolid = Solid::new(Part::new(
        vec![f_left, f_right, f_cap],
        ge,
        vec![BrepSolid::new(vec![0, 1, 2])],
    ));
    let rest = BTreeSet::from([0, 1]);
    let gs = vec![BTreeSet::from([0]), BTreeSet::from([1])];
    let merged = merge_groove_groups(&gsolid, Axis::Z, &rest, &BTreeSet::new(), gs.clone())
        .expect("should merge across unclaimed Z-cap");
    assert_eq!(merged, vec![BTreeSet::from([0, 1])]);
    assert!(merge_groove_groups(&gsolid, Axis::Z, &rest, &BTreeSet::from([2]), gs).is_none());
}
