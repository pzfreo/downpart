use super::*;

#[test]
fn sideways_moves_disconnected_side_feature_islands_into_rest() {
    use quiddity::Part;
    use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Solid as BrepSolid};
    use quiddity::kernel::geom::{Curve, Frame};

    // Minimal synthetic solid:
    // - Main box faces 0..6 (large, 0..100^3, all aligned with Z)
    // - Side cylinder face 6 (in `rest`, wall along Y) separating a side hex-like island
    //   consisting of faces 7 (horizontal flat, Z-cap / Y-wall) and 8 (end cap, Z-wall / Y-cap)
    // - A second island (face 9) separated from main only by `claimed` face 10 (must stay in `own`).
    let z_frame = |z| Frame::new([0., 0., z], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
    let y_frame = |y| Frame::new([0., y, 0.], [1., 0., 0.], [0., 0., 1.], [0., 1., 0.]);
    let x_frame = |x| Frame::new([x, 0., 0.], [0., 1., 0.], [0., 0., 1.], [1., 0., 0.]);
    let mut edges = Vec::new();
    let mut add_edge = |a: V3, b: V3| -> usize {
        let id = edges.len();
        let d = sub(b, a);
        let l = norm(d).max(1.);
        edges.push(Edge::new(
            Curve::Line {
                origin: a,
                dir: scale(d, 1. / l),
            },
            a,
            b,
            (id * 2, id * 2 + 1),
            true,
            vec![
                a,
                [(a[0] + b[0]) / 2., (a[1] + b[1]) / 2., (a[2] + b[2]) / 2.],
                b,
            ],
        ));
        id
    };
    // Main box edges connect faces 0..6 into one large connected component [0..100]^3.
    let e_m01 = add_edge([0., 0., 0.], [100., 0., 0.]);
    let e_m12 = add_edge([100., 0., 0.], [100., 100., 0.]);
    let e_m23 = add_edge([100., 100., 0.], [100., 100., 100.]);
    let e_m34 = add_edge([0., 100., 100.], [100., 100., 100.]);
    let e_m45 = add_edge([0., 0., 100.], [0., 100., 100.]);
    // Side cylinder (face 6) connects main face 0 to side island faces 7 and 8.
    let e_m0_cyl = add_edge([50., 0., 50.], [50., 0., 60.]);
    let e_cyl_7 = add_edge([50., -10., 60.], [50., -20., 60.]);
    let e_7_8 = add_edge([45., -20., 60.], [55., -20., 60.]);
    let e_cyl_8 = add_edge([45., -20., 50.], [55., -20., 50.]);
    // Claimed separator (face 10) connects main face 1 to island face 9.
    let e_m1_c = add_edge([100., 50., 40.], [100., 50., 60.]);
    let e_c_9 = add_edge([110., 50., 40.], [110., 50., 60.]);

    let mk_face = |surface: Surface, edge_ids: &[usize]| {
        Face::new(
            surface,
            vec![BrepLoop::new(edge_ids.iter().map(|&e| (e, true)).collect())],
        )
    };
    let faces = vec![
        mk_face(Surface::Plane { frame: y_frame(0.) }, &[e_m01, e_m0_cyl]),
        mk_face(
            Surface::Plane {
                frame: x_frame(100.),
            },
            &[e_m01, e_m12, e_m1_c],
        ),
        mk_face(Surface::Plane { frame: z_frame(0.) }, &[e_m12, e_m23]),
        mk_face(
            Surface::Plane {
                frame: y_frame(100.),
            },
            &[e_m23, e_m34],
        ),
        mk_face(
            Surface::Plane {
                frame: z_frame(100.),
            },
            &[e_m34, e_m45],
        ),
        mk_face(Surface::Plane { frame: x_frame(0.) }, &[e_m45]),
        mk_face(
            Surface::Cylinder {
                frame: y_frame(0.),
                radius: 5.,
            },
            &[e_m0_cyl, e_cyl_7, e_cyl_8],
        ),
        mk_face(
            Surface::Plane {
                frame: z_frame(60.),
            },
            &[e_cyl_7, e_7_8],
        ),
        mk_face(
            Surface::Plane {
                frame: y_frame(-20.),
            },
            &[e_7_8, e_cyl_8],
        ),
        mk_face(
            Surface::Plane {
                frame: x_frame(110.),
            },
            &[e_c_9],
        ),
        mk_face(
            Surface::Cylinder {
                frame: x_frame(100.),
                radius: 5.,
            },
            &[e_m1_c, e_c_9],
        ),
    ];
    let all: Vec<usize> = (0..faces.len()).collect();
    let part = Part::new(faces, edges, vec![BrepSolid::new(all)]);
    let solid = Solid::new(part);

    let mut own: BTreeSet<usize> = [0, 1, 2, 3, 4, 5, 7, 8, 9].into_iter().collect();
    let mut rims = BTreeMap::new();
    let mut rest: BTreeSet<usize> = [6].into_iter().collect();
    let claimed: BTreeSet<usize> = [10].into_iter().collect();

    assert!(sideways_islands(
        &solid,
        Axis::Z,
        &mut own,
        &mut rims,
        &mut rest,
        &claimed
    ));

    // Side island {7, 8} (separated by `rest` face 6, all aligned with Y) moves to `rest`.
    assert!(rest.contains(&7) && rest.contains(&8));
    assert!(!own.contains(&7) && !own.contains(&8));
    // Main box faces stay in `own`.
    for f in 0..6 {
        assert!(own.contains(&f));
    }
    // Island {9} (separated only by `claimed` face 10, not `rest`) stays in `own`.
    assert!(own.contains(&9) && !rest.contains(&9));

    // 2. Flat 0-volume large main plate (100x100 on z=0) vs tiny 3D side boss (2x2x2):
    //    AABB half-surface-area keeps the large flat plate as `main_idx` and moves the boss.
    let mut edges2 = Vec::new();
    let mut add2 = |a: V3, b: V3| -> usize {
        let id = edges2.len();
        let d = sub(b, a);
        let l = norm(d).max(1.);
        edges2.push(Edge::new(
            Curve::Line {
                origin: a,
                dir: scale(d, 1. / l),
            },
            a,
            b,
            (id * 2, id * 2 + 1),
            true,
            vec![a, b],
        ));
        id
    };
    let e_p0 = add2([0., 0., 0.], [100., 0., 0.]);
    let e_p1 = add2([100., 0., 0.], [100., 100., 0.]);
    let e_p2 = add2([100., 100., 0.], [0., 100., 0.]);
    let e_p_sep = add2([50., 0., 0.], [52., 0., 0.]);
    let e_sep_b0 = add2([50., -2., 0.], [52., -2., 0.]);
    let e_b0_b1 = add2([50., -2., 0.], [50., -2., 2.]);
    let e_b1_b2 = add2([50., -2., 2.], [52., -2., 2.]);
    let e_b2_z = add2([50., 0., 2.], [52., 0., 2.]);
    // Also add a chamfered cap (face 6) bridged to flat plate (face 0) via rim face 5,
    // and an island (face 7) touching BOTH a Y-rest face and a Z-claimed cylinder (face 8).
    let e_p_rim = add2([0., 100., 0.], [10., 100., 0.]);
    let e_rim_cap = add2([0., 100., 1.], [10., 100., 1.]);
    let e_p_zc = add2([80., 100., 0.], [80., 100., 2.]);
    let e_zc_i = add2([80., 105., 0.], [80., 105., 2.]);
    let e_rest_i = add2([80., 105., 2.], [82., 105., 2.]);
    let faces2 = vec![
        mk_face(
            Surface::Plane { frame: z_frame(0.) },
            &[e_p0, e_p1, e_p2, e_p_sep, e_p_rim, e_p_zc],
        ),
        mk_face(
            Surface::Cylinder {
                frame: y_frame(0.),
                radius: 1.,
            },
            &[e_p_sep, e_sep_b0, e_rest_i],
        ),
        mk_face(
            Surface::Plane {
                frame: y_frame(-2.),
            },
            &[e_sep_b0, e_b0_b1, e_b1_b2],
        ),
        mk_face(Surface::Plane { frame: z_frame(2.) }, &[e_b1_b2, e_b2_z]),
        mk_face(
            Surface::Plane {
                frame: x_frame(50.),
            },
            &[e_b0_b1, e_b2_z],
        ),
        // Face 5: rim bridging face 0 and face 6.
        mk_face(
            Surface::Plane {
                frame: y_frame(100.),
            },
            &[e_p_rim, e_rim_cap],
        ),
        // Face 6: cap connected to face 0 through rim face 5.
        mk_face(Surface::Plane { frame: z_frame(1.) }, &[e_rim_cap]),
        // Face 7: island touching Z-axis claimed cylinder (face 8) + Y-axis rest face 1.
        mk_face(
            Surface::Plane {
                frame: x_frame(80.),
            },
            &[e_zc_i, e_rest_i],
        ),
        // Face 8: Z-axis claimed cylinder (Stance::Other along both X and Y).
        mk_face(
            Surface::Cylinder {
                frame: z_frame(0.),
                radius: 3.,
            },
            &[e_p_zc, e_zc_i],
        ),
    ];
    let all2: Vec<usize> = (0..faces2.len()).collect();
    let solid2 = Solid::new(Part::new(faces2, edges2, vec![BrepSolid::new(all2)]));
    let mut own2: BTreeSet<usize> = [0, 2, 3, 4, 6, 7].into_iter().collect();
    let mut rims2 = BTreeMap::new();
    rims2.insert(
        5,
        crate::solid::Rim {
            height: 1.,
            up: true,
            convex: true,
            round: false,
            along: 1.,
            across: 1.,
            wall: 0,
        },
    );
    let mut rest2: BTreeSet<usize> = [1].into_iter().collect();
    let claimed2: BTreeSet<usize> = [8].into_iter().collect();

    assert!(sideways_islands(
        &solid2,
        Axis::Z,
        &mut own2,
        &mut rims2,
        &mut rest2,
        &claimed2
    ));
    // Large flat plate (0) and its rim-bridged cap (6) stay in `own2`.
    assert!(own2.contains(&0) && own2.contains(&6));
    // Tiny 3D Y-boss {2, 3, 4} moves to `rest2`.
    assert!(rest2.contains(&2) && rest2.contains(&3) && rest2.contains(&4));
    // Face 7 (adjacent to Z-axis `claimed` cylinder 8) must stay in `own2`.
    assert!(own2.contains(&7) && !rest2.contains(&7));
}

#[test]
fn sideways_walls_and_cap_bosses_recover_perpendicular_extrude() {
    use quiddity::Part;
    use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Solid as BrepSolid};
    use quiddity::kernel::geom::{Curve, Frame, Surface};

    // 1. Hexagonal rod extruded along Y (y in [0, 30]): 4 slanted faces start in `rest`,
    //    while horizontal top/bottom walls (z = ±5) and end caps (y = 0, y = 30) start in `own`.
    let profile: [[f64; 2]; 6] = [
        [-3., -5.],
        [3., -5.],
        [6., 0.],
        [3., 5.],
        [-3., 5.],
        [-6., 0.],
    ];
    let mut verts: Vec<V3> = Vec::new();
    for y in [0., 30.] {
        for &[x, z] in &profile {
            verts.push([x, y, z]);
        }
    }
    let mut edges = Vec::new();
    let mut edge_map = HashMap::<(usize, usize), usize>::new();
    let mut get_edge = |a: usize, b: usize| -> (usize, bool) {
        if let Some(&id) = edge_map.get(&(a, b)) {
            return (id, true);
        }
        if let Some(&id) = edge_map.get(&(b, a)) {
            return (id, false);
        }
        let id = edges.len();
        let d = sub(verts[b], verts[a]);
        let l = norm(d);
        edges.push(Edge::new(
            Curve::Line {
                origin: verts[a],
                dir: scale(d, 1. / l),
            },
            verts[a],
            verts[b],
            (a, b),
            true,
            vec![
                verts[a],
                [
                    0.5 * (verts[a][0] + verts[b][0]),
                    0.5 * (verts[a][1] + verts[b][1]),
                    0.5 * (verts[a][2] + verts[b][2]),
                ],
                verts[b],
            ],
        ));
        edge_map.insert((a, b), id);
        (id, true)
    };
    let mut mk_poly_face = |ring: &[usize]| -> Face {
        let p0 = verts[ring[0]];
        let e1 = sub(verts[ring[1]], p0);
        let e2 = sub(verts[ring[ring.len() - 1]], p0);
        let x = scale(e1, 1. / norm(e1));
        let n = cross(e1, e2);
        let z = scale(n, 1. / norm(n));
        let y = cross(z, x);
        let loop_edges: Vec<(usize, bool)> = (0..ring.len())
            .map(|k| get_edge(ring[k], ring[(k + 1) % ring.len()]))
            .collect();
        Face::new(
            Surface::Plane {
                frame: Frame::new(p0, x, y, z),
            },
            vec![BrepLoop::new(loop_edges)],
        )
    };
    let mut faces = Vec::new();
    // 6 outward-oriented side walls (0 = bottom z=-5, 1 = lower-right, 2 = upper-right,
    // 3 = top z=+5, 4 = upper-left, 5 = lower-left).
    for k in 0..6 {
        let kn = (k + 1) % 6;
        faces.push(mk_poly_face(&[k, 6 + k, 6 + kn, kn]));
    }
    // End caps: face 6 at y = 0 (outward -Y), face 7 at y = 30 (outward +Y).
    faces.push(mk_poly_face(&[0, 1, 2, 3, 4, 5]));
    faces.push(mk_poly_face(&[6, 11, 10, 9, 8, 7]));

    let n_faces = faces.len();
    let solid = Solid::new(Part::new(
        faces,
        edges,
        vec![BrepSolid::new((0..n_faces).collect())],
    ));

    // Along Z: faces 0, 3, 6, 7 are in `own`; slanted faces 1, 2, 4, 5 are in `rest`.
    let mut own: BTreeSet<usize> = [0, 3, 6, 7].into_iter().collect();
    let mut rims = BTreeMap::new();
    let mut rest: BTreeSet<usize> = [1, 2, 4, 5].into_iter().collect();
    let claimed = BTreeSet::new();

    assert!(sideways_walls(
        &solid,
        Axis::Z,
        &mut own,
        &mut rims,
        &mut rest,
        &claimed
    ));
    // Both horizontal hex flats (0, 3) and both end caps (6, 7) must move into `rest`.
    assert!(own.is_empty());
    assert_eq!(rest.len(), 8);

    // `cap_bosses` recovers the exact closed hexagonal Y-extrude [0..30] from `rest`.
    let bosses = cap_bosses(&solid, Axis::Y, &rest, &BTreeSet::new()).unwrap();
    assert_eq!(bosses.len(), 1);
    assert!(bosses[0].adds);
    assert_eq!(bosses[0].axis, Axis::Y);
    assert!((bosses[0].lo - 0.).abs() < JOIN);
    assert!((bosses[0].hi - 30.).abs() < JOIN);
    assert!((bosses[0].outline.area() - 90.).abs() < 1e-3);

    // 2. Negative case: Pass B must NOT move an end cap that touches a `claimed` neighbour.
    let mut own_c: BTreeSet<usize> = [6].into_iter().collect();
    let mut rims_c = BTreeMap::new();
    let mut rest_c: BTreeSet<usize> = [1, 2, 4].into_iter().collect();
    let claimed_c: BTreeSet<usize> = [5].into_iter().collect();
    assert!(!sideways_walls(
        &solid,
        Axis::Z,
        &mut own_c,
        &mut rims_c,
        &mut rest_c,
        &claimed_c
    ));
    assert!(own_c.contains(&6));

    // 3. Negative case: an isolated single-edge rim with no `rest` neighbour and no
    //    bracketed `own` wall must be rolled back (not left promoted in `rest`).
    let mut own_r: BTreeSet<usize> = [0, 3, 6, 7].into_iter().collect();
    let mut rims_r = BTreeMap::new();
    rims_r.insert(
        1,
        Rim {
            height: -5.,
            up: false,
            convex: true,
            round: false,
            along: 1.,
            across: 1.,
            wall: 0,
        },
    );
    let mut rest_r = BTreeSet::new();
    assert!(!sideways_walls(
        &solid,
        Axis::Z,
        &mut own_r,
        &mut rims_r,
        &mut rest_r,
        &BTreeSet::new()
    ));
    assert!(rims_r.contains_key(&1) && rest_r.is_empty());

    // 4. Negative case: a main-body cap at z=0 (outward +Z) with two vertical `rest` walls
    //    rising OUTWARD (z in [0, 10]) off it must NOT be moved to `rest`.
    let mut v_out = vec![
        [-10., 0., 0.],
        [10., 0., 0.],
        [10., 20., 0.],
        [-10., 20., 0.],
        [-10., 0., 10.],
        [10., 0., 10.],
        [10., 20., 10.],
        [-10., 20., 10.],
    ];
    let mut e_out = Vec::new();
    let mut em_out = HashMap::<(usize, usize), usize>::new();
    let mut ge_out = |a: usize, b: usize| -> (usize, bool) {
        if let Some(&id) = em_out.get(&(a, b)) {
            return (id, true);
        }
        if let Some(&id) = em_out.get(&(b, a)) {
            return (id, false);
        }
        let id = e_out.len();
        let d = sub(v_out[b], v_out[a]);
        let l = norm(d);
        e_out.push(Edge::new(
            Curve::Line {
                origin: v_out[a],
                dir: scale(d, 1. / l),
            },
            v_out[a],
            v_out[b],
            (a, b),
            true,
            vec![v_out[a], v_out[b]],
        ));
        em_out.insert((a, b), id);
        (id, true)
    };
    let mut mf_out = |ring: &[usize]| -> Face {
        let p0 = v_out[ring[0]];
        let e1 = sub(v_out[ring[1]], p0);
        let e2 = sub(v_out[ring[ring.len() - 1]], p0);
        let x = scale(e1, 1. / norm(e1));
        let n = cross(e1, e2);
        let z = scale(n, 1. / norm(n));
        let y = cross(z, x);
        let loop_edges: Vec<(usize, bool)> = (0..ring.len())
            .map(|k| ge_out(ring[k], ring[(k + 1) % ring.len()]))
            .collect();
        Face::new(
            Surface::Plane {
                frame: Frame::new(p0, x, y, z),
            },
            vec![BrepLoop::new(loop_edges)],
        )
    };
    let f_out = vec![
        mf_out(&[0, 1, 2, 3]), // cap z=0 facing +Z (outward)
        mf_out(&[1, 5, 6, 2]), // wall x=10 rising outward z in [0..10]
        mf_out(&[0, 3, 7, 4]), // wall x=-10 rising outward z in [0..10]
    ];
    let _ = &mut v_out;
    let solid_out = Solid::new(Part::new(f_out, e_out, vec![BrepSolid::new(vec![0, 1, 2])]));
    let mut own_o: BTreeSet<usize> = [0].into_iter().collect();
    let mut rims_o = BTreeMap::new();
    let mut rest_o: BTreeSet<usize> = [1, 2].into_iter().collect();
    assert!(!sideways_walls(
        &solid_out,
        Axis::Z,
        &mut own_o,
        &mut rims_o,
        &mut rest_o,
        &BTreeSet::new()
    ));
    assert!(own_o.contains(&0));

    // 5. Hollow boss in `cap_bosses`: outer 20x20 square with an inner 10x10 bore along Y
    //    must emit BOTH the outer additive prism (+400) AND the inner subtractive bore (-100).
    let outer_sq = [[-10., -10.], [10., -10.], [10., 10.], [-10., 10.]];
    let inner_sq = [[-5., -5.], [5., -5.], [5., 5.], [-5., 5.]];
    let mut hv = Vec::new();
    for y in [0., 20.] {
        for &[x, z] in &outer_sq {
            hv.push([x, y, z]);
        }
    }
    for y in [0., 20.] {
        for &[x, z] in &inner_sq {
            hv.push([x, y, z]);
        }
    }
    let mut he = Vec::new();
    let mut hem = HashMap::<(usize, usize), usize>::new();
    let mut hge = |a: usize, b: usize| -> (usize, bool) {
        if let Some(&id) = hem.get(&(a, b)) {
            return (id, true);
        }
        if let Some(&id) = hem.get(&(b, a)) {
            return (id, false);
        }
        let id = he.len();
        let d = sub(hv[b], hv[a]);
        let l = norm(d);
        he.push(Edge::new(
            Curve::Line {
                origin: hv[a],
                dir: scale(d, 1. / l),
            },
            hv[a],
            hv[b],
            (a, b),
            true,
            vec![hv[a], hv[b]],
        ));
        hem.insert((a, b), id);
        (id, true)
    };
    let mut hmf = |rings: &[&[usize]]| -> Face {
        let r0 = rings[0];
        let p0 = hv[r0[0]];
        let e1 = sub(hv[r0[1]], p0);
        let e2 = sub(hv[r0[r0.len() - 1]], p0);
        let x = scale(e1, 1. / norm(e1));
        let n = cross(e1, e2);
        let z = scale(n, 1. / norm(n));
        let y = cross(z, x);
        let loops = rings
            .iter()
            .map(|ring| {
                BrepLoop::new(
                    (0..ring.len())
                        .map(|k| hge(ring[k], ring[(k + 1) % ring.len()]))
                        .collect(),
                )
            })
            .collect();
        Face::new(
            Surface::Plane {
                frame: Frame::new(p0, x, y, z),
            },
            loops,
        )
    };
    let mut hf = Vec::new();
    // 4 outward outer walls (verts 0..4 at y=0, 4..8 at y=20).
    for k in 0..4 {
        let kn = (k + 1) % 4;
        hf.push(hmf(&[&[k, 4 + k, 4 + kn, kn]]));
    }
    // 4 inward-facing bore walls (verts 8..12 at y=0, 12..16 at y=20).
    for k in 0..4 {
        let kn = (k + 1) % 4;
        hf.push(hmf(&[&[8 + k, 8 + kn, 12 + kn, 12 + k]]));
    }
    // Annular end cap at y = 20 (outward +Y) with outer loop and inner bore loop.
    hf.push(hmf(&[&[4, 7, 6, 5], &[12, 13, 14, 15]]));
    let hn = hf.len();
    let h_solid = Solid::new(Part::new(hf, he, vec![BrepSolid::new((0..hn).collect())]));
    let h_group: BTreeSet<usize> = (0..hn).collect();
    let h_bosses = cap_bosses(&h_solid, Axis::Y, &h_group, &BTreeSet::new()).unwrap();
    assert_eq!(h_bosses.len(), 2);
    assert!(h_bosses[0].adds && (h_bosses[0].outline.area() - 400.).abs() < 1e-3);
    assert!(!h_bosses[1].adds && (h_bosses[1].outline.area() + 100.).abs() < 1e-3);
}

#[test]
fn sideways_walls_pass_b_moves_single_cylinder_end_cap() {
    use quiddity::Part;
    use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Solid as BrepSolid};
    use quiddity::kernel::geom::{Curve, Frame, Surface};

    // Vertical Z-cylinder (`r = 5`, `z in [0, 10]`) as a single curved face (face 0, in `rest`
    // when planning along Y) capped at `z = 10` by a planar disc (face 1, in `own`).
    let r = 5.0_f64;
    let top_a = [r, 0., 10.];
    let top_b = [-r, 0., 10.];
    let bot_a = [r, 0., 0.];
    let bot_b = [-r, 0., 0.];
    let z_top = Frame::new([0., 0., 10.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
    let z_bot = Frame::new([0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
    let edges = vec![
        Edge::new(
            Curve::Circle {
                frame: z_top,
                radius: r,
            },
            top_a,
            top_b,
            (0, 1),
            true,
            vec![top_a, [0., r, 10.], top_b],
        ),
        Edge::new(
            Curve::Circle {
                frame: z_top,
                radius: r,
            },
            top_b,
            top_a,
            (1, 0),
            true,
            vec![top_b, [0., -r, 10.], top_a],
        ),
        Edge::new(
            Curve::Circle {
                frame: z_bot,
                radius: r,
            },
            bot_a,
            bot_b,
            (2, 3),
            true,
            vec![bot_a, [0., r, 0.], bot_b],
        ),
        Edge::new(
            Curve::Circle {
                frame: z_bot,
                radius: r,
            },
            bot_b,
            bot_a,
            (3, 2),
            true,
            vec![bot_b, [0., -r, 0.], bot_a],
        ),
    ];
    // Add a square inner loop on `cap` bordering a planar `own` face (face 2) so plain
    // `sideways()` would NOT move `cap` — proving Pass B uniquely moves a single-cylinder cap.
    let mut edges_inner = edges;
    let sq_pts = [
        [-1., -1., 10.],
        [1., -1., 10.],
        [1., 1., 10.],
        [-1., 1., 10.],
    ];
    let sq_base = edges_inner.len();
    for k in 0..4 {
        let a = sq_pts[k];
        let b = sq_pts[(k + 1) % 4];
        let d = sub(b, a);
        let l = norm(d);
        edges_inner.push(Edge::new(
            Curve::Line {
                origin: a,
                dir: scale(d, 1. / l),
            },
            a,
            b,
            (10 + k, 10 + (k + 1) % 4),
            true,
            vec![a, [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]), 10.], b],
        ));
    }
    // Extra vertical edges for face 2 (`x = -1`, `z in [10, 12]`, `y in [-1, 1]`).
    let v_a = [-1., -1., 12.];
    let v_b = [-1., 1., 12.];
    let e_up1 = edges_inner.len();
    edges_inner.push(Edge::new(
        Curve::Line {
            origin: sq_pts[0],
            dir: [0., 0., 1.],
        },
        sq_pts[0],
        v_a,
        (10, 20),
        true,
        vec![sq_pts[0], [-1., -1., 11.], v_a],
    ));
    let e_top = edges_inner.len();
    edges_inner.push(Edge::new(
        Curve::Line {
            origin: v_a,
            dir: [0., 1., 0.],
        },
        v_a,
        v_b,
        (20, 21),
        true,
        vec![v_a, [-1., 0., 12.], v_b],
    ));
    let e_dn = edges_inner.len();
    edges_inner.push(Edge::new(
        Curve::Line {
            origin: v_b,
            dir: [0., 0., -1.],
        },
        v_b,
        sq_pts[3],
        (21, 13),
        true,
        vec![v_b, [-1., 1., 11.], sq_pts[3]],
    ));
    let cyl = Face::new(
        Surface::Cylinder {
            frame: z_bot,
            radius: r,
        },
        vec![
            BrepLoop::new(vec![(2, true), (3, true)]),
            BrepLoop::new(vec![(0, false), (1, false)]),
        ],
    );
    let cap = Face::new(
        Surface::Plane { frame: z_top },
        vec![
            BrepLoop::new(vec![(0, true), (1, true)]),
            BrepLoop::new(vec![
                (sq_base, false),
                (sq_base + 3, false),
                (sq_base + 2, false),
                (sq_base + 1, false),
            ]),
        ],
    );
    let inner_wall = Face::new(
        Surface::Plane {
            frame: Frame::new(sq_pts[0], [0., 1., 0.], [0., 0., 1.], [-1., 0., 0.]),
        },
        vec![BrepLoop::new(vec![
            (sq_base + 3, true),
            (e_up1, true),
            (e_top, true),
            (e_dn, true),
        ])],
    );
    let solid = Solid::new(Part::new(
        vec![cyl, cap, inner_wall],
        edges_inner,
        vec![BrepSolid::new(vec![0, 1, 2])],
    ));
    // Plain `sideways()` must NOT move `cap` because it touches `own` face 2.
    let mut own_s = BTreeSet::from([1, 2]);
    let mut rest_s = BTreeSet::from([0]);
    let mut rims_s = BTreeMap::new();
    sideways(
        &solid,
        Axis::Y,
        &mut own_s,
        &mut rims_s,
        &mut rest_s,
        &BTreeSet::new(),
    );
    assert!(own_s.contains(&1));

    // `sideways_walls` Pass B moves `cap` because its outer loop is a single inward cylinder.
    let mut own = BTreeSet::from([1, 2]);
    let mut rest = BTreeSet::from([0]);
    let mut rims = BTreeMap::new();
    let moved = sideways_walls(
        &solid,
        Axis::Y,
        &mut own,
        &mut rims,
        &mut rest,
        &BTreeSet::new(),
    );
    assert!(moved);
    assert!(!own.contains(&1));
    assert!(rest.contains(&1));

    // Negative test: an outward-extending cylinder (`z in [10, 20]`, `!terminates_inward`)
    // must NOT move `cap` (a recessed step/floor rather than a boss end cap).
    let z_hi = Frame::new([0., 0., 20.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
    let out_edges = vec![
        Edge::new(
            Curve::Circle {
                frame: z_top,
                radius: r,
            },
            top_a,
            top_b,
            (0, 1),
            true,
            vec![top_a, [0., r, 10.], top_b],
        ),
        Edge::new(
            Curve::Circle {
                frame: z_top,
                radius: r,
            },
            top_b,
            top_a,
            (1, 0),
            true,
            vec![top_b, [0., -r, 10.], top_a],
        ),
        Edge::new(
            Curve::Circle {
                frame: z_hi,
                radius: r,
            },
            [r, 0., 20.],
            [-r, 0., 20.],
            (2, 3),
            true,
            vec![[r, 0., 20.], [0., r, 20.], [-r, 0., 20.]],
        ),
        Edge::new(
            Curve::Circle {
                frame: z_hi,
                radius: r,
            },
            [-r, 0., 20.],
            [r, 0., 20.],
            (3, 2),
            true,
            vec![[-r, 0., 20.], [0., -r, 20.], [r, 0., 20.]],
        ),
    ];
    let out_cyl = Face::new(
        Surface::Cylinder {
            frame: z_top,
            radius: r,
        },
        vec![
            BrepLoop::new(vec![(0, true), (1, true)]),
            BrepLoop::new(vec![(2, false), (3, false)]),
        ],
    );
    let floor_cap = Face::new(
        Surface::Plane { frame: z_top },
        vec![BrepLoop::new(vec![(0, true), (1, true)])],
    );
    let solid_out = Solid::new(Part::new(
        vec![out_cyl, floor_cap],
        out_edges,
        vec![BrepSolid::new(vec![0, 1])],
    ));
    let mut own_o = BTreeSet::from([1]);
    let mut rest_o = BTreeSet::from([0]);
    let mut rims_o = BTreeMap::new();
    assert!(!sideways_walls(
        &solid_out,
        Axis::Y,
        &mut own_o,
        &mut rims_o,
        &mut rest_o,
        &BTreeSet::new(),
    ));
    assert!(own_o.contains(&1));
}

#[test]
fn rim_piercers_moves_piercing_boss_and_protects_rim_walls_and_base_caps() {
    use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Part, Solid as BrepSolid};
    use quiddity::kernel::geom::{Curve, Frame, Surface, cross, norm, scale, sub, unit};

    let mut edges: Vec<Edge> = Vec::new();
    let mut faces: Vec<Face> = Vec::new();
    let mut push_edge = |a: V3, b: V3| {
        let id = edges.len();
        let d = sub(b, a);
        let l = norm(d).max(1e-9);
        edges.push(Edge::new(
            Curve::Line {
                origin: a,
                dir: scale(d, 1. / l),
            },
            a,
            b,
            (id * 2, id * 2 + 1),
            true,
            vec![a, b],
        ));
        id
    };
    let plane_face = |origin: V3, normal: V3, es: Vec<(usize, bool)>| {
        let u = unit(normal).unwrap();
        let raw_x = if u[0].abs() < 0.9 {
            [0., -u[2], u[1]]
        } else {
            [-u[2], 0., u[0]]
        };
        let x = unit(raw_x).unwrap();
        let y = cross(u, x);
        Face::new(
            Surface::Plane {
                frame: Frame::new(origin, x, y, u),
            },
            vec![BrepLoop::new(es)],
        )
    };
    // Synthetic topology along Axis::Z:
    // f0: base wall (rim_wall, z in [0, 5]), f1: top chamfer rim (z in [5, 6], up=true)
    // f2: base top cap (z = 6), f3: base bottom cap (z = 0)
    // f4: piercing boss side wall (z in [2, 5.5], touches rim f1 -> seed)
    // f5: piercing boss top cap (z = 5.5, touches f4)
    // f6: piercing boss front wall (z in [2, 5.5], touches f4 & f5)
    // f7: full-height un-rimmed base side wall (z in [0, 6], touches rim f1 & f4)
    //     must NOT be absorbed by Pass 1 because it reaches rw_lo = 0!
    let e_f0_f1 = push_edge([0., 0., 5.], [10., 0., 5.]);
    let e_f0_f3 = push_edge([0., 0., 0.], [10., 0., 0.]);
    let e_f1_f2 = push_edge([0., 1., 6.], [10., 1., 6.]);
    let e_f1_f4 = push_edge([4., 0., 5.], [4., 0.5, 5.5]);
    let e_f4_f5 = push_edge([4., -2., 5.5], [4., 0.5, 5.5]);
    let e_f4_f6 = push_edge([4., -2., 2.], [4., -2., 5.5]);
    let e_f5_f6 = push_edge([4., -2., 5.5], [6., -2., 5.5]);
    let e_f1_f7 = push_edge([0., 0., 5.], [0., 1., 6.]);
    let e_f4_f7 = push_edge([0., 0., 2.], [0., 0., 5.5]);
    let e_f7_bot = push_edge([0., 0., 0.], [0., 1., 0.]);

    faces.push(plane_face(
        [0., 0., 0.],
        [0., -1., 0.],
        vec![(e_f0_f3, true), (e_f0_f1, false)],
    )); // f0
    faces.push(plane_face(
        [0., 0., 5.],
        [0., -1., 1.],
        vec![
            (e_f0_f1, true),
            (e_f1_f2, false),
            (e_f1_f4, true),
            (e_f1_f7, true),
        ],
    )); // f1
    faces.push(plane_face(
        [0., 1., 6.],
        [0., 0., 1.],
        vec![(e_f1_f2, true)],
    )); // f2
    faces.push(plane_face(
        [0., 0., 0.],
        [0., 0., -1.],
        vec![(e_f0_f3, true), (e_f7_bot, true)],
    )); // f3
    faces.push(plane_face(
        [4., 0., 2.],
        [-1., 0., 0.],
        vec![
            (e_f1_f4, true),
            (e_f4_f5, true),
            (e_f4_f6, true),
            (e_f4_f7, true),
        ],
    )); // f4
    faces.push(plane_face(
        [4., 0., 5.5],
        [0., 0., 1.],
        vec![(e_f4_f5, true), (e_f5_f6, true)],
    )); // f5
    faces.push(plane_face(
        [4., -2., 2.],
        [0., -1., 0.],
        vec![(e_f4_f6, true), (e_f5_f6, true)],
    )); // f6
    faces.push(plane_face(
        [0., 0., 0.],
        [-1., 0., 0.],
        vec![(e_f1_f7, true), (e_f4_f7, true), (e_f7_bot, true)],
    )); // f7

    let solid = Solid::new(Part::new(
        faces,
        edges,
        vec![BrepSolid::new((0..8).collect())],
    ));
    let mut own: BTreeSet<usize> = [0, 2, 3, 4, 5, 6, 7].into_iter().collect();
    let mut rims = BTreeMap::new();
    rims.insert(
        1,
        Rim {
            wall: 0,
            height: 6.0,
            up: true,
            convex: true,
            round: false,
            along: 1.0,
            across: 1.0,
        },
    );
    let mut rest = BTreeSet::new();
    assert!(rim_piercers(&solid, Axis::Z, &mut own, &rims, &mut rest));
    assert_eq!(rest, BTreeSet::from([4, 5, 6]));
    assert_eq!(own, BTreeSet::from([0, 2, 3, 7]));
}
