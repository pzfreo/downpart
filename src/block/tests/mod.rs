use super::*;

mod checker;
mod damage;
mod edges;
mod factor;
mod holes;
mod hollow;
mod loosen;
mod model;
mod openings;
mod quick;
mod rims;
mod side_cuts;
mod sideways;
mod skew;
mod tangent;
mod trials;

pub(super) fn box_prism(axis: Axis, lo: f64, hi: f64, s: f64) -> Prism {
    let outline = Loop {
        pieces: vec![
            Piece::line([0., 0.], [s, 0.]),
            Piece::line([s, 0.], [s, s]),
            Piece::line([s, s], [0., s]),
            Piece::line([0., s], [0., 0.]),
        ],
    };
    Prism {
        adds: true,
        axis,
        lo,
        hi,
        outline,
        voids: Vec::new(),
        named: None,
    }
}

/// Build a closed, outward-oriented B-rep `Part` from one or more disjoint hexahedra.
/// Each hexahedron is given as 8 corners `[b0, b1, b2, b3, t0, t1, t2, t3]` where `b0..b3`
/// are counterclockwise when viewed from above (`+Z` for a Z-prism) and `t0..t3` sit above them.
pub(super) fn brep_hexahedra(hexes: &[[V3; 8]]) -> quiddity::Part {
    use quiddity::Part;
    use quiddity::kernel::brep::{Edge, Face, Loop as BrepLoop, Solid as BrepSolid};
    use quiddity::kernel::geom::{Curve, Frame, Surface};

    let mut edges = Vec::new();
    let mut faces = Vec::new();

    for (h_idx, v) in hexes.iter().enumerate() {
        let v_base = h_idx * 8;
        let mut edge_map = HashMap::<(usize, usize), usize>::new();
        let mut get_edge = |a: usize, b: usize| -> (usize, bool) {
            if let Some(&id) = edge_map.get(&(a, b)) {
                return (id, true);
            }
            if let Some(&id) = edge_map.get(&(b, a)) {
                return (id, false);
            }
            let id = edges.len();
            let d = sub(v[b], v[a]);
            let l = norm(d);
            edges.push(Edge::new(
                Curve::Line {
                    origin: v[a],
                    dir: scale(d, 1. / l),
                },
                v[a],
                v[b],
                (v_base + a, v_base + b),
                true,
                vec![v[a], v[b]],
            ));
            edge_map.insert((a, b), id);
            (id, true)
        };
        let mut mk_face = |verts: [usize; 4]| -> Face {
            let p0 = v[verts[0]];
            let e1 = sub(v[verts[1]], p0);
            let e2 = sub(v[verts[3]], p0);
            let x = scale(e1, 1. / norm(e1));
            let n = cross(e1, e2);
            let z = scale(n, 1. / norm(n));
            let y = cross(z, x);
            let loop_edges: Vec<(usize, bool)> = (0..4)
                .map(|k| get_edge(verts[k], verts[(k + 1) % 4]))
                .collect();
            Face::new(
                Surface::Plane {
                    frame: Frame::new(p0, x, y, z),
                },
                vec![BrepLoop::new(loop_edges)],
            )
        };
        // Six outward-oriented faces of the hexahedron.
        for quad in [
            [0, 3, 2, 1], // bottom
            [4, 5, 6, 7], // top
            [0, 1, 5, 4], // side 0-1
            [1, 2, 6, 5], // side 1-2
            [2, 3, 7, 6], // side 2-3
            [3, 0, 4, 7], // side 3-0
        ] {
            faces.push(mk_face(quad));
        }
    }
    let n_faces = faces.len();
    Part::new(faces, edges, vec![BrepSolid::new((0..n_faces).collect())])
}

pub(super) fn box_corners(lo: V3, hi: V3) -> [V3; 8] {
    let [x0, y0, z0] = lo;
    let [x1, y1, z1] = hi;
    [
        [x0, y0, z0],
        [x1, y0, z0],
        [x1, y1, z0],
        [x0, y1, z0],
        [x0, y0, z1],
        [x1, y0, z1],
        [x1, y1, z1],
        [x0, y1, z1],
    ]
}

pub(super) fn rect_loop(u0: f64, u1: f64, v0: f64, v1: f64) -> Loop {
    Loop {
        pieces: vec![
            Piece::line([u0, v0], [u1, v0]),
            Piece::line([u1, v0], [u1, v1]),
            Piece::line([u1, v1], [u0, v1]),
            Piece::line([u0, v1], [u0, v0]),
        ],
    }
}
