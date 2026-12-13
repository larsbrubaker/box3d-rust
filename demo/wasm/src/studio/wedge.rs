//! Box3D sample_mesh.cpp, Wedged Sphere (MIT, Erin Catto).
use box3d_rust::{
    body::create_body,
    geometry::Sphere,
    math_functions::{cross, dot, normalize, Vec3, VEC3_ONE, VEC3_ZERO},
    mesh::{create_mesh, MeshDef},
    shape::{create_mesh_shape, create_sphere_shape},
    types::{default_body_def, default_shape_def, BodyType},
    world::World,
};

fn subdivide(vertices: &mut Vec<Vec3>, a: Vec3, b: Vec3, c: Vec3, depth: u8) {
    if depth == 0 {
        vertices.extend([a, b, c]);
        return;
    }
    let ab = normalize(a + b);
    let bc = normalize(b + c);
    let ca = normalize(c + a);
    for [p, q, r] in [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]] {
        subdivide(vertices, p, q, r, depth - 1);
    }
}
pub(super) fn build(w: &mut World) {
    let t = 0.5 * (1. + 5f32.sqrt());
    let corners = [
        [-1., t, 0.],
        [1., t, 0.],
        [-1., -t, 0.],
        [1., -t, 0.],
        [0., -1., t],
        [0., 1., t],
        [0., -1., -t],
        [0., 1., -t],
        [t, 0., -1.],
        [t, 0., 1.],
        [-t, 0., -1.],
        [-t, 0., 1.],
    ]
    .map(|[x, y, z]| normalize(Vec3 { x, y, z }));
    let mut mesh = MeshDef {
        weld_vertices: true,
        weld_tolerance: 1e-4,
        identify_edges: true,
        ..Default::default()
    };
    for [i, j, k] in [
        [0, 11, 5],
        [0, 5, 1],
        [0, 1, 7],
        [0, 7, 10],
        [0, 10, 11],
        [1, 5, 9],
        [5, 11, 4],
        [11, 10, 2],
        [10, 7, 6],
        [7, 1, 8],
        [3, 9, 4],
        [3, 4, 2],
        [3, 2, 6],
        [3, 6, 8],
        [3, 8, 9],
        [4, 9, 5],
        [2, 4, 11],
        [6, 2, 10],
        [8, 6, 7],
        [9, 8, 1],
    ] {
        subdivide(&mut mesh.vertices, corners[i], corners[j], corners[k], 3);
    }
    let mut radius = 1f32;
    for (i, tri) in mesh.vertices.chunks_exact(3).enumerate() {
        let normal = normalize(cross(tri[1] - tri[0], tri[2] - tri[0]));
        radius = radius.min(dot(normal, tri[0]).abs());
        let j = 3 * i as i32;
        mesh.indices.extend([j, j + 2, j + 1]);
    }
    let sd = default_shape_def();
    let mut bd = default_body_def();
    let ground = create_body(w, &bd);
    create_mesh_shape(w, ground, &sd, &create_mesh(&mesh, None).unwrap(), VEC3_ONE);
    bd.type_ = BodyType::Dynamic;
    let ball = create_body(w, &bd);
    create_sphere_shape(
        w,
        ball,
        &sd,
        &Sphere {
            center: VEC3_ZERO,
            radius: radius + 0.005,
        },
    );
}
