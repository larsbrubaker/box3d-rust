//! Static compound, dynamic grid and sweeping sphere casts from shared/benchmarks.c.
use super::{regressions::pos, XorShift32};
use box3d_rust::{
    body::*,
    compound::*,
    distance::make_proxy,
    geometry::{default_surface_material, Capsule, Sphere},
    hull::make_box_hull,
    math_functions::*,
    mesh::create_wave_mesh,
    shape::*,
    types::*,
    world::*,
};
const GRID: i32 = if cfg!(debug_assertions) { 10 } else { 100 };
const N: i32 = if cfg!(debug_assertions) { 10 } else { 70 };
fn rotation() -> Quat {
    make_quat_from_axis_angle(VEC3_AXIS_Y, -1.15 * std::f32::consts::PI)
}
pub fn build(w: &mut World) {
    let tile = make_box_hull(2., 0.5, 2.);
    let wave = create_wave_mesh(8, 8, 0.5, 0.25, 0.25, 0.25).unwrap();
    let material = default_surface_material();
    let (mut hulls, mut meshes, mut capsules, mut spheres) = (vec![], vec![], vec![], vec![]);
    for i in 0..GRID {
        for j in 0..GRID {
            let x = (i * 4 + 2 - GRID * 2) as f32;
            let z = (j * 4 + 2 - GRID * 2) as f32;
            if i % 16 == 8 && j % 16 == 8 {
                meshes.push(CompoundMeshDef {
                    mesh_data: &wave,
                    transform: Transform::new(Vec3::new(x, 0., z), QUAT_IDENTITY),
                    scale: VEC3_ONE,
                    materials: std::slice::from_ref(&material),
                });
                continue;
            }
            hulls.push(CompoundHullDef {
                hull: &tile.base,
                material,
                transform: Transform::new(Vec3::new(x, -0.5, z), QUAT_IDENTITY),
            });
            match (i * GRID + j) % 16 {
                0 => capsules.push(CompoundCapsuleDef {
                    material,
                    capsule: Capsule {
                        center1: Vec3::new(x - 1., 0.25, z),
                        center2: Vec3::new(x + 1., 0.25, z),
                        radius: 0.25,
                    },
                }),
                8 => spheres.push(CompoundSphereDef {
                    material,
                    sphere: Sphere {
                        center: Vec3::new(x, 0.5, z),
                        radius: 0.5,
                    },
                }),
                _ => {}
            }
        }
    }
    let data = create_compound(&CompoundDef {
        hulls: &hulls,
        meshes: &meshes,
        spheres: &spheres,
        capsules: &capsules,
    })
    .unwrap();
    let mut bd = default_body_def();
    bd.rotation = rotation();
    let sd = default_shape_def();
    let g = create_body(w, &bd);
    create_baked_compound_shape(w, g, &sd, &data);
    let mut rng = XorShift32::with_seed(2718281828);
    let cube = make_box_hull(0.3, 0.3, 0.3);
    for i in 0..N * N {
        let mut d = default_body_def();
        d.type_ = BodyType::Dynamic;
        let coord = |j: i32| 1.6 * j as f32 + 0.8 * (1 - N) as f32;
        d.position = pos(coord(i / N), rng.range(2., 6.), coord(i % N));
        d.angular_velocity = rng.vec3(-2. * VEC3_ONE, 2. * VEC3_ONE);
        if i % 20 == 0 {
            d.position.y = 20.;
            d.linear_velocity.y = -80.;
            d.is_bullet = true;
        }
        let b = create_body(w, &d);
        match i % 3 {
            0 => create_sphere_shape(
                w,
                b,
                &sd,
                &Sphere {
                    center: VEC3_ZERO,
                    radius: 0.3,
                },
            ),
            1 => create_capsule_shape(
                w,
                b,
                &sd,
                &Capsule {
                    center1: -0.3 * VEC3_AXIS_X,
                    center2: 0.3 * VEC3_AXIS_X,
                    radius: 0.2,
                },
            ),
            _ => create_hull_shape(w, b, &sd, &cube.base),
        };
    }
}
pub fn village_casts(w: &World, step: u64) -> Vec<[Vec3; 2]> {
    let half = 2 * GRID;
    let x = half as f32 * (2. * (step % 600) as f32 / 599. - 1.);
    let (s, c) = 20f32.to_radians().sin_cos();
    let rot = rotation();
    let d = rotate_vector(rot, 12. * Vec3::new(s, -c, 0.));
    let proxy = make_proxy(&[VEC3_ZERO], 0.05);
    (-half..=half)
        .map(|i| {
            let a = rotate_vector(rot, Vec3::new(x, 10., i as f32));
            let mut t = 1.;
            world_cast_shape(
                w,
                offset_pos(POS_ZERO, a),
                &proxy,
                d,
                &default_query_filter(),
                |_, _, _, fraction, _, _, _| {
                    t = fraction;
                    fraction
                },
            );
            [a, a + t * d]
        })
        .collect()
}
