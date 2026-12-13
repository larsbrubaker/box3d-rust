//! Wagon obstacle course from upstream sample_vehicle.cpp (MIT).
use super::regressions::{block, pos};
use box3d_rust::{
    body::create_body,
    geometry::Capsule,
    hull::{create_cylinder, create_hull},
    human::{random_float, random_float_range as rand, random_vec3_uniform, set_random_seed},
    math_functions::*,
    mesh::{create_mesh, MeshDef},
    shape::*,
    types::*,
    world::World,
};
use std::f32::consts::TAU;

pub fn build(w: &mut World) {
    let mut bd = default_body_def();
    let mut sd = default_shape_def();
    for (i, angle) in [
        0.1_f32.atan(),
        15_f32.to_radians(),
        25_f32.to_radians(),
        35_f32.to_radians(),
        45_f32.to_radians(),
    ]
    .into_iter()
    .enumerate()
    {
        let z = 20. + 14. * i as f32;
        let run = 4. / angle.tan();
        let length = 0.5 * run.hypot(4.);
        for (a, x) in [(angle, 25. + 0.5 * run), (-angle, 45. + 1.5 * run)] {
            bd.rotation = make_quat_from_axis_angle(VEC3_AXIS_Z, a);
            bd.position = pos(x + 0.5 * a.sin(), 2. - 0.5 * a.cos(), z);
            block(w, &bd, &sd, [length, 0.5, 6.]);
        }
        bd.rotation = QUAT_IDENTITY;
        bd.position = pos(35. + run, 2., z);
        block(w, &bd, &sd, [10., 2., 6.]);
    }
    bd.position = pos(15., 0.05, -15.);
    block(w, &bd, &sd, [10., 0.05, 6.]);
    set_random_seed(42);
    for _ in 0..80 {
        let x = rand(-45., -25.);
        let z = rand(-6., 6.);
        let size = rand(0.06, 0.14);
        bd.position = pos(x, 0.25 * size, z);
        let axis = normalize(Vec3::new(
            random_float(),
            random_float() + 1.5,
            random_float(),
        ));
        bd.rotation = make_quat_from_axis_angle(axis, rand(-PI, PI));
        block(w, &bd, &sd, [size, 0.5 * size, 0.8 * size]);
    }
    bd.rotation = QUAT_IDENTITY;
    bd.type_ = BodyType::Dynamic;
    sd.density = 150.;
    for i in 0..4 {
        bd.position = pos(
            8. + 2.5 * i as f32,
            0.1,
            if i % 2 == 1 { 0.725 } else { -0.725 },
        );
        block(w, &bd, &sd, [0.4, 0.1, 0.4]);
    }
    waves(w);
    bd = default_body_def();
    sd = default_shape_def();
    set_random_seed(11);
    for i in 0..10 {
        let radius = rand(0.06, 0.22);
        let l = rand(1.5, 3.);
        bd.position = pos(
            30. + 3. * i as f32 + rand(-0.5, 0.5),
            radius,
            rand(-0.8, 0.8),
        );
        bd.rotation = make_quat_from_axis_angle(VEC3_AXIS_Y, rand(-0.35, 0.35));
        let id = create_body(w, &bd);
        create_capsule_shape(
            w,
            id,
            &sd,
            &Capsule {
                center1: -l * VEC3_AXIS_Z,
                center2: l * VEC3_AXIS_Z,
                radius,
            },
        );
    }
    set_random_seed(23);
    bd.rotation = QUAT_IDENTITY;
    for i in 0..8 {
        for j in 0..6 {
            bd.position = pos(
                -38. + 5. * i as f32 + rand(-1.5, 1.5),
                0.,
                14. + 5. * j as f32 + rand(-1.5, 1.5),
            );
            let id = create_body(w, &bd);
            let tree = create_cylinder(8., rand(0.15, 0.4), 0., 12).unwrap();
            create_hull_shape(w, id, &sd, &tree);
        }
    }
}
fn height(u: f32, v: f32) -> f32 {
    let edge = |t: f32, len: f32| {
        let x = (t.min(len - t) / 5.).clamp(0., 1.);
        x * x * (3. - 2. * x)
    };
    let swell = (TAU * u / 26.).sin() * (TAU * v / 18.).sin();
    let chop = (TAU * (u / 11. + v / 14.)).sin();
    1.2 * edge(u, 60.) * edge(v, 30.) * (0.5 + 0.3 * swell + 0.2 * chop)
}
fn waves(w: &mut World) {
    let mut mesh = MeshDef {
        use_median_split: true,
        ..Default::default()
    };
    for i in 0..=120 {
        for j in 0..=60 {
            let u = 0.5 * i as f32;
            let v = 0.5 * j as f32;
            mesh.vertices.push(Vec3::new(u, height(u, v), v));
            if i < 120 && j < 60 {
                let a = i * 61 + j;
                mesh.indices
                    .extend([a, a + 1, a + 61, a + 61, a + 1, a + 62]);
            }
        }
    }
    let mut bd = default_body_def();
    bd.position = pos(-30., 0., -65.);
    let id = create_body(w, &bd);
    let sd = default_shape_def();
    create_mesh_shape(w, id, &sd, &create_mesh(&mesh, None).unwrap(), VEC3_ONE);
    set_random_seed(7);
    for _ in 0..75 {
        let u = rand(6., 54.);
        let v = rand(6., 24.);
        let mut size = rand(0.1, 0.35);
        if rand(0., 1.) < 0.3 {
            size *= 2.;
        }
        let ry = rand(0.5, 0.9) * size;
        let rz = rand(0.6, 1.) * size;
        let mut points = [VEC3_ZERO; 16];
        for p in &mut points {
            let d = normalize(random_vec3_uniform(-1., 1.));
            *p = Vec3::new(size * d.x, ry * d.y, rz * d.z);
        }
        let axis = normalize(random_vec3_uniform(-1., 1.));
        let rot = make_quat_from_axis_angle(axis, rand(-0.4, 0.4));
        let q = mul_quat(make_quat_from_axis_angle(VEC3_AXIS_Y, rand(-PI, PI)), rot);
        for p in &mut points {
            *p = rotate_vector(q, *p);
        }
        if let Some(hull) = create_hull(&points, 16) {
            bd.position = pos(u - 30., height(u, v), v - 65.);
            let rock = create_body(w, &bd);
            create_hull_shape(w, rock, &sd, &hull);
        }
    }
}
