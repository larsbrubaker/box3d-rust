//! shared/benchmarks.c (MIT, Erin Catto). Use upstream debug counts on debug builds.
use super::regressions::{block, pos};
use crate::rng::XorShift32;
use box3d_rust::{
    body::{body_is_awake, create_body, make_body_id},
    geometry::Sphere,
    hull::make_box_hull,
    joint::{create_filter_joint, create_revolute_joint, destroy_joint},
    math_functions::{compute_cos_sin, Vec3, VEC3_ONE, VEC3_ZERO},
    mesh::{create_mesh, create_wave_mesh, MeshDef},
    shape::{create_hull_shape, create_mesh_shape, create_sphere_shape},
    types::{
        default_body_def, default_filter_joint_def, default_revolute_joint_def, default_shape_def,
        BodyType,
    },
    world::World,
};

pub fn mesh_drop(w: &mut World) {
    let mut bd = default_body_def();
    let mut sd = default_shape_def();
    let ground = create_body(w, &bd);
    let mesh = create_wave_mesh(120, 120, 1., 0.5, 0.1, 0.2).unwrap();
    create_mesh_shape(w, ground, &sd, &mesh, VEC3_ONE);
    bd.type_ = BodyType::Dynamic;
    sd.base_material.rolling_resistance = 0.1;
    sd.filter.category_bits = 2;
    sd.filter.mask_bits = 1;
    let mut rng = XorShift32::with_seed(3963634789);
    let count = if cfg!(debug_assertions) { 20 } else { 100 };
    let spacing = 100. / count as f32;
    let offset = 0.5 * spacing * (1. - count as f32);
    let hull = make_box_hull(0.02, 0.2, 0.04);
    for i in 0..count {
        for j in 0..count {
            bd.position = pos(offset + spacing * i as f32, 5., offset + spacing * j as f32);
            bd.linear_velocity = rng.vec3(-VEC3_ONE, VEC3_ONE);
            bd.angular_velocity = rng.vec3(-5. * VEC3_ONE, 5. * VEC3_ONE);
            let b = create_body(w, &bd);
            create_hull_shape(w, b, &sd, &hull.base);
        }
    }
}

const BASE: i32 = if cfg!(debug_assertions) { 8 } else { 20 };
pub fn sleep(w: &mut World) {
    let width = BASE as f32;
    let span = (width + 4.) * 9.;
    let mut bd = default_body_def();
    bd.position.y = -1.;
    let sd = default_shape_def();
    block(w, &bd, &sd, [span / 2. + width, 1., 4.]);
    bd.type_ = BodyType::Dynamic;
    bd.sleep_threshold = 1.;
    for pile in 0..10 {
        let start = -0.5 * span + pile as f32 * (width + 4.) - 0.5 * width;
        for i in 0..BASE {
            for j in i..BASE {
                bd.position = pos(
                    start + 0.5 * (i + 1) as f32 + (j - i) as f32,
                    i as f32 + 0.5,
                    0.,
                );
                block(w, &bd, &sd, [0.5; 3]);
            }
        }
    }
}
pub fn wake_one(w: &mut World) {
    for pile in 0..10 {
        let index = 1 + pile * (BASE * (BASE + 1) / 2);
        let a = make_body_id(w, index);
        if !body_is_awake(w, a) {
            let mut def = default_filter_joint_def();
            def.base.body_id_a = a;
            def.base.body_id_b = make_body_id(w, index + BASE);
            let joint = create_filter_joint(w, &def);
            destroy_joint(w, joint, true);
            break;
        }
    }
}
pub fn spinner(w: &mut World) {
    let mut mesh = MeshDef {
        identify_edges: true,
        ..Default::default()
    };
    for i in 0..90 {
        let cs = compute_cos_sin(std::f32::consts::TAU * i as f32 / 90.);
        for z in [-1., 1.] {
            mesh.vertices.push(Vec3 {
                x: 12. * cs.cosine,
                y: 12. * cs.sine + 12.,
                z,
            });
        }
        let a = 2 * i;
        let b = 2 * ((i + 1) % 90);
        mesh.indices
            .extend([a, a + 1, b + 1, a, b + 1, b, 180, a, b, 181, b + 1, a + 1]);
    }
    for z in [-1., 1.] {
        mesh.vertices.push(Vec3 { x: 0., y: 12., z });
    }
    let mut bd = default_body_def();
    let mut sd = default_shape_def();
    let ground = create_body(w, &bd);
    sd.base_material.friction = 0.1;
    create_mesh_shape(w, ground, &sd, &create_mesh(&mesh, None).unwrap(), VEC3_ONE);
    bd.type_ = BodyType::Dynamic;
    bd.position.y = 6.;
    bd.enable_sleep = false;
    let paddle = create_body(w, &bd);
    sd.base_material.friction = 0.;
    create_hull_shape(w, paddle, &sd, &make_box_hull(0.3, 6.1, 1.1).base);
    let mut joint = default_revolute_joint_def();
    joint.base.body_id_a = ground;
    joint.base.body_id_b = paddle;
    joint.base.local_frame_a.p.y = 6.;
    joint.enable_motor = true;
    joint.motor_speed = 8.;
    joint.max_motor_torque = f32::MAX;
    create_revolute_joint(w, &joint);
    sd.base_material.friction = 0.1;
    sd.base_material.restitution = 0.1;
    sd.density = 0.25;
    bd.enable_sleep = true;
    let limit = 44f32.sqrt() - 1.1;
    let (mut x, mut y, mut z) = (-limit, 2., -0.6);
    for _ in 0..if cfg!(debug_assertions) { 500 } else { 1500 } {
        bd.position = pos(x, y, z);
        let b = create_body(w, &bd);
        create_sphere_shape(
            w,
            b,
            &sd,
            &Sphere {
                center: VEC3_ZERO,
                radius: 0.2,
            },
        );
        z += 0.55;
        if z > 0.6 {
            z = -0.6;
            x += 0.55;
            if x > limit {
                x = -limit;
                y += 0.55;
            }
        }
    }
}
