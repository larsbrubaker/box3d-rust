//! Box3D sample_joint, sample_world, sample_issues and sample_robustness.
//! SPDX-FileCopyrightText: 2026 Erin Catto
//! SPDX-License-Identifier: MIT
use super::regressions::{pos, Regression};
use box3d_rust::{
    body::*,
    geometry::{Capsule, Sphere},
    hull::*,
    id::BodyId,
    joint::*,
    math_functions::*,
    shape::*,
    types::*,
    world::{world_set_gravity, World},
};
fn cube(w: &mut World, bd: &BodyDef, sd: &ShapeDef, [x, y, z]: [f32; 3]) -> BodyId {
    let b = create_body(w, bd);
    create_hull_shape(w, b, sd, &make_box_hull(x, y, z).base);
    b
}
pub(super) fn lock(w: &mut World, a: BodyId, b: BodyId, anchor: Vec3, flags: [bool; 4]) {
    let mut d = default_motion_lock_joint_def();
    d.base.body_id_a = a;
    d.base.body_id_b = b;
    d.base.collide_connected = true;
    d.base.local_frame_b.p = anchor;
    d.base.local_frame_a.p = body_get_local_point(w, a, body_get_world_point(w, b, anchor));
    [
        d.lock_linear_x,
        d.lock_linear_y,
        d.lock_linear_z,
        d.lock_angular_xy,
    ] = flags;
    create_motion_lock_joint(w, &d);
}
pub fn locked_joints() -> u32 {
    let count = crate::joint_demo::structures::joint_reset_motion_locks();
    crate::joint_demo::with_state(|state| {
        let w = &mut state.world;
        let g = create_body(w, &default_body_def());
        for &b in &state.aux_bodies {
            lock(w, g, b, VEC3_ZERO, [true, true, true, false]);
        }
    });
    count
}
pub fn far_origin() -> Pos {
    let offset = if std::mem::size_of::<Pos>() == 24 {
        10000000.
    } else {
        0.
    };
    pos(offset, offset, offset)
}
pub fn build(w: &mut World, scene: Regression) {
    use Regression::*;
    let mut bd = default_body_def();
    let mut sd = default_shape_def();
    let mut hinge = default_revolute_joint_def();
    hinge.base.constraint_hertz = 240.;
    hinge.base.draw_scale = 0.5;
    hinge.max_motor_torque = 1000.;
    match scene {
        Fold | Hinge => {
            let fold = scene == Fold;
            if !fold {
                world_set_gravity(w, VEC3_ZERO);
            }
            bd.position.y = if fold { -1. } else { 1. };
            let mut prev = cube(w, &bd, &sd, if fold { [20., 1., 20.] } else { [1.; 3] });
            bd.type_ = BodyType::Dynamic;
            hinge.enable_motor = true;
            let q = compute_quat_between_unit_vectors(
                VEC3_AXIS_Z,
                if fold { VEC3_AXIS_Y } else { VEC3_AXIS_X },
            );
            hinge.base.local_frame_a.q = q;
            hinge.base.local_frame_b.q = q;
            hinge.base.local_frame_a.p = Vec3 {
                x: -2.,
                y: 1.,
                z: 0.,
            };
            let mut extent = 1.;
            let mut z = 0.;
            sd.density *= 2.;
            for i in 0..if fold { 6 } else { 5 } {
                let size = if fold {
                    bd.position = pos(0., 0.5 + i as f32, 0.);
                    hinge.base.local_frame_b.p = Vec3 {
                        x: if i % 2 == 0 { -2. } else { 2. },
                        y: -0.5,
                        z: 0.,
                    };
                    [2., 0.1, 0.25]
                } else {
                    z += extent;
                    hinge.base.local_frame_a.p = Vec3 {
                        x: 1.,
                        y: 0.,
                        z: extent,
                    };
                    extent *= 1.5;
                    z += extent;
                    bd.position = pos(2. * (i + 1) as f32, 1., z);
                    sd.density = 100. * (i + 1) as f32 / (8. * extent);
                    hinge.base.local_frame_b.p = Vec3 {
                        x: -1.,
                        y: 0.,
                        z: -extent,
                    };
                    hinge.base.draw_scale = 2.;
                    hinge.max_motor_torque = 1000000.;
                    hinge.motor_speed = 1.;
                    [1., 1., extent]
                };
                let b = cube(w, &bd, &sd, size);
                hinge.base.body_id_a = prev;
                hinge.base.body_id_b = b;
                create_revolute_joint(w, &hinge);
                hinge.base.local_frame_a.p = -hinge.base.local_frame_b.p;
                prev = b;
            }
        }
        Bricard => {
            bd.position.y = -1.;
            cube(w, &bd, &sd, [20., 1., 20.]);
            let [x, y, z] = [VEC3_AXIS_X, VEC3_AXIS_Y, VEC3_AXIS_Z];
            let v = [VEC3_ZERO, x, x + y, x + y + z, y + z, z].map(|p| 2. * p);
            let centers: [Vec3; 6] = std::array::from_fn(|i| 0.5 * (v[i] + v[(i + 1) % 6]));
            sd.filter.group_index = -1;
            let ids: [BodyId; 6] = std::array::from_fn(|i| {
                bd.type_ = if i == 0 {
                    BodyType::Static
                } else {
                    BodyType::Dynamic
                };
                bd.position = offset_pos(pos(-1., 4., -1.), centers[i]);
                let mut size = [0.1; 3];
                size[i % 3] = 1.1;
                cube(w, &bd, &sd, size)
            });
            for i in 0..6 {
                let prev = (i + 5) % 6;
                let q = compute_quat_between_unit_vectors(z, [y, z, x][i % 3]);
                hinge.base.body_id_a = ids[prev];
                hinge.base.body_id_b = ids[i];
                hinge.base.local_frame_a = Transform {
                    p: v[i] - centers[prev],
                    q,
                };
                hinge.base.local_frame_b = Transform {
                    p: v[i] - centers[i],
                    q,
                };
                create_revolute_joint(w, &hinge);
            }
        }
        MotorFrame => {
            bd.position.y = -1.;
            cube(w, &bd, &sd, [20., 1., 20.]);
            bd.type_ = BodyType::Kinematic;
            bd.rotation = compute_quat_between_unit_vectors(VEC3_AXIS_Y, VEC3_AXIS_X);
            bd.position.y = 2.;
            let neck = cube(w, &bd, &sd, [1.4, 0.3, 0.3]);
            bd.type_ = BodyType::Dynamic;
            bd.gravity_scale = 0.;
            bd.position.y = 4.;
            let head = cube(w, &bd, &sd, [0.5; 3]);
            create_hull_shape(
                w,
                head,
                &sd,
                &make_offset_box_hull(0.1, 0.1, 0.25, 0.75 * VEC3_AXIS_Z).base,
            );
            let mut d = default_spherical_joint_def();
            d.base.body_id_a = neck;
            d.base.body_id_b = head;
            d.base.local_frame_a.p.x = -2.;
            d.enable_motor = true;
            d.max_motor_torque = 1000.;
            d.motor_velocity = VEC3_AXIS_Z;
            create_spherical_joint(w, &d);
        }
        Bollard => {
            let anchor = create_body(w, &bd);
            let frame = make_quat_from_axis_angle(VEC3_AXIS_X, -0.5 * PI);
            let twist = (180f32 * (1. - 10. / 18.)).to_radians();
            bd.type_ = BodyType::Dynamic;
            bd.position = pos(-16.2, 0.15, 0.);
            bd.rotation = mul_quat(frame, make_quat_from_axis_angle(VEC3_AXIS_Z, twist));
            let b = create_body(w, &bd);
            sd.base_material.friction = 0.5;
            create_capsule_shape(
                w,
                b,
                &sd,
                &Capsule {
                    center1: VEC3_ZERO,
                    center2: 0.9 * VEC3_AXIS_Z,
                    radius: 0.15,
                },
            );
            let mut d = default_spherical_joint_def();
            d.base.body_id_a = anchor;
            d.base.body_id_b = b;
            d.base.local_frame_a = Transform {
                p: body_get_local_point(w, anchor, bd.position),
                q: frame,
            };
            d.enable_spring = true;
            d.hertz = 1.5;
            d.damping_ratio = 0.3;
            d.enable_twist_limit = true;
            d.lower_twist_angle = -twist;
            d.upper_twist_angle = twist;
            create_spherical_joint(w, &d);
        }
        Locks | FarLocks => {
            let far = scene == FarLocks;
            let a = if far {
                create_body(w, &bd)
            } else {
                bd.position.y = -1.;
                cube(w, &bd, &sd, [20., 1., 20.])
            };
            bd.type_ = BodyType::Dynamic;
            bd.enable_sleep = false;
            let flags = if far {
                [
                    [true, true, false, false],
                    [false, true, false, false],
                    [true, true, true, false],
                    [false, false, true, true],
                ]
            } else {
                [
                    [true, true, true, false],
                    [false, true, true, false],
                    [false, true, false, false],
                    [false, false, true, true],
                ]
            };
            for (i, f) in flags.into_iter().enumerate() {
                let anchor = if far && i == 2 {
                    0.5 * VEC3_ONE
                } else {
                    VEC3_ZERO
                };
                bd.position = if far {
                    offset_pos(far_origin(), (-6. + 4. * i as f32) * VEC3_AXIS_X - anchor)
                } else {
                    pos(-9. + 6. * i as f32, 4., 0.)
                };
                let b = cube(w, &bd, &sd, if far { [0.5; 3] } else { [1., 0.5, 0.25] });
                lock(w, a, b, anchor, f);
            }
            if !far {
                bd.position = pos(0., 8., 6.);
                let p = cube(w, &bd, &sd, [2., 0.05, 0.5]);
                lock(w, a, p, VEC3_ZERO, [true; 4]);
                bd.position.y = 9.;
                let b = create_body(w, &bd);
                create_sphere_shape(
                    w,
                    b,
                    &sd,
                    &Sphere {
                        center: VEC3_ZERO,
                        radius: 0.5,
                    },
                );
            }
        }
        Deck => {
            sd.base_material.friction = 1.;
            bd.type_ = BodyType::Kinematic;
            bd.enable_contact_recycling = false;
            cube(w, &bd, &sd, [2., 0.25, 10.]);
            bd.type_ = BodyType::Dynamic;
            bd.enable_sleep = false;
            for z in [8., -8.] {
                bd.position = pos(0., 0.75, z);
                bd.enable_contact_recycling = z > 0.;
                cube(w, &bd, &sd, [0.5; 3]);
            }
        }
        Slab => {
            let mut seed = 12345u32;
            let mut random = || {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                (seed >> 8) as f32 / 16777216.
            };
            let points: Vec<_> = (0..400)
                .map(|_| Vec3 {
                    x: random() * 10. - 5.,
                    y: (random() - 0.5) * 0.05,
                    z: random() * 10. - 5.,
                })
                .collect();
            let shape = create_hull(&points, 32).expect("slab hull");
            let b = create_body(w, &bd);
            create_hull_shape(w, b, &sd, &shape);
        }
        _ => unreachable!(),
    }
}
pub fn step(w: &mut World, scene: Regression, step: u64) {
    if scene == Regression::FarLocks {
        let push = 2. * cos(step as f32 / 60.);
        for i in 1..=4 {
            let b = make_body_id(w, i);
            body_apply_force_to_center(
                w,
                b,
                Vec3 {
                    x: push,
                    y: 0.,
                    z: -push,
                },
                true,
            );
        }
    } else if scene == Regression::Deck {
        let t = ((step + 1) as f32 / 60. - 1.).max(0.);
        let u = (t / 1.5).min(1.);
        let angle = u * u * (3. - 2. * u) * 8. * PI / 180. * sin(2. * PI * t / 6.);
        let b = make_body_id(w, 0);
        body_set_target_transform(
            w,
            b,
            WorldTransform {
                p: POS_ZERO,
                q: make_quat_from_axis_angle(VEC3_AXIS_X, angle),
            },
            1. / 60.,
            true,
        );
    }
}
