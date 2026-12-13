//! Raycast Vehicle and Wagon. Adapted from sample_issues.cpp and shared/wagon.c (MIT).
use super::regressions::{block, pos};
use box3d_rust::{
    body::*, distance::make_proxy, hull::make_transformed_box_hull, id::*, joint::*,
    math_functions::*, shape::*, types::*, world::*,
};
use std::{
    cell::RefCell,
    f32::consts::{FRAC_PI_2, TAU},
};
struct Wheel {
    mount: Vec3,
    radius: f32,
    support: BodyId,
    joint: JointId,
    drop: f32,
    heading: Quat,
    spin: f32,
}
struct Vehicle {
    body: BodyId,
    wheels: Vec<Wheel>,
    wagon: bool,
    steer: f32,
}
thread_local! {static VEHICLE:RefCell<Option<Vehicle>>=const{RefCell::new(None)};}
pub fn build(w: &mut World, wagon: bool) {
    let mut bd = default_body_def();
    let mut sd = default_shape_def();
    for (x, y, angle, size) in [
        (16., 0.45, 0.16, 6.),
        (25., 0.46, 0., 3.),
        (34., 0.45, -0.16, 6.),
    ] {
        bd.position = pos(x, y, 0.);
        bd.rotation = make_quat_from_axis_angle(VEC3_AXIS_Z, angle);
        block(w, &bd, &sd, [size, 0.5, 4.]);
    }
    if wagon {
        for i in 0..14 {
            bd.position = pos(-7. + i as f32 * 1.3, 0., -8.);
            bd.rotation = QUAT_IDENTITY;
            block(w, &bd, &sd, [0.25, 0.08 + 0.02 * (i % 4) as f32, 3.]);
        }
    }
    bd.type_ = BodyType::Dynamic;
    bd.rotation = QUAT_IDENTITY;
    bd.enable_sleep = false;
    bd.position.y = if wagon { 0.1 } else { 1.2 };
    bd.position.x = 0.;
    bd.position.z = 0.;
    let body = create_body(w, &bd);
    sd.filter.category_bits = 2;
    if wagon {
        sd.density = 700. / (2.85 * 1.18 * 1.6);
        create_hull_shape(
            w,
            body,
            &sd,
            &make_transformed_box_hull(
                1.425,
                0.59,
                0.8,
                Transform::new(Vec3::new(-0.175, 1.16, 0.), QUAT_IDENTITY),
            )
            .base,
        );
        sd.density = 100. / (1.75 * 0.55 * 0.65);
        create_hull_shape(
            w,
            body,
            &sd,
            &make_transformed_box_hull(
                0.875,
                0.275,
                0.325,
                Transform::new(Vec3::new(2.125, 1.475, 0.), QUAT_IDENTITY),
            )
            .base,
        );
    } else {
        sd.density = 130.;
        create_hull_shape(
            w,
            body,
            &sd,
            &box3d_rust::hull::make_box_hull(2.2, 0.7, 0.9).base,
        );
    }
    let mut wheels = vec![];
    for sign in [-1., 1.] {
        for side in [-1., 1.] {
            let radius = if !wagon {
                0.35
            } else if sign > 0. {
                0.45
            } else {
                0.55
            };
            let mount = if wagon {
                Vec3::new(sign * 1.1, radius + 0.2, 0.725 * side)
            } else {
                Vec3::new(sign * 1.65, -0.3, 0.9 * side)
            };
            wheels.push(Wheel {
                mount,
                radius,
                support: NULL_BODY_ID,
                joint: NULL_JOINT_ID,
                drop: if wagon { 0.2 } else { 0.3 },
                spin: 0.,
                heading: QUAT_IDENTITY,
            });
        }
    }
    VEHICLE.with(|cell| {
        cell.replace(Some(Vehicle {
            body,
            wheels,
            wagon,
            steer: 0.,
        }))
    });
}
pub fn vehicle_position(w: &World) -> Vec3 {
    VEHICLE.with(|cell| {
        sub_pos(
            body_get_position(w, cell.borrow().as_ref().unwrap().body),
            POS_ZERO,
        )
    })
}
pub fn vehicle_wheels(w: &World) -> Vec<(Transform, f32, f32)> {
    VEHICLE.with(|cell| {
        let v = cell.borrow();
        let v = v.as_ref().unwrap();
        let t = body_get_transform(w, v.body);
        v.wheels
            .iter()
            .map(|wheel| {
                let drop = if wheel.joint == NULL_JOINT_ID {
                    wheel.drop
                } else {
                    tire_joint_get_suspension_length(w, wheel.joint)
                };
                let center = transform_world_point(t, wheel.mount - drop * VEC3_AXIS_Y);
                let rotation = mul_quat(
                    t.q,
                    mul_quat(
                        wheel.heading,
                        make_quat_from_axis_angle(VEC3_AXIS_Z, wheel.spin),
                    ),
                );
                (
                    Transform::new(sub_pos(center, POS_ZERO), rotation),
                    wheel.radius,
                    if v.wagon { 0.04 } else { 0.125 },
                )
            })
            .collect()
    })
}
pub fn drive_vehicle(w: &mut World, steer: f32, throttle: f32, brake: bool) {
    VEHICLE.with(|cell| {
        let mut v = cell.borrow_mut();
        let v = v.as_mut().unwrap();
        let b = v.body;
        let t = body_get_transform(w, b);
        let up = rotate_vector(t.q, VEC3_AXIS_Y);
        let forward = rotate_vector(t.q, VEC3_AXIS_X);
        let speed = dot(body_get_linear_velocity(w, b), forward);
        let mass = body_get_mass(w, b);
        let share = mass * 0.25;
        let mut filter = default_query_filter();
        filter.mask_bits &= !2;
        let max_steer = if v.wagon {
            (3.43 * 2.2 / (speed * speed + 0.01)).atan().min(0.7)
        } else {
            0.15 * std::f32::consts::PI
        };
        v.steer += (-steer * max_steer - v.steer).clamp(-0.025, 0.025);
        let acceleration = if brake {
            (-speed * 60.).clamp(-8., 8.)
        } else {
            5. * throttle
        };
        if v.wagon && throttle != 0. && !brake {
            let heading = rotate_vector(make_quat_from_axis_angle(up, v.steer), forward);
            let draft = ((if throttle > 0. { 7. } else { -1. }) - speed) * 5.;
            let hitch = transform_world_point(t, Vec3::new(1.1, 0.8, 0.));
            body_apply_force(w, b, mass * draft.clamp(-1.5, 2.) * heading, hitch, true);
        }
        for wheel in &mut v.wheels {
            let angle = if wheel.mount.x > 0. { v.steer } else { 0. };
            wheel.heading = make_quat_from_axis_angle(VEC3_AXIS_Y, angle);
            let mount = transform_world_point(t, wheel.mount);
            if v.wagon {
                let mut hit = None;
                let points: Vec<_> = (0..16)
                    .map(|i| {
                        let (s, c) = (TAU * i as f32 / 16.).sin_cos();
                        rotate_vector(
                            mul_quat(t.q, wheel.heading),
                            (wheel.radius - 0.04) * Vec3::new(c, s, 0.),
                        )
                    })
                    .collect();
                let proxy = make_proxy(&points, 0.04);
                world_cast_shape_static(
                    w,
                    offset_pos(mount, 0.3 * up),
                    &proxy,
                    -0.6 * up,
                    &filter,
                    |id, p, n, f, _, _, _| {
                        if dot(n, up) < 0.087 {
                            return -1.;
                        }
                        hit = Some((shape_get_body(w, id), p, n));
                        f
                    },
                );
                if hit.map(|h| h.0) != Some(wheel.support) && wheel.joint != NULL_JOINT_ID {
                    destroy_joint(w, wheel.joint, true);
                    wheel.joint = NULL_JOINT_ID;
                }
                if let Some((support, p, n)) = hit {
                    let frame = Transform::new(
                        wheel.mount,
                        mul_quat(
                            wheel.heading,
                            make_quat_from_axis_angle(VEC3_AXIS_Z, FRAC_PI_2),
                        ),
                    );
                    let point = body_get_local_point(w, support, p);
                    if wheel.joint == NULL_JOINT_ID {
                        let mut d = default_tire_joint_def();
                        d.base.body_id_a = support;
                        d.base.body_id_b = b;
                        d.base.collide_connected = true;
                        d.base.local_frame_a.p = point;
                        d.base.local_frame_b = frame;
                        d.normal = n;
                        d.radius = wheel.radius;
                        d.half_width = 0.04;
                        d.max_suspension_length = 0.2;
                        d.rest_length = 0.3;
                        d.suspension_damping_ratio = 1.;
                        d.bump_damping_ratio = 0.15;
                        d.max_suspension_force = mass * 9.8;
                        d.bump_stop_hertz = 5.;
                        d.lateral_friction = 0.55;
                        d.rolling_friction = 0.55;
                        wheel.joint = create_tire_joint(w, &d);
                        wheel.support = support;
                    } else {
                        tire_joint_set_contact(
                            w,
                            wheel.joint,
                            point,
                            body_get_local_vector(w, support, n),
                        );
                        joint_set_local_frame_b(w, wheel.joint, frame);
                    }
                    tire_joint_set_brake_force(
                        w,
                        wheel.joint,
                        if brake { share * 4.9 } else { 0. },
                    );
                    if !brake {
                        wheel.spin -= speed / (60. * wheel.radius);
                    }
                }
            } else {
                let hit = world_cast_ray_closest(w, mount, -0.65 * up, &filter);
                wheel.drop = 0.3;
                if !hit.hit {
                    continue;
                }
                wheel.drop = hit.fraction * 0.65 - wheel.radius;
                let omega = TAU * 1.5;
                let compression = (1. - hit.fraction) * 0.65;
                let rate = -dot(body_get_world_point_velocity(w, b, mount), up);
                let load =
                    (share * omega * omega * compression + 0.9 * share * omega * rate).max(0.);
                let heading = rotate_vector(make_quat_from_axis_angle(up, angle), forward);
                let rolling = normalize(heading - dot(heading, hit.normal) * hit.normal);
                let lateral = cross(hit.normal, rolling);
                let velocity = body_get_world_point_velocity(w, b, hit.point);
                wheel.spin -= dot(velocity, rolling) / (60. * wheel.radius);
                let force = share * acceleration * dot(forward, rolling) * rolling
                    - 60. * share * dot(velocity, lateral) * lateral;
                let friction = if length(force) > load {
                    load * normalize(force)
                } else {
                    force
                };
                body_apply_force(w, b, load * hit.normal + friction, hit.point, true);
            }
        }
    });
}
