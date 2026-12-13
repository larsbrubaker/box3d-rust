//! Default setups from sample_issues.cpp and sample_bodies.cpp (MIT, Erin Catto).
use crate::sim_demo::{add_ground, new_sim, stop_recording_if_any, with_sim, SIM};
use box3d_rust::{
    body::{
        body_get_mass_data, body_set_angular_velocity, body_set_awake, body_set_linear_velocity,
        body_set_mass_data, create_body, make_body_id,
    },
    geometry::{Capsule, Sphere},
    height_field::create_grid,
    hull::{create_cylinder, make_box_hull, make_transformed_box_hull},
    math_functions::{
        cross, make_quat_from_axis_angle, offset_pos, rotate_vector, Pos, Transform, Vec3,
        POS_ZERO, QUAT_IDENTITY, VEC3_AXIS_X, VEC3_AXIS_Y, VEC3_AXIS_Z, VEC3_ONE, VEC3_ZERO,
    },
    shape::{
        create_capsule_shape, create_height_field_shape, create_hull_shape, create_sphere_shape,
    },
    types::{default_body_def, default_shape_def, BodyDef, BodyType, ShapeDef},
    world::{world_set_gravity, World},
};
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Regression {
    Circuit,
    Crest,
    Diagonal,
    Fine,
    Peak,
    Saddle,
    Scenarios,
    Village,
    Contact,
    Raycast,
    Wagon,
    Spin,
    Fold,
    Hinge,
    Bricard,
    Locks,
    FarLocks,
    Slab,
    Deck,
    Bollard,
    MotorFrame,
    Spinner,
    Sleep,
    Drop,
    Safety,
    Wedge,
    Plate,
    Offset,
    Huge,
    Height,
    Turning,
    Locked,
    Wall,
    Load,
}
pub(super) fn pos(x: f32, y: f32, z: f32) -> Pos {
    Pos {
        x: x as _,
        y: y as _,
        z: z as _,
    }
}
pub(super) fn block(w: &mut World, bd: &BodyDef, sd: &ShapeDef, [x, y, z]: [f32; 3]) {
    let b = create_body(w, bd);
    create_hull_shape(w, b, sd, &make_box_hull(x, y, z).base);
}
pub fn regression(scene: Regression) -> u32 {
    regression_variant(scene, 0, 0)
}
pub fn regression_variant(scene: Regression, terrain: usize, probe: usize) -> u32 {
    use Regression::*;
    let mut sim = new_sim();
    if matches!(scene, Contact | Raycast | Wagon) {
        add_ground(&mut sim, if scene == Wagon { 200. } else { 80. });
    }
    if matches!(scene, Spin | Offset | Locked | Huge | Safety) {
        add_ground(&mut sim, if scene == Huge { 400. } else { 20. });
    }
    let w = &mut sim.world;
    let mut bd = default_body_def();
    let mut sd = default_shape_def();
    match scene {
        Scenarios => super::scenarios::build(w, terrain, probe),
        Circuit | Crest | Diagonal | Fine | Peak | Saddle => super::ghost::build(w, scene),
        Contact => super::contact::build(w),
        Village => super::village::build(w),
        Raycast | Wagon => super::vehicles::build(w, scene == Wagon),
        Wedge => super::wedge::build(w),
        Safety => {
            bd.type_ = BodyType::Dynamic;
            bd.position.y = 0.8;
            bd.safety_factor = 0.1;
            block(w, &bd, &sd, [0.5; 3]);
        }
        Plate => {
            sd.base_material.friction = 0.;
            bd.position = pos(0., 1., -1.);
            let hull = create_body(w, &bd);
            let offset = -0.0125 * VEC3_AXIS_Y;
            create_hull_shape(
                w,
                hull,
                &sd,
                &make_transformed_box_hull(
                    5.,
                    0.0125,
                    0.5,
                    Transform {
                        p: offset,
                        q: QUAT_IDENTITY,
                    },
                )
                .base,
            );
            bd.position.z = 1.;
            let mesh = create_body(w, &bd);
            let plate = box3d_rust::mesh::create_box_mesh(
                offset,
                Vec3 {
                    x: 5.,
                    y: 0.0125,
                    z: 0.5,
                },
                true,
            )
            .unwrap();
            box3d_rust::shape::create_mesh_shape(w, mesh, &sd, &plate, VEC3_ONE);
            bd.type_ = BodyType::Dynamic;
            bd.is_bullet = true;
            bd.enable_sleep = false;
            bd.linear_velocity = Vec3 {
                x: 30.,
                y: -300.,
                z: 0.,
            };
            for z in [-1., 1.] {
                bd.position = pos(-4., 3., z);
                let b = create_body(w, &bd);
                create_sphere_shape(
                    w,
                    b,
                    &sd,
                    &Sphere {
                        center: VEC3_ZERO,
                        radius: 0.01,
                    },
                );
            }
        }
        Spinner => super::benchmarks::spinner(w),
        Sleep => super::benchmarks::sleep(w),
        Drop => super::benchmarks::mesh_drop(w),
        Fold | Hinge | Bricard | Locks | FarLocks | Slab | Deck | Bollard | MotorFrame => {
            super::mechanisms::build(w, scene)
        }
        Spin => {
            bd.type_ = BodyType::Dynamic;
            bd.rotation = make_quat_from_axis_angle(VEC3_AXIS_Z, 15f32.to_radians());
            let axis = rotate_vector(bd.rotation, VEC3_AXIS_Y);
            bd.position = offset_pos(pos(0., 0.2, 0.), 2. * axis);
            bd.angular_velocity = 20. * axis;
            let b = create_body(w, &bd);
            create_capsule_shape(
                w,
                b,
                &sd,
                &Capsule {
                    center1: -2. * VEC3_AXIS_Y,
                    center2: 2. * VEC3_AXIS_Y,
                    radius: 0.2,
                },
            );
        }
        Offset => {
            bd.type_ = BodyType::Kinematic;
            bd.position.y = 3.;
            let b = create_body(w, &bd);
            let offset = Vec3 {
                x: 0.5,
                y: 0.5,
                z: 1.,
            };
            let hull = make_transformed_box_hull(
                0.5,
                0.5,
                1.,
                Transform {
                    p: offset,
                    q: QUAT_IDENTITY,
                },
            );
            create_hull_shape(w, b, &sd, &hull.base);
            let mut mass = body_get_mass_data(w, b);
            mass.center = offset;
            body_set_mass_data(w, b, mass);
            body_set_angular_velocity(
                w,
                b,
                Vec3 {
                    x: 1.,
                    y: -1.,
                    z: 2.,
                },
            );
        }
        Huge => {
            bd.type_ = BodyType::Dynamic;
            bd.position.y = 100.;
            bd.rotation = make_quat_from_axis_angle(VEC3_AXIS_Z, 0.2);
            block(w, &bd, &sd, [100.; 3]);
        }
        Height => {
            let b = create_body(w, &bd);
            create_height_field_shape(w, b, &sd, &create_grid(100, 100, VEC3_ONE, false));
            bd.type_ = BodyType::Dynamic;
            bd.position = pos(50., 20., 50.);
            bd.rotation = make_quat_from_axis_angle(VEC3_AXIS_X, std::f32::consts::FRAC_PI_4);
            let b = create_body(w, &bd);
            create_hull_shape(w, b, &sd, &create_cylinder(20., 5., -10., 24).unwrap());
        }
        Turning => {
            bd.type_ = BodyType::Kinematic;
            bd.angular_velocity.y = 0.12;
            bd.enable_contact_recycling = false;
            block(w, &bd, &sd, [4., 0.25, 1.5]);
            bd.type_ = BodyType::Dynamic;
            bd.enable_sleep = false;
            sd.density = 200.;
            for x in [-1.75, 1.75] {
                let start = Vec3 { x, y: 0.5, z: 0. };
                bd.position = offset_pos(POS_ZERO, start);
                bd.linear_velocity = cross(bd.angular_velocity, start);
                bd.enable_contact_recycling = x < 0.;
                block(w, &bd, &sd, [0.25; 3]);
            }
        }
        Locked => {
            world_set_gravity(w, -20. * VEC3_AXIS_Y);
            for x in [-3., 3.] {
                let mut platform = default_body_def();
                platform.position = pos(x, 2., 0.);
                platform.gravity_scale = 0.;
                platform.enable_sleep = false;
                if x > 0. {
                    platform.type_ = BodyType::Dynamic;
                }
                sd.density = 2.5;
                block(w, &platform, &sd, [2., 0.05, 0.5]);
                if x > 0. {
                    super::mechanisms::lock(
                        w,
                        make_body_id(w, 0),
                        make_body_id(w, w.bodies.len() as i32 - 1),
                        VEC3_ZERO,
                        [true; 4],
                    );
                }
                bd.type_ = BodyType::Dynamic;
                bd.enable_sleep = false;
                bd.position = pos(x, 2.65, 0.);
                let b = create_body(w, &bd);
                sd.density = 60. / std::f32::consts::PI;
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
        Wall => {
            world_set_gravity(w, VEC3_ZERO);
            bd.position.y = 1.5;
            block(w, &bd, &sd, [0.1, 1.5, 2.]);
            bd.type_ = BodyType::Dynamic;
            bd.position.x = 0.2;
            bd.enable_sleep = false;
            bd.motion_locks.linear_y = true;
            bd.motion_locks.angular_x = true;
            bd.motion_locks.angular_z = true;
            sd.base_material.friction = 0.;
            block(w, &bd, &sd, [0.5; 3]);
        }
        Load => {
            bd.position = pos(-4.25, 4., 0.);
            block(w, &bd, &sd, [0.25, 4., 3.]);
            bd.position = pos(0., 2., 0.);
            sd.enable_hit_events = true;
            block(w, &bd, &sd, [4., 1., 2.]);
            bd.type_ = BodyType::Dynamic;
            bd.position = pos(1.5, 3.15, 0.);
            sd.density = 1000.;
            block(w, &bd, &sd, [1.5, 0.15, 1.]);
        }
    }
    let count = w.shapes.len();
    SIM.with(|cell| {
        if let Some(prev) = cell.replace(Some(sim)).as_mut() {
            stop_recording_if_any(prev);
        }
    });
    count as u32
}
pub fn before_regression_step(scene: Regression, step: u64) {
    with_sim(|sim| {
        let w = &mut sim.world;
        if scene == Regression::Plate && step > 0 && step % 60 == 0 {
            for (i, z) in [(2, -1.), (3, 1.)] {
                let b = make_body_id(w, i);
                box3d_rust::body::body_set_transform(w, b, pos(-4., 3., z), QUAT_IDENTITY);
                body_set_linear_velocity(
                    w,
                    b,
                    Vec3 {
                        x: 30.,
                        y: -300.,
                        z: 0.,
                    },
                );
                body_set_angular_velocity(w, b, VEC3_ZERO);
            }
        }
        if scene == Regression::Circuit && step > 0 && step < 1800 && step % 15 == 0 {
            super::ghost::spawn(w, step / 15);
        }
        if scene == Regression::Contact {
            super::contact::step(w, step);
        }
        super::mechanisms::step(w, scene, step);
        if scene == Regression::Sleep {
            super::benchmarks::wake_one(w);
        }
        if scene == Regression::Wall {
            let b = make_body_id(w, 1);
            body_set_linear_velocity(w, b, VEC3_ZERO);
            body_set_angular_velocity(w, b, VEC3_ZERO);
        }
        if scene == Regression::Load && step == 10 {
            let plate = make_body_id(w, 2);
            body_set_awake(w, plate, false);
            let mut bd = default_body_def();
            bd.type_ = BodyType::Dynamic;
            bd.position = pos(1.5, 7.3, 0.);
            let mut sd = default_shape_def();
            sd.density = 1000.;
            sd.enable_hit_events = true;
            block(w, &bd, &sd, [1.; 3]);
        }
    });
}
