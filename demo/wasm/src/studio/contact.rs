//! Contact event collection game from sample_events.cpp (Erin Catto, MIT).
use super::{regressions::pos, XorShift32};
use box3d_rust::{
    body::*,
    geometry::{Capsule, Sphere},
    hull::make_transformed_box_hull,
    id::*,
    joint::*,
    math_functions::*,
    shape::*,
    types::*,
    world::*,
};
use std::cell::RefCell;
struct Game {
    player: BodyId,
    core: ShapeId,
    walls: BodyId,
    motor: JointId,
    items: Vec<BodyId>,
    rng: XorShift32,
}
thread_local! {static GAME:RefCell<Option<Game>>=const{RefCell::new(None)};}
fn piece(w: &mut World, b: BodyId, i: usize, xf: Transform, attached: bool) {
    let mut sd = default_shape_def();
    sd.enable_contact_events = attached;
    sd.base_material.restitution = if attached { 0. } else { 0.3 };
    if i % 3 == 0 {
        create_sphere_shape(
            w,
            b,
            &sd,
            &Sphere {
                center: xf.p,
                radius: 0.5,
            },
        );
    } else if i % 2 == 0 {
        create_capsule_shape(
            w,
            b,
            &sd,
            &Capsule {
                center1: transform_point(xf, -0.25 * VEC3_AXIS_Y),
                center2: transform_point(xf, 0.25 * VEC3_AXIS_Y),
                radius: 0.25,
            },
        );
    } else {
        create_hull_shape(
            w,
            b,
            &sd,
            &make_transformed_box_hull(0.4, 0.6, 0.5, xf).base,
        );
    }
}
impl Game {
    fn spawn(&mut self, w: &mut World) {
        let Some(i) = self.items.iter().position(|&b| b == NULL_BODY_ID) else {
            return;
        };
        let mut bd = default_body_def();
        bd.type_ = BodyType::Dynamic;
        bd.user_data = i as u64 + 1;
        let rng = &mut self.rng;
        bd.position = pos(
            rng.range(-78., 78.),
            rng.range(1., 6.),
            rng.range(-78., 78.),
        );
        bd.rotation =
            make_quat_from_axis_angle(normalize(rng.vec3(-VEC3_ONE, VEC3_ONE)), rng.range(-3., 3.));
        bd.linear_velocity = rng.vec3(-2. * VEC3_ONE, 2. * VEC3_ONE);
        bd.angular_velocity = rng.vec3(-VEC3_ONE, VEC3_ONE);
        let b = create_body(w, &bd);
        self.items[i] = b;
        piece(w, b, i + 1, Transform::new(VEC3_ZERO, QUAT_IDENTITY), false);
    }
}
pub fn build(w: &mut World) {
    let mut bd = default_body_def();
    let walls = create_body(w, &bd);
    for x in [-80., 80.] {
        for (p, s) in [
            (Vec3::new(x, 5., 0.), Vec3::new(0.5, 5., 80.)),
            (Vec3::new(0., 5., x), Vec3::new(80., 5., 0.5)),
        ] {
            create_hull_shape(
                w,
                walls,
                &default_shape_def(),
                &make_transformed_box_hull(s.x, s.y, s.z, Transform::new(p, QUAT_IDENTITY)).base,
            );
        }
    }
    bd.type_ = BodyType::Dynamic;
    bd.position.y = 1.;
    bd.angular_damping = 0.1;
    let player = create_body(w, &bd);
    let mut sd = default_shape_def();
    sd.enable_contact_events = true;
    sd.base_material.friction = 0.6;
    sd.base_material.rolling_resistance = 0.1;
    let core = create_sphere_shape(
        w,
        player,
        &sd,
        &Sphere {
            center: VEC3_ZERO,
            radius: 1.,
        },
    );
    let mut motor = default_motor_joint_def();
    motor.base.body_id_a = make_body_id(w, 0);
    motor.base.body_id_b = player;
    motor.base.collide_connected = true;
    motor.max_velocity_torque = 30000.;
    let motor = create_motor_joint(w, &motor);
    let mut game = Game {
        player,
        walls,
        core,
        motor,
        items: vec![NULL_BODY_ID; 200],
        rng: XorShift32::with_seed(12345),
    };
    for _ in 0..200 {
        game.spawn(w);
    }
    GAME.with(|cell| cell.replace(Some(game)));
}
pub fn drive(w: &mut World, x: f32, z: f32) {
    GAME.with(|cell| {
        let g = cell.borrow();
        let g = g.as_ref().unwrap();
        let axis = cross(VEC3_AXIS_Y, normalize(Vec3::new(x, 0., z)));
        motor_joint_set_angular_velocity(w, g.motor, 10. * axis);
        if x != 0. || z != 0. {
            joint_wake_bodies(w, g.motor);
        }
    });
}
pub fn step(w: &mut World, step: u64) {
    GAME.with(|cell| {
        let mut g = cell.borrow_mut();
        let g = g.as_mut().unwrap();
        let events = world_get_contact_events(w).begin_events.to_vec();
        for e in events {
            let (mut a, mut b) = (e.shape_id_a, e.shape_id_b);
            if !shape_is_valid(w, a) || !shape_is_valid(w, b) {
                continue;
            }
            if shape_get_body(w, a) != g.player {
                std::mem::swap(&mut a, &mut b);
            }
            if shape_get_body(w, a) != g.player {
                continue;
            }
            let other = shape_get_body(w, b);
            if other == g.walls && a != g.core {
                destroy_shape(w, a, true);
                continue;
            }
            let i = body_get_user_data(w, other) as usize;
            if i == 0 || g.items.get(i - 1) != Some(&other) {
                continue;
            }
            let xf = inv_mul_world_transforms(
                body_get_transform(w, g.player),
                body_get_transform(w, other),
            );
            piece(w, g.player, i, xf, true);
            destroy_body(w, other);
            g.items[i - 1] = NULL_BODY_ID;
        }
        if step % 30 == 0 {
            g.spawn(w);
        }
    });
}
