//! Default scenes from Box3D samples/sample_restitution.cpp (MIT, Erin Catto).
use crate::sim_demo::{add_ground, new_sim, stop_recording_if_any, SimBody, SIM};
use box3d_rust::{
    body::create_body,
    hull::make_box_hull,
    math_functions::{make_quat_from_axis_angle, Pos, VEC3_AXIS_Z, VEC3_ZERO},
    shape::{create_hull_shape, create_sphere_shape},
    types::{default_body_def, default_shape_def, BodyType},
    world::world_set_gravity,
};

#[derive(Clone, Copy, PartialEq)]
pub enum Bounce {
    Varying,
    Box,
    Sphere,
    Stack,
    Propagation,
    Flat,
    Rotated,
    Pair,
    Spheres,
    Impulse,
}

pub fn restitution(scene: Bounce) -> u32 {
    use Bounce::*;
    let mut sim = new_sim();
    let ground = match scene {
        Varying => 50.,
        Box | Sphere => 4.,
        Rotated => 25.,
        Pair => 10.,
        Spheres => 20.,
        _ => 40.,
    };
    add_ground(&mut sim, ground);
    if matches!(scene, Stack | Flat) {
        world_set_gravity(&mut sim.world, VEC3_ZERO);
    }
    let mut spawn = |round: bool, x: f32, y: f32, vy: f32, bounce: f32, angle: f32| {
        let mut bd = default_body_def();
        bd.type_ = BodyType::Dynamic;
        bd.position = Pos {
            x: x as _,
            y: y as _,
            z: 0.,
        };
        bd.linear_velocity.y = vy;
        bd.rotation = make_quat_from_axis_angle(VEC3_AXIS_Z, angle);
        bd.enable_sleep = !matches!(scene, Stack | Propagation | Flat | Impulse);
        if matches!(scene, Box | Sphere) {
            bd.safety_factor = 0.01;
        }
        let id = create_body(&mut sim.world, &bd);
        let mut sd = default_shape_def();
        sd.base_material.restitution = bounce;
        if !matches!(scene, Propagation | Pair | Spheres) {
            sd.base_material.friction = 0.;
        }
        if matches!(scene, Varying | Box | Sphere | Flat | Spheres) {
            sd.density = 1.;
        }
        if scene == Rotated {
            sd.filter.group_index = -1;
        }
        sd.enable_hit_events = matches!(scene, Box | Sphere | Flat | Impulse) || vy < 0.;
        let dims = if scene == Flat {
            [1., 0.25, 1.]
        } else {
            [0.5; 3]
        };
        if round {
            create_sphere_shape(
                &mut sim.world,
                id,
                &sd,
                &box3d_rust::geometry::Sphere {
                    center: VEC3_ZERO,
                    radius: 0.5,
                },
            );
        } else {
            create_hull_shape(
                &mut sim.world,
                id,
                &sd,
                &make_box_hull(dims[0], dims[1], dims[2]).base,
            );
        }
        sim.bodies.push(SimBody {
            body_index: id.index1 - 1,
            half_extents: dims,
            kind: round as u8,
            local: None,
        });
    };
    match scene {
        Varying => {
            for i in 0..40 {
                spawn(true, 2. * i as f32 - 39., 40., 0., i as f32 / 39., 0.);
            }
        }
        Box => spawn(false, 0., 5., 0., 1., 0.),
        Sphere => spawn(true, 0., 10., 0., 1., 0.),
        Stack => {
            for y in [0.5, 1.5] {
                spawn(true, 0., y, 0., 0., 0.);
            }
            spawn(true, 0., 2.5 + 5. / 120., -5., 1., 0.);
        }
        Propagation => {
            for i in 0..3 {
                let x = 4. * (i as f32 - 1.);
                for j in 0..i {
                    spawn(false, x, 0.5 + j as f32, 0., 0., 0.);
                }
                spawn(true, x, 5.5 + i as f32, 0., 0.9, 0.);
            }
        }
        Flat => spawn(false, 0., 0.25 + 5. / 120., -5., 0.9, 0.),
        Rotated => {
            for i in 0..12 {
                spawn(
                    false,
                    2. * i as f32 - 11.,
                    10.,
                    0.,
                    0.9,
                    i as f32 * std::f32::consts::FRAC_PI_2 / 12.,
                );
            }
        }
        Pair => {
            spawn(false, 0., 0.5, 0., 0.9, 0.);
            spawn(false, 0.1, 6., 0., 0.9, 0.);
        }
        Spheres => {
            for i in 0..10 {
                for y in [1., 4.] {
                    spawn(true, 2. * i as f32 - 9., y, 0., i as f32 / 9., 0.);
                }
            }
        }
        Impulse => spawn(true, 0., 20.5, 0., 0.5, 0.),
    }
    let count = sim.bodies.len();
    SIM.with(|cell| {
        if let Some(prev) = cell.replace(Some(sim)).as_mut() {
            stop_recording_if_any(prev);
        }
    });
    count as u32
}
