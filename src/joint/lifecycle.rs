// Joint creation from joint.c: the shared b3CreateJoint machinery, contact
// filtering helpers, and create_filter_joint (no per-type solve payload).
//
// The C b3CreateJoint returns a (b3Joint*, b3JointSim*) pair; the Rust port
// returns the raw joint index and callers re-fetch the sim through
// get_joint_sim, which also survives the solver-set merge that orphans the C
// pointer.
//
// When collideConnected is false, joint creation first destroys the existing
// contacts between the two bodies (upstream issue #117); new pairs are then
// blocked by should_bodies_collide.
//
// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

use super::{
    get_joint_full_id, get_joint_sim, make_joint_id, Joint, JointSim, JointType, JointUnion,
};
use crate::body::get_body_full_id;
use crate::constants::linear_slop;
use crate::core::NULL_INDEX;
use crate::id::JointId;
use crate::island::link_joint;
use crate::math_functions::{
    clamp_float, is_normalized, is_valid_float, is_valid_transform, is_valid_vec3, max_float,
    max_int, min_float, PI,
};
use crate::solver_set::{
    merge_solver_sets, wake_solver_set, AWAKE_SET, DISABLED_SET, FIRST_SLEEPING_SET, STATIC_SET,
};
use crate::types::{
    BodyType, DistanceJointDef, FilterJointDef, JointDef, MotorJointDef, MoverJointDef,
    ParallelJointDef, PogoJointDef, PrismaticJointDef, RevoluteJointDef, SphericalJointDef,
    WeldJointDef, WheelJointDef,
};
use crate::world::World;

/// (static b3DestroyContactsBetweenBodies)
pub(crate) fn destroy_contacts_between_bodies(world: &mut World, body_id_a: i32, body_id_b: i32) {
    // use the smaller of the two contact lists
    let (mut contact_key, other_body_id) = {
        let body_a = &world.bodies[body_id_a as usize];
        let body_b = &world.bodies[body_id_b as usize];
        if body_a.contact_count < body_b.contact_count {
            (body_a.head_contact_key, body_b.id)
        } else {
            (body_b.head_contact_key, body_a.id)
        }
    };

    // no need to wake bodies when a joint removes collision between them
    let wake_bodies = false;

    // destroy the contacts
    while contact_key != NULL_INDEX {
        let contact_id = contact_key >> 1;
        let edge_index = contact_key & 1;

        contact_key = world.contacts[contact_id as usize].edges[edge_index as usize].next_key;

        let other_edge_index = edge_index ^ 1;
        if world.contacts[contact_id as usize].edges[other_edge_index as usize].body_id
            == other_body_id
        {
            // Careful, this removes the contact from the current doubly linked
            // list
            crate::contact::destroy_contact(world, contact_id, wake_bodies);
        }
    }

    world.validate_solver_sets();
}

/// Shared joint creation. Returns the raw joint index; the per-type
/// constructors fill the payload through get_joint_sim. (static b3CreateJoint)
pub(crate) fn create_joint(world: &mut World, def: &JointDef, joint_type: JointType) -> i32 {
    debug_assert!(is_valid_transform(def.local_frame_a));
    debug_assert!(is_valid_transform(def.local_frame_b));
    debug_assert!(def.internal_value == crate::core::SECRET_COOKIE);
    debug_assert!(world.world_id == def.body_id_a.world0);
    debug_assert!(world.world_id == def.body_id_b.world0);
    debug_assert!(def.body_id_a != def.body_id_b);

    let body_id_a = get_body_full_id(world, def.body_id_a);
    let body_id_b = get_body_full_id(world, def.body_id_b);

    // If the joint prevents collisions, then destroy all contacts between attached bodies.
    // Do this first so world arrays are not disturbed in the following code.
    if !def.collide_connected {
        destroy_contacts_between_bodies(world, body_id_a, body_id_b);
    }

    let max_set_index = max_int(
        world.bodies[body_id_a as usize].set_index,
        world.bodies[body_id_b as usize].set_index,
    );

    // Create joint id and joint
    let joint_id = world.joint_id_pool.alloc_id();
    if joint_id == world.joints.len() as i32 {
        world.joints.push(Joint::default());
    }

    {
        let joint = &mut world.joints[joint_id as usize];
        joint.joint_id = joint_id;
        joint.user_data = def.user_data;
        joint.generation = joint.generation.wrapping_add(1);
        joint.set_index = NULL_INDEX;
        joint.color_index = NULL_INDEX;
        joint.local_index = NULL_INDEX;
        joint.island_id = NULL_INDEX;
        joint.island_index = NULL_INDEX;
        joint.draw_scale = def.draw_scale;
        joint.type_ = joint_type;
        joint.collide_connected = def.collide_connected;
    }

    // Doubly linked list on bodyA
    {
        let head_joint_key = world.bodies[body_id_a as usize].head_joint_key;
        {
            let joint = &mut world.joints[joint_id as usize];
            joint.edges[0].body_id = body_id_a;
            joint.edges[0].prev_key = NULL_INDEX;
            joint.edges[0].next_key = head_joint_key;
        }

        let key_a = joint_id << 1;
        if head_joint_key != NULL_INDEX {
            let head_joint = &mut world.joints[(head_joint_key >> 1) as usize];
            head_joint.edges[(head_joint_key & 1) as usize].prev_key = key_a;
        }
        let body_a = &mut world.bodies[body_id_a as usize];
        body_a.head_joint_key = key_a;
        body_a.joint_count += 1;
    }

    // Doubly linked list on bodyB
    {
        let head_joint_key = world.bodies[body_id_b as usize].head_joint_key;
        {
            let joint = &mut world.joints[joint_id as usize];
            joint.edges[1].body_id = body_id_b;
            joint.edges[1].prev_key = NULL_INDEX;
            joint.edges[1].next_key = head_joint_key;
        }

        let key_b = (joint_id << 1) | 1;
        if head_joint_key != NULL_INDEX {
            let head_joint = &mut world.joints[(head_joint_key >> 1) as usize];
            head_joint.edges[(head_joint_key & 1) as usize].prev_key = key_b;
        }
        let body_b = &mut world.bodies[body_id_b as usize];
        body_b.head_joint_key = key_b;
        body_b.joint_count += 1;
    }

    let set_a = world.bodies[body_id_a as usize].set_index;
    let set_b = world.bodies[body_id_b as usize].set_index;
    let type_a = world.bodies[body_id_a as usize].type_;
    let type_b = world.bodies[body_id_b as usize].type_;

    if set_a == DISABLED_SET || set_b == DISABLED_SET {
        // if either body is disabled, create in disabled set
        let local_index = world.solver_sets[DISABLED_SET as usize].joint_sims.len() as i32;
        {
            let joint = &mut world.joints[joint_id as usize];
            joint.set_index = DISABLED_SET;
            joint.local_index = local_index;
        }

        let joint_sim = JointSim {
            joint_id,
            body_id_a,
            body_id_b,
            type_: joint_type,
            union_: JointUnion::empty(joint_type),
            ..JointSim::default()
        };
        world.solver_sets[DISABLED_SET as usize]
            .joint_sims
            .push(joint_sim);
    } else if type_a != BodyType::Dynamic && type_b != BodyType::Dynamic {
        // joint is not attached to a dynamic body
        let local_index = world.solver_sets[STATIC_SET as usize].joint_sims.len() as i32;
        {
            let joint = &mut world.joints[joint_id as usize];
            joint.set_index = STATIC_SET;
            joint.local_index = local_index;
        }

        let joint_sim = JointSim {
            joint_id,
            body_id_a,
            body_id_b,
            type_: joint_type,
            union_: JointUnion::empty(joint_type),
            ..JointSim::default()
        };
        world.solver_sets[STATIC_SET as usize]
            .joint_sims
            .push(joint_sim);
    } else if set_a == AWAKE_SET || set_b == AWAKE_SET {
        // if either body is sleeping, wake it
        if max_set_index >= FIRST_SLEEPING_SET {
            wake_solver_set(world, max_set_index);
        }

        world.joints[joint_id as usize].set_index = AWAKE_SET;

        let (color_index, local_index) =
            crate::constraint_graph::create_joint_in_graph(world, joint_id);
        {
            let joint_sim = &mut world.constraint_graph.colors[color_index as usize].joint_sims
                [local_index as usize];
            joint_sim.joint_id = joint_id;
            joint_sim.body_id_a = body_id_a;
            joint_sim.body_id_b = body_id_b;
            joint_sim.type_ = joint_type;
            joint_sim.union_ = JointUnion::empty(joint_type);
        }
    } else {
        // joint connected between sleeping and/or static bodies
        debug_assert!(set_a >= FIRST_SLEEPING_SET || set_b >= FIRST_SLEEPING_SET);
        debug_assert!(set_a != STATIC_SET || set_b != STATIC_SET);

        // joint should go into the sleeping set (not static set)
        let set_index = max_set_index;

        let local_index = world.solver_sets[set_index as usize].joint_sims.len() as i32;
        {
            let joint = &mut world.joints[joint_id as usize];
            joint.set_index = set_index;
            joint.local_index = local_index;
        }

        let joint_sim = JointSim {
            joint_id,
            body_id_a,
            body_id_b,
            type_: joint_type,
            union_: JointUnion::empty(joint_type),
            ..JointSim::default()
        };
        world.solver_sets[set_index as usize]
            .joint_sims
            .push(joint_sim);

        if set_a != set_b && set_a >= FIRST_SLEEPING_SET && set_b >= FIRST_SLEEPING_SET {
            // merge sleeping sets. The C jointSim pointer is orphaned here;
            // the Rust port re-fetches through get_joint_sim below.
            merge_solver_sets(world, set_a, set_b);
            debug_assert!(
                world.bodies[body_id_a as usize].set_index
                    == world.bodies[body_id_b as usize].set_index
            );
        }
    }

    debug_assert!(is_valid_float(def.force_threshold) && def.force_threshold >= 0.0);
    debug_assert!(is_valid_float(def.torque_threshold) && def.torque_threshold >= 0.0);

    {
        let joint_sim = get_joint_sim(world, joint_id);
        joint_sim.local_frame_a = def.local_frame_a;
        joint_sim.local_frame_b = def.local_frame_b;
        joint_sim.type_ = joint_type;
        joint_sim.constraint_hertz = def.constraint_hertz;
        joint_sim.constraint_damping_ratio = def.constraint_damping_ratio;
        joint_sim.constraint_softness = crate::solver::Softness {
            bias_rate: 0.0,
            mass_scale: 1.0,
            impulse_scale: 0.0,
        };
        joint_sim.force_threshold = def.force_threshold;
        joint_sim.torque_threshold = def.torque_threshold;

        debug_assert!(joint_sim.joint_id == joint_id);
        debug_assert!(joint_sim.body_id_a == body_id_a);
        debug_assert!(joint_sim.body_id_b == body_id_b);
    }

    if world.joints[joint_id as usize].set_index > DISABLED_SET {
        // Add edge to island graph
        link_joint(world, joint_id);
    }

    world.validate_solver_sets();

    joint_id
}

pub(super) fn valid_base(world: &World, def: &JointDef) -> bool {
    def.internal_value == crate::core::SECRET_COOKIE
        && def.body_id_a != def.body_id_b
        && crate::body::body_is_valid(world, def.body_id_a)
        && crate::body::body_is_valid(world, def.body_id_b)
        && is_valid_transform(def.local_frame_a)
        && is_valid_transform(def.local_frame_b)
        && [
            def.constraint_hertz,
            def.constraint_damping_ratio,
            def.force_threshold,
            def.torque_threshold,
        ]
        .into_iter()
        .all(|v| v.is_finite() && v >= 0.)
}

/// (b3CreateFilterJoint)
pub fn create_filter_joint(world: &mut World, def: &FilterJointDef) -> JointId {
    if !valid_base(world, &def.base) {
        return crate::id::NULL_JOINT_ID;
    }
    debug_assert!(def.base.internal_value == crate::core::SECRET_COOKIE);
    debug_assert!(!world.locked);
    if world.locked {
        return crate::id::NULL_JOINT_ID;
    }

    let joint_id = create_joint(world, &def.base, JointType::Filter);
    let id = make_joint_id(world, joint_id);
    crate::recording::capture::rec(world, |rec, wid| {
        rec.write_create_filter_joint(wid, def, id);
    });
    id
}

/// (b3CreateDistanceJoint)
pub fn create_distance_joint(world: &mut World, def: &DistanceJointDef) -> JointId {
    if !valid_base(world, &def.base) {
        return crate::id::NULL_JOINT_ID;
    }
    debug_assert!(def.base.internal_value == crate::core::SECRET_COOKIE);
    debug_assert!(is_valid_float(def.length) && def.length > 0.0);
    debug_assert!(def.lower_spring_force <= def.upper_spring_force);
    debug_assert!(!world.locked);
    if world.locked {
        return crate::id::NULL_JOINT_ID;
    }

    let joint_id = create_joint(world, &def.base, JointType::Distance);

    let joint_sim = get_joint_sim(world, joint_id);
    let joint = joint_sim.distance_mut();
    *joint = super::DistanceJoint::default();
    joint.length = max_float(def.length, linear_slop());
    joint.hertz = def.hertz;
    joint.damping_ratio = def.damping_ratio;
    joint.lower_spring_force = def.lower_spring_force;
    joint.upper_spring_force = def.upper_spring_force;
    joint.min_length = max_float(def.min_length, linear_slop());
    joint.max_length = max_float(def.min_length, def.max_length);
    joint.max_motor_force = def.max_motor_force;
    joint.motor_speed = def.motor_speed;
    joint.enable_spring = def.enable_spring;
    joint.enable_limit = def.enable_limit;
    joint.enable_motor = def.enable_motor;
    joint.impulse = 0.0;
    joint.lower_impulse = 0.0;
    joint.upper_impulse = 0.0;
    joint.motor_impulse = 0.0;

    let id = make_joint_id(world, joint_id);
    crate::recording::capture::rec(world, |rec, wid| {
        rec.write_create_distance_joint(wid, def, id);
    });
    id
}

/// (b3CreateMotorJoint)
pub fn create_motor_joint(world: &mut World, def: &MotorJointDef) -> JointId {
    if !valid_base(world, &def.base) {
        return crate::id::NULL_JOINT_ID;
    }
    debug_assert!(def.base.internal_value == crate::core::SECRET_COOKIE);
    debug_assert!(!world.locked);
    if world.locked {
        return crate::id::NULL_JOINT_ID;
    }

    let joint_id = create_joint(world, &def.base, JointType::Motor);

    let joint_sim = get_joint_sim(world, joint_id);
    let joint = joint_sim.motor_mut();
    *joint = super::MotorJoint::default();
    joint.linear_velocity = def.linear_velocity;
    joint.max_velocity_force = def.max_velocity_force;
    joint.angular_velocity = def.angular_velocity;
    joint.max_velocity_torque = def.max_velocity_torque;
    joint.linear_hertz = def.linear_hertz;
    joint.linear_damping_ratio = def.linear_damping_ratio;
    joint.max_spring_force = def.max_spring_force;
    joint.angular_hertz = def.angular_hertz;
    joint.angular_damping_ratio = def.angular_damping_ratio;
    joint.max_spring_torque = def.max_spring_torque;

    let id = make_joint_id(world, joint_id);
    crate::recording::capture::rec(world, |rec, wid| {
        rec.write_create_motor_joint(wid, def, id);
    });
    id
}

/// Create a mover joint. (b3CreateMoverJoint)
pub fn create_mover_joint(world: &mut World, def: &MoverJointDef) -> JointId {
    if !valid_base(world, &def.base) {
        return crate::id::NULL_JOINT_ID;
    }
    debug_assert!(def.base.internal_value == crate::core::SECRET_COOKIE);
    debug_assert!(is_valid_vec3(def.linear_velocity));
    debug_assert!(is_valid_float(def.max_force) && def.max_force >= 0.0);
    debug_assert!(!world.locked);
    if world.locked {
        return crate::id::NULL_JOINT_ID;
    }

    let joint_id = create_joint(world, &def.base, JointType::Mover);

    let joint_sim = get_joint_sim(world, joint_id);
    let joint = joint_sim.mover_mut();
    *joint = super::MoverJoint::default();
    joint.linear_velocity = def.linear_velocity;
    joint.max_force = def.max_force;

    let id = make_joint_id(world, joint_id);
    crate::recording::capture::rec(world, |rec, wid| {
        rec.write_create_mover_joint(wid, def, id);
    });
    id
}

/// Create a pogo joint. (b3CreatePogoJoint)
pub fn create_pogo_joint(world: &mut World, def: &PogoJointDef) -> JointId {
    if !valid_base(world, &def.base) {
        return crate::id::NULL_JOINT_ID;
    }
    debug_assert!(def.base.internal_value == crate::core::SECRET_COOKIE);
    debug_assert!(is_valid_vec3(def.normal) && is_normalized(def.normal));
    debug_assert!(is_valid_float(def.rest_length) && def.rest_length >= 0.0);
    debug_assert!(is_valid_float(def.hertz) && def.hertz >= 0.0);
    debug_assert!(is_valid_float(def.damping_ratio) && def.damping_ratio >= 0.0);
    debug_assert!(is_valid_float(def.max_tension_force) && def.max_tension_force >= 0.0);
    debug_assert!(is_valid_float(def.max_compression_force) && def.max_compression_force >= 0.0);
    debug_assert!(is_valid_float(def.impulse));
    debug_assert!(is_valid_float(def.velocity));
    debug_assert!(!world.locked);
    if world.locked {
        return crate::id::NULL_JOINT_ID;
    }

    let joint_id = create_joint(world, &def.base, JointType::Pogo);

    let joint_sim = get_joint_sim(world, joint_id);
    let joint = joint_sim.pogo_mut();
    *joint = super::PogoJoint::default();
    joint.normal = def.normal;
    joint.rest_length = def.rest_length;
    joint.hertz = def.hertz;
    joint.damping_ratio = def.damping_ratio;
    joint.max_tension_force = def.max_tension_force;
    joint.max_compression_force = def.max_compression_force;
    joint.impulse = def.impulse;
    joint.velocity = def.velocity;

    let id = make_joint_id(world, joint_id);
    crate::recording::capture::rec(world, |rec, wid| {
        rec.write_create_pogo_joint(wid, def, id);
    });
    id
}

/// (b3CreateParallelJoint)
pub fn create_parallel_joint(world: &mut World, def: &ParallelJointDef) -> JointId {
    if !valid_base(world, &def.base) {
        return crate::id::NULL_JOINT_ID;
    }
    debug_assert!(def.base.internal_value == crate::core::SECRET_COOKIE);
    debug_assert!(is_valid_float(def.hertz) && def.hertz >= 0.0);
    debug_assert!(is_valid_float(def.damping_ratio) && def.damping_ratio >= 0.0);
    debug_assert!(is_valid_float(def.max_torque) && def.max_torque >= 0.0);
    debug_assert!(!world.locked);
    if world.locked {
        return crate::id::NULL_JOINT_ID;
    }

    let joint_id = create_joint(world, &def.base, JointType::Parallel);

    let joint_sim = get_joint_sim(world, joint_id);
    let joint = joint_sim.parallel_mut();
    *joint = super::ParallelJoint::default();
    joint.hertz = def.hertz;
    joint.damping_ratio = def.damping_ratio;
    joint.max_torque = def.max_torque;

    let id = make_joint_id(world, joint_id);
    crate::recording::capture::rec(world, |rec, wid| {
        rec.write_create_parallel_joint(wid, def, id);
    });
    id
}

/// (b3CreateSphericalJoint)
pub fn create_spherical_joint(world: &mut World, def: &SphericalJointDef) -> JointId {
    if !valid_base(world, &def.base) {
        return crate::id::NULL_JOINT_ID;
    }
    debug_assert!(def.base.internal_value == crate::core::SECRET_COOKIE);
    debug_assert!((0.0..=0.99 * PI).contains(&def.cone_angle));
    debug_assert!(crate::math_functions::is_valid_quat(def.target_rotation));
    debug_assert!(!world.locked);
    if world.locked {
        return crate::id::NULL_JOINT_ID;
    }

    let joint_id = create_joint(world, &def.base, JointType::Spherical);

    let joint_sim = get_joint_sim(world, joint_id);
    let joint = joint_sim.spherical_mut();
    *joint = super::SphericalJoint::default();
    joint.hertz = def.hertz;
    joint.damping_ratio = def.damping_ratio;
    joint.target_rotation = def.target_rotation;
    joint.cone_angle = clamp_float(def.cone_angle, 0.0, 0.5 * PI);

    let lower_angle = min_float(def.lower_twist_angle, def.upper_twist_angle);
    let upper_angle = max_float(def.lower_twist_angle, def.upper_twist_angle);
    joint.lower_twist_angle = clamp_float(lower_angle, -0.99 * PI, 0.99 * PI);
    joint.upper_twist_angle = clamp_float(upper_angle, -0.99 * PI, 0.99 * PI);

    joint.max_motor_torque = def.max_motor_torque;
    joint.motor_velocity = def.motor_velocity;
    joint.enable_spring = def.enable_spring;
    joint.enable_cone_limit = def.enable_cone_limit;
    joint.enable_twist_limit = def.enable_twist_limit;
    joint.enable_motor = def.enable_motor;

    let id = make_joint_id(world, joint_id);
    crate::recording::capture::rec(world, |rec, wid| {
        rec.write_create_spherical_joint(wid, def, id);
    });
    id
}

/// (b3CreateWeldJoint)
pub fn create_weld_joint(world: &mut World, def: &WeldJointDef) -> JointId {
    if !valid_base(world, &def.base) {
        return crate::id::NULL_JOINT_ID;
    }
    debug_assert!(def.base.internal_value == crate::core::SECRET_COOKIE);
    debug_assert!(def.angular_hertz >= 0.0);
    debug_assert!(def.angular_damping_ratio >= 0.0);
    debug_assert!(def.linear_hertz >= 0.0);
    debug_assert!(def.linear_damping_ratio >= 0.0);
    debug_assert!(!world.locked);
    if world.locked {
        return crate::id::NULL_JOINT_ID;
    }

    let joint_id = create_joint(world, &def.base, JointType::Weld);

    let joint_sim = get_joint_sim(world, joint_id);
    let joint = joint_sim.weld_mut();
    *joint = super::WeldJoint::default();
    joint.linear_hertz = def.linear_hertz;
    joint.linear_damping_ratio = def.linear_damping_ratio;
    joint.angular_hertz = def.angular_hertz;
    joint.angular_damping_ratio = def.angular_damping_ratio;

    let id = make_joint_id(world, joint_id);
    crate::recording::capture::rec(world, |rec, wid| {
        rec.write_create_weld_joint(wid, def, id);
    });
    id
}

/// (b3CreateRevoluteJoint)
pub fn create_revolute_joint(world: &mut World, def: &RevoluteJointDef) -> JointId {
    if !valid_base(world, &def.base) {
        return crate::id::NULL_JOINT_ID;
    }
    debug_assert!(def.base.internal_value == crate::core::SECRET_COOKIE);
    debug_assert!(!world.locked);
    if world.locked {
        return crate::id::NULL_JOINT_ID;
    }

    let joint_id = create_joint(world, &def.base, JointType::Revolute);

    let joint_sim = get_joint_sim(world, joint_id);
    let joint = joint_sim.revolute_mut();
    *joint = super::RevoluteJoint::default();
    joint.hertz = def.hertz;
    joint.damping_ratio = def.damping_ratio;
    joint.target_angle = clamp_float(def.target_angle, -PI, PI);

    let lower_angle = min_float(def.lower_angle, def.upper_angle);
    let upper_angle = max_float(def.lower_angle, def.upper_angle);
    joint.lower_angle = clamp_float(lower_angle, -0.99 * PI, 0.99 * PI);
    joint.upper_angle = clamp_float(upper_angle, -0.99 * PI, 0.99 * PI);

    joint.max_spring_torque = def.max_spring_torque;
    joint.max_motor_torque = def.max_motor_torque;
    joint.motor_speed = def.motor_speed;
    joint.enable_spring = def.enable_spring;
    joint.enable_limit = def.enable_limit;
    joint.enable_motor = def.enable_motor;

    let id = make_joint_id(world, joint_id);
    crate::recording::capture::rec(world, |rec, wid| {
        rec.write_create_revolute_joint(wid, def, id);
        if def.max_spring_torque != f32::MAX {
            rec.write_revolute_joint_set_max_spring_torque(id, def.max_spring_torque);
        }
    });
    id
}

/// (b3CreatePrismaticJoint)
pub fn create_prismatic_joint(world: &mut World, def: &PrismaticJointDef) -> JointId {
    if !valid_base(world, &def.base) {
        return crate::id::NULL_JOINT_ID;
    }
    debug_assert!(def.base.internal_value == crate::core::SECRET_COOKIE);
    debug_assert!(def.lower_translation <= def.upper_translation);
    debug_assert!(!world.locked);
    if world.locked {
        return crate::id::NULL_JOINT_ID;
    }

    let joint_id = create_joint(world, &def.base, JointType::Prismatic);

    let joint_sim = get_joint_sim(world, joint_id);
    let joint = joint_sim.prismatic_mut();
    *joint = super::PrismaticJoint::default();
    joint.hertz = def.hertz;
    joint.damping_ratio = def.damping_ratio;
    joint.target_translation = def.target_translation;
    joint.lower_translation = def.lower_translation;
    joint.upper_translation = def.upper_translation;
    joint.max_motor_force = def.max_motor_force;
    joint.motor_speed = def.motor_speed;
    joint.enable_spring = def.enable_spring;
    joint.enable_limit = def.enable_limit;
    joint.enable_motor = def.enable_motor;

    let id = make_joint_id(world, joint_id);
    crate::recording::capture::rec(world, |rec, wid| {
        rec.write_create_prismatic_joint(wid, def, id);
    });
    id
}

/// (b3CreateWheelJoint)
pub fn create_wheel_joint(world: &mut World, def: &WheelJointDef) -> JointId {
    if !valid_base(world, &def.base) {
        return crate::id::NULL_JOINT_ID;
    }
    debug_assert!(def.base.internal_value == crate::core::SECRET_COOKIE);
    debug_assert!(def.lower_suspension_limit <= def.upper_suspension_limit);
    debug_assert!(!world.locked);
    if world.locked {
        return crate::id::NULL_JOINT_ID;
    }

    let joint_id = create_joint(world, &def.base, JointType::Wheel);

    let joint_sim = get_joint_sim(world, joint_id);
    let joint = joint_sim.wheel_mut();
    *joint = super::WheelJoint::default();
    joint.enable_suspension_spring = def.enable_suspension_spring;
    joint.suspension_hertz = def.suspension_hertz;
    joint.suspension_damping_ratio = def.suspension_damping_ratio;
    joint.enable_suspension_limit = def.enable_suspension_limit;
    joint.lower_suspension_limit = def.lower_suspension_limit;
    joint.upper_suspension_limit = def.upper_suspension_limit;
    joint.enable_spin_motor = def.enable_spin_motor;
    joint.max_spin_torque = def.max_spin_torque;
    joint.spin_speed = def.spin_speed;
    joint.enable_steering = def.enable_steering;
    joint.steering_hertz = def.steering_hertz;
    joint.steering_damping_ratio = def.steering_damping_ratio;
    joint.target_steering_angle = def.target_steering_angle;
    joint.max_steering_torque = def.max_steering_torque;
    joint.enable_steering_limit = def.enable_steering_limit;
    joint.lower_steering_limit = def.lower_steering_limit;
    joint.upper_steering_limit = def.upper_steering_limit;

    let id = make_joint_id(world, joint_id);
    crate::recording::capture::rec(world, |rec, wid| {
        rec.write_create_wheel_joint(wid, def, id);
    });
    id
}

/// (b3Joint_SetCollideConnected)
pub fn joint_set_collide_connected(world: &mut World, joint_id: JointId, should_collide: bool) {
    crate::recording::with_recording(world, |rec| {
        rec.write_joint_set_collide_connected(joint_id, should_collide);
    });
    debug_assert!(!world.locked);
    if world.locked {
        return;
    }

    let id = get_joint_full_id(world, joint_id);
    if world.joints[id as usize].collide_connected == should_collide {
        return;
    }

    world.joints[id as usize].collide_connected = should_collide;

    let body_id_a = world.joints[id as usize].edges[0].body_id;
    let body_id_b = world.joints[id as usize].edges[1].body_id;

    if should_collide {
        // need to tell the broad-phase to look for new pairs for one of the
        // two bodies. Pick the one with the fewest shapes.
        let (shape_count_a, shape_count_b) = {
            let body_a = &world.bodies[body_id_a as usize];
            let body_b = &world.bodies[body_id_b as usize];
            (body_a.shape_count, body_b.shape_count)
        };

        let mut shape_id = if shape_count_a < shape_count_b {
            world.bodies[body_id_a as usize].head_shape_id
        } else {
            world.bodies[body_id_b as usize].head_shape_id
        };

        while shape_id != NULL_INDEX {
            let proxy_key = world.shapes[shape_id as usize].proxy_key;
            let next = world.shapes[shape_id as usize].next_shape_id;
            if proxy_key != NULL_INDEX {
                world.broad_phase.mark_proxy_moved_serial(proxy_key);
            }
            shape_id = next;
        }
    } else {
        destroy_contacts_between_bodies(world, body_id_a, body_id_b);
    }
}

/// (b3Joint_GetCollideConnected)
pub fn joint_get_collide_connected(world: &World, joint_id: JointId) -> bool {
    let id = get_joint_full_id(world, joint_id);
    world.joints[id as usize].collide_connected
}

/// (b3Joint_GetType)
pub fn joint_get_type(world: &World, joint_id: JointId) -> JointType {
    let id = get_joint_full_id(world, joint_id);
    world.joints[id as usize].type_
}

/// (b3Joint_GetBodyA)
pub fn joint_get_body_a(world: &World, joint_id: JointId) -> crate::id::BodyId {
    let id = get_joint_full_id(world, joint_id);
    let body_index = world.joints[id as usize].edges[0].body_id;
    crate::body::make_body_id(world, body_index)
}

/// (b3Joint_GetBodyB)
pub fn joint_get_body_b(world: &World, joint_id: JointId) -> crate::id::BodyId {
    let id = get_joint_full_id(world, joint_id);
    let body_index = world.joints[id as usize].edges[1].body_id;
    crate::body::make_body_id(world, body_index)
}

#[cfg(test)]
#[path = "lifecycle_tests.rs"]
mod tests;
