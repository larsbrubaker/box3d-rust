//! Tire suspension and anisotropic friction. Port of tire_joint.c.
//! SPDX-FileCopyrightText: 2026 Erin Catto
//! SPDX-License-Identifier: MIT
use super::*;
use crate::{
    body::{body_flags, get_body_transform, BodyState, IDENTITY_BODY_STATE},
    id::{JointId, NULL_JOINT_ID},
    math_functions::*,
    solver::{make_soft, Softness, StepContext},
    solver_set::AWAKE_SET,
    types::TireJointDef,
    world::World,
};
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TireJoint {
    pub radius: f32,
    pub half_width: f32,
    pub max_suspension_length: f32,
    pub rest_length: f32,
    pub suspension_hertz: f32,
    pub suspension_damping_ratio: f32,
    pub bump_damping_ratio: f32,
    pub max_suspension_force: f32,
    pub bump_stop_hertz: f32,
    pub bump_stop_damping_ratio: f32,
    pub lateral_friction: f32,
    pub rolling_friction: f32,
    pub rolling_resistance: f32,
    pub brake_force: f32,
    pub force_height: f32,
    pub suspension_impulse: f32,
    pub stop_impulse: f32,
    pub lateral_impulse: f32,
    pub rolling_impulse: f32,
    pub cosine: f32,
    pub contact_radius: f32,
    pub normal_mass: f32,
    pub lateral_mass: f32,
    pub rolling_mass: f32,
    pub saturated: bool,
    pub index_a: i32,
    pub index_b: i32,
    pub local_normal: Vec3,
    pub origin: Vec3,
    pub mount: Vec3,
    pub axis: Vec3,
    pub normal: Vec3,
    pub delta_center: Vec3,
    pub anchor_a: Vec3,
    pub anchor_b: Vec3,
    pub friction_anchor: Vec3,
    pub lateral: Vec3,
    pub rolling: Vec3,
    pub spring: Softness,
    pub bump: Softness,
    pub stop: Softness,
}
impl JointSim {
    pub fn tire(&self) -> &TireJoint {
        let JointUnion::Tire(j) = &self.union_ else {
            unreachable!()
        };
        j
    }
    fn tire_mut(&mut self) -> &mut TireJoint {
        let JointUnion::Tire(j) = &mut self.union_ else {
            unreachable!()
        };
        j
    }
}
pub fn create_tire_joint(w: &mut World, d: &TireJointDef) -> JointId {
    if w.locked
        || !super::lifecycle::valid_base(w, &d.base)
        || !is_valid_vec3(d.normal)
        || !is_normalized(d.normal)
        || d.half_width > d.radius
        || ![
            d.radius,
            d.half_width,
            d.max_suspension_length,
            d.rest_length,
            d.suspension_hertz,
            d.suspension_damping_ratio,
            d.bump_damping_ratio,
            d.max_suspension_force,
            d.bump_stop_hertz,
            d.bump_stop_damping_ratio,
            d.lateral_friction,
            d.rolling_friction,
            d.rolling_resistance,
            d.brake_force,
        ]
        .into_iter()
        .all(|x| x.is_finite() && x >= 0.)
        || ![
            d.tire_force_height,
            d.suspension_impulse,
            d.stop_impulse,
            d.lateral_impulse,
            d.rolling_impulse,
        ]
        .into_iter()
        .all(f32::is_finite)
    {
        return NULL_JOINT_ID;
    }
    let idx = super::lifecycle::create_joint(w, &d.base, JointType::Tire);
    let base = get_joint_sim(w, idx);
    let a = base.body_id_a;
    let normal = inv_rotate_vector(get_body_transform(w, a).q, d.normal);
    *get_joint_sim(w, idx).tire_mut() = TireJoint {
        local_normal: normal,
        normal: d.normal,
        radius: d.radius,
        half_width: d.half_width,
        max_suspension_length: d.max_suspension_length,
        rest_length: d.rest_length,
        suspension_hertz: d.suspension_hertz,
        suspension_damping_ratio: d.suspension_damping_ratio,
        bump_damping_ratio: d.bump_damping_ratio,
        max_suspension_force: d.max_suspension_force,
        bump_stop_hertz: d.bump_stop_hertz,
        bump_stop_damping_ratio: d.bump_stop_damping_ratio,
        lateral_friction: d.lateral_friction,
        rolling_friction: d.rolling_friction,
        rolling_resistance: d.rolling_resistance,
        brake_force: d.brake_force,
        force_height: d.tire_force_height,
        suspension_impulse: d.suspension_impulse,
        stop_impulse: d.stop_impulse,
        lateral_impulse: d.lateral_impulse,
        rolling_impulse: d.rolling_impulse,
        ..Default::default()
    };
    let id = make_joint_id(w, idx);
    crate::recording::capture::rec(w, |rec, wid| rec.write_create_tire_joint(wid, d, id));
    id
}
fn tire(w: &World, id: JointId) -> &TireJoint {
    get_joint_sim_check_type_ref(w, id, JointType::Tire).tire()
}
pub fn tire_joint_get_suspension_impulse(w: &World, id: JointId) -> f32 {
    tire(w, id).suspension_impulse
}
pub fn tire_joint_get_stop_impulse(w: &World, id: JointId) -> f32 {
    tire(w, id).stop_impulse
}
pub fn tire_joint_get_lateral_impulse(w: &World, id: JointId) -> f32 {
    tire(w, id).lateral_impulse
}
pub fn tire_joint_get_rolling_impulse(w: &World, id: JointId) -> f32 {
    tire(w, id).rolling_impulse
}
pub fn tire_joint_get_brake_force(w: &World, id: JointId) -> f32 {
    tire(w, id).brake_force
}
pub fn tire_joint_is_saturated(w: &World, id: JointId) -> bool {
    tire(w, id).saturated
}
pub fn tire_joint_set_brake_force(w: &mut World, id: JointId, force: f32) {
    if !force.is_finite() || force < 0. || tire(w, id).brake_force == force {
        return;
    }
    crate::recording::with_recording(w, |rec| rec.write_tire_joint_set_brake_force(id, force));
    get_joint_sim_check_type(w, id, JointType::Tire)
        .tire_mut()
        .brake_force = force.max(0.);
}
pub fn tire_joint_set_contact(w: &mut World, id: JointId, point: Vec3, normal: Vec3) {
    if !is_valid_vec3(point) || !is_valid_vec3(normal) || !is_normalized(normal) {
        return;
    }
    let b = get_joint_sim_check_type_ref(w, id, JointType::Tire);
    let local = inv_rotate_vector(get_body_transform(w, b.body_id_a).q, normal);
    if b.local_frame_a.p == point && b.tire().local_normal == local {
        return;
    }
    crate::recording::with_recording(w, |rec| rec.write_tire_joint_set_contact(id, point, normal));
    let b = get_joint_sim_check_type(w, id, JointType::Tire);
    b.local_frame_a.p = point;
    b.tire_mut().local_normal = local;
}
pub fn tire_joint_get_normal(w: &World, id: JointId) -> Vec3 {
    let b = get_joint_sim_check_type_ref(w, id, JointType::Tire);
    rotate_vector(get_body_transform(w, b.body_id_a).q, b.tire().local_normal)
}
pub fn tire_joint_get_suspension_length(w: &World, id: JointId) -> f32 {
    let b = get_joint_sim_check_type_ref(w, id, JointType::Tire);
    let j = b.tire();
    let a = get_body_transform(w, b.body_id_a);
    let t = get_body_transform(w, b.body_id_b);
    let d = sub_pos(
        transform_world_point(t, b.local_frame_b.p),
        transform_world_point(a, b.local_frame_a.p),
    );
    let n = tire_joint_get_normal(w, id);
    let q = mul_quat(t.q, b.local_frame_b.q);
    let r = j.radius_at(n, rotate_vector(q, VEC3_AXIS_Z));
    (dot(d, n) - r) / dot(n, rotate_vector(q, VEC3_AXIS_X)).max(0.25)
}
pub fn tire_joint_get_normal_force(w: &World, id: JointId) -> f32 {
    let j = tire(w, id);
    w.inv_h * (j.suspension_impulse + j.stop_impulse)
}
pub fn tire_joint_get_lateral_force(w: &World, id: JointId) -> f32 {
    w.inv_h * tire(w, id).lateral_impulse
}
pub fn tire_joint_get_rolling_force(w: &World, id: JointId) -> f32 {
    w.inv_h * tire(w, id).rolling_impulse
}
impl TireJoint {
    pub(super) fn impulse(&self) -> Vec3 {
        (self.suspension_impulse + self.stop_impulse) * self.normal
            + self.lateral_impulse * self.lateral
            + self.rolling_impulse * self.rolling
    }
    fn radius_at(&self, n: Vec3, axle: Vec3) -> f32 {
        let lean = dot(n, axle);
        (self.radius - self.half_width) * (1. - lean * lean).max(0.).sqrt() + self.half_width
    }
}
pub(super) fn prepare(w: &World, b: &mut JointSim, ctx: &StepContext) {
    let mut j = *b.tire();
    let mut frames = [TRANSFORM_IDENTITY; 2];
    let mut centers = [POS_ZERO; 2];
    for (i, (id, frame)) in [
        (b.body_id_a, b.local_frame_a),
        (b.body_id_b, b.local_frame_b),
    ]
    .into_iter()
    .enumerate()
    {
        let body = &w.bodies[id as usize];
        let s = &w.solver_sets[body.set_index as usize].body_sims[body.local_index as usize];
        let index = if body.set_index == AWAKE_SET {
            body.local_index
        } else {
            -1
        };
        if i == 0 {
            j.index_a = index;
            b.inv_mass_a = s.inv_mass;
            b.inv_i_a = s.inv_inertia_world;
            j.normal = rotate_vector(s.transform.q, j.local_normal);
        } else {
            j.index_b = index;
            b.inv_mass_b = s.inv_mass;
            b.inv_i_b = s.inv_inertia_world;
        }
        frames[i] = Transform::new(
            rotate_vector(s.transform.q, frame.p - s.local_center),
            mul_quat(s.transform.q, frame.q),
        );
        centers[i] = s.center;
    }
    j.origin = frames[0].p;
    j.mount = frames[1].p;
    j.delta_center = sub_pos(centers[1], centers[0]);
    j.axis = rotate_vector(frames[1].q, VEC3_AXIS_X);
    let axle = rotate_vector(frames[1].q, VEC3_AXIS_Z);
    let n = j.normal;
    j.cosine = dot(j.axis, n).max(0.25);
    j.contact_radius = j.radius_at(n, axle);
    let gap = dot(j.delta_center + j.mount - j.origin, n) - j.contact_radius;
    j.anchor_b = j.mount
        - (gap / j.cosine).clamp(0., j.max_suspension_length) * j.axis
        - j.contact_radius * n;
    let p = j.delta_center + j.anchor_b;
    j.anchor_a = p - dot(p - j.origin, n) * n;
    j.friction_anchor = j.anchor_b + j.force_height * n;
    let side = axle - dot(axle, n) * n;
    j.lateral = if length(side) < 0.1 {
        perp(n)
    } else {
        normalize(side)
    };
    j.rolling = cross(n, j.lateral);
    let mass = |axis, anchor| {
        let x = cross(j.anchor_a, axis);
        let y = cross(anchor, axis);
        let k = b.inv_mass_a
            + b.inv_mass_b
            + dot(x, mul_mv(b.inv_i_a, x))
            + dot(y, mul_mv(b.inv_i_b, y));
        if k > 0. {
            1. / k
        } else {
            0.
        }
    };
    j.normal_mass = mass(n, j.anchor_b);
    j.lateral_mass = mass(j.lateral, j.friction_anchor);
    j.rolling_mass = mass(j.rolling, j.friction_anchor);
    j.spring = make_soft(j.suspension_hertz, j.suspension_damping_ratio, ctx.h);
    j.bump = make_soft(j.suspension_hertz, j.bump_damping_ratio, ctx.h);
    j.stop = make_soft(j.bump_stop_hertz, j.bump_stop_damping_ratio, ctx.h);
    if !ctx.enable_warm_starting {
        j.suspension_impulse = 0.;
        j.stop_impulse = 0.;
        j.lateral_impulse = 0.;
        j.rolling_impulse = 0.;
    }
    *b.tire_mut() = j;
}
fn response(
    ctx: &StepContext,
    soft: Softness,
    use_bias: bool,
    d: f32,
    v: f32,
    old: f32,
    m: f32,
) -> f32 {
    if d > 0. {
        -m * (v + d * ctx.inv_h)
    } else if use_bias {
        -m * (soft.mass_scale * v + (soft.mass_scale * soft.bias_rate * d).max(-ctx.contact_speed))
            - soft.impulse_scale * old
    } else {
        -m * v
    }
}
pub(super) fn solve(
    base: &mut JointSim,
    states: &mut [BodyState],
    iteration: Option<(&StepContext, bool)>,
) {
    let mut j = *base.tire();
    let [mut a, mut b] = [j.index_a, j.index_b].map(|i| {
        if i < 0 {
            IDENTITY_BODY_STATE
        } else {
            states[i as usize]
        }
    });
    let apply = |a: &mut BodyState, b: &mut BodyState, p: Vec3, r: Vec3| {
        a.linear_velocity -= base.inv_mass_a * p;
        a.angular_velocity -= mul_mv(base.inv_i_a, cross(j.anchor_a, p));
        b.linear_velocity += base.inv_mass_b * p;
        b.angular_velocity += mul_mv(base.inv_i_b, cross(r, p));
    };
    let dv = |a: BodyState, b: BodyState, r| {
        b.linear_velocity + cross(b.angular_velocity, r)
            - (a.linear_velocity + cross(a.angular_velocity, j.anchor_a))
    };
    if let Some((ctx, bias)) = iteration {
        let delta = b.delta_position - a.delta_position
            + j.delta_center
            + (rotate_vector(b.delta_rotation, j.mount)
                - rotate_vector(a.delta_rotation, j.origin));
        let gap = dot(delta, j.normal) - j.contact_radius;
        let ext = gap - j.max_suspension_length * j.cosine;
        let band = crate::constants::linear_slop();
        let hard = if j.index_a < 0 {
            ctx.static_softness
        } else {
            ctx.contact_softness
        };
        let old = j.suspension_impulse;
        let vn = dot(dv(a, b, j.anchor_b), j.normal);
        j.suspension_impulse = if j.suspension_hertz <= 0. {
            0.
        } else if ext <= -band {
            let soft = if vn < 0. { j.bump } else { j.spring };
            let d = gap - j.rest_length * j.cosine;
            let impulse = -soft.mass_scale * j.normal_mass * (vn + soft.bias_rate * d)
                - soft.impulse_scale * old;
            (old + impulse).clamp(0., ctx.h * j.max_suspension_force)
        } else {
            let omega = std::f32::consts::TAU * j.suspension_hertz;
            let preload = j.normal_mass
                * omega
                * omega
                * ((j.rest_length - j.max_suspension_length) * j.cosine + band);
            (old + response(ctx, hard, bias, ext, vn, old, j.normal_mass))
                .clamp(0., ctx.h * preload.clamp(0., j.max_suspension_force))
        };
        apply(
            &mut a,
            &mut b,
            (j.suspension_impulse - old) * j.normal,
            j.anchor_b,
        );
        let old = j.stop_impulse;
        let vn = dot(dv(a, b, j.anchor_b), j.normal);
        j.stop_impulse = if j.bump_stop_hertz > 0. {
            if gap > 0. {
                0.
            } else {
                (old - j.normal_mass
                    * (j.stop.mass_scale * vn + j.stop.mass_scale * j.stop.bias_rate * gap)
                    - j.stop.impulse_scale * old)
                    .max(0.)
            }
        } else {
            (old + response(ctx, hard, bias, gap, vn, old, j.normal_mass)).max(0.)
        };
        apply(
            &mut a,
            &mut b,
            (j.stop_impulse - old) * j.normal,
            j.anchor_b,
        );
        let v = dv(a, b, j.friction_anchor);
        let load = j.suspension_impulse + j.stop_impulse;
        let brake = ctx.h * j.brake_force + j.rolling_resistance * load;
        let mut x = j.lateral_impulse - j.lateral_mass * dot(v, j.lateral);
        let mut y = (j.rolling_impulse - j.rolling_mass * dot(v, j.rolling)).clamp(-brake, brake);
        let (sx, sy) = (load * j.lateral_friction, load * j.rolling_friction);
        j.saturated = false;
        if sx > 0. && sy > 0. {
            let u = x / sx;
            let v = y / sy;
            let s = u * u + v * v;
            if s > 1. {
                let k = 1. / s.sqrt();
                x *= k;
                y *= k;
                j.saturated = true;
            }
        } else {
            x = x.clamp(-sx, sx);
            y = y.clamp(-sy, sy);
        }
        apply(
            &mut a,
            &mut b,
            (x - j.lateral_impulse) * j.lateral + (y - j.rolling_impulse) * j.rolling,
            j.friction_anchor,
        );
        j.lateral_impulse = x;
        j.rolling_impulse = y;
    } else {
        apply(
            &mut a,
            &mut b,
            (j.suspension_impulse + j.stop_impulse) * j.normal,
            j.anchor_b,
        );
        apply(
            &mut a,
            &mut b,
            j.lateral_impulse * j.lateral + j.rolling_impulse * j.rolling,
            j.friction_anchor,
        );
    }
    for (index, state) in [(j.index_a, a), (j.index_b, b)] {
        if index >= 0 && state.flags & body_flags::DYNAMIC_FLAG != 0 {
            states[index as usize] = state;
        }
    }
    *base.tire_mut() = j;
}
