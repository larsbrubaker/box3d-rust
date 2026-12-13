//! Joint-frame translation and swing constraints from Box3D motion_lock_joint.c.
//! SPDX-FileCopyrightText: 2026 Erin Catto
//! SPDX-License-Identifier: MIT
use super::*;
use crate::{
    body::{body_flags, get_body_transform, BodyState, IDENTITY_BODY_STATE},
    id::{JointId, NULL_JOINT_ID},
    math_functions::*,
    solver::StepContext,
    solver_set::AWAKE_SET,
    types::MotionLockJointDef,
    world::World,
};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotionLockJoint {
    pub locked: [bool; 3],
    pub angular: bool,
    pub linear_impulse: Vec3,
    pub angular_impulse: Vec2,
    pub indices: [i32; 2],
    pub frames: [Transform; 2],
    pub separation: Vec3,
    pub perp: [Vec3; 2],
    pub diagonal: bool,
}
impl Default for MotionLockJoint {
    fn default() -> Self {
        Self {
            locked: [false; 3],
            angular: false,
            linear_impulse: VEC3_ZERO,
            angular_impulse: Vec2::default(),
            indices: [-1; 2],
            frames: [TRANSFORM_IDENTITY; 2],
            separation: VEC3_ZERO,
            perp: [VEC3_ZERO; 2],
            diagonal: false,
        }
    }
}
impl JointSim {
    pub fn motion_lock(&self) -> &MotionLockJoint {
        let JointUnion::MotionLock(j) = &self.union_ else {
            unreachable!("wrong joint type")
        };
        j
    }
    fn lock_mut(&mut self) -> &mut MotionLockJoint {
        let JointUnion::MotionLock(j) = &mut self.union_ else {
            unreachable!("wrong joint type")
        };
        j
    }
}
pub fn create_motion_lock_joint(w: &mut World, d: &MotionLockJointDef) -> JointId {
    if w.locked || !super::lifecycle::valid_base(w, &d.base) {
        return NULL_JOINT_ID;
    }
    let idx = super::lifecycle::create_joint(w, &d.base, JointType::MotionLock);
    let j = get_joint_sim(w, idx).lock_mut();
    j.locked = [d.lock_linear_x, d.lock_linear_y, d.lock_linear_z];
    j.angular = d.lock_angular_xy;
    let id = make_joint_id(w, idx);
    crate::recording::capture::rec(w, |rec, wid| rec.write_create_motion_lock_joint(wid, d, id));
    id
}
pub fn motion_lock_joint_enable_linear_lock(w: &mut World, id: JointId, axis: usize, flag: bool) {
    if axis >= 3 {
        return;
    }
    crate::recording::with_recording(w, |rec| {
        rec.write_motion_lock_joint_enable_linear_lock(id, axis as i32, flag)
    });
    let j = get_joint_sim_check_type(w, id, JointType::MotionLock).lock_mut();
    if j.locked[axis] != flag {
        j.locked[axis] = flag;
        let v = &mut j.linear_impulse;
        match axis {
            0 => v.x = 0.,
            1 => v.y = 0.,
            _ => v.z = 0.,
        }
    }
}
pub fn motion_lock_joint_is_linear_lock_enabled(w: &World, id: JointId, axis: usize) -> bool {
    axis < 3
        && get_joint_sim_check_type_ref(w, id, JointType::MotionLock)
            .motion_lock()
            .locked[axis]
}
pub fn motion_lock_joint_enable_angular_lock(w: &mut World, id: JointId, flag: bool) {
    crate::recording::with_recording(w, |rec| {
        rec.write_motion_lock_joint_enable_angular_lock(id, flag)
    });
    let j = get_joint_sim_check_type(w, id, JointType::MotionLock).lock_mut();
    if j.angular != flag {
        j.angular = flag;
        j.angular_impulse = Vec2::default();
    }
}
pub fn motion_lock_joint_is_angular_lock_enabled(w: &World, id: JointId) -> bool {
    get_joint_sim_check_type_ref(w, id, JointType::MotionLock)
        .motion_lock()
        .angular
}
pub fn get_motion_lock_joint_force(w: &World, b: &JointSim) -> Vec3 {
    rotate_vector(
        get_body_transform(w, b.body_id_a).q,
        rotate_vector(b.local_frame_a.q, w.inv_h * b.motion_lock().linear_impulse),
    )
}
pub fn get_motion_lock_joint_torque(w: &World, b: &JointSim) -> Vec3 {
    let j = b.motion_lock();
    w.inv_h
        * blend2(
            j.angular_impulse.x,
            j.perp[0],
            j.angular_impulse.y,
            j.perp[1],
        )
}
fn swing(a: Quat, b: Quat) -> (Quat, [Vec3; 2]) {
    let q = inv_mul_quat(
        a,
        if dot_quat(a, b) < 0. {
            negate_quat(b)
        } else {
            b
        },
    );
    (
        q,
        [VEC3_AXIS_X, VEC3_AXIS_Y].map(|u| 0.5 * rotate_vector(a, q.s * u + cross(q.v, u))),
    )
}
pub(super) fn prepare(w: &World, b: &mut JointSim, ctx: &StepContext) {
    let mut j = *b.motion_lock();
    let mut inertia = [MAT3_ZERO; 2];
    let mut mass = [0.; 2];
    let mut pos = [POS_ZERO; 2];
    for (i, (idx, frame)) in [
        (b.body_id_a, b.local_frame_a),
        (b.body_id_b, b.local_frame_b),
    ]
    .into_iter()
    .enumerate()
    {
        let body = &w.bodies[idx as usize];
        let sim = &w.solver_sets[body.set_index as usize].body_sims[body.local_index as usize];
        j.indices[i] = if body.set_index == AWAKE_SET {
            body.local_index
        } else {
            -1
        };
        inertia[i] = sim.inv_inertia_world;
        mass[i] = sim.inv_mass;
        j.frames[i] = Transform {
            p: rotate_vector(sim.transform.q, frame.p - sim.local_center),
            q: mul_quat(sim.transform.q, frame.q),
        };
        pos[i] = offset_pos(sim.center, j.frames[i].p);
    }
    [b.inv_mass_a, b.inv_mass_b] = mass;
    [b.inv_i_a, b.inv_i_b] = inertia;
    b.fixed_rotation = det(add_mm(b.inv_i_a, b.inv_i_b)) < 1000. * f32::MIN_POSITIVE;
    // Subtract world positions before conversion to float for large worlds.
    j.separation = sub_pos(pos[1], pos[0]);
    let zero = |m: Matrix3| m.cx.x == 0. && m.cy.y == 0. && m.cz.z == 0.;
    j.diagonal = zero(b.inv_i_a) && (zero(b.inv_i_b) || j.frames[1].p == VEC3_ZERO);
    j.perp = swing(j.frames[0].q, j.frames[1].q).1;
    if !ctx.enable_warm_starting {
        j.linear_impulse = VEC3_ZERO;
    }
    if !ctx.enable_warm_starting || b.fixed_rotation {
        j.angular_impulse = Vec2::default();
    }
    *b.lock_mut() = j;
}
fn pair(xx: f32, xy: f32, yy: f32, x: f32, y: f32) -> Vec2 {
    solve2(
        Mat2 {
            cx: Vec2 { x: xx, y: xy },
            cy: Vec2 { x: xy, y: yy },
        },
        Vec2 { x, y },
    )
}
// None re-applies accumulated impulses during warm start.
pub(super) fn solve(base: &mut JointSim, states: &mut [BodyState], bias: Option<bool>) {
    let mut j = *base.motion_lock();
    let [mut a, mut b] = j.indices.map(|i| {
        if i < 0 {
            IDENTITY_BODY_STATE
        } else {
            states[i as usize]
        }
    });
    let (ia, ib) = (base.inv_i_a, base.inv_i_b);
    let (ma, mb) = (base.inv_mass_a, base.inv_mass_b);
    let qa = mul_quat(a.delta_rotation, j.frames[0].q);
    let ra = rotate_vector(a.delta_rotation, j.frames[0].p);
    let rb = rotate_vector(b.delta_rotation, j.frames[1].p);
    let d = j.separation
        + ((b.delta_position + (rb - j.frames[1].p)) - (a.delta_position + (ra - j.frames[0].p)));
    let arm = ra + d;
    let axes = make_matrix_from_quat(qa);
    let soft = base.constraint_softness;
    let (ms, is, rate) = if bias == Some(true) {
        (soft.mass_scale, soft.impulse_scale, soft.bias_rate)
    } else {
        (1., 0., 0.)
    };
    if bias.is_none() {
        let l = j.linear_impulse;
        let p = blend3(l.x, axes.cx, l.y, axes.cy, l.z, axes.cz);
        let t = blend2(
            j.angular_impulse.x,
            j.perp[0],
            j.angular_impulse.y,
            j.perp[1],
        );
        a.linear_velocity = mul_sub(a.linear_velocity, ma, p);
        b.linear_velocity = mul_add(b.linear_velocity, mb, p);
        a.angular_velocity -= mul_mv(ia, cross(arm, p) + t);
        b.angular_velocity += mul_mv(ib, cross(rb, p) + t);
    } else {
        if j.angular && !base.fixed_rotation {
            let (q, [x, y]) = swing(qa, mul_quat(b.delta_rotation, j.frames[1].q));
            j.perp = [x, y];
            let k = add_mm(ia, ib);
            let kx = mul_mv(k, x);
            let v = b.angular_velocity - a.angular_velocity;
            let s = pair(
                dot(x, kx),
                dot(y, kx),
                dot(y, mul_mv(k, y)),
                dot(v, x) + rate * q.v.x,
                dot(v, y) + rate * q.v.y,
            );
            let dx = -ms * s.x - is * j.angular_impulse.x;
            let dy = -ms * s.y - is * j.angular_impulse.y;
            j.angular_impulse.x += dx;
            j.angular_impulse.y += dy;
            let l = blend2(dx, x, dy, y);
            a.angular_velocity -= mul_mv(ia, l);
            b.angular_velocity += mul_mv(ib, l);
        }
        let v = (b.linear_velocity + cross(b.angular_velocity, rb))
            - (a.linear_velocity + cross(a.angular_velocity, arm));
        let mut n = 0;
        let mut indices = [0; 3];
        let mut rhs = [0.; 3];
        let mut u = [VEC3_ZERO; 3];
        for (i, axis) in [axes.cx, axes.cy, axes.cz].into_iter().enumerate() {
            if j.locked[i] {
                u[n] = axis;
                indices[n] = i;
                rhs[n] = dot(v, axis) + rate * dot(d, axis);
                n += 1;
            }
        }
        let sa = u.map(|axis| cross(arm, axis));
        let sb = u.map(|axis| cross(rb, axis));
        let mass = ma + mb;
        let inv = if mass > 0. { 1. / mass } else { 0. };
        let mut solution = [0.; 3];
        if !j.diagonal && n > 0 {
            let mut k = [[0.; 3]; 3];
            for i in 0..n {
                let ka = mul_mv(ia, sa[i]);
                let kb = mul_mv(ib, sb[i]);
                for h in i..n {
                    let val = dot(sa[h], ka) + dot(sb[h], kb) + if i == h { mass } else { 0. };
                    k[i][h] = val;
                    k[h][i] = val;
                }
            }
            match n {
                1 => {
                    if k[0][0] > 0. {
                        solution[0] = rhs[0] / k[0][0];
                    }
                }
                2 => {
                    let s = pair(k[0][0], k[0][1], k[1][1], rhs[0], rhs[1]);
                    solution = [s.x, s.y, 0.];
                }
                _ => {
                    let vec = |[x, y, z]: [f32; 3]| Vec3 { x, y, z };
                    let s = solve3(
                        Matrix3 {
                            cx: vec(k[0]),
                            cy: vec(k[1]),
                            cz: vec(k[2]),
                        },
                        vec(rhs),
                    );
                    solution = [s.x, s.y, s.z];
                }
            }
        }
        let mut p = VEC3_ZERO;
        let mut la = p;
        let mut lb = p;
        let Vec3 { x, y, z } = j.linear_impulse;
        let mut old = [x, y, z];
        for i in 0..n {
            let delta = if j.diagonal {
                -ms * inv * rhs[i]
            } else {
                -ms * solution[i]
            } - is * old[indices[i]];
            old[indices[i]] += delta;
            p = mul_add(p, delta, u[i]);
            la = mul_add(la, delta, sa[i]);
            lb = mul_add(lb, delta, sb[i]);
        }
        j.linear_impulse = Vec3 {
            x: old[0],
            y: old[1],
            z: old[2],
        };
        a.linear_velocity = mul_sub(a.linear_velocity, ma, p);
        b.linear_velocity = mul_add(b.linear_velocity, mb, p);
        if !j.diagonal {
            a.angular_velocity -= mul_mv(ia, la);
            b.angular_velocity += mul_mv(ib, lb);
        }
    }
    for (idx, state) in j.indices.into_iter().zip([a, b]) {
        if idx >= 0 && state.flags & body_flags::DYNAMIC_FLAG != 0 {
            states[idx as usize] = state;
        }
    }
    *base.lock_mut() = j;
}
