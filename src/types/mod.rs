//! Public definition types and C-compatible defaults.
//!
//! Every create API expects a def built from the matching `default_*_def`
//! helper — for example [`default_world_def`], [`default_body_def`],
//! [`default_shape_def`], and the joint defaults. These mirror
//! `b3Default*Def` in the C API (including the internal cookie).
//!
//! Port of `include/box3d/types.h` and `src/types.c`. Split by domain with flat
//! re-exports for callers.
//!
//! SPDX-FileCopyrightText: 2025 Erin Catto
//! SPDX-License-Identifier: MIT

mod body;
mod joint;
mod shape;
mod world;

pub use body::*;
pub use joint::*;
pub use shape::*;
pub use world::*;

/// Constrain relative translation in frame A and optionally keep both Z axes parallel.
#[derive(Debug, Clone, Copy)]
pub struct MotionLockJointDef {
    pub base: JointDef,
    pub lock_linear_x: bool,
    pub lock_linear_y: bool,
    pub lock_linear_z: bool,
    pub lock_angular_xy: bool,
}
pub fn default_motion_lock_joint_def() -> MotionLockJointDef {
    MotionLockJointDef {
        base: joint::default_joint_def(),
        lock_linear_x: false,
        lock_linear_y: false,
        lock_linear_z: false,
        lock_angular_xy: false,
    }
}
/// A tire constrained against a support plane on body A. Frame B's X axis
/// points up the suspension and its Z axis runs along the axle.
#[derive(Debug, Clone, Copy)]
pub struct TireJointDef {
    pub base: JointDef,
    pub normal: crate::math_functions::Vec3,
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
    pub tire_force_height: f32,
    pub suspension_impulse: f32,
    pub stop_impulse: f32,
    pub lateral_impulse: f32,
    pub rolling_impulse: f32,
}
pub fn default_tire_joint_def() -> TireJointDef {
    let unit = crate::core::get_length_units_per_meter();
    TireJointDef {
        base: default_joint_def(),
        normal: crate::math_functions::VEC3_AXIS_Y,
        radius: 0.5 * unit,
        half_width: 0.,
        max_suspension_length: 0.1 * unit,
        rest_length: 0.1 * unit,
        suspension_hertz: 2.,
        suspension_damping_ratio: 0.5,
        bump_damping_ratio: 0.5,
        max_suspension_force: f32::MAX,
        bump_stop_hertz: 0.,
        bump_stop_damping_ratio: 1.,
        lateral_friction: 0.8,
        rolling_friction: 0.8,
        rolling_resistance: 0.02,
        brake_force: 0.,
        tire_force_height: 0.,
        suspension_impulse: 0.,
        stop_impulse: 0.,
        lateral_impulse: 0.,
        rolling_impulse: 0.,
    }
}
