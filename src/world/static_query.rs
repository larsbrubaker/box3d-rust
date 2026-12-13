//! Read-only queries of the static tree, including during a simulation step.
//! These queries bypass the recording stream and ignore kinematic and dynamic shapes.
use super::query::*;
use super::World;
use crate::{
    distance::ShapeProxy,
    dynamic_tree::TreeStats,
    id::ShapeId,
    math_functions::{Aabb, Pos, Vec3},
    types::QueryFilter,
};

/// Query static bodies only. Does not record the query.
pub fn world_overlap_aabb_static(
    world: &World,
    aabb: Aabb,
    filter: &QueryFilter,
    fcn: impl FnMut(ShapeId) -> bool,
) -> TreeStats {
    overlap_aabb_impl::<true>(world, aabb, filter, fcn)
}

/// Query static bodies only. Does not record the query.
pub fn world_overlap_shape_static(
    world: &World,
    origin: Pos,
    proxy: &ShapeProxy,
    filter: &QueryFilter,
    fcn: impl FnMut(ShapeId) -> bool,
) -> TreeStats {
    overlap_shape_impl::<true>(world, origin, proxy, filter, fcn)
}

/// Query static bodies only. Does not record the query.
pub fn world_cast_ray_static(
    world: &World,
    origin: Pos,
    translation: Vec3,
    filter: &QueryFilter,
    fcn: impl FnMut(ShapeId, Pos, Vec3, f32, u64, i32, i32) -> f32,
) -> TreeStats {
    cast_ray_impl::<true>(world, origin, translation, filter, fcn)
}

/// Query static bodies only. Does not record the query.
pub fn world_cast_shape_static(
    world: &World,
    origin: Pos,
    proxy: &ShapeProxy,
    translation: Vec3,
    filter: &QueryFilter,
    fcn: impl FnMut(ShapeId, Pos, Vec3, f32, u64, i32, i32) -> f32,
) -> TreeStats {
    cast_shape_impl::<true>(world, origin, proxy, translation, filter, fcn)
}
