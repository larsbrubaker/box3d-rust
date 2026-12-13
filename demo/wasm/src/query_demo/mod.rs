//! Collision samples — faithful ports of `box3d-cpp-reference/samples/sample_collision.cpp`.
//!
//! Each C `RegisterSample( "Collision", … )` becomes one submodule with its own
//! `wasm_bindgen` export set and its own thread-local `STATE`. The shared demo
//! page (`demo/src/demos/queries.ts`) dispatches to the matching export family by
//! the registry scene slug.
//!
//! - [`cast_world`] — Cast World (ray/sphere/capsule/box casts, verified values).
//! - [`shared`] — the `CastContext` accumulator + `RayCastClosestCallback` logic
//!   reused by the ray/shape-cast samples.

pub(crate) mod cast_world;
pub mod shared;

pub(crate) mod capsule_cast_ray;
pub(crate) mod distance_debug;
pub(crate) mod initial_overlap;
pub(crate) mod long_ray_cast;
pub(crate) mod mesh_scale;
pub(crate) mod overlap_world;
pub(crate) mod ray_curtain;
pub(crate) mod shape_cast;
pub(crate) mod shape_cast_debug;
pub(crate) mod shape_distance;
pub(crate) mod time_of_impact;
