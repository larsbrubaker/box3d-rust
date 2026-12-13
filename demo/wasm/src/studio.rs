//! Connect the sample modules to a common world visitor without exposing their private state.
pub use crate::benchmark_demo::*;
pub use crate::bodies_demo::{bodies_explode, bodies_reset, bodies_step};
pub use crate::character_demo::*;
pub use crate::determinism_demo::*;
pub use crate::height_field_demo::*;
pub use crate::issues_demo::*;
pub use crate::joint_demo::*;
pub use crate::mesh_demo::*;
pub use crate::query_demo::capsule_cast_ray::*;
pub use crate::query_demo::cast_world::*;
pub use crate::query_demo::initial_overlap::*;
pub use crate::query_demo::long_ray_cast::*;
pub use crate::query_demo::mesh_scale::*;
pub use crate::query_demo::overlap_world::*;
pub use crate::query_demo::ray_curtain::*;
pub use crate::query_demo::shape_cast::*;
pub use crate::ragdoll_demo::*;
pub use crate::robustness_demo::*;
pub use crate::sensor_demo::*;
pub use crate::shapes_demo::*;
pub use crate::sim_demo::capsule_local_from_centers;
pub use crate::world_demo::far::*;
pub use crate::world_demo::far_pyramid::*;
pub use crate::{
    character_demo::dynamic::exports::*,
    continuous_scenes::{basic::*, mesh_drop::*},
    geometry_demo::*,
    interact::{counters_with_sleep, spawn_projectile, LaunchVariant, MouseGrab},
    joint_demo::{basic::*, pendulum::*, structures::*, vehicle::*},
    manifold_demo::*,
    query_demo::{distance_debug::*, shape_cast_debug::*, shape_distance::*, time_of_impact::*},
    replay_demo::*,
    sim_compound::*,
    sim_continuous::*,
    sim_demo::*,
    sim_village::*,
    stacking_scenes::{card::*, cylinder::*, dominoes::*, edge::*, sim_hull_geometry},
    tree_demo::*,
    vis::{hf_triangle_edges, hull_triangles, mesh_triangle_edges},
};
use box3d_rust::{math_functions::Pos, world::World};

#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub enum Family {
    #[default]
    Sim,
    Regression(Regression),
    Replay,
    Diagram,
    Shapes,
    Joints,
    Events,
    Issues,
    Benchmark,
    Character,
    Mesh,
    Ragdoll,
    Robustness,
    Determinism,
    Far,
    FarPyramid,
    Height,
    Bodies,
    Curtain,
    CastWorld,
    Scale,
    Cast,
    Overlap,
    Long,
    Initial,
    CapsuleRay,
}
impl Family {
    pub fn visit<R>(self, f: impl FnOnce(&mut World, Pos) -> R) -> Option<R> {
        match self {
            Self::Replay | Self::Diagram => None,
            Self::Bodies => Some(crate::bodies_demo::studio_world(f)),
            Self::Shapes => Some(crate::shapes_demo::studio_world(f)),
            Self::Joints => Some(crate::joint_demo::studio_world(f)),
            Self::Events => Some(crate::sensor_demo::studio_world(f)),
            Self::Issues => Some(crate::issues_demo::studio_world(f)),
            Self::Benchmark => Some(crate::benchmark_demo::studio_world(f)),
            Self::Character => Some(crate::character_demo::studio_world(f)),
            Self::Mesh => Some(crate::mesh_demo::studio_world(f)),
            Self::Ragdoll => Some(crate::ragdoll_demo::studio_world(f)),
            Self::Robustness => Some(crate::robustness_demo::studio_world(f)),
            Self::Determinism => Some(crate::determinism_demo::studio_world(f)),
            Self::Far => Some(crate::world_demo::far::studio_world(f)),
            Self::FarPyramid => Some(crate::world_demo::far_pyramid::studio_world(f)),
            Self::Height => Some(crate::height_field_demo::studio_world(f)),
            Self::Regression(Regression::FarLocks) => {
                Some(crate::sim_demo::studio_world(|w, _| {
                    f(w, mechanisms::far_origin())
                }))
            }
            Self::Sim | Self::Regression(_) => Some(crate::sim_demo::studio_world(f)),
            Self::Curtain => Some(crate::query_demo::ray_curtain::studio_world(f)),
            Self::CastWorld => Some(crate::query_demo::cast_world::studio_world(f)),
            Self::Scale => Some(crate::query_demo::mesh_scale::studio_world(f)),
            Self::Cast => Some(crate::query_demo::shape_cast::studio_world(f)),
            Self::Overlap => Some(crate::query_demo::overlap_world::studio_world(f)),
            Self::Long => Some(crate::query_demo::long_ray_cast::studio_world(f)),
            Self::Initial => Some(crate::query_demo::initial_overlap::studio_world(f)),
            Self::CapsuleRay => Some(crate::query_demo::capsule_cast_ray::studio_world(f)),
        }
    }
    pub fn read<R>(self, f: impl FnOnce(&World, Pos) -> R) -> Option<R> {
        if self == Self::Replay {
            crate::replay_demo::read_world(f)
        } else {
            self.visit(|w, b| f(w, b))
        }
    }
}

mod restitution;
pub use restitution::{restitution, Bounce};

mod mechanisms;
pub use mechanisms::locked_joints;
mod benchmarks;
mod village;
pub use village::village_casts;
mod contact;
pub use contact::drive as contact_drive;
mod vehicles;
mod wagon;
mod wagon_course;
pub use vehicles::*;
mod scenarios;
pub use regressions::regression_variant;
pub use scenarios::{PROBES, TRACKS};
mod ghost;
mod regressions;
mod wedge;
pub use crate::rng::XorShift32;
pub use regressions::{before_regression_step, regression, Regression};
