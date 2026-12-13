//! Shared desktop and WASM catalog, including upstream additions to the original web registry.
use box3d_wasm::studio::*;
type Scene = (&'static str, fn() -> u32, Family);
const MAP: &str = include_str!("../../public/meshes/test_map01.obj");
const STAIRS: &str = include_str!("../../public/meshes/stairs.obj");
const BUILDING: &str = include_str!("../../public/meshes/building.obj");
const V1: &str = include_str!("../../public/meshes/voxel_mesh_01.obj");
const V2: &str = include_str!("../../public/meshes/voxel_mesh_02.obj");
const V3: &str = include_str!("../../public/meshes/voxel_mesh_03.obj");
const V4: &str = include_str!("../../public/meshes/voxel_mesh_04.obj");
pub const GROUPS: &[&str] = &[
    "Stacking",
    "Continuous",
    "Compound",
    "Bodies",
    "Benchmark",
    "Character",
    "Collision",
    "Determinism",
    "Events",
    "Geometry",
    "Issues",
    "Joints",
    "Manifold",
    "Mesh",
    "Ragdoll",
    "Robustness",
    "Shapes",
    "World",
    "Tree",
    "Replay",
    "Restitution",
    "Ghost",
    "Vehicle",
];
pub const SCENES: &[&[Scene]] = &[
    &[
        ("Pyramid2D", sim_reset_pyramid, Family::Sim),
        ("Card House", sim_reset_card_house, Family::Sim),
        ("Sphere Stack", sim_reset_sphere_stack, Family::Sim),
        ("Capsule Stack", sim_reset_capsule_stack, Family::Sim),
        ("Single Box", sim_reset_single_box, Family::Sim),
        ("Cylinder", sim_reset_cylinder, Family::Sim),
        ("Cylinder Stack", sim_reset_cylinder_stack, Family::Sim),
        ("Box Stack", sim_reset_stacking, Family::Sim),
        ("Jenga Stack", || sim_reset_jenga(0), Family::Sim),
        ("Dominoes", sim_reset_dominoes, Family::Sim),
        ("Wedge", sim_reset_wedge, Family::Sim),
        ("Arch", sim_reset_arch, Family::Sim),
        ("Double Domino", sim_reset_double_domino, Family::Sim),
        ("Edge Crossing", sim_reset_edge_crossing, Family::Sim),
        ("Capsule tower", || sim_reset_jenga(1), Family::Sim),
    ],
    &[
        (
            "Safety Factor",
            || regression(Regression::Safety),
            Family::Regression(Regression::Safety),
        ),
        ("Thin Wall", sim_reset_thin_wall, Family::Sim),
        ("Bounce House", sim_reset_bounce_house, Family::Sim),
        ("Spinning Stick", sim_reset_spinning_stick, Family::Sim),
        ("Bullet vs Stack", sim_reset_bullet_vs_stack, Family::Sim),
        ("Needle Mesh", sim_reset_needle_mesh, Family::Sim),
        ("Mesh Drop", sim_reset_mesh_drop, Family::Sim),
        ("Rough Mesh Drop", sim_reset_rough_mesh_drop, Family::Sim),
        ("Hump Mesh", sim_reset_hump_mesh, Family::Sim),
        ("Is Fast", sim_reset_is_fast, Family::Sim),
        ("Stall", sim_reset_stall, Family::Sim),
    ],
    &[
        ("Simple", sim_reset_compound_simple, Family::Sim),
        ("Spheres", sim_reset_compound_spheres, Family::Sim),
        ("Hulls", sim_reset_compound_hulls, Family::Sim),
        ("Tile Floor", sim_reset_tile_floor, Family::Sim),
        ("Mesh Tile", sim_reset_mesh_tile, Family::Sim),
        ("Village", sim_reset_village, Family::Sim),
    ],
    &[
        ("Body Type", || bodies_reset(0), Family::Bodies),
        (
            "Spinning Capsule",
            || regression(Regression::Spin),
            Family::Regression(Regression::Spin),
        ),
        (
            "Offset Kinematic",
            || regression(Regression::Offset),
            Family::Regression(Regression::Offset),
        ),
        ("Spinning Book", || bodies_reset(1), Family::Bodies),
        ("Gyroscopic Torque", || bodies_reset(2), Family::Bodies),
        ("Gyroscopic Precession", || bodies_reset(9), Family::Bodies),
        ("Weeble", || bodies_reset(3), Family::Bodies),
        ("Disable", || bodies_reset(4), Family::Bodies),
        ("Cast", || bodies_reset(5), Family::Bodies),
        ("Kinematic", || bodies_reset(6), Family::Bodies),
        ("Lock Mixing", || bodies_reset(7), Family::Bodies),
        ("Fixed Rotation", || bodies_reset(8), Family::Bodies),
        ("Class Ring", || bodies_reset(10), Family::Bodies),
    ],
    &[
        (
            "Large Pyramid",
            bench_reset_large_pyramid,
            Family::Benchmark,
        ),
        ("Wide Pyramid", bench_reset_wide_pyramid, Family::Benchmark),
        (
            "Many Pyramids",
            bench_reset_many_pyramids,
            Family::Benchmark,
        ),
        ("Rain", bench_reset_rain, Family::Benchmark),
        ("Joint Grid", bench_reset_joint_grid, Family::Benchmark),
        (
            "Falling Boxes",
            bench_reset_falling_boxes,
            Family::Benchmark,
        ),
        ("Candy Cups", bench_reset_candy_cups, Family::Benchmark),
        ("Explosion", bench_reset_explosion, Family::Benchmark),
        ("Height Field", bench_reset_height_field, Family::Benchmark),
        ("Falling Trees", || bench_reset_trees(5), Family::Benchmark),
        ("Sensor", || sensor_reset(2), Family::Events),
        ("Washer", bench_reset_washer, Family::Benchmark),
        ("Large World", bench_reset_large_world, Family::Benchmark),
        ("Hull", bench_reset_hull, Family::Benchmark),
        ("Chains", bench_reset_chains, Family::Benchmark),
        ("Destruction", bench_reset_destruction, Family::Benchmark),
        ("Junkyard", bench_reset_junkyard, Family::Benchmark),
        ("Convex Pile", bench_reset_convex_pile, Family::Benchmark),
        (
            "Spinner",
            || regression(Regression::Spinner),
            Family::Regression(Regression::Spinner),
        ),
        (
            "Sleep",
            || regression(Regression::Sleep),
            Family::Regression(Regression::Sleep),
        ),
        (
            "Mesh Drop",
            || regression(Regression::Drop),
            Family::Regression(Regression::Drop),
        ),
        ("SAT vs GJK", || 0, Family::Diagram),
        (
            "Village",
            || regression(Regression::Village),
            Family::Regression(Regression::Village),
        ),
    ],
    &[
        ("CapsulePlane", || character_reset(0), Family::Character),
        ("MoverOverlap", || character_reset(1), Family::Character),
        (
            "Geometric Mover",
            || character_reset_mover(MAP, STAIRS),
            Family::Character,
        ),
        (
            "Dynamic Mover",
            character_reset_dynamic_mover,
            Family::Character,
        ),
        (
            "Rigid Body",
            || character_reset_rigid_body(MAP, STAIRS, BUILDING, V1, V2),
            Family::Character,
        ),
    ],
    &[
        (
            "Ray Curtain",
            || {
                rc_reset();
                0
            },
            Family::Curtain,
        ),
        (
            "Cast World",
            || {
                query_reset();
                query_add_shapes(0, 12);
                0
            },
            Family::CastWorld,
        ),
        (
            "Mesh Scale",
            || {
                msc_reset();
                0
            },
            Family::Scale,
        ),
        (
            "Shape Cast",
            || {
                sc_reset();
                0
            },
            Family::Cast,
        ),
        (
            "Overlap World",
            || {
                ow_reset();
                0
            },
            Family::Overlap,
        ),
        (
            "Long Ray Cast",
            || {
                lrc_reset();
                0
            },
            Family::Long,
        ),
        (
            "Initial Overlap",
            || {
                io_reset();
                0
            },
            Family::Initial,
        ),
        (
            "Shape Cast Debug",
            || {
                scd_data();
                0
            },
            Family::Diagram,
        ),
        (
            "Distance Debug",
            || {
                dd_data(-1);
                0
            },
            Family::Diagram,
        ),
        (
            "Shape Distance",
            || {
                sd_reset();
                0
            },
            Family::Diagram,
        ),
        (
            "Time of Impact",
            || {
                toi_data(0, 0);
                0
            },
            Family::Diagram,
        ),
        (
            "Capsule Cast Ray",
            || {
                ccray_reset();
                0
            },
            Family::CapsuleRay,
        ),
        ("Encroach Cast", || 0, Family::Diagram),
        ("Hull 2D", || 0, Family::Diagram),
    ],
    &[
        ("Falling Ragdolls", determinism_reset, Family::Determinism),
        (
            "Wave Pile",
            determinism_reset_wave_pile,
            Family::Determinism,
        ),
        (
            "Query Spawn",
            determinism_reset_query_spawn,
            Family::Determinism,
        ),
        (
            "Mesh Drop",
            determinism_reset_mesh_drop,
            Family::Determinism,
        ),
    ],
    &[
        ("Sensor Visit", || sensor_reset(0), Family::Events),
        ("Hit", || sensor_reset(3), Family::Events),
        ("Move", || sensor_reset(4), Family::Events),
        ("Joint", || sensor_reset(5), Family::Events),
        ("Persistent Contact", || sensor_reset(6), Family::Events),
        ("Sensor Hits", || sensor_reset(1), Family::Events),
        (
            "Contact",
            || regression(Regression::Contact),
            Family::Regression(Regression::Contact),
        ),
    ],
    &[
        ("Box Hull", || 0, Family::Diagram),
        ("Hull", || 0, Family::Diagram),
        ("Hull Reduction", || 0, Family::Diagram),
        ("Hull Transform", || 0, Family::Diagram),
        ("Capsule Mass", || 0, Family::Diagram),
    ],
    &[
        (
            "Huge Box",
            || regression(Regression::Huge),
            Family::Regression(Regression::Huge),
        ),
        (
            "Heightfield",
            || regression(Regression::Height),
            Family::Regression(Regression::Height),
        ),
        (
            "Turning Platform",
            || regression(Regression::Turning),
            Family::Regression(Regression::Turning),
        ),
        (
            "Translation Locked Platform",
            || regression(Regression::Locked),
            Family::Regression(Regression::Locked),
        ),
        (
            "Thin Wall Push Out",
            || regression(Regression::Wall),
            Family::Regression(Regression::Wall),
        ),
        (
            "Static Load",
            || regression(Regression::Load),
            Family::Regression(Regression::Load),
        ),
        (
            "Bullet Thin Plate",
            || regression(Regression::Plate),
            Family::Regression(Regression::Plate),
        ),
        ("Crash", issues_reset_crash, Family::Issues),
        (
            "Multiple Prismatic",
            issues_reset_multiple_prismatic,
            Family::Issues,
        ),
        ("Hull Crash", issues_reset_hull_crash, Family::Issues),
        ("Convex Jitter", issues_reset_convex_jitter, Family::Issues),
        ("s&box mover", issues_reset_sbox_mover, Family::Issues),
        ("Capsule Mesh", issues_reset_capsule_mesh, Family::Issues),
        (
            "Restitution Overshoot",
            issues_reset_restitution_overshoot,
            Family::Issues,
        ),
        (
            "Slide Twist Off Center Shape",
            issues_reset_slide_twist_off_center,
            Family::Issues,
        ),
        ("GMod Wheel Stack", issues_reset_wheel_stack, Family::Issues),
        (
            "s&box Ghost Collisions",
            issues_reset_sbox_ghost,
            Family::Issues,
        ),
        (
            "Bollard Twist Spring",
            || regression(Regression::Bollard),
            Family::Regression(Regression::Bollard),
        ),
        (
            "Rolling Deck",
            || regression(Regression::Deck),
            Family::Regression(Regression::Deck),
        ),
        (
            "Thin Slab Hull",
            || regression(Regression::Slab),
            Family::Regression(Regression::Slab),
        ),
    ],
    &[
        (
            "Distance Joint",
            || joint_reset_distance(8, 2., 0.7, 1., 100., 100., 0.5, 2., true, false),
            Family::Joints,
        ),
        ("Filter", joint_reset_filter, Family::Joints),
        ("Motor Joint", joint_reset_motor, Family::Joints),
        (
            "Top Down Friction",
            joint_reset_top_down_friction,
            Family::Joints,
        ),
        ("Prismatic", joint_reset_prismatic, Family::Joints),
        ("Spherical", joint_reset_spherical, Family::Joints),
        ("Parallel Spring", joint_reset_parallel, Family::Joints),
        ("Revolute", joint_reset_hinge, Family::Joints),
        ("Weld", joint_reset_weld, Family::Joints),
        ("Wheel", joint_reset_wheel, Family::Joints),
        ("Ball and Chain", joint_reset_chain, Family::Joints),
        (
            "Door",
            || joint_reset_door(10., true, 2., 0.7),
            Family::Joints,
        ),
        ("Bridge", joint_reset_bridge, Family::Joints),
        ("Motion Locks", joint_reset_motion_locks, Family::Joints),
        ("Driving", joint_reset_driving, Family::Joints),
        ("Gear Lift", joint_reset_gear_lift, Family::Joints),
        (
            "Fold Out",
            || regression(Regression::Fold),
            Family::Regression(Regression::Fold),
        ),
        ("Locked Joints", locked_joints, Family::Joints),
        (
            "Motion Lock Joint",
            || regression(Regression::Locks),
            Family::Regression(Regression::Locks),
        ),
        (
            "Spherical Motor Frame",
            || regression(Regression::MotorFrame),
            Family::Regression(Regression::MotorFrame),
        ),
    ],
    &[
        (
            "Sphere vs Sphere",
            || {
                manifold_reset(0);
                0
            },
            Family::Diagram,
        ),
        (
            "Capsule vs Sphere",
            || {
                manifold_reset(1);
                0
            },
            Family::Diagram,
        ),
        (
            "Hull vs Sphere",
            || {
                manifold_reset(2);
                0
            },
            Family::Diagram,
        ),
        (
            "Triangle vs Sphere",
            || {
                manifold_reset(3);
                0
            },
            Family::Diagram,
        ),
        (
            "Capsule vs Capsule",
            || {
                manifold_reset(4);
                0
            },
            Family::Diagram,
        ),
        (
            "Capsule vs Hull",
            || {
                manifold_reset(5);
                0
            },
            Family::Diagram,
        ),
        (
            "Triangle vs Capsule",
            || {
                manifold_reset(6);
                0
            },
            Family::Diagram,
        ),
        (
            "Hull vs Hull",
            || {
                manifold_reset(7);
                0
            },
            Family::Diagram,
        ),
        (
            "Triangle vs Hull",
            || {
                manifold_reset(8);
                0
            },
            Family::Diagram,
        ),
        ("Edge Axis Wedge", || 0, Family::Diagram),
        ("Ghost Oracle", || 0, Family::Diagram),
        ("Hull Culling", || 0, Family::Diagram),
        ("Hull Ghost Manifold", || 0, Family::Diagram),
        ("Sphere Ghost Manifold", || 0, Family::Diagram),
    ],
    &[
        (
            "Wedged Sphere",
            || regression(Regression::Wedge),
            Family::Regression(Regression::Wedge),
        ),
        ("Grid", || mesh_reset(0, 0, 1., 1.), Family::Mesh),
        ("Big Box", || mesh_reset(1, 0, 1., 1.), Family::Mesh),
        ("Box", || mesh_reset(2, 0, 1., 1.), Family::Mesh),
        (
            "Reflection",
            || mesh_reset_reflection(-1., 1., 1.),
            Family::Mesh,
        ),
        (
            "Height Field",
            || hf_reset(32, 32, 2., false) as u32,
            Family::Height,
        ),
        (
            "Viewer",
            || mesh_reset_viewer(BUILDING, true, true, true, 0.1),
            Family::Mesh,
        ),
        (
            "Creation Benchmark",
            || mesh_reset_benchmark(V1, V2, V3, V4),
            Family::Mesh,
        ),
        ("Voxel", || mesh_reset_voxel(V1), Family::Mesh),
        ("Hollow Box", mesh_reset_hollow_box, Family::Mesh),
    ],
    &[
        ("Box", || ragdoll_reset_scene(0), Family::Ragdoll),
        ("Mesh", || ragdoll_reset_scene(1), Family::Ragdoll),
        ("Pile", || ragdoll_reset_scene(2), Family::Ragdoll),
        ("Incline", || ragdoll_reset_scene(3), Family::Ragdoll),
    ],
    &[
        (
            "HighMassRatio1",
            || robustness_reset_scene(0),
            Family::Robustness,
        ),
        (
            "Tiny Pyramid",
            || robustness_reset_scene(1),
            Family::Robustness,
        ),
        (
            "Overlap Recovery",
            || robustness_reset_scene(2),
            Family::Robustness,
        ),
        (
            "Overflow Color Pile",
            || robustness_reset_scene(3),
            Family::Robustness,
        ),
        (
            "Bricard Linkage",
            || regression(Regression::Bricard),
            Family::Regression(Regression::Bricard),
        ),
        (
            "Hinge Joint Motors",
            || regression(Regression::Hinge),
            Family::Regression(Regression::Hinge),
        ),
    ],
    &[
        ("Inclined Plane", || shapes_reset(0), Family::Shapes),
        ("Rolling Resistance", || shapes_reset(1), Family::Shapes),
        ("High Resistance", || shapes_reset(2), Family::Shapes),
        ("Isotropic Friction", || shapes_reset(3), Family::Shapes),
        ("Slide Twist", || shapes_reset(4), Family::Shapes),
        ("Restitution", || shapes_reset(5), Family::Shapes),
        ("Static Invoke", || shapes_reset(6), Family::Shapes),
        ("Conveyor Belt", || shapes_reset(7), Family::Shapes),
        (
            "Conveyor Mesh",
            || shapes_reset_conveyor(include_str!("../../public/meshes/conveyor.obj")),
            Family::Shapes,
        ),
        ("Wind", || shapes_reset(9), Family::Shapes),
        ("Wind Drop", || shapes_reset(10), Family::Shapes),
        ("Wind Flap", || shapes_reset(11), Family::Shapes),
    ],
    &[
        ("Far Stack", || world_far_reset_stack(10.), Family::Far),
        ("Far Pyramid", world_reset_far_pyramid, Family::FarPyramid),
        ("Far Ragdolls", world_far_reset_ragdolls, Family::Far),
        ("Far Mesh Drop", world_far_reset_mesh_drop, Family::Far),
        (
            "Far Motion Lock",
            || regression(Regression::FarLocks),
            Family::Regression(Regression::FarLocks),
        ),
    ],
    &[(
        "Benchmark",
        || {
            tree_reset(0, include_str!("../../public/data/trees/bounds01.txt"));
            0
        },
        Family::Diagram,
    )],
    &[("Viewer", load_sample, Family::Replay)],
    &[
        ("Varying", || restitution(Bounce::Varying), Family::Sim),
        (
            "Single Box Restitution",
            || restitution(Bounce::Box),
            Family::Sim,
        ),
        (
            "Single Sphere Restitution",
            || restitution(Bounce::Sphere),
            Family::Sim,
        ),
        (
            "Sphere Stack Restitution",
            || restitution(Bounce::Stack),
            Family::Sim,
        ),
        (
            "Restitution Propagation",
            || restitution(Bounce::Propagation),
            Family::Sim,
        ),
        ("Box Restitution", || restitution(Bounce::Flat), Family::Sim),
        (
            "Rotated Box Restitution",
            || restitution(Bounce::Rotated),
            Family::Sim,
        ),
        (
            "Two Box Restitution",
            || restitution(Bounce::Pair),
            Family::Sim,
        ),
        (
            "Sphere Restitution",
            || restitution(Bounce::Spheres),
            Family::Sim,
        ),
        (
            "Bounce Impulse",
            || restitution(Bounce::Impulse),
            Family::Sim,
        ),
    ],
    &[
        (
            "Conveyor Circuit",
            || regression(Regression::Circuit),
            Family::Regression(Regression::Circuit),
        ),
        (
            "Crest Ladder",
            || regression(Regression::Crest),
            Family::Regression(Regression::Crest),
        ),
        (
            "Diagonal Roll",
            || regression(Regression::Diagonal),
            Family::Regression(Regression::Diagonal),
        ),
        (
            "Fine Mesh Load",
            || regression(Regression::Fine),
            Family::Regression(Regression::Fine),
        ),
        (
            "Hub Peak",
            || regression(Regression::Peak),
            Family::Regression(Regression::Peak),
        ),
        (
            "Saddle Vertex",
            || regression(Regression::Saddle),
            Family::Regression(Regression::Saddle),
        ),
        (
            "Scenarios",
            || regression(Regression::Scenarios),
            Family::Regression(Regression::Scenarios),
        ),
    ],
    &[
        (
            "Raycast Vehicle",
            || regression(Regression::Raycast),
            Family::Regression(Regression::Raycast),
        ),
        (
            "Wagon",
            || regression(Regression::Wagon),
            Family::Regression(Regression::Wagon),
        ),
    ],
];

// Replay files include the writer's pointer width. Generate the identical
// five-second Box Stack recording on 64-bit hosts with their own layout.
fn load_sample() -> u32 {
    #[cfg(target_pointer_width = "32")]
    let recording = include_bytes!("../../public/recordings/sample.b3rec");
    #[cfg(target_pointer_width = "64")]
    let recording = {
        sim_reset_stacking();
        sim_start_recording();
        for _ in 0..300 {
            sim_step(super::DT, 4);
        }
        &sim_stop_recording()
    };
    replay_load(recording) as u32
}
