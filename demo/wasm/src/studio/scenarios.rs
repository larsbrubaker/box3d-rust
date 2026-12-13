//! Ghost collision profiles from shared/ghost_collisions.c (Erin Catto, MIT).
use super::regressions::{block, pos};
use box3d_rust::{
    body::create_body,
    geometry::{Capsule, Sphere},
    hull::create_cylinder,
    math_functions::*,
    mesh::MeshDef,
    shape::*,
    types::*,
    world::World,
};
pub const TRACKS: [&str; 9] = [
    "Flat", "Concave", "Cliff", "Crest", "Bumps", "Internal", "Chamfer", "Rail", "Beams",
];
pub const PROBES: [&str; 5] = ["Box", "H Capsule", "V Capsule", "Sphere", "Cylinder"];

fn profile(index: usize) -> Vec<(f32, f32)> {
    let mut points = vec![(-20., 0.)];
    let drop = 0.05 / 1.5;
    match index {
        1 => return vec![(-20., 20. * 8f32.to_radians().tan()), (0., 0.), (20., 0.)],
        2 => return vec![(-20., 3.), (0., 3.), (0., 0.), (20., 0.)],
        3 => points.extend([(-10., 0.), (0., 1.), (10., 0.)]),
        4 => {
            return (0..=80)
                .map(|i| {
                    let x = -20. + 0.5 * i as f32;
                    (
                        x,
                        if x < -10. {
                            0.
                        } else {
                            0.05 * (1. - (std::f32::consts::PI * x).cos())
                        },
                    )
                })
                .collect()
        }
        5 => {
            return (0..=31)
                .rev()
                .map(|i| (62. - 4. * i as f32, 1. + 0.1 * 1.25_f32.powi(i)))
                .collect()
        }
        6 => {
            for i in 0..30 {
                let x = -8. + i as f32;
                if x >= 20. {
                    break;
                }
                points.extend([(x, 0.), (x + 0.05, -drop), (x + 0.1, -drop), (x + 0.15, 0.)]);
            }
        }
        7 => return vec![(-6., 0.), (0., 0.), (0., 0.35), (0.08, 0.35), (0.08, -0.4)],
        8 => {
            for i in 0..19 {
                let x = -8. + 0.75 * i as f32;
                points.extend([
                    (x + 0.35, 0.),
                    (x + 0.4, -drop),
                    (x + 0.4, -0.8),
                    (x + 0.75, -0.8),
                    (x + 0.75, -drop),
                    (x + 0.8, 0.),
                ]);
            }
        }
        _ => {}
    }
    points.push((20., 0.));
    points
}
fn extrude(terrain: usize, points: &[(f32, f32)]) -> MeshDef {
    let (width, n) = match terrain {
        5 => (6., 3),
        7 => (10., 80),
        _ => (3., 24),
    };
    let mut mesh = MeshDef {
        identify_edges: true,
        ..Default::default()
    };
    let mut samples = vec![points[0]];
    for pair in points.windows(2) {
        let (x, y) = pair[0];
        let dx = pair[1].0 - x;
        let dy = pair[1].1 - y;
        let count = if terrain == 5 || terrain == 7 {
            1
        } else {
            (4. * dx.hypot(dy) - 0.01).ceil().max(1.) as i32
        };
        for i in 1..=count {
            let t = i as f32 / count as f32;
            samples.push((x + t * dx, y + t * dy));
        }
    }
    for (i, &(x, y)) in samples.iter().enumerate() {
        for j in 0..=n {
            let z = width * (2. * j as f32 / n as f32 - 1.);
            mesh.vertices.push(if terrain == 7 {
                Vec3::new(z, y, x)
            } else {
                Vec3::new(x, y, z)
            });
            if j == n || i + 1 == samples.len() {
                continue;
            }
            let a = i as i32 * (n + 1) + j;
            let b = a + 1;
            let c = b + n + 1;
            let d = c - 1;
            let mut triangles = if terrain == 5 || (i as i32 + j) % 2 == 0 {
                [a, b, c, c, d, a]
            } else {
                [a, b, d, b, c, d]
            };
            if terrain == 7 {
                triangles.reverse();
            }
            mesh.indices.extend(triangles);
        }
    }
    mesh
}
pub(super) fn build(w: &mut World, terrain: usize, probe: usize) {
    let points = profile(terrain);
    let mut sd = default_shape_def();
    sd.base_material.friction = 0.;
    super::ghost::ground(w, &sd, extrude(terrain, &points));
    let mut bd = default_body_def();
    let peel = terrain == 5;
    if peel {
        bd.position = pos(65., -1., 0.);
        block(w, &bd, &sd, [140., 1., 30.]);
    }
    bd.type_ = BodyType::Dynamic;
    bd.enable_contact_recycling = false;
    let radius = if peel {
        1.
    } else if probe == 3 {
        0.25
    } else {
        0.2
    };
    let half = if peel { 2. } else { 0.4 };
    if peel {
        bd.position = pos(-55., 80., 0.);
    } else if terrain == 7 {
        bd.position = pos(-5.3, 0.8, -0.15);
        bd.rotation = make_quat_from_axis_angle(VEC3_AXIS_Z, 60f32.to_radians());
        bd.linear_velocity.x = 6.;
    } else {
        let segment = points
            .windows(2)
            .find(|s| s[0].0 <= -16. && s[1].0 > -16.)
            .unwrap();
        let (x, y) = segment[0];
        let slope = (segment[1].1 - y) / (segment[1].0 - x);
        let d = normalize(Vec3::new(1., slope, 0.));
        let lift = radius + 0.01 + if probe == 2 { half } else { 0. };
        bd.position = pos(-16. - lift * d.y, y + (-16. - x) * slope + lift * d.x, 0.);
        bd.rotation = make_quat_from_axis_angle(VEC3_AXIS_Z, slope.atan());
        bd.linear_velocity = if terrain == 8 { 8. * d } else { 6. * d };
    }
    if probe == 0 {
        block(w, &bd, &sd, if peel { [1.; 3] } else { [0.4, 0.2, 0.4] });
        return;
    }
    let body = create_body(w, &bd);
    match probe {
        1 | 2 => {
            let axis = half * if probe == 1 { VEC3_AXIS_Z } else { VEC3_AXIS_Y };
            create_capsule_shape(
                w,
                body,
                &sd,
                &Capsule {
                    center1: -axis,
                    center2: axis,
                    radius,
                },
            );
        }
        3 => {
            create_sphere_shape(
                w,
                body,
                &sd,
                &Sphere {
                    center: VEC3_ZERO,
                    radius,
                },
            );
        }
        _ => {
            let r = if peel { 1. } else { 0.4 };
            create_hull_shape(
                w,
                body,
                &sd,
                &create_cylinder(2. * radius, r, -radius, 16).unwrap(),
            );
        }
    }
}
