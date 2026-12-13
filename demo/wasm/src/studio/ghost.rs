//! Mesh seam stress tests from sample_ghost.cpp (Erin Catto, MIT).
use super::regressions::{block, pos, Regression};
use box3d_rust::{
    body::create_body,
    geometry::{Capsule, Sphere},
    hull::create_cylinder,
    math_functions::*,
    mesh::{create_mesh, MeshDef},
    shape::{create_capsule_shape, create_hull_shape, create_mesh_shape, create_sphere_shape},
    types::*,
    world::World,
};
use std::f32::consts::{SQRT_2, TAU};

fn grid(
    nx: i32,
    nz: i32,
    cell: f32,
    start: f32,
    alternate: bool,
    height: impl Fn(f32, f32) -> f32,
) -> MeshDef {
    let mut mesh = MeshDef {
        identify_edges: true,
        ..Default::default()
    };
    for j in 0..=nz {
        for i in 0..=nx {
            let x = start + i as f32 * cell;
            let z = (j as f32 - 0.5 * nz as f32) * cell;
            mesh.vertices.push(Vec3 {
                x,
                y: height(x, z),
                z,
            });
            let a = j * (nx + 1) + i;
            let c = a + nx + 1;
            if i < nx && j < nz {
                mesh.indices.extend(if alternate && (i + j) % 2 == 1 {
                    [a, c, a + 1, a + 1, c, c + 1]
                } else {
                    [a, c, c + 1, a, c + 1, a + 1]
                });
            }
        }
    }
    mesh
}
fn crest(x: f32, _: f32) -> f32 {
    let angles = [1., 2., 3., 4., 5., 6., 8., 12., 20.];
    let d = x - 5.;
    if !(0.0..49.5).contains(&d) {
        return 0.;
    }
    let slope: f32 = angles[(d / 5.5) as usize] * 0.5;
    (1.5 - (d % 5.5 - 1.5).abs()).max(0.) * slope.to_radians().tan()
}
fn hub(saddle: bool) -> MeshDef {
    let mut mesh = MeshDef {
        identify_edges: true,
        ..Default::default()
    };
    let (spokes, rings, h) = if saddle {
        (6, 1, 1.5 * 32f32.to_radians().tan())
    } else {
        (12, 10, 3. * 10f32.to_radians().tan())
    };
    mesh.vertices.push(h * VEC3_AXIS_Y);
    let mut rand = super::XorShift32::with_seed(12345);
    for ring in 1..=rings {
        for i in 0..spokes {
            let jitter = if saddle { 0. } else { rand.range(-0.15, 0.15) };
            let angle = TAU * (i as f32 + jitter) / spokes as f32;
            let radius = if saddle { 1.5 } else { ring as f32 };
            let y = if saddle {
                if i % 2 == 1 {
                    0.
                } else {
                    h - 1.5 * 8f32.to_radians().tan()
                }
            } else {
                (3. - radius).max(0.) * h / 3.
            };
            mesh.vertices.push(Vec3 {
                x: radius * angle.cos(),
                y,
                z: radius * angle.sin(),
            });
            let a = 1 + (ring - 1) * spokes + i;
            let b = 1 + (ring - 1) * spokes + (i + 1) % spokes;
            if ring == 1 {
                mesh.indices.extend([0, b, a])
            } else {
                mesh.indices
                    .extend([a - spokes, b - spokes, b, a - spokes, b, a]);
            }
        }
    }
    mesh
}
fn ground(w: &mut World, sd: &ShapeDef, mesh: MeshDef) {
    let data = create_mesh(&mesh, None).unwrap();
    let body = create_body(w, &default_body_def());
    create_mesh_shape(w, body, sd, &data, VEC3_ONE);
}
pub fn build(w: &mut World, scene: Regression) {
    use Regression::*;
    let mut sd = default_shape_def();
    sd.base_material.friction = 0.;
    let mut bd = default_body_def();
    bd.type_ = BodyType::Dynamic;
    bd.enable_sleep = false;
    bd.enable_contact_recycling = false;
    let (mesh, start, speed) = match scene {
        Circuit => {
            circuit(w);
            spawn(w, 0);
            return;
        }
        Fine => (
            grid(320, 200, 0.1, -16., true, |_, _| 0.),
            pos(-13., 0.5, -5.),
            3.,
        ),
        Crest => (grid(238, 16, 0.25, 0., true, crest), pos(1., 0.5, 0.), 4.),
        Peak => (hub(false), pos(-6.5, 0.5, 0.), 5.),
        Saddle => (
            hub(true),
            pos(0., 1.5 + 1.5 * 32f32.to_radians().tan(), 0.),
            0.,
        ),
        Diagonal => (
            grid(160, 160, 0.25, -20., false, |x, z| {
                0.1 * (TAU * (x + z) / (SQRT_2 * 6.)).sin()
            }),
            pos(-17.67767, 0.6, -17.67767),
            5.,
        ),
        Scenarios => (
            grid(128, 16, 0.25, -16., true, |_, _| 0.),
            pos(-14., 0.5, 0.),
            6.,
        ),
        _ => unreachable!(),
    };
    ground(w, &sd, mesh);
    bd.position = start;
    bd.linear_velocity = speed * VEC3_AXIS_X;
    match scene {
        Fine => {
            block(w, &bd, &sd, [2., 0.5, 2.]);
            bd.position.z = 5.;
            let c = create_body(w, &bd);
            create_capsule_shape(
                w,
                c,
                &sd,
                &Capsule {
                    center1: -2.5 * VEC3_AXIS_Z,
                    center2: 2.5 * VEC3_AXIS_Z,
                    radius: 0.5,
                },
            );
        }
        Saddle | Diagonal => {
            if scene == Diagonal {
                sd.base_material.friction = 0.6;
                bd.linear_velocity = (speed / SQRT_2) * (VEC3_AXIS_X + VEC3_AXIS_Z);
                bd.angular_velocity = 2. * cross(VEC3_AXIS_Y, bd.linear_velocity);
            }
            let s = create_body(w, &bd);
            create_sphere_shape(
                w,
                s,
                &sd,
                &Sphere {
                    center: VEC3_ZERO,
                    radius: 0.5,
                },
            );
        }
        _ => block(w, &bd, &sd, [0.5; 3]),
    }
}
fn circuit(w: &mut World) {
    let mut mesh = MeshDef {
        identify_edges: true,
        ..Default::default()
    };
    let mut sd = default_shape_def();
    for i in 0..=128 {
        let mut m = sd.base_material;
        m.friction = if i == 128 { 0.01 } else { 0.8 };
        if i < 128 {
            let a = TAU * i as f32 / 128.;
            m.tangent_velocity = 5.
                * Vec3 {
                    x: a.cos(),
                    y: 0.,
                    z: a.sin(),
                };
        }
        sd.materials.push(m);
    }
    let radius = 4.5;
    let profile = [
        (-1.08, 0.35),
        (-1., 0.35),
        (-1., 0.),
        (1., 0.),
        (1., 0.35),
        (1.08, 0.35),
    ];
    let stride = profile.len() as i32;
    let mut index = 0;
    for (section, length) in [16., 2.5 * TAU * radius, 16., 1.5 * TAU * radius]
        .into_iter()
        .enumerate()
    {
        let count = (length / 0.4).ceil() as i32;
        for i in 0..count {
            let t = i as f32 / count as f32;
            let s = t * length;
            let (x, y, z, angle) = match section {
                0 => (
                    s,
                    1. + if (5.0..11.).contains(&s) {
                        0.06 * (s * TAU).cos()
                    } else {
                        0.
                    },
                    0.,
                    0.,
                ),
                1 => {
                    let a = s / radius;
                    (
                        16. + radius * a.sin(),
                        1. + 5. * t,
                        radius * (1. - a.cos()),
                        a,
                    )
                }
                2 => (
                    16. - s,
                    6. + 0.15 * (s / 1.5).floor().min(10.),
                    9.,
                    TAU * 0.5,
                ),
                _ => {
                    let a = s / radius;
                    (
                        -radius * a.sin(),
                        7.5 - 6.5 * t,
                        radius * (1. + a.cos()),
                        a + TAU * 0.5,
                    )
                }
            };
            for (j, &(side, h)) in profile.iter().enumerate() {
                let bank = if section == 3 {
                    side * 0.36 * (5. * t).min(5. * (1. - t)).min(1.)
                } else {
                    0.
                };
                mesh.vertices.push(Vec3 {
                    x: x - side * angle.sin(),
                    y: y + h - bank,
                    z: z + side * angle.cos(),
                });
                if j + 1 < profile.len() {
                    let a = index + j as i32;
                    let b = a + stride;
                    mesh.indices.extend([a, a + 1, b, b, a + 1, b + 1]);
                    let mat = if section == 3 || j != 2 {
                        128
                    } else {
                        ((angle / TAU * 128.).round() as i32 % 128) as u8
                    };
                    mesh.material_indices.extend([mat, mat]);
                }
            }
            index += stride;
        }
    }
    for i in &mut mesh.indices {
        *i %= index;
    }
    ground(w, &sd, mesh);
}
pub fn spawn(w: &mut World, i: u64) {
    let mut bd = default_body_def();
    bd.type_ = BodyType::Dynamic;
    bd.position = pos(3., 1.55, 0.);
    let sd = default_shape_def();
    match i % 3 {
        0 => block(w, &bd, &sd, [0.22; 3]),
        1 => {
            let b = create_body(w, &bd);
            create_sphere_shape(
                w,
                b,
                &sd,
                &Sphere {
                    center: VEC3_ZERO,
                    radius: 0.25,
                },
            );
        }
        _ => {
            let b = create_body(w, &bd);
            create_hull_shape(w, b, &sd, &create_cylinder(0.4, 0.25, -0.2, 16).unwrap());
        }
    }
}
