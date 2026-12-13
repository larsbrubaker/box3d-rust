//! Reproducible mesh contact cases from sample_manifold.cpp.
//! SPDX-FileCopyrightText: 2026 Erin Catto
//! SPDX-License-Identifier: MIT

use box3d_rust::{math_functions::Vec3 as V, mesh::MeshDef};
use glam::{Quat, Vec3};
pub struct Case {
    pub name: &'static str,
    mesh: &'static str,
    pub half: Vec3,
    pub p: Vec3,
    angles: Vec3,
    pub speculative: bool,
}
impl Case {
    pub fn rotation(&self) -> Quat {
        let a = self.angles * (std::f32::consts::PI / 180.);
        Quat::from_rotation_y(a.y) * Quat::from_rotation_x(a.x) * Quat::from_rotation_z(a.z)
    }
}
pub fn cases(name: &str) -> &'static [Case] {
    match name {
        "Sphere Ghost Manifold" => SPHERE,
        "Hull Ghost Manifold" => HULL,
        _ => &[],
    }
}

const HULL: &[Case] = &[
    Case {
        name: "Flat edge, side face",
        mesh: "Flat",
        half: Vec3::new(0.5, 0.5, 0.5),
        p: Vec3::new(-0.495, 0.49, 0.0),
        angles: Vec3::new(0.0, 0.0, 0.0),
        speculative: true,
    },
    Case {
        name: "Flat edge, corner",
        mesh: "Flat",
        half: Vec3::new(0.5, 0.5, 0.5),
        p: Vec3::new(-0.708, 0.499, 0.0),
        angles: Vec3::new(0.0, 45.0, 0.0),
        speculative: true,
    },
    Case {
        name: "Flat vertex",
        mesh: "Fan",
        half: Vec3::new(0.5, 0.5, 0.5),
        p: Vec3::new(-0.71, 0.499, 0.0),
        angles: Vec3::new(0.0, 45.0, 0.0),
        speculative: true,
    },
    Case {
        name: "Convex edge",
        mesh: "Crest",
        half: Vec3::new(0.5, 0.5, 0.5),
        p: Vec3::new(0.57, 0.959, 0.0),
        angles: Vec3::new(0.0, 0.0, -8.0),
        speculative: true,
    },
    Case {
        name: "Concave edge",
        mesh: "Valley",
        half: Vec3::new(0.5, 0.5, 0.5),
        p: Vec3::new(-0.3, 0.64, 0.0),
        angles: Vec3::new(0.0, 0.0, -20.0),
        speculative: true,
    },
    Case {
        name: "Concave edge, deep",
        mesh: "Valley",
        half: Vec3::new(0.5, 0.5, 0.5),
        p: Vec3::new(-0.314, 0.61, 0.0),
        angles: Vec3::new(0.0, 0.0, -18.0),
        speculative: true,
    },
    Case {
        name: "Ridge, deep",
        mesh: "Ridge",
        half: Vec3::new(0.5, 0.5, 0.5),
        p: Vec3::new(-0.564, 0.579, -0.016),
        angles: Vec3::new(-32.0, -20.0, 8.0),
        speculative: true,
    },
    Case {
        name: "T-junction",
        mesh: "TJunction",
        half: Vec3::new(0.5, 0.5, 0.5),
        p: Vec3::new(-0.708, 0.499, 0.3),
        angles: Vec3::new(0.0, 45.0, 0.0),
        speculative: true,
    },
    Case {
        name: "Open boundary",
        mesh: "Strip",
        half: Vec3::new(0.5, 0.5, 0.5),
        p: Vec3::new(-0.25, 0.49, 0.019),
        angles: Vec3::new(0.0, 5.0, 0.0),
        speculative: true,
    },
    Case {
        name: "Chamfer",
        mesh: "Chamfer",
        half: Vec3::new(16.0 * 0.0254, 36.0 * 0.0254, 16.0 * 0.0254),
        p: Vec3::new(4.0 * 0.0254, 36.0 * 0.0254 - 0.073 * 0.0254, 3.0 * 0.0254),
        angles: Vec3::new(0.0, 0.0, 0.0),
        speculative: false,
    },
    Case {
        name: "Chamfer extended",
        mesh: "ChamferExtended",
        half: Vec3::new(16.0 * 0.0254, 36.0 * 0.0254, 16.0 * 0.0254),
        p: Vec3::new(4.0 * 0.0254, 36.0 * 0.0254 - 0.073 * 0.0254, 3.0 * 0.0254),
        angles: Vec3::new(0.0, 0.0, 0.0),
        speculative: false,
    },
    Case {
        name: "Rail edge",
        mesh: "Rail",
        half: Vec3::new(0.4, 0.2, 0.4),
        p: Vec3::new(0.1, 0.77, -0.15),
        angles: Vec3::new(-15.0, 0.0, 60.0),
        speculative: true,
    },
    Case {
        name: "Saddle ridge",
        mesh: "SaddleRidge",
        half: Vec3::new(0.46, 0.1, 0.5),
        p: Vec3::new(-0.44, 0.096, 0.0),
        angles: Vec3::new(0.0, 0.0, 0.0),
        speculative: true,
    },
    Case {
        name: "Open boundary, snapped neighbors",
        mesh: "Strip",
        half: Vec3::new(0.145, 0.225, 0.155),
        p: Vec3::new(-0.071, 0.26, 0.023),
        angles: Vec3::new(5.0, -23.0, 44.0),
        speculative: true,
    },
    Case {
        name: "Open boundary, rolled",
        mesh: "Strip",
        half: Vec3::new(0.2, 0.1, 0.2),
        p: Vec3::new(0.0, 0.184, 0.25),
        angles: Vec3::new(-15.0, 0.0, 40.0),
        speculative: true,
    },
    Case {
        name: "Rail end",
        mesh: "Rail",
        half: Vec3::new(0.2, 0.2, 0.2),
        p: Vec3::new(0.527, 0.3, 0.0),
        angles: Vec3::new(0.0, 0.0, -30.0),
        speculative: true,
    },
    Case {
        name: "Wave, resting cull",
        mesh: "Wave",
        half: Vec3::new(0.35, 0.17, 0.15),
        p: Vec3::new(0.532, 0.198, -1.175),
        angles: Vec3::new(-3.0, 77.0, -6.0),
        speculative: true,
    },
];
const SPHERE: &[Case] = &[
    Case {
        name: "Flat edge",
        mesh: "Flat",
        half: Vec3::new(0.5, 0.5, 0.5),
        p: Vec3::new(0.0, 0.499, 0.0),
        angles: Vec3::new(0.0, 0.0, 0.0),
        speculative: true,
    },
    Case {
        name: "Flat vertex",
        mesh: "Fan",
        half: Vec3::new(0.5, 0.5, 0.5),
        p: Vec3::new(0.0, 0.499, 0.0),
        angles: Vec3::new(0.0, 0.0, 0.0),
        speculative: true,
    },
    Case {
        name: "Convex edge",
        mesh: "Crest",
        half: Vec3::new(0.5, 0.5, 0.5),
        p: Vec3::new(0.1774, 1.005, 0.0),
        angles: Vec3::new(0.0, 0.0, 0.0),
        speculative: true,
    },
    Case {
        name: "Concave edge",
        mesh: "Ramp",
        half: Vec3::new(0.5, 0.5, 0.5),
        p: Vec3::new(0.1, 0.499, 0.0),
        angles: Vec3::new(0.0, 0.0, 0.0),
        speculative: true,
    },
    Case {
        name: "Saddle vertex",
        mesh: "Saddle",
        half: Vec3::new(0.5, 0.5, 0.5),
        p: Vec3::new(0.0, 1.4363, 0.0),
        angles: Vec3::new(0.0, 0.0, 0.0),
        speculative: true,
    },
];

fn grid(rows: usize, cols: usize, alternate: bool, point: impl Fn(usize, usize) -> V) -> MeshDef {
    let mut d = MeshDef {
        identify_edges: true,
        ..Default::default()
    };
    for row in 0..rows {
        for col in 0..cols {
            d.vertices.push(point(row, col));
            if row + 1 == rows || col + 1 == cols {
                continue;
            }
            let a = (row * cols + col) as i32;
            let b = a + 1;
            let c = b + cols as i32;
            let e = c - 1;
            d.indices.extend(if alternate && (row + col) % 2 != 0 {
                [a, e, b, e, c, b]
            } else {
                [a, e, c, c, b, a]
            });
        }
    }
    d
}
pub fn mesh(case: &Case) -> MeshDef {
    let mut d = MeshDef {
        identify_edges: true,
        ..Default::default()
    };
    match case.mesh {
        "Fan" | "Saddle" => {
            let saddle = case.mesh == "Saddle";
            let (radius, height) = if saddle {
                (1.5, 1.5 * 32f32.to_radians().tan())
            } else {
                (2., 0.)
            };
            d.vertices.push(V::new(0., height, 0.));
            for i in 0..6 {
                let angle = (i as f32 + if saddle { 0. } else { 0.5 }) * std::f32::consts::PI / 3.;
                let y = if saddle && i % 2 == 0 {
                    height - radius * 8f32.to_radians().tan()
                } else {
                    0.
                };
                d.vertices
                    .push(V::new(radius * angle.cos(), y, radius * angle.sin()));
                d.indices.extend([0, 1 + (i + 1) % 6, i + 1]);
            }
        }
        "Strip" => {
            return grid(5, 3, true, |r, c| {
                V::new(c as f32 * 0.5, 0., r as f32 * 0.5 - 1.)
            })
        }
        "Ridge" => {
            return grid(3, 3, false, |r, c| {
                let x = 1.5 * (c as f32 - 1.);
                V::new(x, -x.abs(), r as f32 - 1.)
            })
        }
        "Chamfer" | "ChamferExtended" => {
            let section = [(-1.5, -7.), (-1.5, -1.), (0., 0.), (48., 0.)];
            let offset = usize::from(case.mesh == "Chamfer");
            return grid(5, 4 - offset, false, |r, c| {
                let (x, y) = section[c + offset];
                0.0254 * V::new(x, y, 32. * r as f32 - 64.)
            });
        }
        "Rail" => {
            return grid(3, 3, true, |r, c| {
                V::new(
                    c as f32 * 0.25 - 0.25,
                    [0.175, 0.35, 0.35][r],
                    [0., 0., 0.08][r],
                )
            })
        }
        "SaddleRidge" => {
            for (x, crest, side) in [(-2., -0.004, -0.7), (0., 0., -0.7), (1., 0.3, -0.4)] {
                d.vertices.extend([
                    V::new(x, side, -1.),
                    V::new(x, crest, 0.),
                    V::new(x, side, 1.),
                ]);
            }
            for a in [0, 1, 3, 4] {
                d.indices.extend([a, a + 1, a + 3, a + 3, a + 1, a + 4]);
            }
        }
        "Wave" => {
            return grid(13, 13, true, |r, c| {
                let x = 0.25 * c as f32 - 1.5;
                let z = 0.25 * r as f32 - 1.5;
                V::new(
                    x,
                    0.12 * (2.3 * x + 0.4).sin() * (1.7 * z).cos()
                        + 0.05 * (4.1 * z - 1.3 * x).sin(),
                    z,
                )
            })
        }
        other => {
            let height = 2. * 15f32.to_radians().tan();
            let top = if other == "Crest" { height } else { 0. };
            let right = if other == "Valley" { height } else { 0. };
            let left = if other == "Ramp" {
                2. * 10f32.to_radians().tan()
            } else {
                right
            };
            d.vertices = vec![
                V::new(0., top, -2.),
                V::new(0., top, 2.),
                V::new(-2., left, 0.),
                V::new(2., right, 0.),
            ];
            if other == "TJunction" {
                d.vertices.push(V::new(0., 0., 0.));
                d.indices = vec![0, 2, 1, 4, 1, 3, 0, 4, 3];
            } else {
                d.indices = vec![0, 2, 1, 0, 1, 3];
            }
        }
    }
    d
}
