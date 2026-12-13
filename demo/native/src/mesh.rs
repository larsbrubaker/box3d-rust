//! Local meshes are built once per scene. The vertex shader applies the
//! current rigid transforms and fits the roundovers to each shape's size.

use glam::Vec3;
use std::{
    f32::consts::{FRAC_PI_2, TAU},
    ops::Range,
};

pub type Vertex = [f32; 6];
fn vertex(p: Vec3, n: Vec3) -> Vertex {
    [p.x, p.y, p.z, n.x, n.y, n.z]
}

fn quad(out: &mut Vec<Vertex>, [a, b, c, d]: [Vertex; 4]) {
    out.extend([a, b, c, a, c, d]);
}

fn block(out: &mut Vec<Vertex>) {
    for axis in 0..3 {
        for sign in [-1., 1.] {
            let point = |u: usize, v: usize| {
                let steps = [-2., -1., 1., 2.];
                let mut p = Vec3::ZERO;
                p[axis] = sign * 2.;
                p[(axis + 1) % 3] = steps[u];
                p[(axis + 2) % 3] = steps[v];
                let core = p.clamp(Vec3::NEG_ONE, Vec3::ONE);
                vertex(core, (p - core).normalize())
            };
            for u in 0..3 {
                for v in 0..3 {
                    quad(
                        out,
                        [
                            point(u, v),
                            point(u + 1, v),
                            point(u + 1, v + 1),
                            point(u, v + 1),
                        ],
                    );
                }
            }
        }
    }
}

fn round(out: &mut Vec<Vertex>, capsule: bool) {
    let point = |i: usize, j: usize| {
        let a = i as f32 * TAU / 32.;
        let top = j > 8;
        let b = ((j - usize::from(top)) as f32 / 8. - 1.) * FRAC_PI_2;
        let n = Vec3::new(a.cos() * b.cos(), b.sin(), a.sin() * b.cos());
        vertex(
            if capsule {
                if top {
                    Vec3::Y
                } else {
                    Vec3::NEG_Y
                }
            } else {
                Vec3::ZERO
            },
            n,
        )
    };
    for i in 0..32 {
        for j in 0..17 {
            if !capsule && j == 8 {
                continue;
            }
            quad(
                out,
                [
                    point(i, j),
                    point(i + 1, j),
                    point(i + 1, j + 1),
                    point(i, j + 1),
                ],
            );
        }
    }
}

pub struct Geometry {
    pub vertices: Vec<Vertex>,
    pub batches: Vec<(Range<u32>, Range<u32>)>,
    order: Vec<usize>,
}

pub type Instance = [f32; 16];
impl Geometry {
    pub fn build(poses: &[f32], hulls: &[f32]) -> Self {
        let mut vertices = Vec::new();
        let mut batches = Vec::new();
        let mut order = Vec::new();
        for kind in 0..3 {
            let start = order.len() as u32;
            order.extend(
                poses
                    .chunks_exact(13)
                    .enumerate()
                    .filter(|(_, p)| p[10] == kind as f32)
                    .map(|(i, _)| i),
            );
            if order.len() as u32 == start {
                continue;
            }
            let first = vertices.len() as u32;
            if kind == 0 {
                block(&mut vertices)
            } else {
                round(&mut vertices, kind == 2)
            }
            batches.push((first..vertices.len() as u32, start..order.len() as u32));
        }
        let mut tail = hulls;
        for i in 0..poses.len() / 13 {
            if tail.is_empty() {
                break;
            } // Baked tiles follow live shapes.
            let (mesh, rest) = tail[1..].split_at(tail[0] as usize);
            tail = rest;
            if mesh.is_empty() {
                continue;
            }
            let first = vertices.len() as u32;
            for tri in mesh.chunks_exact(9) {
                let [a, b, c] = [0, 3, 6].map(|j| Vec3::from_slice(&tri[j..]));
                let n = (b - a).cross(c - a).normalize_or_zero();
                vertices.extend([a, b, c].map(|p| vertex(p, n)));
            }
            let start = order.len() as u32;
            order.push(i);
            batches.push((first..vertices.len() as u32, start..start + 1));
        }
        Self {
            vertices,
            batches,
            order,
        }
    }

    pub fn instances(&self, poses: &[f32], debug: bool, eye_y: f32) -> Vec<Instance> {
        self.order
            .iter()
            .map(|&i| {
                let p = &poses[i * 13..];
                let fixed = p[11] == 0.;
                let floor =
                    p[10] == 0. && fixed && p[7] >= 8. && p[8] <= 1. && p[9] >= 8. && p[1] < 0.;
                let palette = [0x27c7ce, 0x488fff, 0x7665ee, 0xff8051, 0xffb74d, 0x4ddbd1];
                let rgb: u32 = if fixed {
                    0x52657c
                } else if debug {
                    if p[12] > 0. {
                        0xff8152
                    } else {
                        0x6487ad
                    }
                } else {
                    palette[(i / 3 + i % 2) % palette.len()]
                };
                let mut data = [0.; 16];
                data[..3].copy_from_slice(&p[..3]);
                data[3] = p[10];
                data[4..8].copy_from_slice(&p[3..7]);
                data[8..11].copy_from_slice(&p[7..10]);
                // Mark the bed for both passes. Keep the instance in its batch so
                // crossing the top plane never requires a mesh rebuild.
                data[11] = if !floor {
                    0.
                } else if eye_y <= p[1] + p[8] {
                    -1.
                } else {
                    1.
                };
                for j in 0..3 {
                    data[12 + j] = ((rgb >> (16 - j * 8)) & 255) as f32 / 255.;
                }
                data
            })
            .collect()
    }
}
