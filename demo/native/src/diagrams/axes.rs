//! Hull Culling and Edge Axis Wedge, from upstream sample_manifold.cpp (MIT).
use super::*;
use box3d_rust::{
    constants::{linear_slop, speculative_distance},
    hull::*,
    manifold::{compute_separating_axis, get_best_axis, AxisQuery},
    math_functions as m,
};
use std::f32::consts::TAU;
fn g(v: m::Vec3) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}
fn b(v: Vec3) -> m::Vec3 {
    m::Vec3::new(v.x, v.y, v.z)
}
fn transform(p: Vec3, q: Quat) -> m::Transform {
    m::Transform::new(
        b(p),
        m::Quat {
            v: b(q.xyz()),
            s: q.w,
        },
    )
}
fn ends(h: &HullData, i: usize) -> [Vec3; 2] {
    [i, i + 1].map(|j| g(get_hull_points(h)[get_hull_edges(h)[j].origin as usize]))
}
fn arc(h: &HullData, i: usize) -> [Vec3; 2] {
    [i, i + 1].map(|j| g(get_hull_planes(h)[get_hull_edges(h)[j].face as usize].normal))
}
fn peak([u, v]: [Vec3; 2], d: Vec3) -> (Vec3, f32) {
    let axis = u.cross(v).normalize_or_zero();
    let p = (d - d.dot(axis) * axis).try_normalize().unwrap_or(u);
    let nearest = u.angle_between(p).min(v.angle_between(p)).to_degrees();
    (
        p,
        if u.dot(d) >= u.dot(v) * v.dot(d) && v.dot(d) >= u.dot(v) * u.dot(d) {
            -nearest
        } else {
            nearest
        },
    )
}
fn arcs(h: &HullData, q: Quat, a: &AxisQuery) -> Option<[[Vec3; 2]; 2]> {
    let i = usize::try_from(a.edge.index_a).ok()?;
    let j = usize::try_from(a.edge.index_b).ok()?;
    Some([arc(h, i), arc(h, j).map(|v| -(q * v))])
}
#[derive(Clone, Copy)]
pub enum Command {
    Hull,
    Find,
    Bound,
    Normals,
    Culled,
    Spheres,
}
pub struct Inspector {
    pub shape: usize,
    pub bound: usize,
    pub normals: bool,
    pub culled: bool,
    pub spheres: bool,
    seed: u32,
    pub text: String,
}
impl Default for Inspector {
    fn default() -> Self {
        Self {
            shape: 0,
            bound: 3,
            normals: true,
            culled: true,
            spheres: true,
            seed: 12345,
            text: String::new(),
        }
    }
}
impl Inspector {
    pub fn command(&mut self, cmd: Command, wedge: bool, info: &mut Vec<f32>) {
        match cmd {
            Command::Hull => {
                self.shape = (self.shape + 1) % if wedge { 3 } else { 2 };
                self.seed = 12345;
                info.clear();
            }
            Command::Find => info.clear(),
            Command::Bound => self.bound = (self.bound + 1) % 4,
            Command::Normals => self.normals = !self.normals,
            Command::Culled => self.culled = !self.culled,
            Command::Spheres => self.spheres = !self.spheres,
        }
    }
    pub fn hull(&self, wedge: bool) -> HullData {
        match (wedge, self.shape) {
            (true, 0) => make_box_hull(2., 0.25, 1.).base,
            (true, 1) => create_hull(
                &[
                    Vec3::ONE,
                    Vec3::new(1., -1., -1.),
                    Vec3::new(-1., 1., -1.),
                    Vec3::new(-1., -1., 1.),
                ]
                .map(b),
                4,
            )
            .unwrap(),
            (false, 1) => create_cylinder(2., 2., -1., 32).unwrap(),
            _ => create_complex_hull(2.).unwrap(),
        }
    }
    fn random(&mut self) -> f32 {
        self.seed = self.seed.wrapping_mul(1664525).wrapping_add(1013904223);
        (self.seed >> 8) as f32 / 16777216.
    }
    fn direction(&mut self) -> Vec3 {
        loop {
            let v = 2. * Vec3::new(self.random(), self.random(), self.random()) - Vec3::ONE;
            if (0.01..=1.).contains(&v.length_squared()) {
                return v.normalize();
            }
        }
    }
    pub fn search(&mut self, h: &HullData) -> (Vec3, Quat) {
        let mut pose = (Vec3::Y, Q);
        for _ in 0..500 {
            let d = self.direction();
            let q = Quat::from_axis_angle(self.direction(), TAU * self.random());
            let mut lo = 0.;
            let mut hi = 1.1 * (g(h.aabb.upper_bound) - g(h.aabb.lower_bound)).length();
            for _ in 0..24 {
                let mid = 0.5 * (lo + hi);
                let a = compute_separating_axis(h, h, transform(mid * d, q), false);
                if get_best_axis(&a).separation < -0.02 {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            pose = (hi * d, q);
            let a = compute_separating_axis(h, h, transform(hi * d, q), false);
            if a.edge.separation - a.face_a.separation.max(a.face_b.separation) < 0.02 {
                continue;
            }
            let delta = hi * d + q * g(h.center) - g(h.center);
            if arcs(h, q, &a).is_some_and(|pair| pair.iter().any(|&uv| peak(uv, delta).1 >= 10.)) {
                break;
            }
        }
        pose
    }
    pub fn wedge(&mut self, f: &mut Frame, h: &HullData, p: Vec3, q: Quat) {
        let center = Vec3::new(-10., 1., 0.);
        let a = compute_separating_axis(h, h, transform(p, q), false);
        let Some(pair) = arcs(h, q, &a) else {
            self.text = "No edge pair".into();
            return;
        };
        let delta = p + q * g(h.center) - g(h.center);
        let mut degrees = [0.; 2];
        for (j, [u, v]) in pair.into_iter().enumerate() {
            let (pk, out) = peak([u, v], delta);
            degrees[j] = out;
            let axis = u.cross(v).normalize_or_zero();
            let tangent = axis.cross(u);
            let at = |x: f32| center + 2. * (x.cos() * u + x.sin() * tangent);
            for i in 0..64 {
                f.rod(
                    at(TAU * i as f32 / 64.),
                    at(TAU * (i + 1) as f32 / 64.),
                    0.008,
                );
            }
            let step = u.angle_between(v) / 32.;
            for i in 0..32 {
                f.rod(at(step * i as f32), at(step * (i + 1) as f32), 0.04);
            }
            f.ball(center + 2. * pk, 0.08);
            let [x, y] = if j == 0 {
                ends(h, a.edge.index_a as usize)
            } else {
                ends(h, a.edge.index_b as usize).map(|v| p + q * v)
            };
            f.rod(x, y, 0.045);
            if j == 0 {
                let mid = 0.5 * (x + y);
                f.rod(mid, mid + g(a.edge.normal), 0.035);
            }
        }
        f.rod(center, center + 2. * g(a.edge.normal), 0.045);
        f.rod(center, center + 2. * delta.normalize_or_zero(), 0.022);
        let margin = a.edge.separation - a.face_a.separation.max(a.face_b.separation);
        self.text = format!(
            "Edge margin {margin:.4}    Outside A {:.1}°    B {:.1}°",
            degrees[0], degrees[1]
        );
    }
}
fn keep(h: &HullData, i: usize, p: Vec3, bound: f32) -> bool {
    let [a, b] = [i, i + 1].map(|j| {
        let plane = get_hull_planes(h)[get_hull_edges(h)[j].face as usize];
        g(plane.normal).dot(p) - plane.offset
    });
    let c = get_hull_edge_cosines(h)[i / 2];
    let hi = a.max(b);
    let u = a.min(b) - c * hi;
    let s = 1. - c * c;
    hi >= bound || (u >= 0. && (u * u >= (bound - hi) * (bound + hi) * s || s < 1e-6))
}
impl Inspector {
    pub fn culling(&mut self, f: &mut Frame, h: &HullData, p: Vec3, q: Quat) {
        let center = g(h.center);
        let delta = p + q * center - center;
        let radius = 2. * h.inner_radius;
        let slack = linear_slop() + 0.001 * (delta.length() + radius);
        let local = [delta, q.inverse() * -delta];
        let poses = [(Vec3::ZERO, Q), (p, q)];
        let mut best = f32::NEG_INFINITY;
        let mut probes = [Vec3::ZERO; 2];
        let mut tested = 0;
        let vertices = get_hull_points(h);
        let planes = get_hull_planes(h);
        for side in 0..2 {
            let (x, r) = poses[side];
            let other: Vec<_> = vertices
                .iter()
                .map(|&v| {
                    if side == 0 {
                        p + q * g(v)
                    } else {
                        q.inverse() * (g(v) - p)
                    }
                })
                .collect();
            let dots: Vec<_> = planes
                .iter()
                .map(|plane| g(plane.normal).dot(local[side]))
                .collect();
            let seed = (0..dots.len())
                .max_by(|&a, &b| dots[a].total_cmp(&dots[b]))
                .unwrap();
            let separation = |i: usize| {
                let n = g(planes[i].normal);
                let probe = *other
                    .iter()
                    .min_by(|a, b| n.dot(**a).total_cmp(&n.dot(**b)))
                    .unwrap();
                (n.dot(probe) - planes[i].offset, probe)
            };
            let (mut sep, mut probe) = separation(seed);
            let floor = best.max(sep).min(speculative_distance());
            for (i, plane) in planes.iter().enumerate() {
                if dots[i] - radius + slack < floor.max(sep) {
                    continue;
                }
                tested += 1;
                let (s, v) = separation(i);
                if s > sep {
                    sep = s;
                    probe = v;
                }
                if self.normals {
                    let n = g(plane.normal);
                    let origin = x + r * (center + (plane.offset - center.dot(n)) * n);
                    f.rod(origin, origin + 0.4 * (r * n), 0.018);
                }
                if sep > speculative_distance() {
                    break;
                }
            }
            best = best.max(sep);
            probes[side] = probe;
            if best > speculative_distance() {
                break;
            }
        }
        let count = get_hull_edges(h).len() / 2;
        let mut kept = [vec![false; count], vec![false; count]];
        if best <= speculative_distance() {
            for side in 0..2 {
                for (i, keep_edge) in kept[side].iter_mut().enumerate() {
                    *keep_edge = self.bound & 1 == 0
                        || keep(
                            h,
                            2 * i,
                            center + local[side],
                            best + h.inner_radius - slack,
                        );
                }
            }
            let [a, b] = kept.each_ref().map(|e| e.iter().filter(|x| **x).count());
            if self.bound & 2 != 0 && b * a.div_ceil(4) >= 10 {
                let limit = best - 0.1 * linear_slop() - 0.001 * (delta.length() + radius);
                for side in 0..2 {
                    for (i, keep_edge) in kept[side].iter_mut().enumerate() {
                        *keep_edge &= keep(h, 2 * i, probes[side], limit);
                    }
                }
            }
        }
        for (j, (x, r)) in poses.into_iter().enumerate() {
            for (i, &active) in kept[j].iter().enumerate() {
                if active || self.culled {
                    let [a, b] = ends(h, i * 2).map(|v| x + r * v);
                    f.rod(a, b, if active { 0.026 } else { 0.006 });
                }
            }
            if self.spheres {
                for (a, b) in [(Vec3::X, Vec3::Y), (Vec3::Y, Vec3::Z), (Vec3::Z, Vec3::X)] {
                    let at = |i: f32| {
                        let (s, c) = (TAU * i / 48.).sin_cos();
                        x + r * (center + h.inner_radius * (s * a + c * b))
                    };
                    for i in 0..48 {
                        f.rod(at(i as f32), at((i + 1) as f32), 0.009);
                    }
                }
            }
        }
        let [a, b] = kept.each_ref().map(|e| e.iter().filter(|x| **x).count());
        self.text = format!(
            "Faces tested {tested} / {}    Edges kept {a} × {b}    Pairs {} / {}",
            2 * planes.len(),
            a * b,
            count * count
        );
    }
}
