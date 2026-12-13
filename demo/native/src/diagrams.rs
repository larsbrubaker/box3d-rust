//! Geometry-only demos use the packed data returned by the same Rust
//! queries as the browser samples. Draw witnesses and normals in world space.
pub(super) mod axes;
pub(super) mod diagnostics;
pub(super) mod oracle;
pub(super) mod presets;
use super::*;
use glam::Quat;
use world::Frame;
const Q: Quat = Quat::IDENTITY;
fn v(p: &[f32]) -> Vec3 {
    Vec3::from_slice(p)
}
fn q(p: &[f32]) -> Quat {
    Quat::from_slice(&p[3..])
}
impl Frame {
    fn primitive(&mut self, p: Vec3, r: Quat, size: Vec3, kind: f32) {
        self.poses.extend(p.to_array());
        self.poses.extend(r.to_array());
        self.poses.extend(size.to_array());
        self.poses.extend([kind, 2., 1.]);
        self.triangles.push(0.);
    }
    fn ball(&mut self, p: Vec3, r: f32) {
        self.primitive(p, Q, Vec3::splat(r), 1.);
    }
    fn rod(&mut self, a: Vec3, b: Vec3, r: f32) {
        let d = b - a;
        if d.length_squared() < 1e-12 {
            self.ball(a, r);
            return;
        }
        self.primitive(
            (a + b) * 0.5,
            Quat::from_rotation_arc(Vec3::Y, d.normalize()),
            Vec3::new(r, d.length() / 2., r),
            2.,
        );
    }
    fn solid(&mut self, p: Vec3, r: Quat, data: &[f32]) {
        let mut extent = Vec3::ZERO;
        for t in data.chunks_exact(3) {
            extent = extent.max(v(t).abs());
        }
        self.primitive(p, r, extent, 4.);
        *self.triangles.last_mut().unwrap() = data.len() as f32;
        self.triangles.extend_from_slice(data);
    }
    fn descriptor(&mut self, xf: &[f32], d: &[f32]) {
        let p = v(xf);
        let r = q(xf);
        let a = v(&d[1..]);
        let b = v(&d[4..]);
        match d[0] as u8 {
            0 => self.ball(p + r * a, d[4]),
            1 => self.rod(p + r * a, p + r * b, d[7]),
            2 => self.primitive(p + r * b, r, a, 0.),
            _ => self.solid(p, r, &d[1..10]),
        }
    }
    fn hulls(&mut self, data: &[f32]) {
        let mut block = &data[1..];
        for i in 0..data[0] as usize {
            let n = block[6] as usize;
            let wire = block[7] as usize;
            let offset = (i as f32 - (data[0] - 1.) / 2.) * 3.;
            if n > 0 {
                self.solid(Vec3::X * offset, Q, &block[8..8 + n]);
            }
            block = &block[8 + n + wire..];
        }
    }
}
impl Studio {
    pub fn diagram(&mut self) {
        let name = self.name();
        let group = GROUPS[self.group];
        let f = &mut self.frame;
        f.poses.clear();
        f.triangles.clear();
        let mut hits = 0;
        match group {
            _ if name == "Ghost Oracle" => hits = self.oracle.draw(f, self.raw_contacts),
            _ if diagnostics::handles(name) => {
                hits = diagnostics::draw(
                    f,
                    name,
                    &mut self.info,
                    self.preset,
                    self.raw_contacts,
                    &mut self.axes,
                    &mut self.collision,
                )
            }
            "Manifold" => {
                if self.info.is_empty() {
                    self.info = manifold_reset(self.scene as i32);
                }
                let d = &self.info;
                f.descriptor(&d[7..], &d[21..]);
                f.descriptor(&d[14..], &d[31..]);
                let contact = manifold_step();
                hits = contact[0] as usize;
                for c in contact[7..].chunks_exact(8) {
                    f.ball(v(c), 0.045);
                    f.rod(v(c), v(c) + v(&contact[1..]) * 0.45, 0.014);
                }
            }
            "Geometry" => {
                if self.info.is_empty() {
                    self.info = match name {
                        "Box Hull" => {
                            geometry_box_hull(1., 0.65, 0.85, 0., 0., 0., 20., 30., 0., 1., 1., 1.)
                        }
                        "Hull" => geometry_hull(),
                        "Hull Reduction" => geometry_hull_reduction(0, 64),
                        "Hull Transform" => {
                            geometry_hull_transform(1., 0.8, 1.4, 15., 30., 0., 0., 0., 0.)
                        }
                        _ => geometry_capsule_mass(16),
                    };
                }
                f.hulls(&self.info);
            }
            "Tree" => {
                tree_step_query(true, true, true, (self.steps / 12 % 100) as u32);
                for a in tree_leaf_boxes().chunks_exact(7) {
                    let lo = v(a);
                    let hi = v(&a[3..]);
                    f.primitive((lo + hi) * 0.5, Q, (hi - lo) * 0.5, 0.);
                    let n = f.poses.len();
                    f.poses[n - 2] = a[6] * 2.;
                }
            }
            _ => match name {
                "Shape Cast Debug" => {
                    let d = scd_data();
                    f.solid(Vec3::ZERO, Q, &d[2..11]);
                    for p in d[18..].chunks_exact(3) {
                        f.rod(v(p) + v(&d[11..]), v(p) + v(&d[14..]), d[17]);
                    }
                }
                "Distance Debug" => {
                    let d = dd_data(-1);
                    f.primitive(Vec3::ZERO, Q, Vec3::new(40., 1., 40.), 0.);
                    f.primitive(
                        v(&d) + q(&d) * Vec3::Y * 10.,
                        q(&d),
                        Vec3::new(0.5, 10., 0.5),
                        0.,
                    );
                    f.rod(v(&d[11..]), v(&d[14..]), 0.1);
                }
                "Shape Distance" => {
                    let d = sd_step(-1);
                    f.solid(Vec3::ZERO, Q, &[-1.5, 0., 0., 1.5, 0., 0., 0., 0., 2.]);
                    f.primitive(v(&d[4..]), q(&d[4..]), Vec3::new(0.125, 0.25, 0.5), 0.);
                    f.rod(v(&d[16..]), v(&d[19..]), 0.02);
                }
                "Time of Impact" => {
                    let d = toi_data(0, 0);
                    f.primitive(Vec3::ZERO, Q, v(&d[1..]), 0.);
                    for i in [20, 27, 35] {
                        if i != 35 || d[34] > 0. {
                            f.primitive(v(&d[i..]), q(&d[i..]), v(&d[11..]), 0.);
                        }
                    }
                }
                _ => unreachable!(),
            },
        }
        self.counts = [0.; 7];
        self.counts[2] = hits as f32;
        self.counts[0] = (f.poses.len() / 13) as f32;
    }
    pub fn overlay(&mut self) {
        let family = self.family();
        let name = self.name();
        let f = &mut self.frame;
        match family {
            Family::Regression(Regression::Wagon | Regression::Raycast) => {
                family.read(|w, _| {
                    for (xf, r, h) in vehicle_wheels(w) {
                        let p = Vec3::new(xf.p.x, xf.p.y, xf.p.z);
                        let rot = Quat::from_xyzw(xf.q.v.x, xf.q.v.y, xf.q.v.z, xf.q.s);
                        let at = |i: usize| {
                            let (s, c) = (i as f32 * std::f32::consts::TAU / 20.).sin_cos();
                            p + rot * Vec3::new(c * (r - h), s * (r - h), 0.)
                        };
                        for i in 0..20 {
                            f.rod(at(i), at(i + 1), h);
                            if i % 4 == 0 {
                                f.rod(p, at(i), 0.025);
                            }
                        }
                    }
                });
            }
            Family::Regression(Regression::Village) => {
                family.read(|w, _| {
                    for [a, b] in village_casts(w, self.steps) {
                        f.rod(Vec3::new(a.x, a.y, a.z), Vec3::new(b.x, b.y, b.z), 0.025);
                    }
                });
            }
            Family::Mesh if name == "Creation Benchmark" => {
                if self.info.is_empty() {
                    for tri in benchmark_preview().chunks_exact(18) {
                        self.info.extend_from_slice(&tri[..6]);
                        self.info.extend_from_slice(&tri[9..12]);
                    }
                }
                if !self.info.is_empty() {
                    f.solid(Vec3::ZERO, Q, &self.info);
                }
            }
            Family::Issues if name == "Hull Crash" => {
                let d = issues_hull_crash();
                if d[0] > 0. {
                    f.solid(Vec3::ZERO, Q, &d[2..2 + d[1] as usize]);
                } else {
                    for p in d[4..].chunks_exact(3) {
                        f.ball(v(p), 0.025);
                    }
                }
            }
            Family::Benchmark if name == "Hull" => {
                for d in [bench_mesh_wireframe(), bench_hull_wireframe_b()] {
                    for edge in d.chunks_exact(6) {
                        f.rod(v(edge), v(&edge[3..]), 0.02);
                    }
                }
            }
            Family::Character => {
                for pose in character_poses().chunks_exact(16) {
                    if pose[14] == 2. {
                        f.rod(
                            v(pose) + q(pose) * v(&pose[7..]),
                            v(pose) + q(pose) * v(&pose[10..]),
                            pose[13],
                        );
                    }
                }
                for line in character_debug_segments().chunks_exact(7) {
                    f.rod(v(line), v(&line[3..]), 0.01);
                }
            }
            Family::Sim if name == "Village" => {
                let d = sim_village_mover_pose();
                if d.len() >= 10 {
                    f.rod(v(&d) + v(&d[3..]), v(&d) + v(&d[6..]), d[9]);
                }
            }
            Family::Curtain => {
                for d in rc_rays().chunks_exact(13) {
                    self.lines
                        .push((v(d), if d[6] > 0. { v(&d[7..]) } else { v(&d[3..]) }));
                }
            }
            Family::CastWorld => {
                let d = query_cast();
                f.rod(v(&d[1..]), v(&d[1..]) + v(&d[4..]), 0.025);
                for p in d[9..].chunks_exact(9) {
                    f.ball(v(p), 0.12);
                }
            }
            Family::Scale => {
                let d = msc_cast();
                f.rod(v(&d), v(&d[3..]), 0.015);
                if d[6] > 0. {
                    f.ball(v(&d[8..]), d[11]);
                }
            }
            Family::CapsuleRay => {
                let d = ccray_cast();
                f.rod(v(&d), v(&d[3..]), 0.01);
                if d[6] > 0. {
                    f.ball(v(&d[7..]), 0.04);
                }
            }
            Family::Initial => {
                let d = io_cast();
                f.rod(v(&d), v(&d[3..]), d[6]);
                if d[7] > 0. {
                    f.ball(v(&d[9..]), 0.05);
                }
            }
            Family::Overlap => {
                let d = ow_overlaps();
                for p in d[..25].chunks_exact(5) {
                    f.ball(v(p), p[3]);
                }
                for p in d[25..65].chunks_exact(8) {
                    f.rod(v(p), v(&p[3..]), p[6]);
                }
                for p in d[65..].chunks_exact(5) {
                    f.primitive(v(p), Q, Vec3::splat(p[3]), 0.);
                }
            }
            Family::Cast => {
                let d = sc_casts();
                for p in d[..56].chunks_exact(14) {
                    f.ball(v(&p[5..]), p[3]);
                    f.rod(v(p), v(&p[5..]), 0.015);
                }
                for p in d[56..124].chunks_exact(17) {
                    let off = v(&p[8..]);
                    f.rod(v(p) + off, v(&p[3..]) + off, p[6]);
                }
                for p in d[124..].chunks_exact(18) {
                    f.primitive(v(p) + v(&p[9..]), q(p), Vec3::splat(p[7]), 0.);
                }
            }
            Family::Long => {
                if self.info.is_empty() {
                    self.info = lrc_step();
                }
                let mut d = &self.info[3..];
                while d.len() >= 13 {
                    let n = d[12] as usize;
                    f.rod(v(&d[9..]), v(&d[2..]), 0.02);
                    d = &d[13 + 4 * n..];
                }
            }
            _ => {}
        }
    }
}
