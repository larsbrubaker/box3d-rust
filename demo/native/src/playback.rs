use super::*;
use box3d_rust::body::{body_get_motion_locks, body_is_valid, body_set_motion_locks};
use box3d_rust::math_functions::{offset_pos, sub_pos, Vec3 as V};
use box3d_rust::{id::BodyId, types::MotionLocks};

pub struct Pull {
    pub plane: Camera,
    pub depth: f32,
    pub origin: Point,
    pub hit: Vec3,
    pub locks: Option<(BodyId, MotionLocks)>,
}
impl Pull {
    // Use the initial camera basis throughout the gesture. Both screen axes
    // span the plane parallel to the clipping planes at the picked point.
    pub fn target(&self, pos: Point, height: f32) -> Vec3 {
        let pixel = 2. * (0.78_f32 / 2.).tan() * self.depth / height;
        self.hit
            + self.plane.view().inverse().transform_vector3(Vec3::new(
                (pos.x - self.origin.x) as f32,
                (pos.y - self.origin.y) as f32,
                0.,
            )) * pixel
    }
}
fn vector(v: Vec3) -> V {
    V {
        x: v.x,
        y: v.y,
        z: v.z,
    }
}
impl Studio {
    pub fn family(&self) -> Family {
        SCENES[self.group][self.scene].2
    }
    pub fn refresh(&mut self) {
        let n = self.frame.poses.len();
        self.lines.clear();
        if self.family() == Family::Diagram {
            self.diagram();
        } else {
            self.family().read(|w, b| {
                self.frame.sync(w, b);
                self.counts = counters_with_sleep(w);
            });
            self.overlay();
        }
        self.frame.dirty |= n != self.frame.poses.len();
    }
    pub fn controlled(&self) -> bool {
        if self.family() == Family::Regression(Regression::Village) {
            return false;
        }
        matches!(
            self.name(),
            "Driving"
                | "Dynamic Mover"
                | "Geometric Mover"
                | "Rigid Body"
                | "Village"
                | "Contact"
                | "Wagon"
                | "Raycast Vehicle"
        )
    }
    pub fn focus_position(&self) -> Option<Vec3> {
        let data = match self.name() {
            "Wagon" | "Raycast Vehicle" => {
                return self.family().read(|w, _| {
                    let p = vehicle_position(w);
                    Vec3::new(p.x, p.y, p.z)
                })
            }
            "Driving" => joint_chassis_pose(),
            "Contact" => {
                return self.family().read(|w, _| {
                    let p = box3d_rust::body::body_get_position(
                        w,
                        box3d_rust::body::make_body_id(w, 2),
                    );
                    Vec3::new(p.x, p.y, p.z)
                })
            }
            "Village" if self.family() == Family::Sim => sim_village_mover_pose(),
            "Dynamic Mover" | "Geometric Mover" | "Rigid Body" => character_follow_target(),
            _ => return None,
        };
        data.get(..3).map(Vec3::from_slice)
    }
    fn controls(&self) {
        let [w, a, s, d, jump] = self.keys;
        let x = d as i32 as f32 - a as i32 as f32;
        let y = w as i32 as f32 - s as i32 as f32;
        let (sin, cos) = self.camera.yaw.sin_cos();
        match self.name() {
            "Wagon" | "Raycast Vehicle" => {
                self.family().visit(|w, _| drive_vehicle(w, x, y, jump));
            }
            "Driving" => joint_set_drive_input(x, y),
            "Contact" => {
                self.family()
                    .visit(|w, _| contact_drive(w, x * cos - y * sin, -x * sin - y * cos));
            }
            "Village" if self.family() == Family::Sim => {
                sim_village_set_input(x, y, jump, false, -sin, -cos, cos, -sin)
            }
            "Dynamic Mover" | "Geometric Mover" | "Rigid Body" => {
                character_set_third_person(true);
                character_set_camera(self.camera.yaw, self.camera.pitch, self.camera.distance, DT);
                character_set_keys(w, a, s, d, jump, false, false);
                character_set_input(x, y, jump, false, -sin, -cos, cos, -sin);
            }
            _ => {}
        }
    }
    pub fn advance(&mut self) {
        let before = self.focus_position();
        self.controls();
        let dt = DT;
        if self.grab.is_active() {
            self.family().visit(|w, _| self.grab.pre_step(w, dt));
        }
        match self.family() {
            Family::Regression(scene) => {
                before_regression_step(scene, self.steps);
                sim_step(
                    dt,
                    if matches!(scene, Regression::Bricard | Regression::Hinge) {
                        16
                    } else {
                        4
                    },
                );
            }
            Family::Sim => {
                if self.name() == "Village" {
                    sim_village_mover_step(dt);
                    sim_village_query_step(dt);
                }
                sim_step(dt, 4);
            }
            Family::Bodies => {
                bodies_step(dt, 4);
            }
            Family::Benchmark => {
                bench_step(dt, 4);
            }
            Family::Character => {
                character_step(dt, 4);
            }
            Family::Determinism => {
                determinism_step(dt, 4);
            }
            Family::Events => {
                sensor_step(dt, 4);
            }
            Family::Issues => {
                issues_step(dt, 4);
            }
            Family::Joints => {
                joint_step(dt, 4);
            }
            Family::Mesh => {
                mesh_step(dt, 4);
            }
            Family::Ragdoll => {
                ragdoll_step(dt, 4);
            }
            Family::Robustness => {
                robustness_step(dt, 4);
            }
            Family::Shapes => {
                shapes_step(dt, 4);
            }
            Family::Far => {
                world_far_step(dt, 4);
            }
            Family::FarPyramid => {
                world_far_pyramid_step(dt, 4);
            }
            Family::Curtain => rc_step(dt, 4),
            Family::CastWorld => {
                query_step(dt, 4);
            }
            Family::Cast => sc_step(dt, 4),
            Family::Overlap => ow_step(dt, 4),
            Family::Long => self.info = lrc_step(),
            Family::Replay => {
                if replay_is_at_end() {
                    replay_restart();
                }
                replay_step();
            }
            _ => {}
        }
        if let Some(start) = before {
            if let Some(end) = self.focus_position() {
                self.camera.center += end - start;
            }
        }
        self.steps += 1;
    }
    pub fn inspectable(&self) -> bool {
        GROUPS[self.group] == "Manifold"
            || matches!(
                self.name(),
                "Shape Distance" | "CapsulePlane" | "MoverOverlap"
            )
    }
    pub fn inspect(&self, rotate: bool) -> Option<Drag> {
        let pose = match self.name() {
            "Shape Distance" => sd_step(-1)[4..11].to_vec(),
            "CapsulePlane" | "MoverOverlap" => {
                character_poses().chunks_exact(16).next_back()?[..7].to_vec()
            }
            _ => self.info.get(14..21)?.to_vec(),
        };
        let hit = Vec3::from_slice(&pose);
        let depth = -self.camera.view().transform_point3(hit).z;
        Some(Drag::Inspect(
            Pull {
                plane: self.camera,
                depth,
                origin: self.mouse,
                hit,
                locks: None,
            },
            glam::Quat::from_slice(&pose[3..]),
            rotate,
        ))
    }
    pub fn update_inspector(&mut self, p: Vec3, q: glam::Quat) {
        match self.name() {
            "Shape Distance" => sd_set_transform_b(p.x, p.y, p.z, q.x, q.y, q.z, q.w),
            "CapsulePlane" | "MoverOverlap" => {
                character_set_drag(p.x, p.y, p.z);
                character_step(DT, 4);
            }
            _ => {
                self.info[14..17].copy_from_slice(&p.to_array());
                self.info[17..21].copy_from_slice(&q.to_array());
                if !diagrams::diagnostics::handles(self.name()) {
                    manifold_set_transform_b(p.x, p.y, p.z, q.x, q.y, q.z, q.w);
                }
            }
        }
        self.frame.dirty = true;
    }
    pub fn pull(&mut self, o: Vec3, t: Vec3) -> Option<Drag> {
        let plane = self.camera;
        let pyramid = self.name() == "Pyramid2D";
        self.family()
            .visit(|w, base| {
                let start = offset_pos(base, vector(o));
                if !self.grab.begin(w, start, vector(t)) {
                    return None;
                }
                let p = sub_pos(self.grab.mouse_point, base);
                let hit = Vec3::new(p.x, p.y, p.z);
                let depth = (hit - o).dot((plane.center - o).normalize());
                let mut locks = None;
                if pyramid {
                    let body = box3d_rust::joint::joint_get_body_b(w, self.grab.mouse_joint_id);
                    let saved = body_get_motion_locks(w, body);
                    let mut free = saved;
                    free.linear_z = false;
                    body_set_motion_locks(w, body, free);
                    locks = Some((body, saved));
                }
                Some(Drag::Grab(Pull {
                    plane,
                    depth,
                    hit,
                    origin: self.mouse,
                    locks,
                }))
            })
            .flatten()
    }
    pub fn move_pull(&mut self, p: Vec3) {
        self.family()
            .visit(|_, b| self.grab.move_to(offset_pos(b, vector(p))));
    }
    pub fn release(&mut self) {
        self.library.release();
        if let Some(Drag::Grab(pull)) = self.drag.take() {
            self.family().visit(|w, _| {
                self.grab.end(w);
                if let Some((id, locks)) = pull.locks {
                    if body_is_valid(w, id) {
                        body_set_motion_locks(w, id, locks);
                    }
                }
            });
        }
    }
    pub fn throw(&mut self, o: Vec3, t: Vec3) {
        self.family().visit(|w, b| {
            spawn_projectile(
                w,
                offset_pos(b, vector(o)),
                vector(t),
                LaunchVariant::Sphere,
            );
        });
    }
}
