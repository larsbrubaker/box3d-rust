//! Draft, hitch, roll and hoof follow from upstream shared/wagon.c (MIT).
use box3d_rust::{
    body::*,
    geometry::{compute_capsule_mass, Capsule},
    hull::*,
    id::*,
    joint::*,
    math_functions::*,
    shape::*,
    types::*,
    world::*,
};
const BOLT: Vec3 = Vec3 {
    x: 1.,
    y: 0.65,
    z: 0.,
};
const H: f32 = 1. / 60.;
#[derive(Default)]
struct Spring {
    angle: f32,
    rate: f32,
}
impl Spring {
    fn follow(&mut self, target: f32, init: bool) -> f32 {
        let omega = 6. * PI;
        if init {
            self.angle = target;
            self.rate = 0.;
        }
        self.rate = (self.rate + H * omega * omega * (target - self.angle))
            / (1. + 2. * omega * H + omega * omega * H * H);
        self.angle += H * self.rate;
        self.angle
    }
}
pub struct Draft {
    anchor: BodyId,
    leg: JointId,
    shaft: JointId,
    tug: JointId,
    roll: JointId,
    shaft_pitch: Spring,
    horse_pitch: Spring,
    target: f32,
    strain: f32,
    spent: bool,
    effort: f32,
    pub gait: usize,
    previous: f32,
}
pub fn create(w: &mut World, b: BodyId) -> Draft {
    let mut points = vec![];
    for x in [-1.6, 1.25] {
        for y in [0.57, 1.75] {
            for z in [-0.8, 0.8] {
                points.push(Vec3::new(x, y, z));
            }
        }
    }
    points.extend([Vec3::new(3., 1.2, 0.), Vec3::new(3., 1.75, 0.)]);
    let mut sd = default_shape_def();
    sd.filter.category_bits = 2;
    sd.base_material.friction = 0.1;
    sd.density = 0.;
    create_hull_shape(w, b, &sd, &create_hull(&points, 10).unwrap());
    let mut md = compute_hull_mass(
        &make_box_hull(1.6, 0.2, 0.6).base,
        700. / (8. * 1.6 * 0.2 * 0.6),
    );
    md.center = Vec3::new(-0.1, 0.8, 0.);
    body_set_mass_data(w, b, md);
    let mut d = Draft {
        anchor: NULL_BODY_ID,
        leg: NULL_JOINT_ID,
        shaft: NULL_JOINT_ID,
        tug: NULL_JOINT_ID,
        roll: NULL_JOINT_ID,
        shaft_pitch: Spring::default(),
        horse_pitch: Spring::default(),
        target: 0.,
        strain: 0.,
        spent: false,
        effort: 0.,
        gait: 1,
        previous: 0.,
    };
    let (pose, _) = d.pose(w, b, 0., true);
    let mut bd = default_body_def();
    bd.position = pose.p;
    d.anchor = create_body(w, &bd);
    bd.type_ = BodyType::Dynamic;
    bd.rotation = pose.q;
    bd.gravity_scale = 0.;
    let horse = create_body(w, &bd);
    let capsule = Capsule {
        center1: Vec3::new(-0.7, 1.55, 0.),
        center2: Vec3::new(0.7, 1.55, 0.),
        radius: 0.4,
    };
    sd.density = 100. / compute_capsule_mass(&capsule, 1.).mass;
    create_capsule_shape(w, horse, &sd, &capsule);
    let mut lock = default_motion_lock_joint_def();
    lock.base.body_id_a = d.anchor;
    lock.base.body_id_b = horse;
    lock.lock_linear_z = true;
    lock.lock_angular_xy = true;
    d.leg = create_motion_lock_joint(w, &lock);
    lock.base.body_id_a = b;
    lock.lock_angular_xy = false;
    lock.lock_linear_x = true;
    lock.base.local_frame_a.p = BOLT;
    d.shaft = create_motion_lock_joint(w, &lock);
    lock.lock_linear_x = false;
    d.tug = create_motion_lock_joint(w, &lock);
    let mut roll = default_parallel_joint_def();
    roll.base.body_id_a = create_body(w, &default_body_def());
    roll.base.body_id_b = b;
    roll.base.local_frame_b =
        Transform::new(md.center, make_quat_from_axis_angle(VEC3_AXIS_X, -PI / 2.));
    roll.base.local_frame_a.q = roll.base.local_frame_b.q;
    roll.hertz = 1.;
    roll.damping_ratio = 1.;
    roll.max_torque = 700. * length(w.gravity) * 0.725;
    d.roll = create_parallel_joint(w, &roll);
    d.frames(w, b, pose, 0.);
    d
}
impl Draft {
    fn pose(&mut self, w: &World, b: BodyId, steer: f32, init: bool) -> (WorldTransform, Vec3) {
        let t = body_get_transform(w, b);
        let bolt = transform_world_point(t, BOLT);
        let mut dir = rotate_vector(
            mul_quat(t.q, make_quat_from_axis_angle(VEC3_AXIS_Y, steer)),
            VEC3_AXIS_X,
        );
        dir.y = 0.;
        dir = normalize(dir);
        let mut filter = default_query_filter();
        filter.category_bits = 2;
        filter.mask_bits = !2;
        let mut rise = 0.;
        for _ in 0..3 {
            let reach = 1.65 * self.target.cos();
            let [a, c] = [0.7, -0.7].map(|side| {
                let o = offset_pos(bolt, (reach + side) * dir + 2.2 * VEC3_AXIS_Y);
                let hit = world_cast_ray_closest(w, o, -6.05 * VEC3_AXIS_Y, &filter);
                (hit.hit && hit.fraction > 0.).then(|| sub_pos(hit.point, bolt).y)
            });
            let Some(first) = a.or(c) else { break };
            let last = c.unwrap_or(first);
            rise = (first - last).clamp(
                1.4 * (-25_f32).to_radians().tan(),
                1.4 * 35_f32.to_radians().tan(),
            );
            let ground = first.max(last) - 0.5 * rise.abs();
            self.target = ((ground + 1.1) / 1.65)
                .clamp((-25_f32).to_radians().sin(), (PI / 4.).sin())
                .asin();
        }
        let pitch = self.shaft_pitch.follow(self.target, init);
        let heading = pitch.cos() * dir + pitch.sin() * VEC3_AXIS_Y;
        let p = offset_pos(bolt, 1.65 * heading - 1.1 * VEC3_AXIS_Y);
        let q = mul_quat(
            make_quat_from_axis_angle(VEC3_AXIS_Y, (-dir.z).atan2(dir.x)),
            make_quat_from_axis_angle(VEC3_AXIS_Z, self.horse_pitch.follow(rise.atan2(1.4), init)),
        );
        (WorldTransform { p, q }, heading)
    }
    fn frames(&self, w: &mut World, b: BodyId, horse: WorldTransform, steer: f32) {
        let t = body_get_transform(w, b);
        if length(sub_pos(horse.p, body_get_position(w, self.anchor))) > 10. {
            body_set_transform(w, self.anchor, horse.p, QUAT_IDENTITY);
        }
        let anchor = body_get_transform(w, self.anchor);
        let turn = make_quat_from_axis_angle(VEC3_AXIS_Y, steer);
        let leg = mul_quat(
            mul_quat(t.q, turn),
            make_quat_from_axis_angle(VEC3_AXIS_X, -PI / 2.),
        );
        joint_set_local_frame_a(
            w,
            self.leg,
            inv_mul_world_transforms(anchor, WorldTransform { p: horse.p, q: leg }),
        );
        joint_set_local_frame_b(
            w,
            self.leg,
            Transform::new(VEC3_ZERO, inv_mul_quat(horse.q, leg)),
        );
        let tug = BOLT + 1.65 * rotate_vector(turn, VEC3_AXIS_X);
        joint_set_local_frame_a(w, self.tug, Transform::new(tug, turn));
        for (id, p) in [(self.tug, tug), (self.shaft, BOLT)] {
            joint_set_local_frame_b(
                w,
                id,
                Transform::new(
                    inv_transform_world_point(horse, transform_world_point(t, p)),
                    QUAT_IDENTITY,
                ),
            );
        }
    }
    pub fn input(&mut self, throttle: f32, brake: bool) -> bool {
        if throttle != self.previous {
            self.gait = (self.gait as i32 + throttle as i32).clamp(0, 5) as usize;
            self.previous = throttle;
        }
        if brake {
            self.gait = 1;
        }
        self.gait == 1
    }
    pub fn update(&mut self, w: &mut World, b: BodyId, steer: f32, mut up: Vec3) {
        let t = body_get_transform(w, b);
        let forward = rotate_vector(t.q, VEC3_AXIS_X);
        if length_squared(up) == 0. {
            up = -w.gravity;
        }
        up = up - dot(up, forward) * forward;
        if length(up) > 0.1 {
            joint_set_local_frame_a(
                w,
                self.roll,
                Transform::new(
                    VEC3_ZERO,
                    compute_quat_between_unit_vectors(VEC3_AXIS_Z, normalize(up)),
                ),
            );
        }
        let (pose, heading) = self.pose(w, b, steer, false);
        self.frames(w, b, pose, steer);
        let bolt = transform_world_point(t, BOLT);
        let speed = dot(body_get_world_point_velocity(w, b, bolt), heading);
        let target = [-1., 0., 1.6, 4., 7., 12.][self.gait];
        let strain = target > 0. && speed < 0.5 && !self.spent;
        if strain {
            self.strain += H;
            self.spent = self.strain >= 3.;
        } else {
            self.strain = (self.strain - 0.5 * H).max(0.);
            self.spent &= self.strain > 0.;
        }
        self.effort = (self.effort + if strain { 2. * H } else { -2. * H }).clamp(0., 1.);
        if self.gait != 1 {
            let draft = [0.1, 0., 0.1, 0.15, 0.2, 0.25][self.gait];
            let g = length(w.gravity);
            let force = body_get_mass(w, b)
                * (5. * (target - speed))
                    .clamp(-0.15 * g, g * (draft + self.effort * (0.6 - draft)));
            body_apply_force(w, b, force * heading, bolt, true);
        }
    }
}
