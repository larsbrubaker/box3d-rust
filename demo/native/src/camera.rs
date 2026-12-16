use glam::{Mat4, Vec2, Vec3};

#[derive(Clone, Copy, Default)]
pub struct Camera {
    pub center: Vec3,
    pub distance: f32,
    pub yaw: f32,
    pub pitch: f32,
    pub radius: f32,
}
impl Camera {
    pub fn fit(poses: &[f32], name: &str) -> Self {
        let mut lo = Vec3::splat(f32::INFINITY);
        let mut hi = -lo;
        for p in poses.chunks_exact(13) {
            if p[11] == 0. && p[7] >= 8. && p[1] < 0. {
                continue;
            }
            let pos = Vec3::from_slice(p);
            let e = Vec3::from_slice(&p[7..]);
            lo = lo.min(pos - e);
            hi = hi.max(pos + e);
        }
        if !lo.is_finite() {
            lo = Vec3::NEG_ONE;
            hi = Vec3::ONE;
        }
        let mut center = (hi + lo) * 0.5;
        let size = hi - lo;
        let mut radius = (size.x.max(size.z) * 0.42).max(size.y * 0.55).max(1.);
        let mut pitch = 0.32;
        if name.ends_with("Restitution")
            || matches!(
                name,
                "Varying" | "Restitution Propagation" | "Bounce Impulse"
            )
        {
            center.y = hi.y * 0.5;
            radius = radius.max(hi.y * 0.6).max(3.);
        }
        match name {
            "Washer" => {
                // Frame the entire 36 m drum, including its open front and ribs.
                center = Vec3::Y * 20.;
                radius = 60. / 2.9;
                pitch = 0.20;
            }
            "Spinner" => {
                center = Vec3::Y * 12.;
                radius = 15.;
                pitch = 0.;
            }
            "Heightfield" => {
                center = Vec3::new(50., 10., 50.);
                radius = 20.;
            }
            "Static Load" => {
                center.y = 4.;
                radius = 6.;
            }
            "Tile Floor" => {
                center = Vec3::new(3., 6., 0.);
                radius = 8.;
            }
            "Is Fast" => {
                radius = 18.;
            }
            "Mesh Tile" | "Simple" => {
                radius *= 1.35;
                pitch = 0.58;
            }
            "Dominoes" => {
                pitch = 0.9;
                radius *= 1.22;
            }
            "Bounce House" => {
                pitch = 1.05;
                center = Vec3::Y * 3.;
                radius = 12.;
            }
            "Single Box" | "Cylinder" | "Wedge" => {
                center.y *= 0.6;
                radius = 3.;
            }
            "Pyramid2D" => {
                center.y = 13.5;
                radius = 17.;
            }
            _ => {}
        }
        Self {
            center,
            distance: radius * 2.9,
            yaw: if name == "Washer" { 0.26 } else { 0.43 },
            pitch,
            radius,
        }
    }
    pub fn eye(self) -> Vec3 {
        self.center
            + self.distance
                * Vec3::new(
                    self.yaw.sin() * self.pitch.cos(),
                    self.pitch.sin(),
                    self.yaw.cos() * self.pitch.cos(),
                )
    }
    pub fn view(self) -> Mat4 {
        Mat4::look_at_rh(self.eye(), self.center, Vec3::Y)
    }
    pub fn vp(self, aspect: f32) -> Mat4 {
        Mat4::perspective_rh(0.78, aspect, self.distance * 0.002, self.distance + 500.)
            * self.view()
    }
    pub fn ray(self, ndc: Vec2, aspect: f32) -> Vec3 {
        (self.vp(aspect).inverse().project_point3(ndc.extend(0.9)) - self.eye()).normalize()
    }
    pub fn uniform(self, aspect: f32, grid: bool) -> [[f32; 4]; 10] {
        let r = self.radius * 1.6;
        let light = Vec3::new(-0.55, 1., 0.38).normalize();
        let sun = Mat4::orthographic_rh(-r, r, -r, r, 0.01, 6. * r)
            * Mat4::look_at_rh(self.center + light * r * 3., self.center, Vec3::Y);
        let mut data = [[0.; 4]; 10];
        data[..4].copy_from_slice(&self.vp(aspect).to_cols_array_2d());
        data[4..8].copy_from_slice(&sun.to_cols_array_2d());
        data[8] = self.eye().extend(self.distance).to_array();
        data[9][0] = grid as u8 as f32;
        data
    }
}
