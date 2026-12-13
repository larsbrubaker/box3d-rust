use super::*;
use box3d_rust::{
    ghost_oracle::*,
    math_functions::Vec3 as V,
    mesh::{get_mesh_triangles, get_mesh_vertices, MeshData},
};
fn g(v: V) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}
#[derive(Clone, Copy)]
pub enum Command {
    Scene,
    Next,
    Back,
    Scan,
    Ghost,
    Miss,
}
#[derive(Default)]
pub struct Inspector {
    scene: usize,
    index: i32,
    mesh: Option<MeshData>,
    pose: Option<OraclePose>,
    search: Option<Command>,
    tried: i32,
    counts: [i32; 4],
}
impl Inspector {
    pub fn name(&self) -> &'static str {
        ORACLE_SCENE_NAMES[self.scene]
    }
    pub fn status(&self) -> String {
        let mut s = format!("Pose {}  ", self.index);
        if let Some(p) = &self.pose {
            s += &format!(
                "Gap {:.5}   Ghosts {} raw / {} filtered   {}",
                p.distance,
                p.raw.ghost_count,
                p.handled.ghost_count,
                if p.handled.missed && !p.raw.missed {
                    "Culling miss"
                } else {
                    ""
                }
            );
        } else {
            s += "No separated pose";
        }
        if self.tried > 0 {
            let [n, r, h, m] = self.counts;
            s = format!(
                "{} tested   {n} valid   {r} raw ghosts   {h} filtered   {m} misses   Pose {}",
                self.tried, self.index
            );
        }
        s
    }
    pub fn command(&mut self, op: Command) {
        self.search = None;
        self.tried = 0;
        self.counts = [0; 4];
        match op {
            Command::Scene => {
                self.scene = (self.scene + 1) % ORACLE_SCENE_COUNT;
                self.index = 0;
                self.mesh = None;
            }
            Command::Next => self.index = self.index.saturating_add(1),
            Command::Back => self.index = (self.index - 1).max(0),
            _ => {
                self.search = Some(op);
                return;
            }
        }
        self.pose = None;
    }
    pub fn progress(&mut self) -> bool {
        let (Some(op), Some(mesh)) = (self.search, self.mesh.as_ref()) else {
            return false;
        };
        let start = Instant::now();
        let limit = if matches!(op, Command::Scan) {
            ORACLE_SCAN_POSES
        } else {
            10000
        };
        while self.tried < limit && start.elapsed().as_secs_f32() < 0.008 {
            let i = if matches!(op, Command::Scan) {
                self.tried
            } else {
                self.index.saturating_add(self.tried + 1)
            };
            self.tried += 1;
            let Some(p) = evaluate(mesh, ORACLE_SCENES[self.scene], i) else {
                continue;
            };
            let miss = p.handled.missed && !p.raw.missed;
            let ghost = p.handled.ghost_count > 0;
            self.counts[0] += 1;
            self.counts[1] += i32::from(p.raw.ghost_count > 0);
            self.counts[2] += i32::from(ghost);
            self.counts[3] += i32::from(miss);
            if (matches!(op, Command::Ghost) && ghost) || (matches!(op, Command::Miss) && miss) {
                self.index = i;
                self.pose = Some(p);
                self.search = None;
                return true;
            }
        }
        if self.tried >= limit {
            self.search = None;
        }
        false
    }
    pub fn draw(&mut self, f: &mut Frame, raw: bool) -> usize {
        let scene = ORACLE_SCENES[self.scene];
        let mesh = self
            .mesh
            .get_or_insert_with(|| create_oracle_mesh(scene).unwrap());
        let verts = get_mesh_vertices(mesh);
        let tris: Vec<f32> = get_mesh_triangles(mesh)
            .iter()
            .flat_map(|t| [t.index1, t.index2, t.index3])
            .flat_map(|i| g(verts[i as usize]).to_array())
            .collect();
        f.solid(Vec3::ZERO, Q, &tris);
        if self.pose.is_none() {
            self.pose = evaluate(mesh, scene, self.index);
        }
        let Some(p) = &self.pose else { return 0 };
        let t = p.transform;
        f.solid(
            g(t.p),
            Quat::from_xyzw(t.q.v.x, t.q.v.y, t.q.v.z, t.q.s),
            &hull_triangles(&p.hull.base),
        );
        for &v in &p.witnesses {
            f.ball(g(v), 0.009);
        }
        f.rod(g(p.closest[0]), g(p.closest[1]), 0.008);
        let result = if raw { &p.raw } else { &p.handled };
        for c in &result.points {
            let x = g(c.point);
            let ghost = c.verdict == OracleVerdict::Ghost;
            f.ball(x, if ghost { 0.034 } else { 0.016 });
            f.rod(x, x + 0.22 * g(c.normal), if ghost { 0.013 } else { 0.006 });
        }
        result.points.len()
    }
}
