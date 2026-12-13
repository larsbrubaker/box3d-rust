//! Build render batches directly from Box3D colliders. The scene owns physics,
//! and this cache only stores local geometry and the mapping to body indices.
use box3d_rust::{
    body::{get_body_transform, is_body_awake},
    compound::{get_compound_child, ChildGeometry},
    hull::{get_hull_points, HullData},
    math_functions::{mul_transforms, sub_pos, Pos, Transform, QUAT_IDENTITY, VEC3_ZERO},
    shape::ShapeGeometry,
    world::World,
};
use box3d_wasm::studio::{
    capsule_local_from_centers, hf_triangle_edges, hull_triangles, mesh_triangle_edges,
};

#[derive(Default)]
pub struct Frame {
    pub poses: Vec<f32>,
    pub triangles: Vec<f32>,
    links: Vec<(i32, Transform)>,
    signature: Vec<(i32, u16)>,
    pub dirty: bool,
    solid_len: usize,
}
const ID: Transform = Transform {
    p: VEC3_ZERO,
    q: QUAT_IDENTITY,
};
impl Frame {
    fn push(&mut self, id: i32, local: Transform, kind: f32, half: [f32; 3], tris: &[f32]) {
        self.links.push((id, local));
        self.poses.extend([
            0., 0., 0., 0., 0., 0., 1., half[0], half[1], half[2], kind, 0., 0.,
        ]);
        self.triangles.push(tris.len() as f32);
        self.triangles.extend_from_slice(tris);
    }
    fn hull(&mut self, id: i32, xf: Transform, h: &HullData) {
        let e = h.aabb.upper_bound;
        let points = get_hull_points(h);
        if points.len() == 8
            && points
                .iter()
                .all(|v| v.x.abs() == e.x && v.y.abs() == e.y && v.z.abs() == e.z)
        {
            self.push(id, xf, 0., [e.x, e.y, e.z], &[]);
        } else {
            let lo = h.aabb.lower_bound;
            self.push(
                id,
                xf,
                4.,
                [(e.x - lo.x) / 2., (e.y - lo.y) / 2., (e.z - lo.z) / 2.],
                &hull_triangles(h),
            );
        }
    }
    fn mesh(&mut self, id: i32, xf: Transform, edges: Vec<f32>) {
        let mut tris = Vec::with_capacity(edges.len() / 2);
        for t in edges.chunks_exact(18) {
            tris.extend_from_slice(&t[..6]);
            tris.extend_from_slice(&t[9..12]);
        }
        if !tris.is_empty() {
            self.push(id, xf, 4., [1.; 3], &tris);
        }
    }
    fn shape(&mut self, id: i32, shape: &ShapeGeometry) {
        use ShapeGeometry::*;
        match shape {
            Sphere(s) => self.push(id, Transform { p: s.center, ..ID }, 1., [s.radius; 3], &[]),
            Capsule(c) => {
                let (xf, e) = capsule_local_from_centers(c.center1, c.center2, c.radius);
                self.push(id, xf, 2., e, &[]);
            }
            Hull(h) => self.hull(id, ID, h),
            Mesh { data, scale } => self.mesh(id, ID, mesh_triangle_edges(data, *scale)),
            HeightField(h) => self.mesh(id, ID, hf_triangle_edges(h, VEC3_ZERO)),
            Compound(c) => {
                for j in 0..c.hull_count + c.mesh_count + c.capsule_count + c.sphere_count {
                    let child = get_compound_child(c, j);
                    let xf = child.transform;
                    match child.geometry {
                        ChildGeometry::Hull(h) => self.hull(id, xf, h),
                        ChildGeometry::Mesh(m) => {
                            self.mesh(id, xf, mesh_triangle_edges(m.data, m.scale))
                        }
                        ChildGeometry::Sphere(s) => self.push(
                            id,
                            mul_transforms(xf, Transform { p: s.center, ..ID }),
                            1.,
                            [s.radius; 3],
                            &[],
                        ),
                        ChildGeometry::Capsule(c) => {
                            let (local, e) =
                                capsule_local_from_centers(c.center1, c.center2, c.radius);
                            self.push(id, mul_transforms(xf, local), 2., e, &[]);
                        }
                    }
                }
            }
        }
    }
    pub fn sync(&mut self, w: &World, base: Pos) {
        self.poses.truncate(self.links.len() * 13);
        self.triangles.truncate(self.solid_len);
        let keys = w.shapes.iter().map(|s| (s.id, s.generation));
        if !self.signature.iter().copied().eq(keys.clone()) {
            self.signature.clear();
            self.signature.extend(keys);
            self.dirty = true;
            self.links.clear();
            self.triangles.clear();
            self.poses.clear();
            for s in &w.shapes {
                if s.id >= 0 && s.body_id >= 0 {
                    self.shape(s.body_id, &s.geometry);
                }
            }
        }
        self.solid_len = self.triangles.len();
        for (p, &(i, xf)) in self.poses.chunks_exact_mut(13).zip(&self.links) {
            let body = get_body_transform(w, i);
            let t = mul_transforms(
                Transform {
                    p: sub_pos(body.p, base),
                    q: body.q,
                },
                xf,
            );
            p[..7].copy_from_slice(&[t.p.x, t.p.y, t.p.z, t.q.v.x, t.q.v.y, t.q.v.z, t.q.s]);
            p[11] = w.bodies[i as usize].type_ as u8 as f32;
            p[12] = is_body_awake(w, i) as u8 as f32;
        }
    }
}
