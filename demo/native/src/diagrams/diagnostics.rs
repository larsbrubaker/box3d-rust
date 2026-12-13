//! Narrow-phase diagnostics from Box3D's collision, manifold and benchmark samples.
use super::*;
use box3d_rust::{
    contact::{collide_mesh_and_hull, collide_mesh_and_sphere},
    distance::*,
    geometry::Sphere,
    hull::*,
    manifold::{collide_hulls, LocalManifold, LocalManifoldPoint, Manifold, SatCache},
    math_functions::{self as m, Transform, Vec3 as V},
    mesh::{create_mesh, Mesh, MeshDef},
};
fn g(p: V) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}
fn b(p: Vec3) -> V {
    V {
        x: p.x,
        y: p.y,
        z: p.z,
    }
}
pub fn handles(n: &str) -> bool {
    matches!(
        n,
        "Hull 2D"
            | "Encroach Cast"
            | "Edge Axis Wedge"
            | "Hull Culling"
            | "SAT vs GJK"
            | "Sphere Ghost Manifold"
            | "Hull Ghost Manifold"
            | "Ghost Oracle"
    )
}
fn hull2(f: &mut Frame) -> usize {
    let mut rng = XorShift32::with_seed(12345);
    let mut pts = [Point2D::default(); 20];
    for (i, p) in pts.iter_mut().enumerate() {
        p.original_index = i as i32;
        p.p.x = rng.range(-5., 5.);
        p.p.y = rng.range(-5., 5.);
        f.ball(Vec3::new(p.p.x, p.p.y, 0.), 0.1);
    }
    let mut buf = [Point2D::default(); 40];
    let n = hull_2d(&mut pts, 20, &mut buf, 0);
    for z in [0., 0.15] {
        let len = if z == 0. {
            n
        } else {
            simplify_hull_2d(&mut buf, n, 6)
        } as usize;
        let point = |i: usize| Vec3::new(buf[i].p.x, buf[i].p.y, z);
        for i in 0..len {
            f.rod(point(i), point((i + 1) % len), 0.04);
        }
    }
    n as usize
}
fn cast(f: &mut Frame) -> usize {
    let a = make_box_hull(3., 0.25, 3.);
    let h = make_box_hull(0.5, 0.5, 0.5);
    let (s, c) = 0.5_f32.to_radians().sin_cos();
    let d = 2. * Vec3::new(c, s, 0.);
    let p = Vec3::Y * 0.504;
    let offset = -Vec3::Y * 0.25;
    let hit = shape_cast(&ShapeCastPairInput {
        proxy_a: make_proxy(get_hull_points(&a.base), 0.),
        proxy_b: make_proxy(get_hull_points(&h.base), 0.),
        transform: Transform {
            p: b(p - offset),
            q: m::QUAT_IDENTITY,
        },
        translation_b: b(d),
        max_fraction: 1.,
        can_encroach: true,
    });
    f.primitive(offset, Q, Vec3::new(3., 0.25, 3.), 0.);
    f.primitive(p, Q, Vec3::splat(0.5), 0.);
    f.rod(p, p + d, 0.025);
    f.primitive(
        p + d * if hit.hit { hit.fraction } else { 1. },
        Q,
        Vec3::splat(0.5),
        0.,
    );
    if hit.hit {
        let x = offset + g(hit.point);
        f.rod(x, x + g(hit.normal), 0.025);
    }
    hit.hit as usize
}
fn ghost(f: &mut Frame, name: &str, xf: Transform, r: Quat) -> usize {
    let sphere = name == "Sphere Ghost Manifold";
    let oracle = name == "Ghost Oracle";
    let def = MeshDef {
        vertices: vec![
            V {
                x: 0.,
                y: 0.,
                z: -2.,
            },
            V {
                x: 0.,
                y: 0.,
                z: 2.,
            },
            -2. * m::VEC3_AXIS_X,
            2. * m::VEC3_AXIS_X,
        ],
        indices: vec![0, 2, 1, 0, 1, 3],
        identify_edges: true,
        ..Default::default()
    };
    let data = create_mesh(&def, None).unwrap();
    let mesh = Mesh::with_unit_scale(&data);
    let tris: Vec<_> = def
        .indices
        .iter()
        .flat_map(|&i| g(def.vertices[i as usize]).to_array())
        .collect();
    f.solid(Vec3::ZERO, Q, &tris);
    f.rod(g(def.vertices[0]), g(def.vertices[1]), 0.008);
    let mut ms = [Manifold::default(); 16];
    let h = make_box_hull(0.5, 0.5, 0.5);
    let n = if sphere {
        f.ball(g(xf.p), 0.5);
        collide_mesh_and_sphere(
            &mut ms,
            &mesh,
            &Sphere {
                center: m::VEC3_ZERO,
                radius: 0.5,
            },
            xf,
            true,
            true,
        )
    } else {
        f.primitive(g(xf.p), r, Vec3::splat(0.5), 0.);
        collide_mesh_and_hull(&mut ms, &mesh, &h.base, xf, true, true)
    };
    if oracle {
        // Compare the mesh witnesses to a continuous support face spanning the seam.
        let floor = make_transformed_box_hull(
            2.,
            0.25,
            2.,
            Transform {
                p: -0.25 * m::VEC3_AXIS_Y,
                q: m::QUAT_IDENTITY,
            },
        );
        let mut points = [LocalManifoldPoint::default(); 32];
        let mut manifold = LocalManifold::new(&mut points);
        collide_hulls(
            &mut manifold,
            32,
            &floor.base,
            &h.base,
            xf,
            &mut SatCache::default(),
        );
        for p in &manifold.points[..manifold.point_count as usize] {
            f.ball(g(p.point), 0.06);
        }
    }
    let mut hits = 0;
    for m in &ms[..n as usize] {
        for p in &m.points[..m.point_count as usize] {
            let a = g(p.anchor_a);
            f.ball(a, 0.035);
            f.rod(a, a + 0.7 * g(m.normal), 0.015);
            hits += 1;
        }
    }
    hits
}
pub fn draw(f: &mut Frame, name: &str, info: &mut Vec<f32>) -> usize {
    if name == "SAT vs GJK" && info.is_empty() {
        benchmark(info);
    }
    let (p, r) = match name {
        "Hull 2D" => return hull2(f),
        "Encroach Cast" => return cast(f),
        "Sphere Ghost Manifold" => (0.499 * Vec3::Y, Q),
        "Hull Ghost Manifold" | "Ghost Oracle" => (Vec3::new(-0.495, 0.49, 0.), Q),
        "Edge Axis Wedge" => (
            Vec3::new(0., 0.56, 0.),
            Quat::from_rotation_y(0.7) * Quat::from_rotation_z(0.04),
        ),
        _ => (
            Vec3::new(0.4, 3.6, 0.2),
            Quat::from_axis_angle((Vec3::X + Vec3::Z).normalize(), 0.3),
        ),
    };
    if info.is_empty() {
        info.resize(14, 0.);
        info.extend(p.to_array());
        info.extend(r.to_array());
    }
    let p = v(&info[14..]);
    let r = q(&info[14..]);
    let xf = Transform {
        p: b(p),
        q: m::Quat {
            v: b(r.xyz()),
            s: r.w,
        },
    };
    if name.contains("Ghost") {
        return ghost(f, name, xf, r);
    }
    let slab = make_box_hull(2., 0.25, 1.);
    let complex = (name != "Edge Axis Wedge")
        .then(|| create_complex_hull(if name == "SAT vs GJK" { 0.5 } else { 2. }).unwrap());
    let h = complex.as_ref().unwrap_or(&slab.base);
    let tris = hull_triangles(h);
    f.solid(Vec3::ZERO, Q, &tris);
    f.solid(p, r, &tris);
    let mut points = [LocalManifoldPoint::default(); 64];
    let mut a = LocalManifold::new(&mut points);
    collide_hulls(&mut a, 64, h, h, xf, &mut SatCache::default());
    for pt in &a.points[..a.point_count as usize] {
        let x = g(pt.point);
        f.ball(x, 0.07);
        f.rod(x, x + g(a.normal), 0.025);
    }
    if name == "Edge Axis Wedge" {
        let center = Vec3::new(-10., 1., 0.);
        for rot in [Q, r] {
            for u in [Vec3::X, Vec3::Z] {
                let arc = |i: f32| center + rot * (Vec3::Y.lerp(u, i / 24.).normalize() * 2.);
                for i in 0..24 {
                    f.rod(arc(i as f32), arc((i + 1) as f32), 0.025);
                }
            }
        }
        f.rod(center, center + g(a.normal) * 2., 0.035);
    }
    if name == "SAT vs GJK" {
        let proxy = make_proxy(get_hull_points(h), 0.);
        let d = shape_distance(
            &DistanceInput {
                proxy_a: proxy,
                proxy_b: proxy,
                transform: xf,
                use_radii: false,
            },
            &mut SimplexCache::default(),
            None,
        );
        f.rod(g(d.point_a), g(d.point_b), 0.04);
    }
    a.point_count as usize
}

// Generate a reproducible batch just inside the speculative band. Placement
// iterations are deliberately outside both measured loops (shared/sat_benchmark.c).
fn benchmark(info: &mut Vec<f32>) {
    use box3d_rust::manifold::{compute_separating_axis, get_best_axis};
    use web_time::Instant;
    let h = create_complex_hull(0.5).unwrap();
    let proxy = make_proxy(get_hull_points(&h), 0.);
    let target = 0.5 * box3d_rust::constants::speculative_distance();
    let mut rng = XorShift32::with_seed(1234);
    let mut rotation = || {
        let axis = m::normalize(rng.vec3(-m::VEC3_ONE, m::VEC3_ONE));
        m::make_quat_from_axis_angle(axis, rng.range(0., std::f32::consts::TAU))
    };
    let mut cases = Vec::with_capacity(1000);
    for _ in 0..1000 {
        let rot = rotation();
        let p = 2.5 * m::rotate_vector(rotation(), m::VEC3_AXIS_X);
        let mut case = DistanceInput {
            proxy_a: proxy,
            proxy_b: proxy,
            transform: Transform::new(p, rot),
            use_radii: false,
        };
        let mut cache = SimplexCache::default();
        for _ in 0..20 {
            let hit = shape_distance(&case, &mut cache, None);
            let err = hit.distance - target;
            if err.abs() < target * 0.01 {
                break;
            }
            case.transform.p -= err * hit.normal;
        }
        cases.push(case);
    }
    let now = Instant::now();
    let mut sum = 0.;
    for case in &cases {
        sum += shape_distance(case, &mut SimplexCache::default(), None).distance;
    }
    let gjk = now.elapsed().as_secs_f32() * 1000.;
    let now = Instant::now();
    let mut separation = 0.;
    for case in &cases {
        separation +=
            get_best_axis(&compute_separating_axis(&h, &h, case.transform, true)).separation;
    }
    let sat = now.elapsed().as_secs_f32() * 1000.;
    std::hint::black_box((sum, separation));
    let xf = cases[0].transform;
    info.extend([sat, gjk]);
    info.resize(14, 0.);
    info.extend(g(xf.p).to_array());
    info.extend(g(xf.q.v).to_array());
    info.push(xf.q.s);
}
