//! Narrow-phase diagnostics from Box3D's collision, manifold and benchmark samples.
use super::*;
use box3d_rust::{
    contact::{collide_mesh_and_hull, collide_mesh_and_sphere},
    distance::*,
    geometry::Sphere,
    hull::*,
    manifold::{collide_hulls, LocalManifold, LocalManifoldPoint, Manifold, SatCache},
    math_functions::{self as m, Transform, Vec3 as V},
    mesh::{create_mesh, Mesh},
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
    )
}
#[derive(Clone, Copy)]
pub enum Param {
    Source,
    Seed,
    Count,
    Target,
    Collinear,
    Exact,
    Labels,
    Encroach,
    Gap,
    Angle,
    Distance,
}
pub struct Controls {
    pub source: usize,
    seed: u32,
    pub count: i32,
    pub target: i32,
    pub flags: i32,
    pub labels: bool,
    pub encroach: bool,
    pub gap: i32,
    pub angle: i32,
    pub distance: i32,
    pub status: String,
}
impl Default for Controls {
    fn default() -> Self {
        Self {
            source: 0,
            seed: 12345,
            count: 20,
            target: 6,
            flags: 0,
            labels: true,
            encroach: true,
            gap: 40,
            angle: 5,
            distance: 20,
            status: String::new(),
        }
    }
}
impl Controls {
    pub fn points(&self) -> i32 {
        [self.count, self.count, 36, 5][self.source]
    }
    pub fn adjust(&mut self, op: Param, d: i32) {
        use Param::*;
        match op {
            Source => self.source = (self.source + 1) % 4,
            Seed => self.seed = self.seed.wrapping_add(1),
            Count => self.count = (self.count + d).clamp(4, 64),
            Target => self.target += d,
            Collinear => self.flags ^= HULL_2D_KEEP_COLLINEAR,
            Exact => self.flags ^= HULL_2D_EXACT_MERGE,
            Labels => self.labels = !self.labels,
            Encroach => self.encroach = !self.encroach,
            Gap => self.gap = (self.gap + d).clamp(0, 200),
            Angle => self.angle = (self.angle + d).clamp(-50, 50),
            Distance => self.distance = (self.distance + d).clamp(0, 40),
        }
        self.target = self.target.clamp(3, self.points());
    }
}
fn hull2(f: &mut Frame, c: &mut Controls) -> usize {
    let mut rng = XorShift32::with_seed(c.seed);
    let count = c.points();
    let scale = if c.source == 3 { 50. } else { 1. };
    let mut pts = vec![Point2D::default(); count as usize];
    for (i, p) in pts.iter_mut().enumerate() {
        let (x, y) = match c.source {
            0 => (rng.range(-5., 5.), rng.range(-5., 5.)),
            1 => {
                let (sn, cs) = (std::f32::consts::TAU * i as f32 / count as f32).sin_cos();
                (5. * cs, 5. * sn)
            }
            2 => (-5. + 2. * (i % 6) as f32, -5. + 2. * (i / 6) as f32),
            _ => (
                if i == 0 { 0. } else { -0.003_056_329_7 },
                [
                    0.,
                    0.000_055_490_06,
                    0.024_656_339,
                    0.024_656_29,
                    0.080_022_15,
                ][i],
            ),
        };
        p.original_index = i as i32;
        p.p.x = x;
        p.p.y = y;
        f.ball(
            scale * Vec3::new(x, y, 0.),
            if c.source == 3 { 0.03 } else { 0.1 },
        );
    }
    let mut buf = [Point2D::default(); 128];
    let n = hull_2d(&mut pts, count, &mut buf, c.flags);
    for z in [0., 0.15] {
        let len = if z == 0. {
            n
        } else {
            simplify_hull_2d(&mut buf, n, c.target)
        } as usize;
        let point = |i: usize| Vec3::new(scale * buf[i].p.x, scale * buf[i].p.y, z);
        for i in 0..len {
            f.rod(point(i), point((i + 1) % len), 0.04);
        }
        c.status = format!("{count} input    {n} hull vertices    {len} simplified");
    }
    n as usize
}
fn cast(f: &mut Frame, controls: &mut Controls) -> usize {
    let a = make_box_hull(3., 0.25, 3.);
    let h = make_box_hull(0.5, 0.5, 0.5);
    let (s, c) = (controls.angle as f32 * 0.1).to_radians().sin_cos();
    let d = controls.distance as f32 * 0.1 * Vec3::new(c, s, 0.);
    let p = Vec3::Y * (0.5 + 0.0001 * controls.gap as f32);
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
        can_encroach: controls.encroach,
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
    controls.status = if hit.hit {
        format!("Hit at {:.2}% of travel", 100. * hit.fraction)
    } else {
        "No hit".into()
    };
    hit.hit as usize
}
fn ghost(
    f: &mut Frame,
    name: &str,
    xf: Transform,
    r: Quat,
    case: &presets::Case,
    raw: bool,
) -> usize {
    let sphere = name == "Sphere Ghost Manifold";
    let def = presets::mesh(case);
    let half = case.half;
    let data = create_mesh(&def, None).unwrap();
    let mesh = Mesh::with_unit_scale(&data);
    let tris: Vec<_> = def
        .indices
        .iter()
        .flat_map(|&i| g(def.vertices[i as usize]).to_array())
        .collect();
    f.solid(Vec3::ZERO, Q, &tris);
    let mut ms = [Manifold::default(); 16];
    let h = make_box_hull(half.x, half.y, half.z);
    let n = if sphere {
        f.ball(g(xf.p), half.x);
        collide_mesh_and_sphere(
            &mut ms,
            &mesh,
            &Sphere {
                center: m::VEC3_ZERO,
                radius: half.x,
            },
            xf,
            case.speculative,
            !raw,
        )
    } else {
        f.primitive(g(xf.p), r, half, 0.);
        collide_mesh_and_hull(&mut ms, &mesh, &h.base, xf, case.speculative, !raw)
    };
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
pub fn draw(
    f: &mut Frame,
    name: &str,
    info: &mut Vec<f32>,
    preset: usize,
    raw: bool,
    axes: &mut axes::Inspector,
    controls: &mut Controls,
) -> usize {
    if name == "SAT vs GJK" && info.is_empty() {
        benchmark(info);
    }
    let case = presets::cases(name).get(preset);
    let wedge = name == "Edge Axis Wedge";
    let hull = matches!(name, "Hull Culling" | "Edge Axis Wedge").then(|| axes.hull(wedge));
    let (p, r) = match name {
        "Hull 2D" => return hull2(f, controls),
        "Encroach Cast" => return cast(f, controls),
        "Sphere Ghost Manifold" | "Hull Ghost Manifold" => {
            let c = case.unwrap_or(&presets::cases("Hull Ghost Manifold")[0]);
            (c.p, c.rotation())
        }
        "Edge Axis Wedge" if info.is_empty() => axes.search(hull.as_ref().unwrap()),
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
        return ghost(
            f,
            name,
            xf,
            r,
            case.unwrap_or(&presets::cases("Hull Ghost Manifold")[0]),
            raw,
        );
    }
    let h = hull.unwrap_or_else(|| create_complex_hull(0.5).unwrap());
    let h = &h;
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
    if wedge {
        axes.wedge(f, h, p, r);
    }
    if name == "Hull Culling" {
        axes.culling(f, h, p, r);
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
