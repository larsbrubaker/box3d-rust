use super::*;

#[test]
fn every_scene_steps_and_builds_complete_render_batches() {
    let mut studio = Studio::default();
    for (g, group) in SCENES.iter().enumerate() {
        for (s, (name, _, _)) in group.iter().enumerate() {
            eprintln!("{} / {name}", GROUPS[g]);
            studio.load(g, s);
            assert!(studio.camera.vp(1.5).is_finite(), "{name}");
            for _ in 0..3 {
                studio.act(Action::Step);
            }
            studio.refresh();
            assert_eq!(studio.steps, 3);
            let poses = &studio.frame.poses;
            let geo = mesh::Geometry::build(poses, &studio.frame.triangles);
            let data = geo.instances(poses, false, studio.camera.eye().y);
            assert!(!geo.vertices.is_empty(), "{name}");
            assert!(
                geo.vertices.iter().flatten().all(|f| f.is_finite()),
                "{name}"
            );
            assert_eq!(data.len(), poses.len() / 13, "{name}");
            assert!(data.iter().flatten().all(|n| n.is_finite()), "{name}");
        }
    }
}

#[test]
fn playback_and_pointer_actions() {
    let mut app = Studio::default();
    app.set_bounds(Rect::new(0., 0., 1280., 800.));
    app.load(0, 4);
    app.act(Action::Step);
    assert!(app.paused);
    assert_eq!(sim_step_count(), 1);
    let r = app.viewport();
    let point = app
        .camera
        .vp((r.width / r.height) as f32)
        .project_point3(Vec3::Y * 0.5);
    app.mouse = Point::new(
        r.x + r.width * (1. + point.x as f64) * 0.5,
        r.y + r.height * (1. + point.y as f64) * 0.5,
    );
    app.down(MouseButton::Left, false, true);
    assert!(app.grab.is_active());
    app.release();
    assert!(!app.grab.is_active());
    let count = sim_counters()[0] as u32;
    app.down(MouseButton::Left, true, false);
    assert_eq!(sim_counters()[0] as u32, count + 1);
    app.act(Action::Reset);
    assert_eq!(sim_step_count(), 0);
    assert_eq!(sim_counters()[0] as u32, count);
}
#[test]
fn default_theme_follows_system_with_light_fallback() {
    let mut app = Studio::default();
    assert_eq!(app.theme, None);
    app.sync_theme();
    assert_eq!(app.effective, Some(Theme::Light));
    app.act(Action::Theme(Some(Theme::Dark)));
    assert_eq!(app.effective, Some(Theme::Dark));
    app.act(Action::Theme(None));
    assert_eq!(app.effective, Some(Theme::Light));
}

#[test]
fn vertical_orbit_moves_the_near_side_with_the_pointer() {
    let mut studio = Studio::default();
    studio.set_bounds(Rect::new(0., 0., 1280., 800.));
    studio.load(0, 0);
    let start = Point::new(750., 400.);
    let camera = studio.camera;
    let near = camera.center + (camera.eye() - camera.center) * 0.1;
    let screen_y = |c: Camera| c.vp(1.5).project_point3(near).y;
    for dy in [30., -30.] {
        studio.camera = camera;
        studio.mouse = start;
        studio.down(MouseButton::Left, false, false);
        studio.on_event(&Event::MouseMove {
            pos: Point::new(start.x, start.y + dy),
        });
        studio.release();
        let movement = screen_y(studio.camera) - screen_y(camera);
        assert!(
            movement * dy as f32 > 0.,
            "drag {dy} moved the near side by {movement}"
        );
        assert_eq!(studio.camera.yaw, camera.yaw);
    }
}

#[test]
fn bed_visibility_depends_on_camera_height_without_removing_physics() {
    let mut studio = Studio::default();
    studio.load(0, 0);
    let poses = studio.frame.poses.clone();
    let geo = mesh::Geometry::build(&poses, &studio.frame.triangles);
    let above = geo.instances(&poses, false, 1.);
    let below = geo.instances(&poses, false, -3.);
    assert_eq!(above[0][11], 1.);
    assert_eq!(below[0][11], -1.);
    assert_eq!(above[1..], below[1..]);
    assert_eq!(studio.frame.poses.clone(), poses);
}

#[test]
fn pull_lifts_body_and_tracks_diagonally_in_camera_plane() {
    let mut app = Studio::default();
    app.set_bounds(Rect::new(0., 0., 1280., 800.));
    app.load(0, 4);
    let r = app.viewport();
    let project = |p: Vec3, c: Camera| {
        let n = c.vp((r.width / r.height) as f32).project_point3(p);
        Point::new(
            r.x + r.width * (1. + n.x as f64) * 0.5,
            r.y + r.height * (1. + n.y as f64) * 0.5,
        )
    };
    let start = project(Vec3::Y * 0.5, app.camera);
    app.mouse = start;
    app.down(MouseButton::Left, false, true);
    assert!(app.grab.is_active());
    for i in 1..=60 {
        app.on_event(&Event::MouseMove {
            pos: Point::new(start.x + i as f64, start.y + i as f64 * 3.),
        });
        app.act(Action::Step);
    }
    let p = Vec3::from_slice(&sim_body_poses()[13..]);
    let end = project(p, app.camera);
    assert!(
        end.y - start.y > 105. && end.x - start.x > 15.,
        "{p:?} {start:?} {end:?}"
    );
}

#[test]
fn pyramid_pull_stays_on_the_view_plane() {
    let mut app = Studio::default();
    app.set_bounds(Rect::new(0., 0., 1280., 800.));
    app.load(0, 0);
    let camera = app.camera;
    let r = app.viewport();
    let vp = camera.vp((r.width / r.height) as f32);
    let p = vp.project_point3(Vec3::new(1., 29., 0.));
    app.mouse = Point::new(
        r.x + r.width * (1. + p.x as f64) * 0.5,
        r.y + r.height * (1. + p.y as f64) * 0.5,
    );
    app.down(MouseButton::Left, false, true);
    let Some(Drag::Grab(ref pull)) = app.drag else {
        panic!("top block missed")
    };
    for (dx, dy) in [(0., 40.), (30., -55.), (-60., 0.)] {
        let target = pull.target(
            Point::new(app.mouse.x + dx, app.mouse.y + dy),
            r.height as f32,
        );
        let delta = vp.project_point3(target) - vp.project_point3(pull.hit);
        assert!((delta.x * r.width as f32 / 2. - dx as f32).abs() < 0.001);
        assert!((delta.y * r.height as f32 / 2. - dy as f32).abs() < 0.001);
        assert!((camera.view().transform_vector3(target - pull.hit)).z.abs() < 0.0001);
    }
}
#[test]
fn all_runnable_web_samples_are_available() {
    let mut category = "";
    let mut count = 0;
    for line in include_str!("../../src/registry.ts").lines().map(str::trim) {
        if line.starts_with("...cat(") {
            category = line.split('"').nth(1).unwrap();
        }
        if line.starts_with("[\"") && (line.contains("\"live\"") || line.contains("\"partial\"")) {
            let name = line.split('"').nth(1).unwrap();
            let idx = GROUPS.iter().position(|s| *s == category).unwrap();
            assert!(
                SCENES[idx].iter().any(|s| s.0 == name),
                "{category} / {name}"
            );
            count += 1;
        }
    }
    assert!(count >= 160);
}

#[test]
fn wedged_sphere_reaches_but_never_exceeds_the_contact_cap() {
    regression(Regression::Wedge);
    let mut max = 0;
    for _ in 0..12 {
        sim_step(DT, 4);
        Family::Sim.read(|w, _| {
            for c in &w.contacts {
                max = max.max(c.manifolds.len());
            }
        });
    }
    assert_eq!(max, box3d_rust::constants::MAX_MANIFOLDS);
}

#[test]
fn validate_studio_shader() {
    use naga::valid::{Capabilities, ValidationFlags, Validator};
    let shader = naga::front::wgsl::parse_str(include_str!("studio.wgsl")).unwrap();
    Validator::new(ValidationFlags::all(), Capabilities::empty())
        .validate(&shader)
        .unwrap();
}

#[test]
fn vehicle_suspension_and_throttle() {
    let mut app = Studio::default();
    let group = GROUPS.iter().position(|n| *n == "Vehicle").unwrap();
    for (scene, (name, _, _)) in SCENES[group].iter().enumerate() {
        app.load(group, scene);
        app.keys[0] = true;
        for _ in 0..180 {
            app.advance();
        }
        let p = app.focus_position().unwrap();
        assert!(p.is_finite() && p.x > 1. && p.y.abs() < 3., "{name} {p:?}");
        app.keys = [false, false, false, false, true];
        for _ in 0..60 {
            app.advance();
        }
        let end = app.focus_position().unwrap();
        assert!(end.is_finite() && end.y.abs() < 3., "{name} {end:?}");
    }
}

#[test]
fn ghost_tracks_and_probes() {
    let mut app = Studio::default();
    let group = GROUPS.iter().position(|n| *n == "Ghost").unwrap();
    let scene = SCENES[group]
        .iter()
        .position(|s| s.0 == "Scenarios")
        .unwrap();
    app.load(group, scene);
    for _ in TRACKS {
        for _ in PROBES {
            for _ in 0..12 {
                app.advance();
            }
            app.refresh();
            assert!(app.frame.poses.iter().all(|x| x.is_finite()));
            app.act(Action::Probe);
        }
        app.act(Action::Track);
    }
    assert_eq!((app.track, app.probe), (0, 0));
}

#[test]
fn all_ghost_manifold_presets_can_switch_filter() {
    let mut app = Studio::default();
    let group = GROUPS.iter().position(|n| *n == "Manifold").unwrap();
    let mut count = 0;
    for (scene, (name, _, _)) in SCENES[group].iter().enumerate() {
        let cases = diagrams::presets::cases(name);
        if cases.is_empty() {
            continue;
        }
        app.load(group, scene);
        for case in cases {
            for _ in 0..2 {
                app.act(Action::RawContacts);
                assert!(
                    app.frame.poses.iter().all(|x| x.is_finite()),
                    "{}",
                    case.name
                );
                assert!(app.frame.poses.len() >= 26);
            }
            app.act(Action::Preset);
            count += 1;
        }
        assert_eq!(app.preset, 0);
    }
    assert_eq!(count, 22);
}

#[test]
fn zoom_is_reciprocal_and_handles_fractional_notches() {
    let mut app = Studio::default();
    app.home.distance = 12.;
    app.camera = app.home;
    app.zoom(0.25);
    app.zoom(0.75);
    assert!((app.camera.distance - 10.).abs() < 1e-5);
    app.zoom(-1.);
    assert!((app.camera.distance - 12.).abs() < 1e-5);
    app.zoom(1000.);
    assert_eq!(app.camera.distance, 0.3);
    app.zoom(-1000.);
    assert_eq!(app.camera.distance, 96.);
}

#[test]
fn interactive_manifold_diagnostics() {
    use diagrams::axes::Command as Axis;
    use diagrams::oracle::Command as Oracle;
    let mut app = Studio::default();
    let g = GROUPS.iter().position(|n| *n == "Manifold").unwrap();
    for (s, (name, _, _)) in SCENES[g].iter().enumerate() {
        match *name {
            "Ghost Oracle" => {
                app.load(g, s);
                for _ in 0..8 {
                    app.act(Action::Oracle(Oracle::Next));
                    app.act(Action::RawContacts);
                    assert!(app.frame.poses.iter().all(|x| x.is_finite()));
                    app.act(Action::Oracle(Oracle::Scene));
                }
                app.act(Action::Oracle(Oracle::Scan));
                for _ in 0..300 {
                    app.oracle.progress();
                    if app.oracle.status().starts_with("500 tested") {
                        break;
                    }
                }
                assert!(app.oracle.status().starts_with("500 tested"));
            }
            "Hull Culling" | "Edge Axis Wedge" => {
                app.load(g, s);
                for _ in 0..if *name == "Hull Culling" { 2 } else { 3 } {
                    if *name == "Hull Culling" {
                        for _ in 0..4 {
                            app.act(Action::Axes(Axis::Bound));
                        }
                        assert!(app.axes.text.contains("Pairs"));
                    } else {
                        app.act(Action::Axes(Axis::Find));
                        assert!(app.axes.text.contains("margin"), "{}", app.axes.text);
                    }
                    assert!(app.frame.poses.iter().all(|x| x.is_finite()));
                    app.act(Action::Axes(Axis::Hull));
                }
            }
            _ => {}
        }
    }
}

#[test]
fn collision_controls_cover_all_sources_and_cast_limits() {
    use diagrams::diagnostics::Param::*;
    let mut app = Studio::default();
    let group = GROUPS.iter().position(|s| *s == "Collision").unwrap();
    let select = |name: &str| SCENES[group].iter().position(|s| s.0 == name).unwrap();
    app.load(group, select("Hull 2D"));
    for _ in 0..4 {
        for op in [Exact, Collinear, Exact, Collinear] {
            app.act(Action::Adjust(op, 1));
            assert!(app.frame.poses.iter().all(|x| x.is_finite()));
        }
        app.act(Action::Adjust(Source, 1));
    }
    app.load(group, select("Encroach Cast"));
    for d in [-500, 500] {
        for op in [Gap, Angle, Distance, Encroach] {
            app.act(Action::Adjust(op, d));
            assert!(app.frame.poses.iter().all(|x| x.is_finite()));
        }
    }
}

#[test]
fn tree_toggles_do_not_reset_simulation_and_leaves_select_across_groups() {
    let mut app = Studio::default();
    app.set_bounds(Rect::new(0., 0., 1280., 800.));
    let stacking = GROUPS.iter().position(|&name| name == "Stacking").unwrap();
    let benchmark = GROUPS.iter().position(|&name| name == "Benchmark").unwrap();
    app.load(stacking, 0);
    app.act(Action::Step);
    app.act(Action::Expand(false));
    app.act(Action::Group(stacking));
    app.act(Action::Group(benchmark));
    assert_eq!((app.group, app.steps), (stacking, 1));
    let washer = SCENES[benchmark]
        .iter()
        .position(|s| s.0 == "Washer")
        .unwrap();
    app.act(Action::Scene(benchmark, washer));
    assert_eq!(app.name(), "Washer");
    assert!(app.library.open[stacking] && app.library.open[benchmark]);

    let rotation = |s: &Studio| {
        s.frame
            .poses
            .chunks_exact(13)
            .find(|p| p[11] == 1.)
            .unwrap()[5]
    };
    let before = rotation(&app);
    app.act(Action::Step);
    app.refresh();
    assert_ne!(before, rotation(&app));
    assert!(app.camera.distance >= 59.);
}

#[cfg(test)]
#[test]
fn cursor_keys_move_and_release() {
    use crate::*;
    let mut app = Studio::default();
    let g = GROUPS.iter().position(|&g| g == "Character").unwrap();
    let i = SCENES[g]
        .iter()
        .position(|s| s.0 == "Geometric Mover")
        .unwrap();
    app.load(g, i);
    for (key, index) in [
        (Key::ArrowUp, 0),
        (Key::ArrowLeft, 1),
        (Key::ArrowDown, 2),
        (Key::ArrowRight, 3),
    ] {
        app.on_event(&Event::KeyDown {
            key: key.clone(),
            modifiers: Default::default(),
        });
        assert!(app.keys[index]);
        app.on_event(&Event::KeyUp {
            key,
            modifiers: Default::default(),
        });
        assert!(!app.keys[index]);
    }
    app.on_event(&Event::KeyDown {
        key: Key::ArrowRight,
        modifiers: Default::default(),
    });
    app.on_event(&Event::FocusLost);
    assert!(!app.keys.iter().any(|&held| held));
}
