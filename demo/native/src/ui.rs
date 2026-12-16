use super::{Studio, Theme, GROUPS, SCENES};
use agg_gui::{draw_ctx::DrawCtx, Color, Point, Rect};
#[derive(Clone, Copy)]
pub enum Action {
    Theme(Option<Theme>),
    Oracle(super::diagrams::oracle::Command),
    Axes(super::diagrams::axes::Command),
    Adjust(super::diagrams::diagnostics::Param, i32),
    Preset,
    RawContacts,
    Track,
    Probe,
    Expand(bool),
    Group(usize),
    Scene(usize, usize),
    Play,
    Step,
    Reset,
    Speed(usize),
    Home,
    Axis(usize),
    Grid,
    Debug,
    Launch,
}
#[derive(Clone, Copy)]
struct Palette {
    bar: u32,
    panel: u32,
    raised: u32,
    muted: u32,
    text: u32,
    accent: u32,
    selected: u32,
    hover: u32,
    warning: u32,
    awake: u32,
    asleep: u32,
}
const DARK: Palette = Palette {
    bar: 0x10151f,
    panel: 0x161d29,
    raised: 0x242e40,
    muted: 0x9bafc9,
    text: 0xe5edf8,
    accent: 0x54e2ce,
    selected: 0x173d43,
    hover: 0x35455e,
    warning: 0xffb74d,
    awake: 0xff8152,
    asleep: 0x95b8e5,
};
const LIGHT: Palette = Palette {
    bar: 0xffffff,
    panel: 0xf7f9fc,
    raised: 0xe4ebf3,
    muted: 0x4e6177,
    text: 0x15253c,
    accent: 0x00776f,
    selected: 0xd3f2ed,
    hover: 0xcddce9,
    warning: 0x9d5100,
    awake: 0xb33109,
    asleep: 0x335582,
};
pub struct Ui<'a> {
    palette: Palette,
    ctx: &'a mut dyn DrawCtx,
    buttons: Vec<(Rect, Action)>,
    mouse: Point,
}
fn color(c: u32) -> Color {
    Color::from_rgb8((c >> 16) as u8, (c >> 8) as u8, c as u8)
}
impl<'a> Ui<'a> {
    fn panel(&mut self, r: Rect, radius: f64, c: u32) {
        self.ctx.set_fill_color(color(c));
        self.ctx.begin_path();
        self.ctx.rounded_rect(r.x, r.y, r.width, r.height, radius);
        self.ctx.fill();
    }
    fn label(&mut self, x: f64, y: f64, size: f64, c: u32, s: &str) {
        self.ctx.set_font_size(size);
        self.ctx.set_fill_color(color(c));
        self.ctx.fill_text(s, x, y - size * 0.36);
    }
    fn hit(&mut self, r: Rect, a: Action) -> bool {
        self.buttons.push((r, a));
        r.contains(self.mouse)
    }
    fn button(&mut self, r: Rect, a: Action, s: &str, active: bool) {
        let p = self.palette;
        let hot = self.hit(r, a);
        self.panel(
            r,
            6.,
            if active {
                p.accent
            } else if hot {
                p.hover
            } else {
                p.raised
            },
        );
        self.ctx.set_font_size(13.);
        let width = self.ctx.measure_text(s).map_or(0., |m| m.width);
        self.label(
            r.x + (r.width - width) * 0.5,
            r.y + r.height * 0.5,
            13.,
            if active { p.bar } else { p.text },
            s,
        );
    }
    fn stepper(&mut self, x: f64, y: f64, label: &str, op: super::diagrams::diagnostics::Param) {
        self.panel(Rect::new(x, y, 180., 32.), 6., self.palette.panel);
        self.button(
            Rect::new(x, y, 30., 32.),
            Action::Adjust(op, -1),
            "-",
            false,
        );
        self.label(x + 37., y + 16., 12., self.palette.text, label);
        self.button(
            Rect::new(x + 150., y, 30., 32.),
            Action::Adjust(op, 1),
            "+",
            false,
        );
    }
    fn collision(&mut self, app: &Studio, view: Rect) {
        use super::diagrams::diagnostics::Param::*;
        let c = &app.collision;
        if app.name() == "Hull 2D" {
            if c.labels {
                let vp = app.camera.vp((view.width / view.height) as f32);
                for (i, pose) in app
                    .frame
                    .poses
                    .chunks_exact(13)
                    .take(c.points() as usize)
                    .enumerate()
                {
                    let ndc = vp.project_point3(glam::Vec3::from_slice(pose));
                    if ndc.x.abs() < 1. && ndc.y.abs() < 1. && (0.0..=1.0).contains(&ndc.z) {
                        self.label(
                            view.x + (ndc.x as f64 + 1.) * view.width / 2. + 5.,
                            view.y + (ndc.y as f64 + 1.) * view.height / 2. + 7.,
                            11.,
                            self.palette.text,
                            &i.to_string(),
                        );
                    }
                }
            }
            self.button(
                Rect::new(258., 65., 114., 32.),
                Action::Adjust(Source, 1),
                ["Random ›", "Circle ›", "Grid ›", "Sliver ›"][c.source],
                true,
            );
            if c.source < 2 {
                self.stepper(380., 65., &format!("Points  {}", c.count), Count);
            }
            if c.source == 0 {
                self.button(
                    Rect::new(568., 65., 112., 32.),
                    Action::Adjust(Seed, 1),
                    "Regenerate",
                    false,
                );
            }
            self.stepper(258., 105., &format!("Target  {}", c.target), Target);
            for (i, (title, op, on)) in [
                ("Collinear", Collinear, c.flags & 1 != 0),
                ("Exact merge", Exact, c.flags & 2 != 0),
                ("Labels", Labels, c.labels),
            ]
            .into_iter()
            .enumerate()
            {
                self.button(
                    Rect::new(446. + 115. * i as f64, 105., 109., 32.),
                    Action::Adjust(op, 1),
                    title,
                    on,
                );
            }
        } else {
            self.button(
                Rect::new(258., 65., 180., 32.),
                Action::Adjust(Encroach, 1),
                "Can encroach",
                c.encroach,
            );
            self.stepper(
                446.,
                65.,
                &format!("Gap  {:.1} mm", c.gap as f32 * 0.1),
                Gap,
            );
            self.stepper(
                258.,
                105.,
                &format!("Angle  {:.1}°", c.angle as f32 * 0.1),
                Angle,
            );
            self.stepper(
                446.,
                105.,
                &format!("Distance  {:.1}", c.distance as f32 * 0.1),
                Distance,
            );
        }
        self.label(258., 154., 13., self.palette.text, &c.status);
    }
    fn axes(&mut self, app: &Studio, x: f64, y: f64) {
        let view = app.camera.view();
        let p = self.palette;
        self.panel(Rect::new(x - 52., y - 52., 104., 104.), 52., p.panel);
        for (i, axis) in [glam::Vec3::X, glam::Vec3::Y, glam::Vec3::Z]
            .iter()
            .enumerate()
        {
            let v = view.transform_vector3(*axis);
            let a = x + v.x as f64 * 36.;
            let b = y + v.y as f64 * 36.;
            let c = [0xc84455, 0x008575, 0x3869d2][i];
            self.ctx.set_line_width(2.);
            self.ctx.set_stroke_color(color(c));
            self.ctx.begin_path();
            self.ctx.move_to(x, y);
            self.ctx.line_to(a, b);
            self.ctx.stroke();
            let r = Rect::new(a - 10., b - 10., 20., 20.);
            let hot = self.hit(r, Action::Axis(i));
            self.panel(r, 10., if hot { p.accent } else { c });
            self.label(
                a - 3.5,
                b,
                11.,
                if hot { p.bar } else { 0xffffff },
                ["X", "Y", "Z"][i],
            );
        }
    }
    pub fn draw(ctx: &'a mut dyn DrawCtx, app: &Studio) -> Vec<(Rect, Action)> {
        let p = if app.effective == Some(Theme::Dark) {
            DARK
        } else {
            LIGHT
        };
        let mut u = Self {
            palette: p,
            ctx,
            buttons: vec![],
            mouse: app.mouse,
        };
        let view = app.viewport();
        if !app.lines.is_empty() {
            let vp = app.camera.vp((view.width / view.height) as f32);
            u.ctx.save();
            u.ctx.clip_rect(view.x, view.y, view.width, view.height);
            u.ctx.set_stroke_color(color(p.accent));
            u.ctx.set_line_width(1.);
            u.ctx.begin_path();
            for &(a, b) in &app.lines {
                let mut pair = [vp * a.extend(1.), vp * b.extend(1.)];
                if pair.iter().any(|v| v.w <= 0.) {
                    continue;
                }
                for (i, v) in pair.iter_mut().enumerate() {
                    let x = view.x + view.width * (1. + (v.x / v.w) as f64) * 0.5;
                    let y = view.y + view.height * (1. + (v.y / v.w) as f64) * 0.5;
                    if i == 0 {
                        u.ctx.move_to(x, y);
                    } else {
                        u.ctx.line_to(x, y);
                    }
                }
            }
            u.ctx.stroke();
            u.ctx.restore();
        }
        let w = view.width + view.x;
        let h = view.height + 100.;
        u.panel(Rect::new(0., 0., 232., h), 0., p.panel);
        u.panel(Rect::new(0., h - 60., w, 60.), 0., p.bar);
        u.panel(Rect::new(0., 0., w, 40.), 0., p.bar);
        u.label(20., h - 30., 25., p.accent, "\u{f1b2}");
        u.label(56., h - 30., 19., p.text, "Box3D");
        u.label(120., h - 30., 19., p.muted, "Studio");
        let total: usize = SCENES.iter().map(|s| s.len()).sum();
        u.label(
            20.,
            h - 84.,
            11.,
            p.muted,
            &format!("SCENE LIBRARY    /    {total}"),
        );
        u.button(
            Rect::new(12., h - 132., 99., 30.),
            Action::Expand(true),
            "Expand all",
            false,
        );
        u.button(
            Rect::new(117., h - 132., 101., 30.),
            Action::Expand(false),
            "Collapse all",
            false,
        );
        let rows = app.rows();
        let top = app.tree_top();
        for (index, (g, item)) in app.library.visible(rows).enumerate() {
            let y = top - (index + 1) as f64 * crate::scene_tree::ROW;
            let r = Rect::new(9., y, 208., 25.);
            let active = g == app.group;
            let selected = active && item == Some(app.scene);
            let action = item.map_or(Action::Group(g), |i| Action::Scene(g, i));
            let hot = u.hit(r, action);
            let focused = app.library.cursor == Some((g, item));
            if selected || hot || focused {
                u.panel(r, 5., if selected { p.selected } else { p.raised });
            }
            if focused {
                u.panel(Rect::new(r.x, r.y + 2., 3., r.height - 4.), 1.5, p.accent);
            }
            if let Some(i) = item {
                u.panel(
                    Rect::new(21., y, if selected { 3. } else { 1. }, 26.),
                    0.,
                    if selected { p.accent } else { p.raised },
                );
                let name = SCENES[g][i].0;
                let mut size = 13.;
                while size > 9. {
                    u.ctx.set_font_size(size);
                    if u.ctx.measure_text(name).is_none_or(|m| m.width <= 177.) {
                        break;
                    }
                    size -= 0.5;
                }
                u.label(
                    35.,
                    y + 13.,
                    size,
                    if selected { p.accent } else { p.text },
                    name,
                );
            } else {
                let ink = if active { p.accent } else { p.text };
                // Draw the disclosure mark directly so it works with every UI font.
                u.panel(Rect::new(17., y + 12., 9., 1.6), 0.8, ink);
                if !app.library.open[g] {
                    u.panel(Rect::new(20.7, y + 8.3, 1.6, 9.), 0.8, ink);
                }
                u.label(35., y + 13., 13., ink, GROUPS[g]);
                u.label(190., y + 13., 11., p.muted, &SCENES[g].len().to_string());
            }
        }
        if let Some((track, thumb)) = app.library.bar(top, rows) {
            u.panel(Rect::new(224., track.y, 1., track.height), 0., p.raised);
            u.panel(thumb, 2.5, p.muted);
        }
        let counts = app.counts;
        u.label(
            18.,
            62.,
            11.,
            p.muted,
            &format!("{} bodies    /    {} contacts", counts[0], counts[2]),
        );
        let top = h - 47.;
        u.button(
            Rect::new(248., top, 92., 34.),
            Action::Play,
            if app.paused {
                "\u{f04b}   Play"
            } else {
                "\u{f04c}   Pause"
            },
            true,
        );
        u.button(
            Rect::new(346., top, 74., 34.),
            Action::Step,
            "\u{f051}  Step",
            false,
        );
        u.button(
            Rect::new(426., top, 82., 34.),
            Action::Reset,
            "\u{f0e2}  Reset",
            false,
        );
        for (i, s) in ["¼×", "½×", "1×", "2×"].iter().enumerate() {
            u.button(
                Rect::new(530. + i as f64 * 46., top, 43., 34.),
                Action::Speed(i),
                s,
                i == app.speed,
            );
        }
        u.label(
            w - 198.,
            h - 30.,
            11.,
            if app.paused { p.warning } else { p.accent },
            if app.paused {
                "\u{f111}   PAUSED"
            } else {
                "\u{f111}   LIVE"
            },
        );
        u.label(
            w - 100.,
            h - 30.,
            13.,
            p.text,
            &format!("{:.0} FPS", app.fps),
        );
        u.label(258., h - 97., 21., p.text, app.name());
        u.label(
            258.,
            h - 124.,
            12.,
            p.muted,
            &if app.name() == "SAT vs GJK" && app.info.len() >= 2 {
                format!(
                    "1,000 pairs    /    SAT {:.2} ms    /    GJK {:.2} ms",
                    app.info[0], app.info[1]
                )
            } else {
                format!(
                    "Frame {}    /    {:.2} s",
                    app.steps,
                    app.steps as f32 / 60.
                )
            },
        );
        u.button(
            Rect::new(w - 310., h - 111., 84., 32.),
            Action::Grid,
            "\u{f00a}  Grid",
            app.grid,
        );
        u.button(
            Rect::new(w - 220., h - 111., 99., 32.),
            Action::Debug,
            "\u{f06e}  Activity",
            app.debug,
        );
        u.button(
            Rect::new(w - 115., h - 111., 94., 32.),
            Action::Home,
            "\u{f05b}  Reframe",
            false,
        );
        u.axes(app, w - 77., 116.);
        if app.debug {
            u.label(w - 205., h - 133., 12., p.awake, "\u{f111}  Awake");
            u.label(w - 116., h - 133., 12., p.asleep, "\u{f111}  Sleeping");
        }
        if matches!(app.name(), "Hull Culling" | "Edge Axis Wedge") {
            use super::diagrams::axes::Command::*;
            let a = &app.axes;
            let wedge = app.name() == "Edge Axis Wedge";
            let shape = if wedge {
                ["Slab", "Tetrahedron", "Complex"][a.shape]
            } else {
                ["Complex", "Cylinder"][a.shape]
            };
            u.button(
                Rect::new(258., 65., 122., 32.),
                Action::Axes(Hull),
                shape,
                true,
            );
            if wedge {
                u.button(
                    Rect::new(388., 65., 137., 32.),
                    Action::Axes(Find),
                    "Find example",
                    false,
                );
            } else {
                u.button(
                    Rect::new(388., 65., 153., 32.),
                    Action::Axes(Bound),
                    ["No bound", "Sphere bound", "Support bound", "Both bounds"][a.bound],
                    true,
                );
                for (i, (cmd, title, on)) in [
                    (Normals, "Normals", a.normals),
                    (Culled, "Culled", a.culled),
                    (Spheres, "Spheres", a.spheres),
                ]
                .into_iter()
                .enumerate()
                {
                    u.button(
                        Rect::new(258. + 100. * i as f64, 104., 94., 30.),
                        Action::Axes(cmd),
                        title,
                        on,
                    );
                }
            }
            u.label(258., if wedge { 112. } else { 149. }, 13., p.text, &a.text);
        }
        if matches!(app.name(), "Hull 2D" | "Encroach Cast") {
            u.collision(app, view);
        }
        let presets = super::diagrams::presets::cases(app.name());
        if let Some(case) = presets.get(app.preset) {
            u.button(
                Rect::new(258., 65., 125., 34.),
                Action::Preset,
                &format!("Case {} / {}  ›", app.preset + 1, presets.len()),
                true,
            );
            u.label(258., 111., 13., p.text, case.name);
        }
        if app.name() == "Ghost Oracle" {
            use super::diagrams::oracle::Command::*;
            let o = &app.oracle;
            u.button(
                Rect::new(258., 65., 125., 34.),
                Action::Oracle(Scene),
                &format!("{}  ›", o.name()),
                true,
            );
            for (i, (op, title)) in [
                (Back, "‹ Pose"),
                (Next, "Pose ›"),
                (Scan, "Scan 500"),
                (Ghost, "Find ghost"),
                (Miss, "Find miss"),
            ]
            .into_iter()
            .enumerate()
            {
                u.button(
                    Rect::new(258. + 102. * i as f64, 106., 96., 32.),
                    Action::Oracle(op),
                    title,
                    false,
                );
            }
            u.label(258., 153., 13., p.text, &o.status());
        }
        if !presets.is_empty() || app.name() == "Ghost Oracle" {
            u.button(
                Rect::new(394., 65., 149., 34.),
                Action::RawContacts,
                if app.raw_contacts {
                    "Raw contacts"
                } else {
                    "Filter ghosts"
                },
                !app.raw_contacts,
            );
        }
        if app.name() == "Scenarios" {
            u.button(
                Rect::new(258., 65., 160., 34.),
                Action::Track,
                &format!("Track   {}  ›", super::TRACKS[app.track]),
                true,
            );
            u.button(
                Rect::new(426., 65., 165., 34.),
                Action::Probe,
                &format!("Body   {}  ›", super::PROBES[app.probe]),
                true,
            );
        }
        let action = match app.name() {
            "Bullet vs Stack" | "Stall" => Some("Launch"),
            "Mesh Drop" | "Rough Mesh Drop" if app.family() == super::Family::Sim => {
                Some("Generate")
            }
            "Explosion" | "Weeble" => Some("Explode"),
            "Sensor Hits" => Some("Launch"),
            _ => None,
        };
        if let Some(label) = action {
            u.button(Rect::new(258., 65., 127., 34.), Action::Launch, label, true)
        }
        for (i, (mode, name)) in [
            (None, "System"),
            (Some(Theme::Light), "Light"),
            (Some(Theme::Dark), "Dark"),
        ]
        .into_iter()
        .enumerate()
        {
            u.button(
                Rect::new(10. + i as f64 * 72., 6., 68., 28.),
                Action::Theme(mode),
                name,
                app.theme == mode,
            );
        }
        let hints = if app.library.cursor.is_some() {
            "Arrows   Browse tree      Enter   Open      Esc / Tab   Control scene"
        } else if app.name() == "Wagon" {
            u.label(
                258.,
                76.,
                15.,
                p.text,
                &format!("Gait   {}", super::wagon_gait()),
            );
            "Up / Down or W / S   Gait     Left / Right or A / D   Steer     Space   Halt"
        } else if app.name() == "Raycast Vehicle" {
            "Arrows / WASD   Drive       Space   Brake       Drag   Orbit       Scroll   Zoom"
        } else if app.name() == "Contact" {
            "Arrows / WASD   Roll and collect       Drag   Orbit       Scroll   Zoom"
        } else if app.name() == "Driving" {
            "Arrows / WASD   Drive       Drag   Orbit       Scroll   Zoom"
        } else if app.controlled() {
            "Arrows / WASD   Move       Space   Jump       Drag   Orbit       Scroll   Zoom"
        } else if matches!(app.name(), "CapsulePlane" | "MoverOverlap") {
            "Ctrl + drag   Move capsule       Drag   Orbit       Scroll   Zoom"
        } else if matches!(app.name(), "Ghost Oracle" | "Hull 2D" | "Encroach Cast") {
            "Drag   Orbit       Right drag   Pan       Scroll   Zoom"
        } else if app.inspectable() {
            "Ctrl + drag   Move B       Shift + drag   Rotate B       Drag   Orbit       Scroll   Zoom"
        } else {
            "Drag   Orbit       Right drag   Pan       Scroll   Zoom       Ctrl + drag   Grab       Shift + click   Launch sphere"
        };
        u.label(250., 20., 12., p.text, hints);
        u.buttons
    }
}
