mod camera;
use web_time::Instant;
#[cfg(target_arch = "wasm32")]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Theme {
    Light,
    Dark,
}

use agg_gui::theme::{set_visuals, Visuals};
#[cfg(not(target_arch = "wasm32"))]
use agg_gui_shell::winit::window::{Theme, Window};
mod mesh;
mod render;
mod ui;

use agg_gui::{
    draw_ctx::DrawCtx,
    event::{Event, EventResult, Key, MouseButton},
    App, Point, Rect, Size, Widget,
};
#[cfg(not(target_arch = "wasm32"))]
use agg_gui_shell::{NoHost, RedrawPolicy, ShellConfig, ShellError};
use agg_gui_wgpu::WgpuGfxCtx;
use box3d_wasm::studio::*;
use camera::Camera;
use glam::{Vec2, Vec3};
use std::{cell::RefCell, rc::Rc, sync::Arc};
use ui::{Action, Ui};

mod catalog;
mod diagrams;
mod playback;
mod world;
use catalog::{GROUPS, SCENES};
const DT: f32 = 1. / 60.;
const SPEEDS: [f32; 4] = [0.25, 0.5, 1., 2.];
enum Drag {
    Orbit,
    Pan,
    Grab(playback::Pull),
    Inspect(playback::Pull, glam::Quat, bool),
}
#[derive(Default)]
struct Studio {
    #[cfg(not(target_arch = "wasm32"))]
    window: std::sync::Weak<Window>,
    theme: Option<Theme>,
    effective: Option<Theme>,
    bounds: Rect,
    children: Vec<Box<dyn Widget>>,
    frame: world::Frame,
    grab: MouseGrab,
    steps: u64,
    seed: u32,
    track: usize,
    probe: usize,
    preset: usize,
    raw_contacts: bool,
    oracle: diagrams::oracle::Inspector,
    axes: diagrams::axes::Inspector,
    collision: diagrams::diagnostics::Controls,
    counts: [f32; 7],
    scroll: usize,
    browsing: bool,
    info: Vec<f32>,
    lines: Vec<(Vec3, Vec3)>,
    keys: [bool; 5],
    renderer: Rc<RefCell<render::Renderer>>,
    camera: Camera,
    home: Camera,
    group: usize,
    scene: usize,
    expanded: usize,
    paused: bool,
    speed: usize,
    grid: bool,
    debug: bool,
    last: Option<Instant>,
    time: f32,
    fps: f32,
    mouse: Point,
    drag: Option<Drag>,
    buttons: Vec<(Rect, Action)>,
}
impl Studio {
    fn zoom(&mut self, notches: f32) {
        // Both AGG shells report fractional wheel notches, including trackpads.
        if notches.is_finite() {
            self.camera.distance = (self.camera.distance * 1.2_f32.powf(-notches))
                .clamp(self.home.distance * 0.025, self.home.distance * 8.);
        }
    }

    fn sync_theme(&mut self) {
        #[cfg(not(target_arch = "wasm32"))]
        let current = self
            .theme
            .or_else(|| self.window.upgrade()?.theme())
            .unwrap_or(Theme::Light);
        #[cfg(target_arch = "wasm32")]
        let current = self.theme.unwrap_or_else(|| {
            if web_sys::window()
                .and_then(|w| w.match_media("(prefers-color-scheme: dark)").ok().flatten())
                .is_some_and(|q| q.matches())
            {
                Theme::Dark
            } else {
                Theme::Light
            }
        });
        if self.effective != Some(current) {
            set_visuals(if current == Theme::Light {
                Visuals::light()
            } else {
                Visuals::dark()
            });
            self.effective = Some(current);
        }
    }
    fn ui_scale(&self) -> f64 {
        (self.bounds.width / 960.)
            .min(self.bounds.height / 660.)
            .clamp(0.01, 1.)
    }
    fn rows(&self) -> usize {
        ((self.bounds.height / self.ui_scale() - 310.) / 32.)
            .floor()
            .max(2.) as usize
    }
    fn list_len(&self) -> usize {
        if self.browsing {
            GROUPS.len()
        } else {
            SCENES[self.expanded].len()
        }
    }
    fn scroll_by(&mut self, d: isize) {
        self.scroll = self
            .scroll
            .saturating_add_signed(d)
            .min(self.list_len().saturating_sub(self.rows()));
    }
    fn name(&self) -> &'static str {
        SCENES[self.group][self.scene].0
    }
    fn load(&mut self, group: usize, scene: usize) {
        if group != self.group || scene != self.scene {
            self.track = 0;
            self.probe = 0;
            self.preset = 0;
            self.raw_contacts = false;
            self.oracle = Default::default();
            self.axes = Default::default();
            self.collision = Default::default();
        }
        self.release();
        self.group = group;
        self.expanded = group;
        self.scene = scene;
        self.browsing = false;
        self.scroll = scene.saturating_sub(5);
        self.steps = 0;
        self.frame = world::Frame::default();
        self.info.clear();
        self.lines.clear();
        self.keys = [false; 5];
        if self.name() == "Scenarios" {
            regression_variant(Regression::Scenarios, self.track, self.probe);
        } else {
            (SCENES[group][scene].1)();
        }
        #[cfg(not(target_arch = "wasm32"))]
        self.family().visit(|w, _| {
            let workers = std::thread::available_parallelism().map_or(1, |n| n.get().min(8));
            box3d_rust::world::world_set_worker_count(w, workers as i32);
        });
        self.refresh();
        self.home = Camera::fit(&self.frame.poses, self.name());
        if let Some(at) = self.focus_position() {
            self.home.center = at + Vec3::Y;
            self.home.distance = if self.name() == "Driving" { 16. } else { 8. };
            self.home.radius = 12.;
            if self.name() == "Wagon" {
                self.home.distance = 12.;
                self.home.yaw = -1.12;
                self.home.pitch = 0.35;
            }
        }
        self.camera = self.home;
        self.renderer.borrow_mut().geometry = None;
        self.last = None;
        self.time = 0.;
    }
    fn tick(&mut self) {
        let now = Instant::now();
        let Some(last) = self.last.replace(now) else {
            return;
        };
        let delta = (now - last).as_secs_f32();
        if delta > 0. {
            self.fps = self.fps * 0.92 + 0.08 / delta
        }
        if self.name() == "Ghost Oracle" && self.oracle.progress() {
            self.refresh();
            self.frame.dirty = true;
            self.renderer.borrow_mut().geometry = None;
        }
        if self.paused {
            return;
        }
        self.time += delta.min(0.1) * SPEEDS[self.speed];
        while self.time >= DT {
            self.advance();
            self.time -= DT;
        }
    }
    fn viewport(&self) -> Rect {
        Rect::new(
            232.,
            40.,
            self.bounds.width / self.ui_scale() - 232.,
            self.bounds.height / self.ui_scale() - 100.,
        )
    }
    fn ray(&self) -> Vec3 {
        let r = self.viewport();
        self.camera.ray(
            Vec2::new(
                ((self.mouse.x - r.x) / r.width * 2. - 1.) as f32,
                ((self.mouse.y - r.y) / r.height * 2. - 1.) as f32,
            ),
            (r.width / r.height) as f32,
        )
    }
    fn act(&mut self, a: Action) {
        match a {
            Action::Theme(choice) => {
                self.theme = choice;
                #[cfg(not(target_arch = "wasm32"))]
                if let Some(window) = self.window.upgrade() {
                    window.set_theme(choice);
                }
                self.sync_theme();
            }
            Action::Adjust(op, dir) => {
                self.collision.adjust(op, dir);
                self.refresh();
                self.frame.dirty = true;
                self.renderer.borrow_mut().geometry = None;
            }
            Action::Axes(op) => {
                self.axes
                    .command(op, self.name() == "Edge Axis Wedge", &mut self.info);
                self.refresh();
                self.frame.dirty = true;
                self.renderer.borrow_mut().geometry = None;
            }
            Action::Oracle(op) => {
                self.oracle.command(op);
                self.refresh();
                self.frame.dirty = true;
                self.renderer.borrow_mut().geometry = None;
            }
            Action::Preset => {
                let count = diagrams::presets::cases(self.name()).len();
                self.preset = (self.preset + 1) % count;
                self.load(self.group, self.scene);
            }
            Action::RawContacts => {
                self.raw_contacts = !self.raw_contacts;
                self.refresh();
                self.frame.dirty = true;
            }
            Action::Track => {
                self.track = (self.track + 1) % TRACKS.len();
                self.load(self.group, self.scene);
            }
            Action::Probe => {
                self.probe = (self.probe + 1) % PROBES.len();
                self.load(self.group, self.scene);
            }
            Action::Groups => {
                self.browsing = !self.browsing;
                self.scroll = 0;
            }
            Action::Group(i) => {
                self.expanded = i;
                self.browsing = false;
                self.scroll = 0;
            }
            Action::Scroll(d) => self.scroll_by(d),
            Action::Scene(i) => self.load(self.expanded, i),
            Action::Play => self.paused = !self.paused,
            Action::Step => {
                self.paused = true;
                self.advance();
            }
            Action::Reset => self.load(self.group, self.scene),
            Action::Speed(i) => self.speed = i,
            Action::Axis(i) => {
                use std::f32::consts::FRAC_PI_2;
                self.camera.yaw = if i == 0 { FRAC_PI_2 } else { 0. };
                self.camera.pitch = if i == 1 { FRAC_PI_2 - 0.001 } else { 0. };
            }
            Action::Home => self.camera = self.home,
            Action::Grid => self.grid = !self.grid,
            Action::Debug => self.debug = !self.debug,
            Action::Launch => {
                match self.name() {
                    "Explosion" => bench_explode(),
                    "Weeble" => bodies_explode(),
                    "Sensor Hits" => sensor_launch(),
                    "Stall" => {
                        sim_cont_stall_launch();
                    }
                    "Mesh Drop" | "Rough Mesh Drop" if self.family() == Family::Sim => {
                        self.seed = self.seed.wrapping_add(1);
                        sim_cont_mesh_drop_generate(self.seed);
                        self.frame = world::Frame::default();
                        self.steps = 0;
                    }
                    "Bullet vs Stack" => {
                        sim_launch_bullet();
                    }
                    _ => return,
                }
                self.renderer.borrow_mut().geometry = None;
            }
        }
    }
    fn down(&mut self, button: MouseButton, shift: bool, ctrl: bool) {
        if let Some(&(_, action)) = self.buttons.iter().find(|(r, _)| r.contains(self.mouse)) {
            self.act(action);
            return;
        }
        if !self.viewport().contains(self.mouse) {
            return;
        }
        let o = self.camera.eye();
        let t = self.ray() * 1000.;
        self.release();
        self.drag = if (ctrl || shift) && self.inspectable() {
            self.inspect(shift && !ctrl)
        } else if ctrl {
            self.pull(o, t)
        } else if button != MouseButton::Left {
            Some(Drag::Pan)
        } else if shift {
            self.throw(o, t);
            None
        } else {
            Some(Drag::Orbit)
        };
    }
    fn motion(&mut self, prev: Point) {
        let x = (self.mouse.x - prev.x) as f32;
        let y = (self.mouse.y - prev.y) as f32;
        match self.drag {
            Some(Drag::Orbit) => {
                self.camera.yaw -= x * 0.007;
                self.camera.pitch = (self.camera.pitch - y * 0.007).clamp(-1.5, 1.5);
            }
            Some(Drag::Pan) => {
                self.camera.center -= self
                    .camera
                    .view()
                    .inverse()
                    .transform_vector3(Vec3::new(x, y, 0.))
                    * self.camera.distance
                    * 0.82
                    / self.viewport().height as f32;
            }
            Some(Drag::Inspect(ref pull, q, rotate)) => {
                let (p, r) = if rotate {
                    let delta = Vec3::new(
                        (pull.origin.y - self.mouse.y) as f32,
                        (self.mouse.x - pull.origin.x) as f32,
                        0.,
                    ) * 0.01;
                    (
                        pull.hit,
                        glam::Quat::from_scaled_axis(
                            pull.plane.view().inverse().transform_vector3(delta),
                        ) * q,
                    )
                } else {
                    (pull.target(self.mouse, self.viewport().height as f32), q)
                };
                self.update_inspector(p, r);
            }
            Some(Drag::Grab(ref pull)) => {
                let p = pull.target(self.mouse, self.viewport().height as f32);
                self.move_pull(p);
            }
            None => {}
        }
    }
}
impl Widget for Studio {
    fn type_name(&self) -> &'static str {
        "Box3D Studio"
    }
    fn bounds(&self) -> Rect {
        self.bounds
    }
    fn set_bounds(&mut self, b: Rect) {
        self.bounds = b
    }
    fn children(&self) -> &[Box<dyn Widget>] {
        &self.children
    }
    fn children_mut(&mut self) -> &mut Vec<Box<dyn Widget>> {
        &mut self.children
    }
    fn layout(&mut self, s: Size) -> Size {
        s
    }
    fn needs_draw(&self) -> bool {
        true
    }
    fn is_focusable(&self) -> bool {
        true
    }
    fn paint(&mut self, ctx: &mut dyn DrawCtx) {
        let r = self.viewport();
        if r.width < 1. || r.height < 1. {
            return;
        }
        self.sync_theme();
        self.tick();
        ctx.save();
        ctx.scale(self.ui_scale(), self.ui_scale());
        ctx.set_font(agg_gui::font_settings::current_system_font().unwrap());
        let mut rect = r;
        let t = ctx.transform();
        t.transform(&mut rect.x, &mut rect.y);
        rect.width *= t.sx;
        rect.height *= t.sy;
        if let Some(g) = ctx
            .as_any_mut()
            .and_then(|a| a.downcast_mut::<WgpuGfxCtx>())
        {
            self.refresh();
            let poses = &self.frame.poses;
            let mut render = self.renderer.borrow_mut();
            if self.frame.dirty || render.geometry.is_none() {
                self.frame.dirty = false;
                render.geometry = Some(mesh::Geometry::build(poses, &self.frame.triangles));
                render.dirty = true;
            }
            render.instances =
                render
                    .geometry
                    .as_ref()
                    .unwrap()
                    .instances(poses, self.debug, self.camera.eye().y);
            render.uniform = self.camera.uniform((r.width / r.height) as f32, self.grid);
            // Keep obstacles visible ahead of the vehicle even at close zoom.
            if matches!(self.name(), "Wagon" | "Raycast Vehicle" | "Driving") {
                render.uniform[8][3] = self.camera.distance.max(46.);
            }
            render.uniform[9][3] = matches!(self.name(), "Spinner" | "Wedged Sphere") as u8 as f32;
            render.uniform[9][2] = (self.effective == Some(Theme::Light)) as u8 as f32;
            g.push_custom_render(self.renderer.clone(), rect);
        }
        self.buttons = Ui::draw(ctx, self);
        ctx.restore();
    }
    fn on_event(&mut self, e: &Event) -> EventResult {
        let scale = self.ui_scale();
        let logical = |pos: Point| Point::new(pos.x / scale, pos.y / scale);
        match e {
            Event::MouseDown {
                pos,
                button,
                modifiers,
            } => {
                self.mouse = logical(*pos);
                self.down(*button, modifiers.shift, modifiers.ctrl || modifiers.meta);
            }
            Event::MouseMove { pos } => {
                let prev = self.mouse;
                self.mouse = logical(*pos);
                self.motion(prev);
            }
            Event::FocusLost => {
                self.keys.fill(false);
                self.release();
            }
            Event::MouseUp { .. } => self.release(),
            Event::MouseWheel { pos, delta_y, .. } if logical(*pos).x < 232. => {
                self.scroll_by(if *delta_y > 0. { -1 } else { 1 })
            }
            Event::MouseWheel { pos, delta_y, .. } if self.viewport().contains(logical(*pos)) => {
                self.zoom(*delta_y as f32);
            }
            Event::KeyDown {
                key: Key::Char(c), ..
            }
            | Event::KeyUp {
                key: Key::Char(c), ..
            } if self.controlled() && "wasd ".contains(c.to_ascii_lowercase()) => {
                let index = "wasd ".find(c.to_ascii_lowercase()).unwrap();
                self.keys[index] = matches!(e, Event::KeyDown { .. });
            }
            Event::KeyDown {
                key: Key::Char(c), ..
            } => match c.to_ascii_lowercase() {
                ' ' => self.act(Action::Play),
                'r' => self.act(Action::Reset),
                'f' => self.act(Action::Home),
                '.' => self.act(Action::Step),
                _ => return EventResult::Ignored,
            },
            _ => return EventResult::Ignored,
        }
        EventResult::Consumed
    }
}
#[cfg(not(target_arch = "wasm32"))]
pub fn run() -> Result<(), ShellError> {
    let mut config = ShellConfig::new("Box3D Studio")
        .with_logical_size(1280., 800.)
        .with_min_logical_size(960., 660.)
        .with_redraw_policy(RedrawPolicy::Continuous);
    if let Some(file) = std::env::var_os("BOX3D_SCREENSHOT") {
        config = config.with_screenshot(file, 10);
    }
    agg_gui_shell::run(config, |init| {
        let mut studio = Studio {
            window: Arc::downgrade(init.window()),
            grid: true,
            speed: 2,
            ..Default::default()
        };
        if let Ok(choice) = std::env::var("BOX3D_THEME") {
            studio.act(Action::Theme(match choice.as_str() {
                "dark" => Some(Theme::Dark),
                "light" => Some(Theme::Light),
                _ => None,
            }));
        }
        Ok((
            build(studio, std::env::var("BOX3D_SCENE").unwrap_or_default()),
            NoHost,
        ))
    })
}

#[cfg(target_arch = "wasm32")]
#[wasm_bindgen::prelude::wasm_bindgen(start)]
pub fn start() -> Result<(), wasm_bindgen::JsValue> {
    use agg_gui_web_shell::{start, NoHost, RedrawPolicy, WebShellConfig};
    let config = WebShellConfig::new("studio")
        .with_app_name("Box3D Studio")
        .with_redraw_policy(RedrawPolicy::Continuous);
    start(config, |_| {
        let requested = web_sys::window()
            .and_then(|w| w.location().search().ok())
            .and_then(|s| web_sys::UrlSearchParams::new_with_str(&s).ok())
            .and_then(|p| p.get("scene"))
            .unwrap_or_default();
        Ok((
            build(
                Studio {
                    grid: true,
                    speed: 2,
                    ..Default::default()
                },
                requested,
            ),
            NoHost,
        ))
    })
    .map_err(|e| wasm_bindgen::JsValue::from_str(&e.to_string()))
}

fn build(mut studio: Studio, requested: String) -> App {
    agg_gui::font_settings::set_system_font(Some(Arc::new(agg_gui::fonts::standard_ui_font())));
    studio.sync_theme();
    let (group, scene) = SCENES
        .iter()
        .enumerate()
        .find_map(|(i, g)| {
            g.iter()
                .position(|(name, _, _)| {
                    name.eq_ignore_ascii_case(&requested)
                        || format!("{}/{}", GROUPS[i], name).eq_ignore_ascii_case(&requested)
                })
                .map(|j| (i, j))
        })
        .unwrap_or_default();
    studio.load(group, scene);
    let mut app = App::new(Box::new(studio));
    app.focus_first();
    app
}
#[cfg(test)]
mod tests;
