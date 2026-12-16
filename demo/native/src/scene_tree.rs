//! Flatten only the expanded branches. Each leaf carries its own catalog
//! coordinates so opening a branch never replaces the running simulation.
use super::{GROUPS, SCENES};
use agg_gui::{Key, Point, Rect};

pub const ROW: f64 = 26.;
pub const TOP: f64 = 142.;
#[derive(Default)]
pub struct SceneTree {
    pub open: [bool; GROUPS.len()],
    pub cursor: Option<(usize, Option<usize>)>,
    first: usize,
    wheel: f64,
    grab: Option<f64>,
}

impl SceneTree {
    pub fn key(&mut self, key: &Key, current: (usize, usize), rows: usize) -> bool {
        if matches!(key, Key::Tab) {
            self.cursor = if self.cursor.is_some() {
                None
            } else {
                let (g, i) = current;
                Some((g, self.open[g].then_some(i)))
            };
        } else if let Some((g, item)) = self.cursor {
            match key {
                Key::Escape => self.cursor = None,
                Key::ArrowDown | Key::ArrowUp => {
                    let index = self.entries().position(|e| e == (g, item)).unwrap_or(0);
                    let next = if matches!(key, Key::ArrowDown) {
                        index + 1
                    } else {
                        index.saturating_sub(1)
                    };
                    let row = self.entries().nth(next);
                    if row.is_some() {
                        self.cursor = row;
                    }
                }
                Key::ArrowLeft if item.is_some() => self.cursor = Some((g, None)),
                Key::ArrowLeft => self.open[g] = false,
                Key::ArrowRight if item.is_none() => {
                    if self.open[g] && !SCENES[g].is_empty() {
                        self.cursor = Some((g, Some(0)));
                    }
                    self.open[g] = true;
                }
                Key::ArrowRight => {}
                Key::Enter if item.is_none() => self.open[g] = !self.open[g],
                _ => return false,
            }
        } else {
            return false;
        }
        if let Some(cursor) = self.cursor {
            let index = self.entries().position(|e| e == cursor).unwrap();
            self.first = self
                .first
                .min(self.limit(rows))
                .clamp((index + 1).saturating_sub(rows), index);
        }
        true
    }

    pub fn entries(&self) -> impl Iterator<Item = (usize, Option<usize>)> + '_ {
        SCENES.iter().enumerate().flat_map(|(g, scenes)| {
            let count = if self.open[g] { scenes.len() } else { 0 };
            std::iter::once((g, None)).chain((0..count).map(move |i| (g, Some(i))))
        })
    }
    fn limit(&self, rows: usize) -> usize {
        self.entries().count().saturating_sub(rows)
    }
    pub fn visible(&self, rows: usize) -> impl Iterator<Item = (usize, Option<usize>)> + '_ {
        self.entries()
            .skip(self.first.min(self.limit(rows)))
            .take(rows)
    }
    pub fn reveal(&mut self, group: usize, scene: usize, rows: usize) {
        self.cursor = None;
        self.open[group] = true;
        let index = self
            .entries()
            .position(|e| e == (group, Some(scene)))
            .unwrap();
        let start = self.first.min(self.limit(rows));
        if index < start || index >= start + rows {
            self.first = index.saturating_sub(rows / 2).min(self.limit(rows));
        }
    }
    pub fn toggle(&mut self, group: usize, rows: usize) {
        self.first = self.first.min(self.limit(rows));
        self.cursor = Some((group, None));
        self.open[group] = !self.open[group];
        self.first = self.first.min(self.limit(rows));
        // Keep the first child reachable when the bottom header opens.
        if self.open[group] {
            let head = self.entries().position(|e| e == (group, None)).unwrap();
            if head + 1 >= self.first + rows {
                self.first = head.min(self.limit(rows));
            }
        }
    }
    pub fn set_all(&mut self, open: bool) {
        self.cursor = Some((0, None));
        self.open.fill(open);
        self.first = 0;
        self.wheel = 0.;
    }
    pub fn scroll(&mut self, delta: f64, rows: usize) {
        self.wheel -= 3. * delta;
        let steps = self.wheel.trunc() as isize;
        self.wheel -= steps as f64;
        let max = self.limit(rows);
        self.first = self.first.min(max).saturating_add_signed(steps).min(max);
    }
    pub fn bar(&self, top: f64, rows: usize) -> Option<(Rect, Rect)> {
        let max = self.limit(rows);
        if max == 0 {
            return None;
        }
        let height = rows as f64 * ROW;
        let thumb = (height * rows as f64 / (max + rows) as f64).max(24.);
        let offset = (height - thumb) * self.first.min(max) as f64 / max as f64;
        Some((
            Rect::new(218., top - height, 13., height),
            Rect::new(222., top - offset - thumb, 5., thumb),
        ))
    }
    pub fn press(&mut self, pos: Point, top: f64, rows: usize) -> bool {
        let Some((track, thumb)) = self.bar(top, rows) else {
            return false;
        };
        if !track.contains(pos) {
            return false;
        }
        self.grab = Some(if (thumb.y..=thumb.y + thumb.height).contains(&pos.y) {
            thumb.y + thumb.height - pos.y
        } else {
            thumb.height / 2.
        });
        self.drag(pos, top, rows)
    }
    pub fn drag(&mut self, pos: Point, top: f64, rows: usize) -> bool {
        let Some(grab) = self.grab else { return false };
        if let Some((track, thumb)) = self.bar(top, rows) {
            let fraction = ((top - pos.y - grab) / (track.height - thumb.height)).clamp(0., 1.);
            self.first = (fraction * self.limit(rows) as f64).round() as usize;
        }
        true
    }
    pub fn release(&mut self) {
        self.grab = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn branches_are_independent_and_every_scene_is_reachable() {
        let mut tree = SceneTree::default();
        tree.toggle(0, 10);
        tree.toggle(1, 10);
        assert!(tree.open[0] && tree.open[1]);
        tree.toggle(0, 10);
        assert!(tree.open[1]);
        tree.set_all(true);
        assert_eq!(
            tree.entries().count(),
            GROUPS.len() + SCENES.iter().map(|s| s.len()).sum::<usize>()
        );
        for (g, group) in SCENES.iter().enumerate() {
            for i in 0..group.len() {
                tree.reveal(g, i, 10);
                assert!(tree.visible(10).any(|row| row == (g, Some(i))));
            }
        }
        tree.set_all(false);
        assert_eq!(tree.entries().count(), GROUPS.len());
        tree.scroll(-0.2, 10);
        tree.scroll(-0.2, 10);
        assert_eq!(tree.visible(10).next(), Some((1, None)));
        assert!(tree.press(Point::new(225., 499.), 500., 10));
        tree.drag(Point::new(225., 0.), 500., 10);
        assert_eq!(tree.visible(10).last(), Some((GROUPS.len() - 1, None)));
        tree.release();
        assert!(!tree.drag(Point::new(225., 500.), 500., 10));
    }
}

impl super::Studio {
    pub(super) fn library_event(&mut self, event: &agg_gui::Event) -> bool {
        let agg_gui::Event::KeyDown { key, .. } = event else {
            return false;
        };
        if matches!(key, Key::Enter) {
            if let Some((g, Some(i))) = self.library.cursor {
                self.act(super::Action::Scene(g, i));
                return true;
            }
        }
        if self.library.key(key, (self.group, self.scene), self.rows()) {
            self.keys.fill(false);
            return true;
        }
        false
    }
}

#[cfg(test)]
#[test]
fn keyboard_navigates_without_starting_scenes_until_enter() {
    use crate::*;
    let mut app = Studio::default();
    app.set_bounds(Rect::new(0., 0., 1000., 680.));
    let g = GROUPS.iter().position(|&s| s == "Stacking").unwrap();
    app.load(g, 0);
    app.library.reveal(g, 0, 4);
    let press = |a: &mut Studio, key| {
        a.on_event(&Event::KeyDown {
            key,
            modifiers: Default::default(),
        });
    };
    press(&mut app, Key::Tab);
    press(&mut app, Key::ArrowLeft);
    assert_eq!(app.library.cursor, Some((g, None)));
    press(&mut app, Key::ArrowLeft);
    assert!(!app.library.open[g]);
    press(&mut app, Key::ArrowRight);
    press(&mut app, Key::ArrowRight);
    press(&mut app, Key::ArrowDown);
    assert_eq!(app.scene, 0);
    press(&mut app, Key::Enter);
    assert_eq!(app.scene, 1);
    press(&mut app, Key::ArrowUp);
    assert_eq!(app.library.cursor, Some((g, Some(0))));
    app.library.set_all(true);
    for _ in 0..40 {
        press(&mut app, Key::ArrowDown);
    }
    assert!(app
        .library
        .visible(app.rows())
        .any(|row| Some(row) == app.library.cursor));
    assert_eq!(app.scene, 1);
    press(&mut app, Key::Escape);
    assert!(app.library.cursor.is_none());
}
