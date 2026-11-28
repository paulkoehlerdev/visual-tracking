use macroquad::{
    miniquad::{CursorIcon, window::set_mouse_cursor},
    prelude::*,
};

use super::{
    Layers, Playback,
    scene::{PATH, Scene},
};

pub(super) const WINDOW: Color = color_u8!(26, 28, 31, 255);
pub(super) const CANVAS: Color = color_u8!(18, 20, 23, 255);
pub(super) const TEXT: Color = color_u8!(237, 239, 242, 255);
pub(super) const MUTED: Color = color_u8!(166, 172, 181, 255);
pub(super) const OBSERVED: Color = color_u8!(246, 202, 103, 255);
const PANEL: Color = color_u8!(32, 35, 40, 255);
const DOCK: Color = color_u8!(34, 37, 43, 255);
const TRACK: Color = color_u8!(57, 61, 67, 255);
const HOVER: Color = color_u8!(45, 48, 54, 255);
const ACTIVE: Color = color_u8!(53, 57, 65, 255);
const DISABLED: Color = color_u8!(112, 117, 125, 255);

const MARGIN: f32 = 12.0;
const PANEL_RADIUS: f32 = 8.0;
const OVERLAY_INSET: f32 = 12.0;
const OVERLAY_PADDING: f32 = 4.0;
const CONTROL_HEIGHT: f32 = 30.0;
const CONTROL_GAP: f32 = 4.0;
const TOGGLES: [(f32, Action); 3] = [
    (88.0, Action::ToggleCloud),
    (72.0, Action::ToggleCameras),
    (54.0, Action::ToggleVideo),
];
const FIT_WIDTHS: [f32; 2] = [76.0, 62.0];
const VIDEO_HEADER_HEIGHT: f32 = 50.0;
const DOCK_HEIGHT: f32 = 62.0;
const DIVIDER_WIDTH: f32 = 12.0;
const MIN_FEED_WIDTH: f32 = 180.0;
const MIN_VIEW_WIDTH: f32 = 280.0;

pub(super) struct Layout {
    sidebar_limit: f32,
    pub view: Rect,
    pub feeds: Option<Rect>,
    pub timeline: Timeline,
    divider: Option<Rect>,
    video_available: bool,
    toggles: [(Rect, Action); 3],
    toggle_count: usize,
    fit: Option<[(Rect, Action); 2]>,
    grayscale: Option<(Rect, Action)>,
}

impl Layout {
    pub fn new(size: Vec2, show_video: bool, sidebar_width: f32) -> Self {
        let width = (size.x - 2.0 * MARGIN).max(1.0);
        let dock_y = (size.y - MARGIN - DOCK_HEIGHT).max(2.0 * MARGIN + 1.0);
        let workspace = Rect::new(MARGIN, MARGIN, width, dock_y - 2.0 * MARGIN);
        let sidebar_limit = max_sidebar_width(workspace.w);
        let video_available = sidebar_limit >= MIN_FEED_WIDTH && workspace.h >= 190.0;
        let (feeds, divider) = if show_video && video_available {
            let width = sidebar_width.clamp(MIN_FEED_WIDTH, sidebar_limit).round();
            let x = workspace.right() - width;
            (
                Some(Rect::new(x, workspace.y, width, workspace.h)),
                Some(Rect::new(
                    x - DIVIDER_WIDTH,
                    workspace.y,
                    DIVIDER_WIDTH,
                    workspace.h,
                )),
            )
        } else {
            (None, None)
        };
        let grayscale = feeds.map(|area| {
            let width = 88.0;
            (
                Rect::new(
                    area.right() - OVERLAY_INSET - width,
                    area.y + OVERLAY_INSET,
                    width,
                    CONTROL_HEIGHT,
                ),
                Action::ToggleGrayscale,
            )
        });
        let feeds = feeds.map(|area| {
            Rect::new(
                area.x,
                area.y + VIDEO_HEADER_HEIGHT,
                area.w,
                area.h - VIDEO_HEADER_HEIGHT,
            )
        });
        let pane_width = divider.map_or(workspace.w, |rect| rect.x - workspace.x);
        let view = Rect::new(workspace.x, workspace.y, pane_width, workspace.h);
        let toggle_width = TOGGLES.iter().map(|(width, _)| width).sum::<f32>() + 2.0 * CONTROL_GAP;
        let fit_width = FIT_WIDTHS.into_iter().sum::<f32>() + CONTROL_GAP;
        let wide = pane_width >= toggle_width + fit_width + 3.0 * OVERLAY_INSET;
        let mut x = view.x + OVERLAY_INSET;
        let y = view.y + OVERLAY_INSET;
        let toggles = TOGGLES.map(|(width, action)| {
            let rect = Rect::new(x, y, width, CONTROL_HEIGHT);
            x = rect.right() + CONTROL_GAP;
            (rect, action)
        });
        let toggle_count = toggles
            .iter()
            .take_while(|(rect, _)| {
                rect.right() + OVERLAY_PADDING <= view.right()
                    && rect.bottom() + OVERLAY_PADDING <= view.bottom()
            })
            .count();
        let fit_y = if wide {
            y
        } else {
            y + CONTROL_HEIGHT + 2.0 * OVERLAY_PADDING + CONTROL_GAP
        };
        let fit_visible = pane_width >= fit_width + 2.0 * OVERLAY_INSET
            && fit_y + CONTROL_HEIGHT + OVERLAY_PADDING <= view.bottom();
        let fit = fit_visible.then(|| {
            let x = view.right() - OVERLAY_INSET - fit_width;
            [
                (
                    Rect::new(x, fit_y, FIT_WIDTHS[0], CONTROL_HEIGHT),
                    Action::FitScene,
                ),
                (
                    Rect::new(
                        x + FIT_WIDTHS[0] + CONTROL_GAP,
                        fit_y,
                        FIT_WIDTHS[1],
                        CONTROL_HEIGHT,
                    ),
                    Action::FitRig,
                ),
            ]
        });
        Self {
            sidebar_limit,
            view,
            feeds,
            timeline: Timeline::new(Rect::new(MARGIN, dock_y, width, DOCK_HEIGHT)),
            divider,
            video_available,
            toggles,
            toggle_count,
            fit,
            grayscale,
        }
    }

    fn control_groups(&self) -> [&[(Rect, Action)]; 2] {
        [
            &self.toggles[..self.toggle_count],
            self.fit.as_ref().map_or(&[], |fit| fit.as_slice()),
        ]
    }

    pub fn over_controls(&self, mouse: Vec2) -> bool {
        self.control_groups()
            .into_iter()
            .filter_map(control_background)
            .any(|rect| rect.contains(mouse))
    }

    pub fn action(&self, mouse: Vec2) -> Option<Action> {
        self.control_groups()
            .into_iter()
            .flatten()
            .chain(self.grayscale.iter())
            .find_map(|&(rect, action)| {
                (rect.contains(mouse) && (action != Action::ToggleVideo || self.video_available))
                    .then_some(action)
            })
    }

    pub fn draw(&self, ty: &Typography, layers: &Layers, mouse: Vec2, resizing: bool) {
        mask_scene_corners(self.view);
        let [toggles, fit] = self.control_groups();
        let grayscale = self.grayscale.as_slice();
        for background in [toggles, fit, grayscale]
            .into_iter()
            .filter_map(control_background)
        {
            rounded(background, PANEL_RADIUS, PANEL);
        }
        for &(rect, action) in toggles.iter().chain(grayscale) {
            let (label, active, enabled) = match action {
                Action::ToggleCloud => ("Point cloud", layers.cloud, true),
                Action::ToggleCameras => ("Cameras", layers.cameras, true),
                Action::ToggleVideo => ("Video", self.feeds.is_some(), self.video_available),
                Action::ToggleGrayscale => ("Grayscale", layers.grayscale, true),
                _ => unreachable!(),
            };
            draw_toggle(ty, rect, label, active, enabled, mouse);
        }

        for (&(rect, _), label) in fit.iter().zip(["Fit scene", "Fit rig"]) {
            let hovered = rect.contains(mouse);
            if hovered {
                rounded(rect, 6.0, HOVER);
            }
            let center = rect.center();
            ty.text(
                label,
                center.x - ty.width(label, 13) * 0.5,
                center.y,
                13,
                if hovered { TEXT } else { MUTED },
            );
        }

        self.draw_scene_hint(ty);
        if let Some(divider) = self.divider {
            let color = if resizing || divider.contains(mouse) {
                PATH
            } else {
                DISABLED
            };
            let center = divider.center();
            for offset in [-5.0, 0.0, 5.0] {
                draw_circle(center.x, center.y + offset, 1.2, color);
            }
        }
    }

    fn draw_scene_hint(&self, ty: &Typography) {
        const INSET: f32 = 8.0;
        const PADDING: f32 = 9.0;
        const LINE_HEIGHT: f32 = 16.0;
        const SIZE: u16 = 11;

        let full = ["Drag to orbit  ·  Right-drag to pan  ·  Scroll to zoom"];
        let compact = ["Drag to orbit  ·  Right-drag to pan", "Scroll to zoom"];
        let available = self.view.w - 2.0 * (INSET + PADDING);
        let lines: &[&str] = if ty.width(full[0], SIZE) <= available {
            &full
        } else {
            &compact
        };
        let width = lines
            .iter()
            .map(|line| ty.width(line, SIZE))
            .fold(0.0, f32::max);
        let height = lines.len() as f32 * LINE_HEIGHT + 8.0;
        let top = self.view.bottom() - INSET - height;
        let controls_bottom = self
            .control_groups()
            .into_iter()
            .filter_map(control_background)
            .map(|rect| rect.bottom())
            .fold(self.view.y, f32::max);
        if width > available || top < controls_bottom + INSET {
            return;
        }

        let x = self.view.x + INSET;
        rounded(
            Rect::new(x, top, width + 2.0 * PADDING, height),
            PANEL_RADIUS,
            PANEL,
        );
        for (i, line) in lines.iter().enumerate() {
            let y = top + 4.0 + (i as f32 + 0.5) * LINE_HEIGHT;
            ty.text(line, x + PADDING, y, SIZE, MUTED);
        }
    }
}

fn draw_toggle(ty: &Typography, rect: Rect, label: &str, on: bool, enabled: bool, mouse: Vec2) {
    let hovered = enabled && rect.contains(mouse);
    if hovered {
        rounded(rect, 5.0, HOVER);
    }
    let center = rect.center();
    let color = if on || hovered {
        TEXT
    } else if enabled {
        MUTED
    } else {
        DISABLED
    };
    ty.text(
        label,
        center.x - ty.width(label, 13) * 0.5,
        center.y - 2.0,
        13,
        color,
    );
    if on {
        rounded(
            Rect::new(center.x - 8.0, center.y + 9.0, 16.0, 2.0),
            1.0,
            PATH,
        );
    }
}

fn control_background(controls: &[(Rect, Action)]) -> Option<Rect> {
    let first = controls.first()?.0;
    let last = controls.last()?.0;
    Some(Rect::new(
        first.x - OVERLAY_PADDING,
        first.y - OVERLAY_PADDING,
        last.right() - first.x + 2.0 * OVERLAY_PADDING,
        first.h + 2.0 * OVERLAY_PADDING,
    ))
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Action {
    ToggleCloud,
    ToggleCameras,
    ToggleVideo,
    ToggleGrayscale,
    FitScene,
    FitRig,
}

pub(super) struct Sidebar {
    pub width: f32,
    anchor: Option<f32>,
    resize_cursor: bool,
}

impl Sidebar {
    pub fn new(window_width: f32) -> Self {
        Self {
            width: (window_width * 0.30).round(),
            anchor: None,
            resize_cursor: false,
        }
    }

    pub fn update(&mut self, layout: &Layout, mouse: Vec2, pressed: bool, down: bool) -> bool {
        let hovered = layout
            .divider
            .is_some_and(|divider| divider.contains(mouse));
        if layout.feeds.is_none() {
            self.anchor = None;
        } else if pressed && down && hovered {
            self.anchor = layout.feeds.map(|feeds| feeds.w + mouse.x);
        }

        let resizing = if let Some(anchor) = self.anchor {
            self.width = (anchor - mouse.x).clamp(MIN_FEED_WIDTH, layout.sidebar_limit);
            true
        } else {
            false
        };
        if !down {
            self.anchor = None;
        }
        let resize_cursor = hovered || self.anchor.is_some();
        if resize_cursor != self.resize_cursor {
            self.resize_cursor = resize_cursor;
            set_mouse_cursor(if resize_cursor {
                CursorIcon::EWResize
            } else {
                CursorIcon::Default
            });
        }
        resizing
    }
}

fn max_sidebar_width(window_width: f32) -> f32 {
    window_width - DIVIDER_WIDTH - MIN_VIEW_WIDTH.max(window_width * 0.38)
}

pub(super) struct Timeline {
    dock: Rect,
    pub play: Rect,
    pub previous: Rect,
    pub next: Rect,
    pub track: Rect,
    show_frame: bool,
}

impl Timeline {
    fn new(dock: Rect) -> Self {
        let left = dock.x + 12.0;
        let y = dock.center().y - 17.0;
        let show_frame = dock.w >= 345.0;
        let track_end = dock.right() - if show_frame { 161.0 } else { 18.0 };
        let track_x = left + 118.0;
        Self {
            dock,
            play: Rect::new(left + 32.0, y, 38.0, 34.0),
            previous: Rect::new(left, y, 28.0, 34.0),
            next: Rect::new(left + 74.0, y, 28.0, 34.0),
            track: Rect::new(track_x, y, (track_end - track_x).max(1.0), 34.0),
            show_frame,
        }
    }

    pub fn draw(&self, ty: &Typography, scene: &Scene, playback: &Playback, mouse: Vec2) {
        rounded(self.dock, PANEL_RADIUS, DOCK);
        let duration = scene.duration();
        let y = self.play.center().y;
        let frame = scene.frame_at(playback.seconds);
        self.step_button(self.previous, -1.0, frame > 0, mouse);
        self.step_button(self.next, 1.0, frame + 1 < scene.frames.len(), mouse);
        let play_color = if duration <= 0.0 {
            ACTIVE
        } else if self.play.contains(mouse) {
            color_u8!(194, 207, 255, 255)
        } else {
            PATH
        };
        rounded(self.play, 6.0, play_color);
        let x = self.play.center().x;
        let icon = if duration > 0.0 { CANVAS } else { MUTED };
        if playback.playing {
            draw_rectangle(x - 5.0, y - 6.0, 3.0, 12.0, icon);
            draw_rectangle(x + 2.0, y - 6.0, 3.0, 12.0, icon);
        } else {
            draw_triangle(
                vec2(x - 3.5, y - 6.0),
                vec2(x - 3.5, y + 6.0),
                vec2(x + 6.5, y),
                icon,
            );
        }

        let progress = if duration > 0.0 {
            (playback.seconds / duration) as f32
        } else {
            0.0
        };
        if self.track.w > 1.0 {
            let rail = Rect::new(self.track.x, y - 2.5, self.track.w, 5.0);
            rounded(rail, 2.5, TRACK);
            let elapsed = rail.w * progress;
            if elapsed > 0.0 {
                rounded(Rect::new(rail.x, rail.y, elapsed, rail.h), 2.5, PATH);
            }
            if duration > 0.0 {
                let radius = if playback.scrubbing || self.track.contains(mouse) {
                    6.0
                } else {
                    4.5
                };
                draw_circle(rail.x + elapsed, y, radius, PATH);
            }
        }
        if self.show_frame {
            let time = format!("{:.2} / {:.2} s", playback.seconds, duration);
            let position = format!("Frame {} / {}", frame + 1, scene.frames.len());
            let end = self.dock.right() - 14.0;
            ty.label(&time, end - ty.label_width(&time, 13), y - 7.0, 13, TEXT);
            ty.text(
                &position,
                end - ty.width(&position, 12),
                y + 10.0,
                12,
                MUTED,
            );
        }
    }

    fn step_button(&self, rect: Rect, dir: f32, enabled: bool, mouse: Vec2) {
        let p = rect.center();
        let color = if enabled { TEXT } else { DISABLED };
        if enabled && rect.contains(mouse) {
            rounded(rect, 5.0, HOVER);
        }
        draw_line(
            p.x + dir * 5.0,
            p.y - 5.0,
            p.x + dir * 5.0,
            p.y + 5.0,
            1.5,
            color,
        );
        draw_triangle(
            p + vec2(-dir * 4.0, -5.0),
            p + vec2(-dir * 4.0, 5.0),
            p + vec2(dir * 3.0, 0.0),
            color,
        );
    }
}

pub(super) struct Typography {
    regular: Font,
    semibold: Font,
}

impl Typography {
    pub fn load() -> Result<Self, macroquad::Error> {
        let regular = load_ttf_font_from_bytes(include_bytes!("fonts/Inter-Regular.ttf"))?;
        let semibold = load_ttf_font_from_bytes(include_bytes!("fonts/Inter-SemiBold.ttf"))?;
        Ok(Self { regular, semibold })
    }

    pub fn width(&self, text: &str, size: u16) -> f32 {
        measure_text(text, Some(&self.regular), size, 1.0).width
    }

    fn label_width(&self, text: &str, size: u16) -> f32 {
        measure_text(text, Some(&self.semibold), size, 1.0).width
    }

    pub fn text(&self, text: &str, x: f32, y: f32, size: u16, color: Color) {
        draw_label(&self.regular, text, x, y, size, color);
    }

    pub fn label(&self, text: &str, x: f32, y: f32, size: u16, color: Color) {
        draw_label(&self.semibold, text, x, y, size, color);
    }
}

fn draw_label(font: &Font, text: &str, x: f32, center_y: f32, size: u16, color: Color) {
    if !text.is_empty() {
        draw_text_ex(
            text,
            x,
            center_y + f32::from(size) * 0.36,
            TextParams {
                font: Some(font),
                font_size: size,
                color,
                ..Default::default()
            },
        );
    }
}

pub(super) fn fill(rect: Rect, color: Color) {
    draw_rectangle(rect.x, rect.y, rect.w, rect.h, color);
}

fn rounded(rect: Rect, radius: f32, color: Color) {
    let r = radius.min(rect.w * 0.5).min(rect.h * 0.5);
    let (left, right) = (rect.x + r, rect.right() - r);
    let (top, bottom) = (rect.y + r, rect.bottom() - r);
    draw_rectangle(left, rect.y, right - left, rect.h, color);
    draw_rectangle(rect.x, top, r, bottom - top, color);
    draw_rectangle(right, top, r, bottom - top, color);
    for (x, y) in [(left, top), (right, top), (left, bottom), (right, bottom)] {
        draw_circle(x, y, r, color);
    }
}

fn mask_scene_corners(rect: Rect) {
    let radius = PANEL_RADIUS.min(rect.w * 0.5).min(rect.h * 0.5);
    // The 3D viewport is rectangular. Paint just the area outside each corner arc.
    for (corner, inward) in [
        (rect.point(), vec2(1.0, 1.0)),
        (vec2(rect.right(), rect.y), vec2(-1.0, 1.0)),
        (vec2(rect.x, rect.bottom()), vec2(1.0, -1.0)),
        (vec2(rect.right(), rect.bottom()), vec2(-1.0, -1.0)),
    ] {
        let mut previous = corner + inward * vec2(0.0, radius);
        for step in 1..=12 {
            let angle = std::f32::consts::FRAC_PI_2 * step as f32 / 12.0;
            let (sin, cos) = angle.sin_cos();
            let point = corner + inward * (Vec2::ONE - vec2(cos, sin)) * radius;
            draw_triangle(corner, previous, point, WINDOW);
            previous = point;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scene_controls_and_playback_stay_separate_when_the_sidebar_widens() {
        for (size, sidebar_width, wraps) in [
            (vec2(1180.0, 780.0), 354.0, false),
            (vec2(720.0, 540.0), 750.0, true),
        ] {
            let layout = Layout::new(size, true, sidebar_width);
            let fit = layout.fit.unwrap();
            assert_eq!(fit[0].0.y > layout.toggles[0].0.y, wraps);
            for (rect, action) in layout.toggles.into_iter().chain(fit) {
                assert!(layout.view.contains(rect.center()));
                assert!(layout.over_controls(rect.center()));
                assert!(layout.action(rect.center()) == Some(action));
            }
            assert!(!layout.over_controls(layout.view.center()));
            let (grayscale, _) = layout.grayscale.unwrap();
            assert!(layout.action(grayscale.center()) == Some(Action::ToggleGrayscale));
            assert!(grayscale.bottom() < layout.feeds.unwrap().y);
            assert!(
                Layout::new(size, false, sidebar_width).action(grayscale.center())
                    != Some(Action::ToggleGrayscale)
            );
            assert!(layout.timeline.dock.y > layout.view.bottom());
            assert!(layout.timeline.dock.y > layout.feeds.unwrap().bottom());
            assert!(layout.timeline.next.right() < layout.timeline.track.x);
        }
    }
}
