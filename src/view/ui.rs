use macroquad::{
    miniquad::{CursorIcon, window::set_mouse_cursor},
    prelude::*,
};

use super::{
    Layers, Playback, PlaybackSpeed,
    reference::{self, Reference, TimedError},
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
const ERROR_LOW: Color = color_u8!(97, 206, 163, 255);
const ERROR_MID: Color = color_u8!(240, 193, 108, 255);
const ERROR_HIGH: Color = color_u8!(249, 110, 120, 255);

const MARGIN: f32 = 12.0;
const PANEL_RADIUS: f32 = 8.0;
const OVERLAY_INSET: f32 = 12.0;
const OVERLAY_PADDING: f32 = 4.0;
const CONTROL_HEIGHT: f32 = 30.0;
const CONTROL_GAP: f32 = 4.0;
const REFERENCE_TOGGLE_WIDTH: f32 = 84.0;
const TOGGLES: [(f32, Action); 4] = [
    (78.0, Action::ToggleCloud),
    (63.0, Action::ToggleCameras),
    (44.0, Action::ToggleVideo),
    (REFERENCE_TOGGLE_WIDTH, Action::ToggleReference),
];
const FIT_WIDTHS: [f32; 2] = [76.0, 62.0];
const VIDEO_HEADER_HEIGHT: f32 = 50.0;
const DOCK_HEIGHT: f32 = 76.0;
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
    toggles: [(Rect, Action); 4],
    toggle_count: usize,
    reference_wrapped: bool,
    fit: Option<[(Rect, Action); 2]>,
    grayscale: Option<(Rect, Action)>,
}

impl Layout {
    pub fn new(size: Vec2, show_video: bool, sidebar_width: f32, has_reference: bool) -> Self {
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
        let available_toggles = if has_reference {
            TOGGLES.len()
        } else {
            TOGGLES.len() - 1
        };
        let toggle_width = TOGGLES[..available_toggles]
            .iter()
            .map(|(width, _)| width + CONTROL_GAP)
            .sum::<f32>()
            - CONTROL_GAP;
        let fit_width = FIT_WIDTHS.into_iter().sum::<f32>() + CONTROL_GAP;
        let wide = pane_width >= toggle_width + fit_width + 3.0 * OVERLAY_INSET;
        let reference_wrapped = has_reference && pane_width < toggle_width + 2.0 * OVERLAY_INSET;
        let mut x = view.x + OVERLAY_INSET;
        let y = view.y + OVERLAY_INSET;
        let row_step = CONTROL_HEIGHT + 2.0 * OVERLAY_PADDING + CONTROL_GAP;
        let toggles = TOGGLES.map(|(width, action)| {
            if reference_wrapped && action == Action::ToggleReference {
                return (
                    Rect::new(view.x + OVERLAY_INSET, y + row_step, width, CONTROL_HEIGHT),
                    action,
                );
            }
            let rect = Rect::new(x, y, width, CONTROL_HEIGHT);
            x = rect.right() + CONTROL_GAP;
            (rect, action)
        });
        let toggle_count = toggles
            .iter()
            .take(available_toggles)
            .take_while(|(rect, _)| {
                rect.right() + OVERLAY_PADDING <= view.right()
                    && rect.bottom() + OVERLAY_PADDING <= view.bottom()
            })
            .count();
        let fit_y = if wide {
            y
        } else if reference_wrapped
            && pane_width < REFERENCE_TOGGLE_WIDTH + fit_width + 3.0 * OVERLAY_INSET
        {
            y + 2.0 * row_step
        } else {
            y + row_step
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
            timeline: Timeline::new(Rect::new(MARGIN, dock_y, width, DOCK_HEIGHT), has_reference),
            divider,
            video_available,
            toggles,
            toggle_count,
            reference_wrapped,
            fit,
            grayscale,
        }
    }

    fn control_groups(&self) -> [&[(Rect, Action)]; 3] {
        let toggles = &self.toggles[..self.toggle_count];
        let split = if self.reference_wrapped {
            toggles.len().min(3)
        } else {
            toggles.len()
        };
        [
            &toggles[..split],
            &toggles[split..],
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
        let [toggles, reference_toggle, fit] = self.control_groups();
        let grayscale = self.grayscale.as_slice();
        for background in [toggles, reference_toggle, fit, grayscale]
            .into_iter()
            .filter_map(control_background)
        {
            rounded(background, PANEL_RADIUS, PANEL);
        }
        for &(rect, action) in toggles.iter().chain(reference_toggle).chain(grayscale) {
            let (label, active, enabled) = match action {
                Action::ToggleCloud => ("Point cloud", layers.cloud, true),
                Action::ToggleCameras => ("Cameras", layers.cameras, true),
                Action::ToggleVideo => ("Video", self.feeds.is_some(), self.video_available),
                Action::ToggleReference => ("Reference", layers.reference, true),
                Action::ToggleGrayscale => ("Grayscale", layers.grayscale, true),
                _ => unreachable!(),
            };
            let accent = if action == Action::ToggleReference {
                reference::COLOR
            } else {
                PATH
            };
            draw_toggle(ty, rect, label, active, enabled, mouse, accent);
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

fn draw_toggle(
    ty: &Typography,
    rect: Rect,
    label: &str,
    on: bool,
    enabled: bool,
    mouse: Vec2,
    accent: Color,
) {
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
            accent,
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
    ToggleReference,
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
    speed_group: Rect,
    speeds: [(Rect, PlaybackSpeed); 3],
    show_frame: bool,
    split_readouts: bool,
}

impl Timeline {
    fn new(dock: Rect, has_reference: bool) -> Self {
        let left = dock.x + 12.0;
        let show_frame = dock.w >= 345.0;
        let split_readouts = has_reference && dock.w >= 510.0;
        let (track_y, track_height) = if has_reference && !show_frame {
            (dock.y + 34.0, 32.0)
        } else if has_reference {
            (dock.center().y - 20.0, 40.0)
        } else {
            (dock.center().y - 17.0, 34.0)
        };
        let play_height = 30.0;
        let speed_group_height = 26.0;
        let row_gap = 8.0;
        let play_y = dock.center().y - (play_height + row_gap + speed_group_height) * 0.5;
        let speed_group = Rect::new(
            left,
            play_y + play_height + row_gap,
            102.0,
            speed_group_height,
        );
        let inset = 2.0;
        let gap = 4.0;
        let width = (speed_group.w - 2.0 * (inset + gap)) / 3.0;
        let speeds = std::array::from_fn(|i| {
            let rect = Rect::new(
                speed_group.x + inset + i as f32 * (width + gap),
                speed_group.y + inset,
                width,
                speed_group.h - 2.0 * inset,
            );
            (rect, PlaybackSpeed::ALL[i])
        });
        let readout_width = if split_readouts {
            276.0
        } else if show_frame {
            161.0
        } else {
            18.0
        };
        let track_end = dock.right() - readout_width;
        let track_x = left + 118.0;
        Self {
            dock,
            play: Rect::new(left + 32.0, play_y, 38.0, play_height),
            previous: Rect::new(left, play_y, 28.0, play_height),
            next: Rect::new(left + 74.0, play_y, 28.0, play_height),
            track: Rect::new(
                track_x,
                track_y,
                (track_end - track_x).max(1.0),
                track_height,
            ),
            speed_group,
            speeds,
            show_frame,
            split_readouts,
        }
    }

    pub fn speed_at(&self, mouse: Vec2) -> Option<PlaybackSpeed> {
        self.speeds
            .iter()
            .find_map(|&(rect, speed)| rect.contains(mouse).then_some(speed))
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
        rounded(self.speed_group, 6.0, WINDOW);
        for (rect, speed) in self.speeds {
            let selected = speed == playback.speed;
            if selected {
                rounded(rect, 4.0, ACTIVE);
            } else if rect.contains(mouse) {
                rounded(rect, 4.0, HOVER);
            }
            let label = speed.label();
            let midpoint = rect.center();
            let color = if selected { PATH } else { MUTED };
            ty.text(
                label,
                midpoint.x - ty.width(label, 11) * 0.5,
                midpoint.y,
                11,
                color,
            );
        }

        let progress = if duration > 0.0 {
            (playback.seconds / duration) as f32
        } else {
            0.0
        };
        let mut current_bar_color = None;
        if self.track.w > 1.0 {
            if let Some(reference) = &scene.reference {
                current_bar_color = self.draw_error_track(reference, duration, progress);
            } else {
                let y = self.track.center().y;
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
        }
        self.draw_readouts(ty, scene, playback.seconds, frame, current_bar_color);
    }

    fn draw_readouts(
        &self,
        ty: &Typography,
        scene: &Scene,
        seconds: f64,
        frame: usize,
        current_bar_color: Option<Color>,
    ) {
        let end = self.dock.right() - 14.0;
        let center_y = self.dock.center().y;
        let playback_end = if self.split_readouts {
            let separator = end - 125.0;
            draw_line(
                separator,
                center_y - 17.0,
                separator,
                center_y + 17.0,
                1.0,
                TRACK,
            );
            separator - 14.0
        } else {
            end
        };
        if self.show_frame {
            let current = format!("{seconds:.2}");
            let duration = format!(" / {:.2} s", scene.duration());
            let frame_label = format!("Frame {} / {}", frame + 1, scene.frames.len());
            let time_y = if scene.reference.is_some() && !self.split_readouts {
                self.dock.y + 13.0
            } else {
                center_y - 8.0
            };
            let duration_x = playback_end - ty.width(&duration, 12);
            ty.label(
                &current,
                duration_x - ty.label_width(&current, 14),
                time_y,
                14,
                TEXT,
            );
            ty.text(&duration, duration_x, time_y, 12, MUTED);
            ty.text(
                &frame_label,
                playback_end - ty.width(&frame_label, 11),
                time_y + 16.0,
                11,
                MUTED,
            );
        }
        if let Some(reference) = &scene.reference {
            let (error, angle, color) =
                reference.error_at(scene.frames[frame].seconds).map_or_else(
                    || ("—".to_owned(), String::new(), MUTED),
                    |error| {
                        (
                            format!("{:.2} mm", error.position_m * 1_000.0),
                            format!("  ·  {:.2}°", error.orientation_deg),
                            current_bar_color.unwrap_or(MUTED),
                        )
                    },
                );
            let peak = format!("{:.2} mm peak", reference.peak_m * 1_000.0);
            let error_y = if self.split_readouts {
                center_y - 8.0
            } else if self.show_frame {
                self.dock.y + 47.0
            } else {
                self.dock.y + 11.0
            };
            let angle_x = end - ty.width(&angle, 11);
            ty.label(
                &error,
                angle_x - ty.label_width(&error, 14),
                error_y,
                14,
                color,
            );
            ty.text(&angle, angle_x, error_y, 11, MUTED);
            ty.text(&peak, end - ty.width(&peak, 11), error_y + 16.0, 11, MUTED);
        }
    }

    fn draw_error_track(
        &self,
        reference: &Reference,
        duration: f64,
        progress: f32,
    ) -> Option<Color> {
        let track = self.track;
        let playhead = track.x + track.w * progress;
        let baseline = track.bottom() - 4.0;
        draw_line(track.x, baseline, track.right(), baseline, 1.0, TRACK);

        let count = (track.w / 4.0).floor().max(1.0) as usize;
        let spacing = track.w / count as f32;
        let current_bin = error_bin_index(f64::from(progress), count);
        let mut current_color = None;
        // Peak pooling keeps short spikes visible even on a narrow timeline.
        let peaks = error_bin_peaks(&reference.errors, duration, count);
        for (index, peak) in peaks.into_iter().enumerate() {
            let Some(peak) = peak else { continue };
            let x = track.x + spacing * (index as f32 + 0.5);
            let severity = if reference.peak_m > 0.0 {
                (peak / reference.peak_m) as f32
            } else {
                0.0
            };
            let height = 2.0 + severity * (track.h - 8.0);
            let color = error_color(severity);
            if index == current_bin {
                current_color = Some(color);
            }
            draw_line(x, baseline - height, x, baseline, spacing.min(2.0), color);
        }
        if duration > 0.0 {
            draw_line(
                playhead,
                track.y + 1.0,
                playhead,
                track.bottom() - 1.0,
                1.5,
                PATH,
            );
            draw_circle(playhead, track.y + 1.0, 2.5, PATH);
        }
        current_color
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

fn error_color(severity: f32) -> Color {
    let (low, high, mix) = if severity <= 0.5 {
        (ERROR_LOW, ERROR_MID, severity * 2.0)
    } else {
        (ERROR_MID, ERROR_HIGH, severity * 2.0 - 1.0)
    };
    Color::from_vec(low.to_vec() * (1.0 - mix) + high.to_vec() * mix)
}

fn error_bin_peaks(errors: &[TimedError], duration: f64, count: usize) -> Vec<Option<f64>> {
    let mut peaks = vec![None; count];
    for error in errors {
        let relative = error.seconds / duration.max(f64::EPSILON);
        let bin = error_bin_index(relative, count);
        let peak: &mut Option<f64> = &mut peaks[bin];
        *peak = Some(peak.map_or(error.position_m, |value| value.max(error.position_m)));
    }
    peaks
}

fn error_bin_index(progress: f64, count: usize) -> usize {
    ((progress * count as f64) as usize).min(count - 1)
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
            let layout = Layout::new(size, true, sidebar_width, true);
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
                Layout::new(size, false, sidebar_width, true).action(grayscale.center())
                    != Some(Action::ToggleGrayscale)
            );
            assert!(layout.timeline.dock.y > layout.view.bottom());
            assert!(layout.timeline.dock.y > layout.feeds.unwrap().bottom());
            assert!(layout.timeline.next.right() < layout.timeline.track.x);
            let no_reference = Layout::new(size, true, sidebar_width, false);
            assert!(
                no_reference.action(layout.toggles[3].0.center()) != Some(Action::ToggleReference)
            );
            assert_eq!(layout.toggles[3].0.w, REFERENCE_TOGGLE_WIDTH);
            assert!(
                fit.iter()
                    .all(|(rect, _)| !rect.overlaps(&layout.toggles[3].0))
            );
        }
    }

    #[test]
    fn timeline_speed_buttons_have_equal_widths_and_clearance() {
        for has_reference in [false, true] {
            let layout = Layout::new(vec2(720.0, 540.0), true, 354.0, has_reference);
            let timeline = layout.timeline;
            assert!(timeline.speed_group.y - timeline.play.bottom() >= 8.0);
            assert!(timeline.speed_group.bottom() < timeline.dock.bottom());
            assert!(timeline.speed_group.right() < timeline.track.x);
            for pair in timeline.speeds.windows(2) {
                assert!(pair[0].0.right() < pair[1].0.x);
            }
            for (rect, speed) in timeline.speeds {
                assert_eq!(rect.w, timeline.speeds[0].0.w);
                assert!(timeline.speed_at(rect.center()) == Some(speed));
            }
        }
    }

    #[test]
    fn error_track_keeps_the_peak_in_each_bin_and_leaves_unsampled_bins_empty() {
        let errors = [(0.0, 0.001), (0.1, 0.006), (0.2, 0.002), (1.0, 0.003)].map(
            |(seconds, position_m)| TimedError {
                seconds,
                position_m,
                orientation_deg: 0.0,
            },
        );
        assert_eq!(
            error_bin_peaks(&errors, 1.0, 4),
            [Some(0.006), None, None, Some(0.003)]
        );
        assert_eq!(error_bin_index(0.2, 4), 0);
        assert_eq!(error_bin_index(0.25, 4), 1);
        assert_eq!(error_bin_index(1.0, 4), 3);
    }

    #[test]
    fn error_colors_run_from_green_to_amber_to_red() {
        assert_eq!(error_color(0.0), ERROR_LOW);
        assert_eq!(error_color(0.5), ERROR_MID);
        assert_eq!(error_color(1.0), ERROR_HIGH);
    }
}
